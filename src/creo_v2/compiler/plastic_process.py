"""Dual-route plastic shell process static pre-checker (Routes A & B, cross-transaction history aware)."""

from __future__ import annotations

import math
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field

from creo_v2.compiler.dsl_parser import CompiledOp
from creo_v2.domain.dfm_rules import (
    MIN_WALL_MM,
    OUTER_FILLET_CLEARANCE_MM,
    SURFACE_FINISH_MIN_DRAFT_DEG,
)
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.models import MaterialProfile, PartProfile, SurfaceFinish

PlasticRoute = Literal["route_a_split_then_open_shell", "route_b_closed_shell_then_split", "n/a"]
INTERNAL_FEATURE_OPS: frozenset[str] = frozenset(
    {
        "macro:boss", "macro:snap_fit", "macro:lip_groove", "macro:rib_network",
        "macro:pin_hole_pair", "macro:mating_half", "macro:hinge_joint", "rib", "hole",
    }
)


class ProcessCheckFinding(BaseModel):
    model_config = ConfigDict(extra="forbid")

    severity: Literal["error", "warning"]
    rule: str
    message: str
    op_index: int | None = None
    op_label: str | None = None
    fix_hint: str | None = None


class ProcessCheckReport(BaseModel):
    model_config = ConfigDict(extra="forbid")

    part_profile: PartProfile
    detected_route: PlasticRoute = "n/a"
    warnings: list[ProcessCheckFinding] = Field(default_factory=list)


def _num(params: dict[str, Any], *keys: str) -> float | None:
    for key in keys:
        val = params.get(key)
        if isinstance(val, (int, float)) and not isinstance(val, bool):
            return float(val)
    return None


def _is_internal_feature(op: CompiledOp) -> bool:
    if op.op in INTERNAL_FEATURE_OPS or op.params.get("internal") is True:
        return True
    sel = op.params.get("selector")
    return isinstance(sel, dict) and isinstance(sel.get("where"), dict) and sel["where"].get("role") == "inner"


_CANON_PLANE: dict[str, str] = {
    "XY": "XY", "TOP": "XY", "XZ": "XZ", "FRONT": "XZ", "YZ": "YZ", "RIGHT": "YZ",
}
_DRAFT_CARRYING_OPS: frozenset[str] = frozenset(
    {"extrude", "extrude_cut", "revolve", "revolve_cut", "sweep", "blend", "surface_loft", "var_section_sweep"}
)
_FREEFORM_SLOPED_OPS: frozenset[str] = frozenset({"blend", "surface_loft", "var_section_sweep"})


def _built_in_draft_deg(op: CompiledOp) -> float | None:
    """Return built-in draft angle magnitude (>=0.5 deg) on extrusion/loft/revolve ops, if any."""
    if op.op not in _DRAFT_CARRYING_OPS:
        return None
    ang = _num(op.params, "draft_angle", "draft_deg", "taper_deg")
    if ang is not None and abs(ang) >= 0.5 - 1e-6:
        return abs(ang)
    return None


def _polygon_has_sloped_edge(points: list[Any], min_angle_deg: float = 1.0) -> bool:
    """Return True if a 2D polygon contains any non-axis-aligned sloped edge (>= min_angle_deg off axes)."""
    pts: list[tuple[float, float]] = []
    for raw in points:
        if isinstance(raw, (list, tuple)) and len(raw) == 2:
            pts.append((float(raw[0]), float(raw[1])))
    if len(pts) < 3:
        return False
    n = len(pts)
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        dx, dy = abs(x1 - x0), abs(y1 - y0)
        if math.hypot(dx, dy) <= 1e-4:
            continue
        ang = math.degrees(math.atan2(dy, dx))
        if min_angle_deg <= ang <= 90.0 - min_angle_deg:
            return True
    return False


def _op_plane(op: CompiledOp) -> str:
    raw = op.params.get("plane")
    if isinstance(raw, str) and raw.strip():
        return _CANON_PLANE.get(raw.strip().upper(), raw.strip().upper())
    return "XY"


def _has_sloped_outer_geometry(before: list[CompiledOp], first_shell: CompiledOp) -> tuple[bool, str]:
    """Detect valid multi-slope / lofted outer shell geometry whose draft is verified by 3D BVH DFM."""
    shell_mode = str(first_shell.params.get("draft_mode", "")).strip().lower()
    if shell_mode in ("built_in", "sloped_geometry") or first_shell.params.get("sloped_geometry") is True:
        return True, f"shell 声明 draft_mode='{shell_mode or 'sloped_geometry'}'"
    for op in before:
        op_mode = str(op.params.get("draft_mode", "")).strip().lower()
        if op_mode in ("built_in", "sloped_geometry"):
            return True, f"op[{op.index}] 声明 draft_mode='{op_mode}'"
        if op.op in _FREEFORM_SLOPED_OPS:
            return True, f"前置多截面曲面特征 '{op.op}' (op[{op.index}])"

    primary_planes = {_op_plane(op) for op in before if op.op == "extrude"}
    for op in before:
        if op.op != "extrude_cut":
            continue
        prof = op.params.get("profile")
        if isinstance(prof, dict) and str(prof.get("type", "")).lower() == "polygon" and isinstance(prof.get("points"), list):
            cut_plane = _op_plane(op)
            if (cut_plane not in primary_planes or cut_plane in ("XZ", "YZ")) and _polygon_has_sloped_edge(prof["points"]):
                return True, f"侧平面斜切造型 '{op.label or op.op}' ({cut_plane})"
    return False, ""


def _analyze_history(
    existing_features: list[dict[str, Any]] | set[str] | None,
    existing_feature_history: list[dict[str, Any]] | None,
) -> tuple[bool, bool, bool, bool, list[float]]:
    """Inspect historical feature tree items for prior draft, round, split, and shell."""
    entries: list[dict[str, Any]] = []
    if isinstance(existing_features, list):
        entries.extend(item for item in existing_features if isinstance(item, dict))
    elif isinstance(existing_features, set):
        entries.extend({"name": s} for s in existing_features if isinstance(s, str))
    if isinstance(existing_feature_history, list):
        entries.extend(item for item in existing_feature_history if isinstance(item, dict))

    has_draft = has_round = has_split = has_shell = False
    round_radii: list[float] = []
    for item in entries:
        status = str(item.get("status", "")).lower()
        if status in ("suppressed", "deleted", "inactive"):
            continue
        ftype = str(item.get("type") or item.get("feat_type") or item.get("op") or "").lower()
        fname = str(item.get("name") or item.get("label") or "").lower()
        sig = f"{ftype} {fname}"
        if "draft" in sig:
            has_draft = True
        else:
            hist_da = _num(item, "draft_angle", "draft_deg")
            if hist_da is not None and abs(hist_da) >= 0.5 - 1e-6:
                has_draft = True
        if "round" in sig or "fillet" in sig:
            has_round = True
            rad = _num(item, "radius_mm", "radius", "size", "r_mm")
            if rad is not None:
                round_radii.append(rad)
        if "split" in sig:
            has_split = True
        if "shell" in sig:
            has_shell = True
    return has_draft, has_round, has_split, has_shell, round_radii


def check_plastic_process(
    ops: list[CompiledOp],
    *,
    part_profile: PartProfile,
    material_profile: MaterialProfile = "ABS",
    surface_finish: SurfaceFinish = "spark_erode",
    create: bool = False,
    existing_features: list[dict[str, Any]] | set[str] | None = None,
    existing_feature_history: list[dict[str, Any]] | None = None,
) -> ProcessCheckReport:
    """Tiered dual-route plastic shell pre-check supporting cross-transaction feature history."""
    if part_profile == "raw":
        return ProcessCheckReport(part_profile=part_profile)

    min_draft = SURFACE_FINISH_MIN_DRAFT_DEG[surface_finish]
    warnings: list[ProcessCheckFinding] = []
    for op in ops:
        if op.op == "draft":
            angle = _num(op.params, "angle_deg", "draft_deg", "angle")
            if angle is not None and abs(angle) < min_draft:
                warnings.append(
                    ProcessCheckFinding(
                        severity="warning", rule="min_draft_for_finish", op_index=op.index, op_label=op.label,
                        message=f"拔模角 {abs(angle):.2f}° 小于 '{surface_finish}' 建议下限 {min_draft:.1f}° ({material_profile})。",
                        fix_hint=f"建议提高拔模角至 >= {min_draft:.1f}°。",
                    )
                )
        else:
            built_ang = _built_in_draft_deg(op)
            if built_ang is not None and built_ang < min_draft:
                warnings.append(
                    ProcessCheckFinding(
                        severity="warning", rule="min_draft_for_finish", op_index=op.index, op_label=op.label,
                        message=f"内置拔模角 {built_ang:.2f}° 小于 '{surface_finish}' 建议下限 {min_draft:.1f}° ({material_profile})。",
                        fix_hint=f"建议提高 {op.op}.draft_angle 绝对值至 >= {min_draft:.1f}°。",
                    )
                )

    if part_profile in ("solid_mechanism", "wheel_revolve"):
        for op in ops:
            if op.op == "shell":
                t = _num(op.params, "thickness_mm")
                if t is not None and t < MIN_WALL_MM:
                    warnings.append(ProcessCheckFinding(severity="warning", rule="min_wall_thickness", op_index=op.index, op_label=op.label, message=f"壁厚 {t:.2f}mm 低于最小建议 {MIN_WALL_MM}mm。"))
        return ProcessCheckReport(part_profile=part_profile, warnings=warnings)

    hist_draft, hist_round, hist_split, hist_shell, hist_radii = _analyze_history(
        existing_features, existing_feature_history
    )

    shell_indices = [op.index for op in ops if op.op == "shell"]
    if not shell_indices:
        if create and not hist_shell and any(op.op in ("extrude", "revolve", "sweep", "blend") for op in ops):
            warnings.append(ProcessCheckFinding(severity="warning", rule="thin_shell_no_shell_yet", message="thin_shell 新建计划尚无 shell 步骤，确认当前仅为外形实心坯阶段。"))
        return ProcessCheckReport(part_profile=part_profile, warnings=warnings)

    first_idx = shell_indices[0]
    first_shell = ops[first_idx]
    shell_t = _num(first_shell.params, "thickness_mm") or 1.4
    if shell_t < MIN_WALL_MM:
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR, f"抽壳壁厚 {shell_t:.2f}mm 低于注塑红线 {MIN_WALL_MM}mm。",
            stage="offline_compile", op_index=first_shell.index, op_label=first_shell.label, guide_topic="plastic_process",
        )

    before, after = ops[:first_idx], ops[first_idx + 1 :]
    split_before = hist_split or any(op.op in ("split_body", "split_bodies") for op in before)
    split_after = any(op.op in ("split_body", "split_bodies") for op in after)
    has_open = bool(first_shell.params.get("open_faces") or first_shell.params.get("open_face") or first_shell.params.get("remove_faces"))
    route: PlasticRoute = "route_b_closed_shell_then_split" if (split_after and not split_before and not has_open) else "route_a_split_then_open_shell"

    for op in before:
        if _is_internal_feature(op):
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR, f"塑料壳体工艺违禁：抽壳 (op[{first_idx}]) 之前禁止内部特征 '{op.op}' (op[{op.index}])。",
                stage="offline_compile", op_index=op.index, op_label=op.label, guide_topic="plastic_process",
                fix_hint="必须先完成外拔模+外大圆角并抽壳，再建 BOSS/筋/卡扣/止口/内部孔。",
            )

    drafts_before = [op for op in before if op.op == "draft"]
    built_in_drafts = [op for op in before if _built_in_draft_deg(op) is not None]
    has_sloped_geom, sloped_reason = _has_sloped_outer_geometry(before, first_shell)
    if not drafts_before and not built_in_drafts and not hist_draft:
        if has_sloped_geom:
            warnings.append(
                ProcessCheckFinding(
                    severity="warning",
                    rule="sloped_geometry_defer_to_dfm",
                    op_index=first_shell.index,
                    op_label=first_shell.label,
                    message=f"检测到{sloped_reason}，已放行抽壳，请在完成后执行 creo_dfm 3D 面法向拔模与倒扣硬检。",
                )
            )
        else:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR, f"塑料壳体工艺违禁：抽壳 (op[{first_idx}]) 前缺少定向外拔模 (draft)。",
                stage="offline_compile", op_index=first_shell.index, op_label=first_shell.label, guide_topic="plastic_process",
                fix_hint="路线 A：分型拆体->定向外拔模(draft 或主 extrude.draft_angle)->外大圆角->开口抽壳；路线 B：双向外拔模->外大圆角->封闭抽壳->拆件；多斜面壳体亦可标注 draft_mode='sloped_geometry' 后交 creo_dfm 实测。",
            )

    if route == "route_b_closed_shell_then_split" and drafts_before:
        if not any(op.params.get("bidirectional") or op.params.get("split_draft") for op in drafts_before) and len(drafts_before) < 2 and not hist_draft:
            warnings.append(ProcessCheckFinding(severity="warning", rule="route_b_bidirectional_draft", op_index=drafts_before[0].index, op_label=drafts_before[0].label, message="路线 B（封闭抽壳再拆件）建议采用双向拔模 (bidirectional=true)。"))

    rounds_before = [op for op in before if op.op == "round"]
    min_r = round(shell_t + OUTER_FILLET_CLEARANCE_MM, 3)
    if not rounds_before and not hist_round:
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR, f"抽壳 (op[{first_idx}], T={shell_t}mm) 前缺少外大圆角 (要求 R_out >= {min_r}mm)。",
            stage="offline_compile", op_index=first_shell.index, op_label=first_shell.label, guide_topic="plastic_process",
            fix_hint=f"在抽壳前添加 round 操作且 radius_mm >= {min_r}。",
        )
    for r_op in rounds_before:
        r = _num(r_op.params, "radius_mm", "radius", "r_mm")
        if r is not None and r < min_r - 1e-6:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR, f"外圆角 R={r:.2f}mm 过小：T={shell_t:.2f}mm 要求 R_out >= {min_r:.2f}mm。",
                stage="offline_compile", op_index=r_op.index, op_label=r_op.label, guide_topic="plastic_process",
                fix_hint=f"将 op[{r_op.index}] 的 radius_mm 提高至 >= {min_r:.2f}。",
            )
    if not rounds_before and hist_radii and all(r < min_r - 1e-6 for r in hist_radii):
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR, f"既有历史外圆角均小于 {min_r:.2f}mm (T={shell_t:.2f}mm)。",
            stage="offline_compile", op_index=first_shell.index, op_label=first_shell.label, guide_topic="plastic_process",
            fix_hint=f"请加大既有外圆角至 >= {min_r:.2f}mm 后再抽壳。",
        )

    return ProcessCheckReport(part_profile=part_profile, detected_route=route, warnings=warnings)
