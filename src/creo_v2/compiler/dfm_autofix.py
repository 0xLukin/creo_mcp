"""Auto-DFM-Safe offline process hardening compiler (zero I/O).

Hardens modeling ops BEFORE touching Creo so first-pass builds already satisfy injection-molding
draft, wall-thickness, outer-fillet, boss sink-mark, and rib proportion rules.
"""

from __future__ import annotations

import copy
import math
from typing import Any

from pydantic import BaseModel, ConfigDict, Field

from creo_v2.domain.dfm_rules import (
    BOSS_WALL_RATIO_MAX,
    MIN_WALL_MM,
    OUTER_FILLET_CLEARANCE_MM,
    RIB_THICKNESS_RATIO_MAX,
    SURFACE_FINISH_MIN_DRAFT_DEG,
)
from creo_v2.domain.models import MaterialProfile, PartProfile, SurfaceFinish

_PLANE_AXIS_VEC: dict[str, tuple[float, float, float]] = {
    "XY": (0.0, 0.0, 1.0),
    "TOP": (0.0, 0.0, 1.0),
    "XZ": (0.0, -1.0, 0.0),
    "FRONT": (0.0, -1.0, 0.0),
    "YZ": (1.0, 0.0, 0.0),
    "RIGHT": (1.0, 0.0, 0.0),
}


class DfmHardenResult(BaseModel):
    """Structured result of offline Auto-DFM-Safe op hardening."""

    model_config = ConfigDict(extra="forbid")

    ops: list[dict[str, Any]]
    hardened_count: int = 0
    actions: list[str] = Field(default_factory=list)
    warnings: list[str] = Field(default_factory=list)
    blocked_issues: list[str] = Field(default_factory=list)


def _is_aligned_with_pull(plane_raw: Any, pull_dir: tuple[float, float, float]) -> bool:
    plane = str(plane_raw or "XY").strip().upper()
    pn = _PLANE_AXIS_VEC.get(plane, (0.0, 0.0, 1.0))
    mag = math.sqrt(pull_dir[0] ** 2 + pull_dir[1] ** 2 + pull_dir[2] ** 2)
    if mag <= 1e-9:
        return True
    dot = abs((pn[0] * pull_dir[0] + pn[1] * pull_dir[1] + pn[2] * pull_dir[2]) / mag)
    return bool(dot >= 0.85)


def _num(d: dict[str, Any], *keys: str) -> float | None:
    for k in keys:
        v = d.get(k)
        if isinstance(v, (int, float)) and not isinstance(v, bool):
            return float(v)
    return None


def harden_ops_for_dfm(
    ops: list[dict[str, Any]],
    *,
    part_profile: PartProfile = "thin_shell",
    material_profile: MaterialProfile = "ABS",
    surface_finish: SurfaceFinish = "spark_erode",
    nominal_wall_mm: float = 1.4,
    main_pull_dir: tuple[float, float, float] = (0.0, 0.0, 1.0),
    strict: bool = False,
) -> DfmHardenResult:
    """Proactively harden raw modeling ops offline against common injection-molding DFM failures."""
    if part_profile == "raw":
        return DfmHardenResult(ops=copy.deepcopy(ops))

    patched = copy.deepcopy(ops)
    actions: list[str] = []
    warnings: list[str] = []
    blocked: list[str] = []
    min_draft = SURFACE_FINISH_MIN_DRAFT_DEG[surface_finish]
    safe_draft = round(max(1.0, min_draft), 2)

    has_explicit_draft = any(str(op.get("op", "")) == "draft" for op in patched)
    has_shell = any(str(op.get("op", "")) == "shell" for op in patched)
    first_shell_idx = next((i for i, op in enumerate(patched) if str(op.get("op", "")) == "shell"), -1)
    target_shell_t = max(MIN_WALL_MM, nominal_wall_mm)

    # 1. Inspect and harden shell thickness first so outer fillets know required R_out
    for idx, op in enumerate(patched):
        if str(op.get("op", "")) == "shell":
            t = _num(op, "thickness_mm")
            if t is not None:
                if t < MIN_WALL_MM - 1e-6:
                    if strict:
                        blocked.append(f"op[{idx}] shell thickness_mm={t:.2f} < MIN_WALL_MM ({MIN_WALL_MM}mm).")
                    else:
                        new_t = round(max(MIN_WALL_MM, nominal_wall_mm), 3)
                        op["thickness_mm"] = new_t
                        target_shell_t = new_t
                        actions.append(f"op[{idx}] shell.thickness_mm 自动加固: {t:.2f} -> {new_t:.2f}mm (防短射薄壁)。")
                else:
                    target_shell_t = t

    # 2. Harden additive extrusions, pre-shell outer fillets, and plastic macros
    for idx, op in enumerate(patched):
        kind = str(op.get("op", ""))
        lbl = str(op.get("label") or f"op[{idx}]")

        if kind == "extrude" and str(op.get("mode", "add")).lower() != "cut":
            depth_type = str(op.get("depth_type", "blind")).lower()
            cur_draft = _num(op, "draft_angle", "draft_deg")
            prof = op.get("profile")
            is_text = isinstance(prof, dict) and str(prof.get("type", "")).lower() == "text"
            depth_val = _num(op, "depth_mm", "depth") or 0.0

            if cur_draft is not None and cur_draft > 0.05:
                # Positive extrude draft expands outward from sketch plane and creates undercuts in Creo
                fixed_ang = round(-abs(cur_draft), 3)
                op["draft_angle"] = fixed_ang
                actions.append(f"{lbl}: 修正正号外扩拔模角 {cur_draft:+.2f}° -> {fixed_ang:+.2f}° (防倒扣)。")
            elif (
                cur_draft is None
                and not has_explicit_draft
                and not is_text
                and depth_type != "through_all"
                and depth_val >= 1.5
                and _is_aligned_with_pull(op.get("plane", "XY"), main_pull_dir)
            ):
                op["draft_angle"] = round(-safe_draft, 3)
                actions.append(
                    f"{lbl}: 自动注入安全内收拔模角 draft_angle=-{safe_draft:.2f}° ({surface_finish}/{material_profile})。"
                )

            # Thick-hotspot early warning for solid blocks without downstream shell
            if not has_shell and isinstance(prof, dict) and depth_val > max(4.5, 3.0 * nominal_wall_mm):
                w = _num(prof, "w", "width", "diameter_mm") or 0.0
                h = _num(prof, "h", "height", "diameter_mm") or 0.0
                if min(w, h) > max(4.5, 3.0 * nominal_wall_mm):
                    warnings.append(
                        f"{lbl}: 实心块厚 ({w:.1f}x{h:.1f}x{depth_val:.1f}mm) > 3T，无抽壳/减胶槽存在严重缩水热节风险。"
                    )

        elif kind in ("round", "fillet") and first_shell_idx >= 0 and idx < first_shell_idx:
            min_r = round(target_shell_t + OUTER_FILLET_CLEARANCE_MM, 3)
            r = _num(op, "radius_mm", "radius")
            if r is not None and r < min_r - 1e-6:
                if strict:
                    blocked.append(f"{lbl}: 抽壳前外圆角 R{r:.2f} < T+0.3 ({min_r:.2f}mm)。")
                else:
                    op["radius_mm"] = min_r
                    actions.append(f"{lbl}: 抽壳前外圆角自动抬升 R{r:.2f} -> R{min_r:.2f}mm (防抽壳内尖角)。")

        elif kind == "macro:boss":
            wt = _num(op, "wall_t_mm") or nominal_wall_mm
            od = _num(op, "outer_dia_mm")
            id_ = _num(op, "inner_dia_mm")
            if od is not None and id_ is not None and (od - id_) * 0.5 > BOSS_WALL_RATIO_MAX * wt + 1e-6:
                if not op.get("crater_relief"):
                    op["crater_relief"] = True
                    actions.append(f"{lbl}: BOSS 壁厚超 0.7T，自动开启 crater_relief=True 火山口减胶防缩水。")
            if _num(op, "draft_deg") is None:
                op["draft_deg"] = 0.5

        elif kind == "macro:rib_network":
            wt = _num(op, "wall_t_mm") or nominal_wall_mm
            rt = _num(op, "rib_t_mm")
            if rt is not None and rt > wt * 0.7 + 1e-6:
                new_rt = round(wt * RIB_THICKNESS_RATIO_MAX, 3)
                op["rib_t_mm"] = new_rt
                actions.append(f"{lbl}: 加强筋厚 {rt:.2f} > 0.7T，自动收紧至 {new_rt:.2f}mm (0.6T 防缩水)。")
            d = _num(op, "draft_deg")
            if d is not None and d < 0.5 - 1e-6:
                op["draft_deg"] = 0.8
                actions.append(f"{lbl}: 加强筋拔模角 {d:.2f}° < 0.5°，自动加固至 0.8°。")

    return DfmHardenResult(
        ops=patched,
        hardened_count=len(actions),
        actions=actions,
        warnings=warnings,
        blocked_issues=blocked,
    )
