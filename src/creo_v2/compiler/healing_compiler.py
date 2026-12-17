"""First-generation offline surgical self-healing compiler (zero I/O).

Diagnoses structured Creo execution failures and synthesizes convergent op patches:
  1. ROUND_RADIUS_TOO_LARGE  -> bisect radius downgrade (x0.65 -> x0.40) / disable chain propagation
  2. SHELL_SHARP_CORNER      -> tighten thickness or degrade to surface_offset + surface_thicken
  3. SKETCH_CONSTRAINT       -> micro-weld endpoint gaps + raise geometry_tolerance_mm (0.002 -> 0.005)
  4. SELECTOR_NOT_FOUND/AMB  -> widen tol_mm/tol_deg/bbox and switch cardinality='many'
  5. DRAFT_FAILED            -> step down draft angle or add split_by='neutral'
"""

from __future__ import annotations

import copy
from typing import Any

from pydantic import BaseModel, ConfigDict, Field

from creo_v2.compiler.sketch_preflight import weld_and_validate_sketch_entities
from creo_v2.domain.dfm_rules import MIN_WALL_MM

_SELECTOR_KEYS: frozenset[str] = frozenset(
    {
        "edges", "faces", "selector", "target_selector", "open_faces",
        "hinge_face", "surface", "plane", "plane_ref", "neutral_plane",
        "reference", "split_plane", "split_surface", "split_geom",
    }
)


class HealPlan(BaseModel):
    """Structured single-attempt surgical repair patch for ModelTxService retry loop."""

    model_config = ConfigDict(extra="forbid")

    can_retry: bool
    strategy_name: str
    diagnosis: str
    action_taken: str
    failed_op_index: int | None = None
    failed_label: str | None = None
    candidates: list[dict[str, Any]] = Field(default_factory=list)
    patched_ops: list[dict[str, Any]] = Field(default_factory=list)
    warnings: list[str] = Field(default_factory=list)


def _classify_error(error_details: dict[str, Any], failed_op_name: str) -> str:
    raw_cat = str(error_details.get("error_category") or "").strip().upper()
    code = str(error_details.get("code") or "").strip().upper()
    msg = (
        f"{error_details.get('message') or ''} "
        f"{error_details.get('raw_message') or ''} "
        f"{error_details.get('error') or ''}"
    ).lower()

    # Refine MISSING_REFERENCE using original error code / message when possible
    if raw_cat == "MISSING_REFERENCE":
        if "ambiguous" in code.lower() or "violating cardinality" in msg or "ambiguous" in msg:
            return "SELECTOR_AMBIGUOUS"
        return "SELECTOR_NOT_FOUND"

    if raw_cat in (
        "ROUND_RADIUS_TOO_LARGE",
        "SHELL_SHARP_CORNER",
        "SKETCH_CONSTRAINT",
        "SELECTOR_NOT_FOUND",
        "SELECTOR_AMBIGUOUS",
        "DRAFT_FAILED",
    ):
        return raw_cat

    has_op_pin = any(error_details.get(k) is not None for k in ("failed_op_index", "op_index", "failed_op", "failed_label"))

    if "selector_not_found" in code.lower() or "no edge matched" in msg or "no face matched" in msg:
        return "SELECTOR_NOT_FOUND"
    if "selector_ambiguous" in code.lower() or "violating cardinality" in msg or "ambiguous" in msg:
        return "SELECTOR_AMBIGUOUS"
    if any(k in msg for k in ("geometry_tolerance", "section", "sketch", "not closed", "unclosed", "under-constrained", "over-constrained", "open loop", "endpoint", "gap")):
        return "SKETCH_CONSTRAINT"
    if any(k in msg for k in ("round", "fillet", "chamfer", "radius too large", "blend radius")):
        return "ROUND_RADIUS_TOO_LARGE"
    if "shell" in msg or "thin solid" in msg or "sharp corner" in msg:
        return "SHELL_SHARP_CORNER"
    if "draft" in msg:
        return "DRAFT_FAILED"
    if has_op_pin:
        if failed_op_name in ("round", "fillet", "chamfer"):
            return "ROUND_RADIUS_TOO_LARGE"
        if failed_op_name == "shell":
            return "SHELL_SHARP_CORNER"
        if failed_op_name == "draft":
            return "DRAFT_FAILED"
        if failed_op_name == "sketch":
            return "SKETCH_CONSTRAINT"
    return raw_cat or "REGEN_FAILED"


def _resolve_failed_index(ops: list[dict[str, Any]], error_details: dict[str, Any]) -> int | None:
    for key in ("failed_op_index", "op_index"):
        val = error_details.get(key)
        if isinstance(val, int) and 0 <= val < len(ops):
            return val
    failed_label = error_details.get("failed_label") or error_details.get("op_label")
    if isinstance(failed_label, str) and failed_label:
        for idx, item in enumerate(ops):
            if item.get("label") == failed_label:
                return idx
    failed_op = error_details.get("failed_op")
    if isinstance(failed_op, str) and failed_op:
        for idx in range(len(ops) - 1, -1, -1):
            if ops[idx].get("op") == failed_op:
                return idx
    return len(ops) - 1 if ops else None


def _extract_candidates(error_details: dict[str, Any]) -> list[dict[str, Any]]:
    raw = error_details.get("candidates")
    if not isinstance(raw, list):
        return []
    return [dict(c) for c in raw[:5] if isinstance(c, dict)]


def _pick_extreme_candidate_z_slab(
    candidates: list[dict[str, Any]], role: str
) -> dict[str, list[float]] | None:
    """Build a compact Z-slab bbox around the highest/lowest candidate point when available."""
    pts: list[tuple[float, float, float]] = []
    for cand in candidates:
        pt = cand.get("point")
        if isinstance(pt, (list, tuple)) and len(pt) == 3 and all(isinstance(v, (int, float)) for v in pt):
            pts.append((float(pt[0]), float(pt[1]), float(pt[2])))
    if not pts:
        return None
    target_z = max(p[2] for p in pts) if role == "top" else min(p[2] for p in pts)
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    pad_xy = 2.0
    pad_z = 0.75
    return {
        "min": [round(min(xs) - pad_xy, 3), round(min(ys) - pad_xy, 3), round(target_z - pad_z, 3)],
        "max": [round(max(xs) + pad_xy, 3), round(max(ys) + pad_xy, 3), round(target_z + pad_z, 3)],
    }


def _relax_selector_dict(
    sel: dict[str, Any],
    *,
    attempt: int,
    ambiguous_only: bool,
    candidates: list[dict[str, Any]] | None = None,
) -> tuple[bool, list[str]]:
    changed = False
    notes: list[str] = []
    if "select" not in sel or not isinstance(sel.get("where"), dict):
        return False, notes
    where = sel["where"]
    if sel.get("cardinality") != "many":
        sel["cardinality"] = "many"
        changed = True
        notes.append("cardinality='many'")
    if "expected_count" in sel:
        sel.pop("expected_count", None)
        changed = True

    if not ambiguous_only:
        has_feature = isinstance(where.get("feature"), str) and bool(str(where["feature"]).strip())
        role_val = where.get("role")
        has_role = isinstance(role_val, str) and bool(role_val.strip())

        if has_feature and has_role and attempt >= 2:
            old_role = str(role_val)
            where.pop("role", None)
            changed = True
            if old_role in ("top", "bottom") and "bbox" not in where and candidates:
                slab = _pick_extreme_candidate_z_slab(candidates, old_role)
                if slab is not None:
                    where["bbox"] = slab
                    notes.append(f"摘除过严 role='{old_role}' 并改用候选极值 Z-slab（保留 feature='{where['feature']}'）")
                else:
                    notes.append(f"摘除过严 role='{old_role}'（保留 feature='{where['feature']}'）")
            else:
                notes.append(f"摘除过严 role='{old_role}'（保留 feature='{where['feature']}'）")

        old_tol = float(where.get("tol_mm", 0.05))
        base_floor = 0.5 if (has_feature and has_role and attempt == 1) else (0.25 * attempt)
        new_tol = round(min(2.0, max(old_tol * 2.5, base_floor)), 3)
        if new_tol > old_tol:
            where["tol_mm"] = new_tol
            changed = True
            notes.append(f"tol_mm={new_tol}")

        old_deg = float(where.get("tol_deg", 2.0))
        new_deg = round(min(35.0, max(old_deg * 2.0, 10.0 * attempt)), 2)
        if new_deg > old_deg:
            where["tol_deg"] = new_deg
            changed = True

        bbox = where.get("bbox")
        if isinstance(bbox, dict) and isinstance(bbox.get("min"), list) and isinstance(bbox.get("max"), list):
            pad = 0.35 * attempt
            bbox["min"] = [round(float(v) - pad, 3) for v in bbox["min"]]
            bbox["max"] = [round(float(v) + pad, 3) for v in bbox["max"]]
            changed = True
            notes.append(f"bbox+{pad:.2f}mm")
    return changed, notes


def _heal_round_or_chamfer(ops: list[dict[str, Any]], idx: int, attempt: int) -> HealPlan:
    op = ops[idx]
    op_kind = str(op.get("op", "round"))
    lbl = str(op.get("label") or f"op[{idx}]")
    scale = 0.65 if attempt == 1 else 0.40
    min_r = 0.12

    if attempt >= 3:
        # Final fallback: drop non-structural cosmetic round/chamfer so primary solid completes
        dropped = ops.pop(idx)
        return HealPlan(
            can_retry=True,
            strategy_name="round_bisect_downgrade",
            diagnosis=f"倒圆/倒角 '{lbl}' 连续两轮降级后仍受邻面曲率限制爆裂。",
            action_taken=f"第 {attempt} 轮外科切除装饰特征 '{dropped.get('label') or op_kind}'，保全主实体再生并记录手工补倒提示。",
            failed_op_index=idx,
            patched_ops=ops,
            warnings=[f"已自动跳过爆裂装饰特征 '{lbl}'，建议完成后检查局部邻边曲率。"],
        )

    changes: list[str] = []
    if isinstance(op.get("variable_radii"), list) and op["variable_radii"]:
        for pt in op["variable_radii"]:
            if isinstance(pt, dict) and isinstance(pt.get("radius_mm"), (int, float)):
                old_v = float(pt["radius_mm"])
                new_v = round(max(min_r, old_v * scale), 3)
                pt["radius_mm"] = new_v
        changes.append(f"variable_radii 按 {scale:.2f}x 缩放")
    for key in ("radius_mm", "distance_mm", "d1_mm", "d2_mm"):
        if isinstance(op.get(key), (int, float)):
            old_v = float(op[key])
            new_v = round(max(min_r, old_v * scale), 3)
            op[key] = new_v
            changes.append(f"{key}: {old_v:.3f} -> {new_v:.3f}mm")
    if attempt >= 2 and op.get("propagate") is not False:
        op["propagate"] = False
        changes.append("propagate=False（阻止链式传播爆裂）")

    if not changes:
        return HealPlan(
            can_retry=False,
            strategy_name="none",
            diagnosis=f"'{lbl}' 缺少可降级的半径/距离参数。",
            action_taken="无法自动缩放半径。",
            failed_op_index=idx,
        )
    return HealPlan(
        can_retry=True,
        strategy_name="round_bisect_downgrade",
        diagnosis=f"特征 '{lbl}' ({op_kind}) 半径超过局部边长/曲率承载极限导致再生失败。",
        action_taken=f"第 {attempt} 轮二分降级: {', '.join(changes)}。",
        failed_op_index=idx,
        patched_ops=ops,
    )


def _heal_shell(ops: list[dict[str, Any]], idx: int, attempt: int) -> HealPlan:
    op = ops[idx]
    lbl = str(op.get("label") or f"shell_{idx}")
    thick = float(op.get("thickness_mm", 1.4))

    if attempt == 1:
        new_t = round(max(MIN_WALL_MM, thick * 0.85), 3)
        if new_t < thick - 1e-4:
            op["thickness_mm"] = new_t
            if isinstance(op.get("spec_thicknesses"), list):
                for spec in op["spec_thicknesses"]:
                    if isinstance(spec, dict) and isinstance(spec.get("thickness_mm"), (int, float)):
                        spec["thickness_mm"] = round(max(MIN_WALL_MM, float(spec["thickness_mm"]) * 0.85), 3)
            return HealPlan(
                can_retry=True,
                strategy_name="shell_to_surface_offset",
                diagnosis=f"抽壳 '{lbl}' (T={thick}mm) 在高曲率/小圆角处发生内表面自交。",
                action_taken=f"第 1 轮先尝试收紧安全抽壳壁厚 {thick:.3f} -> {new_t:.3f}mm（守住 >= {MIN_WALL_MM}mm 红线）。",
                failed_op_index=idx,
                patched_ops=ops,
            )

    # Attempt >= 2 (or already at MIN_WALL_MM): replace fragile shell with surface_offset + surface_thicken
    target_faces = op.get("open_faces") or op.get("faces") or {"select": "face", "where": {"role": "outer"}, "cardinality": "many"}
    off_lbl = f"{lbl}_surf_off"
    offset_op: dict[str, Any] = {
        "op": "surface_offset",
        "label": off_lbl,
        "reference": target_faces,
        "distance_mm": round(max(MIN_WALL_MM, thick), 3),
        "side": "negative",
    }
    thicken_op: dict[str, Any] = {
        "op": "surface_thicken",
        "label": f"{lbl}_thicken",
        "reference": f"@{off_lbl}",
        "thickness_mm": round(max(MIN_WALL_MM, thick), 3),
        "side": "negative",
        "mode": "add",
    }
    ops[idx : idx + 1] = [offset_op, thicken_op]
    return HealPlan(
        can_retry=True,
        strategy_name="shell_to_surface_offset",
        diagnosis=f"常规实体抽壳 '{lbl}' 受局部尖角/小面自交阻断。",
        action_taken=f"自动降级为老工程师曲面成壳路线：surface_offset(@{off_lbl}) + surface_thicken(T={thick:.2f}mm)。",
        failed_op_index=idx,
        patched_ops=ops,
        warnings=[f"抽壳 '{lbl}' 已切换为真曲面偏移+加厚成壳路线，建议后续检查开口封边。"],
    )


def _heal_sketch_or_profile(ops: list[dict[str, Any]], idx: int, attempt: int) -> HealPlan:
    op = ops[idx]
    lbl = str(op.get("label") or f"op[{idx}]")
    tol_ladder = (0.002, 0.005, 0.01)
    new_tol = tol_ladder[min(attempt - 1, len(tol_ladder) - 1)]
    weld_tol = round(0.01 * attempt, 4)

    # Locate target sketch (either this op, inline profile, or referenced sketch op)
    target_idx = idx
    if op.get("op") != "sketch" and isinstance(op.get("sketch"), str):
        sk_ref = str(op["sketch"]).lstrip("@")
        for k in range(idx - 1, -1, -1):
            if ops[k].get("label") == sk_ref:
                target_idx = k
                break

    tgt = ops[target_idx]
    welded = 0
    actions: list[str] = []

    if isinstance(tgt.get("entities"), list):
        pre = weld_and_validate_sketch_entities(tgt["entities"], weld_tol_mm=weld_tol, auto_weld=True)
        tgt["entities"] = pre.entities
        welded += pre.welded_count
        if pre.welded_count > 0:
            actions.append(f"微米焊合 {pre.welded_count} 处缺口 (max={pre.max_welded_gap_mm:.5f}mm)")
    elif isinstance(tgt.get("profile"), dict) and isinstance(tgt["profile"].get("entities"), list):
        pre = weld_and_validate_sketch_entities(tgt["profile"]["entities"], weld_tol_mm=weld_tol, auto_weld=True)
        tgt["profile"]["entities"] = pre.entities
        welded += pre.welded_count
        if pre.welded_count > 0:
            actions.append(f"内联草图微米焊合 {pre.welded_count} 处缺口")

    old_tol = float(tgt.get("geometry_tolerance_mm", 0.001))
    if new_tol > old_tol:
        tgt["geometry_tolerance_mm"] = new_tol
        actions.append(f"geometry_tolerance_mm: {old_tol} -> {new_tol}mm")
    if target_idx != idx:
        op["geometry_tolerance_mm"] = new_tol

    if not actions and welded == 0:
        tgt["geometry_tolerance_mm"] = new_tol
        actions.append(f"显式设置 geometry_tolerance_mm={new_tol}mm")

    return HealPlan(
        can_retry=True,
        strategy_name="sketch_weld_and_tol",
        diagnosis=f"草图/截面 '{lbl}' 触发闭合微缺口或坐标求解容差拒收。",
        action_taken=f"第 {attempt} 轮草图外科修复: {', '.join(actions)}。",
        failed_op_index=target_idx,
        patched_ops=ops,
    )


def _heal_selector(
    ops: list[dict[str, Any]],
    idx: int,
    attempt: int,
    *,
    ambiguous: bool,
    candidates: list[dict[str, Any]],
) -> HealPlan:
    op = ops[idx]
    lbl = str(op.get("label") or f"op[{idx}]")
    touched = 0
    all_notes: list[str] = []
    for key in _SELECTOR_KEYS:
        val = op.get(key)
        if isinstance(val, dict):
            ch, notes = _relax_selector_dict(val, attempt=attempt, ambiguous_only=ambiguous, candidates=candidates)
            if ch:
                touched += 1
                all_notes.extend(notes)
        elif isinstance(val, list):
            for elem in val:
                if isinstance(elem, dict):
                    ch, notes = _relax_selector_dict(elem, attempt=attempt, ambiguous_only=ambiguous, candidates=candidates)
                    if ch:
                        touched += 1
                        all_notes.extend(notes)

    if touched == 0:
        return HealPlan(
            can_retry=False,
            strategy_name="none",
            diagnosis=f"'{lbl}' 发生选择器错误但未找到可放宽的语义 Selector v2 字段。",
            action_taken="无法自动修改选择器。",
            failed_op_index=idx,
            failed_label=str(op.get("label")) if isinstance(op.get("label"), str) else None,
            candidates=candidates,
        )
    detail_str = ", ".join(dict.fromkeys(all_notes)) if all_notes else "cardinality='many'"
    warns = (
        [f"'{lbl}' 已放宽或移除 role 过滤，请复核最终选中的边/面范围。"]
        if any("role=" in n for n in all_notes)
        else []
    )
    return HealPlan(
        can_retry=True,
        strategy_name="selector_relax_and_many",
        diagnosis=f"'{lbl}' 拓扑选择器触发 {'SELECTOR_AMBIGUOUS' if ambiguous else 'SELECTOR_NOT_FOUND'}。",
        action_taken=f"第 {attempt} 轮放宽 {touched} 处 Selector v2（{detail_str}）。",
        failed_op_index=idx,
        failed_label=str(op.get("label")) if isinstance(op.get("label"), str) else None,
        candidates=candidates,
        patched_ops=ops,
        warnings=warns,
    )


def _heal_draft(ops: list[dict[str, Any]], idx: int, attempt: int) -> HealPlan:
    op = ops[idx]
    lbl = str(op.get("label") or f"draft_{idx}")
    changes: list[str] = []

    if op.get("op") == "draft":
        for key in ("angle_deg", "angle2_deg"):
            if isinstance(op.get(key), (int, float)):
                old_a = float(op[key])
                sign = -1.0 if old_a < 0 else 1.0
                new_a = round(sign * max(0.5, abs(old_a) * 0.65), 3)
                if abs(new_a - old_a) > 1e-4:
                    op[key] = new_a
                    changes.append(f"{key}: {old_a} -> {new_a}deg")
        if attempt >= 2 and "split_by" not in op:
            op["split_by"] = "neutral"
            changes.append("启用 split_by='neutral' 分型双向拔模")
    elif isinstance(op.get("draft_angle"), (int, float)):
        old_a = float(op["draft_angle"])
        sign = -1.0 if old_a < 0 else 1.0
        new_a = round(sign * max(0.5, abs(old_a) * 0.65), 3)
        op["draft_angle"] = new_a
        changes.append(f"draft_angle: {old_a} -> {new_a}deg")

    if not changes:
        return HealPlan(
            can_retry=False,
            strategy_name="none",
            diagnosis=f"拔模特征 '{lbl}' 已处于最小角度 0.5° 且无法继续降级。",
            action_taken="停止自动重试，请人工检查邻面倒扣与分型面。",
            failed_op_index=idx,
        )
    return HealPlan(
        can_retry=True,
        strategy_name="draft_downgrade_or_split",
        diagnosis=f"拔模特征 '{lbl}' 因邻面夹角/跨分型线翻面导致再生失败。",
        action_taken=f"第 {attempt} 轮拔模外科修复: {', '.join(changes)}。",
        failed_op_index=idx,
        patched_ops=ops,
    )


def plan_surgical_heal(
    ops: list[dict[str, Any]],
    error_details: dict[str, Any],
    *,
    attempt: int = 1,
    max_attempts: int = 3,
    existing_history: list[dict[str, Any]] | None = None,
) -> HealPlan:
    """Synthesize a deterministic offline surgical patch for a failed modeling op batch."""
    _ = existing_history  # Reserved for future cross-tx parent-child surgical inspection
    if attempt > max_attempts or not ops:
        return HealPlan(
            can_retry=False,
            strategy_name="none",
            diagnosis=f"已达最大外科自愈轮次上限 ({max_attempts}) 或 op 列表为空。",
            action_taken="终止自愈并保留事务回滚状态。",
        )

    patched = copy.deepcopy(ops)
    idx = _resolve_failed_index(patched, error_details)
    if idx is None:
        return HealPlan(
            can_retry=False,
            strategy_name="none",
            diagnosis="无法定位失败操作索引。",
            action_taken="终止自愈。",
        )

    failed_op_name = str(patched[idx].get("op", ""))
    raw_lbl = patched[idx].get("label") or error_details.get("failed_label") or error_details.get("op_label")
    failed_label = str(raw_lbl) if isinstance(raw_lbl, str) and raw_lbl else None
    candidates = _extract_candidates(error_details)
    category = _classify_error(error_details, failed_op_name)

    plan: HealPlan
    if category == "ROUND_RADIUS_TOO_LARGE":
        plan = _heal_round_or_chamfer(patched, idx, attempt)
    elif category == "SHELL_SHARP_CORNER":
        plan = _heal_shell(patched, idx, attempt)
    elif category == "SKETCH_CONSTRAINT":
        plan = _heal_sketch_or_profile(patched, idx, attempt)
    elif category in ("SELECTOR_NOT_FOUND", "SELECTOR_AMBIGUOUS"):
        plan = _heal_selector(patched, idx, attempt, ambiguous=(category == "SELECTOR_AMBIGUOUS"), candidates=candidates)
    elif category == "DRAFT_FAILED":
        plan = _heal_draft(patched, idx, attempt)
    elif attempt == 1 and (
        isinstance(patched[idx].get("entities"), list)
        or (isinstance(patched[idx].get("profile"), dict) and isinstance(patched[idx]["profile"].get("entities"), list))
    ):
        plan = _heal_sketch_or_profile(patched, idx, attempt)
    else:
        plan = HealPlan(
            can_retry=False,
            strategy_name="none",
            diagnosis=f"未匹配可自动外科手术的错误类型 '{category}'（op[{idx}]={failed_op_name}）。",
            action_taken="拒绝盲目重试，返回原始诊断详情供人工/AI 调整建模策略。",
            failed_op_index=idx,
        )

    if plan.failed_label is None and failed_label is not None:
        plan = plan.model_copy(update={"failed_label": failed_label})
    if not plan.candidates and candidates:
        plan = plan.model_copy(update={"candidates": candidates})
    return plan
