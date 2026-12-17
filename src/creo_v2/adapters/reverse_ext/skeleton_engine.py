"""Master skeleton, 1:1 nominal caliper blueprint, tolerance engine, and confidence gate.

Zero heavy dependencies: uses Python standard library + PyYAML + domain models only.
"""

from __future__ import annotations

import math
import re
import uuid
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.reverse import (
    CRITICAL_BUCKETS,
    AnomalyAlert,
    AnomalyCode,
    ConfidenceTier,
    DimensionCriticality,
    DimensionProvenance,
    DimensionSource,
    MatingPairSpec,
    PartInventoryEntry,
    SkeletonDocument,
    VideoIngestDraft,
    detect_dimension_anomalies,
    merge_dimension_monotonic,
)
from creo_v2.domain.tolerances import (
    MATERIAL_SHRINKAGE_PCT,
    PLASTIC_TOLERANCE_TABLE,
    FitCategory,
    snap_to_nominal_mm,
)
from creo_v2.ports.reverse_engine import ReverseResult
from creo_v2.ports.workspace_store import WorkspaceStorePort

_SMALL_PREC_TOKENS = ("pin", "hole", "shaft", "boss", "bore", "dia", "screw")
_MOVING_JOINT_TOKENS = ("hinge", "joint", "pivot", "shaft", "axle", "stroke", "angle", "wheel")
_SNAP_WIN_MM = 0.06 + 1e-6


@dataclass(frozen=True)
class MatingToleranceGuidance:
    """Computed male/female target dimensions from the 4-category plastic tolerance table."""

    fit_category: FitCategory
    nominal_diameter_mm: float
    male_diameter_mm: float
    female_diameter_mm: float
    radial_clearance_mm: float
    axial_clearance_mm: float
    chamfer_mm: tuple[float, float]
    design_notes: str

    def to_compact_dict(self) -> dict[str, Any]:
        return {
            "cat": self.fit_category.value,
            "male_mm": round(self.male_diameter_mm, 3),
            "female_mm": round(self.female_diameter_mm, 3),
            "radial_mm": round(self.radial_clearance_mm, 3),
            "axial_mm": round(self.axial_clearance_mm, 3),
        }


@dataclass
class MergeReport:
    """Outcome of merging an untrusted draft into a SkeletonDocument."""

    skeleton: SkeletonDocument
    added_dimensions: list[str] = field(default_factory=list)
    updated_dimensions: list[str] = field(default_factory=list)
    protected_l1_dimensions: list[str] = field(default_factory=list)
    added_parts: list[str] = field(default_factory=list)
    added_mating_pairs: list[str] = field(default_factory=list)
    anomalies: list[AnomalyAlert] = field(default_factory=list)


def _err(msg: str, fix_hint: str | None = None) -> CreoV2Error:
    return CreoV2Error(ErrorCode.VALIDATION_ERROR, msg, stage="reverse", fix_hint=fix_hint)


def load_skeleton_yaml(path: Path) -> SkeletonDocument:
    """Load a SkeletonDocument from YAML, returning an empty default skeleton if absent."""
    if not path.exists():
        return SkeletonDocument()
    text = path.read_text(encoding="utf-8")
    if not text.strip():
        return SkeletonDocument()
    data = yaml.safe_load(text)
    if not isinstance(data, dict):
        raise _err(f"骨架文件 {path.name} 顶层必须是 YAML 映射。")
    try:
        return SkeletonDocument.model_validate(data)
    except Exception as exc:
        raise _err(f"解析骨架文件失败: {exc}") from exc


def save_skeleton_yaml(doc: SkeletonDocument, path: Path) -> Path:
    """Persist a SkeletonDocument cleanly to UTF-8 YAML."""
    path.parent.mkdir(parents=True, exist_ok=True)
    rendered = yaml.safe_dump(doc.model_dump(mode="json"), sort_keys=False, allow_unicode=True)
    path.write_text(rendered, encoding="utf-8")
    return path


def compute_mating_guidance(
    fit_category: FitCategory, nominal_diameter_mm: float, *,
    radial_override_mm: float | None = None, axial_override_mm: float | None = None,
) -> MatingToleranceGuidance:
    """Compute nominal male/female plastic mating sizes from the 4-class tolerance table."""
    if nominal_diameter_mm <= 0.0:
        raise _err(f"配合名义直径必须大于 0，当前为 {nominal_diameter_mm}。")
    spec = PLASTIC_TOLERANCE_TABLE[fit_category]
    radial = spec.default_radial_mm if radial_override_mm is None else radial_override_mm
    axial = spec.default_axial_mm if axial_override_mm is None else axial_override_mm
    female_dia = round(nominal_diameter_mm + 2.0 * radial, 3)
    if female_dia <= 0.1:
        raise _err(f"计算得到的母孔径 {female_dia}mm 过小，请检查公差覆写值。")
    return MatingToleranceGuidance(
        fit_category=fit_category, nominal_diameter_mm=nominal_diameter_mm,
        male_diameter_mm=round(nominal_diameter_mm, 3), female_diameter_mm=female_dia,
        radial_clearance_mm=radial, axial_clearance_mm=axial,
        chamfer_mm=spec.chamfer_mm, design_notes=spec.design_notes,
    )


def _is_small_precision_stl_dim(key: str, dim: DimensionProvenance) -> bool:
    if dim.source != DimensionSource.STL_SLICE or dim.value_mm >= 5.0:
        return False
    lower = key.lower()
    return dim.criticality == DimensionCriticality.CRITICAL_MATING or any(
        tok in lower for tok in _SMALL_PREC_TOKENS
    )


def run_anomaly_guards(
    skeleton: SkeletonDocument, *, chain_checks: list[tuple[str, list[str], float]] | None = None,
    extra_alerts: list[AnomalyAlert] | None = None,
) -> list[AnomalyAlert]:
    """Execute all 4 mandatory offline anomaly guards plus mating-pair envelope check."""
    alerts = detect_dimension_anomalies(skeleton.dimensions, parts=skeleton.parts, chain_checks=chain_checks)
    for pid, pair in skeleton.mating_pairs.items():
        for part_ref in (pair.male_part, pair.female_part):
            part = skeleton.parts.get(part_ref)
            if part and part.bbox_mm is not None and pair.nominal_diameter_mm > max(part.bbox_mm) * 1.15 + 1.0:
                alerts.append(AnomalyAlert(code=AnomalyCode.SANITY_OUTLIER, dim_key=f"mating_pair:{pid}", severity="error", message=f"配对 {pid} 直径 {pair.nominal_diameter_mm:.2f}mm 超过零件 {part_ref} 包络。", suggested_action="检查配对直径或归属零件。"))
                break
    if extra_alerts:
        alerts.extend(extra_alerts)
    seen: set[tuple[str, str, str]] = set()
    unique: list[AnomalyAlert] = []
    for a in alerts:
        sig = (a.code.value, a.dim_key, a.message)
        if sig not in seen:
            seen.add(sig)
            unique.append(a)
    return unique


def merge_draft_into_skeleton(
    skeleton: SkeletonDocument,
    draft: VideoIngestDraft,
    *,
    chain_checks: list[tuple[str, list[str], float]] | None = None,
) -> MergeReport:
    """Monotonically merge an untrusted VideoIngestDraft into a SkeletonDocument.

    Invariant: verified L1_HARD dimensions and verified mating pairs are NEVER overwritten
    by lower-authority sources; discrepancies emit anomaly alerts instead.
    """
    updated = skeleton.model_copy(deep=True)
    if updated.product_name == "toy_assembly" and draft.product_name:
        updated.product_name = draft.product_name

    added_parts: list[str] = []
    for entry in draft.parts:
        prev = updated.parts.get(entry.part_id)
        if prev is None:
            updated.parts[entry.part_id] = entry
            added_parts.append(entry.part_id)
        else:
            updated.parts[entry.part_id] = prev.model_copy(
                update={k: getattr(prev, k) or getattr(entry, k) for k in ("display_name", "bbox_mm", "nominal_wall_mm", "symmetry_pair_of", "asymmetry_notes")}
            )

    added_dims, updated_dims, protected_l1 = [], [], []
    merge_alerts: list[AnomalyAlert] = []

    for key, raw_dim in draft.dimensions.items():
        incoming = raw_dim.model_copy(deep=True)
        if incoming.source in (
            DimensionSource.ASTRA_VISION,
            DimensionSource.AUDIO_SPOKEN,
            DimensionSource.INFERRED,
        ):
            incoming = DimensionProvenance.model_validate(
                {**incoming.model_dump(mode="python"), "verified": False, "tier": None}
            )
        elif _is_small_precision_stl_dim(key, incoming):
            incoming = incoming.model_copy(update={"verified": False})

        existing_dim = updated.dimensions.get(key)
        merged_dim, alert = merge_dimension_monotonic(existing_dim, incoming, dim_key=key)
        if alert is not None:
            merge_alerts.append(alert)
        if existing_dim is None:
            added_dims.append(key)
        elif existing_dim.is_l1_verified and merged_dim is existing_dim:
            protected_l1.append(key)
        elif merged_dim != existing_dim:
            updated_dims.append(key)
        updated.dimensions[key] = merged_dim

    added_pairs: list[str] = []
    for pair in draft.mating_pairs:
        spec = PLASTIC_TOLERANCE_TABLE[pair.fit_category]
        sanitized = pair.model_copy(
            update={
                "verified": False,
                "radial_clearance_mm": (
                    spec.default_radial_mm if pair.radial_clearance_mm is None else pair.radial_clearance_mm
                ),
                "axial_clearance_mm": (
                    spec.default_axial_mm if pair.axial_clearance_mm is None else pair.axial_clearance_mm
                ),
            }
        )
        prev_pair = updated.mating_pairs.get(pair.pair_id)
        if prev_pair is None:
            updated.mating_pairs[pair.pair_id] = sanitized
            added_pairs.append(pair.pair_id)
        elif prev_pair.verified:
            if abs(prev_pair.nominal_diameter_mm - sanitized.nominal_diameter_mm) > 0.1:
                merge_alerts.append(AnomalyAlert(code=AnomalyCode.AUDIO_VISION_MISMATCH, dim_key=f"mating_pair:{pair.pair_id}", severity="warning", message=f"保留已核销配对 {pair.pair_id}，忽略低权威直径 Ø{sanitized.nominal_diameter_mm:.2f}mm。", suggested_action="确认是否需要卡尺更新。"))
        else:
            updated.mating_pairs[pair.pair_id] = sanitized

    anomalies = run_anomaly_guards(updated, chain_checks=chain_checks, extra_alerts=merge_alerts)
    updated.anomalies = anomalies
    return MergeReport(
        skeleton=updated, added_dimensions=sorted(added_dims), updated_dimensions=sorted(updated_dims),
        protected_l1_dimensions=sorted(protected_l1), added_parts=sorted(added_parts),
        added_mating_pairs=sorted(added_pairs), anomalies=anomalies,
    )


def build_review_checklist(
    skeleton: SkeletonDocument,
    *,
    max_items: int = 30,
    include_verified: bool = False,
) -> list[dict[str, Any]]:
    """Generate the 1-minute Critical Mating & Hard-Dimension Review Checklist (5 categories)."""
    anomaly_by_key: dict[str, list[str]] = {}
    for alert in skeleton.anomalies:
        anomaly_by_key.setdefault(alert.dim_key, []).append(alert.code.value)

    items: list[dict[str, Any]] = []
    seen: set[str] = set()

    def _add_dim(category: str, key: str, dim: DimensionProvenance, priority: int) -> None:
        if key in seen:
            return
        flags = anomaly_by_key.get(key, [])
        if not include_verified and dim.is_l1_verified and not flags:
            return
        seen.add(key)
        entry: dict[str, Any] = {
            "priority": priority,
            "category": category,
            "key": key,
            "value_mm": round(dim.value_mm, 3),
            "source": dim.source.value,
            "tier": (dim.tier or ConfidenceTier.L3_DRAFT).value,
            "verified": dim.verified,
            "action": "复测核销" if flags else ("补测升格 L1_HARD" if not dim.is_l1_verified else "已核销"),
        }
        if dim.evidence_ts:
            entry["evidence_ts"] = dim.evidence_ts
        if flags:
            entry["anomalies"] = sorted(set(flags))
        items.append(entry)

    for key in sorted(skeleton.dimensions):
        dim = skeleton.dimensions[key]
        if key in anomaly_by_key or dim.tier == ConfidenceTier.L3_DRAFT:
            _add_dim("flagged_or_draft", key, dim, 1)
        elif any(tok in key.lower() for tok in _MOVING_JOINT_TOKENS):
            _add_dim("moving_joint", key, dim, 2)
        elif dim.criticality == DimensionCriticality.CRITICAL_MATING:
            _add_dim("critical_mating", key, dim, 2)
        elif dim.criticality == DimensionCriticality.WALL_DRAFT:
            _add_dim("wall_draft", key, dim, 3)
        elif dim.criticality == DimensionCriticality.ENVELOPE:
            _add_dim("envelope", key, dim, 4)

    for pid in sorted(skeleton.mating_pairs):
        pair = skeleton.mating_pairs[pid]
        pkey, pflags = f"mating_pair:{pid}", anomaly_by_key.get(f"mating_pair:{pid}", [])
        if pkey in seen or (not include_verified and pair.verified and not pflags):
            continue
        seen.add(pkey)
        pentry: dict[str, Any] = {
            "priority": 2 if not pair.verified or pflags else 5,
            "category": "moving_joint" if pair.fit_category == FitCategory.MOVING_JOINT else "mating_pair",
            "key": pkey, "value_mm": round(pair.nominal_diameter_mm, 3),
            "center_xyz_mm": [round(v, 3) for v in pair.center_xyz_mm],
            "fit_category": pair.fit_category.value, "verified": pair.verified,
            "action": "核对孔/销并 confirm_mating_pairs" if not pair.verified else "已核销",
        }
        if pflags:
            pentry["anomalies"] = sorted(set(pflags))
        items.append(pentry)
    for alert in skeleton.anomalies:
        if alert.dim_key not in seen:
            seen.add(alert.dim_key)
            items.append({"priority": 1, "category": "flagged_or_draft", "key": alert.dim_key, "verified": False, "anomalies": [alert.code.value], "action": alert.suggested_action or "复测闭合链偏差"})

    items.sort(key=lambda it: (it["priority"], it["verified"], it["key"]))
    return [{k: v for k, v in it.items() if k != "priority"} for it in items[:max_items]]


def _parse_chain_checks(raw: Any) -> list[tuple[str, list[str], float]]:
    if raw is None:
        return []
    if not isinstance(raw, list):
        raise _err("chain_checks 必须为列表。")
    parsed: list[tuple[str, list[str], float]] = []
    for idx, entry in enumerate(raw):
        if isinstance(entry, dict):
            keys = entry.get("keys") or entry.get("member_keys")
            expected = entry.get("expected_total_mm")
            if not isinstance(keys, list) or not isinstance(expected, (int, float)):
                raise _err(f"chain_checks[{idx}] 缺少有效 keys 或 expected_total_mm。")
            parsed.append((str(entry.get("name", f"chain_{idx}")), [str(k) for k in keys], float(expected)))
        elif isinstance(entry, (list, tuple)) and len(entry) == 3:
            parsed.append((str(entry[0]), [str(k) for k in entry[1]], float(entry[2])))
        else:
            raise _err(f"无法解析 chain_checks[{idx}]。")
    return parsed


def _build_incoming_dimension(
    key: str, raw_spec: Any, *, source_is_molded_sample: bool, snap_step_mm: float
) -> DimensionProvenance:
    if isinstance(raw_spec, (int, float)):
        raw_val = float(raw_spec)
        return _promote_dim(None, raw_val, is_molded=source_is_molded_sample, snap_step=snap_step_mm, crit=DimensionCriticality.ENVELOPE)
    if not isinstance(raw_spec, dict):
        raise _err(f"尺寸 {key!r} 定义必须为数值或字典。")
    data = dict(raw_spec)
    try:
        source = DimensionSource(data.get("source", DimensionSource.CALIPER.value))
    except ValueError as exc:
        raise _err(f"尺寸 {key!r} 的来源不在 5 级枚举中。") from exc
    raw_val_in = data.get("raw_value_mm", data.get("value_mm"))
    if not isinstance(raw_val_in, (int, float)):
        raise _err(f"尺寸 {key!r} 缺少合法 value_mm 数值。")
    raw_f = float(raw_val_in)
    should_snap = bool(data.pop("snap_nominal", source == DimensionSource.CALIPER))
    if should_snap and ("value_mm" not in raw_spec or (source == DimensionSource.CALIPER and "raw_value_mm" not in raw_spec)):
        value_mm = snap_to_nominal_mm(raw_f, step_mm=snap_step_mm, is_molded_sample=source_is_molded_sample, snap_window_mm=_SNAP_WIN_MM)
    else:
        value_mm = float(data.get("value_mm", raw_f))

    verified = bool(data.get("verified", source == DimensionSource.CALIPER))
    crit = DimensionCriticality(data.get("criticality", DimensionCriticality.ENVELOPE.value))
    if source == DimensionSource.STL_SLICE and value_mm < 5.0 and (
        crit == DimensionCriticality.CRITICAL_MATING or any(t in key.lower() for t in _SMALL_PREC_TOKENS)
    ):
        verified = False
    try:
        return DimensionProvenance(
            value_mm=value_mm, raw_value_mm=round(raw_f, 4), source=source, tier=data.get("tier"),
            confidence=float(data.get("confidence", 1.0 if source == DimensionSource.CALIPER else 0.8)),
            verified=verified, evidence_ts=data.get("evidence_ts"), criticality=crit,
            part_id=data.get("part_id"), is_diameter=data.get("is_diameter"),
            screen_value_mm=data.get("screen_value_mm"), audio_value_mm=data.get("audio_value_mm"), notes=data.get("notes"),
        )
    except Exception as exc:
        raise _err(f"尺寸 {key!r} 校验失败: {exc}") from exc


def _promote_dim(
    cur: DimensionProvenance | None, measured: float, *, is_molded: bool, snap_step: float,
    is_dia: bool | None = None, crit: DimensionCriticality | None = None,
) -> DimensionProvenance:
    snapped = snap_to_nominal_mm(measured, step_mm=snap_step, is_molded_sample=is_molded, snap_window_mm=_SNAP_WIN_MM)
    return DimensionProvenance(
        value_mm=snapped, raw_value_mm=round(measured, 4), source=DimensionSource.CALIPER,
        tier=ConfidenceTier.L1_HARD, confidence=1.0, verified=True,
        evidence_ts=cur.evidence_ts if cur else None,
        criticality=crit or (cur.criticality if cur else DimensionCriticality.CRITICAL_MATING),
        part_id=cur.part_id if cur else None,
        is_diameter=is_dia if is_dia is not None else (cur.is_diameter if cur else None),
        notes=cur.notes if cur else None,
    )


def apply_caliper_blueprint(store: WorkspaceStorePort, inputs: dict[str, Any]) -> ReverseResult:
    """Create/update .creo_v2/skeleton.yaml with 1:1 nominal dimensions & checklist promotion."""
    if inputs.get("apply_shrinkage") is True:
        raise _err("严禁对 3D 模型放大缩水率！全套模型必须按 1:1 成品名义尺寸建模。", "缩水率仅记录在工程 BOM 中。")
    sf = inputs.get("scale_factor")
    if sf is not None and not math.isclose(float(sf), 1.0, abs_tol=1e-6):
        raise _err(f"禁止非 1:1 放缩建模 (scale_factor={sf})；主骨架锁定 1:1 成品名义尺寸。")

    is_molded = bool(inputs.get("source_is_molded_sample", True))
    snap_step = float(inputs.get("snap_step_mm", 0.1))
    chain_checks = _parse_chain_checks(inputs.get("chain_checks"))
    skeleton = store.load_skeleton().model_copy(deep=True)
    for fname in ("product_name", "symmetry_plane", "parting_plane"):
        if isinstance(v := inputs.get(fname), str) and v.strip():
            setattr(skeleton, fname, v.strip()[:80])

    if (raw_parts := inputs.get("parts")) is not None:
        if not isinstance(raw_parts, (dict, list, tuple)):
            raise _err("parts 必须为列表或字典。")
        for p_raw in raw_parts.values() if isinstance(raw_parts, dict) else raw_parts:
            entry = PartInventoryEntry.model_validate(p_raw)
            skeleton.parts[entry.part_id] = entry

    merge_alerts: list[AnomalyAlert] = []
    promoted: list[str] = []
    protected_l1: list[str] = []

    if (raw_dims := inputs.get("dimensions")) is not None:
        if not isinstance(raw_dims, dict):
            raise _err("dimensions 必须为映射字典。")
        for key, spec in raw_dims.items():
            incoming = _build_incoming_dimension(str(key), spec, source_is_molded_sample=is_molded, snap_step_mm=snap_step)
            existing = skeleton.dimensions.get(str(key))
            merged, alert = merge_dimension_monotonic(existing, incoming, dim_key=str(key))
            if alert is not None:
                merge_alerts.append(alert)
            if existing is not None and existing.is_l1_verified and merged is existing:
                protected_l1.append(str(key))
            skeleton.dimensions[str(key)] = merged

    for key_raw in inputs.get("confirm_keys") or []:
        key = str(key_raw)
        if key not in skeleton.dimensions:
            raise _err(f"待核销尺寸 {key!r} 不存在于 skeleton.yaml。")
        cur = skeleton.dimensions[key]
        skeleton.dimensions[key] = _promote_dim(
            cur, cur.value_mm, is_molded=is_molded, snap_step=snap_step,
            is_dia=True if cur.is_diameter is None else cur.is_diameter,
            crit=cur.criticality,
        )
        promoted.append(key)

    for key_raw, val_raw in (inputs.get("verify_dimensions") or {}).items():
        key = str(key_raw)
        measured = float(val_raw["value_mm"]) if isinstance(val_raw, dict) else float(val_raw)
        is_dia = val_raw.get("is_diameter") if isinstance(val_raw, dict) and "is_diameter" in val_raw else None
        crit = DimensionCriticality(val_raw["criticality"]) if isinstance(val_raw, dict) and "criticality" in val_raw else None
        skeleton.dimensions[key] = _promote_dim(
            skeleton.dimensions.get(key), measured, is_molded=is_molded, snap_step=snap_step, is_dia=is_dia, crit=crit
        )
        promoted.append(key)

    mating_guidances: dict[str, dict[str, Any]] = {}
    if (raw_pairs := inputs.get("mating_pairs")) is not None:
        for pair_raw in raw_pairs.values() if isinstance(raw_pairs, dict) else raw_pairs:
            pair = MatingPairSpec.model_validate(pair_raw)
            g = compute_mating_guidance(pair.fit_category, pair.nominal_diameter_mm, radial_override_mm=pair.radial_clearance_mm, axial_override_mm=pair.axial_clearance_mm)
            skeleton.mating_pairs[pair.pair_id] = pair.model_copy(update={"radial_clearance_mm": g.radial_clearance_mm, "axial_clearance_mm": g.axial_clearance_mm})
            mating_guidances[pair.pair_id] = g.to_compact_dict()

    for pid_raw in inputs.get("confirm_mating_pairs") or []:
        pid = str(pid_raw)
        if pid not in skeleton.mating_pairs:
            raise _err(f"待核销配对 {pid!r} 不存在于 skeleton.yaml。")
        skeleton.mating_pairs[pid] = skeleton.mating_pairs[pid].model_copy(update={"verified": True})
        promoted.append(f"mating_pair:{pid}")

    anomalies = run_anomaly_guards(skeleton, chain_checks=chain_checks, extra_alerts=merge_alerts)
    skeleton.anomalies = anomalies
    skeleton_path = store.save_skeleton(skeleton)
    checklist = build_review_checklist(skeleton)
    can_export, blockers = skeleton.can_export_factory_package()

    summary: dict[str, Any] = {
        "scale_policy": skeleton.scale_policy, "source_is_molded_sample": is_molded,
        "parts_count": len(skeleton.parts), "dimensions_count": len(skeleton.dimensions),
        "mating_pairs_count": len(skeleton.mating_pairs), "promoted_count": len(promoted),
        "unverified_critical_count": len(blockers), "factory_package_ready": can_export,
    }
    if protected_l1:
        summary["protected_l1_count"] = len(protected_l1)
    if inputs.get("include_tolerance_table"):
        summary["tolerance_categories"] = [c.value for c in PLASTIC_TOLERANCE_TABLE]
        summary["material_shrinkage_pct"] = dict(MATERIAL_SHRINKAGE_PCT)
    if mating_guidances and len(mating_guidances) <= 4:
        summary["mating_guidance"] = mating_guidances

    warnings = [
        f"STL 精密孔/销 {k} (Ø{d.value_mm:.2f}mm < 5mm) 仍需卡尺核销。"
        for k, d in skeleton.dimensions.items()
        if _is_small_precision_stl_dim(k, d) and not d.verified
    ]
    next_step = (
        "全部关键尺寸已核销 L1_HARD，可进入 creo_model / factory_package。"
        if can_export
        else f"仍有 {len(blockers)} 项未核销关键尺寸，请用 confirm_keys/verify_dimensions 升格。"
    )
    return ReverseResult(
        ok=True, mode="caliper_blueprint", status="ok", summary=summary,
        skeleton_path=str(skeleton_path), review_checklist=checklist,
        anomalies=anomalies, warnings=warnings, next_step=next_step,
    )


_FEEDBACK_SPLIT_RE = re.compile(r"[，,；;。\n]+")
_FEEDBACK_NUM_RE = re.compile(r"([+-]?\d+(?:\.\d+)?)\s*(?:mm|毫米)?", re.IGNORECASE)
_CAT_KEYWORDS: tuple[tuple[FitCategory, tuple[str, ...]], ...] = (
    (FitCategory.PRESS_FIT_PIN, ("压筋", "紧配", "过盈", "press")),
    (FitCategory.MOVING_JOINT, ("铰链", "关节", "转轴", "旋转", "活动", "hinge", "joint")),
    (FitCategory.SHELL_LIP_GROOVE, ("止口", "壳缝", "侧扣", "卡扣", "扣合", "分型", "lip", "groove", "snap")),
    (FitCategory.LOCATING_PIN, ("定位销", "插销", "定位柱", "销孔", "销子", "销", "boss", "pin")),
)
_LOC_HINTS: tuple[tuple[str, tuple[str, ...]], ...] = (
    ("fl", ("前左", "左前")),
    ("fr", ("前右", "右前")),
    ("rl", ("后左", "左后")),
    ("rr", ("后右", "右后")),
)


def parse_fit_feedback_text(
    text: str,
    skeleton: SkeletonDocument,
    *,
    default_pair_id: str | None = None,
    default_category: str | None = None,
) -> list[dict[str, Any]]:
    """Parse spoken SLA try-fit feedback (e.g. '前左定位销偏紧 0.05mm，止口偏松 0.03mm') into structured deltas."""
    clauses = [c.strip() for c in _FEEDBACK_SPLIT_RE.split(text) if c.strip()]
    parsed: list[dict[str, Any]] = []
    pair_ids_by_len = sorted(skeleton.mating_pairs.keys(), key=len, reverse=True)

    for clause in clauses:
        low = clause.lower()
        is_axial = any(k in low for k in ("顶死", "顶住", "底隙", "轴向", "合不拢", "axial"))
        is_tight = any(k in low for k in ("紧", "装不进", "插不进", "卡死", "过盈", "顶死", "顶住", "合不拢", "tight"))
        is_loose = any(k in low for k in ("松", "晃", "松动", "脱扣", "间隙大", "loose"))
        if not (is_tight or is_loose):
            continue

        num_m = _FEEDBACK_NUM_RE.search(clause)
        mag = abs(float(num_m.group(1))) if num_m else (0.10 if is_axial else 0.03)
        signed = mag if is_tight else -mag

        # Match explicit pair_id first, then location-qualified category pair, then fit_category
        matched_pid = next((pid for pid in pair_ids_by_len if pid.lower() in low), None)
        matched_cat: FitCategory | None = None
        if matched_pid is None:
            for cat, kws in _CAT_KEYWORDS:
                if any(kw in low for kw in kws):
                    matched_cat = cat
                    break
            loc_tag = next((tag for tag, kws in _LOC_HINTS if any(kw in low for kw in kws)), None)
            if loc_tag:
                cands = [
                    pid
                    for pid, p in skeleton.mating_pairs.items()
                    if loc_tag in pid.lower() and (matched_cat is None or p.fit_category == matched_cat)
                ]
                if len(cands) == 1:
                    matched_pid = cands[0]
            if matched_pid is None and matched_cat is not None:
                same_cat = [pid for pid, p in skeleton.mating_pairs.items() if p.fit_category == matched_cat]
                if len(same_cat) == 1:
                    matched_pid = same_cat[0]

        entry: dict[str, Any] = {
            "delta_axial_mm" if is_axial else "delta_radial_mm": round(signed, 3),
            "note": clause[:60],
        }
        if matched_pid is not None:
            entry["pair_id"] = matched_pid
        elif matched_cat is not None:
            entry["fit_category"] = matched_cat.value
        elif default_pair_id is not None:
            entry["pair_id"] = default_pair_id
        elif default_category is not None:
            entry["fit_category"] = default_category
        else:
            continue
        parsed.append(entry)
    return parsed


def _resolve_part_target(skeleton: SkeletonDocument, part_id: str) -> str:
    """Resolve real workspace relative path from skeleton.parts[part_id].file_ref, falling back safely."""
    entry = skeleton.parts.get(part_id) or skeleton.parts.get(part_id.lower())
    if entry is not None and entry.file_ref:
        return entry.file_ref
    return f"parts/{part_id}.prt"


def _parse_feat_dim_binding(raw: str | None, default_feature: str, default_dim_index: int) -> dict[str, Any]:
    if raw and ":" in raw:
        feat, sym = raw.split(":", 1)
        out: dict[str, Any] = {"feature": feat.strip()}
        if sym.strip():
            out["symbol"] = sym.strip()
        return out
    return {"feature": raw.strip() if raw else default_feature, "dim_index": default_dim_index}


def build_fit_feedback_plan_yaml(
    skeleton: SkeletonDocument,
    affected_pair_ids: list[str],
    affected_categories: list[FitCategory],
    *,
    pair_deltas: dict[str, tuple[float, float]] | None = None,
) -> str:
    """Generate an executable in-place modify_dim creo_model tuning YAML plan (never stacks duplicate macros)."""
    part_ops: dict[str, list[dict[str, Any]]] = {}
    verified_pairs: list[str] = []
    deltas = pair_deltas or {}

    target_pairs: dict[str, MatingPairSpec] = {}
    for pid in affected_pair_ids:
        if pid in skeleton.mating_pairs:
            target_pairs[pid] = skeleton.mating_pairs[pid]
    for pid, pair in skeleton.mating_pairs.items():
        if pair.fit_category in affected_categories:
            target_pairs.setdefault(pid, pair)

    for pid in sorted(target_pairs):
        pair = target_pairs[pid]
        verified_pairs.append(pid)
        spec = PLASTIC_TOLERANCE_TABLE[pair.fit_category]
        rad = spec.default_radial_mm if pair.radial_clearance_mm is None else pair.radial_clearance_mm
        ax = spec.default_axial_mm if pair.axial_clearance_mm is None else pair.axial_clearance_mm
        dr, da = deltas.get(pid, (0.0, 0.0))
        fmap = pair.feature_dim_map

        if pair.fit_category == FitCategory.SHELL_LIP_GROOVE:
            if abs(dr) > 1e-6 or abs(da) < 1e-6:
                m_bind = _parse_feat_dim_binding(fmap.get("male_lip"), f"{pid}_lip_outer", 0)
                part_ops.setdefault(pair.male_part, []).append({
                    "op": "modify_dim",
                    "label": f"fit_{pid}_male_radial",
                    **m_bind,
                    "delta_mm": round(-2.0 * dr, 3) if abs(dr) > 1e-6 else 0.0,
                    "clearance_mm": round(rad, 3),
                    "pair_id": pid,
                })
            if abs(da) > 1e-6 or abs(dr) < 1e-6:
                f_bind = _parse_feat_dim_binding(fmap.get("female_groove"), f"{pid}_groove_step", 0)
                part_ops.setdefault(pair.female_part, []).append({
                    "op": "modify_dim",
                    "label": f"fit_{pid}_female_axial",
                    **f_bind,
                    "delta_mm": round(da, 3),
                    "axial_gap_mm": round(ax, 3),
                    "pair_id": pid,
                })
        else:
            # In-place modify female socket bore diameter (and blind depth if axial feedback given)
            female_dia = round(pair.nominal_diameter_mm + (0.02 if pair.fit_category == FitCategory.PRESS_FIT_PIN else 2.0 * rad), 3)
            if abs(dr) > 1e-6 or abs(da) < 1e-6:
                f_dia_bind = _parse_feat_dim_binding(fmap.get("female_dia"), f"{pid}_socket_hole", 0)
                part_ops.setdefault(pair.female_part, []).append({
                    "op": "modify_dim",
                    "label": f"fit_{pid}_female_dia",
                    **f_dia_bind,
                    "value_mm": female_dia,
                    "delta_mm": round(2.0 * dr, 3),
                    "radial_clearance_mm": round(rad, 3),
                    "pair_id": pid,
                })
                if pair.fit_category == FitCategory.PRESS_FIT_PIN:
                    m_dia_bind = _parse_feat_dim_binding(fmap.get("male_dia"), f"{pid}_pin", 0)
                    male_env_dia = round(pair.nominal_diameter_mm - 2.0 * rad, 3)
                    part_ops.setdefault(pair.male_part, []).append({
                        "op": "modify_dim",
                        "label": f"fit_{pid}_male_crush",
                        **m_dia_bind,
                        "value_mm": male_env_dia,
                        "delta_mm": round(-2.0 * dr, 3),
                        "radial_clearance_mm": round(rad, 3),
                        "pair_id": pid,
                    })
            if abs(da) > 1e-6:
                f_dep_bind = _parse_feat_dim_binding(fmap.get("female_depth"), f"{pid}_socket_hole", 1)
                part_ops.setdefault(pair.female_part, []).append({
                    "op": "modify_dim",
                    "label": f"fit_{pid}_female_depth",
                    **f_dep_bind,
                    "delta_mm": round(da, 3),
                    "axial_gap_mm": round(ax, 3),
                    "pair_id": pid,
                })

    batch_calls = [
        {"target": _resolve_part_target(skeleton, pid), "part_id": pid, "ops": ops}
        for pid, ops in sorted(part_ops.items())
    ]
    plan_doc: dict[str, Any] = {
        "fit_feedback_plan": {
            "version": "2.2",
            "strategy": "in_place_modify_dim",
            "skeleton_ref": ".creo_v2/skeleton.yaml",
            "batch_creo_model_calls": batch_calls,
            "tolerance_overrides": skeleton.tolerance_overrides,
            "post_verify": [
                {"tool": "creo_assemble", "verify_mating_pairs": verified_pairs, "check_interference": True},
                {"tool": "creo_render", "mode": "section"},
            ],
        }
    }
    return yaml.safe_dump(plan_doc, sort_keys=False, allow_unicode=True)


def apply_fit_feedback(store: WorkspaceStorePort, inputs: dict[str, Any]) -> ReverseResult:
    """Apply SLA prototype try-fit deltas (structured or spoken Chinese) and emit batch creo_model YAML plan."""
    skeleton = store.load_skeleton().model_copy(deep=True)
    raw_adjustments = inputs.get("adjustments")
    feedback_text = inputs.get("feedback_text")

    adjustments: list[dict[str, Any]] = []
    if isinstance(feedback_text, str) and feedback_text.strip():
        adjustments.extend(parse_fit_feedback_text(feedback_text, skeleton))
    if raw_adjustments is not None:
        if not isinstance(raw_adjustments, list):
            raise _err("adjustments 必须为字典列表。")
        for idx, item in enumerate(raw_adjustments):
            if not isinstance(item, dict):
                raise _err(f"adjustments[{idx}] 必须为字典。")
            if isinstance(item.get("feedback_text"), str) and "delta_radial_mm" not in item and "delta_axial_mm" not in item:
                sub = parse_fit_feedback_text(
                    str(item["feedback_text"]),
                    skeleton,
                    default_pair_id=str(item["pair_id"]) if isinstance(item.get("pair_id"), str) else None,
                    default_category=str(item["fit_category"]) if isinstance(item.get("fit_category"), str) else None,
                )
                adjustments.extend(sub)
            else:
                adjustments.append(item)

    if not adjustments:
        raise _err("fit_feedback 需要非空 adjustments 列表或可解析的 feedback_text。", '示例: {"feedback_text": "前左定位销偏紧 0.05mm，止口偏松 0.03mm"}')

    applied: list[dict[str, Any]] = []
    affected_pairs: list[str] = []
    affected_cats: list[FitCategory] = []
    pair_deltas: dict[str, tuple[float, float]] = {}

    for idx, item in enumerate(adjustments):
        delta_r = float(item.get("delta_radial_mm", 0.0))
        delta_a = float(item.get("delta_axial_mm", 0.0))
        if abs(delta_r) > 1.0 or abs(delta_a) > 2.0:
            raise _err(f"adjustments[{idx}] 单次微调幅度超界 (|r|<=1.0, |a|<=2.0)。")

        pair_id = item.get("pair_id")
        cat_raw = item.get("fit_category")
        if isinstance(pair_id, str) and pair_id in skeleton.mating_pairs:
            pair = skeleton.mating_pairs[pair_id]
            spec = PLASTIC_TOLERANCE_TABLE[pair.fit_category]
            new_r = round((spec.default_radial_mm if pair.radial_clearance_mm is None else pair.radial_clearance_mm) + delta_r, 3)
            new_a = round(max(0.0, (spec.default_axial_mm if pair.axial_clearance_mm is None else pair.axial_clearance_mm) + delta_a), 3)
            skeleton.mating_pairs[pair_id] = pair.model_copy(
                update={"radial_clearance_mm": new_r, "axial_clearance_mm": new_a}
            )
            skeleton.tolerance_overrides[pair_id] = {"radial_clearance_mm": new_r, "axial_clearance_mm": new_a}
            applied.append({"target": pair_id, "radial_mm": new_r, "axial_mm": new_a})
            affected_pairs.append(pair_id)
            prev_dr, prev_da = pair_deltas.get(pair_id, (0.0, 0.0))
            pair_deltas[pair_id] = (round(prev_dr + delta_r, 3), round(prev_da + delta_a, 3))
        elif isinstance(cat_raw, str):
            try:
                cat = FitCategory(cat_raw)
            except ValueError as exc:
                raise _err(f"未知 fit_category: {cat_raw!r}") from exc
            spec = PLASTIC_TOLERANCE_TABLE[cat]
            prev = skeleton.tolerance_overrides.get(cat.value, {})
            new_r = round(prev.get("radial_clearance_mm", spec.default_radial_mm) + delta_r, 3)
            new_a = round(max(0.0, prev.get("axial_clearance_mm", spec.default_axial_mm) + delta_a), 3)
            skeleton.tolerance_overrides[cat.value] = {"radial_clearance_mm": new_r, "axial_clearance_mm": new_a}
            # Propagate category-level adjustment to matching mating_pairs without per-pair overrides
            for pid, pair in skeleton.mating_pairs.items():
                if pair.fit_category == cat and pid not in skeleton.tolerance_overrides:
                    skeleton.mating_pairs[pid] = pair.model_copy(
                        update={"radial_clearance_mm": new_r, "axial_clearance_mm": new_a}
                    )
                    prev_dr, prev_da = pair_deltas.get(pid, (0.0, 0.0))
                    pair_deltas[pid] = (round(prev_dr + delta_r, 3), round(prev_da + delta_a, 3))
            applied.append({"target": cat.value, "radial_mm": new_r, "axial_mm": new_a})
            affected_cats.append(cat)
        else:
            raise _err(f"adjustments[{idx}] 必须指定已存在的 pair_id 或合法 fit_category。")

    skeleton_path = store.save_skeleton(skeleton)
    plan_yaml = build_fit_feedback_plan_yaml(skeleton, affected_pairs, affected_cats, pair_deltas=pair_deltas)
    plan_id = f"fit_plan_{uuid.uuid4().hex[:8]}"
    artifact_path = store.save_ingest_artifact(
        plan_id,
        {"plan_yaml": plan_yaml, "applied": applied, "affected_pairs": sorted(set(affected_pairs))},
    )

    try:
        rel_skel = skeleton_path.resolve().relative_to(store.root_dir().resolve()).as_posix()
    except ValueError:
        rel_skel = str(skeleton_path)
    try:
        rel_art = artifact_path.resolve().relative_to(store.root_dir().resolve()).as_posix()
    except ValueError:
        rel_art = str(artifact_path)

    inline_plan = plan_yaml if len(plan_yaml.encode("utf-8")) <= 750 else None
    return ReverseResult(
        ok=True, mode="fit_feedback", status="ok",
        summary={
            "adjusted_count": len(applied),
            "applied": applied[:6],
            "affected_pairs": sorted(set(affected_pairs)),
            "plan_ready": True,
        },
        skeleton_path=rel_skel,
        ingest_artifact_path=rel_art,
        sketch_yaml=inline_plan,
        next_step="已原子更新骨架公差并生成批量 creo_model 调参计划 YAML，请执行调参并复跑剖面/干涉校验。",
    )


def summarize_unverified_critical(skeleton: SkeletonDocument) -> dict[str, Any]:
    """Summarize L1_HARD / L2_SOFT / L3_DRAFT breakdown for compact receipts."""
    counts = {tier.value: 0 for tier in ConfidenceTier}
    verified_c = unverified_c = 0
    for dim in skeleton.dimensions.values():
        counts[(dim.tier or ConfidenceTier.L3_DRAFT).value] += 1
        if dim.criticality in CRITICAL_BUCKETS:
            if dim.is_l1_verified:
                verified_c += 1
            else:
                unverified_c += 1
    return {"tiers": counts, "verified_critical": verified_c, "unverified_critical": unverified_c}
