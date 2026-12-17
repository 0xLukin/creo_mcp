"""AssembleService: multi-level nested assembly, three-tier interference matrix, and mating_pairs verification."""

from __future__ import annotations

import json
import math
import threading
import time
from collections import defaultdict
from pathlib import Path
from typing import Any

from creo_v2.application.job_manager import (
    DEFAULT_BACKGROUND_TIMEOUT_SECONDS,
    DEFAULT_SYNC_BUDGET_SECONDS,
    JobManager,
)
from creo_v2.application.tx_common import (
    acquire_write_lock_and_checkpoint,
    check_create_or_revision,
    check_idempotency_lock_and_baseline,
    check_idempotency_only,
    commit_entry,
    escalate_unknown_outcome,
    request_digest,
    rollback_or_escalate,
)
from creo_v2.compiler import preflight_assembly_interferences
from creo_v2.domain.dfm_rules import INTENT_INTERFERENCE_MAX_MM3, MOVING_JOINT_MIN_CLEARANCE_MM
from creo_v2.domain.errors import CreoV2Error, ErrorCode, RollbackStatus
from creo_v2.domain.models import ModelRef
from creo_v2.domain.reverse import MatingPairSpec
from creo_v2.domain.tolerances import FitCategory
from creo_v2.ports.creo_engine import (
    AssembledComponent,
    ClearanceItem,
    CreoEnginePort,
    InterferenceItem,
    InterferenceSummary,
    TransformSequenceResult,
)
from creo_v2.ports.media import ProgressCallback
from creo_v2.ports.workspace_store import ModelIndexEntry, WorkspaceStorePort

CORE_ASM_ACTIONS = frozenset({"place", "remove", "snapshot"})
PRE_CORE_EXT_ACTIONS = frozenset({"create_skeleton", "skeleton_create"})
EXT_ASM_ACTIONS = frozenset(
    {
        "create_skeleton",
        "skeleton_create",
        "publish_geom",
        "copy_geom",
        "simprep",
        "famtable",
        "exploded_view",
        "transform_sequence",
    }
)
VALID_ACTIONS = CORE_ASM_ACTIONS | EXT_ASM_ACTIONS
VALID_CONSTRAINT_TYPES = frozenset(
    {"default", "csys", "mate", "align", "pin", "slider", "cylinder", "cylindrical", "ball", "planar"}
)
VALID_JOINT_TYPES = frozenset({"pin", "slider", "cylinder", "cylindrical", "ball", "planar"})
VALID_SNAPSHOT_OPS = frozenset({"create", "apply", "update", "delete", "list"})
COAXIAL_TOL_MM = 0.01
AXIS_COS_TOL = math.cos(math.radians(0.5))
MAX_ASM_ENVELOPE_BYTES = 1_536


def _norm_part(name: str) -> str:
    base = name.replace("\\", "/").rsplit("/", 1)[-1].lower()
    for ext in (".prt", ".asm"):
        if ext in base:
            base = base.split(ext, 1)[0]
    return base


def _pair_key(a: str, b: str) -> tuple[str, str]:
    na, nb = _norm_part(a), _norm_part(b)
    return (na, nb) if na <= nb else (nb, na)


def _inst_key(name: str, path: list[int]) -> str:
    base = _norm_part(name)
    return f"{base}@{'/'.join(str(x) for x in path)}" if path else base


def _inst_pair_key(a: str, pa: list[int], b: str, pb: list[int]) -> tuple[str, str]:
    ka, kb = _inst_key(a, pa), _inst_key(b, pb)
    return (ka, kb) if ka <= kb else (kb, ka)


def _json_bytes(obj: dict[str, Any]) -> int:
    return len(json.dumps(obj, ensure_ascii=False, separators=(",", ":")).encode("utf-8"))


def _transform_point(m: list[list[float]], pt: tuple[float, float, float]) -> tuple[float, float, float]:
    """Apply Creo ProMatrix row-major transform: [x, y, z, 1] * M (translation in row 3)."""
    x, y, z = pt
    return (
        x * m[0][0] + y * m[1][0] + z * m[2][0] + m[3][0],
        x * m[0][1] + y * m[1][1] + z * m[2][1] + m[3][1],
        x * m[0][2] + y * m[1][2] + z * m[2][2] + m[3][2],
    )


def _transform_vec(m: list[list[float]], vec: tuple[float, float, float]) -> tuple[float, float, float]:
    """Rotate direction vector by Creo ProMatrix row-major 3x3 upper-left block."""
    x, y, z = vec
    vx = x * m[0][0] + y * m[1][0] + z * m[2][0]
    vy = x * m[0][1] + y * m[1][1] + z * m[2][1]
    vz = x * m[0][2] + y * m[1][2] + z * m[2][2]
    mag = math.sqrt(vx * vx + vy * vy + vz * vz) or 1.0
    return (vx / mag, vy / mag, vz / mag)


def _coaxial_distance_mm(
    p1: tuple[float, float, float], a1: tuple[float, float, float], p2: tuple[float, float, float]
) -> float:
    dx, dy, dz = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
    proj = dx * a1[0] + dy * a1[1] + dz * a1[2]
    rx, ry, rz = dx - proj * a1[0], dy - proj * a1[1], dz - proj * a1[2]
    return math.sqrt(rx * rx + ry * ry + rz * rz)


def _validate_actions(actions: list[dict[str, Any]], *, has_sweep: bool = False) -> None:
    if not isinstance(actions, list) or (not actions and not has_sweep):
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            "'actions' must be a non-empty list (unless kinematic_sweep or transform_sequence is set).",
            stage="offline_compile",
        )
    for idx, act in enumerate(actions):
        if not isinstance(act, dict):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Action[{idx}] must be an object.", stage="offline_compile", op_index=idx)
        kind = act.get("action")
        if kind not in VALID_ACTIONS:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Action[{idx}] invalid action '{kind}'. Allowed: {', '.join(sorted(VALID_ACTIONS))}.",
                stage="offline_compile", op_index=idx,
            )
        if kind == "place":
            if not isinstance(act.get("component"), str) or not str(act["component"]).strip():
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Action[{idx}] 'place' requires 'component'.", stage="offline_compile", op_index=idx)
            for c_idx, c in enumerate(act.get("constraints", [])):
                if not isinstance(c, dict) or c.get("type") not in VALID_CONSTRAINT_TYPES:
                    raise CreoV2Error(
                        ErrorCode.VALIDATION_ERROR,
                        f"Action[{idx}].constraints[{c_idx}] invalid type; allowed: {', '.join(sorted(VALID_CONSTRAINT_TYPES))}.",
                        stage="offline_compile", op_index=idx,
                    )
            joint = act.get("joint")
            if joint is not None:
                if not isinstance(joint, dict) or joint.get("type") not in VALID_JOINT_TYPES:
                    raise CreoV2Error(
                        ErrorCode.VALIDATION_ERROR,
                        f"Action[{idx}].joint requires type in {', '.join(sorted(VALID_JOINT_TYPES))}.",
                        stage="offline_compile", op_index=idx,
                    )
                lo, hi = joint.get("min_limit"), joint.get("max_limit")
                if isinstance(lo, (int, float)) and isinstance(hi, (int, float)) and float(lo) > float(hi):
                    raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Action[{idx}].joint min_limit ({lo}) > max_limit ({hi}).", stage="offline_compile", op_index=idx)
        elif kind == "snapshot":
            sop = act.get("op", "list")
            if sop not in VALID_SNAPSHOT_OPS:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Action[{idx}] invalid snapshot op '{sop}'. Allowed: {', '.join(sorted(VALID_SNAPSHOT_OPS))}.", stage="offline_compile", op_index=idx)
            if sop != "list" and (not isinstance(act.get("name"), str) or not str(act["name"]).strip()):
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Action[{idx}] snapshot op '{sop}' requires 'name'.", stage="offline_compile", op_index=idx)
        elif kind == "copy_geom":
            if not isinstance(act.get("source"), str) or not str(act["source"]).strip():
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Action[{idx}] 'copy_geom' requires 'source'.", stage="offline_compile", op_index=idx)
        elif kind == "transform_sequence":
            _validate_transform_sequence(act)


def _validate_transform_sequence(seq: dict[str, Any]) -> None:
    if not isinstance(seq, dict):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "'transform_sequence' must be an object.", stage="offline_compile")
    stages = seq.get("stages")
    if not isinstance(stages, list) or not stages:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "transform_sequence requires non-empty 'stages' list.", stage="offline_compile")
    for s_idx, st in enumerate(stages):
        if not isinstance(st, dict) or not isinstance(st.get("joints"), list) or not st["joints"]:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"transform_sequence.stages[{s_idx}] requires non-empty 'joints'.", stage="offline_compile")
        for j_idx, jt in enumerate(st["joints"]):
            if not isinstance(jt, dict):
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"stages[{s_idx}].joints[{j_idx}] must be an object.", stage="offline_compile")
            has_tgt = bool(str(jt.get("instance_name") or "").strip()) or (isinstance(jt.get("comp_path"), list) and len(jt["comp_path"]) > 0)
            if not has_tgt:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"stages[{s_idx}].joints[{j_idx}] requires 'instance_name' or 'comp_path'.", stage="offline_compile")
            step = jt.get("step", 15.0)
            if isinstance(step, bool) or not isinstance(step, (int, float)) or float(step) <= 0:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"stages[{s_idx}].joints[{j_idx}] 'step' must be > 0.", stage="offline_compile")


def _suggest_clearance_pockets(seq_res: TransformSequenceResult) -> list[dict[str, Any]]:
    """Convert transform_sequence collision centroids into ready-to-use macro:clearance_pocket params."""
    suggestions: list[dict[str, Any]] = []
    seen_pairs: set[tuple[str, str]] = set()
    for col in seq_res.collisions:
        if str(col.get("status", "FAIL")).upper() == "PASS":
            continue
        p1 = str(col.get("part_1") or col.get("instance_1") or "part_a")
        p2 = str(col.get("part_2") or col.get("instance_2") or "part_b")
        pk = _pair_key(p1, p2)
        if pk in seen_pairs:
            continue
        seen_pairs.add(pk)
        vol = max(0.2, float(col.get("volume_mm3", 1.0) or 1.0))
        span = round(min(25.0, max(3.0, (vol ** (1.0 / 3.0)) * 2.2 + 1.0)), 2)
        depth = round(min(6.0, max(0.6, (vol ** (1.0 / 3.0)) * 0.8 + 0.3)), 2)
        cent = col.get("centroid_mm")
        center = (
            [round(float(cent[0]), 2), round(float(cent[1]), 2), round(float(cent[2]), 2)]
            if isinstance(cent, (list, tuple)) and len(cent) == 3
            else [0.0, 0.0, 0.0]
        )
        suggestions.append({
            "target_part": p1,
            "colliding_part": p2,
            "stage": str(col.get("stage") or ""),
            "macro": {
                "op": "macro:clearance_pocket",
                "label": f"clr_{_norm_part(p2)[:12]}",
                "collision_point": center,
                "width_mm": span,
                "height_mm": span,
                "depth_mm": depth,
                "fillet_mm": 0.5,
                "clearance_margin_mm": 0.3,
            },
        })
    return suggestions


def _validate_kinematic_sweep(sweep: dict[str, Any]) -> None:
    if not isinstance(sweep, dict):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "'kinematic_sweep' must be an object.", stage="offline_compile")
    has_target = (
        (isinstance(sweep.get("instance_name"), str) and bool(str(sweep["instance_name"]).strip()))
        or (isinstance(sweep.get("comp_path"), list) and len(sweep["comp_path"]) > 0)
    )
    if not has_target:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "kinematic_sweep requires non-empty 'instance_name' or 'comp_path'.", stage="offline_compile")
    step = sweep.get("step", 15.0)
    if isinstance(step, bool) or not isinstance(step, (int, float)) or float(step) <= 0:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "kinematic_sweep 'step' must be > 0.", stage="offline_compile")
    start, end = sweep.get("start", 0.0), sweep.get("end", 180.0)
    if not isinstance(start, (int, float)) or not isinstance(end, (int, float)):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "kinematic_sweep 'start' and 'end' must be numeric.", stage="offline_compile")


def _evaluate_interference_matrix(
    raw: InterferenceSummary, allowlist: list[dict[str, Any]] | None
) -> tuple[str, int, int, list[dict[str, Any]]]:
    """Enforce blueprint 5.4 three-tier interference rules (FAIL / PASS_WITH_INTENT / PASS) without dropping rows."""
    allow_map: dict[tuple[str, str], tuple[float, str]] = {}
    for entry in allowlist or []:
        pair = entry.get("pair")
        if isinstance(pair, (list, tuple)) and len(pair) == 2:
            cap = min(float(entry.get("max_volume_mm3", INTENT_INTERFERENCE_MAX_MM3)), INTENT_INTERFERENCE_MAX_MM3)
            allow_map[_pair_key(str(pair[0]), str(pair[1]))] = (cap, str(entry.get("reason") or "allowed_intent"))

    failed_cnt, intent_cnt = 0, 0
    all_rows: list[dict[str, Any]] = []
    for item in raw.items:
        pk = _pair_key(item.part_1, item.part_2)
        allowed = allow_map.get(pk)
        if item.status.upper() == "ERROR":
            verdict = "FAIL"
            failed_cnt += 1
        elif allowed is not None and item.volume_mm3 <= allowed[0] + 1e-6:
            verdict = "PASS_WITH_INTENT"
            intent_cnt += 1
        else:
            verdict = "FAIL"
            failed_cnt += 1
        row: dict[str, Any] = {
            "pair": [item.part_1, item.part_2],
            "vol_mm3": round(item.volume_mm3, 4),
            "status": verdict,
        }
        if item.comp_path_1 or item.comp_path_2:
            row["paths"] = [item.comp_path_1, item.comp_path_2]
        if verdict == "PASS_WITH_INTENT" and allowed is not None:
            row["reason"] = allowed[1][:40]
        all_rows.append(row)

    # Sort FAIL items first so compact previews always surface critical collisions first.
    all_rows.sort(key=lambda r: (0 if r["status"] == "FAIL" else 1, -float(r["vol_mm3"])))
    overall = "FAIL" if failed_cnt > 0 else ("PASS_WITH_INTENT" if intent_cnt > 0 else "PASS")
    return overall, failed_cnt, intent_cnt, all_rows


def _resolve_candidates(
    token: str,
    by_instance: dict[str, list[AssembledComponent]],
    by_model: dict[str, list[AssembledComponent]],
) -> list[AssembledComponent]:
    key = token.strip().lower()
    if key in by_instance:
        return by_instance[key]
    norm = _norm_part(token)
    if norm in by_instance:
        return by_instance[norm]
    return by_model.get(norm, [])


def _coax_metrics(
    male_c: AssembledComponent, fem_c: AssembledComponent, spec: MatingPairSpec
) -> tuple[bool, float]:
    if not (
        male_c.transform_4x4 and fem_c.transform_4x4
        and len(male_c.transform_4x4) == 4 and len(fem_c.transform_4x4) == 4
    ):
        return True, 0.0
    mp = _transform_point(male_c.transform_4x4, spec.center_xyz_mm)
    fp = _transform_point(fem_c.transform_4x4, spec.center_xyz_mm)
    ma = _transform_vec(male_c.transform_4x4, spec.axis)
    fa = _transform_vec(fem_c.transform_4x4, spec.axis)
    dot = abs(ma[0] * fa[0] + ma[1] * fa[1] + ma[2] * fa[2])
    coax_err = _coaxial_distance_mm(mp, ma, fp)
    return (dot >= AXIS_COS_TOL and coax_err < COAXIAL_TOL_MM), coax_err


def _verify_mating_pairs(
    requested_ids: list[str],
    mating_pairs: dict[str, MatingPairSpec],
    components: list[AssembledComponent],
    intf_items: list[InterferenceItem],
    clearances: list[ClearanceItem],
    allowlist: list[dict[str, Any]] | None,
) -> tuple[str, list[dict[str, Any]]]:
    """Verify coaxiality (<0.01mm), multi-instance resolution, and tolerance compliance without overwriting duplicates."""
    target_ids = sorted(mating_pairs) if requested_ids == ["*"] else requested_ids

    by_instance: dict[str, list[AssembledComponent]] = defaultdict(list)
    by_model: dict[str, list[AssembledComponent]] = defaultdict(list)
    for c in components:
        if c.instance_name:
            by_instance[c.instance_name.strip().lower()].append(c)
        by_model[_norm_part(c.model_name)].append(c)

    intf_by_inst: dict[tuple[str, str], float] = {}
    intf_by_pair: dict[tuple[str, str], float] = {}
    for i in intf_items:
        if i.comp_path_1 or i.comp_path_2:
            ik = _inst_pair_key(i.part_1, i.comp_path_1, i.part_2, i.comp_path_2)
            intf_by_inst[ik] = max(intf_by_inst.get(ik, 0.0), i.volume_mm3)
        pk = _pair_key(i.part_1, i.part_2)
        intf_by_pair[pk] = max(intf_by_pair.get(pk, 0.0), i.volume_mm3)

    clr_by_inst: dict[tuple[str, str], float] = {}
    clr_by_pair: dict[tuple[str, str], float] = {}
    for clr in clearances:
        if clr.comp_path_1 or clr.comp_path_2:
            ik = _inst_pair_key(clr.part_1, clr.comp_path_1, clr.part_2, clr.comp_path_2)
            clr_by_inst[ik] = min(clr_by_inst.get(ik, clr.clearance_mm), clr.clearance_mm)
        pk = _pair_key(clr.part_1, clr.part_2)
        clr_by_pair[pk] = min(clr_by_pair.get(pk, clr.clearance_mm), clr.clearance_mm)

    allow_pairs = {
        _pair_key(str(e["pair"][0]), str(e["pair"][1]))
        for e in (allowlist or [])
        if isinstance(e.get("pair"), (list, tuple)) and len(e["pair"]) == 2
    }

    checks: list[dict[str, Any]] = []
    any_fail = False
    for pid in target_ids:
        spec = mating_pairs.get(pid)
        if spec is None:
            any_fail = True
            checks.append({"pair_id": pid, "status": "FAIL", "issue": "pair_not_in_skeleton"})
            continue
        male_cands = _resolve_candidates(spec.male_part, by_instance, by_model)
        fem_cands = _resolve_candidates(spec.female_part, by_instance, by_model)
        if not male_cands or not fem_cands:
            any_fail = True
            checks.append({"pair_id": pid, "status": "FAIL", "issue": "missing_component"})
            continue

        # Multi-instance aware pairing: evaluate all (male, female) candidate instances and pick best coaxial match.
        best_pair: tuple[AssembledComponent, AssembledComponent, bool, float] | None = None
        for mc in male_cands:
            for fc in fem_cands:
                if mc.comp_id_path and fc.comp_id_path and mc.comp_id_path == fc.comp_id_path:
                    continue
                ok_coax, err_mm = _coax_metrics(mc, fc, spec)
                if best_pair is None or (ok_coax and not best_pair[2]) or (ok_coax == best_pair[2] and err_mm < best_pair[3]):
                    best_pair = (mc, fc, ok_coax, err_mm)
        if best_pair is None:
            best_pair = (male_cands[0], fem_cands[0], *_coax_metrics(male_cands[0], fem_cands[0], spec))

        male_c, fem_c, ok_coax, coax_err = best_pair
        if not ok_coax:
            any_fail = True
            checks.append({
                "pair_id": pid, "status": "FAIL", "coax_mm": round(coax_err, 4),
                "instances": [male_c.instance_name or male_c.model_name, fem_c.instance_name or fem_c.model_name],
                "issue": "coaxial_drift",
            })
            continue

        ik = _inst_pair_key(male_c.model_name, male_c.comp_id_path, fem_c.model_name, fem_c.comp_id_path)
        pk = _pair_key(male_c.model_name, fem_c.model_name)
        vol = intf_by_inst[ik] if ik in intf_by_inst else intf_by_pair.get(pk, 0.0)
        if vol > 0.0 and not (pk in allow_pairs and vol <= INTENT_INTERFERENCE_MAX_MM3 + 1e-6):
            any_fail = True
            checks.append({"pair_id": pid, "status": "FAIL", "vol_mm3": round(vol, 4), "issue": "illegal_interference"})
            continue
        clr_val = clr_by_inst[ik] if ik in clr_by_inst else clr_by_pair.get(pk)
        if spec.fit_category == FitCategory.MOVING_JOINT and clr_val is not None and clr_val < MOVING_JOINT_MIN_CLEARANCE_MM - 1e-6:
            any_fail = True
            checks.append({"pair_id": pid, "status": "FAIL", "clr_mm": round(clr_val, 4), "issue": "tight_moving_joint"})
            continue
        checks.append({"pair_id": pid, "status": "PASS", "coax_mm": round(coax_err, 4)})

    checks.sort(key=lambda c: 0 if c["status"] == "FAIL" else 1)
    return ("FAIL" if any_fail else "PASS"), checks


def _fit_assemble_envelope(
    compact: dict[str, Any],
    all_intf: list[dict[str, Any]],
    all_mp: list[dict[str, Any]] | None,
    all_placed: list[str],
    all_removed: list[str],
    all_snaps: list[str],
) -> tuple[dict[str, Any], bool]:
    """Pack as many items (FAIL first) as fit within 1,536 bytes; return (payload, was_truncated)."""
    truncated = False
    out = dict(compact)
    out["changes"] = {"placed": all_placed[:8], "removed": all_removed[:8]}
    if len(all_placed) > 8 or len(all_removed) > 8:
        truncated = True
    if all_snaps:
        out["snapshots"] = all_snaps[:8]
        if len(all_snaps) > 8:
            truncated = True

    # Fit interference items dynamically under budget (FAIL items already sorted first).
    intf_selected: list[dict[str, Any]] = []
    for row in all_intf:
        slim = {k: v for k, v in row.items() if k != "paths"}
        out["interference"]["items"] = [*intf_selected, slim]
        if _json_bytes(out) <= MAX_ASM_ENVELOPE_BYTES - 96:
            intf_selected.append(slim)
        else:
            truncated = True
            break
    out["interference"]["items"] = intf_selected
    if len(intf_selected) < len(all_intf):
        out["interference"]["total_items"] = len(all_intf)
        truncated = True

    if all_mp is not None and "mating_pairs" in out:
        mp_selected: list[dict[str, Any]] = []
        for chk in all_mp:
            out["mating_pairs"]["checks"] = [*mp_selected, chk]
            if _json_bytes(out) <= MAX_ASM_ENVELOPE_BYTES - 64:
                mp_selected.append(chk)
            else:
                truncated = True
                break
        out["mating_pairs"]["checks"] = mp_selected
        if len(mp_selected) < len(all_mp):
            out["mating_pairs"]["total_checks"] = len(all_mp)
            truncated = True

    return out, truncated


class AssembleService:
    """Atomic multi-level assembly orchestrator with three-tier interference and mating_pairs verification."""

    def __init__(
        self,
        engine: CreoEnginePort,
        store: WorkspaceStorePort,
        jobs: JobManager,
        *,
        sync_budget_s: float = DEFAULT_SYNC_BUDGET_SECONDS,
        native_timeout_s: float = DEFAULT_BACKGROUND_TIMEOUT_SECONDS,
    ) -> None:
        self._engine = engine
        self._store = store
        self._jobs = jobs
        self._sync_budget_s = sync_budget_s
        self._native_timeout_s = max(native_timeout_s, sync_budget_s + 30.0)

    def execute_assemble(
        self, *, target: str | dict[str, Any] | ModelRef, actions: list[dict[str, Any]] | None = None,
        create: bool = False, expected_revision: int | None = None, idempotency_key: str | None = None,
        check_interference: bool = True, interference_allowlist: list[dict[str, Any]] | None = None,
        verify_mating_pairs: list[str] | None = None, kinematic_sweep: dict[str, Any] | None = None,
        transform_sequence: dict[str, Any] | None = None,
        preflight: dict[str, Any] | None = None,
        progress_cb: ProgressCallback | None = None,
    ) -> dict[str, Any]:
        started = time.monotonic()
        if progress_cb is not None:
            try:
                progress_cb("validating", 0.1)
            except Exception:
                pass
        ref = ModelRef.parse(target, default_type="assembly")
        act_list = list(actions or [])

        if isinstance(preflight, dict) and isinstance(preflight.get("instances"), list):
            allow_pairs: list[list[str]] = []
            raw_pf_allow = preflight.get("allowlist") or interference_allowlist or []
            for al in raw_pf_allow:
                if isinstance(al, dict) and isinstance(al.get("pair"), (list, tuple)) and len(al["pair"]) == 2:
                    allow_pairs.append([str(al["pair"][0]), str(al["pair"][1])])
                elif isinstance(al, (list, tuple)) and len(al) == 2:
                    allow_pairs.append([str(al[0]), str(al[1])])
            pf_rep = preflight_assembly_interferences(
                preflight["instances"],
                clearance_min_mm=float(preflight.get("clearance_min_mm", 0.05)),
                allowlist=allow_pairs or None,
                max_pairs=int(preflight.get("max_pairs", 200)),
            )
            pf_dict = pf_rep.model_dump(mode="json")
            rpath = self._store.save_report(f"asm_preflight_{ref.model_name}", {"target": ref.ref, **pf_dict})
            try:
                rel_pf = rpath.resolve().relative_to(self._store.root_dir().resolve()).as_posix()
            except ValueError:
                rel_pf = str(rpath)
            preflight_only = bool(preflight.get("dry_run", False)) or (
                not act_list and not create and kinematic_sweep is None and transform_sequence is None
            )
            if preflight_only:
                pf_payload: dict[str, Any] = {
                    "ok": pf_rep.ok,
                    "preflight_only": True,
                    "model": {"ref": ref.ref},
                    "instances": pf_rep.instance_count,
                    "collisions_count": len(pf_rep.collisions),
                    "low_clearances_count": len(pf_rep.low_clearances),
                    "suggested_shifts": dict(list(pf_rep.suggested_shifts.items())[:8]),
                    "clearance_pockets": len(pf_rep.clearance_pocket_suggestions),
                    "report_path": rel_pf,
                    "elapsed_ms": pf_rep.elapsed_ms,
                }
                while _json_bytes(pf_payload) > MAX_ASM_ENVELOPE_BYTES and pf_payload["suggested_shifts"]:
                    last_k = next(reversed(pf_payload["suggested_shifts"]))
                    pf_payload["suggested_shifts"].pop(last_k, None)
                return pf_payload
            if bool(preflight.get("block_on_collision", False)) and not pf_rep.ok:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"Offline 3D assembly preflight blocked {len(pf_rep.collisions)} collision(s) before Creo execution.",
                    stage="assembly_preflight",
                    fix_hint="Apply suggested_shifts from preflight report before re-running creo_assemble.",
                    details={"collisions": len(pf_rep.collisions), "suggested_shifts": dict(list(pf_rep.suggested_shifts.items())[:4]), "report_path": rel_pf},
                )

        if kinematic_sweep is not None:
            _validate_kinematic_sweep(kinematic_sweep)
        if transform_sequence is not None:
            _validate_transform_sequence(transform_sequence)
        _validate_actions(act_list, has_sweep=(kinematic_sweep is not None or transform_sequence is not None))

        core_actions = [a for a in act_list if a.get("action") in CORE_ASM_ACTIONS]
        ext_actions = [a for a in act_list if a.get("action") in EXT_ASM_ACTIONS]
        if transform_sequence is not None:
            ext_actions.append({"action": "transform_sequence", **transform_sequence})

        # Pure extension / kinematic-sequence mode (no place/remove/snapshot/create) runs directly without v2_assemble rewrite
        if not core_actions and kinematic_sweep is None and not create and ext_actions:
            return self._jobs.run_with_progress(
                "creo_assemble_ext",
                lambda report, cancel_ev: self._run_extension_only(
                    ref=ref, ext_actions=ext_actions, allowlist=interference_allowlist,
                    started=started, report=report, cancel_event=cancel_ev,
                ),
                sync_budget_s=self._sync_budget_s,
                progress_cb=progress_cb,
            )

        entry = self._store.get_model_entry(ref)
        req_sha = request_digest({
            "ref": ref.normalized_key, "create": create, "expected_revision": expected_revision,
            "actions": act_list, "check_interference": check_interference,
            "allowlist": interference_allowlist or [], "verify_mating_pairs": verify_mating_pairs or [],
            "kinematic_sweep": kinematic_sweep or {}, "transform_sequence": transform_sequence or {},
        })
        if (cached := check_idempotency_only(entry=entry, idempotency_key=idempotency_key, req_sha=req_sha)) is not None:
            return cached
        check_create_or_revision(ref=ref, create=create, expected_revision=expected_revision, engine=self._engine, store=self._store)
        check_idempotency_lock_and_baseline(
            ref=ref, entry=entry, create=create, expected_revision=expected_revision,
            idempotency_key=idempotency_key, req_sha=req_sha, engine=self._engine,
        )

        return self._jobs.run_with_progress(
            "creo_assemble",
            lambda report, cancel_ev: self._run_locked(
                ref=ref, entry=entry, create=create, actions=core_actions, ext_actions=ext_actions,
                check_interference=check_interference,
                allowlist=interference_allowlist, verify_mating_pairs=verify_mating_pairs,
                kinematic_sweep=kinematic_sweep, idempotency_key=idempotency_key,
                request_sha256=req_sha, started=started, report=report, cancel_event=cancel_ev,
            ),
            sync_budget_s=self._sync_budget_s,
            progress_cb=progress_cb,
        )

    def _resolve_workspace_path(self, raw_path: str, *, field_name: str = "path") -> Path:
        """Resolve relative paths against workspace_root and block traversal/UNC escapes."""
        cleaned = raw_path.strip()
        if not cleaned or cleaned.startswith("\\\\") or cleaned.startswith("//"):
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Invalid or unsafe {field_name}: {raw_path!r}",
                stage="validate_path",
            )
        p = Path(cleaned)
        if ".." in p.parts:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Path traversal ('..') is forbidden in {field_name}: {raw_path!r}",
                stage="validate_path",
            )
        if p.is_absolute():
            return p.resolve()
        ws_root = self._store.root_dir().resolve()
        candidate = (ws_root / p).resolve()
        try:
            candidate.relative_to(ws_root)
        except ValueError as exc:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"{field_name} escapes workspace root: {raw_path!r}",
                stage="validate_path",
            ) from exc
        return candidate

    def _resolve_ext_work_dir(self, act: dict[str, Any], default_dir: Path) -> str:
        raw_wd = act.get("work_dir")
        if isinstance(raw_wd, str) and raw_wd.strip():
            wd = self._resolve_workspace_path(raw_wd, field_name="work_dir")
            wd.mkdir(parents=True, exist_ok=True)
            return str(wd)
        default_dir.mkdir(parents=True, exist_ok=True)
        return str(default_dir)

    def _dispatch_ext_actions(
        self,
        *,
        ref: ModelRef,
        ext_actions: list[dict[str, Any]],
        allowlist: list[dict[str, Any]] | None,
        report: ProgressCallback,
    ) -> tuple[list[dict[str, Any]], dict[str, Any] | None, list[dict[str, Any]]]:
        """Dispatch Phase 2/3 skeleton, simprep, famtable, exploded_view, and transform_sequence actions."""
        asm_abs = self._store.resolve_model_path(ref)
        asm_dir = asm_abs.parent
        asm_target = ModelRef.parse(str(asm_abs), default_type="assembly")
        ext_summaries: list[dict[str, Any]] = []
        seq_summary: dict[str, Any] | None = None
        full_details: list[dict[str, Any]] = []

        for idx, act in enumerate(ext_actions):
            kind = str(act.get("action"))
            report(f"ext_{kind}", min(0.90, 0.55 + 0.30 * ((idx + 1) / max(1, len(ext_actions)))))
            if kind in ("create_skeleton", "skeleton_create"):
                skel_wdir = self._resolve_ext_work_dir(act, asm_dir)
                tmpl_path = (
                    str(self._resolve_workspace_path(str(act["template_path"]), field_name="template_path"))
                    if act.get("template_path")
                    else None
                )
                res_sk = self._engine.skeleton_create(
                    asm_target,
                    skeleton_name=str(act["skeleton_name"]) if act.get("skeleton_name") else None,
                    datums=act.get("datums"),
                    parameters=act.get("parameters"),
                    template_path=tmpl_path,
                    overwrite=bool(act.get("overwrite", False)),
                    save=bool(act.get("save", True)),
                    work_dir=skel_wdir,
                )
                ext_summaries.append({
                    "action": "create_skeleton", "skeleton": res_sk.skeleton_model,
                    "track": res_sk.track, "is_creo_skeleton": res_sk.is_creo_skeleton,
                })
                full_details.append(res_sk.model_dump(mode="json"))
            elif kind == "publish_geom":
                src_ref = ModelRef.parse(str(act.get("target") or act.get("source") or ref.ref), default_type="part")
                src_abs = self._store.resolve_model_path(src_ref)
                pg_wdir = self._resolve_ext_work_dir(act, src_abs.parent)
                res_pg = self._engine.publish_geom(
                    ModelRef.parse(str(src_abs), default_type=src_ref.model_type),
                    name=str(act.get("name", "PUB_GEOM_1")),
                    refs=act.get("refs") or [], save=bool(act.get("save", True)), work_dir=pg_wdir,
                )
                ext_summaries.append({
                    "action": "publish_geom", "target": src_ref.ref,
                    "feature": res_pg.feature_name, "refs": res_pg.refs_published,
                })
                full_details.append(res_pg.model_dump(mode="json"))
            elif kind == "copy_geom":
                dst_ref = ModelRef.parse(str(act.get("target") or ref.ref), default_type="part")
                dst_abs = self._store.resolve_model_path(dst_ref)
                cg_wdir = self._resolve_ext_work_dir(act, dst_abs.parent)
                src_raw = str(act["source"])
                src_parsed = ModelRef.parse(src_raw, default_type="part")
                if src_parsed.is_path:
                    src_resolved = str(self._store.resolve_model_path(src_parsed))
                else:
                    cand_in_asm = asm_dir / src_parsed.filename
                    src_resolved = str(cand_in_asm) if cand_in_asm.is_file() else src_raw
                asm_raw = act.get("assembly")
                asm_resolved = (
                    str(self._store.resolve_model_path(ModelRef.parse(str(asm_raw), default_type="assembly")))
                    if asm_raw
                    else str(asm_abs)
                )
                res_cg = self._engine.copy_geom(
                    ModelRef.parse(str(dst_abs), default_type=dst_ref.model_type),
                    source=src_resolved,
                    assembly=asm_resolved,
                    publish_geom=str(act["publish_geom"]) if act.get("publish_geom") else None,
                    refs=act.get("refs"),
                    name=str(act.get("name", "COPY_GEOM_1")),
                    dependency=str(act.get("dependency", "automatic")),
                    enforce_skeleton_dag=bool(act.get("enforce_skeleton_dag", True)),
                    save=bool(act.get("save", True)),
                    work_dir=cg_wdir,
                )
                ext_summaries.append({
                    "action": "copy_geom", "target": dst_ref.ref,
                    "feature": res_cg.feature_name, "dag": res_cg.dag_audit,
                })
                full_details.append(res_cg.model_dump(mode="json"))
            elif kind == "simprep":
                sr_wdir = self._resolve_ext_work_dir(act, asm_dir)
                res_sr = self._engine.simprep(
                    asm_target,
                    action=str(act.get("op") or act.get("simprep_action") or "list"),
                    name=str(act["name"]) if act.get("name") else None,
                    default_rule=str(act.get("default_rule", "include")),
                    rules=act.get("rules"),
                    exclude_parts=act.get("exclude_parts"),
                    graphics_parts=act.get("graphics_parts"),
                    geometry_parts=act.get("geometry_parts"),
                    master_parts=act.get("master_parts"),
                    activate=bool(act.get("activate", False)),
                    save=bool(act.get("save", True)),
                    work_dir=sr_wdir,
                )
                ext_summaries.append({
                    "action": "simprep", "op": res_sr.action,
                    "active_rep": res_sr.active_rep, "reps_count": len(res_sr.representations),
                })
                full_details.append(res_sr.model_dump(mode="json"))
            elif kind == "famtable":
                ft_ref = ModelRef.parse(str(act.get("target") or ref.ref))
                ft_abs = self._store.resolve_model_path(ft_ref)
                ft_wdir = self._resolve_ext_work_dir(act, ft_abs.parent)
                ft_out_dir: str | None = None
                if act.get("output_dir"):
                    ft_out_p = self._resolve_workspace_path(str(act["output_dir"]), field_name="output_dir")
                    ft_out_p.mkdir(parents=True, exist_ok=True)
                    ft_out_dir = str(ft_out_p)
                res_ft = self._engine.famtable(
                    ModelRef.parse(str(ft_abs), default_type=ft_ref.model_type),
                    action=str(act.get("op") or act.get("famtable_action") or "list"),
                    instance_name=str(act["instance_name"]) if act.get("instance_name") else None,
                    values=act.get("values"),
                    output_dir=ft_out_dir,
                    save_instance=bool(act.get("save_instance", False)),
                    save=bool(act.get("save", True)),
                    work_dir=ft_wdir,
                )
                ext_summaries.append({
                    "action": "famtable", "op": res_ft.action,
                    "instances_count": len(res_ft.instances), "retrieved": res_ft.retrieved_model,
                })
                full_details.append(res_ft.model_dump(mode="json"))
            elif kind == "exploded_view":
                ex_wdir = self._resolve_ext_work_dir(act, asm_dir)
                ex_out_dir: str | None = None
                if act.get("output_dir"):
                    ex_out_p = self._resolve_workspace_path(str(act["output_dir"]), field_name="output_dir")
                    ex_out_p.mkdir(parents=True, exist_ok=True)
                    ex_out_dir = str(ex_out_p)
                res_ex = self._engine.exploded_view(
                    asm_target,
                    action=str(act.get("op") or act.get("explode_action") or "render"),
                    state_name=str(act.get("state_name", "EXPLODED_V2")),
                    explode_factor=float(act.get("explode_factor", 1.5)),
                    axis_bias=act.get("axis_bias"),
                    custom_offsets=act.get("custom_offsets"),
                    output_dir=ex_out_dir,
                    view=str(act.get("view", "iso")),
                    views=act.get("views"),
                    save=bool(act.get("save", True)),
                    work_dir=ex_wdir,
                )
                ext_summaries.append({
                    "action": "exploded_view", "state": res_ex.state_name,
                    "image": res_ex.image_path, "offsets": len(res_ex.offsets_mm),
                    "contaminated": res_ex.model_contaminated,
                })
                full_details.append(res_ex.model_dump(mode="json"))
            elif kind == "transform_sequence":
                ts_wdir = self._resolve_ext_work_dir(act, asm_dir)
                raw_stl = act.get("swept_envelope_stl")
                resolved_stl: dict[str, Any] | str | None = None
                if isinstance(raw_stl, str) and raw_stl.strip():
                    stl_p = self._resolve_workspace_path(raw_stl, field_name="swept_envelope_stl")
                    stl_p.parent.mkdir(parents=True, exist_ok=True)
                    resolved_stl = str(stl_p)
                elif isinstance(raw_stl, dict):
                    stl_cfg = dict(raw_stl)
                    for pkey in ("output_path", "path"):
                        if isinstance(stl_cfg.get(pkey), str) and stl_cfg[pkey].strip():
                            stl_p = self._resolve_workspace_path(str(stl_cfg[pkey]), field_name=pkey)
                            stl_p.parent.mkdir(parents=True, exist_ok=True)
                            stl_cfg[pkey] = str(stl_p)
                    resolved_stl = stl_cfg
                res_ts = self._engine.transform_sequence(
                    asm_target,
                    stages=list(act.get("stages") or []),
                    interference_allowlist=act.get("interference_allowlist") or allowlist,
                    compute_clearance=bool(act.get("compute_clearance", True)),
                    stop_on_first_collision=bool(act.get("stop_on_first_collision", False)),
                    restore_initial=bool(act.get("restore_initial", True)),
                    swept_envelope_stl=resolved_stl,
                    work_dir=ts_wdir,
                    timeout_s=self._native_timeout_s,
                )
                pockets = _suggest_clearance_pockets(res_ts)
                stl_path = (
                    res_ts.swept_envelope_stl.get("path")
                    if isinstance(res_ts.swept_envelope_stl, dict)
                    else None
                )
                seq_summary = {
                    "verdict": res_ts.verdict,
                    "stages": res_ts.total_stages,
                    "frames": res_ts.total_frames,
                    "collisions": res_ts.collisions_count,
                    "min_clearance_mm": res_ts.min_clearance_mm,
                    "restored": res_ts.restored,
                }
                if stl_path:
                    seq_summary["swept_envelope_stl"] = stl_path
                if pockets:
                    seq_summary["clearance_pocket_suggestions"] = pockets[:2]
                full_details.append({
                    "action": "transform_sequence",
                    "result": res_ts.model_dump(mode="json"),
                    "clearance_pocket_suggestions": pockets,
                })
        return ext_summaries, seq_summary, full_details

    def _refresh_assembly_state_hash(self, ref: ModelRef, fallback_hash: str) -> str:
        """Re-inspect assembly after mutating ext_actions so index/receipt never commit stale hash."""
        try:
            insp = self._engine.inspect(ref, level="summary")
            if insp.model.state_hash:
                return insp.model.state_hash
        except Exception:
            pass
        return fallback_hash

    def _run_extension_only(
        self,
        *,
        ref: ModelRef,
        ext_actions: list[dict[str, Any]],
        allowlist: list[dict[str, Any]] | None,
        started: float,
        report: ProgressCallback,
        cancel_event: threading.Event,
    ) -> dict[str, Any]:
        if cancel_event.is_set():
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Assembly action cancelled before start.", stage="cancelled")
        ext_summaries, seq_summary, full_details = self._dispatch_ext_actions(
            ref=ref, ext_actions=ext_actions, allowlist=allowlist, report=report,
        )
        mutating_kinds = {"create_skeleton", "skeleton_create", "simprep", "famtable", "exploded_view"}
        refreshed_hash: str | None = None
        if any(str(a.get("action")) in mutating_kinds and bool(a.get("save", True)) for a in ext_actions):
            existing = self._store.get_model_entry(ref)
            if existing.revision > 0:
                latest_hash = self._refresh_assembly_state_hash(ref, existing.state_hash)
                if latest_hash and latest_hash != existing.state_hash:
                    self._store.save_model_entry(ref, existing.model_copy(update={"state_hash": latest_hash}))
                refreshed_hash = latest_hash
        rpath = self._store.save_report(f"asm_ext_{ref.model_name}", {"target": ref.ref, "details": full_details})
        try:
            rel_rp = rpath.resolve().relative_to(self._store.root_dir().resolve()).as_posix()
        except ValueError:
            rel_rp = str(rpath)

        model_info: dict[str, Any] = {"ref": ref.ref}
        if refreshed_hash:
            model_info["state_hash"] = refreshed_hash
        payload: dict[str, Any] = {
            "ok": True,
            "model": model_info,
            "extensions": ext_summaries[:4],
            "report_path": rel_rp,
            "elapsed_ms": int((time.monotonic() - started) * 1000),
        }
        if seq_summary is not None:
            payload["transform_sequence"] = seq_summary
        while _json_bytes(payload) > MAX_ASM_ENVELOPE_BYTES and payload["extensions"]:
            payload["extensions"].pop()
        if _json_bytes(payload) > MAX_ASM_ENVELOPE_BYTES and isinstance(payload.get("transform_sequence"), dict):
            payload["transform_sequence"].pop("clearance_pocket_suggestions", None)
        report("done", 1.0)
        return payload

    def _run_locked(
        self, *, ref: ModelRef, entry: ModelIndexEntry, create: bool, actions: list[dict[str, Any]],
        ext_actions: list[dict[str, Any]],
        check_interference: bool, allowlist: list[dict[str, Any]] | None,
        verify_mating_pairs: list[str] | None, kinematic_sweep: dict[str, Any] | None,
        idempotency_key: str | None, request_sha256: str, started: float,
        report: ProgressCallback, cancel_event: threading.Event,
    ) -> dict[str, Any]:
        if cancel_event.is_set():
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Assembly transaction cancelled before start.", stage="cancelled")
        report("checkpoint", 0.30)
        cp, locked = acquire_write_lock_and_checkpoint(ref=ref, entry=entry, owner="creo_assemble", store=self._store)
        try:
            pre_ext_actions = [a for a in ext_actions if a.get("action") in PRE_CORE_EXT_ACTIONS]
            post_ext_actions = [a for a in ext_actions if a.get("action") not in PRE_CORE_EXT_ACTIONS]

            ext_summaries: list[dict[str, Any]] = []
            seq_summary: dict[str, Any] | None = None
            ext_full: list[dict[str, Any]] = []
            wdir = str(self._store.root_dir())

            if pre_ext_actions and (actions or kinematic_sweep is not None):
                # Top-Down order (IT-029): create empty assembly (if create=True) -> create_skeleton FIRST -> place components.
                if create:
                    report("creating_empty_assembly", 0.36)
                    self._engine.assemble(
                        ref, create=True, actions=[], check_interference=False,
                        compute_clearance=False, work_dir=wdir, timeout_s=self._native_timeout_s,
                    )
                report("creating_skeleton_first", 0.44)
                pre_sum, _, pre_full = self._dispatch_ext_actions(
                    ref=ref, ext_actions=pre_ext_actions, allowlist=allowlist, report=report,
                )
                ext_summaries.extend(pre_sum)
                ext_full.extend(pre_full)
                report("native_assemble", 0.56)
                res = self._engine.assemble(
                    ref, create=False, actions=actions, check_interference=check_interference,
                    compute_clearance=check_interference or bool(verify_mating_pairs),
                    interference_allowlist=allowlist, kinematic_sweep=kinematic_sweep,
                    work_dir=wdir, timeout_s=self._native_timeout_s,
                )
                remaining_ext = post_ext_actions
            else:
                report("native_assemble", 0.50)
                res = self._engine.assemble(
                    ref, create=create, actions=actions, check_interference=check_interference,
                    compute_clearance=check_interference or bool(verify_mating_pairs),
                    interference_allowlist=allowlist, kinematic_sweep=kinematic_sweep,
                    work_dir=wdir, timeout_s=self._native_timeout_s,
                )
                remaining_ext = [*pre_ext_actions, *post_ext_actions]

            report("verifying_interference", 0.82)
            verdict, failed_cnt, intent_cnt, all_intf_rows = _evaluate_interference_matrix(res.interference, allowlist)
            min_clr = min((c.clearance_mm for c in res.clearances), default=None)

            new_rev = entry.revision + 1
            compact: dict[str, Any] = {
                "ok": True,
                "model": {"ref": ref.ref, "revision": new_rev, "state_hash": res.model.state_hash},
                "summary": res.summary.to_compact_dict(),
                "changes": {"placed": [], "removed": []},
                "components_count": len(res.components),
                "bom_items": len(res.bom_summary),
                "interference": {"verdict": verdict, "failed": failed_cnt, "intent": intent_cnt, "items": []},
                "verified": {"saved_reloaded": res.saved_reloaded},
                "elapsed_ms": res.elapsed_ms or int((time.monotonic() - started) * 1000),
            }
            if min_clr is not None:
                compact["min_clearance_mm"] = round(min_clr, 4)

            all_mp_checks: list[dict[str, Any]] | None = None
            if verify_mating_pairs:
                skel = self._store.load_skeleton()
                mp_verdict, all_mp_checks = _verify_mating_pairs(
                    verify_mating_pairs, skel.mating_pairs, res.components, res.interference.items, res.clearances, allowlist
                )
                compact["mating_pairs"] = {"verdict": mp_verdict, "checks": []}
            if res.kinematic_sweep is not None:
                ks = res.kinematic_sweep
                ks_summary: dict[str, Any] = {
                    "instance": ks.instance_name, "type": ks.joint_type, "unit": ks.unit,
                    "steps": ks.steps_evaluated, "verdict": ks.verdict,
                    "min_clearance_mm": ks.min_clearance_mm,
                }
                if ks.first_collision_value is not None:
                    ks_summary["first_collision_at"] = ks.first_collision_value
                    ks_summary["first_collision_pair"] = ks.first_collision_pair
                    ks_summary["first_collision_vol_mm3"] = ks.first_collision_volume_mm3
                if ks.restored_value is not None:
                    ks_summary["restored_to"] = ks.restored_value
                compact["kinematic_sweep"] = ks_summary

            final_state_hash = res.model.state_hash
            if remaining_ext:
                post_sum, seq_summary, post_full = self._dispatch_ext_actions(
                    ref=ref, ext_actions=remaining_ext, allowlist=allowlist, report=report,
                )
                ext_summaries.extend(post_sum)
                ext_full.extend(post_full)
                final_state_hash = self._refresh_assembly_state_hash(ref, res.model.state_hash)
                compact["model"]["state_hash"] = final_state_hash

            compact, was_truncated = _fit_assemble_envelope(
                compact, all_intf_rows, all_mp_checks, res.placed, res.removed, res.snapshots
            )
            if seq_summary is not None:
                compact["transform_sequence"] = {
                    k: v for k, v in seq_summary.items() if k != "clearance_pocket_suggestions"
                }
                if _json_bytes(compact) > MAX_ASM_ENVELOPE_BYTES:
                    compact.pop("transform_sequence", None)
                    was_truncated = True
            if ext_summaries:
                compact["extensions_count"] = len(ext_summaries)
            if was_truncated or failed_cnt > 0 or ext_full:
                full_report: dict[str, Any] = {
                    "target": ref.ref,
                    "revision": new_rev,
                    "components_count": len(res.components),
                    "interference": {"verdict": verdict, "failed": failed_cnt, "intent": intent_cnt, "items": all_intf_rows},
                    "clearances": [c.model_dump() for c in res.clearances],
                    "mating_pairs": all_mp_checks or [],
                    "placed": res.placed,
                    "removed": res.removed,
                    "snapshots": res.snapshots,
                    "extensions": ext_full,
                }
                rpath = self._store.save_report(f"asm_{ref.model_name}_r{new_rev}", full_report)
                try:
                    rel_rp = rpath.resolve().relative_to(self._store.root_dir().resolve()).as_posix()
                except ValueError:
                    rel_rp = str(rpath)
                compact["report_path"] = rel_rp
                if was_truncated:
                    compact["truncated"] = True

            commit_entry(ref=ref, prev=entry, new_rev=new_rev, state_hash=final_state_hash, cp=cp, idempotency_key=idempotency_key, req_sha=request_sha256, receipt=compact, store=self._store)
            return compact
        except CreoV2Error as exc:
            if exc.error.code in (ErrorCode.UNKNOWN_OUTCOME, ErrorCode.DAEMON_UNAVAILABLE):
                escalate_unknown_outcome(ref=ref, entry=locked, cp=cp, owner="creo_assemble", reason=exc.error.message, store=self._store)
                raise CreoV2Error(
                    ErrorCode.UNKNOWN_OUTCOME, exc.error.message, stage=exc.error.stage,
                    op_index=exc.error.op_index, op_label=exc.error.op_label,
                    rollback=RollbackStatus(attempted=False, succeeded=False, model_unchanged=False, current_revision=entry.revision),
                    guide_topic="error_recovery",
                ) from exc
            rb = rollback_or_escalate(ref=ref, original=entry, locked=locked, cp=cp, create=create, owner="creo_assemble", cause=exc, engine=self._engine, store=self._store)
            raise CreoV2Error(
                exc.error.code, exc.error.message, stage=exc.error.stage,
                op_index=exc.error.op_index, op_label=exc.error.op_label,
                rollback=rb, candidates=exc.error.candidates, fix_hint=exc.error.fix_hint,
                guide_topic=exc.error.guide_topic, details=exc.error.details,
            ) from exc
        except Exception as exc:
            escalate_unknown_outcome(ref=ref, entry=locked, cp=cp, owner="creo_assemble", reason=f"Unhandled failure: {exc}", store=self._store)
            raise CreoV2Error(
                ErrorCode.UNKNOWN_OUTCOME, f"Unhandled failure during assembly transaction: {exc}", stage="native_assemble",
                rollback=RollbackStatus(attempted=False, succeeded=False, model_unchanged=False, current_revision=entry.revision),
                guide_topic="error_recovery",
            ) from exc
