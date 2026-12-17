"""DfmService: C++ BVH + Shrinking Sphere DFM audit (<150ms) and optional <150KB pseudocolor heatmap."""

from __future__ import annotations

import inspect
import json
import math
import os
import tempfile
import uuid
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from creo_v2.domain.dfm_rules import (
    INTENT_INTERFERENCE_MAX_MM3,
    SURFACE_FINISH_MIN_DRAFT_DEG,
    DfmFinding,
    DfmSeverity,
    check_en71_safety,
    check_shaft_shear_strength,
    check_snap_beam_strength,
    estimate_mold_cost,
)
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.models import MaterialProfile, ModelRef, SurfaceFinish
from creo_v2.domain.selector import parse_selector
from creo_v2.domain.tolerances import ToleranceLink, analyze_tolerance_stackup
from creo_v2.ports.creo_engine import CreoEnginePort, EngineBatchDfmResult
from creo_v2.ports.dfm_heatmap import DfmHeatmapPort, DfmHeatmapRequest
from creo_v2.ports.media import ProgressCallback
from creo_v2.ports.workspace_store import WorkspaceStorePort

MAX_DFM_ENVELOPE_BYTES = 1_536


@dataclass(frozen=True)
class DfmOutput:
    """Compact DFM JSON payload (<= 1,536B) paired with optional inline <150KB heatmap JPEG."""

    payload: dict[str, Any]
    image_bytes: bytes | None = None
    image_mime: str = "image/jpeg"
    image_path: str | None = None


def _norm_vec3(raw: list[float] | tuple[float, float, float], name: str) -> tuple[float, float, float]:
    if not isinstance(raw, (list, tuple)) or len(raw) != 3:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"'{name}' must be a 3-element numeric vector.", stage="dfm_validate")
    x, y, z = float(raw[0]), float(raw[1]), float(raw[2])
    mag = math.sqrt(x * x + y * y + z * z)
    if mag < 1e-6:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"'{name}' cannot be the zero vector.", stage="dfm_validate")
    return (round(x / mag, 6), round(y / mag, 6), round(z / mag, 6))


def _norm_part_token(name: str) -> str:
    base = name.replace("\\", "/").rsplit("/", 1)[-1].lower()
    for ext in (".prt", ".asm"):
        if ext in base:
            base = base.split(ext, 1)[0]
    return base


def _normalize_allowlist(raw: list[dict[str, Any]] | None) -> list[dict[str, Any]]:
    if not raw:
        return []
    out: list[dict[str, Any]] = []
    for idx, entry in enumerate(raw):
        if not isinstance(entry, dict):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"interference_allowlist[{idx}] must be an object.", stage="dfm_validate")
        pair = entry.get("pair")
        if not isinstance(pair, (list, tuple)) or len(pair) != 2:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"interference_allowlist[{idx}].pair must contain 2 part names.", stage="dfm_validate")
        raw_cap = entry.get("max_volume_mm3", INTENT_INTERFERENCE_MAX_MM3)
        if isinstance(raw_cap, bool) or not isinstance(raw_cap, (int, float)) or float(raw_cap) < 0:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"interference_allowlist[{idx}].max_volume_mm3 must be >= 0.", stage="dfm_validate")
        out.append({
            "pair": [str(pair[0]), str(pair[1])],
            "max_volume_mm3": min(float(raw_cap), INTENT_INTERFERENCE_MAX_MM3),
            "reason": str(entry.get("reason") or "allowed_intent")[:60],
        })
    return out


def _apply_allowlist_to_findings(
    findings: list[DfmFinding], allowlist: list[dict[str, Any]]
) -> tuple[list[DfmFinding], int]:
    """Downgrade allowlisted micro-interference (<=0.15 mm3) findings to PASS_WITH_INTENT (WARNING)."""
    if not allowlist:
        return findings, 0
    allow_map: dict[tuple[str, str], float] = {}
    for item in allowlist:
        a, b = _norm_part_token(item["pair"][0]), _norm_part_token(item["pair"][1])
        key = (a, b) if a <= b else (b, a)
        allow_map[key] = float(item["max_volume_mm3"])

    adjusted: list[DfmFinding] = []
    allowed_cnt = 0
    for f in findings:
        cat_low = f.category.lower()
        if "interference" in cat_low:
            hint_pair = f.selector_hint.get("pair") if isinstance(f.selector_hint, dict) else None
            matched_cap: float | None = None
            if isinstance(hint_pair, (list, tuple)) and len(hint_pair) == 2:
                a, b = _norm_part_token(str(hint_pair[0])), _norm_part_token(str(hint_pair[1]))
                matched_cap = allow_map.get((a, b) if a <= b else (b, a))
            else:
                msg_low = f.message.lower()
                for (a, b), cap in allow_map.items():
                    if a in msg_low and b in msg_low:
                        matched_cap = cap
                        break
            vol = f.measured_value if f.measured_value is not None else 0.0
            if matched_cap is not None and vol <= matched_cap + 1e-6:
                allowed_cnt += 1
                adjusted.append(
                    f.model_copy(
                        update={
                            "severity": DfmSeverity.WARNING,
                            "category": "interference_intent",
                        }
                    )
                )
                continue
        adjusted.append(f)
    return adjusted, allowed_cnt


def _supports_kwarg(fn: Any, kwarg: str) -> bool:
    try:
        sig = inspect.signature(fn)
    except (TypeError, ValueError):
        return False
    for param in sig.parameters.values():
        if param.name == kwarg or param.kind == inspect.Parameter.VAR_KEYWORD:
            return True
    return False


def _diversify_findings(findings: list[DfmFinding]) -> list[DfmFinding]:
    """Round-robin reorder by category so Top-N always covers every distinct defect category first."""
    buckets: dict[str, list[DfmFinding]] = defaultdict(list)
    for item in findings:
        buckets[item.category].append(item)
    for items in buckets.values():
        items.sort(key=lambda f: 0 if f.severity == DfmSeverity.FAIL else 1)

    ordered_keys = sorted(
        buckets,
        key=lambda k: (0 if buckets[k][0].severity == DfmSeverity.FAIL else 1, k),
    )
    out: list[DfmFinding] = []
    idx = 0
    while True:
        added = False
        for k in ordered_keys:
            if idx < len(buckets[k]):
                out.append(buckets[k][idx])
                added = True
        if not added:
            break
        idx += 1
    return out


def _compact_selector(sel: dict[str, Any]) -> dict[str, Any]:
    """Keep Selector v2 concise (rounded vectors, drop verbose optional defaults)."""
    out: dict[str, Any] = {}
    if "select" in sel:
        out["select"] = sel["select"]
    if "id" in sel:
        out["id"] = sel["id"]
    if "at_revision" in sel:
        out["at_revision"] = sel["at_revision"]
    where = sel.get("where")
    if isinstance(where, dict):
        cw: dict[str, Any] = {}
        for k in ("feature", "role", "normal", "point", "radius_mm"):
            if k not in where or where[k] is None:
                continue
            val = where[k]
            if isinstance(val, (list, tuple)) and all(isinstance(v, (int, float)) for v in val):
                cw[k] = [round(float(v), 2) for v in val]
            elif isinstance(val, float):
                cw[k] = round(val, 2)
            else:
                cw[k] = val
        if cw:
            out["where"] = cw
    return out


def _compact_finding(f: DfmFinding, *, include_sel: bool = True) -> dict[str, Any]:
    item: dict[str, Any] = {"cat": f.category, "sev": f.severity.value}
    if f.measured_value is not None:
        item["val"] = round(f.measured_value, 3)
    if f.limit_value is not None:
        item["lim"] = round(f.limit_value, 3)
    if f.anchor_point is not None:
        item["pt"] = [round(v, 2) for v in f.anchor_point]
    if include_sel and f.selector_hint:
        cs = _compact_selector(f.selector_hint)
        if cs:
            item["sel"] = cs
    return item


def _json_byte_len(obj: dict[str, Any]) -> int:
    return len(json.dumps(obj, ensure_ascii=False, separators=(",", ":")).encode("utf-8"))


class DfmService:
    """Orchestrates native C++ DFM scans and zero-CUDA pseudocolor heatmap generation."""

    def __init__(
        self, engine: CreoEnginePort, store: WorkspaceStorePort, heatmap_renderer: DfmHeatmapPort | None = None
    ) -> None:
        self._engine = engine
        self._store = store
        self._heatmap = heatmap_renderer

    @property
    def has_heatmap_renderer(self) -> bool:
        return self._heatmap is not None

    def render_heatmap_for_result(
        self,
        *,
        model_name: str,
        nominal_wall_mm: float,
        surface_finish: SurfaceFinish,
        main_pull_dir: tuple[float, float, float],
        mesh: Any,
        findings: list[DfmFinding],
        complexity: Any,
        output_path: str,
    ) -> bytes | None:
        """Thread-safe CPU heatmap render helper for parallel batch/factory_package pipelines."""
        if self._heatmap is None or mesh is None or not getattr(mesh, "triangles", None):
            return None
        hm = self._heatmap.render_heatmap(
            DfmHeatmapRequest(
                model_name=model_name,
                nominal_wall_mm=nominal_wall_mm,
                min_draft_deg=SURFACE_FINISH_MIN_DRAFT_DEG.get(surface_finish, 1.5),
                main_pull_dir=main_pull_dir,
                mesh=mesh,
                findings=findings,
                complexity=complexity,
                output_path=output_path,
            )
        )
        return hm.image_bytes

    def audit(
        self, *, target: str | dict[str, Any] | ModelRef = "",
        main_pull_dir: list[float] | tuple[float, float, float] | None = None,
        slider_dirs: list[list[float]] | None = None, material: MaterialProfile = "ABS",
        nominal_wall_mm: float | None = None, surface_finish: SurfaceFinish = "spark_erode",
        shutoff_check: bool = True, shutoff_selectors: list[dict[str, Any]] | None = None,
        interference_allowlist: list[dict[str, Any]] | None = None, render_heatmap: bool = False,
        optimize_pull_dir: bool = False, checks: dict[str, Any] | None = None,
        extra_checks: dict[str, Any] | None = None,
        batch_targets: list[str | dict[str, Any]] | None = None,
        progress_cb: ProgressCallback | None = None,
    ) -> DfmOutput:
        checks_peek = checks or extra_checks or {}
        eff_batch = batch_targets if batch_targets is not None else (
            checks_peek.get("batch_targets") if isinstance(checks_peek.get("batch_targets"), list) else None
        )
        if eff_batch is not None:
            return self.batch_audit(
                targets=eff_batch,
                main_pull_dir=main_pull_dir,
                slider_dirs=slider_dirs,
                material=material,
                nominal_wall_mm=nominal_wall_mm,
                surface_finish=surface_finish,
                shutoff_check=shutoff_check,
                interference_allowlist=interference_allowlist,
                render_heatmap=render_heatmap,
                auto_optimize_pull=optimize_pull_dir or bool(checks_peek.get("auto_optimize_pull", False)),
                apply_recommended_sliders=bool(checks_peek.get("apply_recommended_sliders", False)),
                progress_cb=progress_cb,
            )
        if not target:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Either 'target' or 'batch_targets' is required for creo_dfm.", stage="dfm_validate")
        def _report(stage: str, prog: float) -> None:
            if progress_cb is not None:
                try:
                    progress_cb(stage, prog)
                except Exception:
                    pass

        _report("dfm_validate", 0.1)
        if surface_finish not in SURFACE_FINISH_MIN_DRAFT_DEG:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Invalid surface_finish '{surface_finish}'.", stage="dfm_validate")
        ref = ModelRef.parse(target)
        checks_cfg = dict(checks or extra_checks or {})
        pull_opt_summary: dict[str, Any] | None = None
        opt_sliders: list[tuple[float, float, float]] = []

        if optimize_pull_dir:
            _report("optimizing_pull_dir", 0.25)
            raw_cands = checks_cfg.get("candidate_dirs")
            cand_vecs = (
                [_norm_vec3(v, f"candidate_dirs[{i}]") for i, v in enumerate(raw_cands)]
                if isinstance(raw_cands, list) and raw_cands
                else None
            )
            opt_res = self._engine.dfm_optimize_pull(
                ref,
                candidate_dirs=cand_vecs,
                allow_sliders=bool(checks_cfg.get("allow_sliders", True)),
                material=material,
                surface_finish=surface_finish,
                work_dir=str(self._store.root_dir()),
            )
            pull_vec = _norm_vec3(main_pull_dir, "main_pull_dir") if main_pull_dir is not None else opt_res.recommended_pull_dir
            opt_sliders = list(opt_res.recommended_slider_dirs)
            pull_opt_summary = {
                "recommended_pull_dir": list(opt_res.recommended_pull_dir),
                "recommended_sliders": [list(s) for s in opt_res.recommended_slider_dirs[:3]],
                "top": [
                    {
                        "dir": list(c.direction),
                        "undercut_faces": c.undercut_faces,
                        "sliders": c.estimated_sliders,
                        "score": round(c.score, 2),
                    }
                    for c in opt_res.candidates[:3]
                ],
                "elapsed_ms": opt_res.elapsed_ms,
            }
        else:
            if main_pull_dir is None:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "'main_pull_dir' is required when optimize_pull_dir=False.", stage="dfm_validate")
            pull_vec = _norm_vec3(main_pull_dir, "main_pull_dir")

        sliders = (
            [_norm_vec3(d, f"slider_dirs[{i}]") for i, d in enumerate(slider_dirs)]
            if slider_dirs
            else opt_sliders
        )
        if shutoff_selectors:
            for sel in shutoff_selectors:
                parse_selector(sel)
        norm_allowlist = _normalize_allowlist(interference_allowlist)
        if render_heatmap and self._heatmap is None:
            raise CreoV2Error(
                ErrorCode.CAPABILITY_UNAVAILABLE,
                "DFM heatmap renderer is unavailable (missing reverse_ext/dfm_heatmap or numpy/pillow).",
                stage="dfm_heatmap", fix_hint="Install extras: pip install numpy pillow",
            )

        _report("native_dfm_scan", 0.4)
        if _supports_kwarg(self._engine.dfm_audit, "interference_allowlist"):
            res = self._engine.dfm_audit(
                ref, main_pull_dir=pull_vec, slider_dirs=sliders, material=material,
                nominal_wall_mm=nominal_wall_mm, surface_finish=surface_finish,
                shutoff_check=shutoff_check, shutoff_selectors=shutoff_selectors,
                interference_allowlist=norm_allowlist or None,
                include_mesh_scalars=render_heatmap, work_dir=str(self._store.root_dir()),
            )
        else:
            res = self._engine.dfm_audit(
                ref, main_pull_dir=pull_vec, slider_dirs=sliders, material=material,
                nominal_wall_mm=nominal_wall_mm, surface_finish=surface_finish,
                shutoff_check=shutoff_check, shutoff_selectors=shutoff_selectors,
                include_mesh_scalars=render_heatmap, work_dir=str(self._store.root_dir()),
            )

        adjusted_findings, allowed_intent_cnt = _apply_allowlist_to_findings(res.findings, norm_allowlist)
        total_allowed = allowed_intent_cnt + res.allowed_interference_count
        diverse_findings = _diversify_findings(adjusted_findings)

        effective_verdict = res.verdict
        if allowed_intent_cnt > 0:
            has_fail = any(f.severity == DfmSeverity.FAIL for f in diverse_findings)
            has_warn = any(f.severity == DfmSeverity.WARNING for f in diverse_findings)
            effective_verdict = "FAIL" if has_fail else ("WARN" if has_warn else "PASS")

        image_bytes: bytes | None = None
        image_path: str | None = None
        heatmap_ms: int | None = None
        if render_heatmap and self._heatmap is not None:
            _report("rendering_heatmap", 0.75)
            if res.mesh_scalars is None or not res.mesh_scalars.triangles:
                raise CreoV2Error(
                    ErrorCode.CAPABILITY_UNAVAILABLE,
                    "Native DFM engine returned no mesh_scalars for heatmap rendering.",
                    stage="dfm_heatmap",
                )
            out_dir = Path(tempfile.gettempdir()) / "creo_v2_dfm"
            out_dir.mkdir(parents=True, exist_ok=True)
            out_file = out_dir / f"{ref.model_name}_dfm_{uuid.uuid4().hex[:8]}.jpg"
            hm = self._heatmap.render_heatmap(
                DfmHeatmapRequest(
                    model_name=ref.model_name,
                    nominal_wall_mm=nominal_wall_mm or 1.4,
                    min_draft_deg=SURFACE_FINISH_MIN_DRAFT_DEG[surface_finish],
                    main_pull_dir=pull_vec,
                    mesh=res.mesh_scalars,
                    findings=diverse_findings,
                    complexity=res.complexity,
                    output_path=str(out_file),
                )
            )
            image_bytes = hm.image_bytes
            image_path = hm.image_path or str(out_file)
            heatmap_ms = hm.elapsed_ms

        payload: dict[str, Any] = {
            "ok": True,
            "model": {"ref": ref.ref, "state_hash": res.model.state_hash},
            "verdict": effective_verdict,
            "surface_finish": surface_finish,
            "min_draft_limit_deg": SURFACE_FINISH_MIN_DRAFT_DEG[surface_finish],
            "mold_complexity_estimate": res.complexity.model_dump(),
            "defects_total": len(diverse_findings),
            "defects": [],
            "native_ms": res.elapsed_ms,
        }
        if total_allowed > 0:
            payload["interference_intent_allowed"] = total_allowed
        rec_sliders = [
            [round(float(v[0]), 4), round(float(v[1]), 4), round(float(v[2]), 4)]
            for v in res.recommended_slider_dirs[:3]
        ]
        if rec_sliders:
            payload["recommended_slider_dirs"] = rec_sliders
        if image_path:
            payload["heatmap_path"] = image_path
            payload["heatmap_bytes"] = len(image_bytes) if image_bytes else 0
            payload["heatmap_ms"] = heatmap_ms

        # Optional Phase 2/3 pull optimization + mold cost + 3D tolerance stackup + EN71 passthrough
        full_extra_report: dict[str, Any] = {}
        if pull_opt_summary is not None:
            full_extra_report["pull_optimization"] = pull_opt_summary
            vol_cm3 = max(0.5, float(res.stats.get("volume_mm3", 4500.0)) / 1000.0)
            cost_est = estimate_mold_cost(
                unique_parts=1,
                total_volume_cm3=vol_cm3,
                material=material,
                total_sliders=res.complexity.sliders,
                total_lifters=res.complexity.lifters,
                annual_volume=int(checks_cfg.get("annual_volume", 10_000)),
            )
            full_extra_report["mold_cost"] = cost_est.model_dump(mode="json")
            payload["pull_opt"] = {
                "dir": pull_opt_summary["recommended_pull_dir"],
                "sliders": len(pull_opt_summary["recommended_sliders"]),
                "tooling_cny": cost_est.est_tooling_cost_cny,
                "unit_cny": cost_est.est_unit_total_cny,
            }
        if isinstance(checks_cfg.get("tolerance_stackup"), dict):
            ts_cfg = checks_cfg["tolerance_stackup"]
            ts_links: list[ToleranceLink | dict[str, Any]] = [
                ToleranceLink.model_validate(lk) for lk in ts_cfg.get("links", [])
            ]
            if ts_links:
                ax_raw = ts_cfg.get("axis", [1.0, 0.0, 0.0])
                ts_res = analyze_tolerance_stackup(
                    ts_links,
                    target_min_mm=float(ts_cfg.get("target_min_mm", 0.0)),
                    target_max_mm=float(ts_cfg.get("target_max_mm", 0.3)),
                    chain_name=str(ts_cfg.get("chain_name", ref.model_name)),
                    axis=(float(ax_raw[0]), float(ax_raw[1]), float(ax_raw[2])),
                    mc_samples=int(ts_cfg.get("mc_samples", 10_000)),
                    seed=int(ts_cfg.get("seed", 42)),
                )
                full_extra_report["tolerance_stackup"] = ts_res.model_dump(mode="json")
                payload["stackup"] = {"yield_pct": ts_res.mc_yield_pct, "ppk": ts_res.mc_ppk, "pass": ts_res.mc_pass}
        if isinstance(checks_cfg.get("snap_checks"), list) or isinstance(checks_cfg.get("shaft_checks"), list):
            strength_rows: list[dict[str, Any]] = []
            for sc in (checks_cfg.get("snap_checks") or []):
                if isinstance(sc, dict):
                    smat: MaterialProfile = sc.get("material", material)
                    sr = check_snap_beam_strength(
                        float(sc.get("beam_t_mm", 1.0)),
                        float(sc.get("beam_len_mm", 8.5)),
                        float(sc.get("engagement_mm", 0.6)),
                        material=smat,
                        tapered=bool(sc.get("tapered", True)),
                    )
                    strength_rows.append(sr.model_dump(mode="json"))
            for sh in (checks_cfg.get("shaft_checks") or []):
                if isinstance(sh, dict):
                    hmat: MaterialProfile = sh.get("material", material)
                    sr = check_shaft_shear_strength(
                        float(sh.get("shaft_dia_mm", 2.0)),
                        float(sh.get("applied_force_n", 15.0)),
                        material=hmat,
                        double_shear=bool(sh.get("double_shear", False)),
                    )
                    strength_rows.append(sr.model_dump(mode="json"))
            if strength_rows:
                full_extra_report["strength_checks"] = strength_rows
                payload["strength"] = {
                    "passed": all(bool(r["passed"]) for r in strength_rows),
                    "checked": len(strength_rows),
                    "min_sf": round(min(float(r["safety_factor"]) for r in strength_rows), 2),
                }
        if isinstance(checks_cfg.get("en71"), dict):
            e_cfg = checks_cfg["en71"]
            en71_res = check_en71_safety(
                age_grade=str(e_cfg.get("age_grade", "6+")),
                part_bboxes_mm=e_cfg.get("part_bboxes_mm"),
                moving_gaps_mm=e_cfg.get("moving_gaps_mm"),
                min_external_fillet_mm=(
                    float(e_cfg["min_external_fillet_mm"])
                    if isinstance(e_cfg.get("min_external_fillet_mm"), (int, float))
                    else None
                ),
            )
            full_extra_report["en71"] = en71_res.model_dump(mode="json")
            payload["en71"] = {
                "passed": en71_res.passed,
                "violations": len(en71_res.small_part_violations) + len(en71_res.pinch_gap_violations),
            }
        if full_extra_report:
            if rec_sliders:
                full_extra_report["recommended_slider_dirs"] = rec_sliders
            rpath = self._store.save_report(f"dfm_ext_{ref.model_name}", {"target": ref.ref, **full_extra_report})
            try:
                payload["report_path"] = rpath.resolve().relative_to(self._store.root_dir().resolve()).as_posix()
            except ValueError:
                payload["report_path"] = str(rpath)

        # Ensure optional recommended_slider_dirs never pushes base envelope over 1,536B
        while _json_byte_len(payload) > MAX_DFM_ENVELOPE_BYTES and isinstance(payload.get("recommended_slider_dirs"), list):
            if payload["recommended_slider_dirs"]:
                payload["recommended_slider_dirs"].pop()
            else:
                payload.pop("recommended_slider_dirs", None)
                break

        # Strict <= 1,536 byte envelope guard while preserving category-diverse Selector v2 anchors.
        selected: list[dict[str, Any]] = []
        for f in diverse_findings[:6]:
            cand = _compact_finding(f, include_sel=True)
            payload["defects"] = [*selected, cand]
            if _json_byte_len(payload) <= MAX_DFM_ENVELOPE_BYTES:
                selected.append(cand)
            else:
                cand_slim = _compact_finding(f, include_sel=False)
                payload["defects"] = [*selected, cand_slim]
                if _json_byte_len(payload) <= MAX_DFM_ENVELOPE_BYTES:
                    selected.append(cand_slim)
                else:
                    break
        payload["defects"] = selected
        _report("done", 1.0)
        return DfmOutput(payload=payload, image_bytes=image_bytes, image_mime="image/jpeg", image_path=image_path)

    def batch_audit(
        self,
        *,
        targets: list[str | dict[str, Any]],
        main_pull_dir: list[float] | tuple[float, float, float] | None = None,
        slider_dirs: list[list[float]] | None = None,
        material: MaterialProfile = "ABS",
        nominal_wall_mm: float | None = None,
        surface_finish: SurfaceFinish = "spark_erode",
        shutoff_check: bool = True,
        interference_allowlist: list[dict[str, Any]] | None = None,
        render_heatmap: bool = False,
        auto_optimize_pull: bool = False,
        apply_recommended_sliders: bool = False,
        stop_on_error: bool = False,
        progress_cb: ProgressCallback | None = None,
    ) -> DfmOutput:
        """Single-IPC batch DFM audit (shared BVH cache + multi-core parallel heatmap rendering)."""
        if not targets:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "'batch_targets' must be a non-empty list.", stage="dfm_validate")
        if render_heatmap and self._heatmap is None:
            raise CreoV2Error(ErrorCode.CAPABILITY_UNAVAILABLE, "DFM heatmap renderer is unavailable.", stage="dfm_heatmap")
        if progress_cb is not None:
            try:
                progress_cb("batch_dfm_scan", 0.25)
            except Exception:
                pass

        norm_allow = _normalize_allowlist(interference_allowlist)
        default_pull = list(_norm_vec3(main_pull_dir, "main_pull_dir")) if main_pull_dir is not None else None
        default_sliders = [list(_norm_vec3(d, f"slider_dirs[{i}]")) for i, d in enumerate(slider_dirs)] if slider_dirs else None
        wdir = str(self._store.root_dir())

        items: list[dict[str, Any]] = []
        refs: list[ModelRef] = []
        for idx, raw in enumerate(targets):
            if isinstance(raw, dict):
                t_val = raw.get("target") or raw.get("ref")
                if not isinstance(t_val, str) or not t_val.strip():
                    raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"batch_targets[{idx}] requires 'target'.", stage="dfm_validate")
                ref = ModelRef.parse(t_val)
                refs.append(ref)
                it = dict(raw)
                it["target"] = ref.ref
                it.setdefault("material", material)
                it.setdefault("surface_finish", surface_finish)
                if nominal_wall_mm is not None and "nominal_wall_mm" not in it:
                    it["nominal_wall_mm"] = nominal_wall_mm
                if "main_pull_dir" not in it:
                    if default_pull is not None and not bool(it.get("auto_optimize_pull", auto_optimize_pull)):
                        it["main_pull_dir"] = default_pull
                    else:
                        it.setdefault("auto_optimize_pull", True)
                if default_sliders is not None and "slider_dirs" not in it:
                    it["slider_dirs"] = default_sliders
                it.setdefault("shutoff_check", shutoff_check)
                if norm_allow and "interference_allowlist" not in it:
                    it["interference_allowlist"] = norm_allow
                it.setdefault("include_mesh_scalars", render_heatmap)
                items.append(it)
            else:
                ref = ModelRef.parse(str(raw))
                refs.append(ref)
                it = {
                    "target": ref.ref, "material": material, "surface_finish": surface_finish,
                    "shutoff_check": shutoff_check, "include_mesh_scalars": render_heatmap,
                    "auto_optimize_pull": auto_optimize_pull or (default_pull is None),
                }
                if default_pull is not None and not auto_optimize_pull:
                    it["main_pull_dir"] = default_pull
                if default_sliders is not None:
                    it["slider_dirs"] = default_sliders
                if nominal_wall_mm is not None:
                    it["nominal_wall_mm"] = nominal_wall_mm
                if norm_allow:
                    it["interference_allowlist"] = norm_allow
                items.append(it)

        native_res = self._engine.batch_dfm(
            items, work_dir=wdir, auto_optimize_pull=auto_optimize_pull,
            apply_recommended_sliders=apply_recommended_sliders,
            include_mesh_scalars=render_heatmap, stop_on_error=stop_on_error,
        )
        full_rows: list[dict[str, Any]] = []
        compact_rows: list[dict[str, Any]] = []
        fail_parts: list[str] = []

        if isinstance(native_res, EngineBatchDfmResult):
            hm_jobs: list[tuple[int, DfmHeatmapRequest]] = []
            hm_out_dir = Path(tempfile.gettempdir()) / "creo_v2_dfm"
            if render_heatmap:
                hm_out_dir.mkdir(parents=True, exist_ok=True)
            for idx, r in enumerate(native_res.results):
                ref_i = refs[idx] if idx < len(refs) else ModelRef.parse(r.target or f"part_{idx}")
                it_cfg = items[idx] if idx < len(items) else {}
                if r.ok and r.result is not None:
                    adj_f, _ = _apply_allowlist_to_findings(r.result.findings, norm_allow)
                    div_f = _diversify_findings(adj_f)
                    ver = r.result.verdict
                    if ver == "FAIL":
                        fail_parts.append(ref_i.model_name)
                    row_full: dict[str, Any] = {
                        "target": ref_i.ref, "ok": True, "verdict": ver,
                        "defects_total": len(div_f),
                        "complexity": r.result.complexity.model_dump(),
                        "recommended_slider_dirs": [list(v) for v in r.result.recommended_slider_dirs[:3]],
                        "defects": [_compact_finding(f, include_sel=True) for f in div_f[:10]],
                        "elapsed_ms": r.elapsed_ms,
                    }
                    if r.pull_opt:
                        row_full["pull_opt"] = r.pull_opt
                    full_rows.append(row_full)
                    compact_rows.append({"part": ref_i.model_name, "v": ver, "d": len(div_f), "sl": r.result.complexity.sliders})
                    if render_heatmap and self._heatmap is not None and r.result.mesh_scalars is not None and r.result.mesh_scalars.triangles:
                        fin_key = str(it_cfg.get("surface_finish", surface_finish))
                        fin_draft = float(SURFACE_FINISH_MIN_DRAFT_DEG.get(fin_key, 1.5)) if fin_key in SURFACE_FINISH_MIN_DRAFT_DEG else 1.5
                        mp_raw = it_cfg.get("main_pull_dir") or (r.pull_opt.get("recommended_pull_dir") if isinstance(r.pull_opt, dict) else None) or [0.0, 0.0, 1.0]
                        mp_vec = (float(mp_raw[0]), float(mp_raw[1]), float(mp_raw[2])) if isinstance(mp_raw, (list, tuple)) and len(mp_raw) == 3 else (0.0, 0.0, 1.0)
                        hm_file = hm_out_dir / f"{ref_i.model_name}_dfm_{uuid.uuid4().hex[:8]}.jpg"
                        hm_jobs.append((
                            len(full_rows) - 1,
                            DfmHeatmapRequest(
                                model_name=ref_i.model_name,
                                nominal_wall_mm=float(it_cfg.get("nominal_wall_mm") or nominal_wall_mm or 1.4),
                                min_draft_deg=fin_draft,
                                main_pull_dir=mp_vec, mesh=r.result.mesh_scalars,
                                findings=div_f, complexity=r.result.complexity, output_path=str(hm_file),
                            ),
                        ))
                else:
                    fail_parts.append(ref_i.model_name)
                    full_rows.append({"target": ref_i.ref, "ok": False, "verdict": "ERROR", "error": r.error})
                    compact_rows.append({"part": ref_i.model_name, "v": "ERR"})

            if hm_jobs and self._heatmap is not None:
                hm_renderer = self._heatmap
                workers = max(1, min(len(hm_jobs), os.cpu_count() or 4, 8))
                with ThreadPoolExecutor(max_workers=workers) as pool:
                    futs = [(row_i, pool.submit(hm_renderer.render_heatmap, req)) for row_i, req in hm_jobs]
                    for row_i, fut in futs:
                        try:
                            hm_res = fut.result()
                            full_rows[row_i]["heatmap_path"] = hm_res.image_path
                        except Exception:
                            pass
            total, ok_c, fail_c = native_res.total, native_res.succeeded, native_res.failed
            p_cnt, w_cnt, f_cnt, elapsed = native_res.pass_count, native_res.warn_count, native_res.fail_count, native_res.elapsed_ms
        else:
            # Graceful fallback for FakeCreoEngine
            p_cnt = w_cnt = f_cnt = ok_c = fail_c = elapsed = 0
            for idx, it_cfg in enumerate(items):
                try:
                    sub = self.audit(
                        target=str(it_cfg["target"]),
                        main_pull_dir=it_cfg.get("main_pull_dir") or (None if it_cfg.get("auto_optimize_pull") else [0.0, 0.0, 1.0]),
                        slider_dirs=it_cfg.get("slider_dirs"),
                        material=it_cfg.get("material", material),
                        nominal_wall_mm=it_cfg.get("nominal_wall_mm", nominal_wall_mm),
                        surface_finish=it_cfg.get("surface_finish", surface_finish),
                        shutoff_check=bool(it_cfg.get("shutoff_check", shutoff_check)),
                        interference_allowlist=interference_allowlist,
                        render_heatmap=render_heatmap,
                        optimize_pull_dir=bool(it_cfg.get("auto_optimize_pull", auto_optimize_pull)),
                    )
                    ok_c += 1
                    ver = str(sub.payload.get("verdict", "PASS"))
                    if ver == "PASS":
                        p_cnt += 1
                    elif ver == "WARN":
                        w_cnt += 1
                    else:
                        f_cnt += 1
                        fail_parts.append(refs[idx].model_name)
                    full_rows.append(sub.payload)
                    compact_rows.append({"part": refs[idx].model_name, "v": ver, "d": int(sub.payload.get("defects_total", 0))})
                except CreoV2Error as exc:
                    fail_c += 1
                    fail_parts.append(refs[idx].model_name)
                    full_rows.append({"target": str(it_cfg["target"]), "ok": False, "error": exc.error.code.value})
                    compact_rows.append({"part": refs[idx].model_name, "v": "ERR"})
            total = len(items)

        rpath = self._store.save_report("batch_dfm", {"total": total, "pass": p_cnt, "warn": w_cnt, "fail": f_cnt, "results": full_rows})
        try:
            rel_rp = rpath.resolve().relative_to(self._store.root_dir().resolve()).as_posix()
        except ValueError:
            rel_rp = str(rpath)

        payload: dict[str, Any] = {
            "ok": fail_c == 0 and f_cnt == 0,
            "batch": True,
            "total": total,
            "succeeded": ok_c,
            "failed": fail_c,
            "pass_count": p_cnt,
            "warn_count": w_cnt,
            "fail_count": f_cnt,
            "fail_parts": fail_parts[:10],
            "report_path": rel_rp,
            "elapsed_ms": elapsed,
            "items": [],
        }
        kept_rows: list[dict[str, Any]] = []
        for row_c in compact_rows:
            payload["items"] = [*kept_rows, row_c]
            if _json_byte_len(payload) <= MAX_DFM_ENVELOPE_BYTES:
                kept_rows.append(row_c)
            else:
                break
        payload["items"] = kept_rows
        if progress_cb is not None:
            try:
                progress_cb("done", 1.0)
            except Exception:
                pass
        return DfmOutput(payload=payload)
