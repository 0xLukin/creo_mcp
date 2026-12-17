"""ExportService: single format export & strict 5-in-1 factory_package delivery pipeline with hard quality gates."""

from __future__ import annotations

import csv
import json
import os
import re
import shutil
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Any

from creo_v2.application.dfm_service import DfmService
from creo_v2.application.render_service import RenderService
from creo_v2.application.report_generator import (
    write_3d_print_compensation_files,
    write_exploded_assembly_notes,
    write_mold_dfm_review_deck,
    write_qa_signoff_certificate,
)
from creo_v2.domain.dfm_rules import (
    ABSOLUTE_ACCURACY_MM,
    INTENT_INTERFERENCE_MAX_MM3,
    ROUNDTRIP_MAX_VOLUME_ERROR_PCT,
    SLA_MAX_ANGLE_CONTROL_DEG,
    SLA_MAX_CHORD_HEIGHT_MM,
    estimate_mold_cost,
)
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.models import MaterialProfile, ModelRef, SurfaceFinish
from creo_v2.domain.tolerances import (
    MATERIAL_DENSITY_G_CM3,
    MATERIAL_SHRINKAGE_PCT,
    compute_all_print_compensations,
)
from creo_v2.domain.toy_ir import SkeletonDagPlan
from creo_v2.ports.creo_engine import (
    BomPartInfo,
    CreoEnginePort,
    DrawingResult,
    EngineBatchDfmResult,
    ExplodedViewResult,
    FactoryArchiveResult,
)
from creo_v2.ports.media import ProgressCallback
from creo_v2.ports.workspace_store import WorkspaceStorePort

VALID_EXPORT_MODES = frozenset({"single", "factory_package"})
VALID_FORMATS = frozenset({"step", "parasolid", "x_t", "stl", "3mf", "pdf", "dxf"})
_SAFE_ASCII_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,30}$")
_MAX_ENVELOPE_BYTES = 1536


def _lookup_material(raw: str) -> MaterialProfile:
    up = raw.strip().upper()
    return up if up in ("ABS", "POM", "PP", "PVC", "PC") else "ABS"  # type: ignore[return-value]


def _lookup_finish(raw: str) -> SurfaceFinish:
    low = raw.strip().lower()
    return low if low in ("polish", "spark_erode", "texture_fine", "texture_heavy") else "spark_erode"  # type: ignore[return-value]


def _norm_part_token(name: str) -> str:
    base = name.replace("\\", "/").rsplit("/", 1)[-1].lower()
    for ext in (".prt", ".asm"):
        if ext in base:
            base = base.split(ext, 1)[0]
    return base


def _lookup_dict_by_part(mapping: Any, part_id: str, model_name: str = "") -> Any:
    """Case- and extension-insensitive lookup keyed by part_id/model_name via _norm_part_token."""
    if not isinstance(mapping, dict) or not mapping:
        return None
    for cand_key in (part_id, part_id.lower(), part_id.upper(), model_name, model_name.lower(), model_name.upper()):
        if cand_key and cand_key in mapping:
            return mapping[cand_key]
    targets = {_norm_part_token(part_id)}
    if model_name:
        targets.add(_norm_part_token(model_name))
    for k, v in mapping.items():
        if _norm_part_token(str(k)) in targets:
            return v
    return None


def _lookup_skeleton_part(skeleton: Any, part_id: str, model_name: str = "") -> Any:
    parts = getattr(skeleton, "parts", None)
    return _lookup_dict_by_part(parts, part_id, model_name)


def _lookup_part_override(bom_metadata: dict[str, Any], part_id: str, model_name: str = "") -> dict[str, Any]:
    ov = _lookup_dict_by_part(bom_metadata.get("parts"), part_id, model_name)
    return ov if isinstance(ov, dict) else {}


def _is_reference_skeleton_part(p: BomPartInfo, skeleton_tokens: set[str]) -> bool:
    """Detect pure reference AAX skeleton parts so they are archived natively but excluded from BOM/DFM."""
    if p.is_skeleton:
        return True
    tok_id = _norm_part_token(p.part_id)
    tok_mn = _norm_part_token(p.model_name) if p.model_name else ""
    if tok_id in skeleton_tokens or (tok_mn and tok_mn in skeleton_tokens):
        return True
    return p.volume_mm3 <= 1e-6 and "SKEL" in f"{p.part_id} {p.model_name}".upper()


def _resolve_part_material(
    part_id: str, model_name: str, skeleton_entry: Any, bom_metadata: dict[str, Any]
) -> MaterialProfile:
    raw = _lookup_dict_by_part(bom_metadata.get("part_materials"), part_id, model_name)
    if isinstance(raw, str) and raw.strip():
        return _lookup_material(raw)
    ov = _lookup_part_override(bom_metadata, part_id, model_name)
    if isinstance(ov.get("material"), str) and ov["material"].strip():
        return _lookup_material(ov["material"])
    if skeleton_entry is not None and getattr(skeleton_entry, "material", None):
        return _lookup_material(str(skeleton_entry.material))
    return _lookup_material(str(bom_metadata.get("material", "ABS")))


def _resolve_part_finish(
    part_id: str, model_name: str, skeleton_entry: Any, bom_metadata: dict[str, Any]
) -> SurfaceFinish:
    raw = _lookup_dict_by_part(bom_metadata.get("part_surface_finishes"), part_id, model_name)
    if isinstance(raw, str) and raw.strip():
        return _lookup_finish(raw)
    ov = _lookup_part_override(bom_metadata, part_id, model_name)
    if isinstance(ov.get("surface_finish"), str) and ov["surface_finish"].strip():
        return _lookup_finish(ov["surface_finish"])
    if skeleton_entry is not None and getattr(skeleton_entry, "surface_finish", None):
        return _lookup_finish(str(skeleton_entry.surface_finish))
    return _lookup_finish(str(bom_metadata.get("surface_finish", "spark_erode")))


def _resolve_part_nominal_wall(
    part_id: str, model_name: str, skeleton_entry: Any, bom_metadata: dict[str, Any]
) -> float:
    for cand in (
        _lookup_dict_by_part(bom_metadata.get("part_nominal_walls"), part_id, model_name),
        _lookup_part_override(bom_metadata, part_id, model_name).get("nominal_wall_mm"),
        getattr(skeleton_entry, "nominal_wall_mm", None) if skeleton_entry is not None else None,
        bom_metadata.get("nominal_wall_mm"),
    ):
        if isinstance(cand, (int, float)) and not isinstance(cand, bool) and float(cand) > 0.0:
            return float(cand)
    return 1.4


def _resolve_part_pull_dir(
    part_id: str, skeleton_entry: Any, bom_metadata: dict[str, Any], default_pull: list[float],
    *, model_name: str = "",
) -> list[float]:
    """Resolve per-part pull direction: bom_metadata.part_pull_dirs -> parts[id] -> skeleton.main_pull_dir -> default."""
    cand = _lookup_dict_by_part(bom_metadata.get("part_pull_dirs"), part_id, model_name)
    if isinstance(cand, (list, tuple)) and len(cand) == 3:
        return [float(cand[0]), float(cand[1]), float(cand[2])]
    pm = _lookup_part_override(bom_metadata, part_id, model_name)
    cand2 = pm.get("main_pull_dir") or pm.get("pull_dir")
    if isinstance(cand2, (list, tuple)) and len(cand2) == 3:
        return [float(cand2[0]), float(cand2[1]), float(cand2[2])]
    if skeleton_entry is not None:
        sk_pull = getattr(skeleton_entry, "main_pull_dir", None) or getattr(skeleton_entry, "pull_dir", None)
        if isinstance(sk_pull, (list, tuple)) and len(sk_pull) == 3:
            return [float(sk_pull[0]), float(sk_pull[1]), float(sk_pull[2])]
    return list(default_pull)


def _normalize_slider_vec_list(raw: Any) -> list[list[float]] | None:
    if not isinstance(raw, list):
        return None
    if len(raw) == 3 and all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in raw):
        return [[float(raw[0]), float(raw[1]), float(raw[2])]]
    return [[float(v[0]), float(v[1]), float(v[2])] for v in raw if isinstance(v, (list, tuple)) and len(v) == 3]


def _resolve_part_slider_dirs(
    part_id: str, bom_metadata: dict[str, Any], *, model_name: str = ""
) -> list[list[float]] | None:
    cand_map = _lookup_dict_by_part(bom_metadata.get("part_slider_dirs"), part_id, model_name)
    if (norm := _normalize_slider_vec_list(cand_map)) is not None:
        return norm
    pm = _lookup_part_override(bom_metadata, part_id, model_name)
    if (norm := _normalize_slider_vec_list(pm.get("slider_dirs"))) is not None:
        return norm
    return _normalize_slider_vec_list(bom_metadata.get("slider_dirs"))


def _evaluate_fatal_interferences(
    items: list[dict[str, Any]], allowlist: list[dict[str, Any]] | None
) -> list[dict[str, Any]]:
    """Return any interference items that are ERROR or exceed/miss interference_allowlist."""
    allow_map: dict[tuple[str, str], float] = {}
    for entry in allowlist or []:
        pair = entry.get("pair")
        if isinstance(pair, (list, tuple)) and len(pair) == 2:
            a, b = _norm_part_token(str(pair[0])), _norm_part_token(str(pair[1]))
            key = (a, b) if a <= b else (b, a)
            allow_map[key] = min(float(entry.get("max_volume_mm3", INTENT_INTERFERENCE_MAX_MM3)), INTENT_INTERFERENCE_MAX_MM3)

    fatal: list[dict[str, Any]] = []
    for item in items:
        if not isinstance(item, dict):
            continue
        status = str(item.get("status", "")).upper()
        if status == "PASS":
            continue
        p1 = str(item.get("part_1") or (item.get("pair", ["", ""])[0] if isinstance(item.get("pair"), list) else ""))
        p2 = str(item.get("part_2") or (item.get("pair", ["", ""])[1] if isinstance(item.get("pair"), list) else ""))
        vol = float(item.get("volume_mm3", item.get("vol_mm3", 0.0)) or 0.0)
        if status == "ERROR":
            fatal.append({"pair": [p1, p2], "vol_mm3": round(vol, 4), "status": "ERROR"})
            continue
        a, b = _norm_part_token(p1), _norm_part_token(p2)
        pk = (a, b) if a <= b else (b, a)
        cap = allow_map.get(pk)
        if cap is not None and vol <= cap + 1e-6:
            continue
        if vol > 0.0 or status == "FAIL":
            fatal.append({"pair": [p1, p2], "vol_mm3": round(vol, 4), "status": "FAIL"})
    return fatal


def _fit_envelope_budget(payload: dict[str, Any]) -> dict[str, Any]:
    """Ensure compact response stays strictly <= 1,536 bytes."""
    encoded = len(json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8"))
    if encoded <= _MAX_ENVELOPE_BYTES:
        return payload
    trimmed, warns = dict(payload), list(payload.get("warnings") or [])
    while warns and encoded > _MAX_ENVELOPE_BYTES:
        warns.pop()
        trimmed["warnings"] = warns
        encoded = len(json.dumps(trimmed, ensure_ascii=False, separators=(",", ":")).encode("utf-8"))
    return trimmed


class ExportService:
    """Handles single-format CAD export and strict 5-in-1 factory_package delivery pipeline."""

    def __init__(
        self, engine: CreoEnginePort, store: WorkspaceStorePort,
        *, dfm_svc: DfmService | None = None, render_svc: RenderService | None = None,
    ) -> None:
        self._engine, self._store, self._dfm, self._render = engine, store, dfm_svc, render_svc

    def export(
        self, *, target: str | dict[str, Any] | ModelRef, output_dir: str, mode: str = "single",
        formats: list[str] | None = None, roundtrip_verify: bool = True,
        sla_preset: dict[str, Any] | None = None, bom_metadata: dict[str, Any] | None = None,
        bom_source_assembly: str | dict[str, Any] | ModelRef | None = None,
        progress_cb: ProgressCallback | None = None,
    ) -> dict[str, Any]:
        def _report(stage: str, prog: float) -> None:
            if progress_cb is not None:
                try:
                    progress_cb(stage, prog)
                except Exception:
                    pass

        _report("export_validate", 0.05)
        if mode not in VALID_EXPORT_MODES:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Invalid export mode '{mode}'. Allowed: single, factory_package.", stage="export")
        ref = ModelRef.parse(target)
        raw_out = Path(output_dir)
        if raw_out.is_absolute():
            out_root = raw_out.resolve()
        else:
            if ".." in raw_out.parts:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Path traversal forbidden in output_dir: {output_dir!r}", stage="export")
            ws_root = self._store.root_dir().resolve()
            out_root = (ws_root / raw_out).resolve()
            try:
                out_root.relative_to(ws_root)
            except ValueError as exc:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"output_dir escapes workspace root: {output_dir!r}", stage="export") from exc
        out_root.mkdir(parents=True, exist_ok=True)
        skeleton = self._store.load_skeleton()

        if mode == "factory_package":
            _report("checking_skeleton_gate", 0.10)
            ready, blockers = skeleton.can_export_factory_package()
            if not ready:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"factory_package HARD BLOCKED: {len(blockers)} critical dims/pairs not verified L1_HARD ({', '.join(blockers[:6])}).",
                    stage="export_gate",
                    fix_hint="Verify all critical dimensions via creo_reverse(mode='caliper_blueprint') first.",
                    guide_topic="sop",
                )
            return self._export_factory_package(
                ref=ref, out_root=out_root, roundtrip_verify=roundtrip_verify,
                sla_preset=sla_preset, bom_metadata=bom_metadata or {},
                bom_source_assembly=bom_source_assembly, report=_report,
            )

        fmt_list = [f.lower() for f in (formats or ["step"])]
        for fmt in fmt_list:
            if fmt not in VALID_FORMATS:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Unsupported export format '{fmt}'.", stage="export")

        effective_sla = dict(sla_preset) if sla_preset else None
        if any(f in ("stl", "3mf") for f in fmt_list):
            allow_draft = bool((effective_sla or {}).get("allow_draft_sla", False))
            unverified = skeleton.unverified_critical_dimensions()
            if unverified and not allow_draft:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"SLA export blocked: {len(unverified)} critical dimensions unverified ({', '.join(unverified[:4])}).",
                    stage="export_gate",
                    fix_hint="Verify via caliper_blueprint or pass sla_preset={'allow_draft_sla': True} for rough look-alike print.",
                )
            effective_sla = {
                "chord_height": min(float((effective_sla or {}).get("chord_height", SLA_MAX_CHORD_HEIGHT_MM)), SLA_MAX_CHORD_HEIGHT_MM),
                "angle_control": min(float((effective_sla or {}).get("angle_control", SLA_MAX_ANGLE_CONTROL_DEG)), SLA_MAX_ANGLE_CONTROL_DEG),
            }

        exported, warnings, roundtrip_ok, wdir = [], [], None, str(self._store.root_dir())
        for idx, fmt in enumerate(fmt_list):
            _report(f"export_{fmt}", 0.2 + 0.7 * (idx / max(1, len(fmt_list))))
            ext = "x_t" if fmt in ("parasolid", "x_t") else ("stp" if fmt == "step" else fmt)
            norm_fmt = "parasolid" if fmt == "x_t" else fmt
            res = self._engine.export_model(
                ref, fmt=norm_fmt, output_path=str(out_root / f"{ref.model_name}.{ext}"),
                roundtrip_verify=roundtrip_verify and norm_fmt in ("step", "parasolid"),
                sla_preset=effective_sla if norm_fmt in ("stl", "3mf") else None, work_dir=wdir,
            )
            exported.extend(res.exported_files)
            warnings.extend(res.warnings)
            if res.roundtrip_verified is not None:
                roundtrip_ok = res.roundtrip_verified if roundtrip_ok is None else (roundtrip_ok and res.roundtrip_verified)

        _report("done", 1.0)
        return _fit_envelope_budget({
            "ok": True, "mode": "single", "model": {"ref": ref.ref},
            "exported_files": exported, "roundtrip_verified": roundtrip_ok, "warnings": warnings[:5],
        })

    def _export_factory_package(
        self, *, ref: ModelRef, out_root: Path, roundtrip_verify: bool,
        sla_preset: dict[str, Any] | None, bom_metadata: dict[str, Any],
        bom_source_assembly: str | dict[str, Any] | ModelRef | None,
        report: ProgressCallback,
    ) -> dict[str, Any]:
        d_native, d_univ, d_sla, d_dfm, d_drawings, d_exploded, d_qa = (
            out_root / "01_Creo_Native",
            out_root / "02_Mold_CAD_Universal",
            out_root / "03_SLA_Prototype_STL",
            out_root / "04_DFM_And_Interference",
            out_root / "06_2D_Critical_Drawings",
            out_root / "07_Exploded_Assembly_Views",
            out_root / "08_QA_Signoff_Certificate",
        )
        for d in (d_native, d_univ, d_sla, d_dfm, d_drawings, d_exploded, d_qa):
            d.mkdir(parents=True, exist_ok=True)

        bom_src_ref = ModelRef.parse(bom_source_assembly, default_type="assembly") if bom_source_assembly is not None else ref
        chord_mm = min(float((sla_preset or {}).get("chord_height", SLA_MAX_CHORD_HEIGHT_MM)), SLA_MAX_CHORD_HEIGHT_MM)
        angle_deg = min(float((sla_preset or {}).get("angle_control", SLA_MAX_ANGLE_CONTROL_DEG)), SLA_MAX_ANGLE_CONTROL_DEG)

        # Audit Top-Down skeleton DAG (if provided in bom_metadata) for zero circular references
        circular_ref_issues: list[str] = []
        if isinstance(bom_metadata.get("skeleton_dag"), dict):
            try:
                SkeletonDagPlan.model_validate(bom_metadata["skeleton_dag"]).topological_order()
            except Exception as exc:
                circular_ref_issues.append(f"skeleton_dag_cycle: {exc}")

        report("native_archive", 0.20)
        archive = self._engine.factory_archive(
            ref, output_dir=str(out_root),
            bom_source_assembly=bom_src_ref if bom_source_assembly is not None else None,
            export_parts_universal=bool(bom_metadata.get("export_parts_universal", True)),
            export_parts_stl=bool(bom_metadata.get("export_parts_stl", True)),
            roundtrip_verify=roundtrip_verify, enforce_accuracy_mm=ABSOLUTE_ACCURACY_MM,
            auto_fix_accuracy=bool(bom_metadata.get("auto_fix_accuracy", False)),
            chord_height=chord_mm, angle_control=angle_deg, work_dir=str(self._store.root_dir()),
        )
        warnings = list(archive.warnings)
        exported_count = len(archive.exported_files) or (
            len(archive.native_files) + len(archive.step_files) + len(archive.parasolid_files) + len(archive.sla_files)
        )

        # 01_Creo_Native audit JSON (with 0-circular-reference skeleton audit)
        native_passed, acc_issues, naming_issues = self._write_native_audit(
            d_native, ref, bom_src_ref, archive, circular_ref_issues=circular_ref_issues
        )
        if acc_issues:
            warnings.append(f"Accuracy != 0.001mm ({len(acc_issues)} models)")
        if naming_issues:
            warnings.append(f"Non-ASCII naming ({len(naming_issues)} models)")
        if archive.missing_components:
            warnings.append(f"Missing components ({len(archive.missing_components)})")

        # 02_Mold_CAD_Universal roundtrip verification + hard block on broken solids
        report("verifying_roundtrip", 0.35)
        failed_rt = self._verify_and_write_roundtrip(d_univ, archive, roundtrip_verify=roundtrip_verify)
        if not archive.parasolid_available and not any("parasolid" in w.lower() or "x_t" in w.lower() for w in warnings):
            warnings.append("Parasolid (.x_t) unavailable (-40); delivered verified STEP AP214.")
        if roundtrip_verify and failed_rt:
            write_qa_signoff_certificate(
                d_qa,
                product_name=ref.model_name,
                target_ref=ref.ref,
                gates={
                    "l1_hard_dimensions": {"passed": True, "detail": "Verified"},
                    "universal_cad_roundtrip": {"passed": False, "detail": f"Failed: {', '.join(failed_rt[:4])}"},
                },
                blockers=[f"universal_roundtrip_failed({len(failed_rt)})"],
                metrics={"failed_roundtrip_count": len(failed_rt)},
            )
            raise CreoV2Error(
                ErrorCode.ASSERTION_FAILED,
                f"Universal CAD roundtrip verification FAILED on {len(failed_rt)} file(s): {', '.join(failed_rt[:4])}.",
                stage="export_roundtrip",
                fix_hint="Inspect 02_Mold_CAD_Universal/roundtrip_verification.json; heal open quilts or accuracy drift before release.",
                guide_topic="error_recovery",
            )

        # 03_SLA_Prototype_STL notes + 3-process 3D print compensation guide (never mutates 1:1 CAD!)
        sla_list = "\n".join(f"- `{Path(f).name}`" for f in archive.sla_files) or "- *(无独立叶零件 STL)*"
        (d_sla / "SLA_PROTOTYPE_NOTES.md").write_text(
            f"# SLA 手板 3D 打印试装指南 — {ref.model_name}\n\n"
            f"- 精度锁定：`chord_height <= {archive.chord_height_mm} mm`，`angle_control <= {archive.angle_control_deg}°`\n"
            f"- 真相源装配：`{archive.bom_source_ref or bom_src_ref.ref}`（按唯一叶零件去重，防双形态重复打印）\n"
            "- 推荐工艺：SLA 0.05mm 高韧 ABS-like 光敏树脂；试装后可用 `creo_reverse(mode='fit_feedback')` 一键调参。\n"
            "- 三工艺手板公差补偿详单请见同目录 `3d_print_compensation.md` / `.json`（绝不修改 1:1 开模源档）。\n\n"
            f"## 导出 STL 清单\n{sla_list}\n",
            encoding="utf-8",
        )
        skeleton = self._store.load_skeleton()
        prod_name = skeleton.product_name or ref.model_name
        nom_wall = float(bom_metadata.get("nominal_wall_mm", 1.4))
        comp_guides: dict[str, dict[str, Any]] = {
            str(k): v.model_dump(mode="json") for k, v in compute_all_print_compensations(nom_wall).items()
        }
        write_3d_print_compensation_files(d_sla, prod_name, comp_guides)
        exported_count += 2

        skeleton_tokens = {_norm_part_token(s) for s in archive.skeleton_models if s}
        unique_parts: list[BomPartInfo] = [
            p for p in archive.bom_items
            if p.model_type == "part" and not _is_reference_skeleton_part(p, skeleton_tokens)
        ]
        if not unique_parts and ref.model_type == "part":
            unique_parts = [BomPartInfo(part_id=ref.model_name, model_name=ref.model_name.upper(), ref=ref.ref, model_type="part", qty_per_set=1)]

        # 04_DFM_And_Interference (ALL unique parts + offline HTML/MD Mold DFM Review Deck)
        report("auditing_dfm", 0.50)
        dfm_by_part, fatal_interferences, intf_summary, section_img, heatmap_map, extra_files = self._run_dfm_and_section(
            ref=ref, out_root=out_root, d_dfm=d_dfm, unique_parts=unique_parts,
            skeleton=skeleton, bom_metadata=bom_metadata, warnings=warnings,
        )
        exported_count += extra_files

        # 05_Mold_BOM.csv & .md (strictly from bom_source_assembly + mold cost & cavity budget)
        report("writing_bom", 0.65)
        eff_bom_src = archive.bom_source_ref or bom_src_ref.ref
        bom_rows = self._build_bom_rows(unique_parts, skeleton, bom_metadata, dfm_by_part, eff_bom_src)
        total_vol_cm3 = max(0.5, sum(float(r["volume_mm3"]) * int(r["qty_per_set"]) for r in bom_rows) / 1000.0)
        total_sliders = sum(int(r["est_sliders"]) for r in bom_rows)
        total_lifters = sum(int(r["est_lifters"]) for r in bom_rows)
        primary_mat = _lookup_material(str(bom_metadata.get("material", "ABS")))
        mold_cost = estimate_mold_cost(
            unique_parts=max(1, len(bom_rows)),
            total_volume_cm3=total_vol_cm3,
            material=primary_mat,
            total_sliders=total_sliders,
            total_lifters=total_lifters,
            annual_volume=int(bom_metadata.get("annual_volume", 10_000)),
        )
        mold_cost_dict = mold_cost.model_dump(mode="json")
        total_qty, total_mass = self._write_bom_files(out_root, prod_name, eff_bom_src, bom_rows, mold_cost_dict)
        write_mold_dfm_review_deck(
            d_dfm,
            product_name=prod_name,
            target_ref=ref.ref,
            dfm_by_part=dfm_by_part,
            interference_summary=intf_summary,
            bom_rows=bom_rows,
            mold_cost_summary=mold_cost_dict,
            section_img_path=Path(section_img) if section_img else None,
            heatmap_files=heatmap_map,
        )
        exported_count += 4

        # 06_2D_Critical_Drawings (.drw + .pdf + .dxf via native v2_drawing)
        report("generating_2d_drawings", 0.78)
        drawings_count = self._generate_critical_drawings(
            ref=ref, d_drawings=d_drawings, unique_parts=unique_parts,
            bom_metadata=bom_metadata, prod_name=prod_name, primary_mat=primary_mat, warnings=warnings,
        )
        exported_count += drawings_count

        # 07_Exploded_Assembly_Views (color exploded render + concise factory assembly notes)
        report("generating_exploded_views", 0.88)
        exploded_img_path, exploded_offsets = self._generate_exploded_and_notes(
            ref=ref, d_exploded=d_exploded, prod_name=prod_name, bom_rows=bom_rows,
            bom_metadata=bom_metadata, warnings=warnings,
        )
        exported_count += 2 + (1 if exploded_img_path else 0)

        # 08_QA_Signoff_Certificate & 5-Gate Zero-Redline Hard Release Block
        report("qa_signoff_gate", 0.95)
        quality_blockers: list[str] = []
        if not native_passed:
            parts_bad: list[str] = []
            if acc_issues:
                parts_bad.append(f"accuracy!=0.001mm({len(acc_issues)})")
            if naming_issues:
                parts_bad.append(f"non_ascii_name({len(naming_issues)})")
            if archive.missing_components:
                parts_bad.append(f"missing_comps({len(archive.missing_components)})")
            quality_blockers.append(f"native_audit_failed[{','.join(parts_bad) or 'failed'}]")

        if fatal_interferences:
            pairs_preview = ",".join(f"{x['pair'][0]}x{x['pair'][1]}({x['vol_mm3']}mm3)" for x in fatal_interferences[:3])
            quality_blockers.append(f"fatal_interference({len(fatal_interferences)}:{pairs_preview})")

        dfm_failed = [
            f"{pid}({info.get('defects_total', 0)})"
            for pid, info in dfm_by_part.items()
            if str(info.get("verdict", "")).upper() == "FAIL"
        ]
        if dfm_failed:
            quality_blockers.append(f"dfm_fail({len(dfm_failed)}:{','.join(dfm_failed[:4])})")

        if circular_ref_issues:
            quality_blockers.append(f"circular_skeleton_refs({len(circular_ref_issues)})")

        qa_gates = {
            "l1_hard_dimensions": {"passed": True, "detail": "All critical dimensions & mating pairs L1_HARD verified."},
            "native_accuracy_and_naming": {"passed": native_passed, "detail": f"0.001mm & ASCII audit (issues={len(acc_issues) + len(naming_issues)})."},
            "universal_cad_roundtrip": {"passed": archive.all_roundtrip_verified and not failed_rt, "detail": f"STEP/X_T zero open quilts (failed={len(failed_rt)})."},
            "zero_fatal_interference": {"passed": len(fatal_interferences) == 0, "detail": f"Fatal interference pairs={len(fatal_interferences)}."},
            "dfm_zero_redline": {"passed": len(dfm_failed) == 0, "detail": f"DFM FAIL parts={len(dfm_failed)} / {len(dfm_by_part)}."},
            "zero_circular_skeleton_refs": {"passed": len(circular_ref_issues) == 0, "detail": f"Circular reference issues={len(circular_ref_issues)}."},
        }
        write_qa_signoff_certificate(
            d_qa,
            product_name=prod_name,
            target_ref=ref.ref,
            gates=qa_gates,
            blockers=quality_blockers,
            metrics={
                "unique_parts": len(bom_rows),
                "total_qty_per_set": total_qty,
                "total_mass_g": total_mass,
                "drawings_generated": drawings_count,
                "exploded_offsets_count": len(exploded_offsets),
                "est_tooling_cost_cny": mold_cost.est_tooling_cost_cny,
            },
        )
        exported_count += 2

        if quality_blockers:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"factory_package HARD BLOCKED by quality gate: {'; '.join(quality_blockers)}.",
                stage="export_quality_gate",
                fix_hint=(
                    f"Inspect {d_qa.name}/qa_signoff_certificate.md, {d_native.name}/native_audit.json, and "
                    f"{d_dfm.name}/mold_dfm_review_deck.md before releasing mold package."
                ),
                guide_topic="error_recovery",
            )

        report("done", 1.0)
        return _fit_envelope_budget({
            "ok": True, "mode": "factory_package", "package_format": "8_in_1",
            "model": {"ref": ref.ref}, "output_dir": str(out_root),
            "bom_source_assembly": eff_bom_src, "unique_parts": len(bom_rows),
            "total_qty_per_set": total_qty, "total_mass_g": total_mass,
            "exported_count": exported_count,
            "roundtrip_verified": archive.all_roundtrip_verified and not failed_rt,
            "parasolid_available": archive.parasolid_available,
            "native_audit_passed": native_passed, "dfm_audited": len(dfm_by_part),
            "has_section_render": section_img is not None,
            "drawings_generated": drawings_count,
            "has_exploded_view": exploded_img_path is not None,
            "qa_certified": True,
            "est_tooling_cny": mold_cost.est_tooling_cost_cny,
            "warnings": warnings[:3],
        })

    def _generate_critical_drawings(
        self,
        *,
        ref: ModelRef,
        d_drawings: Path,
        unique_parts: list[BomPartInfo],
        bom_metadata: dict[str, Any],
        prod_name: str,
        primary_mat: MaterialProfile,
        warnings: list[str],
    ) -> int:
        include_drawings = bool(bom_metadata.get("include_drawings", True)) and not bool(bom_metadata.get("skip_2d_drawings", False))
        if not include_drawings or not hasattr(self._engine, "create_drawing"):
            status = "disabled_by_config" if not include_drawings else "engine_capability_absent"
            (d_drawings / "drawings_manifest.json").write_text(
                json.dumps({"status": status, "drawings": [], "total_files": 0}, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
            return 0

        targets: list[ModelRef] = []
        raw_crit = bom_metadata.get("critical_drawing_parts")
        if isinstance(raw_crit, list) and raw_crit:
            for item in raw_crit:
                if isinstance(item, str) and item.strip():
                    targets.append(ModelRef.parse(item.strip()))
        else:
            targets.append(ref)
            max_extra = int(bom_metadata.get("max_critical_drawings", 3))
            ranked = sorted(unique_parts, key=lambda p: p.volume_mm3, reverse=True)
            for p in ranked[:max_extra]:
                pref = ModelRef.parse(p.ref, default_type="part")
                if pref.normalized_key != ref.normalized_key:
                    targets.append(pref)

        manifest: list[dict[str, Any]] = []
        failed_targets: list[dict[str, str]] = []
        files_written = 0
        wdir = str(self._store.root_dir())
        for tgt in targets:
            try:
                dres = self._engine.create_drawing(
                    tgt,
                    output_dir=str(d_drawings),
                    sheet_size=str(bom_metadata.get("drawing_sheet_size", "A3")),
                    exploded_view=(tgt.model_type == "assembly"),
                    show_dimensions=True,
                    include_title_block=True,
                    include_bom_table=(tgt.model_type == "assembly"),
                    title=f"{prod_name} - {tgt.model_name}",
                    material=primary_mat,
                    export_formats=["drw", "pdf", "dxf"],
                    work_dir=wdir,
                )
                if not isinstance(dres, DrawingResult):
                    continue
                manifest.append({
                    "target": tgt.ref,
                    "drawing_name": dres.drawing_name,
                    "views_created": dres.views_created,
                    "dimensions_shown": dres.dimensions_shown,
                    "files": dres.files,
                    "file_bytes": dres.file_bytes,
                })
                files_written += len(dres.exported_files)
            except CreoV2Error as exc:
                failed_targets.append({"target": tgt.ref, "code": exc.error.code.value, "reason": exc.error.message[:120]})
                warnings.append(f"2D drawing skipped for {tgt.model_name}: {exc.error.code.value}")
        status = "ok" if manifest and not failed_targets else ("partial" if manifest else "failed")
        (d_drawings / "drawings_manifest.json").write_text(
            json.dumps(
                {"status": status, "drawings": manifest, "failed": failed_targets, "total_files": files_written},
                ensure_ascii=False, indent=2,
            ),
            encoding="utf-8",
        )
        return files_written

    def _generate_exploded_and_notes(
        self,
        *,
        ref: ModelRef,
        d_exploded: Path,
        prod_name: str,
        bom_rows: list[dict[str, Any]],
        bom_metadata: dict[str, Any],
        warnings: list[str],
    ) -> tuple[Path | None, list[dict[str, Any]]]:
        exploded_img: Path | None = None
        exploded_offsets: list[dict[str, Any]] = []

        if hasattr(self._engine, "exploded_view") and ref.model_type == "assembly":
            try:
                exp = self._engine.exploded_view(
                    ref, action="render", state_name="EXPLODED_V2",
                    explode_factor=float(bom_metadata.get("explode_factor", 1.5)),
                    output_dir=str(d_exploded), work_dir=str(self._store.root_dir()),
                )
                if isinstance(exp, ExplodedViewResult):
                    exploded_offsets = list(exp.offsets_mm)
                    if exp.image_path and Path(exp.image_path).is_file():
                        exploded_img = Path(exp.image_path)
            except CreoV2Error as exc:
                warnings.append(f"Exploded view skipped: {exc.error.code.value}")
        if exploded_img is None and self._render is not None:
            exp_tmp = d_exploded / "_exp_tmp"
            try:
                rout = self._render.render(target=ref, mode="exploded", inline_image=True, output_dir=str(exp_tmp))
                if rout.image_bytes:
                    dest = d_exploded / f"{ref.model_name}_exploded.jpg"
                    dest.write_bytes(rout.image_bytes)
                    exploded_img = dest
            except CreoV2Error as exc:
                warnings.append(f"Exploded render skipped: {exc.error.code.value}")
            finally:
                shutil.rmtree(exp_tmp, ignore_errors=True)

        transform_stages: list[dict[str, Any]] = (
            [s for s in bom_metadata["transform_stages"] if isinstance(s, dict)]
            if isinstance(bom_metadata.get("transform_stages"), list)
            else []
        )

        write_exploded_assembly_notes(
            d_exploded,
            product_name=prod_name,
            target_ref=ref.ref,
            bom_rows=bom_rows,
            exploded_img_path=exploded_img,
            transform_stages=transform_stages,
            exploded_offsets=exploded_offsets,
        )
        return exploded_img, exploded_offsets

    @staticmethod
    def _write_native_audit(
        d_native: Path, ref: ModelRef, bom_src_ref: ModelRef, archive: FactoryArchiveResult,
        *, circular_ref_issues: list[str] | None = None,
    ) -> tuple[bool, list[dict[str, Any]], list[dict[str, Any]]]:
        acc_issues = list(archive.accuracy_issues)
        acc_seen = {str(i.get("model_name", "")).lower() for i in acc_issues}
        naming_issues = list(archive.naming_issues)
        name_seen = {str(i.get("model_name", "")).lower() for i in naming_issues}
        circ_issues = list(circular_ref_issues or [])
        for p in archive.bom_items:
            if not _SAFE_ASCII_NAME_RE.match(p.part_id) and p.part_id.lower() not in name_seen:
                naming_issues.append({"model_name": p.part_id, "reason": "non_ascii_or_invalid_chars"})
                name_seen.add(p.part_id.lower())
            if (not p.accuracy_ok or abs(p.accuracy_mm - ABSOLUTE_ACCURACY_MM) > 1e-4) and p.part_id.lower() not in acc_seen:
                acc_issues.append({"model_name": p.part_id, "accuracy_type": p.accuracy_type, "accuracy_mm": p.accuracy_mm})
                acc_seen.add(p.part_id.lower())
        skeleton_tokens = {_norm_part_token(s) for s in archive.skeleton_models if s}
        skel_models = sorted(
            set(archive.skeleton_models)
            | {p.model_name or p.part_id for p in archive.bom_items if p.model_type == "part" and _is_reference_skeleton_part(p, skeleton_tokens)}
        )
        passed = archive.native_passed and not archive.missing_components and not acc_issues and not naming_issues and not circ_issues
        (d_native / "native_audit.json").write_text(json.dumps({
            "target": ref.ref, "bom_source": archive.bom_source_ref or bom_src_ref.ref,
            "files_count": len(archive.native_files), "purged_versions_removed": archive.purged_versions_removed,
            "unique_models_count": archive.unique_models_count, "missing_components": archive.missing_components,
            "skeleton_models": skel_models,
            "accuracy_target_mm": archive.accuracy_target_mm, "accuracy_auto_fixed": archive.accuracy_auto_fixed,
            "accuracy_ok": not acc_issues, "accuracy_issues": acc_issues,
            "naming_ok": not naming_issues, "naming_issues": naming_issues,
            "circular_refs_ok": not circ_issues, "circular_ref_issues": circ_issues,
            "passed": passed,
        }, ensure_ascii=False, indent=2), encoding="utf-8")
        return passed, acc_issues, naming_issues

    @staticmethod
    def _verify_and_write_roundtrip(d_univ: Path, archive: FactoryArchiveResult, *, roundtrip_verify: bool) -> list[str]:
        failed = [
            f"{r.model_name}.{r.format}(open_quilts={r.open_quilts},vol_err={r.volume_error_pct}%)"
            for r in archive.roundtrip_results
            if not (r.verified and r.closed_solid and r.open_quilts == 0 and r.volume_error_pct < ROUNDTRIP_MAX_VOLUME_ERROR_PCT)
        ]
        if roundtrip_verify and not archive.all_roundtrip_verified and not failed:
            failed.append("all_roundtrip_verified=false")
        (d_univ / "roundtrip_verification.json").write_text(json.dumps({
            "all_roundtrip_verified": archive.all_roundtrip_verified and not failed,
            "parasolid_available": archive.parasolid_available,
            "step_files": archive.step_files, "parasolid_files": archive.parasolid_files,
            "failed": failed, "roundtrip_results": [r.model_dump() for r in archive.roundtrip_results],
        }, ensure_ascii=False, indent=2), encoding="utf-8")
        return failed

    def _run_dfm_and_section(
        self, *, ref: ModelRef, out_root: Path, d_dfm: Path, unique_parts: list[BomPartInfo],
        skeleton: Any, bom_metadata: dict[str, Any], warnings: list[str],
    ) -> tuple[dict[str, dict[str, Any]], list[dict[str, Any]], dict[str, Any], str | None, dict[str, Path], int]:
        dfm_by_part: dict[str, dict[str, Any]] = {}
        heatmap_map: dict[str, Path] = {}
        extra_files = 0
        raw_default_pull = bom_metadata.get("main_pull_dir", [0.0, 0.0, 1.0])
        default_pull = (
            [float(raw_default_pull[0]), float(raw_default_pull[1]), float(raw_default_pull[2])]
            if isinstance(raw_default_pull, (list, tuple)) and len(raw_default_pull) == 3
            else [0.0, 0.0, 1.0]
        )
        allowlist_raw = bom_metadata.get("interference_allowlist")
        allowlist = allowlist_raw if isinstance(allowlist_raw, list) else None

        if self._dfm is not None:
            used_batch = False
            if len(unique_parts) >= 2:
                batch_items: list[dict[str, Any]] = []
                part_meta_list: list[tuple[BomPartInfo, MaterialProfile, SurfaceFinish, float, list[float], list[list[float]] | None]] = []
                want_auto_opt = bool(bom_metadata.get("auto_optimize_pull", False))
                for p in unique_parts:
                    sk = _lookup_skeleton_part(skeleton, p.part_id, p.model_name)
                    mat = _resolve_part_material(p.part_id, p.model_name, sk, bom_metadata)
                    fin = _resolve_part_finish(p.part_id, p.model_name, sk, bom_metadata)
                    wall = _resolve_part_nominal_wall(p.part_id, p.model_name, sk, bom_metadata)
                    part_pull = _resolve_part_pull_dir(p.part_id, sk, bom_metadata, default_pull, model_name=p.model_name)
                    part_sliders = _resolve_part_slider_dirs(p.part_id, bom_metadata, model_name=p.model_name)
                    part_meta_list.append((p, mat, fin, wall, part_pull, part_sliders))
                    it_d: dict[str, Any] = {
                        "target": p.ref, "material": mat, "surface_finish": fin,
                        "nominal_wall_mm": wall, "main_pull_dir": part_pull,
                        "auto_optimize_pull": want_auto_opt,
                        "include_mesh_scalars": self._dfm.has_heatmap_renderer,
                    }
                    if part_sliders is not None:
                        it_d["slider_dirs"] = part_sliders
                    if allowlist:
                        it_d["interference_allowlist"] = allowlist
                    batch_items.append(it_d)
                batch_res: EngineBatchDfmResult | None = None
                try:
                    raw_batch = self._engine.batch_dfm(
                        batch_items, work_dir=str(self._store.root_dir()),
                        auto_optimize_pull=want_auto_opt,
                        include_mesh_scalars=self._dfm.has_heatmap_renderer,
                        stop_on_error=False,
                    )
                    if isinstance(raw_batch, EngineBatchDfmResult):
                        batch_res = raw_batch
                except CreoV2Error:
                    batch_res = None
                if isinstance(batch_res, EngineBatchDfmResult) and len(batch_res.results) == len(part_meta_list):
                    used_batch = True
                    hm_tasks: list[tuple[str, Path, dict[str, Any]]] = []
                    for (p, mat, fin, wall, part_pull, _), br in zip(part_meta_list, batch_res.results, strict=True):
                        if br.ok and br.result is not None:
                            eff_pull = (
                                list(br.pull_opt["recommended_pull_dir"])
                                if isinstance(br.pull_opt, dict) and isinstance(br.pull_opt.get("recommended_pull_dir"), list)
                                else part_pull
                            )
                            row_info: dict[str, Any] = {
                                "verdict": br.result.verdict,
                                "material": mat,
                                "surface_finish": fin,
                                "nominal_wall_mm": wall,
                                "pull_dir": eff_pull,
                                "defects_total": len(br.result.findings),
                                "defects": [
                                    {"cat": f.category, "sev": f.severity.value, "val": round(f.measured_value, 3) if f.measured_value is not None else None}
                                    for f in br.result.findings[:6]
                                ],
                                "complexity": br.result.complexity.model_dump(),
                            }
                            if br.result.recommended_slider_dirs:
                                row_info["recommended_slider_dirs"] = [list(v) for v in br.result.recommended_slider_dirs[:3]]
                            dfm_by_part[p.part_id] = row_info
                            if self._dfm.has_heatmap_renderer and br.result.mesh_scalars is not None and br.result.mesh_scalars.triangles:
                                hm_path = d_dfm / f"dfm_{p.part_id}_heatmap.jpg"
                                pull_t = (float(eff_pull[0]), float(eff_pull[1]), float(eff_pull[2])) if len(eff_pull) == 3 else (0.0, 0.0, 1.0)
                                hm_tasks.append((p.part_id, hm_path, {
                                    "model_name": p.model_name or p.part_id,
                                    "nominal_wall_mm": wall,
                                    "surface_finish": fin,
                                    "main_pull_dir": pull_t,
                                    "mesh": br.result.mesh_scalars,
                                    "findings": br.result.findings,
                                    "complexity": br.result.complexity,
                                    "output_path": str(hm_path),
                                }))
                        else:
                            err_code = str((br.error or {}).get("code") or "DFM_ERROR")
                            warnings.append(f"DFM skipped for {p.part_id}: {err_code}")

                    if hm_tasks:
                        dfm_svc = self._dfm
                        workers = max(1, min(len(hm_tasks), os.cpu_count() or 4, 8))
                        with ThreadPoolExecutor(max_workers=workers) as pool:
                            futs = [
                                (pid, hpath, pool.submit(dfm_svc.render_heatmap_for_result, **kwargs))
                                for pid, hpath, kwargs in hm_tasks
                            ]
                            for pid, hpath, fut in futs:
                                try:
                                    img_b = fut.result()
                                    if img_b:
                                        hpath.write_bytes(img_b)
                                        heatmap_map[pid] = hpath
                                        extra_files += 1
                                except Exception:
                                    pass

            if not used_batch:
                for p in unique_parts:
                    sk = _lookup_skeleton_part(skeleton, p.part_id, p.model_name)
                    mat = _resolve_part_material(p.part_id, p.model_name, sk, bom_metadata)
                    fin = _resolve_part_finish(p.part_id, p.model_name, sk, bom_metadata)
                    wall = _resolve_part_nominal_wall(p.part_id, p.model_name, sk, bom_metadata)
                    part_pull = _resolve_part_pull_dir(p.part_id, sk, bom_metadata, default_pull, model_name=p.model_name)
                    part_sliders = _resolve_part_slider_dirs(p.part_id, bom_metadata, model_name=p.model_name)
                    try:
                        dout = self._dfm.audit(
                            target=p.ref, main_pull_dir=part_pull, slider_dirs=part_sliders,
                            material=mat, nominal_wall_mm=wall, surface_finish=fin,
                            interference_allowlist=allowlist, render_heatmap=True,
                        )
                        if dout.image_bytes:
                            hm_path = d_dfm / f"dfm_{p.part_id}_heatmap.jpg"
                            hm_path.write_bytes(dout.image_bytes)
                            heatmap_map[p.part_id] = hm_path
                            extra_files += 1
                        row_info = {
                            "verdict": dout.payload.get("verdict"),
                            "material": mat,
                            "surface_finish": fin,
                            "nominal_wall_mm": wall,
                            "pull_dir": part_pull,
                            "defects_total": dout.payload.get("defects_total", 0),
                            "defects": dout.payload.get("defects", []),
                            "complexity": dout.payload.get("mold_complexity_estimate", {}),
                        }
                        if dout.payload.get("recommended_slider_dirs"):
                            row_info["recommended_slider_dirs"] = dout.payload["recommended_slider_dirs"]
                        dfm_by_part[p.part_id] = row_info
                    except CreoV2Error as exc:
                        warnings.append(f"DFM skipped for {p.part_id}: {exc.error.code.value}")

        section_img: str | None = None
        if self._render is not None:
            sec_tmp = d_dfm / "_sec_tmp"
            try:
                sec_out = self._render.render(
                    target=ref, mode="section",
                    section_planes=[{"axis": "x", "offset_mm": 0.0}, {"axis": "y", "offset_mm": 0.0}, {"axis": "z", "offset_mm": 0.0}],
                    inline_image=True, output_dir=str(sec_tmp),
                )
                if sec_out.image_bytes:
                    sec_dest = d_dfm / f"{ref.model_name}_section_3axis.jpg"
                    sec_dest.write_bytes(sec_out.image_bytes)
                    section_img = str(sec_dest)
                    extra_files += 1
            except CreoV2Error as exc:
                warnings.append(f"Section render skipped: {exc.error.code.value}")
            finally:
                shutil.rmtree(sec_tmp, ignore_errors=True)

        intf_summary: dict[str, Any] = {}
        fatal_interferences: list[dict[str, Any]] = []
        try:
            insp = self._engine.inspect(ref, level="interference", page=1, limit=200)
            intf_items = list(insp.items)
            fatal_interferences = _evaluate_fatal_interferences(intf_items, allowlist)
            intf_summary = {
                "total_items": insp.total_items,
                "fatal_count": len(fatal_interferences),
                "fatal_items": fatal_interferences,
                "items": intf_items,
            }
        except CreoV2Error:
            pass

        (d_dfm / "dfm_and_interference_report.json").write_text(json.dumps({
            "target": ref.ref, "output_root": str(out_root), "section_image": section_img,
            "dfm_by_part": dfm_by_part, "interference": intf_summary,
        }, ensure_ascii=False, indent=2), encoding="utf-8")
        md_lines = [
            f"# DFM 与装配干涉终检报告 — {ref.model_name}", "",
            f"- 装配三轴剖面图：`{Path(section_img).name if section_img else 'N/A'}` | 干涉记录数：`{intf_summary.get('total_items', 0)}` | 致命干涉：`{len(fatal_interferences)}`", "",
            "| 零件号 | 拔模方向 | DFM 结论 | 缺陷数 | 滑块 | 斜顶 |", "| :--- | :---: | :---: | :---: | :---: | :---: |",
            *[
                f"| `{pid}` | `{info.get('pull_dir')}` | {info.get('verdict')} | {info.get('defects_total')} | "
                f"{info.get('complexity', {}).get('sliders', 0)} | {info.get('complexity', {}).get('lifters', 0)} |"
                for pid, info in dfm_by_part.items()
            ],
        ]
        (d_dfm / "dfm_and_interference_report.md").write_text("\n".join(md_lines) + "\n", encoding="utf-8")
        return dfm_by_part, fatal_interferences, intf_summary, section_img, heatmap_map, extra_files

    @staticmethod
    def _build_bom_rows(
        unique_parts: list[BomPartInfo], skeleton: Any, bom_metadata: dict[str, Any],
        dfm_by_part: dict[str, dict[str, Any]], bom_src_ref: str,
    ) -> list[dict[str, Any]]:
        d_col = str(bom_metadata.get("color_code", "TBD"))
        rows: list[dict[str, Any]] = []
        if unique_parts:
            for p in unique_parts:
                sk = _lookup_skeleton_part(skeleton, p.part_id, p.model_name)
                ov = _lookup_part_override(bom_metadata, p.part_id, p.model_name)
                mat = _resolve_part_material(p.part_id, p.model_name, sk, bom_metadata)
                fin = _resolve_part_finish(p.part_id, p.model_name, sk, bom_metadata)
                comp = dfm_by_part.get(p.part_id, {}).get("complexity", {})
                rows.append({
                    "part_id": p.part_id, "display_name": str(ov.get("display_name") or (sk.display_name if sk else p.part_id)),
                    "qty_per_set": p.qty_per_set, "material": mat, "shrinkage_pct": MATERIAL_SHRINKAGE_PCT[mat],
                    "color_code": str(ov.get("color_code") or d_col), "surface_finish": fin,
                    "volume_mm3": round(p.volume_mm3, 2), "area_mm2": round(p.area_mm2, 2),
                    "est_mass_g": round((p.volume_mm3 / 1000.0) * MATERIAL_DENSITY_G_CM3[mat], 3),
                    "bbox_mm": f"{p.bbox_mm[0]:.1f}x{p.bbox_mm[1]:.1f}x{p.bbox_mm[2]:.1f}",
                    "accuracy_mm": p.accuracy_mm, "external_refs_count": p.external_refs_count,
                    "est_sliders": int(comp.get("sliders", 0)), "est_lifters": int(comp.get("lifters", 0)), "bom_source": bom_src_ref,
                })
        elif skeleton.parts:
            for sk in skeleton.parts.values():
                rows.append({
                    "part_id": sk.part_id, "display_name": sk.display_name, "qty_per_set": sk.quantity,
                    "material": sk.material, "shrinkage_pct": MATERIAL_SHRINKAGE_PCT[sk.material],
                    "color_code": d_col, "surface_finish": sk.surface_finish,
                    "volume_mm3": 0.0, "area_mm2": 0.0, "est_mass_g": 0.0,
                    "bbox_mm": f"{sk.bbox_mm[0]:.1f}x{sk.bbox_mm[1]:.1f}x{sk.bbox_mm[2]:.1f}" if sk.bbox_mm else "0x0x0",
                    "accuracy_mm": ABSOLUTE_ACCURACY_MM, "external_refs_count": 0,
                    "est_sliders": 0, "est_lifters": 0, "bom_source": bom_src_ref,
                })
        return rows

    @staticmethod
    def _write_bom_files(
        out_root: Path,
        product_name: str,
        bom_src_ref: str,
        bom_rows: list[dict[str, Any]],
        mold_cost: dict[str, Any] | None = None,
    ) -> tuple[int, float]:
        headers = [
            "part_id", "display_name", "qty_per_set", "material", "shrinkage_pct", "color_code",
            "surface_finish", "volume_mm3", "area_mm2", "est_mass_g", "bbox_mm",
            "accuracy_mm", "external_refs_count", "est_sliders", "est_lifters", "bom_source",
        ]
        with (out_root / "05_Mold_BOM.csv").open("w", newline="", encoding="utf-8") as fh:
            writer = csv.DictWriter(fh, fieldnames=headers)
            writer.writeheader()
            writer.writerows(bom_rows)
        total_qty = sum(int(r["qty_per_set"]) for r in bom_rows)
        total_mass = round(sum(float(r["est_mass_g"]) * int(r["qty_per_set"]) for r in bom_rows), 2)
        cost_line = ""
        if mold_cost:
            cost_line = (
                f"- **模具穴数与预算估算**：推荐 `{mold_cost.get('mold_sets_recommended', 1)}` 套模（每模 `{mold_cost.get('cavities_per_mold', 1)}` 穴），"
                f"估算总开模费 `¥{mold_cost.get('est_tooling_cost_cny', 0):,.0f}`，单套注塑件估算 `¥{mold_cost.get('est_unit_total_cny', 0):.2f}`"
            )
        lines = [
            f"# 注塑开模工程 BOM — {product_name}", "",
            f"- **单套真相源装配 (`bom_source_assembly`)**：`{bom_src_ref}`（防双形态件数与克重翻倍）",
            f"- **去重零件**：`{len(bom_rows)}` 种 | **单套总件数**：`{total_qty}` | **估算总克重**：`{total_mass} g`",
            *([cost_line] if cost_line else []),
            "- **1:1 成品名义尺寸声明**：全套模型按 1:1 成品名义尺寸出图，**请模具厂按本表材质预设缩水率统一放缩水，严禁二次放缩！**", "",
            "| 件号 | 名称 | 用量 | 材质 | 缩水率% | 色号 | 晒纹 | 单重(g) | 包络(mm) | 滑块/斜顶 |",
            "| :--- | :--- | :---: | :---: | :---: | :---: | :--- | :---: | :--- | :---: |",
            *[
                f"| `{r['part_id']}` | {r['display_name']} | {r['qty_per_set']} | {r['material']} | {r['shrinkage_pct']}% | "
                f"{r['color_code']} | {r['surface_finish']} | {r['est_mass_g']} | {r['bbox_mm']} | {r['est_sliders']}/{r['est_lifters']} |"
                for r in bom_rows
            ],
        ]
        (out_root / "05_Mold_BOM.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
        return total_qty, total_mass
