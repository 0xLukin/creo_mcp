"""ReverseExtEngine implementing ReverseEnginePort with fine-grained lazy optional dependencies."""

from __future__ import annotations

import json
import uuid
from pathlib import Path
from typing import Any

from creo_v2.adapters.reverse_ext.image_trace import trace_orthographic_image
from creo_v2.adapters.reverse_ext.mesh_engine import align_mesh_to_skeleton, slice_mesh_profiles
from creo_v2.adapters.reverse_ext.skeleton_engine import (
    apply_caliper_blueprint,
    apply_fit_feedback,
    build_review_checklist,
    merge_draft_into_skeleton,
    summarize_unverified_critical,
)
from creo_v2.adapters.reverse_ext.video_ingest import CodexCliConfig, MultiBackendMediaAnalyzer
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.reverse import (
    ConfidenceTier,
    DimensionCriticality,
    DimensionProvenance,
    DimensionSource,
)
from creo_v2.ports.media import MediaAnalysisPort, MediaAnalysisRequest, ProgressCallback
from creo_v2.ports.reverse_engine import ReverseEnginePort, ReverseResult
from creo_v2.ports.workspace_store import WorkspaceStorePort


class ReverseExtEngine(ReverseEnginePort):
    """Concrete ReverseEnginePort coordinating skeleton, image tracing, media ingest, and optional mesh ops."""

    def __init__(
        self,
        store: WorkspaceStorePort,
        media_analyzer: MediaAnalysisPort | None = None,
        *,
        codex_config: CodexCliConfig | None = None,
    ) -> None:
        self._store = store
        self._media_analyzer: MediaAnalysisPort = (
            media_analyzer if media_analyzer is not None else MultiBackendMediaAnalyzer(config=codex_config)
        )

    @property
    def media_analyzer(self) -> MediaAnalysisPort:
        return self._media_analyzer

    def _rel_display(self, path: str | Path) -> str:
        p = Path(path)
        try:
            return p.resolve().relative_to(self._store.root_dir().resolve()).as_posix()
        except ValueError:
            return str(p)

    def _compact_checklist(self, checklist: list[dict[str, Any]]) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        for item in checklist:
            short: dict[str, Any] = {"key": item["key"]}
            if "value_mm" in item:
                short["val"] = item["value_mm"]
            if "tier" in item:
                short["tier"] = item["tier"]
            if "anomalies" in item:
                short["flags"] = item["anomalies"]
            out.append(short)
        return out

    def _fit_envelope_budget(self, result: ReverseResult, *, max_bytes: int = 1536) -> ReverseResult:
        """Guarantee ReverseResult.to_compact_dict() stays strictly <= 1,536 bytes UTF-8."""
        cur = result
        for lim_a, lim_c, msg_len in ((5, 5, 36), (4, 3, 28), (3, 2, 20), (2, 1, 16)):
            if len(json.dumps(cur.to_compact_dict(), ensure_ascii=False).encode("utf-8")) <= max_bytes:
                return cur
            cur = cur.model_copy(
                update={
                    "anomalies": [a.model_copy(update={"message": a.message[:msg_len]}) for a in cur.anomalies[:lim_a]],
                    "review_checklist": cur.review_checklist[:lim_c],
                    "warnings": [w[:48] for w in cur.warnings[:1]],
                }
            )
        return cur

    def video_ingest(
        self,
        inputs: dict[str, Any],
        *,
        progress_cb: ProgressCallback | None = None,
    ) -> ReverseResult:
        """Run zero-extra-fee audio/video ingestion, 4 anomaly guards, and monotonic skeleton merge."""
        raw_inputs = dict(inputs)
        chain_checks_raw = raw_inputs.pop("chain_checks", None)
        raw_inputs.setdefault("workspace_root", str(self._store.root_dir()))
        try:
            req = MediaAnalysisRequest.model_validate(raw_inputs)
        except Exception as exc:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"video_ingest 请求参数无效: {exc}",
                stage="reverse",
                guide_topic="astra_prompt",
            ) from exc

        raw_out = self._media_analyzer.analyze(req, progress_cb=progress_cb)
        if raw_out.status == "fallback_required":
            fb: dict[str, Any] = {
                "fallback_backend": raw_out.fallback_backend or "paste",
                "fallback_reason": raw_out.fallback_reason,
                "prompt_resource": raw_out.prompt_resource,
            }
            if raw_out.upgrade_cmd:
                fb["upgrade_cmd"] = raw_out.upgrade_cmd
            return ReverseResult(
                ok=True, mode="video_ingest", status="fallback_required",
                summary={"backend_attempted": raw_out.backend_used},
                ortho_keyframes=raw_out.ortho_keyframes, fallback=fb,
                warnings=raw_out.warnings, next_step=raw_out.next_step,
            )
        if raw_out.draft is None:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "媒体分析缺少 draft 数据。", stage="reverse")

        chain_checks: list[tuple[str, list[str], float]] | None = None
        if isinstance(chain_checks_raw, list):
            chain_checks = [
                (
                    (str(e.get("name", f"chain_{i}")), [str(k) for k in e.get("keys", [])], float(e["expected_total_mm"]))
                    if isinstance(e, dict)
                    else (str(e[0]), [str(k) for k in e[1]], float(e[2]))
                )
                for i, e in enumerate(chain_checks_raw)
            ]

        ingest_id = f"ing_{uuid.uuid4().hex[:10]}"
        report = merge_draft_into_skeleton(self._store.load_skeleton(), raw_out.draft, chain_checks=chain_checks)
        skeleton_path = self._store.save_skeleton(report.skeleton)
        checklist = build_review_checklist(report.skeleton)
        tier_stats = summarize_unverified_critical(report.skeleton)

        artifact_path = self._store.save_ingest_artifact(
            ingest_id,
            {
                "ingest_id": ingest_id, "backend_used": raw_out.backend_used,
                "audio_track_analyzed": raw_out.audio_track_analyzed, "raw_json": raw_out.raw_json,
                "draft": raw_out.draft.model_dump(mode="json"), "ortho_keyframes": raw_out.ortho_keyframes,
                "anomalies": [a.model_dump(mode="json") for a in report.anomalies],
                "review_checklist": checklist, "protected_l1_dimensions": report.protected_l1_dimensions,
            },
        )

        warnings = list(raw_out.warnings)
        if not raw_out.audio_track_analyzed and not any("audio_track_analyzed" in w for w in warnings):
            warnings.append("未分析口述音轨 (audio_track_analyzed=false)，请用 caliper_blueprint 补录硬尺寸。")
        if report.protected_l1_dimensions:
            warnings.append(f"已保护 {len(report.protected_l1_dimensions)} 项既有 L1_HARD 核销尺寸不被覆盖。")

        res = ReverseResult(
            ok=True, mode="video_ingest", status="ok",
            summary={
                "backend": raw_out.backend_used, "audio_track_analyzed": raw_out.audio_track_analyzed,
                "parts_added": len(report.added_parts), "dims_added": len(report.added_dimensions),
                "l1_protected": len(report.protected_l1_dimensions),
                "unverified_critical": tier_stats["unverified_critical"], "anomalies": len(report.anomalies),
            },
            skeleton_path=self._rel_display(skeleton_path),
            ingest_artifact_path=self._rel_display(artifact_path),
            review_checklist=self._compact_checklist(checklist),
            anomalies=[a.model_copy(update={"message": a.message[:48]}) for a in report.anomalies],
            ortho_keyframes=[self._rel_display(kf) for kf in raw_out.ortho_keyframes],
            warnings=warnings[:2],
            next_step=f"复核 {len(checklist)} 项待核销尺寸后调 caliper_blueprint 升格 L1_HARD。",
        )
        return self._fit_envelope_budget(res)

    def image_trace(self, inputs: dict[str, Any]) -> ReverseResult:
        """Trace an orthographic cutting-mat photo with parallax-free caliper_bbox_mm anchoring."""
        raw_path = inputs.get("image_path")
        if not isinstance(raw_path, str) or not raw_path.strip():
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "image_trace 必须提供 image_path。", stage="reverse")
        img_path = Path(raw_path)
        if not img_path.is_absolute():
            img_path = self._store.root_dir() / img_path

        raw_bbox = inputs.get("caliper_bbox_mm")
        caliper_bbox: tuple[float, float] | None = None
        if raw_bbox is not None:
            if not isinstance(raw_bbox, (list, tuple)) or len(raw_bbox) != 2:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "caliper_bbox_mm 必须为 [W, H]。", stage="reverse")
            caliper_bbox = (float(raw_bbox[0]), float(raw_bbox[1]))

        raw_corners = inputs.get("mat_corners_px")
        mat_corners = (
            [(float(pt[0]), float(pt[1])) for pt in raw_corners]
            if isinstance(raw_corners, list) and len(raw_corners) == 4
            else None
        )
        raw_mat_size = inputs.get("mat_size_mm")
        mat_size = (
            (float(raw_mat_size[0]), float(raw_mat_size[1]))
            if isinstance(raw_mat_size, (list, tuple)) and len(raw_mat_size) == 2
            else None
        )
        part_id = str(inputs["part_id"]) if isinstance(inputs.get("part_id"), str) else None

        result = trace_orthographic_image(
            img_path, caliper_bbox_mm=caliper_bbox, grid_spacing_mm=float(inputs.get("grid_spacing_mm", 10.0)),
            mat_corners_px=mat_corners, mat_size_mm=mat_size,
            scale_px_per_mm=float(inputs["scale_px_per_mm"]) if inputs.get("scale_px_per_mm") is not None else None,
            part_id=part_id, origin=str(inputs.get("origin", "center")), fit_tol_mm=float(inputs.get("fit_tol_mm", 0.08)),
        )

        skeleton_path_str: str | None = None
        if part_id and caliper_bbox is not None and bool(inputs.get("save_to_skeleton", False)):
            skel = self._store.load_skeleton().model_copy(deep=True)
            for tag, val in (("w", caliper_bbox[0]), ("h", caliper_bbox[1])):
                skel.dimensions[f"{part_id}_trace_{tag}"] = DimensionProvenance(
                    value_mm=round(val, 3), raw_value_mm=round(val, 3), source=DimensionSource.CALIPER,
                    tier=ConfidenceTier.L1_HARD, confidence=1.0, verified=True,
                    criticality=DimensionCriticality.ENVELOPE, part_id=part_id,
                )
            skeleton_path_str = self._rel_display(self._store.save_skeleton(skel))

        summary: dict[str, Any] = {
            "scale_source": result.scale_source, "rectified": result.rectified, "tilt_deg": result.perspective_tilt_deg,
            "fitted_bbox_mm": list(result.fitted_bbox_mm), "entities": result.entity_counts,
        }
        if result.holes:
            summary["holes"] = len(result.holes)
        if result.bbox_error_mm is not None:
            summary["bbox_error_mm"] = list(result.bbox_error_mm)
        if result.parallax_correction_pct is not None:
            summary["parallax_correction_pct"] = list(result.parallax_correction_pct)

        artifact_str: str | None = None
        if len(result.sketch_yaml.encode("utf-8")) > 900:
            ap = self._store.save_ingest_artifact(f"sketch_{part_id or uuid.uuid4().hex[:8]}", {"sketch_yaml": result.sketch_yaml, "entities": result.entities})
            artifact_str = self._rel_display(ap)

        return ReverseResult(
            ok=True, mode="image_trace", status="ok", summary=summary,
            skeleton_path=skeleton_path_str, ingest_artifact_path=artifact_str,
            sketch_yaml=result.sketch_yaml, warnings=result.warnings,
            next_step="可将 sketch_yaml 直接喂给 creo_model 作为主外形草图。",
        )

    def caliper_blueprint(self, inputs: dict[str, Any]) -> ReverseResult:
        return apply_caliper_blueprint(self._store, inputs)

    def fit_feedback(self, inputs: dict[str, Any]) -> ReverseResult:
        return self._fit_envelope_budget(apply_fit_feedback(self._store, inputs))

    def _resolve_mesh_input(self, inputs: dict[str, Any], mode_name: str) -> Path:
        raw = inputs.get("mesh_path")
        if not isinstance(raw, str) or not raw.strip():
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"{mode_name} 必须提供 mesh_path (STL/OBJ/PLY)。", stage="reverse")
        mpath = Path(raw)
        return mpath if mpath.is_absolute() else self._store.root_dir() / mpath

    def mesh_align(self, inputs: dict[str, Any]) -> ReverseResult:
        mpath = self._resolve_mesh_input(inputs, "mesh_align")
        out_raw = inputs.get("output_path")
        out_path = (
            Path(out_raw)
            if isinstance(out_raw, str) and out_raw.strip()
            else self._store.root_dir() / ".creo_v2" / "ingest" / f"{mpath.stem}_aligned.stl"
        )
        caliper_bbox: tuple[float, float, float] | None = None
        raw_bbox = inputs.get("caliper_bbox_mm")
        if raw_bbox is not None:
            if not isinstance(raw_bbox, (list, tuple)) or len(raw_bbox) != 3:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "caliper_bbox_mm 必须为长度 3 的 [X, Y, Z] 毫米值。", stage="reverse")
            caliper_bbox = (float(raw_bbox[0]), float(raw_bbox[1]), float(raw_bbox[2]))

        res = align_mesh_to_skeleton(
            mpath,
            out_path,
            align_mode=str(inputs["align_mode"]) if isinstance(inputs.get("align_mode"), str) else None,
            plane_points_mm=inputs.get("plane_points_mm"),
            x_axis_points_mm=inputs.get("x_axis_points_mm"),
            flip_normal=bool(inputs.get("flip_normal", False)),
            origin_mode=str(inputs.get("origin_mode", "center_xy_min_z")),
            caliper_bbox_mm=caliper_bbox,
            apply_shrinkage=bool(inputs.get("apply_shrinkage", False)),
        )
        return ReverseResult(
            ok=True,
            mode="mesh_align",
            status="ok",
            summary={
                "aligned_path": self._rel_display(res.aligned_path),
                "align_mode": res.align_mode,
                "raw_bbox_mm": [round(v, 3) for v in res.raw_bbox_mm],
                "bbox_mm": [round(v, 3) for v in res.aligned_bbox_mm],
                "scale_factors": [round(v, 4) for v in res.scale_factors],
                "watertight": res.watertight,
            },
            next_step="可使用 mesh_slice 按多高度 Z/X/Y 提取干净草图截面 YAML。",
        )

    def mesh_slice(self, inputs: dict[str, Any]) -> ReverseResult:
        mpath = self._resolve_mesh_input(inputs, "mesh_slice")
        axis = str(inputs.get("axis", "z"))
        heights_raw = inputs.get("heights_mm")
        heights: list[float] | None = None
        if heights_raw is not None:
            if not isinstance(heights_raw, (list, tuple)) or not heights_raw:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "heights_mm 必须为非空毫米数值列表。", stage="reverse")
            heights = [float(v) for v in heights_raw]
        elif inputs.get("offset_mm") is not None:
            heights = [float(inputs["offset_mm"])]
        elif inputs.get("z_mm") is not None:
            heights = [float(inputs["z_mm"])]

        part_id = str(inputs["part_id"]) if isinstance(inputs.get("part_id"), str) else None
        res = slice_mesh_profiles(
            mpath,
            axis=axis,
            heights_mm=heights,
            fit_tol_mm=float(inputs.get("fit_tol_mm", 0.03)),
            part_id=part_id,
        )
        artifact_str: str | None = None
        inline_yaml: str | None = res.sketch_yaml
        if len(res.sketch_yaml.encode("utf-8")) > 900:
            ap = self._store.save_ingest_artifact(
                f"mesh_slice_{part_id or mpath.stem}_{uuid.uuid4().hex[:6]}",
                {"sketch_yaml": res.sketch_yaml, "axis": res.axis, "max_fit_error_mm": res.max_fit_error_mm},
            )
            artifact_str = self._rel_display(ap)
            inline_yaml = None

        return ReverseResult(
            ok=True,
            mode="mesh_slice",
            status="ok",
            summary={
                "axis": res.axis,
                "slice_count": res.slice_count,
                "loop_count": res.loop_count,
                "max_fit_error_mm": res.max_fit_error_mm,
                "entities": res.entity_counts,
            },
            ingest_artifact_path=artifact_str,
            sketch_yaml=inline_yaml,
            warnings=res.warnings,
            next_step="草图切片已拟合完成（Ø<5mm 精密孔/销须经 caliper_blueprint 卡尺覆盖核销）。",
        )


def create_reverse_engine(
    store: WorkspaceStorePort,
    media_analyzer: MediaAnalysisPort | None = None,
) -> ReverseEnginePort:
    """Composition-root factory wired by mcp/bootstrap.py."""
    return ReverseExtEngine(store, media_analyzer=media_analyzer)
