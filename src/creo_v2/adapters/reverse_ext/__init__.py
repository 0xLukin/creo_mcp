"""Offline reverse-engineering adapters (skeleton, orthographic trace, zero-fee media ingest).

Lazy-loading boundary: importing this package requires ONLY stdlib + PyYAML + Pydantic.
Heavy optional dependencies (cv2, PIL, numpy, trimesh, scipy, openai, httpx) are imported
lazily inside the specific operations that need them.
"""

from __future__ import annotations

from creo_v2.adapters.reverse_ext.dfm_heatmap import (
    SoftwareDfmHeatmapRenderer,
    create_dfm_heatmap_renderer,
)
from creo_v2.adapters.reverse_ext.engine import ReverseExtEngine, create_reverse_engine
from creo_v2.adapters.reverse_ext.mesh_engine import (
    MeshAlignResult,
    MeshSliceResult,
    align_mesh_to_skeleton,
    slice_mesh_profiles,
)
from creo_v2.adapters.reverse_ext.skeleton_engine import (
    MatingToleranceGuidance,
    MergeReport,
    apply_caliper_blueprint,
    apply_fit_feedback,
    build_fit_feedback_plan_yaml,
    build_review_checklist,
    compute_mating_guidance,
    load_skeleton_yaml,
    merge_draft_into_skeleton,
    parse_fit_feedback_text,
    run_anomaly_guards,
    save_skeleton_yaml,
)
from creo_v2.adapters.reverse_ext.video_ingest import (
    CodexCliConfig,
    MultiBackendMediaAnalyzer,
    ReadOnlyStagingArea,
    build_minimal_env,
    parse_untrusted_payload,
    resolve_codex_invocation,
    validate_media_path,
)
from creo_v2.adapters.reverse_ext.visual_diff import (
    SixViewVisualDiffResult,
    VisualDiffResult,
    compute_six_view_visual_diff,
    compute_visual_diff,
)

__all__ = [
    "CodexCliConfig",
    "MatingToleranceGuidance",
    "MergeReport",
    "MeshAlignResult",
    "MeshSliceResult",
    "MultiBackendMediaAnalyzer",
    "ReadOnlyStagingArea",
    "ReverseExtEngine",
    "SixViewVisualDiffResult",
    "SoftwareDfmHeatmapRenderer",
    "VisualDiffResult",
    "align_mesh_to_skeleton",
    "apply_caliper_blueprint",
    "apply_fit_feedback",
    "build_fit_feedback_plan_yaml",
    "build_minimal_env",
    "build_review_checklist",
    "compute_mating_guidance",
    "compute_six_view_visual_diff",
    "compute_visual_diff",
    "create_dfm_heatmap_renderer",
    "create_reverse_engine",
    "load_skeleton_yaml",
    "merge_draft_into_skeleton",
    "parse_fit_feedback_text",
    "parse_untrusted_payload",
    "resolve_codex_invocation",
    "run_anomaly_guards",
    "save_skeleton_yaml",
    "slice_mesh_profiles",
    "validate_media_path",
]
