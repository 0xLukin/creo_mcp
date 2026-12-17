"""Creo native engine abstract port (Protocol) and transport-agnostic DTOs (Phase 1 + Phase 2)."""

from __future__ import annotations

from typing import Any, Literal, Protocol, runtime_checkable

from pydantic import BaseModel, ConfigDict, Field

from creo_v2.domain.dfm_rules import DfmFinding, MoldComplexityEstimate
from creo_v2.domain.models import (
    GeometryFingerprint,
    ModelChanges,
    ModelIdentity,
    ModelRef,
    ModelSummary,
    ModelType,
)
from creo_v2.ports.dfm_heatmap import DfmMeshScalars


class SessionSnapshot(BaseModel):
    model_config = ConfigDict(extra="forbid")

    connected: bool = False
    daemon_pid: int | None = None
    daemon_state: Literal["idle", "busy", "offline"] = "offline"
    creo_alive: bool = False
    gui_available: bool = True
    active_model: str | None = None
    open_models: list[str] = Field(default_factory=list)
    work_dir: str | None = None
    licenses: dict[str, bool] = Field(default_factory=dict)
    callback_ready: bool | None = None


class EngineInspectResult(BaseModel):
    model_config = ConfigDict(extra="forbid")

    model: ModelIdentity
    summary: ModelSummary
    level: str = "summary"
    items: list[dict[str, Any]] = Field(default_factory=list)
    page: int = 1
    total_items: int = 0
    selector_anchors: list[dict[str, Any]] = Field(default_factory=list)
    fingerprint: GeometryFingerprint | None = None
    bbox_min: tuple[float, float, float] | None = None
    bbox_max: tuple[float, float, float] | None = None
    suppressed_features: int = 0
    feature_type_counts: dict[str, int] = Field(default_factory=dict)
    mass_properties: dict[str, Any] | None = None
    components: list[dict[str, Any]] = Field(default_factory=list)
    external_refs_targets: list[str] = Field(default_factory=list)
    elapsed_ms: int = 0


class EngineRenderResult(BaseModel):
    model_config = ConfigDict(extra="forbid")

    image_paths: list[str] = Field(default_factory=list)
    mode: str = "single"
    views: list[str] = Field(default_factory=list)
    elapsed_ms: int = 0
    model_mutated: bool = False


class EngineExecResult(BaseModel):
    model_config = ConfigDict(extra="forbid")

    ok: bool = True
    model: ModelIdentity
    summary: ModelSummary
    fingerprint: GeometryFingerprint
    changes: ModelChanges = Field(default_factory=ModelChanges)
    produced_models: list[dict[str, Any]] = Field(default_factory=list)
    saved_reloaded: bool = True
    assertions_passed: bool = True
    preview_path: str | None = None
    extra_meta: dict[str, Any] = Field(default_factory=dict)
    elapsed_ms: int = 0


class BomPartInfo(BaseModel):
    """Deduplicated single-set part record extracted from bom_source_assembly (prevents dual-mode doubling)."""

    model_config = ConfigDict(extra="ignore")

    part_id: str
    model_name: str = ""
    ref: str
    model_type: str = "part"
    qty_per_set: int = 1
    volume_mm3: float = 0.0
    area_mm2: float = 0.0
    bbox_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)
    accuracy_type: str = "absolute"
    accuracy_mm: float = 0.001
    accuracy_ok: bool = True
    external_refs_count: int = 0
    naming_ok: bool = True
    is_skeleton: bool = False
    disk_file: str | None = None


class RoundtripRecord(BaseModel):
    """Single STEP/Parasolid re-import verification record from v2_factory_archive."""

    model_config = ConfigDict(extra="ignore")

    format: str
    model_name: str
    file: str = ""
    bytes: int = 0
    verified: bool = False
    closed_solid: bool = False
    solid_bodies: int = 0
    open_quilts: int = 0
    volume_error_pct: float = 0.0
    leaf_parts_checked: int = 0


class FactoryArchiveResult(BaseModel):
    """Unified result of CreoEnginePort.factory_archive (v2_factory_archive: 01+02+03+BOM)."""

    model_config = ConfigDict(extra="forbid")

    target: str = ""
    target_model_name: str = ""
    target_model_type: str = "part"
    output_dir: str = ""
    # 01_Creo_Native
    native_dir: str = ""
    native_files: list[str] = Field(default_factory=list)
    purged_versions_removed: int = 0
    unique_models_count: int = 0
    missing_components: list[str] = Field(default_factory=list)
    accuracy_target_mm: float = 0.001
    accuracy_auto_fixed: list[str] = Field(default_factory=list)
    accuracy_ok: bool = True
    accuracy_issues: list[dict[str, Any]] = Field(default_factory=list)
    naming_ok: bool = True
    naming_issues: list[dict[str, Any]] = Field(default_factory=list)
    skeleton_models: list[str] = Field(default_factory=list)
    native_passed: bool = True
    # 02_Mold_CAD_Universal
    universal_dir: str = ""
    step_files: list[str] = Field(default_factory=list)
    parasolid_files: list[str] = Field(default_factory=list)
    parasolid_available: bool = True
    roundtrip_results: list[RoundtripRecord] = Field(default_factory=list)
    all_roundtrip_verified: bool = True
    # 03_SLA_Prototype_STL
    sla_dir: str = ""
    sla_files: list[str] = Field(default_factory=list)
    chord_height_mm: float = 0.015
    angle_control_deg: float = 0.5
    # BOM (strictly from bom_source_assembly)
    bom_source_assembly: str = ""
    bom_source_ref: str = ""
    total_unique_parts: int = 0
    total_instances: int = 0
    total_volume_mm3: float = 0.0
    bom_items: list[BomPartInfo] = Field(default_factory=list)
    # Overall
    exported_files: list[str] = Field(default_factory=list)
    roundtrip_verified: bool = True
    warnings: list[str] = Field(default_factory=list)
    elapsed_ms: int = 0


class EngineExportResult(BaseModel):
    model_config = ConfigDict(extra="forbid")

    exported_files: list[str] = Field(default_factory=list)
    roundtrip_verified: bool | None = None
    closed_solid: bool | None = None
    open_quilts: int | None = None
    volume_error_pct: float | None = None
    warnings: list[str] = Field(default_factory=list)
    elapsed_ms: int = 0


class AssembledComponent(BaseModel):
    """Recursive leaf/sub-assembly component instance returned by v2_assemble."""

    model_config = ConfigDict(extra="ignore")

    instance_name: str = ""
    model_name: str
    model_type: str = "part"
    comp_id_path: list[int] = Field(default_factory=list)
    depth: int = 1
    shared_instance_count: int = 1
    transform_4x4: list[list[float]] | None = None
    world_bbox_mm: dict[str, list[float]] | list[float] | None = None


class InterferenceItem(BaseModel):
    """Single interference pair reported by ProFitGlobalinterferenceCompute."""

    model_config = ConfigDict(extra="ignore")

    part_1: str
    comp_path_1: list[int] = Field(default_factory=list)
    part_2: str
    comp_path_2: list[int] = Field(default_factory=list)
    volume_mm3: float = 0.0
    status: str = "FAIL"
    allowlist_reason: str | None = None


class InterferenceSummary(BaseModel):
    """Three-tier interference matrix summary from v2_assemble."""

    model_config = ConfigDict(extra="ignore")

    verdict: Literal["PASS", "PASS_WITH_INTENT", "FAIL"] = "PASS"
    total_pairs: int = 0
    failed_pairs: int = 0
    allowed_pairs: int = 0
    items: list[InterferenceItem] = Field(default_factory=list)


class ClearanceItem(BaseModel):
    """Minimum clearance pair reported by ProFitClearanceCompute."""

    model_config = ConfigDict(extra="ignore")

    part_1: str
    comp_path_1: list[int] = Field(default_factory=list)
    part_2: str
    comp_path_2: list[int] = Field(default_factory=list)
    clearance_mm: float
    point_1: list[float] | None = None
    point_2: list[float] | None = None


class KinematicStepResult(BaseModel):
    """Single step verdict during Pin/Slider JAS kinematic sweep."""

    model_config = ConfigDict(extra="ignore")

    value: float
    verdict: Literal["PASS", "PASS_WITH_INTENT", "FAIL"] = "PASS"
    failed_pairs: int = 0
    allowed_pairs: int = 0
    max_interference_mm3: float = 0.0
    min_clearance_mm: float | None = None
    collision_pairs: list[Any] = Field(default_factory=list)


class KinematicSweepResult(BaseModel):
    """Aggregated motion-envelope sweep outcome from v2_assemble."""

    model_config = ConfigDict(extra="ignore")

    instance_name: str = ""
    joint_type: Literal["pin", "slider"] = "pin"
    unit: Literal["deg", "mm"] = "deg"
    steps_evaluated: int = 0
    verdict: Literal["PASS", "PASS_WITH_INTENT", "FAIL"] = "PASS"
    min_clearance_mm: float | None = None
    min_clearance_at: float | None = None
    first_collision_value: float | None = None
    first_collision_pair: list[str] | None = None
    first_collision_volume_mm3: float | None = None
    steps: list[KinematicStepResult] = Field(default_factory=list)
    restored_value: float | None = None
    elapsed_ms: int = 0


class EngineAssembleResult(BaseModel):
    """Result returned by CreoEnginePort.assemble (v2_assemble)."""

    model_config = ConfigDict(extra="forbid")

    ok: bool = True
    model: ModelIdentity
    summary: ModelSummary
    placed: list[str] = Field(default_factory=list)
    removed: list[str] = Field(default_factory=list)
    components: list[AssembledComponent] = Field(default_factory=list)
    bom_summary: list[dict[str, Any]] = Field(default_factory=list)
    interference: InterferenceSummary = Field(default_factory=InterferenceSummary)
    clearances: list[ClearanceItem] = Field(default_factory=list)
    kinematic_sweep: KinematicSweepResult | None = None
    snapshots: list[str] = Field(default_factory=list)
    saved_reloaded: bool = True
    elapsed_ms: int = 0


class EngineDfmResult(BaseModel):
    """Result returned by CreoEnginePort.dfm_audit (v2_dfm_audit)."""

    model_config = ConfigDict(extra="forbid")

    model: ModelIdentity
    verdict: Literal["PASS", "WARN", "FAIL"] = "PASS"
    stats: dict[str, Any] = Field(default_factory=dict)
    complexity: MoldComplexityEstimate = Field(default_factory=MoldComplexityEstimate)
    findings: list[DfmFinding] = Field(default_factory=list)
    recommended_slider_dirs: list[tuple[float, float, float]] = Field(default_factory=list)
    mesh_scalars: DfmMeshScalars | None = None
    allowed_interference_count: int = 0
    elapsed_ms: int = 0


class PullDirCandidate(BaseModel):
    """Single evaluated candidate pull direction from v2_dfm_optimize_pull."""

    model_config = ConfigDict(extra="ignore")

    direction: tuple[float, float, float] = (0.0, 0.0, 1.0)
    label: str = ""
    undercut_area_mm2: float = 0.0
    undercut_faces: int = 0
    estimated_sliders: int = 0
    estimated_lifters: int = 0
    score: float = 0.0


class PullDirOptimizeResult(BaseModel):
    """Result returned by CreoEnginePort.dfm_optimize_pull (v2_dfm_optimize_pull)."""

    model_config = ConfigDict(extra="ignore")

    target: str = ""
    recommended_pull_dir: tuple[float, float, float] = (0.0, 0.0, 1.0)
    recommended_slider_dirs: list[tuple[float, float, float]] = Field(default_factory=list)
    candidates: list[PullDirCandidate] = Field(default_factory=list)
    elapsed_ms: int = 0
    raw: dict[str, Any] = Field(default_factory=dict)


class SkeletonActionResult(BaseModel):
    """Unified result for v2_skeleton_create, v2_publish_geom, and v2_copy_geom."""

    model_config = ConfigDict(extra="ignore")

    ok: bool = True
    action: str = "skeleton_create"
    target: str = ""
    assembly: str = ""
    skeleton_model: str = ""
    skeleton_path: str = ""
    track: str = ""
    is_creo_skeleton: bool = False
    feature_name: str = ""
    feature_id: int | None = None
    refs_published: int = 0
    mode: str = ""
    refs_mode: str = ""
    dag_audit: dict[str, Any] = Field(default_factory=dict)
    datums_created: list[str] = Field(default_factory=list)
    parameters_set: list[str] = Field(default_factory=list)
    state_hash: str = ""
    assembly_state_hash: str = ""
    elapsed_ms: int = 0
    raw: dict[str, Any] = Field(default_factory=dict)


class TransformSequenceResult(BaseModel):
    """Multi-joint coordinated transformation sweep result from v2_transform_sequence."""

    model_config = ConfigDict(extra="ignore")

    ok: bool = True
    target: str = ""
    verdict: Literal["PASS", "PASS_WITH_INTENT", "FAIL"] = "PASS"
    total_stages: int = 0
    total_frames: int = 0
    min_clearance_mm: float | None = None
    min_clearance_stage: str | None = None
    min_clearance_frame: int | None = None
    collisions_count: int = 0
    collisions: list[dict[str, Any]] = Field(default_factory=list)
    stages: list[dict[str, Any]] = Field(default_factory=list)
    swept_envelope_stl: dict[str, Any] | None = None
    restored: bool = True
    state_hash_before: str = ""
    state_hash_after: str = ""
    elapsed_ms: int = 0
    raw: dict[str, Any] = Field(default_factory=dict)


class SimprepResult(BaseModel):
    """Simplified representation management result from v2_simprep."""

    model_config = ConfigDict(extra="ignore")

    ok: bool = True
    target: str = ""
    action: str = "list"
    active_rep: str | None = None
    created_name: str | None = None
    items_configured: int = 0
    representations: list[dict[str, Any]] = Field(default_factory=list)
    state_hash: str = ""
    elapsed_ms: int = 0
    raw: dict[str, Any] = Field(default_factory=dict)


class FamtableResult(BaseModel):
    """Family table query/instance-add/retrieve result from v2_famtable."""

    model_config = ConfigDict(extra="ignore")

    ok: bool = True
    target: str = ""
    action: str = "list"
    columns: list[dict[str, Any]] = Field(default_factory=list)
    instances: list[dict[str, Any]] = Field(default_factory=list)
    retrieved_model: str | None = None
    saved_path: str | None = None
    state_hash: str = ""
    elapsed_ms: int = 0
    raw: dict[str, Any] = Field(default_factory=dict)


class ExplodedViewResult(BaseModel):
    """Exploded state creation/render result from v2_exploded_view."""

    model_config = ConfigDict(extra="ignore")

    ok: bool = True
    target: str = ""
    action: str = "render"
    state_name: str = "EXPLODED_V2"
    explode_states: list[str] = Field(default_factory=list)
    offsets_mm: list[dict[str, Any]] = Field(default_factory=list)
    images: list[dict[str, Any]] = Field(default_factory=list)
    image_path: str | None = None
    model_contaminated: bool = False
    state_hash_before: str = ""
    state_hash_after: str = ""
    elapsed_ms: int = 0
    raw: dict[str, Any] = Field(default_factory=dict)


class DrawingResult(BaseModel):
    """2D engineering drawing generation & export result from v2_drawing."""

    model_config = ConfigDict(extra="ignore")

    ok: bool = True
    target: str = ""
    target_type: str = "part"
    drawing_name: str = ""
    sheet_size: str = "A3"
    sheet_mm: tuple[float, float] = (420.0, 297.0)
    scale: float = 1.0
    views_created: list[str] = Field(default_factory=list)
    dimensions_shown: int = 0
    bom_rows: int = 0
    files: dict[str, str] = Field(default_factory=dict)
    file_bytes: dict[str, int] = Field(default_factory=dict)
    drw_path: str | None = None
    pdf_path: str | None = None
    dxf_path: str | None = None
    exported_files: list[str] = Field(default_factory=list)
    warnings: list[str] = Field(default_factory=list)
    elapsed_ms: int = 0
    raw: dict[str, Any] = Field(default_factory=dict)


class BatchExecItemResult(BaseModel):
    """Single item outcome inside v2_batch_exec."""

    model_config = ConfigDict(extra="ignore")

    index: int = 0
    target: str = ""
    cmd: str = "v2_exec_plan"
    ok: bool = True
    elapsed_ms: int = 0
    result: EngineExecResult | None = None
    error: dict[str, Any] | None = None


class EngineBatchExecResult(BaseModel):
    """Aggregated outcome returned by CreoEnginePort.batch_exec (v2_batch_exec)."""

    model_config = ConfigDict(extra="ignore")

    total: int = 0
    succeeded: int = 0
    failed: int = 0
    stopped_early: bool = False
    verify_mode: str = "memory_fast"
    elapsed_ms: int = 0
    results: list[BatchExecItemResult] = Field(default_factory=list)


class BatchDfmItemResult(BaseModel):
    """Single item outcome inside v2_batch_dfm."""

    model_config = ConfigDict(extra="ignore")

    index: int = 0
    target: str = ""
    ok: bool = True
    elapsed_ms: int = 0
    pull_opt: dict[str, Any] | None = None
    result: EngineDfmResult | None = None
    error: dict[str, Any] | None = None


class EngineBatchDfmResult(BaseModel):
    """Aggregated outcome returned by CreoEnginePort.batch_dfm (v2_batch_dfm)."""

    model_config = ConfigDict(extra="ignore")

    total: int = 0
    succeeded: int = 0
    failed: int = 0
    stopped_early: bool = False
    pass_count: int = 0
    warn_count: int = 0
    fail_count: int = 0
    elapsed_ms: int = 0
    results: list[BatchDfmItemResult] = Field(default_factory=list)


class BatchInspectItemResult(BaseModel):
    """Single item outcome inside v2_batch_inspect."""

    model_config = ConfigDict(extra="ignore")

    index: int = 0
    target: str = ""
    level: str = "summary"
    ok: bool = True
    elapsed_ms: int = 0
    result: EngineInspectResult | None = None
    error: dict[str, Any] | None = None


class EngineBatchInspectResult(BaseModel):
    """Aggregated outcome returned by CreoEnginePort.batch_inspect (v2_batch_inspect)."""

    model_config = ConfigDict(extra="ignore")

    total: int = 0
    succeeded: int = 0
    failed: int = 0
    stopped_early: bool = False
    elapsed_ms: int = 0
    results: list[BatchInspectItemResult] = Field(default_factory=list)


@runtime_checkable
class CreoEnginePort(Protocol):
    """Port abstracting all native Creo 12.4 Toolkit daemon operations."""

    def ping(self) -> dict[str, Any]: ...
    def health_probe(self) -> dict[str, Any]: ...
    def session_action(
        self, action: str, *, target: ModelRef | None = None, work_dir: str | None = None, force_erase: bool = False
    ) -> dict[str, Any]: ...
    def session_snapshot(self) -> SessionSnapshot: ...

    def inspect(
        self, target: ModelRef, *, level: str = "summary", filter_spec: dict[str, Any] | None = None,
        near: dict[str, Any] | None = None, page: int = 1, limit: int = 50,
    ) -> EngineInspectResult: ...

    def render(
        self, target: ModelRef, *, mode: str = "single", output_dir: str,
        section_planes: list[dict[str, Any]] | None = None, exclude_parts: list[str] | None = None,
        explode_options: dict[str, Any] | None = None,
    ) -> EngineRenderResult: ...

    def execute_plan(
        self, target: ModelRef, *, create: bool, model_type: ModelType, ops: list[dict[str, Any]],
        verify: dict[str, Any] | None = None, work_dir: str | None = None,
        render_preview_path: str | None = None,
        verify_mode: Literal["reload", "memory_fast"] = "reload",
        timeout_s: float = 300.0,
    ) -> EngineExecResult: ...

    def batch_exec(
        self, items: list[dict[str, Any]], *, work_dir: str | None = None,
        verify_mode: Literal["reload", "memory_fast"] = "memory_fast",
        save: bool = True, stop_on_error: bool = False, timeout_s: float = 600.0,
    ) -> EngineBatchExecResult: ...

    def batch_dfm(
        self, items: list[dict[str, Any]], *, work_dir: str | None = None,
        auto_optimize_pull: bool = False, apply_recommended_sliders: bool = False,
        include_mesh_scalars: bool = False, stop_on_error: bool = False,
        timeout_s: float = 300.0,
    ) -> EngineBatchDfmResult: ...

    def batch_inspect(
        self, items: list[dict[str, Any]], *, level: str = "summary",
        work_dir: str | None = None, stop_on_error: bool = False,
        timeout_s: float = 120.0,
    ) -> EngineBatchInspectResult: ...

    def mirror_part(
        self, target: ModelRef, *, output_path: str, mirror_plane: str | dict[str, Any] = "RIGHT",
        mode: str = "shell_pair_mirror", strategy: str = "auto", break_dependency: bool = False,
        overwrite: bool = False, work_dir: str | None = None, timeout_s: float = 300.0,
    ) -> EngineExecResult: ...

    def split_bodies(
        self, target: ModelRef, *, output_dir: str, mode: str = "independent",
        break_dependency: bool = False, bodies: list[dict[str, Any]] | None = None,
        assemble_into: str | None = None, overwrite: bool = False, work_dir: str | None = None,
        timeout_s: float = 300.0,
    ) -> EngineExecResult: ...

    def import_geometry(
        self, target: ModelRef, *, file_path: str, fmt: str | None = None,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> EngineExecResult: ...

    def assemble(
        self, target: ModelRef, *, create: bool, actions: list[dict[str, Any]],
        check_interference: bool = True, compute_clearance: bool = True,
        interference_allowlist: list[dict[str, Any]] | None = None,
        kinematic_sweep: dict[str, Any] | None = None,
        work_dir: str | None = None, timeout_s: float = 300.0,
    ) -> EngineAssembleResult: ...

    def dfm_audit(
        self, target: ModelRef, *, main_pull_dir: tuple[float, float, float],
        slider_dirs: list[tuple[float, float, float]] | None = None,
        material: str = "ABS", nominal_wall_mm: float | None = None,
        surface_finish: str = "spark_erode", shutoff_check: bool = True,
        shutoff_selectors: list[dict[str, Any]] | None = None,
        interference_allowlist: list[dict[str, Any]] | None = None,
        include_mesh_scalars: bool = False, work_dir: str | None = None,
        timeout_s: float = 60.0,
    ) -> EngineDfmResult: ...

    def restore_from_checkpoint(self, target: ModelRef, checkpoint_file: str) -> EngineInspectResult: ...

    def export_model(
        self, target: ModelRef, *, fmt: str, output_path: str,
        roundtrip_verify: bool = True, sla_preset: dict[str, Any] | None = None,
        work_dir: str | None = None,
    ) -> EngineExportResult: ...

    def factory_archive(
        self, target: ModelRef, *, output_dir: str,
        bom_source_assembly: ModelRef | None = None,
        export_parts_universal: bool = True, export_parts_stl: bool = True,
        roundtrip_verify: bool = True, enforce_accuracy_mm: float = 0.001,
        auto_fix_accuracy: bool = False, chord_height: float = 0.015,
        angle_control: float = 0.5, work_dir: str | None = None,
        timeout_s: float = 120.0,
    ) -> FactoryArchiveResult: ...

    def dfm_optimize_pull(
        self, target: ModelRef, *, candidate_dirs: list[tuple[float, float, float]] | None = None,
        allow_sliders: bool = True, material: str = "ABS", surface_finish: str = "spark_erode",
        work_dir: str | None = None, timeout_s: float = 60.0,
    ) -> PullDirOptimizeResult: ...

    def skeleton_create(
        self, target: ModelRef, *, skeleton_name: str | None = None,
        datums: list[dict[str, Any]] | None = None, parameters: dict[str, Any] | None = None,
        template_path: str | None = None, overwrite: bool = False, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> SkeletonActionResult: ...

    def publish_geom(
        self, target: ModelRef, *, name: str = "PUB_GEOM_1",
        refs: list[dict[str, Any] | str] | None = None, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> SkeletonActionResult: ...

    def copy_geom(
        self, target: ModelRef, *, source: str, assembly: str | None = None,
        publish_geom: str | None = None, refs: list[dict[str, Any] | str] | None = None,
        name: str = "COPY_GEOM_1", dependency: str = "automatic",
        enforce_skeleton_dag: bool = True, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> SkeletonActionResult: ...

    def transform_sequence(
        self, target: ModelRef, *, stages: list[dict[str, Any]],
        interference_allowlist: list[dict[str, Any]] | None = None,
        compute_clearance: bool = True, stop_on_first_collision: bool = False,
        restore_initial: bool = True,
        swept_envelope_stl: dict[str, Any] | str | None = None,
        work_dir: str | None = None, timeout_s: float = 300.0,
    ) -> TransformSequenceResult: ...

    def simprep(
        self, target: ModelRef, *, action: str = "list", name: str | None = None,
        default_rule: str = "include", rules: list[dict[str, Any]] | None = None,
        exclude_parts: list[str] | None = None, graphics_parts: list[str] | None = None,
        geometry_parts: list[str] | None = None, master_parts: list[str] | None = None,
        activate: bool = False, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> SimprepResult: ...

    def famtable(
        self, target: ModelRef, *, action: str = "list", instance_name: str | None = None,
        values: dict[str, Any] | None = None, output_dir: str | None = None,
        save_instance: bool = False, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> FamtableResult: ...

    def exploded_view(
        self, target: ModelRef, *, action: str = "render", state_name: str = "EXPLODED_V2",
        explode_factor: float = 1.5, axis_bias: list[float] | None = None,
        custom_offsets: list[dict[str, Any]] | None = None, output_dir: str | None = None,
        view: str = "iso", views: list[str] | None = None,
        width: int = 800, height: int = 600, max_kb: int = 150, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> ExplodedViewResult: ...

    def create_drawing(
        self, target: ModelRef, *, output_dir: str, drawing_name: str | None = None,
        sheet_size: str = "A3", scale: float | None = None, views: list[str] | None = None,
        exploded_view: bool = False, display_style: str = "hidden",
        show_dimensions: bool = True, max_dimensions: int = 24,
        include_title_block: bool = True, include_bom_table: bool | None = None,
        title: str | None = None, material: str | None = None, drawn_by: str | None = None,
        export_formats: list[str] | None = None, keep_in_session: bool = False,
        work_dir: str | None = None, timeout_s: float = 180.0,
    ) -> DrawingResult: ...

    def probe_licenses(self) -> dict[str, Any]: ...
    def setup_callback(self, *, apply: bool = False) -> dict[str, Any]: ...
    def restart_daemon(self) -> dict[str, Any]: ...
    def model_exists_in_session(self, target: ModelRef) -> bool: ...
    def raw_command(self, cmd: str, params: dict[str, Any] | None = None, *, timeout_s: float = 30.0) -> dict[str, Any]: ...
