"""Declarative whole-product batch orchestration spec & offline compiler (zero I/O).

Compiles a complete multi-part plastic/transforming toy project (skeleton + unique & mirrored parts
+ multi-form assemblies + kinematic sweep + DFM/BOM metadata) in one offline pass into ready-to-run
payloads for v2_batch_exec, v2_batch_dfm, creo_assemble, and factory_package — compressing 60-120
serial LLM round-trips into <= 5 high-throughput batch calls.
"""

from __future__ import annotations

from collections import deque
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field

from creo_v2.compiler.assembly_preflight import (
    Aabb3D,
    AssemblyInstanceSpec,
    AssemblyPreflightReport,
    estimate_ops_local_bbox,
    preflight_assembly_interferences,
)
from creo_v2.compiler.dfm_autofix import harden_ops_for_dfm
from creo_v2.compiler.dsl_parser import validate_and_normalize_ops
from creo_v2.compiler.plastic_macros import LOWERABLE_MACROS, lower_plastic_macros
from creo_v2.compiler.plastic_process import check_plastic_process
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.models import MaterialProfile, PartProfile, SurfaceFinish
from creo_v2.domain.reverse import SkeletonDocument
from creo_v2.domain.toy_ir import SkeletonDagPlan


class ProjectPartSpec(BaseModel):
    """Declarative part definition inside a ToyProjectSpec."""

    model_config = ConfigDict(extra="forbid")

    part_id: str = Field(min_length=1)
    target: str = Field(min_length=1)
    ops: list[dict[str, Any]] = Field(default_factory=list)
    part_profile: PartProfile = "thin_shell"
    material: MaterialProfile = "ABS"
    surface_finish: SurfaceFinish = "spark_erode"
    nominal_wall_mm: float = Field(default=1.4, ge=0.8, le=6.0)
    main_pull_dir: tuple[float, float, float] | None = None
    mirror_from: str | None = None
    mirror_plane: str = "RIGHT"
    mirror_mode: Literal["shell_pair_mirror", "pure_mirror"] = "shell_pair_mirror"
    auto_harden: bool = True
    auto_optimize_pull: bool = True
    verify_mode: Literal["memory_fast", "reload"] = "memory_fast"
    local_bbox_override: Aabb3D | None = None
    depends_on: list[str] = Field(default_factory=list)


class ProjectAssemblySpec(BaseModel):
    """Declarative assembly / form / kinematic-sweep definition inside a ToyProjectSpec."""

    model_config = ConfigDict(extra="forbid")

    assembly_id: str = Field(min_length=1)
    target: str = Field(min_length=1)
    instances: list[dict[str, Any]] = Field(default_factory=list)
    interference_allowlist: list[tuple[str, str]] = Field(default_factory=list)
    clearance_min_mm: float = Field(default=0.05, ge=0.0, le=5.0)
    transform_sequence: dict[str, Any] | None = None


class ToyProjectSpec(BaseModel):
    """Whole-product declarative blueprint for batch execution & zero-interference preflight."""

    model_config = ConfigDict(extra="forbid")

    project_name: str = Field(min_length=1)
    work_dir: str | None = None
    skeleton: dict[str, Any] | None = None
    skeleton_dag: SkeletonDagPlan | None = None
    parts: list[ProjectPartSpec] = Field(min_length=1)
    assemblies: list[ProjectAssemblySpec] = Field(default_factory=list)
    dfm_defaults: dict[str, Any] = Field(default_factory=dict)
    bom_metadata: dict[str, Any] = Field(default_factory=dict)


class CompiledProjectBundle(BaseModel):
    """Offline compiled batch execution bundle ready for <=5 MCP/native calls."""

    model_config = ConfigDict(extra="forbid")

    project_name: str
    build_order: list[str]
    batch_exec_payload: dict[str, Any]
    batch_dfm_payload: dict[str, Any]
    assemble_payloads: list[dict[str, Any]] = Field(default_factory=list)
    factory_package_payload: dict[str, Any] = Field(default_factory=dict)
    assembly_preflights: dict[str, AssemblyPreflightReport] = Field(default_factory=dict)
    hardening_reports: dict[str, list[str]] = Field(default_factory=dict)
    warnings: list[str] = Field(default_factory=list)
    ready_for_execution: bool = True


def _topo_sort_parts(parts: list[ProjectPartSpec]) -> list[ProjectPartSpec]:
    by_id: dict[str, ProjectPartSpec] = {}
    for p in parts:
        if p.part_id in by_id:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Duplicate part_id '{p.part_id}' in ToyProjectSpec.", stage="project_compile")
        by_id[p.part_id] = p

    indeg: dict[str, int] = {pid: 0 for pid in by_id}
    adj: dict[str, list[str]] = {pid: [] for pid in by_id}
    for p in parts:
        deps = list(p.depends_on)
        if p.mirror_from:
            deps.append(p.mirror_from)
        for dep in dict.fromkeys(deps):
            if dep not in by_id:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"Part '{p.part_id}' depends on unknown part_id '{dep}'.",
                    stage="project_compile",
                )
            adj[dep].append(p.part_id)
            indeg[p.part_id] += 1

    q: deque[str] = deque(pid for pid, deg in indeg.items() if deg == 0)
    ordered: list[ProjectPartSpec] = []
    while q:
        cur = q.popleft()
        ordered.append(by_id[cur])
        for nxt in adj[cur]:
            indeg[nxt] -= 1
            if indeg[nxt] == 0:
                q.append(nxt)
    if len(ordered) != len(parts):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Cyclic part dependency detected in ToyProjectSpec.", stage="project_compile")
    return ordered


def _mirror_bbox(box: Aabb3D, mirror_plane: str) -> Aabb3D:
    mp = mirror_plane.strip().upper()
    if mp in ("RIGHT", "YZ"):
        return Aabb3D(min=(-box.max[0], box.min[1], box.min[2]), max=(-box.min[0], box.max[1], box.max[2]))
    if mp in ("FRONT", "XZ"):
        return Aabb3D(min=(box.min[0], -box.max[1], box.min[2]), max=(box.max[0], -box.min[1], box.max[2]))
    return Aabb3D(min=(box.min[0], box.min[1], -box.max[2]), max=(box.max[0], box.max[1], -box.min[2]))


def compile_project_spec(
    spec_input: ToyProjectSpec | dict[str, Any],
    *,
    skeleton: SkeletonDocument | None = None,
    fail_on_collision: bool = False,
) -> CompiledProjectBundle:
    """Validate, topologically order, Auto-DFM harden, and preflight an entire multi-part toy project."""
    spec = spec_input if isinstance(spec_input, ToyProjectSpec) else ToyProjectSpec.model_validate(spec_input)
    ordered = _topo_sort_parts(spec.parts)

    batch_exec_items: list[dict[str, Any]] = []
    batch_dfm_items: list[dict[str, Any]] = []
    hardening_reports: dict[str, list[str]] = {}
    warnings: list[str] = []
    part_bboxes: dict[str, Aabb3D] = {}
    part_targets: dict[str, str] = {p.part_id: p.target for p in ordered}

    for p in ordered:
        pull_dir = p.main_pull_dir or (0.0, 0.0, 1.0)
        if p.mirror_from:
            src_target = part_targets[p.mirror_from]
            raw_ops: list[dict[str, Any]] = [
                {
                    "op": "mirror_part",
                    "label": f"mirror_{p.part_id}",
                    "source_part": src_target,
                    "output_path": p.target,
                    "mirror_plane": p.mirror_plane,
                    "mode": p.mirror_mode,
                },
                *p.ops,
            ]
        else:
            raw_ops = list(p.ops)

        if not raw_ops:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Part '{p.part_id}' must specify non-empty 'ops' or 'mirror_from'.",
                stage="project_compile",
            )

        if p.auto_harden and not p.mirror_from:
            hr = harden_ops_for_dfm(
                raw_ops,
                part_profile=p.part_profile,
                material_profile=p.material,
                surface_finish=p.surface_finish,
                nominal_wall_mm=p.nominal_wall_mm,
                main_pull_dir=pull_dir,
            )
            raw_ops = hr.ops
            if hr.actions:
                hardening_reports[p.part_id] = hr.actions
            warnings.extend(f"{p.part_id}: {w}" for w in hr.warnings)

        pre_warns: list[str] = []
        compiled_ops = validate_and_normalize_ops(raw_ops, preflight_warnings=pre_warns)
        proc = check_plastic_process(
            compiled_ops,
            part_profile=p.part_profile if not p.mirror_from else "raw",
            material_profile=p.material,
            surface_finish=p.surface_finish,
            create=True,
        )
        macro_warns: list[str] = []
        final_ops = compiled_ops
        if any(item.op in LOWERABLE_MACROS for item in compiled_ops):
            final_ops, macro_warns = lower_plastic_macros(compiled_ops, skeleton=skeleton)
        warnings.extend(f"{p.part_id}: {w}" for w in pre_warns + [f.message for f in proc.warnings] + macro_warns)

        wire_ops = [
            {"op": it.op, **({"label": it.label} if it.label is not None else {}), **it.params}
            for it in final_ops
        ]
        item_payload: dict[str, Any] = {
            "part_id": p.part_id,
            "target": p.target,
            "create": not bool(p.mirror_from),
            "verify_mode": p.verify_mode,
            "save": True,
            "ops": wire_ops,
        }
        if spec.work_dir:
            item_payload["work_dir"] = spec.work_dir
        batch_exec_items.append(item_payload)

        dfm_item: dict[str, Any] = {
            "part_id": p.part_id,
            "target": p.target,
            "nominal_wall_mm": p.nominal_wall_mm,
            "surface_finish": p.surface_finish,
            "material": p.material,
            "auto_optimize_pull": p.auto_optimize_pull,
            "generate_heatmap_mesh": True,
        }
        if p.main_pull_dir is not None:
            dfm_item["main_pull_dir"] = list(p.main_pull_dir)
        batch_dfm_items.append(dfm_item)

        # Estimate local bbox for offline assembly preflight
        if p.local_bbox_override is not None:
            part_bboxes[p.part_id] = p.local_bbox_override
        elif p.mirror_from and p.mirror_from in part_bboxes:
            part_bboxes[p.part_id] = _mirror_bbox(part_bboxes[p.mirror_from], p.mirror_plane)
        else:
            est = estimate_ops_local_bbox(wire_ops)
            if est is not None:
                part_bboxes[p.part_id] = est

    # Offline 3D zero-interference preflight for every declared assembly
    asm_preflights: dict[str, AssemblyPreflightReport] = {}
    assemble_payloads: list[dict[str, Any]] = []
    ready = True

    for asm in spec.assemblies:
        preflight_instances: list[AssemblyInstanceSpec] = []
        asm_actions: list[dict[str, Any]] = []
        for idx, raw_inst in enumerate(asm.instances):
            pid = str(raw_inst.get("part_id", ""))
            iid = str(raw_inst.get("instance_id") or f"{pid}_{idx + 1}")
            if pid not in part_targets:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"Assembly '{asm.assembly_id}' references undeclared part_id '{pid}'.",
                    stage="project_compile",
                )
            inst_box = part_bboxes.get(pid)
            if raw_inst.get("local_bbox") is not None:
                inst_box = Aabb3D.model_validate(raw_inst["local_bbox"])
            if inst_box is not None:
                t_raw = raw_inst.get("translation_mm", (0.0, 0.0, 0.0))
                r_raw = raw_inst.get("rotation_euler_deg", (0.0, 0.0, 0.0))
                preflight_instances.append(
                    AssemblyInstanceSpec(
                        instance_id=iid,
                        part_id=pid,
                        local_bbox=inst_box,
                        transform_4x4=raw_inst.get("transform_4x4"),
                        translation_mm=(float(t_raw[0]), float(t_raw[1]), float(t_raw[2])),
                        rotation_euler_deg=(float(r_raw[0]), float(r_raw[1]), float(r_raw[2])),
                        fixed=bool(raw_inst.get("fixed", idx == 0)),
                    )
                )
            action: dict[str, Any] = {
                "action": "place_component",
                "component": part_targets[pid],
                "instance_name": iid,
            }
            for k in ("constraints", "joint", "transform_4x4", "translation_mm", "rotation_euler_deg"):
                if k in raw_inst and raw_inst[k] is not None:
                    action[k] = raw_inst[k]
            asm_actions.append(action)

        if preflight_instances:
            rep = preflight_assembly_interferences(
                preflight_instances,
                clearance_min_mm=asm.clearance_min_mm,
                allowlist=asm.interference_allowlist,
            )
            asm_preflights[asm.assembly_id] = rep
            if not rep.ok:
                ready = False
                warnings.append(f"装配 '{asm.assembly_id}' 离线预演检出 {len(rep.collisions)} 处碰撞，建议先按 suggested_shifts 调整位姿。")
                if fail_on_collision:
                    raise CreoV2Error(
                        ErrorCode.VALIDATION_ERROR,
                        f"Offline assembly preflight blocked '{asm.assembly_id}': {len(rep.collisions)} collision(s).",
                        stage="assembly_preflight",
                        fix_hint=f"Apply suggested_shifts={rep.suggested_shifts} before submitting to Creo.",
                    )

        asm_payload: dict[str, Any] = {
            "assembly_id": asm.assembly_id,
            "target": asm.target,
            "create": True,
            "actions": asm_actions,
            "interference_allowlist": [list(p) for p in asm.interference_allowlist],
        }
        if asm.transform_sequence is not None:
            asm_payload["transform_sequence"] = asm.transform_sequence
        assemble_payloads.append(asm_payload)

    factory_pkg = {
        "project_name": spec.project_name,
        "mode": "factory_package",
        "primary_assembly": spec.assemblies[0].target if spec.assemblies else ordered[0].target,
        "parts": [
            {"part_id": p.part_id, "target": p.target, "material": p.material, "surface_finish": p.surface_finish}
            for p in ordered
        ],
        "bom_metadata": dict(spec.bom_metadata),
    }

    return CompiledProjectBundle(
        project_name=spec.project_name,
        build_order=[p.part_id for p in ordered],
        batch_exec_payload={"items": batch_exec_items, "stop_on_error": False},
        batch_dfm_payload={"items": batch_dfm_items},
        assemble_payloads=assemble_payloads,
        factory_package_payload=factory_pkg,
        assembly_preflights=asm_preflights,
        hardening_reports=hardening_reports,
        warnings=warnings,
        ready_for_execution=ready,
    )
