"""Reusable in-memory fakes for zero-Creo v2 CI tests."""

from __future__ import annotations

import time
from pathlib import Path
from typing import Any

from PIL import Image

from creo_v2.domain.dfm_rules import DfmFinding, DfmSeverity, MoldComplexityEstimate
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.models import (
    GeometryFingerprint,
    ModelChanges,
    ModelIdentity,
    ModelRef,
    ModelSummary,
    ModelType,
)
from creo_v2.ports import (
    DFM_FLAG_DRAFT_FAIL,
    DFM_FLAG_HOTSPOT,
    DFM_FLAG_THIN_STEEL,
    DFM_FLAG_THIN_WALL,
    AssembledComponent,
    BomPartInfo,
    ClearanceItem,
    CreoEnginePort,
    DfmHeatmapOutput,
    DfmHeatmapPort,
    DfmHeatmapRequest,
    DfmMeshScalars,
    DrawingResult,
    EngineAssembleResult,
    EngineDfmResult,
    EngineExecResult,
    EngineExportResult,
    EngineInspectResult,
    EngineRenderResult,
    ExplodedViewResult,
    FactoryArchiveResult,
    FamtableResult,
    InterferenceItem,
    InterferenceSummary,
    KinematicStepResult,
    KinematicSweepResult,
    PullDirCandidate,
    PullDirOptimizeResult,
    ReverseEnginePort,
    ReverseResult,
    RoundtripRecord,
    SessionSnapshot,
    SimprepResult,
    SkeletonActionResult,
    TransformSequenceResult,
)
from creo_v2.ports.creo_engine import (
    BatchDfmItemResult,
    BatchExecItemResult,
    BatchInspectItemResult,
    EngineBatchDfmResult,
    EngineBatchExecResult,
    EngineBatchInspectResult,
)


class FakeCreoEngine(CreoEnginePort):
    """Deterministic in-memory CreoEnginePort double supporting failure/rollback/timeout injection."""

    def __init__(self) -> None:
        self.connected = True
        self.gui_available = True
        self.session_models: set[str] = set()
        self.model_hashes: dict[str, str] = {}
        self.exec_calls = 0
        self.inspect_calls = 0
        self.restore_calls = 0
        self.exec_delay_s = 0.0
        self.fail_next_exec: CreoV2Error | None = None
        self.fail_exec_queue: list[CreoV2Error] = []
        self.executed_ops_history: list[list[dict[str, Any]]] = []
        self.fail_next_restore: Exception | None = None
        self.fail_parasolid_license = False
        self.fail_assertions = False
        self.post_rollback_hash_override: str | None = None
        self.assemble_components: list[AssembledComponent] = []
        self.assemble_interferences: list[InterferenceItem] = []
        self.assemble_clearances: list[ClearanceItem] = []
        self.fail_next_assemble: CreoV2Error | None = None
        self.sweep_collision_at: float | None = None
        self.force_transform_collision = False
        self.force_roundtrip_fail = False
        self.force_accuracy_issue = False
        self.force_naming_issue = False
        self.force_dfm_fail = False
        self.bom_items_by_source: dict[str, list[BomPartInfo]] = {}
        self.last_factory_archive_kwargs: dict[str, Any] = {}

    def ping(self) -> dict[str, Any]:
        return {"ok": True, "pid": 4321, "protocol_version": 2, "gui_available": self.gui_available}

    def health_probe(self) -> dict[str, Any]:
        return {
            "ok": self.connected,
            "state": "idle" if self.connected else "offline",
            "creo_alive": self.connected,
            "gui_available": self.gui_available,
            "pid": 4321,
        }

    def session_action(
        self,
        action: str,
        *,
        target: ModelRef | None = None,
        work_dir: str | None = None,
        force_erase: bool = False,
    ) -> dict[str, Any]:
        self.last_force_erase = force_erase
        self.last_session_action = action
        if action == "erase" and target is not None:
            self.session_models.discard(target.model_name.lower())
            return {
                "action": action,
                "erased": True,
                "force_erase": force_erase,
                "open_models": sorted(self.session_models),
                "work_dir": work_dir,
            }
        elif action == "open" and target is not None:
            self.session_models.add(target.model_name.lower())
        return {
            "action": action,
            "open_models": sorted(self.session_models),
            "work_dir": work_dir,
        }

    def session_snapshot(self) -> SessionSnapshot:
        return SessionSnapshot(
            connected=self.connected,
            daemon_pid=4321 if self.connected else None,
            daemon_state="idle" if self.connected else "offline",
            creo_alive=self.connected,
            gui_available=self.gui_available,
            active_model=next(iter(sorted(self.session_models)), None),
            open_models=sorted(self.session_models),
        )

    def inspect(
        self,
        target: ModelRef,
        *,
        level: str = "summary",
        filter_spec: dict[str, Any] | None = None,
        near: dict[str, Any] | None = None,
        page: int = 1,
        limit: int = 50,
    ) -> EngineInspectResult:
        self.inspect_calls += 1
        key = target.normalized_key
        state_hash = self.model_hashes.get(key, f"h_{target.model_name}_v0")
        summary = ModelSummary(
            solid=True,
            volume_mm3=3847.1,
            area_mm2=2410.5,
            bbox_mm=(26.8, 31.1, 28.2),
            features=18,
            other_features=0,
            bodies=1,
            accuracy_mm=0.001,
            external_refs_count=0,
        )
        items: list[dict[str, Any]] = []
        if level == "tree":
            items = [{"id": i, "type": "PRO_FEAT_EXTRUDE", "name": f"feat_{i}"} for i in range(1, 5)]
        return EngineInspectResult(
            model=ModelIdentity(ref=target.ref, revision=0, state_hash=state_hash),
            summary=summary,
            level=level,
            items=items,
            page=page,
            total_items=len(items),
            selector_anchors=[
                {"select": "face", "where": {"feature": "body_main", "role": "top"}}
            ],
            fingerprint=GeometryFingerprint(
                units="mmNs",
                active_bodies=1,
                volume_mm3=summary.volume_mm3,
                area_mm2=summary.area_mm2,
                bbox_mm=summary.bbox_mm,
                feature_digest=state_hash,
            ),
            elapsed_ms=18,
        )

    def render(
        self,
        target: ModelRef,
        *,
        mode: str = "single",
        output_dir: str,
        section_planes: list[dict[str, Any]] | None = None,
        exclude_parts: list[str] | None = None,
        explode_options: dict[str, Any] | None = None,
    ) -> EngineRenderResult:
        out_dir = Path(output_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        views = (
            ["front", "back", "left", "right", "top", "bottom"]
            if mode == "six_views"
            else (["section_z"] if mode == "section" else ["iso"])
        )
        paths: list[str] = []
        colors = [
            (70, 120, 200),
            (120, 180, 90),
            (200, 130, 70),
            (160, 90, 180),
            (90, 170, 180),
            (190, 170, 80),
        ]
        for idx, view in enumerate(views):
            p = out_dir / f"{target.model_name}_{view}.png"
            img = Image.new("RGB", (640, 480), color=colors[idx % len(colors)])
            img.save(p, format="PNG")
            paths.append(str(p))
        return EngineRenderResult(
            image_paths=paths,
            mode=mode,
            views=views,
            elapsed_ms=420,
            model_mutated=False,
        )

    def execute_plan(
        self,
        target: ModelRef,
        *,
        create: bool,
        model_type: ModelType,
        ops: list[dict[str, Any]],
        verify: dict[str, Any] | None = None,
        work_dir: str | None = None,
        render_preview_path: str | None = None,
        verify_mode: str = "reload",
        timeout_s: float = 25.0,
    ) -> EngineExecResult:
        _ = verify_mode
        self.exec_calls += 1
        self.executed_ops_history.append([dict(op) for op in ops])
        if self.exec_delay_s > 0:
            time.sleep(self.exec_delay_s)
        if self.fail_exec_queue:
            raise self.fail_exec_queue.pop(0)
        if self.fail_next_exec is not None:
            err = self.fail_next_exec
            self.fail_next_exec = None
            raise err

        key = target.normalized_key
        new_hash = f"h_{target.model_name}_{self.exec_calls}"
        if not self.fail_assertions:
            self.model_hashes[key] = new_hash
            self.session_models.add(target.model_name.lower())
        created_labels = [
            str(op.get("label") or f"{op.get('op')}_{i}") for i, op in enumerate(ops)
        ]
        summary = ModelSummary(
            solid=True,
            volume_mm3=3500.0 + self.exec_calls * 10.0,
            area_mm2=2200.0,
            bbox_mm=(26.8, 31.1, 14.0),
            features=len(ops) + 4,
            other_features=0,
            bodies=1,
            accuracy_mm=0.001,
        )
        preview_out: str | None = None
        if render_preview_path:
            p_path = Path(render_preview_path)
            p_path.parent.mkdir(parents=True, exist_ok=True)
            Image.new("RGB", (640, 480), color=(90, 140, 210)).save(p_path, format="JPEG", quality=80)
            preview_out = str(p_path)
        return EngineExecResult(
            ok=not self.fail_assertions,
            model=ModelIdentity(ref=target.ref, revision=0, state_hash=new_hash),
            summary=summary,
            fingerprint=GeometryFingerprint(
                units="mmNs",
                active_bodies=1,
                volume_mm3=summary.volume_mm3,
                area_mm2=summary.area_mm2,
                bbox_mm=summary.bbox_mm,
                feature_digest=new_hash,
            ),
            changes=ModelChanges(created=created_labels),
            saved_reloaded=True,
            assertions_passed=not self.fail_assertions,
            preview_path=preview_out,
            elapsed_ms=650,
        )

    def mirror_part(
        self, target: ModelRef, *, output_path: str, mirror_plane: str | dict[str, Any] = "RIGHT",
        mode: str = "shell_pair_mirror", strategy: str = "auto", break_dependency: bool = False,
        overwrite: bool = False, work_dir: str | None = None, timeout_s: float = 25.0,
    ) -> EngineExecResult:
        self.exec_calls += 1
        out_ref = ModelRef.parse(output_path)
        out_hash = f"h_{out_ref.model_name}_mir_{self.exec_calls}"
        self.model_hashes[out_ref.normalized_key] = out_hash
        if work_dir:
            try:
                rel = Path(output_path).resolve().relative_to(Path(work_dir).resolve()).as_posix()
                rel_ref = ModelRef.parse(rel)
                self.model_hashes[rel_ref.normalized_key] = out_hash
                out_ref = rel_ref
            except ValueError:
                pass
        self.session_models.add(out_ref.model_name.lower())
        summary = ModelSummary(solid=True, volume_mm3=3500.0, area_mm2=2200.0, bbox_mm=(26.8, 31.1, 14.0), features=3, accuracy_mm=0.001)
        return EngineExecResult(
            ok=True,
            model=ModelIdentity(ref=target.ref, revision=0, state_hash=self.model_hashes.get(target.normalized_key, "h_src")),
            summary=summary,
            fingerprint=GeometryFingerprint(volume_mm3=3500.0, area_mm2=2200.0, bbox_mm=(26.8, 31.1, 14.0), feature_digest=out_hash),
            changes=ModelChanges(created=["mirror_part"]),
            produced_models=[{"ref": out_ref.ref, "name": out_ref.model_name, "type": "part", "state_hash": out_hash, "summary": summary.to_compact_dict()}],
            extra_meta={"mode": mode, "strategy_used": "flex_mirror_solidify", "symmetry_check": {"volume_error_pct": 0.0, "cross_plane_safe": True}},
            elapsed_ms=480,
        )

    def split_bodies(
        self, target: ModelRef, *, output_dir: str, mode: str = "independent",
        break_dependency: bool = False, bodies: list[dict[str, Any]] | None = None,
        assemble_into: str | None = None, overwrite: bool = False, timeout_s: float = 25.0,
    ) -> EngineExecResult:
        self.exec_calls += 1
        body_specs = bodies or [{"body_id": 1, "name": "shell_upper"}, {"body_id": 2, "name": "shell_lower"}]
        produced: list[dict[str, Any]] = []
        for b in body_specs:
            name = str(b.get("name", f"body_{b.get('body_id', 1)}"))
            b_ref = f"{output_dir.rstrip('/')}/{name}.prt"
            h = f"h_{name}_{self.exec_calls}"
            self.model_hashes[ModelRef.parse(b_ref).normalized_key] = h
            produced.append({"ref": b_ref, "name": name, "type": "part", "state_hash": h, "summary": {"solid": True, "volume_mm3": 1750.0, "bbox_mm": [26.8, 31.1, 7.0], "features": 5, "accuracy_mm": 0.001}})
        summary = ModelSummary(solid=True, volume_mm3=3500.0, bbox_mm=(26.8, 31.1, 14.0), features=10, bodies=len(produced), accuracy_mm=0.001)
        extra: dict[str, Any] = {"mode": mode}
        if assemble_into:
            extra["assembly"] = {"ref": assemble_into, "components_added": len(produced)}
        return EngineExecResult(
            ok=True, model=ModelIdentity(ref=target.ref, revision=0, state_hash=f"h_split_{self.exec_calls}"),
            summary=summary, fingerprint=GeometryFingerprint(active_bodies=len(produced), volume_mm3=3500.0, feature_digest=f"h_split_{self.exec_calls}"),
            changes=ModelChanges(created=["split_bodies"]), produced_models=produced, extra_meta=extra, elapsed_ms=520,
        )

    def assemble(
        self, target: ModelRef, *, create: bool, actions: list[dict[str, Any]],
        check_interference: bool = True, compute_clearance: bool = True,
        interference_allowlist: list[dict[str, Any]] | None = None,
        kinematic_sweep: dict[str, Any] | None = None,
        work_dir: str | None = None, timeout_s: float = 25.0,
    ) -> EngineAssembleResult:
        self.exec_calls += 1
        if self.fail_next_assemble is not None:
            err = self.fail_next_assemble
            self.fail_next_assemble = None
            raise err
        h = f"h_asm_{target.model_name}_{self.exec_calls}"
        self.model_hashes[target.normalized_key] = h
        self.session_models.add(target.model_name.lower())
        placed = [str(a.get("instance_name") or a.get("component")) for a in actions if a.get("action") == "place"]
        removed = [str(a.get("instance_name") or a.get("component")) for a in actions if a.get("action") == "remove"]
        snaps = [str(a.get("name")) for a in actions if a.get("action") == "snapshot" and a.get("name")]
        ident = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
        comps = self.assemble_components or [
            AssembledComponent(instance_name=p, model_name=p, comp_id_path=[i + 1], depth=1, transform_4x4=ident)
            for i, p in enumerate(placed)
        ]
        intf_items = list(self.assemble_interferences) if check_interference else []
        intf = InterferenceSummary(verdict="FAIL" if intf_items else "PASS", total_pairs=len(intf_items), failed_pairs=len(intf_items), items=intf_items)
        summary = ModelSummary(solid=True, volume_mm3=7000.0, bbox_mm=(50.0, 31.1, 28.2), features=len(comps), accuracy_mm=0.001)
        ks_res: KinematicSweepResult | None = None
        if kinematic_sweep:
            start = float(kinematic_sweep.get("start", 0.0))
            end = float(kinematic_sweep.get("end", 180.0))
            step = float(kinematic_sweep.get("step", 15.0))
            n_steps = max(1, int(abs(end - start) / step) + 1)
            hit = self.sweep_collision_at is not None
            ks_res = KinematicSweepResult(
                instance_name=str(kinematic_sweep.get("instance_name", "arm_l")),
                joint_type="pin", unit="deg", steps_evaluated=n_steps,
                verdict="FAIL" if hit else "PASS",
                min_clearance_mm=0.0 if hit else 0.45,
                min_clearance_at=self.sweep_collision_at if hit else end,
                first_collision_value=self.sweep_collision_at,
                first_collision_pair=["arm_l", "shell_l"] if hit else None,
                first_collision_volume_mm3=2.35 if hit else None,
                steps=[KinematicStepResult(value=start, verdict="PASS", min_clearance_mm=0.8)],
                restored_value=start, elapsed_ms=320,
            )
        return EngineAssembleResult(
            ok=True, model=ModelIdentity(ref=target.ref, revision=0, state_hash=h), summary=summary,
            placed=placed, removed=removed, components=comps,
            bom_summary=[{"model_name": c.model_name, "type": c.model_type, "qty": 1} for c in comps],
            interference=intf, clearances=list(self.assemble_clearances) if compute_clearance else [],
            kinematic_sweep=ks_res, snapshots=snaps, saved_reloaded=True, elapsed_ms=410,
        )

    def import_geometry(
        self, target: ModelRef, *, file_path: str, fmt: str | None = None,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> EngineExecResult:
        self.exec_calls += 1
        h = f"h_{target.model_name}_imp_{self.exec_calls}"
        self.model_hashes[target.normalized_key] = h
        self.session_models.add(target.model_name.lower())
        summary = ModelSummary(solid=True, volume_mm3=2400.0, area_mm2=1600.0, bbox_mm=(25.0, 25.0, 12.0), features=1, accuracy_mm=0.001)
        return EngineExecResult(
            ok=True, model=ModelIdentity(ref=target.ref, revision=0, state_hash=h),
            summary=summary, fingerprint=GeometryFingerprint(volume_mm3=2400.0, area_mm2=1600.0, bbox_mm=(25.0, 25.0, 12.0), feature_digest=h),
            changes=ModelChanges(created=["import_geometry"]), saved_reloaded=True, assertions_passed=True, elapsed_ms=180,
        )

    def dfm_audit(
        self, target: ModelRef, *, main_pull_dir: tuple[float, float, float],
        slider_dirs: list[tuple[float, float, float]] | None = None,
        material: str = "ABS", nominal_wall_mm: float | None = None,
        surface_finish: str = "spark_erode", shutoff_check: bool = True,
        shutoff_selectors: list[dict[str, Any]] | None = None,
        interference_allowlist: list[dict[str, Any]] | None = None,
        include_mesh_scalars: bool = False, work_dir: str | None = None,
        timeout_s: float = 60.0,
    ) -> EngineDfmResult:
        if not self.force_dfm_fail:
            mesh = (
                DfmMeshScalars(
                    vertices=[[0, 0, 0], [10, 0, 0], [10, 10, 0], [0, 10, 10]],
                    triangles=[[0, 1, 2], [0, 1, 3], [1, 2, 3], [0, 2, 3]],
                    tri_draft_deg=[2.0, 2.0, 2.0, 2.0],
                    tri_thickness_mm=[1.4, 1.4, 1.4, 1.4],
                    tri_steel_gap_mm=[99.0, 99.0, 99.0, 99.0],
                    tri_flags=[0, 0, 0, 0],
                )
                if include_mesh_scalars
                else None
            )
            return EngineDfmResult(
                model=ModelIdentity(ref=target.ref, state_hash="dfm_hash_pass"),
                verdict="PASS", stats={"surfaces_checked": 24, "triangles_checked": 4},
                complexity=MoldComplexityEstimate(), findings=[], mesh_scalars=mesh,
                allowed_interference_count=len(interference_allowlist or []), elapsed_ms=35,
            )
        findings = [
            DfmFinding(category="low_draft", severity=DfmSeverity.FAIL, message="Zero draft side wall", measured_value=0.0, limit_value=1.0, anchor_point=(10.0, 0.0, 5.0), selector_hint={"select": "face", "where": {"normal": [1, 0, 0]}}),
            DfmFinding(category="thin_wall", severity=DfmSeverity.FAIL, message="Wall 0.5mm < 0.8mm", measured_value=0.5, limit_value=0.8, anchor_point=(5.0, 5.0, 2.0)),
            DfmFinding(category="thick_hotspot", severity=DfmSeverity.FAIL, message="T-rib hotspot 3.2mm > 1.5T", measured_value=3.2, limit_value=2.1, anchor_point=(0.0, 0.0, 3.0)),
            DfmFinding(category="thin_steel", severity=DfmSeverity.FAIL, message="Narrow slot 0.55mm < 0.8mm", measured_value=0.55, limit_value=0.8, anchor_point=(2.0, 8.0, 4.0)),
        ]
        complexity = MoldComplexityEstimate(
            dead_undercut_faces=1, thin_wall_zones=1, hotspot_zones=1, thin_steel_zones=1
        )
        mesh = (
            DfmMeshScalars(
                vertices=[[0, 0, 0], [10, 0, 0], [10, 10, 0], [0, 10, 10]],
                triangles=[[0, 1, 2], [0, 1, 3], [1, 2, 3], [0, 2, 3]],
                tri_draft_deg=[0.0, 2.0, 2.0, 1.5],
                tri_thickness_mm=[0.5, 3.2, 1.4, 1.4],
                tri_steel_gap_mm=[99.0, 99.0, 0.55, 99.0],
                tri_flags=[DFM_FLAG_DRAFT_FAIL | DFM_FLAG_THIN_WALL, DFM_FLAG_HOTSPOT, DFM_FLAG_THIN_STEEL, 0],
            )
            if include_mesh_scalars
            else None
        )
        return EngineDfmResult(
            model=ModelIdentity(ref=target.ref, state_hash="dfm_hash_1"),
            verdict="FAIL", stats={"surfaces_checked": 24, "triangles_checked": 4},
            complexity=complexity, findings=findings, mesh_scalars=mesh,
            allowed_interference_count=len(interference_allowlist or []), elapsed_ms=65,
        )

    def restore_from_checkpoint(
        self,
        target: ModelRef,
        checkpoint_file: str,
    ) -> EngineInspectResult:
        self.restore_calls += 1
        if self.fail_next_restore is not None:
            exc = self.fail_next_restore
            self.fail_next_restore = None
            raise exc
        res = self.inspect(target, level="summary")
        if self.post_rollback_hash_override is not None:
            override = self.post_rollback_hash_override
            self.post_rollback_hash_override = None
            res = res.model_copy(
                update={"model": res.model.model_copy(update={"state_hash": override})}
            )
        return res

    def export_model(
        self,
        target: ModelRef,
        *,
        fmt: str,
        output_path: str,
        roundtrip_verify: bool = True,
        sla_preset: dict[str, Any] | None = None,
        work_dir: str | None = None,
    ) -> EngineExportResult:
        if fmt == "parasolid" and self.fail_parasolid_license:
            raise CreoV2Error(
                ErrorCode.CAPABILITY_UNAVAILABLE,
                "Parasolid export unavailable (PRO_TK_NO_LICENSE -40).",
                stage="v2_export",
                details={"tk_code": -40},
            )
        out = Path(output_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(f"FAKE_{fmt.upper()}_{target.model_name}", encoding="utf-8")
        return EngineExportResult(
            exported_files=[str(out)],
            roundtrip_verified=roundtrip_verify if fmt in ("step", "parasolid") else None,
            closed_solid=True if roundtrip_verify else None,
            open_quilts=0 if roundtrip_verify else None,
            volume_error_pct=0.01 if roundtrip_verify else None,
            elapsed_ms=120,
        )

    def factory_archive(
        self,
        target: ModelRef,
        *,
        output_dir: str,
        bom_source_assembly: ModelRef | None = None,
        export_parts_universal: bool = True,
        export_parts_stl: bool = True,
        roundtrip_verify: bool = True,
        enforce_accuracy_mm: float = 0.001,
        auto_fix_accuracy: bool = False,
        chord_height: float = 0.015,
        angle_control: float = 0.5,
        work_dir: str | None = None,
        timeout_s: float = 120.0,
    ) -> FactoryArchiveResult:
        self.last_factory_archive_kwargs = {
            "target": target.ref,
            "bom_source_assembly": bom_source_assembly.ref if bom_source_assembly else None,
            "export_parts_universal": export_parts_universal,
            "export_parts_stl": export_parts_stl,
            "roundtrip_verify": roundtrip_verify,
            "enforce_accuracy_mm": enforce_accuracy_mm,
            "chord_height": chord_height,
            "angle_control": angle_control,
        }
        root = Path(output_dir)
        d01, d02, d03 = root / "01_Creo_Native", root / "02_Mold_CAD_Universal", root / "03_SLA_Prototype_STL"
        for d in (d01, d02, d03):
            d.mkdir(parents=True, exist_ok=True)

        bom_src = bom_source_assembly or target
        key_candidates = (bom_src.ref, bom_src.model_name, bom_src.model_name.lower())
        items: list[BomPartInfo] = []
        for k in key_candidates:
            if k in self.bom_items_by_source:
                items = list(self.bom_items_by_source[k])
                break
        if not items:
            items = [
                BomPartInfo(
                    part_id="shell_left", model_name="SHELL_LEFT", ref="shell_left.prt",
                    qty_per_set=1, volume_mm3=3500.0, area_mm2=2200.0, bbox_mm=(26.8, 31.1, 14.0),
                    accuracy_mm=0.01 if self.force_accuracy_issue else 0.001,
                    accuracy_ok=not self.force_accuracy_issue,
                    disk_file="01_Creo_Native/shell_left.prt.1",
                ),
                BomPartInfo(
                    part_id="shell_right", model_name="SHELL_RIGHT", ref="shell_right.prt",
                    qty_per_set=1, volume_mm3=3500.0, area_mm2=2200.0, bbox_mm=(26.8, 31.1, 14.0),
                    accuracy_mm=0.001, accuracy_ok=True, disk_file="01_Creo_Native/shell_right.prt.1",
                ),
            ]

        native_files: list[str] = []
        top_native = d01 / f"{target.filename}.1"
        top_native.write_text("FAKE_NATIVE_TOP", encoding="utf-8")
        native_files.append(str(top_native))
        for item in items:
            pf = d01 / f"{item.part_id}.prt.1"
            pf.write_text(f"FAKE_NATIVE_{item.part_id}", encoding="utf-8")
            native_files.append(str(pf))

        step_files: list[str] = []
        xt_files: list[str] = []
        rt_records: list[RoundtripRecord] = []
        univ_names = [target.model_name] + ([i.part_id for i in items if i.part_id.lower() != target.model_name.lower()] if export_parts_universal else [])
        for name in univ_names:
            sf = d02 / f"{name}.stp"
            sf.write_text(f"FAKE_STEP_{name}", encoding="utf-8")
            step_files.append(str(sf))
            if roundtrip_verify:
                bad = self.force_roundtrip_fail and name == target.model_name
                rt_records.append(RoundtripRecord(
                    format="step", model_name=name.upper(), file=str(sf), bytes=sf.stat().st_size,
                    verified=not bad, closed_solid=not bad, solid_bodies=0 if bad else len(items),
                    open_quilts=2 if bad else 0, volume_error_pct=1.25 if bad else 0.002,
                    leaf_parts_checked=len(items),
                ))
            if not self.fail_parasolid_license:
                xf = d02 / f"{name}.x_t"
                xf.write_text(f"FAKE_XT_{name}", encoding="utf-8")
                xt_files.append(str(xf))
                if roundtrip_verify:
                    rt_records.append(RoundtripRecord(
                        format="parasolid", model_name=name.upper(), file=str(xf), bytes=xf.stat().st_size,
                        verified=True, closed_solid=True, solid_bodies=len(items),
                        open_quilts=0, volume_error_pct=0.001, leaf_parts_checked=len(items),
                    ))

        sla_files: list[str] = []
        for item in items:
            stlf = d03 / f"{item.part_id}.stl"
            stlf.write_text(f"FAKE_STL_{item.part_id}", encoding="utf-8")
            sla_files.append(str(stlf))

        warnings: list[str] = []
        if self.fail_parasolid_license:
            warnings.append("Parasolid (.x_t) license unavailable (-40); STEP AP214 verified.")
        acc_issues = [{"model_name": "SHELL_LEFT", "accuracy_type": "relative", "accuracy_mm": 0.01}] if self.force_accuracy_issue else []
        naming_issues = [{"model_name": "中文件", "reason": "non_ascii"}] if self.force_naming_issue else []
        all_rt = all(r.verified for r in rt_records) if rt_records else True

        return FactoryArchiveResult(
            target=target.ref, target_model_name=target.model_name.upper(), target_model_type=target.model_type,
            output_dir=str(root),
            native_dir=str(d01), native_files=native_files, purged_versions_removed=2,
            unique_models_count=len(items) + 1, missing_components=[],
            accuracy_target_mm=enforce_accuracy_mm, accuracy_ok=not acc_issues, accuracy_issues=acc_issues,
            naming_ok=not naming_issues, naming_issues=naming_issues,
            native_passed=not acc_issues and not naming_issues,
            universal_dir=str(d02), step_files=step_files, parasolid_files=xt_files,
            parasolid_available=not self.fail_parasolid_license,
            roundtrip_results=rt_records, all_roundtrip_verified=all_rt,
            sla_dir=str(d03), sla_files=sla_files,
            chord_height_mm=min(chord_height, 0.015), angle_control_deg=min(angle_control, 0.5),
            bom_source_assembly=bom_src.model_name.upper(), bom_source_ref=bom_src.ref,
            total_unique_parts=len(items), total_instances=sum(i.qty_per_set for i in items),
            total_volume_mm3=sum(i.volume_mm3 * i.qty_per_set for i in items),
            bom_items=items,
            exported_files=native_files + step_files + xt_files + sla_files,
            roundtrip_verified=all_rt, warnings=warnings, elapsed_ms=240,
        )

    def probe_licenses(self) -> dict[str, Any]:
        return {
            "fmx_flex_mirror": {"available": True},
            "parasolid": {"available": not self.fail_parasolid_license},
            "aax_geom_copy": {"available": True},
        }

    def setup_callback(self, *, apply: bool = False) -> dict[str, Any]:
        return {
            "readiness": "ready" if apply else "not_loaded",
            "reason": "configured" if apply else "no_runtime_identity_record",
            "protkdat_line": "protkdat D:/cad_workspace/creo_mcp/build/protk.dat",
            "config_pro_path": "D:/cad_workspace/config.pro",
            "config_pro_updated": apply,
            "requires_creo_restart": True,
            "instruction": "Merge protkdat line into config.pro and restart Creo once to activate.",
            "details": {"bloated_payload": "x" * 1800},
        }

    def restart_daemon(self) -> dict[str, Any]:
        self.connected = True
        return {"restarted": True, "pid": 4322}

    def model_exists_in_session(self, target: ModelRef) -> bool:
        return target.model_name.lower() in self.session_models

    def raw_command(
        self, cmd: str, params: dict[str, Any] | None = None, *, timeout_s: float = 30.0
    ) -> dict[str, Any]:
        return {"ok": True, "cmd": cmd, "params": params or {}, "timeout_s": timeout_s}

    def dfm_optimize_pull(
        self, target: ModelRef, *, candidate_dirs: list[tuple[float, float, float]] | None = None,
        allow_sliders: bool = True, material: str = "ABS", surface_finish: str = "spark_erode",
        work_dir: str | None = None, timeout_s: float = 60.0,
    ) -> PullDirOptimizeResult:
        cands = [
            PullDirCandidate(direction=(0.0, 0.0, 1.0), label="+Z", undercut_area_mm2=0.0, undercut_faces=0, estimated_sliders=0, estimated_lifters=0, score=98.5),
            PullDirCandidate(direction=(1.0, 0.0, 0.0), label="+X", undercut_area_mm2=42.0, undercut_faces=4, estimated_sliders=1 if allow_sliders else 0, estimated_lifters=0, score=72.0),
        ]
        if candidate_dirs:
            cands.append(PullDirCandidate(direction=candidate_dirs[0], label="custom_0", undercut_area_mm2=12.0, undercut_faces=1, estimated_sliders=0, score=86.0))
        return PullDirOptimizeResult(
            target=target.ref,
            recommended_pull_dir=(0.0, 0.0, 1.0),
            recommended_slider_dirs=[(1.0, 0.0, 0.0)] if allow_sliders else [],
            candidates=cands,
            elapsed_ms=34,
        )

    def skeleton_create(
        self, target: ModelRef, *, skeleton_name: str | None = None,
        datums: list[dict[str, Any]] | None = None, parameters: dict[str, Any] | None = None,
        template_path: str | None = None, overwrite: bool = False, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> SkeletonActionResult:
        sname = skeleton_name or f"{target.model_name}_SKEL"
        return SkeletonActionResult(
            ok=True, action="skeleton_create", target=target.ref, assembly=target.ref,
            skeleton_model=sname, skeleton_path=f"{work_dir or '.'}/{sname}.prt",
            track="aax_skeleton", is_creo_skeleton=True,
            datums_created=[str(d.get("name", "DTM")) for d in (datums or [])],
            parameters_set=sorted((parameters or {}).keys()),
            state_hash=f"h_{sname}_v1", assembly_state_hash=f"h_{target.model_name}_skel",
            elapsed_ms=110,
        )

    def publish_geom(
        self, target: ModelRef, *, name: str = "PUB_GEOM_1",
        refs: list[dict[str, Any] | str] | None = None, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> SkeletonActionResult:
        return SkeletonActionResult(
            ok=True, action="publish_geom", target=target.ref,
            feature_name=name, feature_id=101, refs_published=len(refs or []),
            state_hash=f"h_{target.model_name}_pg", elapsed_ms=65,
        )

    def copy_geom(
        self, target: ModelRef, *, source: str, assembly: str | None = None,
        publish_geom: str | None = None, refs: list[dict[str, Any] | str] | None = None,
        name: str = "COPY_GEOM_1", dependency: str = "automatic",
        enforce_skeleton_dag: bool = True, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> SkeletonActionResult:
        if enforce_skeleton_dag and target.model_name.lower() == ModelRef.parse(source).model_name.lower():
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Cycle detected in copy_geom", stage="copy_geom")
        return SkeletonActionResult(
            ok=True, action="copy_geom", target=target.ref, assembly=assembly or "",
            feature_name=name, feature_id=202,
            mode="local" if assembly else "external",
            refs_mode="publish_geom" if publish_geom else "direct_refs",
            dag_audit={"checked": enforce_skeleton_dag, "cycle_detected": False, "source_is_skeleton": True, "dependency_depth": 1},
            state_hash=f"h_{target.model_name}_cg", elapsed_ms=85,
        )

    def transform_sequence(
        self, target: ModelRef, *, stages: list[dict[str, Any]],
        interference_allowlist: list[dict[str, Any]] | None = None,
        compute_clearance: bool = True, stop_on_first_collision: bool = False,
        restore_initial: bool = True,
        swept_envelope_stl: dict[str, Any] | str | None = None,
        work_dir: str | None = None, timeout_s: float = 300.0,
    ) -> TransformSequenceResult:
        env_info: dict[str, Any] | None = None
        if swept_envelope_stl is not None:
            out_p = Path(swept_envelope_stl if isinstance(swept_envelope_stl, str) else str(swept_envelope_stl.get("output_path", "swept.stl")))
            out_p.parent.mkdir(parents=True, exist_ok=True)
            out_p.write_text("solid swept\nendsolid swept\n", encoding="utf-8")
            env_info = {"path": str(out_p), "triangles": 420, "bytes": out_p.stat().st_size, "poses_merged": len(stages) * 4}
        collisions: list[dict[str, Any]] = []
        if self.force_transform_collision:
            collisions.append({
                "stage": str(stages[0].get("name", "stage_1")),
                "frame": 3,
                "joint_values": {"arm_l": 75.0},
                "part_1": "torso_shell",
                "instance_1": "TORSO",
                "part_2": "arm_l",
                "instance_2": "ARM_L",
                "volume_mm3": 14.5,
                "status": "FAIL",
                "centroid_mm": [12.5, 6.0, 8.2],
            })
        return TransformSequenceResult(
            ok=True, target=target.ref,
            verdict="FAIL" if collisions else "PASS",
            total_stages=len(stages), total_frames=len(stages) * 4,
            min_clearance_mm=0.0 if collisions else 0.45,
            min_clearance_stage=str(stages[0].get("name", "stage_1")),
            min_clearance_frame=3 if collisions else 1,
            collisions_count=len(collisions), collisions=collisions,
            stages=[{"name": str(s.get("name", f"s{i}")), "frames": 4, "verdict": "FAIL" if collisions else "PASS"} for i, s in enumerate(stages)],
            swept_envelope_stl=env_info, restored=restore_initial,
            state_hash_before="h_before", state_hash_after="h_before", elapsed_ms=380,
        )

    def simprep(
        self, target: ModelRef, *, action: str = "list", name: str | None = None,
        default_rule: str = "include", rules: list[dict[str, Any]] | None = None,
        exclude_parts: list[str] | None = None, graphics_parts: list[str] | None = None,
        geometry_parts: list[str] | None = None, master_parts: list[str] | None = None,
        activate: bool = False, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> SimprepResult:
        rep_name = name or "LIGHT_REP"
        return SimprepResult(
            ok=True, target=target.ref, action=action,
            active_rep=rep_name if activate or action == "activate" else "MASTER REP",
            created_name=rep_name if action == "create" else None,
            items_configured=len(rules or []) + len(exclude_parts or []) + len(graphics_parts or []),
            representations=[{"name": "MASTER REP", "type": "master", "is_default": True}, {"name": rep_name, "type": "user", "is_default": False}],
            state_hash=f"h_{target.model_name}_sr", elapsed_ms=55,
        )

    def famtable(
        self, target: ModelRef, *, action: str = "list", instance_name: str | None = None,
        values: dict[str, Any] | None = None, output_dir: str | None = None,
        save_instance: bool = False, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> FamtableResult:
        inst = instance_name or "M2X8"
        saved_p: str | None = None
        if save_instance and output_dir:
            sp = Path(output_dir) / f"{inst}.prt.1"
            sp.parent.mkdir(parents=True, exist_ok=True)
            sp.write_bytes(b"CREO_FAM_INST")
            saved_p = str(sp)
        return FamtableResult(
            ok=True, target=target.ref, action=action,
            columns=[{"name": "LEN", "type": "dimension"}],
            instances=[{"name": inst, "values": values or {"LEN": 8.0}, "verified_status": "verified"}],
            retrieved_model=inst if action == "retrieve" else None,
            saved_path=saved_p, state_hash=f"h_{target.model_name}_ft", elapsed_ms=45,
        )

    def exploded_view(
        self, target: ModelRef, *, action: str = "render", state_name: str = "EXPLODED_V2",
        explode_factor: float = 1.5, axis_bias: list[float] | None = None,
        custom_offsets: list[dict[str, Any]] | None = None, output_dir: str | None = None,
        view: str = "iso", views: list[str] | None = None,
        width: int = 800, height: int = 600, max_kb: int = 150, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> ExplodedViewResult:
        out_dir = Path(output_dir or work_dir or ".")
        out_dir.mkdir(parents=True, exist_ok=True)
        img_p = out_dir / f"{target.model_name}_exploded_{view}.jpg"
        Image.new("RGB", (640, 480), color=(90, 130, 190)).save(img_p, format="JPEG", quality=80)
        return ExplodedViewResult(
            ok=True, target=target.ref, action=action, state_name=state_name,
            explode_states=[state_name],
            offsets_mm=[{"instance_name": "UPPER", "offset_mm": [0.0, 0.0, 25.0 * explode_factor]}],
            images=[{"name": view, "path": str(img_p), "bytes": img_p.stat().st_size}],
            image_path=str(img_p), model_contaminated=False,
            state_hash_before="h_exp", state_hash_after="h_exp", elapsed_ms=190,
        )

    def create_drawing(
        self, target: ModelRef, *, output_dir: str, drawing_name: str | None = None,
        sheet_size: str = "A3", scale: float | None = None, views: list[str] | None = None,
        exploded_view: bool = False, display_style: str = "hidden",
        show_dimensions: bool = True, max_dimensions: int = 24,
        include_title_block: bool = True, include_bom_table: bool | None = None,
        title: str | None = None, material: str | None = None, drawn_by: str | None = None,
        export_formats: list[str] | None = None, keep_in_session: bool = False,
        work_dir: str | None = None, timeout_s: float = 180.0,
    ) -> DrawingResult:
        out_dir = Path(output_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        dname = drawing_name or f"{target.model_name}_drw"
        fmts = export_formats or ["drw", "pdf", "dxf"]
        files: dict[str, str] = {}
        fbytes: dict[str, int] = {}
        for fmt in fmts:
            p = out_dir / f"{dname}.{fmt}"
            content = b"%PDF-1.4\n%%EOF\n" if fmt == "pdf" else (b"0\nSECTION\n2\nENTITIES\n0\nENDSEC\n0\nEOF\n" if fmt == "dxf" else b"CREO_DRW_V2")
            p.write_bytes(content)
            files[fmt] = str(p)
            fbytes[fmt] = p.stat().st_size
        return DrawingResult(
            ok=True, target=target.ref, target_type=target.model_type, drawing_name=dname,
            sheet_size=sheet_size, sheet_mm=(420.0, 297.0), scale=scale or 1.0,
            views_created=list(views or ["front", "top", "right", "iso"]),
            dimensions_shown=12 if show_dimensions else 0,
            bom_rows=2 if (include_bom_table or target.model_type == "assembly") else 0,
            files=files, file_bytes=fbytes,
            drw_path=files.get("drw"), pdf_path=files.get("pdf"), dxf_path=files.get("dxf"),
            exported_files=list(files.values()), elapsed_ms=210,
        )

    def batch_exec(
        self,
        items: list[dict[str, Any]],
        *,
        work_dir: str | None = None,
        verify_mode: str = "memory_fast",
        save: bool = True,
        stop_on_error: bool = False,
        timeout_s: float = 600.0,
    ) -> EngineBatchExecResult:
        _ = (save, timeout_s)
        results: list[BatchExecItemResult] = []
        ok_n = fail_n = 0
        stopped = False
        for idx, it in enumerate(items):
            tgt = str(it.get("target") or f"batch_{idx}.prt")
            ref = ModelRef.parse(tgt)
            try:
                if it.get("cmd") == "v2_mirror_part":
                    er = self.mirror_part(
                        ref,
                        output_path=str(it.get("output_path") or f"{ref.model_name}_r.prt"),
                        mirror_plane=it.get("mirror_plane", "RIGHT"),
                        mode=str(it.get("mode", "shell_pair_mirror")),
                        work_dir=str(it.get("work_dir") or work_dir or ""),
                    )
                else:
                    er = self.execute_plan(
                        ref,
                        create=bool(it.get("create", False)),
                        model_type=ref.model_type,
                        ops=list(it.get("ops") or []),
                        verify=it.get("verify"),
                        work_dir=str(it.get("work_dir") or work_dir or ""),
                        verify_mode=str(it.get("verify_mode") or verify_mode),
                    )
                ok_n += 1
                results.append(
                    BatchExecItemResult(
                        index=idx,
                        target=tgt,
                        cmd=str(it.get("cmd") or "v2_exec_plan"),
                        ok=True,
                        elapsed_ms=er.elapsed_ms,
                        result=er,
                    )
                )
            except Exception as exc:
                fail_n += 1
                results.append(
                    BatchExecItemResult(index=idx, target=tgt, cmd="v2_exec_plan", ok=False, error={"message": str(exc)})
                )
                if stop_on_error:
                    stopped = True
                    break
        return EngineBatchExecResult(
            total=len(items),
            succeeded=ok_n,
            failed=fail_n,
            stopped_early=stopped,
            verify_mode=verify_mode if verify_mode in ("reload", "memory_fast") else "memory_fast",
            elapsed_ms=len(items) * 25,
            results=results,
        )

    def batch_dfm(
        self,
        items: list[dict[str, Any]],
        *,
        work_dir: str | None = None,
        auto_optimize_pull: bool = False,
        apply_recommended_sliders: bool = False,
        include_mesh_scalars: bool = False,
        stop_on_error: bool = False,
        timeout_s: float = 300.0,
    ) -> EngineBatchDfmResult:
        _ = (work_dir, apply_recommended_sliders, stop_on_error, timeout_s)
        results: list[BatchDfmItemResult] = []
        pass_n = warn_n = fail_n = 0
        for idx, it in enumerate(items):
            tgt = str(it.get("target") or f"part_{idx}.prt")
            ref = ModelRef.parse(tgt)
            pull = tuple(float(v) for v in (it.get("main_pull_dir") or (0.0, 0.0, 1.0)))
            res = self.dfm_audit(
                ref,
                main_pull_dir=(pull[0], pull[1], pull[2]),
                nominal_wall_mm=float(it.get("nominal_wall_mm") or 1.4),
                surface_finish=str(it.get("surface_finish") or "spark_erode"),
                include_mesh_scalars=bool(it.get("include_mesh_scalars", include_mesh_scalars)),
            )
            if res.verdict == "PASS":
                pass_n += 1
            elif res.verdict == "WARN":
                warn_n += 1
            else:
                fail_n += 1
            pull_opt = (
                {"recommended_pull_dir": list(pull), "recommended_label": "+Z", "score": 96.0}
                if (auto_optimize_pull or it.get("auto_optimize_pull"))
                else None
            )
            results.append(
                BatchDfmItemResult(
                    index=idx,
                    target=tgt,
                    ok=True,
                    elapsed_ms=res.elapsed_ms,
                    pull_opt=pull_opt,
                    result=res,
                )
            )
        return EngineBatchDfmResult(
            total=len(items),
            succeeded=len(results),
            failed=0,
            stopped_early=False,
            pass_count=pass_n,
            warn_count=warn_n,
            fail_count=fail_n,
            elapsed_ms=len(results) * 15,
            results=results,
        )

    def batch_inspect(
        self,
        items: list[dict[str, Any]],
        *,
        level: str = "summary",
        work_dir: str | None = None,
        stop_on_error: bool = False,
        timeout_s: float = 120.0,
    ) -> EngineBatchInspectResult:
        _ = (work_dir, stop_on_error, timeout_s)
        results: list[BatchInspectItemResult] = []
        for idx, it in enumerate(items):
            tgt = str(it.get("target") or f"part_{idx}.prt")
            lvl = str(it.get("level") or level)
            ir = self.inspect(ModelRef.parse(tgt), level=lvl)
            results.append(
                BatchInspectItemResult(
                    index=idx,
                    target=tgt,
                    level=lvl,
                    ok=True,
                    elapsed_ms=ir.elapsed_ms,
                    result=ir,
                )
            )
        return EngineBatchInspectResult(
            total=len(items),
            succeeded=len(results),
            failed=0,
            stopped_early=False,
            elapsed_ms=len(results) * 5,
            results=results,
        )


class FakeReverseEngine(ReverseEnginePort):
    """Lightweight reverse-engine double for service/MCP integration tests."""

    def __init__(self, *, delay_s: float = 0.0, fallback: bool = False) -> None:
        self.delay_s = delay_s
        self.fallback = fallback

    def video_ingest(
        self, inputs: dict[str, Any], *, progress_cb: Any = None
    ) -> ReverseResult:
        if callable(progress_cb):
            progress_cb("probing", 0.2)
            progress_cb("analyzing", 0.7)
            progress_cb("done", 1.0)
        if self.delay_s > 0:
            time.sleep(self.delay_s)
        if self.fallback:
            return ReverseResult(
                ok=True,
                mode="video_ingest",
                status="fallback_required",
                fallback={
                    "fallback_backend": "paste",
                    "fallback_reason": "CODEX_CLI_OUTDATED",
                    "upgrade_cmd": "npm i -g @openai/codex@latest",
                    "prompt_resource": "creo://guide/astra_prompt",
                },
                next_step="Paste JSON from web chat via backend='paste'.",
            )
        return ReverseResult(
            ok=True,
            mode="video_ingest",
            status="ok",
            summary={"parts": 2, "dimensions": 5},
            next_step="Review checklist and verify via caliper_blueprint.",
        )

    def image_trace(self, inputs: dict[str, Any]) -> ReverseResult:
        return ReverseResult(
            ok=True,
            mode="image_trace",
            summary={"contour_points": 12},
            sketch_yaml="op: sketch\nentities: []",
        )

    def caliper_blueprint(self, inputs: dict[str, Any]) -> ReverseResult:
        return ReverseResult(ok=True, mode="caliper_blueprint", summary={"verified_count": 3})

    def mesh_align(self, inputs: dict[str, Any]) -> ReverseResult:
        return ReverseResult(ok=True, mode="mesh_align", summary={"aligned": True})

    def mesh_slice(self, inputs: dict[str, Any]) -> ReverseResult:
        return ReverseResult(ok=True, mode="mesh_slice", summary={"slices": 1})

    def fit_feedback(self, inputs: dict[str, Any]) -> ReverseResult:
        return ReverseResult(ok=True, mode="fit_feedback", summary={"updated_pairs": 1})


class FakeDfmHeatmapRenderer(DfmHeatmapPort):
    """Lightweight DfmHeatmapPort fake producing valid <150KB JPEG bytes."""

    def render_heatmap(self, request: DfmHeatmapRequest) -> DfmHeatmapOutput:
        import io

        buf = io.BytesIO()
        Image.new("RGB", (400, 300), color=(200, 60, 50)).save(buf, format="JPEG", quality=75)
        raw = buf.getvalue()
        if request.output_path:
            out = Path(request.output_path)
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_bytes(raw)
        return DfmHeatmapOutput(
            image_bytes=raw, image_mime="image/jpeg", image_path=request.output_path,
            width=400, height=300, elapsed_ms=12,
        )
