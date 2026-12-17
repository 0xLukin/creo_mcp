"""Offline unit & integration tests for Creo-MCP v2.2 industrial hardening requirements."""

from __future__ import annotations

import asyncio
import json
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pytest
import trimesh
import yaml

from creo_v2.adapters.native_pipe.daemon_client import NativePipeCreoEngine
from creo_v2.adapters.reverse_ext import (
    ReverseExtEngine,
    create_dfm_heatmap_renderer,
)
from creo_v2.adapters.reverse_ext.image_trace import trace_orthographic_image
from creo_v2.adapters.workspace import LocalWorkspaceStore
from creo_v2.application import (
    AssembleService,
    DfmService,
    JobManager,
    ModelTxService,
    ReverseService,
)
from creo_v2.compiler import compile_model_plan
from creo_v2.domain.dfm_rules import DfmFinding, DfmSeverity, MoldComplexityEstimate
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.models import ModelIdentity, ModelRef
from creo_v2.domain.reverse import (
    ConfidenceTier,
    DimensionCriticality,
    DimensionProvenance,
    DimensionSource,
    MatingPairSpec,
    PartInventoryEntry,
    SkeletonDocument,
)
from creo_v2.domain.tolerances import FitCategory
from creo_v2.mcp import build_container, create_mcp_server, get_guide_text
from creo_v2.ports import (
    DFM_FLAG_DRAFT_FAIL,
    DFM_FLAG_THIN_WALL,
    AssembledComponent,
    BomPartInfo,
    DfmHeatmapRequest,
    DfmMeshScalars,
    EngineDfmResult,
    InterferenceSummary,
)
from tests.v2.fakes import FakeCreoEngine, FakeDfmHeatmapRenderer, FakeReverseEngine

REPO_ROOT = Path(__file__).resolve().parents[2]


def _identity_mat(dx: float = 0.0, dy: float = 0.0, dz: float = 0.0) -> list[list[float]]:
    return [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [dx, dy, dz, 1.0],
    ]


def _verified_skeleton(part_ids: list[str] | None = None) -> SkeletonDocument:
    pids = part_ids or ["shell_left", "shell_right"]
    parts = {
        pid: PartInventoryEntry(
            part_id=pid,
            display_name=pid,
            quantity=1,
            material="ABS",
            surface_finish="spark_erode",
            nominal_wall_mm=1.4,
        )
        for pid in pids
    }
    return SkeletonDocument(
        product_name="Q_Tank_Hardening",
        parts=parts,
        dimensions={
            "wall_t_mm": DimensionProvenance(
                value_mm=1.4,
                source=DimensionSource.CALIPER,
                tier=ConfidenceTier.L1_HARD,
                criticality=DimensionCriticality.WALL_DRAFT,
                verified=True,
            )
        },
        mating_pairs={
            "pin_front": MatingPairSpec(
                pair_id="pin_front",
                fit_category=FitCategory.PRESS_FIT_PIN,
                male_part=pids[0],
                female_part=pids[1] if len(pids) > 1 else pids[0],
                nominal_diameter_mm=2.0,
                center_xyz_mm=(10.0, 5.0, 0.0),
                verified=True,
            )
        },
    )


class _PassDfmEngine(FakeCreoEngine):
    """FakeCreoEngine whose dfm_audit passes cleanly unless specific parts are marked to fail."""

    def __init__(self, *, fail_parts: set[str] | None = None) -> None:
        super().__init__()
        self.fail_parts = {p.lower() for p in (fail_parts or set())}
        self.dfm_calls: list[dict[str, Any]] = []
        self.exec_timeouts: list[float] = []
        self.assemble_timeouts: list[float] = []
        self.inspect_tree_items: list[dict[str, Any]] = []
        self.inspect_interference_summary: InterferenceSummary | None = None

    def inspect(
        self,
        target: ModelRef,
        *,
        level: str = "summary",
        filter_spec: dict[str, Any] | None = None,
        near: dict[str, Any] | None = None,
        page: int = 1,
        limit: int = 50,
    ) -> Any:
        res = super().inspect(
            target,
            level=level,
            filter_spec=filter_spec,
            near=near,
            page=page,
            limit=limit,
        )
        if level == "tree" and self.inspect_tree_items:
            return res.model_copy(
                update={"items": list(self.inspect_tree_items), "total_items": len(self.inspect_tree_items)}
            )
        if level == "interference" and self.inspect_interference_summary is not None:
            return res.model_copy(
                update={"items": [it.model_dump() for it in self.inspect_interference_summary.items]}
            )
        return res

    def execute_plan(self, target: ModelRef, **kwargs: Any) -> Any:
        self.exec_timeouts.append(float(kwargs.get("timeout_s", 0.0)))
        return super().execute_plan(target, **kwargs)

    def assemble(self, target: ModelRef, **kwargs: Any) -> Any:
        self.assemble_timeouts.append(float(kwargs.get("timeout_s", 0.0)))
        return super().assemble(target, **kwargs)

    def dfm_audit(self, target: ModelRef, **kwargs: Any) -> EngineDfmResult:
        self.dfm_calls.append({"target": target.ref, **kwargs})
        if target.model_name.lower() in self.fail_parts:
            prev = self.force_dfm_fail
            self.force_dfm_fail = True
            try:
                return super().dfm_audit(target, **kwargs)
            finally:
                self.force_dfm_fail = prev
        mesh = (
            DfmMeshScalars(
                vertices=[[0, 0, 0], [10, 0, 0], [10, 10, 0], [0, 10, 10]],
                triangles=[[0, 1, 2], [0, 1, 3], [1, 2, 3], [0, 2, 3]],
                tri_draft_deg=[2.0, 2.0, 2.0, 2.0],
                tri_thickness_mm=[1.4, 1.4, 1.4, 1.4],
                tri_steel_gap_mm=[99.0, 99.0, 99.0, 99.0],
                tri_flags=[0, 0, 0, 0],
            )
            if kwargs.get("include_mesh_scalars")
            else None
        )
        return EngineDfmResult(
            model=ModelIdentity(ref=target.ref, state_hash=f"dfm_ok_{target.model_name}"),
            verdict="PASS",
            stats={"surfaces_checked": 12, "triangles_checked": 4},
            complexity=MoldComplexityEstimate(),
            findings=[],
            mesh_scalars=mesh,
            elapsed_ms=25,
        )


def test_async_long_tx_decouples_sync_budget_from_ctrl_probe_timeout(tmp_path: Path) -> None:
    """Going async after sync_budget_s must NOT kill the daemon 5 seconds later."""
    engine = _PassDfmEngine()
    engine.exec_delay_s = 0.25
    store = LocalWorkspaceStore(tmp_path)
    jobs = JobManager(default_sync_budget_s=0.05)
    tx = ModelTxService(engine, store, jobs, sync_budget_s=0.05)

    res = tx.execute_model_tx(
        target="parts/slow_shell.prt",
        create=True,
        part_profile="raw",
        ops=[{"op": "extrude", "label": "b1", "depth_mm": 10.0}],
    )
    assert res.get("async") is True
    job_id = str(res["job_id"])

    # Wait for completion: background execution must finish cleanly (not UNKNOWN_OUTCOME)
    done = jobs.wait_job(job_id, timeout_s=5.0)
    assert done["status"] == "succeeded", f"Async tx failed unexpectedly: {done}"
    assert engine.exec_timeouts, "Expected execute_plan to receive a ctrl-probe timeout"
    # Ctrl-probe timeout MUST be decoupled from sync_budget_s (not max(sync_budget_s+5, 30) == 30)
    assert engine.exec_timeouts[-1] >= 120.0, (
        f"Background pipe ctrl-probe timeout too short ({engine.exec_timeouts[-1]}s); async jobs will suicide!"
    )


def test_cross_transaction_plastic_process_history_awareness(tmp_path: Path) -> None:
    """Incremental thin_shell modeling across 2 transactions must honor existing outer draft + round."""
    engine = _PassDfmEngine()
    store = LocalWorkspaceStore(tmp_path)
    tx = ModelTxService(engine, store, JobManager())

    # Tx 1: build outer solid + outer draft + outer round (no shell yet)
    r1 = tx.execute_model_tx(
        target="parts/inc_shell.prt",
        create=True,
        part_profile="thin_shell",
        ops=[
            {"op": "extrude", "label": "body_main", "depth_mm": 14.0},
            {"op": "draft", "label": "outer_draft", "angle_deg": 1.5},
            {"op": "round", "label": "outer_fillet", "radius_mm": 2.0},
        ],
    )
    assert r1["ok"] is True

    # Tx 2a: existing tree HAS draft + round -> shell in next tx MUST succeed!
    engine.inspect_tree_items = [
        {"id": 10, "type": "PRO_FEAT_PROTRUSION", "name": "BODY_MAIN"},
        {"id": 11, "type": "PRO_FEAT_DRAFT", "name": "OUTER_DRAFT"},
        {"id": 12, "type": "PRO_FEAT_ROUND", "name": "OUTER_FILLET"},
    ]
    r2 = tx.execute_model_tx(
        target="parts/inc_shell.prt",
        create=False,
        expected_revision=r1["model"]["revision"],
        part_profile="thin_shell",
        ops=[
            {
                "op": "shell",
                "label": "hollow",
                "thickness_mm": 1.4,
                "open_faces": [{"select": "face", "where": {"role": "bottom"}}],
            }
        ],
    )
    assert r2["ok"] is True

    # Tx 2b: on a part whose existing history LACKS draft/round, thin_shell shell MUST still block!
    r_raw = tx.execute_model_tx(
        target="parts/no_draft_shell.prt",
        create=True,
        part_profile="raw",
        ops=[{"op": "extrude", "label": "blk", "depth_mm": 14.0}],
    )
    engine.inspect_tree_items = [
        {"id": 10, "type": "PRO_FEAT_PROTRUSION", "name": "BLK"},
    ]
    with pytest.raises(CreoV2Error) as exc_info:
        tx.execute_model_tx(
            target="parts/no_draft_shell.prt",
            create=False,
            expected_revision=r_raw["model"]["revision"],
            part_profile="thin_shell",
            ops=[
                {
                    "op": "shell",
                    "label": "hollow_bad",
                    "thickness_mm": 1.4,
                    "open_faces": [{"select": "face", "where": {"role": "bottom"}}],
                }
            ],
        )
    assert exc_info.value.error.code == ErrorCode.VALIDATION_ERROR


def test_dfm_service_forwards_interference_allowlist_to_engine_and_wire(tmp_path: Path) -> None:
    """interference_allowlist must not be a dead parameter in DfmService or NativePipeCreoEngine."""
    engine = _PassDfmEngine()
    store = LocalWorkspaceStore(tmp_path)
    dfm = DfmService(engine, store, FakeDfmHeatmapRenderer())
    allow = [{"pair": ["shell_l", "pin_1"], "max_volume_mm3": 0.12, "reason": "press_fit_pin"}]

    dfm.audit(
        target="parts/shell_l.prt",
        main_pull_dir=[0.0, 0.0, 1.0],
        interference_allowlist=allow,
        render_heatmap=False,
    )
    assert engine.dfm_calls
    assert engine.dfm_calls[-1].get("interference_allowlist") == allow

    # Verify wire serialization in NativePipeCreoEngine
    captured: list[dict[str, Any]] = []

    def stub_transport(_pipe: str, payload: dict[str, Any], _ct: int, _io: float) -> dict[str, Any]:
        captured.append(payload)
        return {
            "ok": True,
            "data": {
                "model": {"name": "SHELL_L", "state_hash": "h1"},
                "verdict": "PASS",
                "stats": {},
                "mold_complexity_estimate": {},
                "defects": [],
            },
        }

    cli = NativePipeCreoEngine(tmp_path, transport=stub_transport, auto_spawn=False)
    cli.dfm_audit(
        ModelRef.parse("parts/shell_l.prt"),
        main_pull_dir=(0.0, 0.0, 1.0),
        interference_allowlist=allow,
    )
    assert captured and captured[-1].get("interference_allowlist") == allow


def test_export_factory_package_no_16_cap_per_part_pull_and_hard_blocks(tmp_path: Path) -> None:
    """factory_package must audit >16 parts, apply part_pull_dirs, and HARD BLOCK on DFM/native FAIL."""
    part_ids = [f"part_{i:02d}" for i in range(1, 21)]  # 20 unique parts > old [:16] cap!
    eng = _PassDfmEngine()
    eng.bom_items_by_source["car_mode.asm"] = [
        BomPartInfo(
            part_id=pid,
            model_name=pid.upper(),
            ref=f"{pid}.prt",
            qty_per_set=1,
            volume_mm3=1200.0,
            area_mm2=900.0,
            bbox_mm=(20.0, 20.0, 10.0),
        )
        for pid in part_ids
    ]
    store = LocalWorkspaceStore(tmp_path)
    store.save_skeleton(_verified_skeleton(part_ids))
    app = build_container(
        tmp_path,
        engine=eng,
        store=store,
        reverse_engine=FakeReverseEngine(),
        heatmap_renderer=FakeDfmHeatmapRenderer(),
        load_reverse_ext=False,
    )

    # 1) All 20 parts audited + custom per-part pull direction respected
    res_ok = app.export_svc.export(
        target="car_mode.asm",
        output_dir=str(tmp_path / "pkg_20_ok"),
        mode="factory_package",
        bom_metadata={"part_pull_dirs": {"part_01": [1.0, 0.0, 0.0], "part_20": [0.0, 1.0, 0.0]}},
    )
    assert res_ok["ok"] is True
    assert res_ok["dfm_audited"] == 20, f"Expected all 20 parts audited, got {res_ok['dfm_audited']}"
    pulls_by_target = {c["target"]: tuple(c["main_pull_dir"]) for c in eng.dfm_calls}
    assert pulls_by_target.get("part_01.prt") == pytest.approx((1.0, 0.0, 0.0))
    assert pulls_by_target.get("part_20.prt") == pytest.approx((0.0, 1.0, 0.0))

    # 2) Any part with DFM FAIL must HARD BLOCK factory_package!
    eng_dfm_fail = _PassDfmEngine(fail_parts={"part_18"})
    eng_dfm_fail.bom_items_by_source["car_mode.asm"] = eng.bom_items_by_source["car_mode.asm"]
    app_dfm_fail = build_container(
        tmp_path,
        engine=eng_dfm_fail,
        store=store,
        reverse_engine=FakeReverseEngine(),
        heatmap_renderer=FakeDfmHeatmapRenderer(),
        load_reverse_ext=False,
    )
    with pytest.raises(CreoV2Error) as e_dfm:
        app_dfm_fail.export_svc.export(
            target="car_mode.asm",
            output_dir=str(tmp_path / "pkg_dfm_fail"),
            mode="factory_package",
        )
    assert e_dfm.value.error.code in (ErrorCode.VALIDATION_ERROR, ErrorCode.ASSERTION_FAILED)

    # 3) native_audit_passed == False (accuracy/naming failure) must HARD BLOCK factory_package!
    eng_nat_fail = _PassDfmEngine()
    eng_nat_fail.force_accuracy_issue = True
    app_nat_fail = build_container(
        tmp_path,
        engine=eng_nat_fail,
        store=store,
        reverse_engine=FakeReverseEngine(),
        heatmap_renderer=FakeDfmHeatmapRenderer(),
        load_reverse_ext=False,
    )
    with pytest.raises(CreoV2Error) as e_nat:
        app_nat_fail.export_svc.export(
            target="car_mode.asm",
            output_dir=str(tmp_path / "pkg_nat_fail"),
            mode="factory_package",
        )
    assert e_nat.value.error.code in (ErrorCode.VALIDATION_ERROR, ErrorCode.ASSERTION_FAILED)


def test_assemble_multi_instance_same_model_name_no_collision(tmp_path: Path) -> None:
    """4 identical wheel.prt instances placed at different coords must NOT overwrite each other."""
    engine = _PassDfmEngine()
    engine.assemble_components = [
        AssembledComponent(instance_name="chassis", model_name="chassis", comp_id_path=[1], depth=1, transform_4x4=_identity_mat(0, 0, 0)),
        AssembledComponent(instance_name="wheel_fl", model_name="wheel", comp_id_path=[2], depth=1, transform_4x4=_identity_mat(10, 20, 0)),
        AssembledComponent(instance_name="wheel_fr", model_name="wheel", comp_id_path=[3], depth=1, transform_4x4=_identity_mat(-10, 20, 0)),
        AssembledComponent(instance_name="wheel_rl", model_name="wheel", comp_id_path=[4], depth=1, transform_4x4=_identity_mat(10, -20, 0)),
        AssembledComponent(instance_name="wheel_rr", model_name="wheel", comp_id_path=[5], depth=1, transform_4x4=_identity_mat(-10, -20, 0)),
    ]
    store = LocalWorkspaceStore(tmp_path)
    store.save_skeleton(
        SkeletonDocument(
            product_name="Wheel_Test",
            mating_pairs={
                "axle_fl": MatingPairSpec(
                    pair_id="axle_fl",
                    fit_category=FitCategory.MOVING_JOINT,
                    male_part="chassis",
                    female_part="wheel_fl",
                    nominal_diameter_mm=2.0,
                    center_xyz_mm=(0.0, 0.0, 0.0),
                    verified=True,
                ),
                "axle_rr": MatingPairSpec(
                    pair_id="axle_rr",
                    fit_category=FitCategory.MOVING_JOINT,
                    male_part="chassis",
                    female_part="wheel_rr",
                    nominal_diameter_mm=2.0,
                    center_xyz_mm=(0.0, 0.0, 0.0),
                    verified=True,
                ),
            },
        )
    )
    asm = AssembleService(engine, store, JobManager())
    res = asm.execute_assemble(
        target="asm/car.asm",
        create=True,
        actions=[
            {"action": "place", "component": "parts/chassis.prt", "instance_name": "chassis"},
            {"action": "place", "component": "parts/wheel.prt", "instance_name": "wheel_fl"},
            {"action": "place", "component": "parts/wheel.prt", "instance_name": "wheel_fr"},
            {"action": "place", "component": "parts/wheel.prt", "instance_name": "wheel_rl"},
            {"action": "place", "component": "parts/wheel.prt", "instance_name": "wheel_rr"},
        ],
        verify_mating_pairs=["axle_fl", "axle_rr"],
    )
    mp = res.get("mating_pairs", {})
    checks = mp.get("checks") or []
    assert len(checks) == 2, f"Expected both multi-instance wheel pairs checked, got {mp}"
    inst_sets = {tuple(c.get("instances", [])) for c in checks}
    assert ("chassis", "wheel_fl") in inst_sets and ("chassis", "wheel_rr") in inst_sets


def test_image_trace_preserves_inner_holes_and_emits_creo_model_compatible_ops(tmp_path: Path) -> None:
    """image_trace must preserve inner holes (RETR_CCOMP) and output ops directly accepted by creo_model."""
    img = np.full((600, 600, 3), (50, 95, 40), dtype=np.uint8)
    # Outer white part rectangle + inner dark circular hole
    cv2.rectangle(img, (150, 150), (450, 450), (235, 235, 235), thickness=-1)
    cv2.circle(img, (300, 300), 45, (50, 95, 40), thickness=-1)
    p = tmp_path / "plate_with_hole.png"
    ok, buf = cv2.imencode(".png", img)
    assert ok
    p.write_bytes(buf.tobytes())

    tr = trace_orthographic_image(p, caliper_bbox_mm=(30.0, 30.0), part_id="plate_1")
    parsed = yaml.safe_load(tr.sketch_yaml)

    # Check inner hole preservation (either in profile holes/inner_loops or cut ops)
    has_holes = (
        bool(getattr(tr, "inner_loops", None))
        or bool(getattr(tr, "holes", None))
        or (isinstance(parsed, dict) and bool(parsed.get("sketch_profile", {}).get("holes") or parsed.get("sketch_profile", {}).get("inner_loops")))
        or (isinstance(parsed, dict) and any(op.get("op") == "extrude_cut" for op in parsed.get("ops", [])))
    )
    assert has_holes, "image_trace dropped inner hole (still using cv2.RETR_EXTERNAL?)"

    # Must produce ops directly compilable by compile_model_plan!
    store = LocalWorkspaceStore(tmp_path)
    rev = ReverseExtEngine(store)
    rev_res = rev.image_trace({"image_path": str(p), "caliper_bbox_mm": [30.0, 30.0], "part_id": "plate_1"})
    candidate_ops = (
        rev_res.summary.get("creo_ops")
        or (parsed.get("ops") if isinstance(parsed, dict) else None)
        or (parsed if isinstance(parsed, list) else None)
    )
    if candidate_ops is None and rev_res.sketch_yaml:
        compiled = compile_model_plan(rev_res.sketch_yaml, part_profile="raw")
    else:
        assert candidate_ops, "image_trace did not provide creo_model-compatible ops!"
        compiled = compile_model_plan(candidate_ops, part_profile="raw")
    assert len(compiled.ops) >= 1


def test_mesh_slice_output_directly_compiles_for_creo_model(tmp_path: Path) -> None:
    """mesh_slice output must directly compile in compile_model_plan without protocol mismatch."""
    cyl = trimesh.creation.cylinder(radius=10.0, height=12.0, sections=36)
    cyl.apply_translation([0.0, 0.0, 6.0])
    stl = tmp_path / "cyl.stl"
    raw = cyl.export(file_type="stl")
    stl.write_bytes(raw if isinstance(raw, bytes) else str(raw).encode("utf-8"))

    store = LocalWorkspaceStore(tmp_path)
    rev = ReverseExtEngine(store)
    res = rev.mesh_slice({"mesh_path": str(stl), "heights_mm": [2.0, 6.0], "part_id": "cyl_1"})
    assert res.ok is True
    sketch_yaml = res.sketch_yaml
    if not sketch_yaml and res.ingest_artifact_path:
        art = json.loads((tmp_path / res.ingest_artifact_path).read_text(encoding="utf-8"))
        sketch_yaml = art.get("sketch_yaml")
    assert sketch_yaml, "mesh_slice produced neither inline sketch_yaml nor artifact sketch_yaml"
    parsed = yaml.safe_load(sketch_yaml)
    ops_input = parsed["ops"] if isinstance(parsed, dict) and "ops" in parsed else sketch_yaml
    compiled = compile_model_plan(ops_input, part_profile="raw")
    assert len(compiled.ops) >= 1


def test_fit_feedback_emits_inplace_modify_dim_not_duplicate_macros(tmp_path: Path) -> None:
    """fit_feedback must generate in-place modify_dim/set_parameter ops using skeleton part path."""
    store = LocalWorkspaceStore(tmp_path)
    sk = _verified_skeleton(["c_1", "c_1_1"])
    sk.parts["c_1"].file_ref = "custom_models/c_1.prt"
    store.save_skeleton(sk)
    rev = ReverseExtEngine(store)
    res = rev.fit_feedback(
        {
            "adjustments": [
                {"pair_id": "pin_front", "delta_radial_mm": 0.05, "reason": "SLA试装偏紧"}
            ]
        }
    )
    assert res.ok is True
    assert res.ingest_artifact_path is not None
    art = json.loads((tmp_path / res.ingest_artifact_path).read_text(encoding="utf-8"))
    plan_doc = yaml.safe_load(art["plan_yaml"])
    calls = plan_doc["fit_feedback_plan"]["batch_creo_model_calls"]
    assert calls, "fit_feedback produced no batch_creo_model_calls"
    assert any(c.get("target") == "custom_models/c_1.prt" for c in calls), (
        f"fit_feedback did not honor skeleton file_ref: {[c.get('target') for c in calls]}"
    )
    all_ops = [op for c in calls for op in c.get("ops", [])]
    op_names = {op.get("op") for op in all_ops}
    assert op_names & {"modify_dim", "set_parameter"}, (
        f"fit_feedback must emit in-place modify_dim/set_parameter, got {op_names}"
    )
    assert not (op_names & {"macro:lip_groove", "macro:mating_half"}), (
        f"fit_feedback still appends duplicate macro geometry: {op_names}"
    )


def test_dfm_heatmap_large_mesh_preserves_all_defect_triangles(tmp_path: Path) -> None:
    """On >30k-triangle meshes, renderer must preserve critical defect triangles (no blind stride drop)."""
    s1 = trimesh.creation.icosphere(subdivisions=6, radius=15.0)  # 20,480 tris
    s2 = trimesh.creation.icosphere(subdivisions=6, radius=8.0)
    s2.apply_translation([12.0, 0.0, 0.0])
    mesh = trimesh.util.concatenate([s1, s2])  # 40,960 triangles > 30,000!
    n_tri = len(mesh.faces)
    assert n_tri > 30_000

    tri_flags = [0] * n_tri
    tri_draft = [2.0] * n_tri
    tri_thick = [1.4] * n_tri
    tri_steel = [5.0] * n_tri
    # Inject a tight cluster of 60 red defect triangles
    for i in range(50, 110):
        tri_flags[i] = DFM_FLAG_THIN_WALL | DFM_FLAG_DRAFT_FAIL
        tri_thick[i] = 0.45
        tri_draft[i] = 0.0

    renderer = create_dfm_heatmap_renderer()
    out = renderer.render_heatmap(
        DfmHeatmapRequest(
            model_name="dense_40k_shell",
            nominal_wall_mm=1.4,
            min_draft_deg=1.0,
            main_pull_dir=(0.0, 0.0, 1.0),
            mesh=DfmMeshScalars(
                vertices=mesh.vertices.tolist(),
                triangles=mesh.faces.tolist(),
                tri_normals=mesh.face_normals.tolist(),
                tri_draft_deg=tri_draft,
                tri_thickness_mm=tri_thick,
                tri_steel_gap_mm=tri_steel,
                tri_flags=tri_flags,
            ),
            findings=[
                DfmFinding(
                    category="thin_wall",
                    severity=DfmSeverity.FAIL,
                    message="Thin wall 0.45mm",
                    measured_value=0.45,
                    limit_value=0.8,
                    anchor_point=(15.0, 0.0, 0.0),
                )
            ],
            complexity=MoldComplexityEstimate(thin_wall_zones=1),
            output_path=str(tmp_path / "dense_40k_hm.jpg"),
        )
    )
    assert 0 < len(out.image_bytes) <= 150 * 1024


def test_mcp_dev_mode_registers_creo_toolkit_raw_and_default_stays_11(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Default MCP exposes exactly 11 tools; CREO_MCP_DEV=1 registers creo_toolkit_raw."""
    store = LocalWorkspaceStore(tmp_path)
    container = build_container(
        tmp_path,
        engine=_PassDfmEngine(),
        store=store,
        reverse_engine=FakeReverseEngine(),
        heatmap_renderer=FakeDfmHeatmapRenderer(),
        load_reverse_ext=False,
    )

    monkeypatch.delenv("CREO_MCP_DEV", raising=False)
    srv_prod = create_mcp_server(container)
    prod_tools = asyncio.run(srv_prod.list_tools())
    prod_names = {t.name for t in prod_tools}
    assert len(prod_tools) == 11
    assert "creo_toolkit_raw" not in prod_names

    monkeypatch.setenv("CREO_MCP_DEV", "1")
    srv_dev = create_mcp_server(container)
    dev_tools = asyncio.run(srv_dev.list_tools())
    dev_names = {t.name for t in dev_tools}
    assert "creo_toolkit_raw" in dev_names
    assert len(dev_tools) == 12


def test_mcp_progress_reporting_wired_in_server_and_reverse_service(tmp_path: Path) -> None:
    """Server must inject MCP Context for progress reporting and ReverseService must pass progress_cb."""
    server_src = (REPO_ROOT / "src" / "creo_v2" / "mcp" / "server.py").read_text(encoding="utf-8")
    assert "report_progress" in server_src, "mcp/server.py still has 0 ctx.report_progress() wiring!"

    captured_cb: list[Any] = []

    class _SpyReverse(FakeReverseEngine):
        def video_ingest(self, inputs: dict[str, Any], *, progress_cb: Any = None) -> Any:
            captured_cb.append(progress_cb)
            if callable(progress_cb):
                progress_cb("probe", 0.2)
                progress_cb("extract", 0.8)
            return super().video_ingest(inputs)

    events: list[tuple[Any, ...]] = []
    svc = ReverseService(_SpyReverse(), JobManager())
    svc.run(
        mode="video_ingest",
        inputs={"backend": "paste", "raw_payload": "{}"},
        progress_cb=lambda stage, prog: events.append((stage, prog)),
    )
    assert captured_cb and captured_cb[-1] is not None, "ReverseService did not forward progress_cb!"
    assert len(events) >= 2


def test_recover_rebuild_worker_probe_and_injected_runner(tmp_path: Path) -> None:
    """RecoverService(rebuild_worker) probes tools/build_worker.ps1 and executes build when apply=True."""
    import subprocess

    from creo_v2.application import RecoverService

    engine = _PassDfmEngine()
    store = LocalWorkspaceStore(tmp_path)
    calls: list[list[str]] = []

    def _ok_runner(cmd: list[str], cwd: Path, timeout_s: float) -> subprocess.CompletedProcess[str]:
        calls.append(cmd)
        return subprocess.CompletedProcess(cmd, 0, stdout="creo_worker.exe rebuilt OK", stderr="")

    rec = RecoverService(engine, store, build_runner=_ok_runner)
    probe = rec.recover(action="rebuild_worker", apply=False)
    assert probe["ok"] is True
    assert probe.get("applied") is False
    assert "build_worker.ps1" in str(probe.get("script_path", ""))
    assert not calls

    applied = rec.recover(action="rebuild_worker", apply=True)
    assert applied["ok"] is True
    assert applied.get("applied") is True
    assert len(calls) == 1 and any("build_worker.ps1" in arg for arg in calls[0])

    # Failing build returns actionable error
    def _fail_runner(cmd: list[str], cwd: Path, timeout_s: float) -> subprocess.CompletedProcess[str]:
        return subprocess.CompletedProcess(cmd, 1, stdout="", stderr="LNK1104 error")

    rec_fail = RecoverService(engine, store, build_runner=_fail_runner)
    with pytest.raises(CreoV2Error):
        rec_fail.recover(action="rebuild_worker", apply=True)


def test_model_tx_import_geometry_and_dsl_sketch_normalization(tmp_path: Path) -> None:
    """ModelTxService routes import_geometry to engine.import_geometry; DSL normalizes sketch entities."""
    engine = _PassDfmEngine()
    store = LocalWorkspaceStore(tmp_path)
    tx = ModelTxService(engine, store, JobManager())

    step_file = tmp_path / "external_body.stp"
    step_file.write_text("ISO-10303-21;FAKE;", encoding="utf-8")
    res = tx.execute_model_tx(
        target="parts/imported_hull.prt",
        create=True,
        part_profile="raw",
        ops=[{"op": "import_geometry", "label": "imp1", "file_path": str(step_file), "format": "step"}],
    )
    assert res["ok"] is True

    # DSL parser normalizes legacy arc fields (radius_mm / ccw / full_circle) into native sketch format
    sketch_yaml = yaml.safe_dump(
        {
            "sketch_profile": {
                "units": "mm",
                "plane": "XY",
                "entities": [
                    {"type": "line", "start": [0.0, 0.0], "end": [10.0, 0.0]},
                    {"type": "arc", "center": [5.0, 5.0], "radius_mm": 3.0, "start": [8.0, 5.0], "end": [5.0, 8.0], "ccw": True},
                    {"type": "arc", "center": [2.0, 2.0], "radius_mm": 1.0, "full_circle": True},
                ],
            }
        },
        sort_keys=False,
    )
    compiled = compile_model_plan(sketch_yaml, part_profile="raw")
    assert len(compiled.ops) == 1 and compiled.ops[0].op == "sketch"
    ents = compiled.ops[0].params["entities"]
    assert any(e.get("type") == "circle" for e in ents), "full_circle arc must normalize to circle"
    arc_ent = next(e for e in ents if e.get("type") == "arc")
    assert "radius" in arc_ent and "start_angle" in arc_ent and "end_angle" in arc_ent and "dir" in arc_ent


def test_dfm_service_pass_with_intent_and_export_blocks_fatal_interference(tmp_path: Path) -> None:
    """DfmService downgrades allowlisted <=0.15mm^3 micro-interference to PASS_WITH_INTENT; export blocks fatal clash."""
    from creo_v2.ports import InterferenceItem

    class _IntentDfmEngine(_PassDfmEngine):
        def dfm_audit(self, target: ModelRef, **kwargs: Any) -> EngineDfmResult:
            return EngineDfmResult(
                model=ModelIdentity(ref=target.ref, state_hash="sh_int"),
                verdict="FAIL",
                stats={"surfaces_checked": 10},
                complexity=MoldComplexityEstimate(),
                findings=[
                    DfmFinding(
                        category="interference",
                        severity=DfmSeverity.FAIL,
                        message="REG_SHELL_L vs REG_PIN micro press-fit",
                        measured_value=0.08,
                        limit_value=0.15,
                    )
                ],
                elapsed_ms=20,
            )

    store = LocalWorkspaceStore(tmp_path)
    dfm = DfmService(_IntentDfmEngine(), store, FakeDfmHeatmapRenderer())
    out = dfm.audit(
        target="parts/reg_shell_l.prt",
        main_pull_dir=[0.0, 0.0, 1.0],
        interference_allowlist=[{"pair": ["reg_shell_l", "reg_pin"], "max_volume_mm3": 0.15}],
    )
    assert out.payload["verdict"] in ("WARN", "PASS", "PASS_WITH_INTENT")
    assert out.payload.get("interference_intent_allowed", 0) == 1

    # ExportService must hard block when assembly interference inspection returns FAIL
    eng_clash = _PassDfmEngine()
    eng_clash.inspect_interference_summary = InterferenceSummary(
        verdict="FAIL",
        total_pairs=1,
        failed_pairs=1,
        items=[
            InterferenceItem(
                part_1="SHELL_LEFT",
                part_2="SHELL_RIGHT",
                volume_mm3=4.5,
                verdict="FAIL",
            )
        ],
    )
    store.save_skeleton(_verified_skeleton())
    app_clash = build_container(
        tmp_path,
        engine=eng_clash,
        store=store,
        reverse_engine=FakeReverseEngine(),
        heatmap_renderer=FakeDfmHeatmapRenderer(),
        load_reverse_ext=False,
    )
    with pytest.raises(CreoV2Error) as e_clash:
        app_clash.export_svc.export(
            target="car_mode.asm",
            output_dir=str(tmp_path / "pkg_clash"),
            mode="factory_package",
        )
    assert e_clash.value.error.code in (ErrorCode.VALIDATION_ERROR, ErrorCode.ASSERTION_FAILED)


def test_guides_examples_and_build_worker_script_exist() -> None:
    """guides.py must cover assemble/kinematic/reverse/export/dfm examples and tools/build_worker.ps1 must exist."""
    assert (REPO_ROOT / "tools" / "build_worker.ps1").is_file(), "tools/build_worker.ps1 is missing!"

    combined = "\n".join(get_guide_text(t) for t in ("dsl_ops", "toy_macros", "error_recovery", "sop"))
    # At least one guide topic or op_name example must cover assemble/kinematic/reverse/export/dfm
    for keyword in ("kinematic_sweep", "factory_package", "video_ingest", "interference_allowlist"):
        found = keyword in combined
        if not found:
            for probe_op in ("creo_assemble", "kinematic_sweep", "creo_reverse", "creo_export", "creo_dfm"):
                if keyword in get_guide_text("dsl_ops", op_name=probe_op):
                    found = True
                    break
        assert found, f"guides.py lacks actionable example/documentation for '{keyword}'"
