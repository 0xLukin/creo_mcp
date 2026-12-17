"""Phase 2 tests: 4 plastic injection-molding macros lowering, mirror_part/split_bodies/set_accuracy, and creo_assemble."""

from __future__ import annotations

from pathlib import Path

import pytest

from creo_v2.adapters.native_pipe import NativePipeCreoEngine
from creo_v2.adapters.workspace import LocalWorkspaceStore
from creo_v2.application import AssembleService, JobManager, ModelTxService
from creo_v2.compiler import compile_model_plan
from creo_v2.domain import (
    CreoV2Error,
    ErrorCode,
    FitCategory,
    MatingPairSpec,
    ModelRef,
    SkeletonDocument,
)
from creo_v2.ports import AssembledComponent, ClearanceItem, InterferenceItem
from tests.v2.fakes import FakeCreoEngine


def _identity_mat(dx: float = 0.0, dy: float = 0.0, dz: float = 0.0) -> list[list[float]]:
    """Creo ProMatrix row-major 4x4 transform (translation in row 3)."""
    return [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [dx, dy, dz, 1.0],
    ]


def test_plastic_macro_boss_lowering_and_sink_guards() -> None:
    # Standard M2.0 boss with 4 gussets + R0.3 / C0.3 details
    plan = compile_model_plan(
        [
            {
                "op": "macro:boss",
                "label": "boss_fl",
                "screw_size": "M2.0",
                "wall_t_mm": 1.4,
                "point": [8.0, 10.0, 1.4],
                "height_mm": 6.5,
                "recess_below_parting_mm": 0.2,
                "gussets": 4,
                "add_details": True,
            }
        ],
        part_profile="raw",
    )
    assert plan.macros_lowered == 1
    labels = [op.label for op in plan.ops]
    assert "boss_fl_cyl" in labels
    assert "boss_fl_hole" in labels
    assert "boss_fl_gusset_4" in labels
    assert "boss_fl_root_r" in labels
    assert "boss_fl_lead_c" in labels
    cyl = next(op for op in plan.ops if op.label == "boss_fl_cyl")
    assert cyl.params["depth_mm"] == pytest.approx(6.3)

    # Sink-mark wall guard: (5.0 - 1.6)/2 = 1.7mm > 0.7 * 1.4 (0.98mm) -> VALIDATION_ERROR
    with pytest.raises(CreoV2Error) as e_sink:
        compile_model_plan(
            [{"op": "macro:boss", "wall_t_mm": 1.4, "inner_dia_mm": 1.6, "outer_dia_mm": 5.0}],
            part_profile="raw",
        )
    assert e_sink.value.error.code == ErrorCode.VALIDATION_ERROR

    # Crater relief allows thicker boss with warning
    plan_crater = compile_model_plan(
        [{"op": "macro:boss", "wall_t_mm": 1.4, "inner_dia_mm": 1.6, "outer_dia_mm": 4.2, "crater_relief": True}],
        part_profile="raw",
    )
    assert plan_crater.warnings

    # Unsupported screw size rejected
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "macro:boss", "screw_size": "M99"}], part_profile="raw")


def test_plastic_macro_lip_groove_and_rib_network() -> None:
    lip_plan = compile_model_plan(
        [
            {
                "op": "macro:lip_groove",
                "label": "shell_lip",
                "side": "both",
                "outer_w_mm": 26.8,
                "outer_h_mm": 31.1,
                "wall_t_mm": 1.4,
                "clearance_mm": 0.08,
                "axial_gap_mm": 0.20,
                "beauty_groove_mm": 0.25,
            }
        ],
        part_profile="raw",
    )
    labels = [op.label for op in lip_plan.ops]
    assert "shell_lip_lip_outer" in labels
    assert "shell_lip_lip_cavity" in labels
    assert "shell_lip_groove_step" in labels
    assert "shell_lip_beauty_notch" in labels

    # Rib network (valid 0.55T, H<=3T, tip>=0.4mm)
    rib_plan = compile_model_plan(
        [
            {
                "op": "macro:rib_network",
                "label": "inner_ribs",
                "wall_t_mm": 1.4,
                "rib_t_mm": 0.80,
                "height_mm": 3.5,
                "draft_deg": 0.8,
                "count": 3,
                "span_mm": 14.0,
            }
        ],
        part_profile="raw",
    )
    assert len(rib_plan.ops) == 6  # 3 drafted ribs + 3 R0.3 root fillets
    rib_exts = [op for op in rib_plan.ops if op.op == "extrude"]
    assert len(rib_exts) == 3
    assert all(op.params["profile"]["type"] == "polygon" and float(op.params.get("draft_angle", 0.0)) < 0 for op in rib_exts)
    assert sum(1 for op in rib_plan.ops if op.op == "round") == 3

    # Rib violations: >0.7T, H>3T, draft<0.5deg, tip<0.4mm
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "macro:rib_network", "wall_t_mm": 1.4, "rib_t_mm": 1.2, "height_mm": 3.0}], part_profile="raw")
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "macro:rib_network", "wall_t_mm": 1.4, "rib_t_mm": 0.75, "height_mm": 5.0}], part_profile="raw")
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "macro:rib_network", "wall_t_mm": 1.4, "rib_t_mm": 0.75, "height_mm": 2.0, "draft_deg": 0.2}], part_profile="raw")
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "macro:rib_network", "wall_t_mm": 1.4, "rib_t_mm": 0.60, "height_mm": 4.0, "draft_deg": 2.0}], part_profile="raw")


def test_plastic_macro_pin_hole_pair_and_mating_half_with_skeleton() -> None:
    skel = SkeletonDocument(
        mating_pairs={
            "pin_fl": MatingPairSpec(
                pair_id="pin_fl",
                fit_category=FitCategory.PRESS_FIT_PIN,
                male_part="shell_l",
                female_part="shell_r",
                nominal_diameter_mm=2.0,
                center_xyz_mm=(8.0, 12.0, 0.0),
                verified=True,
            )
        }
    )

    # Left half (male with 3 crush ribs derived from skeleton.mating_pairs)
    male_plan = compile_model_plan(
        [{"op": "macro:mating_half", "label": "pin_fl_m", "pair_id": "pin_fl", "side": "male"}],
        part_profile="raw",
        skeleton=skel,
    )
    assert len(male_plan.ops) == 1
    assert male_plan.ops[0].params["profile"]["type"] == "polygon"
    pts = male_plan.ops[0].params["profile"]["points"]
    # Verify centered at skeleton (8.0, 12.0)
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    assert cx == pytest.approx(8.0, abs=0.05)
    assert cy == pytest.approx(12.0, abs=0.05)

    # Right half (female socket with blind-hole axial bottom gap)
    fem_plan = compile_model_plan(
        [{"op": "macro:mating_half", "label": "pin_fl_f", "pair_id": "pin_fl", "side": "female"}],
        part_profile="raw",
        skeleton=skel,
    )
    assert [op.label for op in fem_plan.ops] == ["pin_fl_f_socket_cyl", "pin_fl_f_socket_hole", "pin_fl_f_socket_c"]

    # Press-fit pin with crush_ribs=0 is HARD BLOCKED (no full-perimeter dead interference)
    with pytest.raises(CreoV2Error) as e_crush:
        compile_model_plan(
            [{"op": "macro:pin_hole_pair", "fit": "press_fit_pin", "crush_ribs": 0}],
            part_profile="raw",
        )
    assert e_crush.value.error.code == ErrorCode.VALIDATION_ERROR

    # Missing pair_id in skeleton fails cleanly
    with pytest.raises(CreoV2Error):
        compile_model_plan(
            [{"op": "macro:mating_half", "pair_id": "unknown_pair", "side": "male"}],
            part_profile="raw",
            skeleton=skel,
        )

    # Regression (#56 Bug 4): signed radial_clearance_mm monotonically scales crush-rib pin (-0.02 -> +0.02 shrinks pin)
    tight_ops = compile_model_plan(
        [{"op": "macro:pin_hole_pair", "fit": "press_fit_pin", "side": "male", "nominal_dia_mm": 2.0, "radial_clearance_mm": -0.02, "crush_ribs": 3}],
        part_profile="raw",
    ).ops
    loose_ops = compile_model_plan(
        [{"op": "macro:pin_hole_pair", "fit": "press_fit_pin", "side": "male", "nominal_dia_mm": 2.0, "radial_clearance_mm": 0.02, "crush_ribs": 3}],
        part_profile="raw",
    ).ops
    max_r_tight = max((p[0] ** 2 + p[1] ** 2) ** 0.5 for p in tight_ops[0].params["profile"]["points"])
    max_r_loose = max((p[0] ** 2 + p[1] ** 2) ** 0.5 for p in loose_ops[0].params["profile"]["points"])
    assert max_r_tight == pytest.approx(1.02, abs=1e-3)
    assert max_r_loose == pytest.approx(0.98, abs=1e-3)
    assert max_r_loose < max_r_tight


def test_model_tx_mirror_part_split_bodies_and_set_accuracy(tmp_path: Path) -> None:
    engine = FakeCreoEngine()
    store = LocalWorkspaceStore(tmp_path)
    jobs = JobManager()
    tx = ModelTxService(engine, store, jobs)

    # Create left shell with set_accuracy(0.001) + dual-route shell + lowered boss
    create_res = tx.execute_model_tx(
        target="parts/shell_l.prt",
        create=True,
        ops=[
            {"op": "set_accuracy", "accuracy_mm": 0.001},
            {"op": "extrude", "label": "body_main", "depth_mm": 14.0},
            {"op": "draft", "label": "outer_draft", "angle_deg": 1.5},
            {"op": "round", "label": "outer_fillet", "radius_mm": 2.0},
            {"op": "shell", "label": "open_shell", "thickness_mm": 1.4, "open_faces": [{"select": "face", "where": {"feature": "@body_main", "role": "bottom"}}]},
            {"op": "macro:boss", "label": "boss_1", "screw_size": "M2.0", "wall_t_mm": 1.4},
        ],
    )
    assert create_res["ok"] is True
    assert create_res["model"]["revision"] == 1

    # Mirror left shell -> right shell (produced_models auto-indexed at revision 1!)
    mir_res = tx.execute_model_tx(
        target="parts/shell_l.prt",
        create=False,
        expected_revision=1,
        part_profile="raw",
        ops=[{"op": "mirror_part", "output_path": "parts/shell_r.prt", "mirror_plane": "RIGHT", "mode": "shell_pair_mirror"}],
    )
    assert mir_res["ok"] is True
    assert mir_res["strategy_used"] == "flex_mirror_solidify"
    assert len(mir_res["produced_models"]) == 1
    assert mir_res["produced_models"][0]["model"]["ref"] == "parts/shell_r.prt"
    assert mir_res["produced_models"][0]["model"]["revision"] == 1

    # Immediately edit the mirrored right shell at expected_revision=1 (no manual sync needed!)
    edit_r = tx.execute_model_tx(
        target="parts/shell_r.prt",
        create=False,
        expected_revision=1,
        part_profile="raw",
        ops=[{"op": "macro:rib_network", "wall_t_mm": 1.4, "count": 2}],
    )
    assert edit_r["model"]["revision"] == 2

    # Multi-body split_bodies (4 bodies stays <= 1,536B compact envelope & normalizes absolute .prt.1 ref)
    import json

    abs_mir_res = tx.execute_model_tx(
        target="parts/shell_l.prt",
        create=False,
        expected_revision=2,
        part_profile="raw",
        ops=[{"op": "mirror_part", "output_path": str(tmp_path / "qa2_shell_r.prt.1"), "mirror_plane": "RIGHT"}],
    )
    assert abs_mir_res["produced_models"][0]["model"]["ref"] == "qa2_shell_r.prt"
    assert store.get_model_entry(ModelRef.parse("qa2_shell_r.prt")).revision == 1
    # Source model keeps its own state_hash so editing source next never triggers BASELINE_DRIFT
    edit_src_after_mir = tx.execute_model_tx(
        target="parts/shell_l.prt",
        create=False,
        expected_revision=3,
        part_profile="raw",
        ops=[{"op": "set_accuracy", "accuracy_mm": 0.001}],
    )
    assert edit_src_after_mir["model"]["revision"] == 4

    split_res = tx.execute_model_tx(
        target="parts/shell_l.prt",
        create=False,
        expected_revision=4,
        part_profile="raw",
        ops=[
            {
                "op": "split_bodies",
                "output_dir": "parts/split",
                "mode": "independent",
                "bodies": [{"body_id": i, "name": f"b_{i}"} for i in range(1, 5)],
                "assemble_into": "asm/split_main.asm",
            }
        ],
    )
    assert len(split_res["produced_models"]) == 4
    assert len(json.dumps(split_res, ensure_ascii=False, separators=(",", ":")).encode("utf-8")) <= 1536
    assert split_res["assembly"]["ref"] == "asm/split_main.asm"

    # Invalid accuracy / missing output_path / bad mode rejected offline
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "set_accuracy", "accuracy_mm": 5.0}], part_profile="raw")
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "mirror_part"}], part_profile="raw")
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "split_bodies", "output_dir": "x", "mode": "bad"}], part_profile="raw")


def test_assemble_service_three_tier_interference_and_mating_pairs(tmp_path: Path) -> None:
    engine = FakeCreoEngine()
    store = LocalWorkspaceStore(tmp_path)
    jobs = JobManager()
    asm = AssembleService(engine, store, jobs)

    store.save_skeleton(
        SkeletonDocument(
            mating_pairs={
                "pin_fl": MatingPairSpec(
                    pair_id="pin_fl", fit_category=FitCategory.PRESS_FIT_PIN,
                    male_part="shell_l", female_part="shell_r",
                    nominal_diameter_mm=2.0, center_xyz_mm=(8.0, 12.0, 0.0), verified=True,
                ),
                "arm_hinge": MatingPairSpec(
                    pair_id="arm_hinge", fit_category=FitCategory.MOVING_JOINT,
                    male_part="arm_l", female_part="shell_l",
                    nominal_diameter_mm=2.5, center_xyz_mm=(0.0, 0.0, 5.0), verified=True,
                ),
            }
        )
    )

    # Case 1: Coaxial match + allowlisted crush-rib interference (0.0798 mm3 <= 0.15 mm3) -> PASS_WITH_INTENT + mating PASS
    engine.assemble_components = [
        AssembledComponent(instance_name="shell_l", model_name="shell_l", comp_id_path=[1], depth=1, transform_4x4=_identity_mat()),
        AssembledComponent(instance_name="shell_r", model_name="shell_r", comp_id_path=[2], depth=1, transform_4x4=_identity_mat(0.002, 0.0, 0.0)),
        AssembledComponent(instance_name="arm_l", model_name="arm_l", comp_id_path=[3, 1], depth=2, transform_4x4=_identity_mat()),
    ]
    engine.assemble_interferences = [
        InterferenceItem(part_1="shell_l", part_2="shell_r", volume_mm3=0.0798, status="PASS_WITH_INTENT")
    ]
    engine.assemble_clearances = [
        ClearanceItem(part_1="arm_l", part_2="shell_l", clearance_mm=0.10)
    ]

    actions = [
        {"action": "place", "component": "parts/shell_l.prt", "constraints": [{"type": "default"}]},
        {"action": "place", "component": "parts/shell_r.prt", "constraints": [{"type": "csys"}]},
        {"action": "place", "component": "parts/arm_l.prt", "constraints": [{"type": "mate"}]},
    ]
    allowlist = [{"pair": ["shell_l", "shell_r"], "max_volume_mm3": 0.15, "reason": "crush_rib_pin"}]
    r1 = asm.execute_assemble(
        target="asm/tank_main.asm",
        create=True,
        actions=actions,
        interference_allowlist=allowlist,
        verify_mating_pairs=["*"],
        idempotency_key="asm-1",
    )
    assert r1["ok"] is True
    assert r1["interference"]["verdict"] == "PASS_WITH_INTENT"
    assert r1["interference"]["intent"] == 1
    assert r1["mating_pairs"]["verdict"] == "PASS"
    assert r1["min_clearance_mm"] == pytest.approx(0.10)

    # Exact idempotency hit returns cached receipt without extra engine call
    prev_calls = engine.exec_calls
    assert asm.execute_assemble(
        target="asm/tank_main.asm", create=True, actions=actions,
        interference_allowlist=allowlist, verify_mating_pairs=["*"], idempotency_key="asm-1",
    ) == r1
    assert engine.exec_calls == prev_calls

    # Case 2: Excessive interference (>0.15mm3) + coaxial drift (0.05mm) + tight moving joint (0.04mm) -> FAIL
    engine.assemble_components = [
        AssembledComponent(instance_name="shell_l", model_name="shell_l", comp_id_path=[1], transform_4x4=_identity_mat()),
        AssembledComponent(instance_name="shell_r", model_name="shell_r", comp_id_path=[2], transform_4x4=_identity_mat(0.05, 0.0, 0.0)),
        AssembledComponent(instance_name="arm_l", model_name="arm_l", comp_id_path=[3], transform_4x4=_identity_mat()),
    ]
    engine.assemble_interferences = [
        InterferenceItem(part_1="shell_l", part_2="shell_r", volume_mm3=0.32, status="FAIL")
    ]
    engine.assemble_clearances = [
        ClearanceItem(part_1="arm_l", part_2="shell_l", clearance_mm=0.04)
    ]
    r2 = asm.execute_assemble(
        target="asm/tank_main.asm",
        create=False,
        expected_revision=1,
        actions=[{"action": "place", "component": "parts/arm_l.prt", "constraints": [{"type": "align"}]}],
        interference_allowlist=allowlist,
        verify_mating_pairs=["pin_fl", "arm_hinge", "nonexistent"],
    )
    assert r2["interference"]["verdict"] == "FAIL"
    assert r2["mating_pairs"]["verdict"] == "FAIL"
    issues = {c["pair_id"]: c.get("issue") for c in r2["mating_pairs"]["checks"]}
    assert issues["pin_fl"] == "coaxial_drift"
    assert issues["arm_hinge"] == "tight_moving_joint"
    assert issues["nonexistent"] == "pair_not_in_skeleton"

    # Rollback on native error & UNKNOWN_OUTCOME on daemon loss
    engine.fail_next_assemble = CreoV2Error(ErrorCode.REGEN_FAILED, "Constraint conflict", stage="v2_assemble")
    with pytest.raises(CreoV2Error) as e_rb:
        asm.execute_assemble(target="asm/tank_main.asm", create=False, expected_revision=2, actions=actions)
    assert e_rb.value.error.rollback is not None and e_rb.value.error.rollback.succeeded is True

    # kinematic_sweep now executes in Phase 3 (covered in detail in test_phase3_macros_kinematics_dfm.py)
    sweep_ok = asm.execute_assemble(
        target="asm/tank_main.asm", create=False, expected_revision=2,
        kinematic_sweep={"instance_name": "arm_l", "start": 0.0, "end": 180.0, "step": 15.0},
    )
    assert sweep_ok["kinematic_sweep"]["verdict"] == "PASS"

    # Invalid actions rejected offline
    with pytest.raises(CreoV2Error):
        asm.execute_assemble(target="asm/x.asm", create=True, actions=[])
    with pytest.raises(CreoV2Error):
        asm.execute_assemble(target="asm/x.asm", create=True, actions=[{"action": "place", "component": "a.prt", "constraints": [{"type": "bad"}]}])


def test_native_pipe_phase2_commands_mapping(tmp_path: Path) -> None:
    def mock_transport(pipe: str, payload: dict[str, object], conn_ms: int, io_s: float) -> dict[str, object]:
        cmd = str(payload.get("cmd"))
        if cmd == "v2_mirror_part":
            return {
                "ok": True,
                "data": {
                    "source_model": {"name": "l", "state_hash": "src_hash_preserved"},
                    "model": {"state_hash": "dst_hash_mirrored"},
                    "summary": {"solid": True, "volume_mm3": 3500.0, "bbox_mm": [26.8, 31.1, 14.0], "features": 3},
                    "produced_models": [{"ref": "parts/r.prt", "state_hash": "dst_hash_mirrored", "summary": {"solid": True, "volume_mm3": 3500.0, "bbox_mm": [26.8, 31.1, 14.0], "features": 3}}],
                    "strategy_used": "flex_mirror_solidify",
                    "verified": {"saved_reloaded": True, "assertions_passed": True},
                },
            }
        if cmd == "v2_split_bodies":
            return {
                "ok": True,
                "data": {
                    "source_model": {"state_hash": "sh1"},
                    "mode": "independent",
                    "produced_models": [{"ref": "parts/b1.prt", "state_hash": "bh1"}],
                    "verified": {"saved_reloaded": True, "assertions_passed": True},
                },
            }
        if cmd == "v2_assemble":
            return {
                "ok": True,
                "data": {
                    "model": {"state_hash": "ah1"},
                    "summary": {"solid": True, "volume_mm3": 7000.0, "bbox_mm": [50, 31, 28], "features": 2},
                    "changes": {"placed": ["l", "r"], "removed": []},
                    "components": [
                        {
                            "instance_name": "l",
                            "model_name": "shell_l",
                            "comp_id_path": [1],
                            "depth": 1,
                            "transform_4x4": _identity_mat(10.0, 20.0, 30.0),
                            "world_bbox_mm": {"min": [0.0, 0.0, 0.0], "max": [26.8, 31.1, 14.0]},
                        }
                    ],
                    "bom_summary": [{"model_name": "shell_l", "type": "part", "qty": 1}],
                    "interference": {"verdict": "PASS_WITH_INTENT", "total_pairs": 1, "allowed_pairs": 1, "items": [{"part_1": "shell_l", "part_2": "shell_r", "volume_mm3": 0.07, "status": "PASS_WITH_INTENT"}]},
                    "clearances": [{"part_1": "shell_l", "part_2": "shell_r", "clearance_mm": 0.08}],
                    "verified": {"saved_reloaded": True},
                },
            }
        return {"ok": True, "data": {}}

    cli = NativePipeCreoEngine(tmp_path, transport=mock_transport, auto_spawn=False)
    m = cli.mirror_part(ModelRef.parse("parts/l.prt"), output_path="parts/r.prt")
    assert m.model.state_hash == "src_hash_preserved"
    assert m.extra_meta["strategy_used"] == "flex_mirror_solidify" and len(m.produced_models) == 1
    s = cli.split_bodies(ModelRef.parse("parts/master.prt"), output_dir="parts/split", bodies=[{"body_id": 1, "name": "b1"}], assemble_into="asm/a.asm")
    assert len(s.produced_models) == 1
    a = cli.assemble(ModelRef.parse("asm/a.asm"), create=True, actions=[{"action": "place", "component": "parts/l.prt"}], interference_allowlist=[{"pair": ["shell_l", "shell_r"]}], work_dir=str(tmp_path))
    assert a.interference.verdict == "PASS_WITH_INTENT" and len(a.clearances) == 1
    assert isinstance(a.components[0].world_bbox_mm, dict)
