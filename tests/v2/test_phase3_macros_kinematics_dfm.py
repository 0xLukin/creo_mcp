"""Phase 3 tests: snap_fit & hinge_joint macros, replace_surface, Pin/Slider kinematic_sweep, and creo_dfm."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from creo_v2.adapters.native_pipe import NativePipeCreoEngine
from creo_v2.adapters.workspace import LocalWorkspaceStore
from creo_v2.application import AssembleService, DfmService, JobManager
from creo_v2.compiler import compile_model_plan
from creo_v2.domain import CreoV2Error, ErrorCode, ModelRef
from creo_v2.ports import DFM_FLAG_DRAFT_FAIL, DFM_FLAG_SOLID_CORE, DFM_FLAG_THIN_WALL
from tests.v2.fakes import FakeCreoEngine, FakeDfmHeatmapRenderer


def test_macro_snap_fit_lowering_and_strain_shutoff_guards() -> None:
    # Valid pass_through_hole snap-fit generates shutoff_* hole + cantilever beam + hook
    plan = compile_model_plan(
        [
            {
                "op": "macro:snap_fit",
                "label": "snap_l",
                "molding_strategy": "pass_through_hole",
                "wall_t_mm": 1.4,
                "beam_t_mm": 1.0,
                "beam_len_mm": 8.0,
                "engagement_mm": 0.6,
                "lead_angle_deg": 30.0,
                "shutoff_draft_deg": 5.0,
                "add_shutoff_draft": True,
            }
        ],
        part_profile="raw",
    )
    labels = [op.label for op in plan.ops]
    assert "shutoff_snap_l_hole" in labels
    assert "shutoff_snap_l_draft" in labels
    assert "snap_l_beam" in labels
    assert "snap_l_hook" in labels

    # Lifter strategy emits mold-cost warning without pass-through hole
    lifter_plan = compile_model_plan(
        [{"op": "macro:snap_fit", "label": "snap_r", "molding_strategy": "lifter", "beam_len_mm": 8.5, "engagement_mm": 0.6}],
        part_profile="raw",
    )
    assert any("斜顶" in w for w in lifter_plan.warnings)
    assert not any((op.label or "").startswith("shutoff_") for op in lifter_plan.ops)

    # ABS strain > 3.5% HARD BLOCKED (short thick beam: 1.5*1.2*0.8 / 4^2 = 9% > 3.5%)
    with pytest.raises(CreoV2Error) as e_strain:
        compile_model_plan(
            [{"op": "macro:snap_fit", "molding_strategy": "pass_through_hole", "beam_t_mm": 1.2, "beam_len_mm": 4.0, "engagement_mm": 0.8}],
            part_profile="raw",
        )
    assert e_strain.value.error.code == ErrorCode.VALIDATION_ERROR
    assert "3.5%" in e_strain.value.error.message

    # Shutoff draft < 3.0 deg HARD BLOCKED
    with pytest.raises(CreoV2Error) as e_shutoff:
        compile_model_plan(
            [{"op": "macro:snap_fit", "molding_strategy": "pass_through_hole", "shutoff_draft_deg": 1.5}],
            part_profile="raw",
        )
    assert e_shutoff.value.error.code == ErrorCode.VALIDATION_ERROR


def test_macro_hinge_joint_and_replace_surface() -> None:
    # Pin-knuckle with moving clearance & hard stop
    h_pin = compile_model_plan(
        [{"op": "macro:hinge_joint", "label": "arm_h", "joint_type": "pin_knuckle", "shaft_dia_mm": 2.5, "radial_gap_mm": 0.10, "axial_gap_mm": 0.12, "hard_stop_deg": [0, 180]}],
        part_profile="raw",
    )
    assert [op.label for op in h_pin.ops] == ["arm_h_shaft", "arm_h_knuckle", "arm_h_bore", "arm_h_hard_stop"]

    # C-clip snap hinge produces closed C-polygon
    h_clip = compile_model_plan(
        [{"op": "macro:hinge_joint", "label": "clip_h", "joint_type": "c_clip", "shaft_dia_mm": 2.5, "add_hard_stop": False}],
        part_profile="raw",
    )
    assert len(h_clip.ops) == 2 and h_clip.ops[0].params["profile"]["type"] == "polygon" and h_clip.ops[1].op == "round"

    # Tight moving clearance (<0.08mm) or tight axial gap (<0.10mm) blocked
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "macro:hinge_joint", "radial_gap_mm": 0.04}], part_profile="raw")
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "macro:hinge_joint", "axial_gap_mm": 0.05}], part_profile="raw")

    # replace_surface alias normalization + required-arg check
    rep = compile_model_plan(
        [
            {
                "op": "replace_surface",
                "label": "rep_top",
                "replace_face": {"select": "face", "where": {"role": "top"}},
                "with_quilt": {"select": "datum", "where": {"feature": "DTM_TOP"}},
            }
        ],
        part_profile="raw",
    )
    assert "target_face" in rep.ops[0].params and "replacement" in rep.ops[0].params
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "replace_surface", "replace_face": {"select": "face", "where": {"role": "top"}}}], part_profile="raw")


def test_assemble_pin_joint_snapshots_and_kinematic_sweep_collision(tmp_path: Path) -> None:
    engine = FakeCreoEngine()
    store = LocalWorkspaceStore(tmp_path)
    asm = AssembleService(engine, store, JobManager())

    # Place Pin joint + create snapshot
    r1 = asm.execute_assemble(
        target="asm/mech_arm.asm",
        create=True,
        actions=[
            {"action": "place", "component": "parts/base.prt", "constraints": [{"type": "default"}]},
            {
                "action": "place",
                "component": "parts/arm.prt",
                "instance_name": "arm_l",
                "joint": {"type": "pin", "min_limit": 0.0, "max_limit": 180.0, "initial_value": 0.0},
            },
            {"action": "snapshot", "op": "create", "name": "CAR_MODE"},
        ],
    )
    assert r1["ok"] is True and r1["snapshots"] == ["CAR_MODE"]

    # Stepwise sweep detects intentionally planted mid-travel collision at 90 deg
    engine.sweep_collision_at = 90.0
    r2 = asm.execute_assemble(
        target="asm/mech_arm.asm",
        create=False,
        expected_revision=1,
        kinematic_sweep={"instance_name": "arm_l", "start": 0.0, "end": 180.0, "step": 15.0},
    )
    assert r2["kinematic_sweep"]["verdict"] == "FAIL"
    assert r2["kinematic_sweep"]["first_collision_at"] == 90.0
    assert r2["kinematic_sweep"]["steps"] == 13
    assert len(json.dumps(r2, ensure_ascii=False, separators=(",", ":")).encode("utf-8")) <= 1536

    # Invalid joint limits & invalid sweep step rejected offline
    with pytest.raises(CreoV2Error):
        asm.execute_assemble(
            target="asm/bad.asm", create=True,
            actions=[{"action": "place", "component": "a.prt", "joint": {"type": "pin", "min_limit": 180.0, "max_limit": 0.0}}],
        )
    with pytest.raises(CreoV2Error):
        asm.execute_assemble(
            target="asm/mech_arm.asm", create=False, expected_revision=2,
            kinematic_sweep={"instance_name": "arm_l", "step": 0.0},
        )


def test_dfm_service_and_native_pipe_v2_dfm_audit(tmp_path: Path) -> None:
    engine = FakeCreoEngine()
    engine.force_dfm_fail = True
    store = LocalWorkspaceStore(tmp_path)
    dfm_ok = DfmService(engine, store, FakeDfmHeatmapRenderer())
    dfm_no_hm = DfmService(engine, store, None)

    out = dfm_ok.audit(
        target="parts/test_shell.prt",
        main_pull_dir=[0.0, 0.0, 1.0],
        slider_dirs=[[1.0, 0.0, 0.0]],
        surface_finish="texture_fine",
        nominal_wall_mm=1.4,
        shutoff_selectors=[{"select": "face", "where": {"feature": "shutoff_snap_l_hole", "role": "side"}}],
        render_heatmap=True,
    )
    assert out.payload["verdict"] == "FAIL"
    assert out.payload["defects_total"] == 4
    assert out.payload["min_draft_limit_deg"] == 1.5
    assert out.image_bytes is not None and len(out.image_bytes) < 150 * 1024
    assert len(json.dumps(out.payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")) <= 1536

    # Missing heatmap renderer -> CAPABILITY_UNAVAILABLE
    with pytest.raises(CreoV2Error) as e_hm:
        dfm_no_hm.audit(target="parts/test_shell.prt", main_pull_dir=[0, 0, 1], render_heatmap=True)
    assert e_hm.value.error.code == ErrorCode.CAPABILITY_UNAVAILABLE

    # Zero pull vector rejected
    with pytest.raises(CreoV2Error):
        dfm_ok.audit(target="parts/test_shell.prt", main_pull_dir=[0, 0, 0])

    # Regression (#71): 4 repeated shutoff_draft findings must NOT crowd out other categories, and JSON <= 1,536B
    from creo_v2.domain.dfm_rules import DfmFinding, DfmSeverity
    from creo_v2.ports import DfmHeatmapRequest, EngineDfmResult

    captured_hm_reqs: list[DfmHeatmapRequest] = []
    base_hm = FakeDfmHeatmapRenderer()

    class _SpyHeatmap(FakeDfmHeatmapRenderer):
        def render_heatmap(self, request: DfmHeatmapRequest):  # type: ignore[no-untyped-def]
            captured_hm_reqs.append(request)
            return base_hm.render_heatmap(request)

    class _FloodDfmEngine(FakeCreoEngine):
        def __init__(self) -> None:
            super().__init__()
            self.force_dfm_fail = True

        def dfm_audit(self, target: ModelRef, **kwargs):  # type: ignore[no-untyped-def]
            base = super().dfm_audit(target, **kwargs)
            flood = [
                DfmFinding(
                    category="shutoff_draft", severity=DfmSeverity.FAIL, message=f"Shutoff {i}",
                    measured_value=0.0, limit_value=3.0, anchor_point=(1.0 + i, 2.0, 3.0),
                    selector_hint={"select": "face", "where": {"feature": "shutoff_hole", "role": "side", "normal": [1.0, 0.0, 0.0], "point": [1.0 + i, 2.0, 3.0], "bbox": {"min": [0, 0, 0], "max": [9, 9, 9]}}},
                )
                for i in range(4)
            ] + base.findings
            return EngineDfmResult(
                model=base.model, verdict="FAIL", stats=base.stats,
                complexity=base.complexity, findings=flood,
                mesh_scalars=base.mesh_scalars, elapsed_ms=42,
            )

    flood_out = DfmService(_FloodDfmEngine(), store, _SpyHeatmap()).audit(
        target="parts/very_long_directory_name/qa3_buried_mines_shell_part.prt",
        main_pull_dir=[0, 0, 1],
        render_heatmap=True,
    )
    assert len(json.dumps(flood_out.payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")) <= 1536
    cats_out = {d["cat"] for d in flood_out.payload["defects"]}
    assert {"low_draft", "shutoff_draft", "thick_hotspot", "thin_steel", "thin_wall"}.issubset(cats_out)
    assert len({f.category for f in captured_hm_reqs[0].findings[:5]}) == 5

    # NativePipeCreoEngine v2_dfm_audit & v2_assemble(kinematic_sweep) wire mapping
    def mock_transport(pipe: str, payload: dict[str, object], conn_ms: int, io_s: float) -> dict[str, object]:
        cmd = str(payload.get("cmd"))
        if cmd == "v2_dfm_audit":
            return {
                "ok": True,
                "elapsed_ms": 58,
                "data": {
                    "model": {"name": "c_1", "state_hash": "sh_dfm"},
                    "verdict": "FAIL",
                    "stats": {"surfaces_checked": 12},
                    "mold_complexity_estimate": {"sliders_needed": 1, "dead_undercut_faces": 1, "thin_wall_zones": 1, "thick_hotspot_zones": 1, "thin_steel_zones": 1, "shutoff_violations": 1},
                    "defects": [{"id": "DFM-01", "category": "thin_wall", "severity": "error", "measured": 0.5, "threshold": 0.8, "point_mm": [1, 2, 3], "selector": {"select": "face", "where": {"role": "side"}}, "message": "Thin"}],
                    "mesh_scalars": {
                        "vertices": [[0, 0, 0], [1, 0, 0], [0, 1, 0]],
                        "triangles": [[0, 1, 2]],
                        "tri_draft_deg": [0.0],
                        "tri_thickness_mm": [-1.0],
                        "tri_steel_gap_mm": [99.0],
                        "tri_flags": [DFM_FLAG_DRAFT_FAIL | DFM_FLAG_THIN_WALL],
                    },
                },
            }
        return {
            "ok": True,
            "data": {
                "model": {"state_hash": "ah_sw"},
                "summary": {"solid": True, "volume_mm3": 5000.0, "bbox_mm": [20, 20, 20], "features": 2},
                "changes": {"placed": [], "removed": []},
                "components": [],
                "bom_summary": [],
                "interference": {"verdict": "PASS", "items": []},
                "clearances": [],
                "kinematic_sweep": {"instance_name": "arm_l", "joint_type": "pin", "unit": "deg", "steps_evaluated": 13, "verdict": "FAIL", "first_collision_value": 90.0, "first_collision_pair": ["arm_l", "base"], "first_collision_volume_mm3": 1.2, "restored_value": 0.0},
                "snapshots": ["CAR_MODE"],
                "verified": {"saved_reloaded": True},
            },
        }

    cli = NativePipeCreoEngine(tmp_path, transport=mock_transport, auto_spawn=False)
    dfm_res = cli.dfm_audit(ModelRef.parse("parts/c_1.prt"), main_pull_dir=(0, 0, 1), include_mesh_scalars=True)
    assert dfm_res.verdict == "FAIL" and dfm_res.complexity.sliders == 1 and dfm_res.elapsed_ms == 58
    assert dfm_res.mesh_scalars is not None
    # Verify canonical bitmask preserved + negative thickness auto-tagged SOLID_CORE
    assert dfm_res.mesh_scalars.tri_flags[0] == (DFM_FLAG_DRAFT_FAIL | DFM_FLAG_THIN_WALL | DFM_FLAG_SOLID_CORE)

    asm_res = cli.assemble(ModelRef.parse("asm/a.asm"), create=False, actions=[], kinematic_sweep={"instance_name": "arm_l", "start": 0, "end": 180, "step": 15})
    assert asm_res.kinematic_sweep is not None and asm_res.kinematic_sweep.first_collision_value == 90.0
    assert asm_res.snapshots == ["CAR_MODE"]
