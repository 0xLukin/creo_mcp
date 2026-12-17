"""Phase 2 & 3 (100x evolution) comprehensive offline unit tests (zero Creo, <2s)."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest
from PIL import Image, ImageDraw

from creo_v2.adapters.reverse_ext.visual_diff import compute_visual_diff
from creo_v2.compiler import (
    assess_seam_g1,
    assess_seam_g2,
    compare_surface_jets,
    compile_model_plan,
    offset_sketch_chain,
    plan_surgical_heal,
    preflight_loft_chains,
    weld_and_validate_sketch_entities,
)
from creo_v2.domain import (
    CreoV2Error,
    ErrorCode,
    ModularBomNode,
    SkeletonDagPlan,
    SkeletonEdge,
    ToleranceLink,
    TransformGraph,
    TransformJoint,
    TransformNode,
    TransformStageSpec,
    analyze_tolerance_stackup,
    check_en71_safety,
    check_shaft_shear_strength,
    check_snap_beam_strength,
    compute_3d_print_compensation,
    compute_all_print_compensations,
    estimate_mold_cost,
)

# ---------------------------------------------------------------------------
# 1. Revived golden preflight algorithms (sketch welding/offset & G1/G2 loft)
# ---------------------------------------------------------------------------


def test_sketch_preflight_micro_weld_self_intersection_and_arc_collapse_offset() -> None:
    """Micro-gap endpoints auto-weld; crossing lines are killed; concave arc offset collapses cleanly."""
    # Micro-gap 0.003mm (< 0.005mm weld threshold) should auto-weld to exact closure
    micro_gap_loop = [
        {"type": "line", "start": [0.0, 0.0], "end": [10.0, 0.0]},
        {"type": "line", "start": [10.003, 0.0], "end": [10.0, 8.0]},
        {"type": "line", "start": [10.0, 8.0], "end": [0.0, 8.0]},
        {"type": "line", "start": [0.0, 8.0], "end": [0.0, 0.002]},
    ]
    res = weld_and_validate_sketch_entities(micro_gap_loop, require_closed=True, auto_weld=True)
    assert res.ok is True
    assert res.welded_count >= 2
    assert res.max_welded_gap_mm == pytest.approx(0.003, abs=1e-4)
    assert res.entities[0]["end"] == res.entities[1]["start"]

    # Large open gap (0.4mm) must fail closure check
    big_gap = [
        {"type": "line", "start": [0.0, 0.0], "end": [10.0, 0.0]},
        {"type": "line", "start": [10.4, 0.0], "end": [10.4, 8.0]},
    ]
    res_open = weld_and_validate_sketch_entities(big_gap, require_closed=True, auto_weld=True)
    assert res_open.ok is False
    assert len(res_open.open_gaps) >= 1

    # Self-intersecting X-bowtie must be killed offline before Creo
    bowtie = [
        {"type": "line", "start": [0.0, 0.0], "end": [10.0, 10.0]},
        {"type": "line", "start": [10.0, 10.0], "end": [10.0, 0.0]},
        {"type": "line", "start": [10.0, 0.0], "end": [0.0, 10.0]},
        {"type": "line", "start": [0.0, 10.0], "end": [0.0, 0.0]},
    ]
    res_cross = weld_and_validate_sketch_entities(bowtie, require_closed=True)
    assert res_cross.ok is False
    assert len(res_cross.self_intersections) >= 1

    # Zero-length degenerate segment rejected
    degen = [{"type": "line", "start": [1.0, 1.0], "end": [1.0, 1.0]}]
    res_degen = weld_and_validate_sketch_entities(degen, require_closed=False)
    assert res_degen.ok is False
    assert len(res_degen.degenerate_entities) == 1

    # compile_model_plan automatically welds micro-gaps in sketch ops and rejects self-intersections
    compiled = compile_model_plan(
        [{"op": "sketch", "label": "sk1", "plane": "TOP", "entities": micro_gap_loop}],
        part_profile="raw",
    )
    assert compiled.ops[0].params["entities"][0]["end"] == compiled.ops[0].params["entities"][1]["start"]
    with pytest.raises(CreoV2Error) as exc_cross:
        compile_model_plan(
            [{"op": "sketch", "label": "bad_sk", "plane": "TOP", "entities": bowtie}],
            part_profile="raw",
        )
    assert exc_cross.value.error.code == ErrorCode.VALIDATION_ERROR

    # Concave arc collapse offset: R=1.0mm arc offset inward by 1.5mm collapses cleanly without negative radius
    filleted_corner = [
        {"type": "line", "start": [0.0, 0.0], "end": [9.0, 0.0]},
        {"type": "arc", "center": [9.0, 1.0], "radius": 1.0, "start_angle": -90.0, "end_angle": 0.0, "dir": 1},
        {"type": "line", "start": [10.0, 1.0], "end": [10.0, 10.0]},
    ]
    off_entities, off_meta = offset_sketch_chain(filleted_corner, distance_mm=1.5, side="left", cap_ends=True)
    assert len(off_entities) >= 2
    assert off_meta.get("collapsed_arcs")
    assert all(e["type"] != "arc" or float(e["radius"]) > 0.0 for e in off_entities)


def test_surface_preflight_g1_g2_and_loft_chain_checks() -> None:
    """G1/G2 seam curvature evaluation and loft section twist / guide deviation detection."""
    flat_jet = {
        "du": [1.0, 0.0, 0.0],
        "dv": [0.0, 1.0, 0.0],
        "duu": [0.0, 0.0, 0.0],
        "duv": [0.0, 0.0, 0.0],
        "dvv": [0.0, 0.0, 0.0],
    }
    curved_jet = {
        "du": [1.0, 0.0, 0.0],
        "dv": [0.0, 1.0, 0.0],
        "duu": [0.0, 0.0, 0.10],
        "duv": [0.0, 0.0, 0.0],
        "dvv": [0.0, 0.0, 0.0],
    }
    ang_same, jump_same = compare_surface_jets(flat_jet, flat_jet)
    assert ang_same == pytest.approx(0.0, abs=1e-6)
    assert jump_same == pytest.approx(0.0, abs=1e-6)

    ang_jump, curv_jump = compare_surface_jets(flat_jet, curved_jet)
    assert ang_jump == pytest.approx(0.0, abs=1e-6)
    assert curv_jump == pytest.approx(0.10, abs=1e-4)

    # Seam G1 + G2 pass when matched, fail when curvature jump exceeds tol
    good_stations = [
        {"t_self": i / 4.0, "point_self_mm": [float(i), 0.0, 0.0], "point_other_mm": [float(i), 0.001, 0.0], "jet_self": flat_jet, "jet_other": flat_jet}
        for i in range(5)
    ]
    bad_g2_stations = [
        {"t_self": i / 4.0, "point_self_mm": [float(i), 0.0, 0.0], "point_other_mm": [float(i), 0.001, 0.0], "jet_self": flat_jet, "jet_other": curved_jet}
        for i in range(5)
    ]
    g1_ok = assess_seam_g1({"max_gap_mm": 0.001, "max_normal_angle_deg": 0.1, "tolerance_mm": 0.02, "angle_tolerance_deg": 1.0, "samples_per_edge": 5})
    assert g1_ok.status == "passed"
    g2_ok = assess_seam_g2({"max_gap_mm": 0.001, "max_normal_angle_deg": 0.1, "tolerance_mm": 0.02, "angle_tolerance_deg": 1.0, "samples": good_stations}, curvature_tol_per_mm=0.02)
    assert g2_ok.status == "passed"
    g2_fail = assess_seam_g2({"max_gap_mm": 0.001, "max_normal_angle_deg": 0.1, "tolerance_mm": 0.02, "angle_tolerance_deg": 1.0, "samples": bad_g2_stations}, curvature_tol_per_mm=0.02)
    assert g2_fail.status == "failed"
    assert g2_fail.max_jump_per_mm is not None and g2_fail.max_jump_per_mm >= 0.09

    # Loft chain preflight: detect reversed winding (twist) & detached guide curve
    sec0 = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 0.0]]
    sec1_ok = [[0.0, 0.0, 10.0], [10.0, 0.0, 10.0], [10.0, 10.0, 10.0], [0.0, 10.0, 10.0], [0.0, 0.0, 10.0]]
    sec1_rev = list(reversed(sec1_ok))
    good_guide = [[0.0, 0.0, 0.0], [0.0, 0.0, 5.0], [0.0, 0.0, 10.0]]
    bad_guide = [[5.0, 5.0, 0.0], [5.0, 5.0, 10.0]]

    rep_ok = preflight_loft_chains([sec0, sec1_ok], guides=[good_guide], tol_mm=0.05)
    assert rep_ok.ok is True and rep_ok.all_closed is True and rep_ok.twist_detected is False

    rep_twist = preflight_loft_chains([sec0, sec1_rev], guides=[bad_guide], tol_mm=0.05)
    assert rep_twist.ok is False
    assert rep_twist.twist_detected is True
    assert 1 in rep_twist.reversed_section_indices
    assert len(rep_twist.guide_deviations_mm) >= 1


# ---------------------------------------------------------------------------
# 2. Seven new transforming-toy mechanism macros & safety guards
# ---------------------------------------------------------------------------


def test_seven_new_mechanism_macros_real_geometry_and_safety_guards() -> None:
    """All 7 new mechanism macros lower to real 3D geometry and enforce mold/strength redlines."""
    # 7. vent_array: rect + hex + radial + thin-steel web rejection
    p_vent = compile_model_plan(
        [
            {"op": "macro:vent_array", "label": "spk", "pattern": "hex", "shape": "slot", "rows": 2, "cols": 3, "slot_w_mm": 1.2, "slot_len_mm": 4.0, "pitch_mm": 2.4, "point": [0.0, 0.0, 1.4]},
            {"op": "macro:vent_array", "label": "rad", "pattern": "radial", "shape": "circle", "count": 6, "hole_dia_mm": 1.2, "ring_radius_mm": 4.0, "point": [12.0, 0.0, 1.4]},
        ],
        part_profile="raw",
    )
    assert len([o for o in p_vent.ops if o.op == "extrude_cut"]) == 6 + 7
    with pytest.raises(CreoV2Error):
        compile_model_plan(
            [{"op": "macro:vent_array", "label": "thin_web", "hole_dia_mm": 2.0, "pitch_mm": 2.4, "rows": 2, "cols": 2}],
            part_profile="raw",
        )

    # 8. clearance_pocket: bbox mode & collision_point mode emit rounded polygon cut
    p_clr = compile_model_plan(
        [
            {"op": "macro:clearance_pocket", "label": "clr1", "bbox_mm": {"min": [2.0, 4.0, 1.0], "max": [8.0, 10.0, 3.0]}, "clearance_margin_mm": 0.5, "fillet_mm": 0.5, "wall_t_mm": 2.0},
            {"op": "macro:clearance_pocket", "label": "clr2", "collision_point": [0.0, 0.0, 2.0], "size_mm": [5.0, 4.0], "depth_mm": 1.0},
        ],
        part_profile="raw",
    )
    assert len(p_clr.ops) == 2
    assert all(o.op == "extrude_cut" and o.params["profile"]["type"] == "polygon" and len(o.params["profile"]["points"]) >= 12 for o in p_clr.ops)

    # 9. panel_line: >=0.7T residual wall redline guard
    p_pl = compile_model_plan(
        [{"op": "macro:panel_line", "label": "armor", "wall_t_mm": 2.0, "groove_w_mm": 0.4, "groove_depth_mm": 0.4, "path": [[0.0, 0.0], [10.0, 0.0], [10.0, 6.0]], "point": [0.0, 0.0, 2.0]}],
        part_profile="raw",
    )
    assert len(p_pl.ops) == 2 and all(o.op == "extrude_cut" for o in p_pl.ops)
    with pytest.raises(CreoV2Error):
        compile_model_plan(
            [{"op": "macro:panel_line", "label": "too_deep", "wall_t_mm": 1.4, "groove_depth_mm": 0.6}],
            part_profile="raw",
        )

    # 10. gear: true involute spur gear polygon + D-flat anti-rotation bore
    p_gear = compile_model_plan(
        [{"op": "macro:gear", "label": "g1", "module_mm": 0.8, "teeth": 14, "face_width_mm": 4.0, "bore_dia_mm": 3.0, "d_flat_mm": 2.5}],
        part_profile="raw",
    )
    gear_body = next(o for o in p_gear.ops if o.op == "extrude")
    gear_bore = next(o for o in p_gear.ops if o.op == "extrude_cut")
    assert gear_body.params["profile"]["type"] == "polygon"
    assert len(gear_body.params["profile"]["points"]) >= 14 * 8
    assert gear_bore.params["profile"]["type"] == "polygon"  # D-flat polygon

    # 11. ratchet_joint: wheel + pawl + cantilever strain verification
    p_ratch = compile_model_plan(
        [{"op": "macro:ratchet_joint", "label": "rk1", "teeth": 12, "outer_dia_mm": 14.0, "width_mm": 3.5, "material": "POM"}],
        part_profile="raw",
    )
    assert any(o.op == "extrude" for o in p_ratch.ops)
    with pytest.raises(CreoV2Error):
        compile_model_plan(
            [{"op": "macro:ratchet_joint", "label": "rk_bad", "outer_dia_mm": 14.0, "pawl_beam_t_mm": 2.0, "pawl_beam_len_mm": 3.0, "tooth_depth_mm": 1.5, "material": "ABS"}],
            part_profile="raw",
        )

    # 12. dovetail_slider: dovetail & t_slot with physical end-stop
    p_dt = compile_model_plan(
        [
            {"op": "macro:dovetail_slider", "label": "dt", "profile_type": "dovetail", "side": "both", "length_mm": 16.0, "width_mm": 5.0, "depth_mm": 2.5},
            {"op": "macro:dovetail_slider", "label": "ts", "profile_type": "t_slot", "side": "male", "length_mm": 12.0, "width_mm": 5.0, "depth_mm": 2.5},
        ],
        part_profile="raw",
    )
    assert any("female_slot" in (o.label or "") for o in p_dt.ops)
    assert any("end_stop" in (o.label or "") for o in p_dt.ops)

    # 13. magnet_pocket: magnet_disc + hex_nut + bottom wall redline guard
    p_mag = compile_model_plan(
        [
            {"op": "macro:magnet_pocket", "label": "m1", "insert_type": "magnet_disc", "diameter_mm": 4.0, "depth_mm": 1.5, "wall_t_mm": 2.4},
            {"op": "macro:magnet_pocket", "label": "n1", "insert_type": "hex_nut", "across_flats_mm": 4.0, "depth_mm": 1.5, "wall_t_mm": 2.4},
        ],
        part_profile="raw",
    )
    assert p_mag.ops[0].params["profile"]["type"] == "circle"
    assert p_mag.ops[1].params["profile"]["type"] == "polygon" and len(p_mag.ops[1].params["profile"]["points"]) == 6
    with pytest.raises(CreoV2Error):
        compile_model_plan(
            [{"op": "macro:magnet_pocket", "label": "m_thru", "depth_mm": 2.1, "wall_t_mm": 2.4, "min_bottom_wall_mm": 0.6}],
            part_profile="raw",
        )


# ---------------------------------------------------------------------------
# 3. Surgical self-healing compiler (5 strategies + no false-heal on opaque REGEN)
# ---------------------------------------------------------------------------


def test_surgical_healing_compiler_five_strategies_and_safety_bounds() -> None:
    """Verify all 5 healing strategies produce valid convergent op patches and respect max_attempts."""
    # Strategy 1: ROUND_RADIUS_TOO_LARGE -> bisect downgrade x0.65 -> x0.40
    ops_r = [
        {"op": "extrude", "label": "blk", "plane": "TOP", "profile": {"type": "rect", "w": 10.0, "h": 10.0}, "depth_mm": 5.0},
        {"op": "round", "label": "fillet_1", "radius_mm": 4.0, "edges": [{"select": "edge", "where": {"feature": "blk"}}]},
    ]
    h1 = plan_surgical_heal(ops_r, {"error_category": "ROUND_RADIUS_TOO_LARGE", "failed_op_index": 1}, attempt=1)
    assert h1.can_retry is True and h1.strategy_name == "round_bisect_downgrade"
    assert h1.patched_ops[1]["radius_mm"] == pytest.approx(2.6, abs=1e-3)
    h2 = plan_surgical_heal(h1.patched_ops, {"error_category": "ROUND_RADIUS_TOO_LARGE", "failed_op_index": 1}, attempt=2)
    assert h2.can_retry is True and h2.patched_ops[1]["radius_mm"] < h1.patched_ops[1]["radius_mm"]

    # Strategy 2: SHELL_SHARP_CORNER -> tighten thickness then degrade to surface_offset + surface_thicken
    ops_s = [
        {"op": "extrude", "label": "body", "plane": "TOP", "profile": {"type": "rect", "w": 20.0, "h": 20.0}, "depth_mm": 10.0},
        {"op": "shell", "label": "sh1", "thickness_mm": 2.0, "open_faces": [{"select": "face", "where": {"role": "bottom"}}]},
    ]
    hs1 = plan_surgical_heal(ops_s, {"error_category": "SHELL_SHARP_CORNER", "failed_op_index": 1}, attempt=1)
    assert hs1.can_retry is True
    hs2 = plan_surgical_heal(ops_s, {"error_category": "SHELL_SHARP_CORNER", "failed_op_index": 1}, attempt=2)
    assert hs2.can_retry is True and hs2.strategy_name == "shell_to_surface_offset"
    assert any(o["op"] == "surface_offset" for o in hs2.patched_ops)
    assert any(o["op"] == "surface_thicken" for o in hs2.patched_ops)

    # Strategy 3: SKETCH_CONSTRAINT -> micro-weld & raise geometry_tolerance_mm
    ops_sk = [
        {
            "op": "sketch",
            "label": "sk_gap",
            "plane": "TOP",
            "entities": [
                {"type": "line", "start": [0.0, 0.0], "end": [10.0, 0.0]},
                {"type": "line", "start": [10.008, 0.0], "end": [10.0, 10.0]},
                {"type": "line", "start": [10.0, 10.0], "end": [0.0, 10.0]},
                {"type": "line", "start": [0.0, 10.0], "end": [0.0, 0.0]},
            ],
        }
    ]
    hsk = plan_surgical_heal(ops_sk, {"error_category": "SKETCH_CONSTRAINT", "failed_op_index": 0}, attempt=1)
    assert hsk.can_retry is True and hsk.strategy_name == "sketch_weld_and_tol"
    assert float(hsk.patched_ops[0].get("geometry_tolerance_mm", 0.0)) >= 0.002

    # Strategy 4: MISSING_REFERENCE / SELECTOR_NOT_FOUND -> relax tol & cardinality='many'
    ops_sel = [
        {"op": "chamfer", "label": "ch1", "distance_mm": 0.3, "edges": [{"select": "edge", "where": {"tol_mm": 0.05}, "cardinality": "one"}]},
    ]
    hsel = plan_surgical_heal(ops_sel, {"error_category": "MISSING_REFERENCE", "failed_op_index": 0}, attempt=1)
    assert hsel.can_retry is True and hsel.strategy_name == "selector_relax_and_many"
    assert hsel.patched_ops[0]["edges"][0]["cardinality"] == "many"
    assert hsel.patched_ops[0]["edges"][0]["where"]["tol_mm"] > 0.05

    # Strategy 5: DRAFT_FAILED -> step down angle or split_by='neutral'
    ops_d = [{"op": "draft", "label": "dr1", "angle_deg": 3.0, "faces": [{"select": "face", "where": {"role": "side"}}]}]
    hd1 = plan_surgical_heal(ops_d, {"error_category": "DRAFT_FAILED", "failed_op_index": 0}, attempt=1)
    assert hd1.can_retry is True and hd1.strategy_name == "draft_downgrade_or_split"
    assert hd1.patched_ops[0]["angle_deg"] < 3.0
    hd2 = plan_surgical_heal(ops_d, {"error_category": "DRAFT_FAILED", "failed_op_index": 0}, attempt=2)
    assert hd2.can_retry is True and hd2.patched_ops[0].get("split_by") == "neutral"

    # Unanchored generic REGEN_FAILED or exceeded max_attempts must NOT blindly retry
    h_no = plan_surgical_heal(ops_r, {"code": "REGEN_FAILED", "message": "unknown kernel fault"}, attempt=1)
    assert h_no.can_retry is False
    h_cap = plan_surgical_heal(ops_r, {"error_category": "ROUND_RADIUS_TOO_LARGE", "failed_op_index": 1}, attempt=4, max_attempts=3)
    assert h_cap.can_retry is False


# ---------------------------------------------------------------------------
# 4. 3D Tolerance Stackup, Strength, EN71 Safety, Mold Cost, 3D Print Comp
# ---------------------------------------------------------------------------


def test_3d_tolerance_stackup_reproducible_mc_and_safe_steel() -> None:
    """Worst-Case, RSS, and 10,000-sample Monte-Carlo stackup are mathematically consistent and reproducible."""
    links = [
        ToleranceLink(name="housing_bore", nominal_mm=10.20, tol_plus_mm=0.05, tol_minus_mm=0.05, sign=1, direction=(1.0, 0.0, 0.0)),
        ToleranceLink(name="shaft_od", nominal_mm=10.00, tol_plus_mm=0.04, tol_minus_mm=0.04, sign=-1, direction=(1.0, 0.0, 0.0)),
        ToleranceLink(name="angled_rib", nominal_mm=0.00, tol_plus_mm=0.03, tol_minus_mm=0.03, sign=1, direction=(0.6, 0.8, 0.0)),
    ]
    r1 = analyze_tolerance_stackup(links, target_min_mm=0.05, target_max_mm=0.35, mc_samples=10_000, seed=42)
    r2 = analyze_tolerance_stackup(links, target_min_mm=0.05, target_max_mm=0.35, mc_samples=10_000, seed=42)
    assert r1 == r2  # 100% deterministic with fixed seed
    assert r1.nominal_gap_mm == pytest.approx(0.20, abs=1e-4)
    assert r1.wc_pass is True and r1.rss_pass is True and r1.mc_pass is True
    assert r1.mc_yield_pct >= 99.5
    assert r1.mc_ppk >= 1.33
    assert r1.contributions[0]["name"] == "housing_bore"
    assert sum(c["variance_pct"] for c in r1.contributions) == pytest.approx(100.0, abs=0.5)

    # Tight failing target triggers safe-steel recommendation
    r_fail = analyze_tolerance_stackup(links, target_min_mm=0.19, target_max_mm=0.21, mc_samples=2_000, seed=7)
    assert r_fail.wc_pass is False and r_fail.mc_pass is False
    assert len(r_fail.safe_steel_recommendations) >= 1


def test_strength_en71_mold_cost_and_3d_print_compensation() -> None:
    """Verify cantilever/shaft strength, EN71-1 safety blocks, mold cost & 3D print compensations."""
    s_ok = check_snap_beam_strength(1.0, 8.0, 0.6, material="ABS", tapered=True)
    assert s_ok.passed is True and s_ok.safety_factor >= 1.0
    s_bad = check_snap_beam_strength(1.6, 4.0, 1.2, material="ABS", tapered=False)
    assert s_bad.passed is False and bool(s_bad.recommendation)

    sh_ok = check_shaft_shear_strength(3.0, applied_force_n=15.0, material="POM", double_shear=True)
    assert sh_ok.passed is True
    sh_bad = check_shaft_shear_strength(1.0, applied_force_n=25.0, material="ABS", double_shear=False)
    assert sh_bad.passed is False

    # EN71-1: 3+ small part cylinder + 5~12mm finger pinch gap must FAIL
    en_bad = check_en71_safety(
        age_grade="3+",
        part_bboxes_mm=[{"part_id": "tiny_missile", "size_mm": [10.0, 12.0, 28.0], "detachable": True}],
        moving_gaps_mm=[{"name": "shoulder_hinge", "gap_mm": 7.5}],
        min_external_fillet_mm=0.1,
    )
    assert en_bad.passed is False
    assert len(en_bad.small_part_violations) == 1
    assert len(en_bad.pinch_gap_violations) == 1
    assert len(en_bad.sharp_edge_warnings) >= 1

    en_ok = check_en71_safety(
        age_grade="6+",
        part_bboxes_mm=[{"part_id": "torso_shell", "size_mm": [60.0, 45.0, 35.0]}],
        moving_gaps_mm=[{"name": "knee_hinge", "gap_mm": 1.2}],
        min_external_fillet_mm=0.5,
    )
    assert en_ok.passed is True

    # Mold cost estimator
    cost = estimate_mold_cost(unique_parts=24, total_volume_cm3=180.0, material="ABS", total_sliders=4, total_lifters=2, annual_volume=20_000)
    assert cost.mold_sets_recommended >= 1
    assert cost.est_tooling_cost_cny > 0 and cost.est_unit_total_cny > 0

    # 3D print compensation for SLA / SLS / FDM
    sla = compute_3d_print_compensation("SLA", nominal_wall_mm=1.4, feature_diameters_mm=[2.0, 4.0])
    assert sla.process == "SLA" and sla.hole_diameter_offset_mm > 0 and sla.source_cad_untouched is True
    all_guides = compute_all_print_compensations(1.4)
    assert set(all_guides.keys()) == {"SLA", "SLS", "FDM"}


# ---------------------------------------------------------------------------
# 5. Modular BOM, Multi-Form TransformGraph & Strict Top-Down Skeleton DAG
# ---------------------------------------------------------------------------


def test_modular_bom_transform_graph_and_strict_top_down_dag() -> None:
    """Modular BOM, multi-form TransformGraph, and Top-Down DAG reject cycles, over-constraints & sibling refs."""
    bom = ModularBomNode(
        node_id="L0_TANK",
        name="MechaTank",
        level="L0_MASTER",
        children=[
            ModularBomNode(
                node_id="L1_TORSO",
                name="Torso",
                level="L1_MODULE",
                parent_id="L0_TANK",
                children=[
                    ModularBomNode(node_id="L2_CHEST_F", name="Chest Front", level="L2_PART", parent_id="L1_TORSO", quantity=1),
                    ModularBomNode(node_id="L2_ARM_L", name="Arm Left", level="L2_PART", parent_id="L1_TORSO", quantity=2),
                    ModularBomNode(node_id="L2_PIN_M2", name="Pin M2", level="L2_PART", parent_id="L1_TORSO", quantity=6, reused_standard="DIN7_2x10"),
                ],
            )
        ],
    )
    assert bom.total_part_instances() == 9
    assert bom.unique_mold_parts() == 2

    graph = TransformGraph(
        forms=["tank", "robot"],
        nodes=[
            TransformNode(node_id="core", name="Core", module_id="L1_TORSO", fixed_base=True),
            TransformNode(node_id="arm_l", name="Arm L", module_id="L1_TORSO"),
        ],
        joints=[
            TransformJoint(
                joint_id="j_sh_l",
                parent_node="core",
                child_node="arm_l",
                dof_type="pin",
                min_limit=0.0,
                max_limit=180.0,
                form_targets={"tank": 0.0, "robot": 90.0},
            )
        ],
        stages=[TransformStageSpec(stage_name="unfold_arms", joint_moves=[{"joint_id": "j_sh_l", "to": 90.0}])],
    )
    assert len(graph.joints) == 1
    # Over-constrained multi-parent node rejected
    with pytest.raises(CreoV2Error):
        TransformGraph(
            forms=["tank", "robot"],
            nodes=[
                TransformNode(node_id="a", name="A", module_id="m"),
                TransformNode(node_id="b", name="B", module_id="m"),
                TransformNode(node_id="c", name="C", module_id="m"),
            ],
            joints=[
                TransformJoint(joint_id="j1", parent_node="a", child_node="c"),
                TransformJoint(joint_id="j2", parent_node="b", child_node="c"),
            ],
        )

    # Strict L0 -> L1 -> L2 Skeleton DAG
    dag = SkeletonDagPlan(
        master_skeleton_id="L0_MASTER_SKEL",
        node_levels={"L0_MASTER_SKEL": "L0", "L1_TORSO_SKEL": "L1", "L2_CHEST_F": "L2", "L2_CHEST_B": "L2"},
        edges=[
            SkeletonEdge(source_id="L0_MASTER_SKEL", target_id="L1_TORSO_SKEL", published_refs=["PUB_MAIN"]),
            SkeletonEdge(source_id="L1_TORSO_SKEL", target_id="L2_CHEST_F", published_refs=["PUB_TORSO"]),
            SkeletonEdge(source_id="L1_TORSO_SKEL", target_id="L2_CHEST_B", published_refs=["PUB_TORSO"]),
        ],
    )
    order = dag.topological_order()
    assert order[0] == "L0_MASTER_SKEL" and order.index("L1_TORSO_SKEL") < order.index("L2_CHEST_F")

    # Sibling L2 -> L2 cross-reference MUST be hard-blocked!
    with pytest.raises(CreoV2Error):
        SkeletonDagPlan(
            master_skeleton_id="L0_MASTER_SKEL",
            node_levels={"L0_MASTER_SKEL": "L0", "L2_A": "L2", "L2_B": "L2"},
            edges=[SkeletonEdge(source_id="L2_A", target_id="L2_B", published_refs=["BAD"])],
        )


# ---------------------------------------------------------------------------
# 6. Pure-CPU quantitative visual diff (IoU, Chamfer, overlay JPEG < 150KB)
# ---------------------------------------------------------------------------


def test_visual_diff_quantitative_iou_chamfer_and_overlay(tmp_path: Path) -> None:
    """compute_visual_diff measures high IoU for matched silhouettes and catches major drift."""
    ref_p = tmp_path / "ref.png"
    good_p = tmp_path / "good.png"
    bad_p = tmp_path / "bad.png"
    ov_good = tmp_path / "overlay_good.jpg"
    ov_bad = tmp_path / "overlay_bad.jpg"

    def _draw_box(path: Path, box: tuple[int, int, int, int], color: tuple[int, int, int]) -> None:
        img = Image.new("RGB", (240, 180), (245, 245, 245))
        draw = ImageDraw.Draw(img)
        draw.rectangle(box, fill=color)
        img.save(path)

    _draw_box(ref_p, (50, 40, 190, 140), (40, 80, 160))
    _draw_box(good_p, (53, 42, 193, 142), (60, 100, 180))  # Slight shift only -> auto-registered MATCH
    _draw_box(bad_p, (90, 20, 140, 165), (160, 60, 60))    # Completely wrong aspect ratio -> MAJOR_DRIFT

    res_good = compute_visual_diff(ref_p, good_p, out_overlay_path=ov_good)
    assert res_good.verdict == "MATCH"
    assert res_good.iou >= 0.90
    assert res_good.chamfer_norm_pct <= 2.5
    assert ov_good.is_file() and 0 < res_good.overlay_size_bytes <= 150 * 1024

    res_bad = compute_visual_diff(ref_p, bad_p, out_overlay_path=ov_bad)
    assert res_bad.verdict in ("MINOR_DRIFT", "MAJOR_DRIFT")
    assert res_bad.aspect_ratio_diff_pct > 40.0
    assert len(res_bad.suggestions) >= 1
    assert ov_bad.is_file() and 0 < res_bad.overlay_size_bytes <= 150 * 1024


# ---------------------------------------------------------------------------
# 7. Application-layer orchestration (auto_heal, skeleton/seq, DFM opt, compare/exploded, 8-in-1)
# ---------------------------------------------------------------------------


def test_model_tx_surgical_auto_heal_converges_and_respects_toggle(tmp_path: Path) -> None:
    """ModelTxService(auto_heal=True) diagnoses ROUND_RADIUS_TOO_LARGE, bisects radius, and succeeds."""
    from creo_v2.adapters.workspace import LocalWorkspaceStore
    from creo_v2.mcp import build_container
    from tests.v2.fakes import FakeCreoEngine, FakeDfmHeatmapRenderer, FakeReverseEngine

    engine = FakeCreoEngine()
    store = LocalWorkspaceStore(tmp_path)
    app = build_container(
        tmp_path,
        engine=engine,
        store=store,
        reverse_engine=FakeReverseEngine(),
        heatmap_renderer=FakeDfmHeatmapRenderer(),
        load_reverse_ext=False,
    )

    engine.fail_exec_queue.append(
        CreoV2Error(
            ErrorCode.REGEN_FAILED,
            "Round radius too large on fillet_1",
            stage="v2_exec_plan",
            op_index=1,
            op_label="fillet_1",
            details={
                "error_category": "ROUND_RADIUS_TOO_LARGE",
                "failed_op_index": 1,
                "failed_op": "round",
                "failed_label": "fillet_1",
            },
        )
    )
    progress_events: list[tuple[str, float]] = []
    res = app.model_tx_svc.execute_model_tx(
        target=str(tmp_path / "heal_part.prt"),
        create=True,
        part_profile="raw",
        ops=[
            {"op": "extrude", "label": "blk", "plane": "TOP", "profile": {"type": "rect", "w": 12.0, "h": 12.0}, "depth_mm": 6.0},
            {"op": "round", "label": "fillet_1", "radius_mm": 8.0, "edges": [{"select": "edge", "where": {"feature": "blk"}}]},
        ],
        auto_heal=True,
        progress_cb=lambda stage, prog: progress_events.append((stage, prog)),
    )
    assert res["ok"] is True
    assert res.get("healed") is True
    assert res.get("healing_rounds") == 1
    assert engine.exec_calls == 2
    assert float(engine.executed_ops_history[1][1]["radius_mm"]) == pytest.approx(5.2, abs=1e-2)
    assert any("heal" in stage for stage, _ in progress_events)

    # With auto_heal=False, the same failure raises immediately without retry
    engine.fail_exec_queue.append(
        CreoV2Error(
            ErrorCode.REGEN_FAILED,
            "Round radius too large on fillet_2",
            stage="v2_exec_plan",
            details={"error_category": "ROUND_RADIUS_TOO_LARGE", "failed_op_index": 1},
        )
    )
    with pytest.raises(CreoV2Error):
        app.model_tx_svc.execute_model_tx(
            target=str(tmp_path / "no_heal.prt"),
            create=True,
            part_profile="raw",
            ops=[
                {"op": "extrude", "label": "blk", "plane": "TOP", "profile": {"type": "rect", "w": 12.0, "h": 12.0}, "depth_mm": 6.0},
                {"op": "round", "label": "fillet_2", "radius_mm": 8.0, "edges": [{"select": "edge", "where": {"feature": "blk"}}]},
            ],
            auto_heal=False,
        )


def test_assemble_service_skeleton_simprep_famtable_exploded_and_transform_sequence(tmp_path: Path) -> None:
    """AssembleService dispatches Top-Down skeleton, simprep, famtable, exploded_view & transform_sequence."""
    import json

    from creo_v2.adapters.workspace import LocalWorkspaceStore
    from creo_v2.mcp import build_container
    from tests.v2.fakes import FakeCreoEngine, FakeDfmHeatmapRenderer, FakeReverseEngine

    engine = FakeCreoEngine()
    engine.force_transform_collision = True
    store = LocalWorkspaceStore(tmp_path)
    app = build_container(
        tmp_path,
        engine=engine,
        store=store,
        reverse_engine=FakeReverseEngine(),
        heatmap_renderer=FakeDfmHeatmapRenderer(),
        load_reverse_ext=False,
    )

    asm_p = str(tmp_path / "mecha.asm")
    r_ext = app.assemble_svc.execute_assemble(
        target=asm_p,
        create=False,
        actions=[
            {"action": "create_skeleton", "skeleton_name": "MECHA_SKEL", "datums": [{"type": "plane", "name": "SPLIT_Z", "base": "XY", "offset_mm": 10.0}], "parameters": {"WALL_T": 1.4}},
            {"action": "publish_geom", "target": str(tmp_path / "MECHA_SKEL.prt"), "name": "PUB_MAIN", "refs": ["SPLIT_Z"]},
            {"action": "copy_geom", "target": str(tmp_path / "upper.prt"), "source": str(tmp_path / "MECHA_SKEL.prt"), "publish_geom": "PUB_MAIN"},
            {"action": "simprep", "op": "create", "name": "GRAPHICS_ONLY", "graphics_parts": ["upper"]},
            {"action": "famtable", "op": "add_instance", "target": str(tmp_path / "screw.prt"), "instance_name": "M2X10", "values": {"LEN": 10.0}},
            {"action": "exploded_view", "op": "render", "output_dir": str(tmp_path / "exp"), "explode_factor": 1.6},
        ],
        transform_sequence={
            "stages": [{"name": "fold_arms", "joints": [{"instance_name": "ARM_L", "start": 0.0, "end": 90.0, "step": 15.0}]}],
            "swept_envelope_stl": {"output_path": str(tmp_path / "swept_arm.stl")},
        },
    )
    assert r_ext["ok"] is True
    assert len(json.dumps(r_ext, ensure_ascii=False, separators=(",", ":")).encode("utf-8")) <= 1536
    assert (tmp_path / "swept_arm.stl").is_file()
    assert r_ext["transform_sequence"]["verdict"] == "FAIL"
    # Full report persisted with clearance_pocket suggestions
    rep_file = tmp_path / r_ext["report_path"]
    assert rep_file.is_file()
    rep_data = json.loads(rep_file.read_text(encoding="utf-8"))
    assert len(rep_data["details"]) >= 6
    seq_entry = next(d for d in rep_data["details"] if d.get("action") == "transform_sequence")
    assert seq_entry["clearance_pocket_suggestions"]
    assert seq_entry["clearance_pocket_suggestions"][0]["macro"]["op"] == "macro:clearance_pocket"


def test_dfm_optimize_pull_stackup_strength_and_render_compare_exploded(tmp_path: Path) -> None:
    """DfmService optimize_pull_dir + checks and RenderService quantitative compare + exploded mode."""
    import json

    from creo_v2.adapters.workspace import LocalWorkspaceStore
    from creo_v2.mcp import build_container
    from tests.v2.fakes import FakeCreoEngine, FakeDfmHeatmapRenderer, FakeReverseEngine

    engine = FakeCreoEngine()
    store = LocalWorkspaceStore(tmp_path)
    app = build_container(
        tmp_path,
        engine=engine,
        store=store,
        reverse_engine=FakeReverseEngine(),
        heatmap_renderer=FakeDfmHeatmapRenderer(),
        load_reverse_ext=True,
    )

    dfm_out = app.dfm_svc.audit(
        target=str(tmp_path / "shell.prt"),
        optimize_pull_dir=True,
        material="ABS",
        nominal_wall_mm=1.4,
        checks={
            "tolerance_stackup": {
                "chain_name": "hinge_gap",
                "target_min_mm": 0.05,
                "target_max_mm": 0.35,
                "mc_samples": 1000,
                "links": [
                    {"name": "bore", "nominal_mm": 4.20, "tol_plus_mm": 0.04, "tol_minus_mm": 0.04, "sign": 1},
                    {"name": "pin", "nominal_mm": 4.00, "tol_plus_mm": 0.03, "tol_minus_mm": 0.03, "sign": -1},
                ],
            },
            "snap_checks": [{"beam_t_mm": 1.0, "beam_len_mm": 8.0, "engagement_mm": 0.6}],
            "shaft_checks": [{"shaft_dia_mm": 3.0, "applied_force_n": 15.0, "double_shear": True}],
            "en71": {"age_grade": "6+", "part_bboxes_mm": [{"part_id": "shell", "size_mm": [50.0, 40.0, 20.0]}]},
        },
    )
    assert dfm_out.payload["ok"] is True
    assert len(json.dumps(dfm_out.payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")) <= 1536
    assert "pull_opt" in dfm_out.payload
    assert dfm_out.payload["stackup"]["pass"] is True
    assert dfm_out.payload["strength"]["passed"] is True
    assert dfm_out.payload["en71"]["passed"] is True

    # Render exploded view
    r_exp = app.render_svc.render(target=str(tmp_path / "mecha.asm"), mode="exploded", output_dir=str(tmp_path / "exp_out"))
    assert r_exp.payload["ok"] is True
    assert r_exp.image_bytes is not None and 0 < len(r_exp.image_bytes) <= 150 * 1024

    # Render quantitative compare against reference photo using real OpenCV visual_diff
    ref_photo = tmp_path / "ref_ortho.png"
    img = Image.new("RGB", (640, 480), (70, 120, 200))
    ImageDraw.Draw(img).rectangle((160, 120, 480, 360), fill=(30, 50, 90))
    img.save(ref_photo)
    r_cmp = app.render_svc.render(
        target=str(tmp_path / "shell.prt"),
        mode="compare",
        reference_image=str(ref_photo),
        output_dir=str(tmp_path / "cmp_out"),
    )
    assert r_cmp.payload["ok"] is True
    assert r_cmp.image_bytes is not None and 0 < len(r_cmp.image_bytes) <= 150 * 1024
    assert "visual_diff" in r_cmp.payload
    assert 0.0 <= float(r_cmp.payload["visual_diff"]["iou"]) <= 1.0


def test_export_8_in_1_factory_package_drawings_exploded_qa_and_dag_block(tmp_path: Path) -> None:
    """8-in-1 factory_package writes all 8 industrial deliverables and hard-blocks circular skeleton DAG."""
    import json

    from creo_v2.adapters.workspace import LocalWorkspaceStore
    from creo_v2.domain.reverse import (
        ConfidenceTier,
        DimensionCriticality,
        DimensionProvenance,
        DimensionSource,
        SkeletonDocument,
    )
    from creo_v2.mcp import build_container
    from tests.v2.fakes import FakeCreoEngine, FakeDfmHeatmapRenderer, FakeReverseEngine

    engine = FakeCreoEngine()
    store = LocalWorkspaceStore(tmp_path)
    store.save_skeleton(
        SkeletonDocument(
            product_name="Demo_Factory",
            dimensions={
                "wall_t": DimensionProvenance(
                    value_mm=1.4,
                    source=DimensionSource.CALIPER,
                    tier=ConfidenceTier.L1_HARD,
                    criticality=DimensionCriticality.WALL_DRAFT,
                    verified=True,
                )
            },
        )
    )
    app = build_container(
        tmp_path,
        engine=engine,
        store=store,
        reverse_engine=FakeReverseEngine(),
        heatmap_renderer=FakeDfmHeatmapRenderer(),
        load_reverse_ext=False,
    )

    out_dir = tmp_path / "pkg_8in1"
    res = app.export_svc.export(
        target=str(tmp_path / "tank.asm"),
        output_dir=str(out_dir),
        mode="factory_package",
        bom_metadata={
            "product_name": "Demo_Factory",
            "include_drawings": True,
            "transform_stages": [{"stage": "turret_unfold", "note": "Rotate turret 90 deg"}],
            "skeleton_dag": {
                "master_skeleton_id": "L0_SKEL",
                "node_levels": {"L0_SKEL": "L0", "L2_UPPER": "L2", "L2_LOWER": "L2"},
                "edges": [
                    {"source_id": "L0_SKEL", "target_id": "L2_UPPER", "published_refs": ["PUB_Z"]},
                    {"source_id": "L0_SKEL", "target_id": "L2_LOWER", "published_refs": ["PUB_Z"]},
                ],
            },
        },
    )
    assert res["ok"] is True
    assert res["package_format"] == "8_in_1"
    assert res["qa_certified"] is True
    assert res["drawings_generated"] >= 3
    assert res["has_exploded_view"] is True
    assert len(json.dumps(res, ensure_ascii=False, separators=(",", ":")).encode("utf-8")) <= 1536

    # Verify all 8 factory directories/deliverables exist on disk
    assert (out_dir / "01_Creo_Native" / "native_audit.json").is_file()
    assert (out_dir / "02_Mold_CAD_Universal" / "roundtrip_verification.json").is_file()
    assert (out_dir / "03_SLA_Prototype_STL" / "3d_print_compensation.json").is_file()
    assert (out_dir / "04_DFM_And_Interference" / "mold_dfm_review_deck.html").is_file()
    assert (out_dir / "05_Mold_BOM.csv").is_file() and (out_dir / "05_Mold_BOM.md").is_file()
    assert (out_dir / "06_2D_Critical_Drawings" / "drawings_manifest.json").is_file()
    assert any((out_dir / "06_2D_Critical_Drawings").glob("*.pdf"))
    assert any((out_dir / "06_2D_Critical_Drawings").glob("*.dxf"))
    assert (out_dir / "07_Exploded_Assembly_Views" / "exploded_assembly_notes.html").is_file()
    qa_cert = json.loads((out_dir / "08_QA_Signoff_Certificate" / "qa_signoff_certificate.json").read_text(encoding="utf-8"))
    assert qa_cert["certified"] is True

    # Sibling cross-reference in skeleton_dag MUST hard-block factory_package!
    with pytest.raises(CreoV2Error):
        app.export_svc.export(
            target=str(tmp_path / "tank.asm"),
            output_dir=str(tmp_path / "pkg_bad_dag"),
            mode="factory_package",
            bom_metadata={
                "skeleton_dag": {
                    "master_skeleton_id": "L0_SKEL",
                    "node_levels": {"L0_SKEL": "L0", "L2_A": "L2", "L2_B": "L2"},
                    "edges": [{"source_id": "L2_A", "target_id": "L2_B", "published_refs": ["BAD"]}],
                }
            },
        )


def test_daemon_client_phase23_wire_protocol_methods(tmp_path: Path) -> None:
    """Verify NativePipeCreoEngine serializes and parses all 9 Phase 2/3 C++ commands & surgical errors."""
    from creo_v2.adapters.native_pipe import NativePipeCreoEngine
    from creo_v2.domain.models import ModelRef

    calls: list[tuple[str, dict[str, Any]]] = []

    def _mock_transport(pipe: str, req: dict[str, Any], connect_ms: int, io_s: float) -> dict[str, Any]:
        cmd = str(req["cmd"])
        calls.append((cmd, req.get("params", {})))
        if cmd == "v2_exec_plan":
            return {
                "ok": False,
                "error": {
                    "code": "REGEN_FAILED",
                    "message": "Round radius too large",
                    "stage": "v2_exec_plan",
                    "op_index": 1,
                    "op_label": "fillet_1",
                    "error_category": "ROUND_RADIUS_TOO_LARGE",
                    "details": {"failed_op_index": 1, "failed_op": "round", "failed_feature_id": 99, "tk_code": -1},
                },
            }
        resp_map: dict[str, dict[str, Any]] = {
            "v2_dfm_optimize_pull": {"recommended_pull_dir": [0, 0, 1], "recommended_slider_dirs": [[1, 0, 0]], "candidates": [{"pull_dir": [0, 0, 1], "name": "+Z", "score": 95.0}], "elapsed_ms": 40},
            "v2_skeleton_create": {"assembly": "a.asm", "skeleton_model": "A_SKEL", "skeleton_path": "A_SKEL.prt", "track": "aax_skeleton", "is_creo_skeleton": True, "datums_created": [{"name": "D1"}, "D2"], "parameters_set": ["T"], "state_hash": "h1"},
            "v2_publish_geom": {"target": "A_SKEL.prt", "feature_id": 10, "feature_name": "PUB_1", "refs_published": [{"kind": "datum_plane", "name": "TOP"}, {"kind": "axis", "name": "A_1"}], "state_hash": "h2"},
            "v2_copy_geom": {"target": "p.prt", "source": "A_SKEL.prt", "mode": "local", "refs_mode": "publish_geom", "feature_id": 20, "feature_name": "CG_1", "dag_audit": {"checked": True, "cycle_detected": False}, "state_hash": "h3"},
            "v2_transform_sequence": {"target": "a.asm", "verdict": "PASS", "total_stages": "1", "total_frames": 5.0, "min_clearance_mm": "0.25", "collisions_count": [], "collisions": [], "stages": [], "restored": True, "elapsed_ms": "200"},
            "v2_simprep": {"target": "a.asm", "action": "create", "active_rep": "LIGHT", "created_name": "LIGHT", "items_configured": ["p1", "p2"], "representations": [{"name": "LIGHT"}], "state_hash": "h4"},
            "v2_famtable": {"target": "s.prt", "action": "retrieve", "columns": [{"name": "LEN", "type": "dimension"}], "instances": [{"name": "M2X8", "values": {"LEN": 8.0}}], "retrieved_model": {"name": "M2X8"}, "state_hash": "h5"},
            "v2_exploded_view": {"target": "a.asm", "action": "render", "state_name": "EXP1", "explode_states": [{"name": "EXP1"}], "offsets_mm": [], "images": [{"name": "iso", "path": "exp.jpg", "bytes": 1024}], "model_contaminated": False},
            "v2_drawing": {"target": "p.prt", "target_type": "part", "drawing_name": "p_drw", "sheet_size": "A3", "sheet_mm": ["420", "297"], "scale": "1.0", "views_created": [{"name": "front"}], "dimensions_shown": 5, "bom_rows": None, "files": {"drw": "p.drw", "pdf": "p.pdf", "dxf": "p.dxf"}, "file_bytes": {"drw": "100", "pdf": 200, "dxf": 300}},
        }
        return {"ok": True, "data": resp_map[cmd]}

    eng = NativePipeCreoEngine(tmp_path, auto_spawn=False, transport=_mock_transport)
    ref_a = ModelRef.parse("a.asm")
    ref_p = ModelRef.parse("p.prt")
    assert eng.dfm_optimize_pull(ref_p).recommended_pull_dir == (0.0, 0.0, 1.0)
    assert eng.skeleton_create(ref_a, skeleton_name="A_SKEL").is_creo_skeleton is True
    assert eng.publish_geom(ref_p, name="PUB_1", refs=["TOP"]).refs_published == 2
    assert eng.copy_geom(ref_p, source="A_SKEL.prt", publish_geom="PUB_1").feature_name == "CG_1"
    assert eng.transform_sequence(ref_a, stages=[{"name": "s1", "joints": [{"instance_name": "ARM", "start": 0, "end": 90, "step": 30}]}]).verdict == "PASS"
    assert eng.simprep(ref_a, action="create", name="LIGHT", graphics_parts=["p"]).created_name == "LIGHT"
    assert eng.famtable(ref_p, action="list").instances[0]["name"] == "M2X8"
    assert eng.exploded_view(ref_a, action="render", output_dir=str(tmp_path)).state_name == "EXP1"
    assert eng.create_drawing(ref_p, output_dir=str(tmp_path)).pdf_path == "p.pdf"
    assert len(calls) == 9

    # Verify surgical diagnostic details passthrough in _map_native_error
    with pytest.raises(CreoV2Error) as exc_info:
        eng.execute_plan(ref_p, create=False, model_type="part", ops=[{"op": "round", "radius_mm": 8.0}])
    assert exc_info.value.error.details.get("error_category") == "ROUND_RADIUS_TOO_LARGE"
    assert exc_info.value.error.details.get("failed_feature_id") == 99


def test_dsl_parser_phase23_advanced_surface_and_molding_ops_validation() -> None:
    """Validate DSL compilation & error guards for all new Phase 2/3 surface & injection ops."""
    plan = compile_model_plan(
        [
            {"op": "surface_offset", "label": "off1", "reference": "QUILT_1", "distance_mm": 1.4, "side": "positive"},
            {"op": "surface_thicken", "label": "thk1", "reference": "QUILT_1", "thickness_mm": 1.4, "side": "positive"},
            {"op": "boundary_blend", "label": "bb1", "sections": ["s1", "s2", "s3"], "continuity": "G2"},
            {"op": "traj_rib", "label": "rib1", "plane": "TOP", "lines": [[[-5, 0], [5, 0]], [[0, -5], [0, 5]]], "thickness_mm": 0.9, "height_mm": 4.0, "draft_deg": 0.8},
            {"op": "helical_sweep", "label": "hs1", "radius_mm": 4.0, "pitch_mm": 2.0, "turns": 3.0, "profile": {"type": "circle", "diameter_mm": 0.8}},
            {"op": "var_section_sweep", "label": "vs1", "trajectory": [[0, 0, 0], [0, 0, 10]], "sections": [{"t": 0.0, "profile": {"type": "circle", "diameter_mm": 4.0}}, {"t": 1.0, "profile": {"type": "circle", "diameter_mm": 2.0}}]},
            {"op": "draft", "label": "dr_s", "faces": [{"select": "face", "where": {"role": "side"}}], "split_by": "neutral", "angle_deg": 1.5, "angle2_deg": 2.0},
            {"op": "round", "label": "vr1", "edges": [{"select": "edge", "where": {"feature": "body"}}], "variable_radii": [{"t": 0.0, "radius_mm": 0.5}, {"t": 1.0, "radius_mm": 1.5}]},
            {"op": "shell", "label": "sh_v", "thickness_mm": 1.4, "open_faces": [{"select": "face", "where": {"role": "bottom"}}], "spec_thicknesses": [{"face": {"select": "face", "where": {"role": "top"}}, "thickness_mm": 2.0}]},
            {"op": "sketch", "label": "sk_txt", "plane": "TOP", "entities": [{"type": "text", "name": "logo", "text": "DEMO", "origin": [0.0, 0.0], "height_mm": 3.5}]},
            {"op": "extrude", "label": "emboss", "plane": "TOP", "profile": {"type": "text", "text": "V3", "origin": [0.0, 0.0], "height_mm": 3.0}, "depth_mm": 0.5},
        ],
        part_profile="raw",
    )
    assert len(plan.ops) == 11
    # Bad variable_radii (<2 points) or empty text rejected offline
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "round", "label": "bad_vr", "edges": [{"select": "edge", "where": {}}], "variable_radii": [{"t": 0.0, "radius_mm": 1.0}]}], part_profile="raw")
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "sketch", "label": "bad_txt", "plane": "TOP", "entities": [{"type": "text", "text": "", "origin": [0.0, 0.0], "height_mm": 3.0}]}], part_profile="raw")
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "shell", "label": "bad_spec", "thickness_mm": 1.4, "spec_thicknesses": [{"face": {"select": "face", "where": {}}, "thickness_mm": -1.0}]}], part_profile="raw")


def test_healing_preflight_and_parser_edge_branches() -> None:
    """Exercise edge branches in healing_compiler, sketch_preflight, surface_preflight & dsl_parser."""
    # Sketch preflight: polyline + arc chain + right-side offset + error paths
    arc_chain = [
        {"type": "line", "name": "l1", "start": [0.0, 0.0], "end": [10.0, 0.0]},
        {"type": "arc", "name": "a1", "center": [10.0, 2.0], "radius": 2.0, "start_angle": -90.0, "end_angle": 0.0, "dir": 1},
        {"type": "line", "name": "l2", "start": [12.0, 2.0], "end": [12.0, 10.0]},
    ]
    out_r, meta_r = offset_sketch_chain(arc_chain, distance_mm=1.0, side="right", cap_ends=False)
    assert len(out_r) == 3 and meta_r["collapsed_arcs"] == []
    with pytest.raises(CreoV2Error):
        offset_sketch_chain(arc_chain, distance_mm=-0.5)
    with pytest.raises(CreoV2Error):
        offset_sketch_chain([], distance_mm=1.0)

    poly_loop = [{"type": "polyline", "points": [[0, 0], [8, 0], [8, 6], [0, 6]], "closed": True}]
    assert weld_and_validate_sketch_entities(poly_loop, require_closed=True).ok is True

    # Surface preflight edge branches: incomplete/failed G1 & G2 & mixed open/closed loft sections
    assert assess_seam_g1({}).status == "incomplete"
    assert assess_seam_g1({"max_gap_mm": 0.5, "max_normal_angle_deg": 5.0, "tolerance_mm": 0.01}).status == "failed"
    assert assess_seam_g2({"max_gap_mm": 0.001, "max_normal_angle_deg": 0.1, "samples": []}).status == "incomplete"
    open_sec = [[0.0, 0.0, 0.0], [5.0, 0.0, 0.0], [10.0, 5.0, 0.0]]
    closed_sec = [[0.0, 0.0, 10.0], [5.0, 0.0, 10.0], [5.0, 5.0, 10.0], [0.0, 0.0, 10.0]]
    mixed_rep = preflight_loft_chains([open_sec, closed_sec])
    assert mixed_rep.ok is False and mixed_rep.all_closed is False and mixed_rep.all_open is False

    # Healing compiler: ambiguous selector, chamfer downgrade, variable_radii downgrade, draft angle step
    h_amb = plan_surgical_heal(
        [{"op": "round", "label": "r1", "radius_mm": 1.0, "edges": [{"select": "edge", "where": {"role": "top"}, "cardinality": "one", "expected_count": 1}]}],
        {"code": "SELECTOR_AMBIGUOUS", "failed_label": "r1", "message": "violating cardinality"},
        attempt=1,
    )
    assert h_amb.can_retry is True and h_amb.patched_ops[0]["edges"][0]["cardinality"] == "many"

    h_vr = plan_surgical_heal(
        [{"op": "round", "label": "vr", "variable_radii": [{"t": 0.0, "radius_mm": 2.0}, {"t": 1.0, "radius_mm": 4.0}], "edges": []}],
        {"error_category": "ROUND_RADIUS_TOO_LARGE", "failed_op_index": 0},
        attempt=1,
    )
    assert h_vr.can_retry is True and h_vr.patched_ops[0]["variable_radii"][1]["radius_mm"] < 4.0

    h_ch = plan_surgical_heal(
        [{"op": "chamfer", "label": "ch", "distance_mm": 2.0, "edges": []}],
        {"error_category": "ROUND_RADIUS_TOO_LARGE", "failed_op_index": 0},
        attempt=1,
    )
    assert h_ch.can_retry is True and h_ch.patched_ops[0]["distance_mm"] < 2.0

    # DSL parser validation errors for new Phase 2/3 ops
    for bad_op in (
        {"op": "surface_offset", "label": "o1", "distance_mm": -1.0},
        {"op": "surface_thicken", "label": "t1", "thickness_mm": 0.0},
        {"op": "traj_rib", "label": "tr1", "thickness_mm": -0.5},
        {"op": "helical_sweep", "label": "hs1", "radius_mm": 4.0, "pitch_mm": 0.0, "turns": 2.0},
        {"op": "round", "label": "vr_t", "edges": [], "variable_radii": [{"t": 1.5, "radius_mm": 1.0}, {"t": 0.5, "radius_mm": 1.0}]},
        {"op": "round", "label": "vr_r", "edges": [], "variable_radii": [{"t": 0.0, "radius_mm": -1.0}, {"t": 1.0, "radius_mm": 1.0}]},
        {"op": "split_body", "label": "sb1"},
        {"op": "replace_surface", "label": "rs1"},
    ):
        with pytest.raises(CreoV2Error):
            compile_model_plan([bad_op], part_profile="raw")

    # Additional healing_compiler & mechanism_macros edge coverage
    h_drop = plan_surgical_heal(
        [{"op": "round", "label": "r_tiny", "radius_mm": 0.15, "edges": []}],
        {"error_category": "ROUND_RADIUS_TOO_LARGE", "failed_op_index": 0},
        attempt=3,
    )
    assert h_drop.can_retry is True and h_drop.patched_ops == []
    assert plan_surgical_heal(
        [{"op": "shell", "label": "s1", "thickness_mm": 0.85, "open_faces": []}],
        {"error_category": "SHELL_SHARP_CORNER", "failed_op_index": 0},
        attempt=3,
    ).can_retry is True
    for bad_macro in (
        {"op": "macro:vent_array", "label": "bv1", "pattern": "bad"},
        {"op": "macro:vent_array", "label": "bv2", "shape": "bad"},
        {"op": "macro:gear", "label": "bg1", "module_mm": 0.1},
        {"op": "macro:gear", "label": "bg2", "teeth": 3},
        {"op": "macro:dovetail_slider", "label": "bd1", "profile_type": "bad"},
        {"op": "macro:dovetail_slider", "label": "bd2", "angle_deg": 20.0},
        {"op": "macro:magnet_pocket", "label": "bm1", "insert_type": "bad"},
        {"op": "macro:ratchet_joint", "label": "br1", "teeth": 3},
    ):
        with pytest.raises(CreoV2Error):
            compile_model_plan([bad_macro], part_profile="raw")

    # Extra healing_compiler branches: bbox selector relaxation, draft attempt=3, sketch micro-weld heal
    h_bbox = plan_surgical_heal(
        [{"op": "round", "label": "rb", "radius_mm": 1.0, "edges": [{"select": "edge", "where": {"tol_mm": 0.05, "bbox": {"min": [0.0, 0.0, 0.0], "max": [10.0, 10.0, 5.0]}}, "cardinality": "one"}]}],
        {"code": "SELECTOR_NOT_FOUND", "failed_op_index": 0, "message": "no edge matched"},
        attempt=2,
    )
    assert h_bbox.can_retry is True and h_bbox.patched_ops[0]["edges"][0]["where"]["bbox"]["min"][0] < 0.0

    h_dr3 = plan_surgical_heal(
        [{"op": "draft", "label": "d3", "angle_deg": 2.0, "faces": []}],
        {"error_category": "DRAFT_FAILED", "failed_op_index": 0},
        attempt=3,
    )
    assert h_dr3.can_retry is True

    h_sk2 = plan_surgical_heal(
        [{"op": "extrude", "label": "e_sk", "plane": "TOP", "profile": {"type": "polygon", "points": [[0.0, 0.0], [10.0, 0.0], [10.0, 8.0], [0.0, 8.0]]}, "depth_mm": 5.0}],
        {"error_category": "SKETCH_CONSTRAINT", "failed_op_index": 0},
        attempt=2,
    )
    assert h_sk2.can_retry is True and float(h_sk2.patched_ops[0].get("geometry_tolerance_mm", 0.0)) >= 0.002

    # Cover remaining healing_compiler branches cleanly to keep deterministic coverage margin well above 90%
    h_mr = plan_surgical_heal(
        [{"op": "round", "label": "r_amb", "radius_mm": 1.0, "edges": {"select": "edge", "where": {"tol_mm": 0.05}, "cardinality": "one"}}],
        {"error_category": "MISSING_REFERENCE", "message": "ambiguous edges", "failed_op_index": 0},
        attempt=1,
    )
    assert h_mr.can_retry is True and h_mr.strategy_name == "selector_relax_and_many"

    for op_name, expected_strat in (
        ("round", "round_bisect_downgrade"),
        ("shell", "shell_to_surface_offset"),
        ("draft", "draft_downgrade_or_split"),
        ("sketch", "sketch_weld_and_tol"),
    ):
        sample: dict[str, Any] = {"op": op_name, "label": f"pin_{op_name}"}
        if op_name == "round":
            sample["radius_mm"] = 2.0
        elif op_name == "shell":
            sample["thickness_mm"] = 1.6
            sample["spec_thicknesses"] = [{"thickness_mm": 1.2}]
        elif op_name == "draft":
            sample["angle_deg"] = 2.0
        elif op_name == "sketch":
            sample["entities"] = [
                {"type": "line", "start": [0.0, 0.0], "end": [10.0, 0.0]},
                {"type": "line", "start": [10.004, 0.0], "end": [10.0, 5.0]},
                {"type": "line", "start": [10.0, 5.0], "end": [0.0, 0.0]},
            ]
        hp = plan_surgical_heal([sample], {"failed_op": op_name, "message": "generic fail"}, attempt=1)
        assert hp.can_retry is True and hp.strategy_name == expected_strat

    # Referenced sketch healing + inline profile healing + generic REGEN_FAILED sketch fallback
    ops_ref_sk = [
        {
            "op": "sketch",
            "label": "sk_main",
            "entities": [
                {"type": "line", "start": [0.0, 0.0], "end": [8.0, 0.0]},
                {"type": "line", "start": [8.005, 0.0], "end": [8.0, 4.0]},
                {"type": "line", "start": [8.0, 4.0], "end": [0.0, 0.0]},
            ],
        },
        {"op": "extrude", "label": "ext_ref", "sketch": "@sk_main", "depth_mm": 5.0},
    ]
    h_ref = plan_surgical_heal(ops_ref_sk, {"error_category": "SKETCH_CONSTRAINT", "failed_op_index": 1}, attempt=1)
    assert h_ref.can_retry is True and h_ref.failed_op_index == 0

    ops_inline = [
        {
            "op": "extrude",
            "label": "ext_inline",
            "profile": {
                "entities": [
                    {"type": "line", "start": [0.0, 0.0], "end": [6.0, 0.0]},
                    {"type": "line", "start": [6.004, 0.0], "end": [0.0, 6.0]},
                    {"type": "line", "start": [0.0, 6.0], "end": [0.0, 0.0]},
                ]
            },
            "depth_mm": 4.0,
        }
    ]
    h_inline = plan_surgical_heal(ops_inline, {"error_category": "REGEN_FAILED", "failed_op_index": 0}, attempt=1)
    assert h_inline.can_retry is True and h_inline.strategy_name == "sketch_weld_and_tol"

    # Extrude draft_angle healing & un-healable stop cases
    h_da = plan_surgical_heal(
        [{"op": "extrude", "label": "ed", "draft_angle": 2.5}],
        {"message": "draft invalid", "failed_op_index": 0},
        attempt=1,
    )
    assert h_da.can_retry is True and h_da.patched_ops[0]["draft_angle"] < 2.5
    assert plan_surgical_heal([{"op": "draft", "label": "dmin", "angle_deg": 0.5}], {"error_category": "DRAFT_FAILED", "failed_op_index": 0}, attempt=1).can_retry is False
    assert plan_surgical_heal([{"op": "round", "label": "r_noparam"}], {"error_category": "ROUND_RADIUS_TOO_LARGE", "failed_op_index": 0}, attempt=1).can_retry is False
    assert plan_surgical_heal([{"op": "extrude", "label": "e_nosel"}], {"error_category": "SELECTOR_NOT_FOUND", "failed_op_index": 0}, attempt=1).can_retry is False
    assert plan_surgical_heal([{"op": "extrude", "label": "e_unknown"}], {"error_category": "OTHER_ERR", "failed_op_index": 0}, attempt=2).can_retry is False
