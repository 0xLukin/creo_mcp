"""Offline tests for skeleton_engine: 1:1 nominal blueprint, tolerances, 5x3 provenance, 4 anomaly guards, checklist & promotion."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from creo_v2.adapters.reverse_ext import (
    ReverseExtEngine,
    build_review_checklist,
    compute_mating_guidance,
    load_skeleton_yaml,
    merge_draft_into_skeleton,
    save_skeleton_yaml,
)
from creo_v2.adapters.workspace import LocalWorkspaceStore
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.reverse import (
    AnomalyCode,
    ConfidenceTier,
    DimensionCriticality,
    DimensionProvenance,
    DimensionSource,
    MatingPairSpec,
    PartInventoryEntry,
    VideoIngestDraft,
)
from creo_v2.domain.tolerances import FitCategory


def _make_engine(tmp_path: Path) -> tuple[LocalWorkspaceStore, ReverseExtEngine]:
    store = LocalWorkspaceStore(tmp_path)
    return store, ReverseExtEngine(store)


def test_caliper_blueprint_1_to_1_nominal_and_forbids_shrinkage_scaling(tmp_path: Path) -> None:
    store, engine = _make_engine(tmp_path)

    # Molded sample snapping: 2.94 -> 3.0, 26.76 -> 26.8 (strictly 1:1 finished nominal, zero shrinkage)
    res = engine.caliper_blueprint(
        {
            "product_name": "q_tank_d",
            "source_is_molded_sample": True,
            "include_tolerance_table": True,
            "parts": [
                {
                    "part_id": "c_1",
                    "display_name": "左壳",
                    "material": "ABS",
                    "bbox_mm": [26.8, 31.1, 28.2],
                    "nominal_wall_mm": 1.4,
                },
                {
                    "part_id": "c_1_1",
                    "display_name": "右壳",
                    "material": "ABS",
                    "symmetry_pair_of": "c_1",
                    "asymmetry_notes": "左公右母非完全对称",
                    "bbox_mm": [23.5, 31.1, 28.2],
                    "nominal_wall_mm": 1.4,
                },
            ],
            "dimensions": {
                "c1_pin_dia": 2.94,
                "c1_len_x": 26.76,
            },
            "mating_pairs": [
                {
                    "pair_id": "boss_fl",
                    "fit_category": "locating_pin",
                    "male_part": "c_1",
                    "female_part": "c_1_1",
                    "nominal_diameter_mm": 3.0,
                    "center_xyz_mm": [10.0, 5.0, 0.0],
                    "verified": True,
                }
            ],
        }
    )

    assert res.ok is True
    assert res.summary["scale_policy"] == "1_to_1_finished_nominal"
    assert res.summary["factory_package_ready"] is True
    assert len(json.dumps(res.to_compact_dict(), ensure_ascii=False).encode("utf-8")) <= 1536

    skel = store.load_skeleton()
    assert skel.dimensions["c1_pin_dia"].value_mm == pytest.approx(3.0)
    assert skel.dimensions["c1_pin_dia"].raw_value_mm == pytest.approx(2.94)
    assert skel.dimensions["c1_pin_dia"].tier == ConfidenceTier.L1_HARD
    assert skel.dimensions["c1_pin_dia"].verified is True
    assert skel.dimensions["c1_len_x"].value_mm == pytest.approx(26.8)
    assert skel.mating_pairs["boss_fl"].radial_clearance_mm == pytest.approx(0.06)
    assert skel.mating_pairs["boss_fl"].axial_clearance_mm == pytest.approx(0.40)

    # Roundtrip YAML persistence helper
    yaml_path = tmp_path / "copy_skeleton.yaml"
    save_skeleton_yaml(skel, yaml_path)
    reloaded = load_skeleton_yaml(yaml_path)
    assert reloaded.product_name == "q_tank_d"
    assert reloaded.dimensions["c1_pin_dia"].value_mm == pytest.approx(3.0)

    # Forbid scaling 3D models by mold shrinkage
    with pytest.raises(CreoV2Error) as exc_shrink:
        engine.caliper_blueprint({"apply_shrinkage": True, "dimensions": {"a": 10.0}})
    assert exc_shrink.value.error.code == ErrorCode.VALIDATION_ERROR

    with pytest.raises(CreoV2Error) as exc_scale:
        engine.caliper_blueprint({"scale_factor": 1.005, "dimensions": {"a": 10.0}})
    assert exc_scale.value.error.code == ErrorCode.VALIDATION_ERROR


def test_four_class_plastic_tolerance_guidance() -> None:
    loc = compute_mating_guidance(FitCategory.LOCATING_PIN, 3.0)
    assert loc.male_diameter_mm == pytest.approx(3.0)
    assert loc.female_diameter_mm == pytest.approx(3.12)
    assert loc.axial_clearance_mm == pytest.approx(0.4)

    press = compute_mating_guidance(FitCategory.PRESS_FIT_PIN, 3.0)
    assert press.female_diameter_mm < press.male_diameter_mm
    assert "Crush Ribs" in press.design_notes

    joint = compute_mating_guidance(FitCategory.MOVING_JOINT, 4.0)
    assert joint.radial_clearance_mm == pytest.approx(0.10)
    assert joint.female_diameter_mm == pytest.approx(4.20)

    lip = compute_mating_guidance(FitCategory.SHELL_LIP_GROOVE, 20.0)
    assert lip.radial_clearance_mm == pytest.approx(0.08)
    assert lip.axial_clearance_mm == pytest.approx(0.20)


def test_five_sources_three_tiers_and_monotonic_l1_protection(tmp_path: Path) -> None:
    store, engine = _make_engine(tmp_path)

    # Seed verified L1_HARD caliper dimension & STL small precision pin (<5mm)
    res_seed = engine.caliper_blueprint(
        {
            "dimensions": {
                "c1_len_x": {"value_mm": 26.8, "source": "caliper", "verified": True},
                "mini_pin_dia": {
                    "value_mm": 2.4,
                    "source": "stl_slice",
                    "criticality": "critical_mating",
                },
                "outer_profile_len": {"value_mm": 35.0, "source": "stl_slice", "verified": True},
            }
        }
    )
    assert any("STL 精密孔/销" in w for w in res_seed.warnings)
    skel = store.load_skeleton()
    assert skel.dimensions["c1_len_x"].is_l1_verified is True
    assert skel.dimensions["mini_pin_dia"].verified is False
    assert skel.dimensions["outer_profile_len"].tier == ConfidenceTier.L1_HARD

    # Merge untrusted draft containing astra_vision (L3_DRAFT), audio_spoken (L2_SOFT), inferred (L2_SOFT)
    draft = VideoIngestDraft(
        product_name="q_tank_d",
        dimensions={
            # Attempt to overwrite verified L1_HARD c1_len_x with astra_vision (must be rejected + alerted)
            "c1_len_x": DimensionProvenance(
                value_mm=29.5,
                source=DimensionSource.ASTRA_VISION,
                confidence=0.95,
                verified=True,  # even if untrusted payload tries to spoof verified=True
                evidence_ts="00:18.0",
            ),
            "c1_wall_t": DimensionProvenance(
                value_mm=1.4,
                source=DimensionSource.INFERRED,
                criticality=DimensionCriticality.WALL_DRAFT,
            ),
            "c1_height_z": DimensionProvenance(
                value_mm=28.2,
                source=DimensionSource.AUDIO_SPOKEN,
                evidence_ts="00:32.0",
            ),
            "c1_vis_est": DimensionProvenance(
                value_mm=31.0,
                source=DimensionSource.ASTRA_VISION,
                evidence_ts="00:40.0",
            ),
        },
    )
    report = merge_draft_into_skeleton(skel, draft)
    merged = report.skeleton

    assert merged.dimensions["c1_len_x"].value_mm == pytest.approx(26.8)
    assert merged.dimensions["c1_len_x"].source == DimensionSource.CALIPER
    assert "c1_len_x" in report.protected_l1_dimensions
    assert any(a.dim_key == "c1_len_x" and a.code == AnomalyCode.AUDIO_VISION_MISMATCH for a in report.anomalies)

    assert merged.dimensions["c1_wall_t"].tier == ConfidenceTier.L2_SOFT
    assert merged.dimensions["c1_wall_t"].verified is False
    assert merged.dimensions["c1_height_z"].tier == ConfidenceTier.L2_SOFT
    assert merged.dimensions["c1_height_z"].verified is False
    assert merged.dimensions["c1_vis_est"].tier == ConfidenceTier.L3_DRAFT
    assert merged.dimensions["c1_vis_est"].verified is False

    can_export, blockers = merged.can_export_factory_package()
    assert can_export is False
    assert "c1_vis_est" in blockers
    assert "c1_height_z" in blockers


def test_four_anomaly_guards_and_checklist_promotion_flow(tmp_path: Path) -> None:
    store, engine = _make_engine(tmp_path)

    # Trigger all 4 offline anomaly rules simultaneously
    draft = VideoIngestDraft(
        product_name="q_tank_d",
        parts=[
            PartInventoryEntry(part_id="c_1", display_name="左壳", bbox_mm=(26.8, 31.1, 28.2)),
            PartInventoryEntry(
                part_id="c_1_1",
                display_name="右壳",
                symmetry_pair_of="c_1",
                bbox_mm=(23.5, 32.0, 28.2),  # Y diff = 0.9mm > 0.3mm -> CHAIN_MISMATCH
            ),
        ],
        dimensions={
            # 1) Audio vs LCD screen mismatch (> 0.1mm)
            "c1_width_x": DimensionProvenance(
                value_mm=26.8,
                source=DimensionSource.AUDIO_SPOKEN,
                audio_value_mm=26.0,
                screen_value_mm=26.82,
                evidence_ts="00:42.5",
                criticality=DimensionCriticality.ENVELOPE,
                part_id="c_1",
            ),
            # 2) Sanity outlier (wall misheard as 14.0mm instead of 1.4mm)
            "c1_wall_thickness": DimensionProvenance(
                value_mm=14.0,
                source=DimensionSource.AUDIO_SPOKEN,
                evidence_ts="00:50.0",
                criticality=DimensionCriticality.WALL_DRAFT,
                part_id="c_1",
            ),
            # 3) Ø/R ambiguity (circular feature, is_diameter=None, off-standard value 2.37mm)
            "c1_boss_hole_dia": DimensionProvenance(
                value_mm=2.37,
                source=DimensionSource.AUDIO_SPOKEN,
                is_diameter=None,
                evidence_ts="00:55.0",
                criticality=DimensionCriticality.CRITICAL_MATING,
                part_id="c_1",
            ),
            # 4) Explicit cross-part closure chain members
            "left_half_w": DimensionProvenance(
                value_mm=26.8,
                source=DimensionSource.AUDIO_SPOKEN,
                criticality=DimensionCriticality.ENVELOPE,
            ),
            "right_half_w": DimensionProvenance(
                value_mm=23.5,
                source=DimensionSource.AUDIO_SPOKEN,
                criticality=DimensionCriticality.ENVELOPE,
            ),
        },
        mating_pairs=[
            MatingPairSpec(
                pair_id="hinge_arm",
                fit_category=FitCategory.MOVING_JOINT,
                male_part="c_1",
                female_part="c_1_1",
                nominal_diameter_mm=3.0,
                center_xyz_mm=(0.0, 12.0, 6.0),
            )
        ],
    )
    report = merge_draft_into_skeleton(
        store.load_skeleton(),
        draft,
        chain_checks=[("total_body_width", ["left_half_w", "right_half_w"], 51.0)],  # 50.3 vs 51.0 -> 0.7mm
    )
    store.save_skeleton(report.skeleton)

    codes = {a.code for a in report.anomalies}
    assert AnomalyCode.AUDIO_VISION_MISMATCH in codes
    assert AnomalyCode.SANITY_OUTLIER in codes
    assert AnomalyCode.DIAMETER_RADIUS_AMBIGUITY in codes
    assert AnomalyCode.CHAIN_MISMATCH in codes

    checklist = build_review_checklist(report.skeleton)
    checklist_keys = [item["key"] for item in checklist]
    assert "c1_wall_thickness" in checklist_keys
    assert "c1_boss_hole_dia" in checklist_keys
    assert "mating_pair:hinge_arm" in checklist_keys
    assert "total_body_width" in checklist_keys

    # User completes 1-minute checklist verification -> promote all to L1_HARD
    res_verify = engine.caliper_blueprint(
        {
            "source_is_molded_sample": True,
            "verify_dimensions": {
                "c1_width_x": 26.82,
                "c1_wall_thickness": 1.42,
                "c1_boss_hole_dia": {"value_mm": 2.98, "is_diameter": True},
            },
            "confirm_keys": ["left_half_w", "right_half_w"],
            "confirm_mating_pairs": ["hinge_arm"],
        }
    )
    assert res_verify.summary["factory_package_ready"] is True
    assert res_verify.summary["promoted_count"] == 6

    final_skel = store.load_skeleton()
    assert final_skel.dimensions["c1_wall_thickness"].value_mm == pytest.approx(1.4)
    assert final_skel.dimensions["c1_wall_thickness"].is_l1_verified is True
    assert final_skel.dimensions["c1_boss_hole_dia"].value_mm == pytest.approx(3.0)
    assert final_skel.mating_pairs["hinge_arm"].verified is True
    assert final_skel.can_export_factory_package() == (True, [])


def test_fit_feedback_updates_tolerance_overrides(tmp_path: Path) -> None:
    store, engine = _make_engine(tmp_path)
    engine.caliper_blueprint(
        {
            "mating_pairs": [
                {
                    "pair_id": "pin_fl",
                    "fit_category": "locating_pin",
                    "male_part": "c_1",
                    "female_part": "c_1_1",
                    "nominal_diameter_mm": 3.0,
                    "center_xyz_mm": [5.0, 5.0, 0.0],
                    "verified": True,
                }
            ]
        }
    )

    fb = engine.fit_feedback(
        {
            "adjustments": [
                {"pair_id": "pin_fl", "delta_radial_mm": 0.05, "delta_axial_mm": 0.1},
                {"fit_category": "shell_lip_groove", "delta_radial_mm": -0.02},
            ]
        }
    )
    assert fb.ok is True
    assert fb.summary["adjusted_count"] == 2
    skel = store.load_skeleton()
    assert skel.mating_pairs["pin_fl"].radial_clearance_mm == pytest.approx(0.11)
    assert skel.mating_pairs["pin_fl"].axial_clearance_mm == pytest.approx(0.50)
    assert skel.tolerance_overrides["shell_lip_groove"]["radial_clearance_mm"] == pytest.approx(0.06)

    with pytest.raises(CreoV2Error) as exc_big:
        engine.fit_feedback({"adjustments": [{"pair_id": "pin_fl", "delta_radial_mm": 3.5}]})
    assert exc_big.value.error.code == ErrorCode.VALIDATION_ERROR


def test_skeleton_edge_cases_mating_protection_and_error_validation(tmp_path: Path) -> None:
    store, engine = _make_engine(tmp_path)

    # Empty or missing skeleton YAML loads default cleanly; non-mapping YAML raises VALIDATION_ERROR
    assert load_skeleton_yaml(tmp_path / "missing.yaml").product_name == "toy_assembly"
    empty_file = tmp_path / "empty.yaml"
    empty_file.write_text("   \n", encoding="utf-8")
    assert load_skeleton_yaml(empty_file).product_name == "toy_assembly"
    bad_file = tmp_path / "bad.yaml"
    bad_file.write_text("- not_a_dict\n", encoding="utf-8")
    with pytest.raises(CreoV2Error):
        load_skeleton_yaml(bad_file)
    invalid_schema = tmp_path / "bad_schema.yaml"
    invalid_schema.write_text("unknown_top_key: 123\n", encoding="utf-8")
    with pytest.raises(CreoV2Error):
        load_skeleton_yaml(invalid_schema)

    # Invalid mating diameters rejected
    with pytest.raises(CreoV2Error):
        compute_mating_guidance(FitCategory.LOCATING_PIN, 0.0)
    with pytest.raises(CreoV2Error):
        compute_mating_guidance(FitCategory.PRESS_FIT_PIN, 0.2, radial_override_mm=-0.1)

    # Seed verified mating pair & part envelope
    engine.caliper_blueprint(
        {
            "symmetry_plane": "RIGHT",
            "parting_plane": "TOP",
            "parts": {
                "c_1": {"part_id": "c_1", "display_name": "左壳", "bbox_mm": [10.0, 10.0, 10.0]},
            },
            "dimensions": {
                "existing_soft": {"value_mm": 12.0, "source": "audio_spoken"},
                "c1_hard": {"value_mm": 20.0, "source": "caliper", "verified": True},
            },
            "mating_pairs": [
                {
                    "pair_id": "locked_pin",
                    "fit_category": "locating_pin",
                    "male_part": "c_1",
                    "female_part": "c_1",
                    "nominal_diameter_mm": 3.0,
                    "center_xyz_mm": [1.0, 1.0, 0.0],
                    "verified": True,
                }
            ],
            "chain_checks": [{"name": "c_ok", "keys": ["c1_hard"], "expected_total_mm": 20.0}],
        }
    )

    # Merge draft that tries to overwrite verified mating pair + adds oversize mating pair & STL small pin
    draft = VideoIngestDraft(
        parts=[PartInventoryEntry(part_id="c_1", display_name="左壳新", nominal_wall_mm=1.4)],
        dimensions={
            "existing_soft": DimensionProvenance(
                value_mm=12.2,
                source=DimensionSource.AUDIO_SPOKEN,
                confidence=0.95,
            ),
            "stl_mini_pin": DimensionProvenance(
                value_mm=2.5,
                source=DimensionSource.STL_SLICE,
                criticality=DimensionCriticality.CRITICAL_MATING,
                verified=True,
            ),
        },
        mating_pairs=[
            MatingPairSpec(
                pair_id="locked_pin",
                fit_category=FitCategory.LOCATING_PIN,
                male_part="c_1",
                female_part="c_1",
                nominal_diameter_mm=4.5,  # differs >0.1mm from verified 3.0 -> ignored + warning
                center_xyz_mm=(1.0, 1.0, 0.0),
            ),
            MatingPairSpec(
                pair_id="huge_pin",
                fit_category=FitCategory.LOCATING_PIN,
                male_part="c_1",
                female_part="c_1",
                nominal_diameter_mm=25.0,  # exceeds c_1 10mm bbox -> SANITY_OUTLIER
                center_xyz_mm=(1.0, 1.0, 0.0),
            ),
        ],
    )
    report = merge_draft_into_skeleton(store.load_skeleton(), draft)
    assert report.skeleton.mating_pairs["locked_pin"].nominal_diameter_mm == pytest.approx(3.0)
    assert report.skeleton.parts["c_1"].nominal_wall_mm == pytest.approx(1.4)
    assert report.skeleton.dimensions["stl_mini_pin"].verified is False
    assert any(a.dim_key == "mating_pair:locked_pin" for a in report.anomalies)
    assert any(a.dim_key == "mating_pair:huge_pin" and a.code == AnomalyCode.SANITY_OUTLIER for a in report.anomalies)
    cl_all = build_review_checklist(report.skeleton, include_verified=True)
    assert any(item["key"] == "mating_pair:huge_pin" and "anomalies" in item for item in cl_all)

    # Validation error paths in blueprint & fit_feedback
    for bad_inputs in (
        {"parts": "not_list"},
        {"dimensions": "not_dict"},
        {"dimensions": {"x": "bad_type"}},
        {"dimensions": {"x": {"source": "invalid_src", "value_mm": 5.0}}},
        {"dimensions": {"x": {"source": "caliper"}}},
        {"confirm_keys": ["nonexistent_dim"]},
        {"confirm_mating_pairs": ["nonexistent_pair"]},
        {"chain_checks": "not_list"},
        {"chain_checks": [{"keys": "bad", "expected_total_mm": 10.0}]},
        {"chain_checks": [123]},
    ):
        with pytest.raises(CreoV2Error):
            engine.caliper_blueprint(bad_inputs)

    for bad_fb in (
        {"adjustments": []},
        {"adjustments": ["not_dict"]},
        {"adjustments": [{"pair_id": "unknown_pair", "delta_radial_mm": 0.02}]},
    ):
        with pytest.raises(CreoV2Error):
            engine.fit_feedback(bad_fb)
