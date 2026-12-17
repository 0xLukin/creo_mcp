"""Unit tests for domain models, Selector v2, tolerances, provenance/anomalies, and dual-route compiler."""

from __future__ import annotations

import pytest

from creo_v2.compiler import compile_model_plan
from creo_v2.domain import (
    PLASTIC_TOLERANCE_TABLE,
    AnomalyCode,
    ConfidenceTier,
    CreoV2Error,
    DimensionCriticality,
    DimensionProvenance,
    DimensionSource,
    ErrorCode,
    FitCategory,
    GeometryFingerprint,
    ModelRef,
    PartInventoryEntry,
    PinnedIdSelector,
    SelectorResolution,
    SelectorStatus,
    SemanticSelector,
    SkeletonDocument,
    VideoIngestDraft,
    detect_dimension_anomalies,
    merge_dimension_monotonic,
    parse_selector,
    snap_to_nominal_mm,
    verify_selector_revision,
)


def test_model_ref_normalization_and_security() -> None:
    ref = ModelRef.parse(r"parts\c-1.prt.10")
    assert ref.model_name == "c-1"
    assert ref.model_type == "part"
    assert ref.filename == "c-1.prt"
    assert ref.normalized_key == "parts/c-1.prt"

    asm_ref = ModelRef.parse({"ref": "asm/tank_main.asm"})
    assert asm_ref.model_type == "assembly"

    for bad in ("", "../escape.prt", r"\\server\share\a.prt", "//unc/a.prt"):
        with pytest.raises(CreoV2Error) as exc_info:
            ModelRef.parse(bad)
        assert exc_info.value.error.code == ErrorCode.VALIDATION_ERROR


def test_selector_v2_semantic_pinned_and_tri_state() -> None:
    sem = parse_selector(
        {
            "select": "edge",
            "where": {
                "feature": "shell_main",
                "curve_type": "circle",
                "radius_mm": 1.5,
                "bbox": {"min": [0, 0, 0], "max": [20, 20, 10]},
            },
            "cardinality": "many",
            "expected_count": 4,
        }
    )
    assert isinstance(sem, SemanticSelector)
    assert sem.expected_count == 4

    # Pinned ID requires at_revision
    with pytest.raises(CreoV2Error) as missing_rev:
        parse_selector({"id": 42})
    assert missing_rev.value.error.code == ErrorCode.VALIDATION_ERROR

    pinned = parse_selector({"id": 42, "at_revision": 7})
    assert isinstance(pinned, PinnedIdSelector)
    verify_selector_revision(pinned, 7)
    with pytest.raises(CreoV2Error) as stale:
        verify_selector_revision(pinned, 8)
    assert stale.value.error.code == ErrorCode.STALE_REVISION

    # Unknown legacy selector key rejected
    with pytest.raises(CreoV2Error):
        parse_selector({"select": "edge", "where": {"circle_radius_mm": 1.5}})

    # Tri-state invariant check
    res = SelectorResolution(status=SelectorStatus.MATCHED, matched_ids=[10])
    assert res.matched_ids == [10]
    with pytest.raises(ValueError):
        SelectorResolution(status=SelectorStatus.MATCHED, matched_ids=[])
    with pytest.raises(ValueError):
        SelectorResolution(status=SelectorStatus.AMBIGUOUS, matched_ids=[10])


def test_tolerances_and_nominal_snapping() -> None:
    assert len(PLASTIC_TOLERANCE_TABLE) == 4
    assert PLASTIC_TOLERANCE_TABLE[FitCategory.MOVING_JOINT].default_radial_mm == pytest.approx(0.10)
    assert PLASTIC_TOLERANCE_TABLE[FitCategory.PRESS_FIT_PIN].default_radial_mm < 0
    assert snap_to_nominal_mm(2.96, is_molded_sample=True) == pytest.approx(3.0)
    assert snap_to_nominal_mm(26.76, is_molded_sample=True) == pytest.approx(26.8)
    assert snap_to_nominal_mm(2.94, is_molded_sample=False) == pytest.approx(2.94)


def test_provenance_monotonic_merge_and_four_anomalies() -> None:
    hard = DimensionProvenance(
        value_mm=26.8,
        source=DimensionSource.CALIPER,
        verified=True,
        criticality=DimensionCriticality.ENVELOPE,
    )
    assert hard.tier == ConfidenceTier.L1_HARD
    assert hard.is_factory_ready

    vision_bad = DimensionProvenance(
        value_mm=28.5,
        source=DimensionSource.ASTRA_VISION,
        verified=False,
        evidence_ts="00:12.0",
    )
    assert vision_bad.tier == ConfidenceTier.L3_DRAFT
    merged, alert = merge_dimension_monotonic(hard, vision_bad, dim_key="c1_len_x")
    assert merged.value_mm == pytest.approx(26.8)
    assert merged.source == DimensionSource.CALIPER
    assert alert is not None and alert.code == AnomalyCode.AUDIO_VISION_MISMATCH

    # Prompt injection extra field rejected on VideoIngestDraft
    with pytest.raises(Exception):
        VideoIngestDraft.model_validate({"product_name": "tank", "run_shell": "rm -rf /"})

    # All 4 offline anomaly rules triggered
    parts = {
        "c_1": PartInventoryEntry(part_id="c_1", display_name="Left Shell", bbox_mm=(26.8, 31.1, 28.2)),
        "c_1_1": PartInventoryEntry(
            part_id="c_1_1",
            display_name="Right Shell",
            symmetry_pair_of="c_1",
            bbox_mm=(23.5, 32.0, 28.2),
        ),
    }
    dims = {
        "c1_width": DimensionProvenance(
            value_mm=26.8,
            source=DimensionSource.AUDIO_SPOKEN,
            audio_value_mm=26.0,
            screen_value_mm=26.8,
            evidence_ts="00:31.5",
        ),
        "shell_wall_mm": DimensionProvenance(
            value_mm=15.0,
            source=DimensionSource.AUDIO_SPOKEN,
            part_id="c_1",
        ),
        "boss_hole_dia": DimensionProvenance(
            value_mm=2.17,
            source=DimensionSource.AUDIO_SPOKEN,
            is_diameter=None,
        ),
        "left_half": DimensionProvenance(value_mm=12.0, source=DimensionSource.CALIPER, verified=True),
        "right_half": DimensionProvenance(value_mm=12.0, source=DimensionSource.CALIPER, verified=True),
    }
    alerts = detect_dimension_anomalies(
        dims,
        parts=parts,
        chain_checks=[("total_width", ["left_half", "right_half"], 26.8)],
    )
    codes = {a.code for a in alerts}
    assert AnomalyCode.AUDIO_VISION_MISMATCH in codes
    assert AnomalyCode.SANITY_OUTLIER in codes
    assert AnomalyCode.DIAMETER_RADIUS_AMBIGUITY in codes
    assert AnomalyCode.CHAIN_MISMATCH in codes

    skel = SkeletonDocument(dimensions=dims)
    ready, blockers = skel.can_export_factory_package()
    assert not ready
    assert "c1_width" in blockers


def test_compiler_dual_route_plastic_process_and_guardrails() -> None:
    # Route A (YAML DSL): split -> draft -> round (R >= T+0.3) -> open shell -> macro:boss
    route_a_yaml = """
    - op: extrude
      label: main_solid
      depth_mm: 28.0
    - op: split_body
      label: split_lr
      split_plane: RIGHT
    - op: draft
      label: outer_draft
      angle_deg: 1.5
    - op: round
      label: outer_fillet
      radius_mm: 2.0
    - op: shell
      label: open_shell
      thickness_mm: 1.4
      open_faces:
        - select: face
          where:
            feature: "@main_solid"
            role: bottom
    - op: macro:boss
      label: boss_fl
      screw_size: M2.0
    """
    compiled_a = compile_model_plan(route_a_yaml, part_profile="thin_shell", create=True)
    assert compiled_a.process_report.detected_route == "route_a_split_then_open_shell"
    assert compiled_a.macros_lowered == 1
    assert len(compiled_a.ops) == 9  # macro:boss lowers with default add_details=True (cyl+hole+root_r+lead_c)

    # Route B: bidirectional draft -> outer round -> closed shell -> split_body
    route_b_ops = [
        {"op": "extrude", "label": "main_solid", "depth_mm": 28.0},
        {"op": "draft", "label": "bidir_draft", "angle_deg": 1.5, "bidirectional": True},
        {"op": "round", "label": "outer_fillet", "radius_mm": 2.0},
        {"op": "shell", "label": "closed_shell", "thickness_mm": 1.4},
        {"op": "split_body", "label": "split_after", "split_plane": "TOP"},
    ]
    compiled_b = compile_model_plan(route_b_ops, part_profile="thin_shell", create=True)
    assert compiled_b.process_report.detected_route == "route_b_closed_shell_then_split"

    # Hard block 1: missing draft before shell
    with pytest.raises(CreoV2Error) as e_draft:
        compile_model_plan(
            [
                {"op": "extrude", "depth_mm": 10},
                {"op": "round", "radius_mm": 2.0},
                {"op": "shell", "thickness_mm": 1.4},
            ],
            part_profile="thin_shell",
        )
    assert e_draft.value.error.code == ErrorCode.VALIDATION_ERROR

    # Hard block 2: outer fillet < T + 0.3
    with pytest.raises(CreoV2Error) as e_fillet:
        compile_model_plan(
            [
                {"op": "extrude", "depth_mm": 10},
                {"op": "draft", "angle_deg": 1.5},
                {"op": "round", "radius_mm": 1.5},
                {"op": "shell", "thickness_mm": 1.4},
            ],
            part_profile="thin_shell",
        )
    assert e_fillet.value.error.code == ErrorCode.VALIDATION_ERROR

    # Hard block 3: internal BOSS before shell
    with pytest.raises(CreoV2Error) as e_internal:
        compile_model_plan(
            [
                {"op": "extrude", "depth_mm": 10},
                {"op": "draft", "angle_deg": 1.5},
                {"op": "round", "radius_mm": 2.0},
                {"op": "macro:boss", "label": "early_boss"},
                {"op": "shell", "thickness_mm": 1.4},
            ],
            part_profile="thin_shell",
        )
    assert e_internal.value.error.code == ErrorCode.VALIDATION_ERROR

    # Tiered exemptions: solid_mechanism & raw skip thin_shell error
    plan_mech = compile_model_plan(
        [{"op": "extrude", "depth_mm": 8.0}, {"op": "hole", "dia_mm": 2.0}],
        part_profile="solid_mechanism",
        create=True,
    )
    assert plan_mech.process_report.detected_route == "n/a"

    # Forward label reference rejected
    with pytest.raises(CreoV2Error) as e_fwd:
        compile_model_plan(
            [
                {"op": "round", "radius_mm": 1.0, "ref_feature": "later_box"},
                {"op": "extrude", "label": "later_box", "depth_mm": 5.0},
            ],
            part_profile="raw",
        )
    assert e_fwd.value.error.code == ErrorCode.VALIDATION_ERROR

    # Typo difflib hint
    with pytest.raises(CreoV2Error) as e_typo:
        compile_model_plan([{"op": "extrud", "depth_mm": 5.0}], part_profile="raw")
    assert "extrude" in (e_typo.value.error.fix_hint or "")

    # macro:snap_fit requires molding_strategy
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "macro:snap_fit"}], part_profile="raw")


def test_geometry_fingerprint_matching() -> None:
    fp1 = GeometryFingerprint(volume_mm3=1000.0, area_mm2=500.0, bbox_mm=(10, 20, 30), feature_digest="abc")
    fp2 = GeometryFingerprint(volume_mm3=1000.05, area_mm2=500.0, bbox_mm=(10, 20, 30), feature_digest="abc")
    fp3 = GeometryFingerprint(volume_mm3=1200.0, area_mm2=500.0, bbox_mm=(10, 20, 30), feature_digest="abc")
    assert fp1.matches(fp2)
    assert not fp1.matches(fp3)
