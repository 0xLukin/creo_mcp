"""Unit tests for clamped B-spline interpolation, sketch entity normalization, and DSL op validation."""

from __future__ import annotations

import math

import pytest

from creo_v2.compiler.dsl_parser import (
    _bspline_basis_row,
    _clamped_uniform_knots,
    _fit_interpolating_clamped_bspline,
    _ops_from_sketch_profile,
    _ops_from_sketch_slices,
    _solve_linear_system,
    normalize_sketch_entities,
    validate_and_normalize_ops,
)
from creo_v2.domain.errors import CreoV2Error, ErrorCode


def _eval_bspline(
    degree: int, ctrl: list[list[float]], knots: list[float], t: float
) -> tuple[float, float]:
    row = _bspline_basis_row(degree, knots, t, len(ctrl))
    x = sum(w * p[0] for w, p in zip(row, ctrl, strict=True))
    y = sum(w * p[1] for w, p in zip(row, ctrl, strict=True))
    return x, y


def test_clamped_bspline_interpolation_open_and_closed() -> None:
    raw = [[-10.0, 0.0], [-5.0, 6.0], [0.0, 8.0], [5.0, 5.0], [10.0, 0.0]]
    deg, ctrl, knots = _fit_interpolating_clamped_bspline(raw, closed=False)
    assert deg == 3
    assert len(ctrl) == len(raw)
    assert len(knots) == len(ctrl) + deg + 1
    assert knots[: deg + 1] == [0.0] * (deg + 1)
    assert knots[-(deg + 1) :] == [1.0] * (deg + 1)
    # Clamped endpoints must interpolate first and last points exactly
    x0, y0 = _eval_bspline(deg, ctrl, knots, 0.0)
    x1, y1 = _eval_bspline(deg, ctrl, knots, 1.0)
    assert math.isclose(x0, -10.0, abs_tol=1e-4)
    assert math.isclose(y0, 0.0, abs_tol=1e-4)
    assert math.isclose(x1, 10.0, abs_tol=1e-4)
    assert math.isclose(y1, 0.0, abs_tol=1e-4)

    # Closed loop appends start point to close smoothly
    c_deg, c_ctrl, c_knots = _fit_interpolating_clamped_bspline(
        [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]], closed=True, requested_degree=2
    )
    assert c_deg == 2
    assert c_ctrl[0] == c_ctrl[-1]
    assert len(c_knots) == len(c_ctrl) + c_deg + 1


def test_bspline_helpers_edge_cases() -> None:
    knots = _clamped_uniform_knots(5, 3)
    assert knots == [0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0]
    assert _solve_linear_system([[1.0, 2.0], [2.0, 4.0]], [3.0, 6.0]) is None

    with pytest.raises(CreoV2Error) as exc_info:
        _fit_interpolating_clamped_bspline([[1.0, 1.0]])
    assert exc_info.value.error.code == ErrorCode.VALIDATION_ERROR


def test_normalize_sketch_entities_all_types() -> None:
    ents = normalize_sketch_entities(
        [
            "skip-non-dict",
            {
                "type": "b_spline",
                "name": "sp_ctrl",
                "degree": 2,
                "control_points": [[0, 0], [5, 8], [10, 0]],
                "weights": [1.0, 1.2, 1.0],
            },
            {
                "type": "b_spline",
                "name": "sp_custom_knots",
                "degree": 1,
                "control_points": [[0, 0], [4, 2]],
                "knots": [0.0, 0.0, 1.0, 1.0],
            },
            {
                "type": "spline",
                "name": "sp_interp",
                "points": [[0, 0], [3, 4], [7, 4], [10, 0]],
            },
            {
                "type": "arc",
                "name": "a_full",
                "center": [0, 0],
                "radius_mm": 5.0,
                "full_circle": True,
            },
            {
                "type": "arc",
                "name": "a_part",
                "center": [0, 0],
                "radius_mm": 6.0,
                "ccw": False,
                "start": [6, 0],
                "end": [0, 6],
            },
            {"type": "circle", "name": "c_r", "center": [0, 0], "radius_mm": 3.5},
            {"type": "circle", "name": "c_d", "center": [0, 0], "diameter_mm": 8.0},
            {
                "type": "text",
                "name": "logo",
                "content": "CREO",
                "position": [1.0, 2.0],
                "height": 4.0,
                "angle_deg": 15.0,
            },
        ],
        prefix="p",
    )
    by_name = {e["name"]: e for e in ents}
    assert by_name["sp_ctrl"]["weights"] == [1.0, 1.2, 1.0]
    assert by_name["sp_custom_knots"]["knots"] == [0.0, 0.0, 1.0, 1.0]
    assert by_name["sp_interp"]["type"] == "b_spline"
    assert by_name["a_full"]["type"] == "circle"
    assert by_name["a_part"]["dir"] == -1
    assert by_name["a_part"]["start_angle"] == 0.0
    assert by_name["c_r"]["radius"] == 3.5
    assert by_name["c_d"]["radius"] == 4.0
    assert by_name["logo"]["text"] == "CREO"
    assert by_name["logo"]["height_mm"] == 4.0

    with pytest.raises(CreoV2Error):
        normalize_sketch_entities([{"type": "b_spline", "control_points": [[0, 0]]}])
    with pytest.raises(CreoV2Error):
        normalize_sketch_entities([{"type": "b_spline", "control_points": ["bad", "bad"]}])
    with pytest.raises(CreoV2Error):
        normalize_sketch_entities([{"type": "text", "text": "   "}])
    with pytest.raises(CreoV2Error):
        normalize_sketch_entities([{"type": "text", "text": "OK", "height_mm": -1.0}])


def test_sketch_profile_and_slices_conversion() -> None:
    prof_ops = _ops_from_sketch_profile(
        {
            "part_id": "cover",
            "plane": "XY",
            "offset_mm": 2.0,
            "entities": [{"type": "circle", "center": [0, 0], "diameter_mm": 20.0}],
            "holes": [
                {"entities": [{"type": "circle", "center": [0, 0], "diameter_mm": 6.0}]}
            ],
        }
    )
    assert len(prof_ops) == 1
    assert len(prof_ops[0]["entities"]) == 2

    slice_ops = _ops_from_sketch_slices(
        {
            "part_id": "hood",
            "axis": "x",
            "slices": [
                "ignore-bad",
                {
                    "offset_mm": 5.0,
                    "loops": [
                        {
                            "entities": [
                                {"type": "circle", "center": [0, 0], "radius_mm": 4.0}
                            ]
                        }
                    ],
                },
            ],
        }
    )
    assert len(slice_ops) == 1
    assert slice_ops[0]["plane"] == "YZ"
    assert slice_ops[0]["offset"] == 5.0


def test_inline_profile_and_advanced_op_validations() -> None:
    # Valid inline text + entities + replace_surface aliases
    valid_ops = validate_and_normalize_ops(
        [
            {
                "op": "extrude",
                "label": "txt_ext",
                "plane": "TOP",
                "depth_mm": 0.4,
                "profile": {"type": "text", "text": "A1", "height_mm": 3.0},
            },
            {
                "op": "extrude",
                "label": "ent_ext",
                "plane": "TOP",
                "depth_mm": 5.0,
                "profile": {
                    "type": "entities",
                    "entities": [{"type": "circle", "center": [0, 0], "radius_mm": 6.0}],
                },
            },
            {
                "op": "shell",
                "label": "sh1",
                "thickness_mm": 1.4,
                "spec_thicknesses": [
                    {
                        "thickness_mm": 2.0,
                        "face": {"select": "face", "where": {"feature": "@ent_ext", "role": "top"}},
                    }
                ],
            },
            {
                "op": "round",
                "label": "r_var",
                "variable_radii": [
                    {"t": 0.0, "radius_mm": 0.8},
                    {"t": 1.0, "radius_mm": 1.6},
                ],
            },
            {
                "op": "replace_surface",
                "label": "rep1",
                "replace_face": {"select": "face", "where": {"feature": "@ent_ext", "role": "top"}},
                "with_quilt": {"select": "face", "where": {"feature": "@ent_ext", "role": "bottom"}},
            },
        ]
    )
    rep = next(o for o in valid_ops if o.label == "rep1")
    assert "target_face" in rep.params and "replacement" in rep.params

    # Invalid branches across advanced native ops
    bad_cases: list[dict[str, object]] = [
        {"op": "extrude", "profile": {"type": "text", "text": ""}},
        {"op": "extrude", "profile": {"type": "text", "text": "X", "height_mm": 0}},
        {"op": "extrude", "profile": {"type": "polygon", "points": [[0, 0], [10, 10], [10, 0], [0, 10]]}},
        {"op": "shell", "thickness_mm": 0},
        {"op": "shell", "thickness_mm": 1.2, "spec_thicknesses": ["bad"]},
        {"op": "shell", "thickness_mm": 1.2, "spec_thicknesses": [{"thickness_mm": -0.5}]},
        {"op": "round", "variable_radii": [{"t": 0.0, "radius_mm": 1.0}]},
        {"op": "round", "variable_radii": ["bad", "bad"]},
        {"op": "round", "variable_radii": [{"t": 1.5, "radius_mm": 1.0}, {"t": 1.0, "radius_mm": 1.0}]},
        {"op": "round", "variable_radii": [{"t": 0.0, "radius_mm": 0.0}, {"t": 1.0, "radius_mm": 1.0}]},
        {"op": "surface_offset", "offset_mm": -1.0},
        {"op": "surface_thicken", "thickness_mm": 0.0},
        {"op": "traj_rib", "thickness_mm": -0.2},
        {"op": "helical_sweep", "pitch_mm": 0.0},
        {"op": "set_accuracy", "accuracy_mm": 0.5},
        {"op": "mirror_part", "output_path": ""},
        {"op": "mirror_part", "output_path": "a.prt", "mode": "unknown"},
        {"op": "split_bodies", "output_dir": ""},
        {"op": "split_bodies", "output_dir": "out", "mode": "bad"},
        {"op": "split_body"},
        {"op": "import_geometry", "file_path": ""},
        {"op": "modify_dim", "values": []},
        {"op": "modify_dim", "feature": "@x"},
        {"op": "replace_surface", "target_face": {"select": "face", "where": {"role": "top"}}},
    ]
    for bad in bad_cases:
        with pytest.raises(CreoV2Error):
            validate_and_normalize_ops([bad])
