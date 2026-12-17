"""Offline Phase 2 tests: mesh_align (PCA / 3-point / 1:1 caliper scaling), multi-height mesh_slice (<=0.05mm), and fit_feedback batch plan."""

from __future__ import annotations

import importlib
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import pytest
import trimesh
import yaml

from creo_v2.adapters.reverse_ext import (
    ReverseExtEngine,
    align_mesh_to_skeleton,
    parse_fit_feedback_text,
    slice_mesh_profiles,
)
from creo_v2.adapters.workspace import LocalWorkspaceStore
from creo_v2.domain.errors import CreoV2Error, ErrorCode


def _export_mesh(mesh: trimesh.Trimesh, path: Path, fmt: str = "stl") -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    raw = mesh.export(file_type=fmt)
    path.write_bytes(raw if isinstance(raw, bytes) else str(raw).encode("utf-8"))
    return path


def _make_rounded_rect_prism(width: float, height: float, depth: float, radius: float, segs_per_corner: int = 12) -> trimesh.Trimesh:
    """Synthesize a clean watertight extruded prism with 4 straight sides and 4 R-fillets."""
    hx, hy = width / 2.0 - radius, height / 2.0 - radius
    ring: list[tuple[float, float]] = []
    corners = [
        (hx, -hy, -math.pi / 2.0, 0.0),
        (hx, hy, 0.0, math.pi / 2.0),
        (-hx, hy, math.pi / 2.0, math.pi),
        (-hx, -hy, math.pi, 1.5 * math.pi),
    ]
    for cx, cy, a0, a1 in corners:
        for k in range(segs_per_corner + 1):
            ang = a0 + (a1 - a0) * (k / segs_per_corner)
            ring.append((cx + radius * math.cos(ang), cy + radius * math.sin(ang)))

    n = len(ring)
    verts_bot = [[x, y, 0.0] for x, y in ring]
    verts_top = [[x, y, depth] for x, y in ring]
    verts = np.array(verts_bot + verts_top + [[0.0, 0.0, 0.0], [0.0, 0.0, depth]], dtype=np.float64)
    c_bot, c_top = 2 * n, 2 * n + 1
    faces: list[list[int]] = []
    for i in range(n):
        j = (i + 1) % n
        faces.append([c_bot, j, i])
        faces.append([c_top, n + i, n + j])
        faces.append([i, j, n + j])
        faces.append([i, n + j, n + i])
    return trimesh.Trimesh(vertices=verts, faces=np.array(faces, dtype=np.int64), process=True)


def _make_elliptic_cylinder(rx: float, ry: float, depth: float, sections: int = 48) -> trimesh.Trimesh:
    """Synthesize a smooth elliptic streamline shell prism for closed B-spline slicing verification."""
    cyl = trimesh.creation.cylinder(radius=1.0, height=depth, sections=sections)
    cyl.apply_transform(np.diag([rx, ry, 1.0, 1.0]))
    cyl.apply_translation([0.0, 0.0, depth / 2.0])
    return cyl


def test_mesh_align_pca_three_point_and_caliper_1_to_1_scaling(tmp_path: Path) -> None:
    store = LocalWorkspaceStore(tmp_path)
    engine = ReverseExtEngine(store)

    # 1) Tilted box aligned via PCA principal axes + 1:1 caliper scaling (supports OBJ + Chinese path)
    box = trimesh.creation.box(extents=[31.1, 26.8, 14.0])
    rot = trimesh.transformations.euler_matrix(math.radians(32.0), math.radians(-21.0), math.radians(17.0))
    box.apply_transform(rot)
    box.apply_translation([12.0, -8.0, 25.0])
    # Simulate 10% scanner scale drift
    box.apply_scale(1.10)
    raw_obj = _export_mesh(box, tmp_path / "扫描样本" / "倾斜壳体.obj", fmt="obj")

    res_pca = engine.mesh_align(
        {
            "mesh_path": str(raw_obj),
            "align_mode": "pca",
            "caliper_bbox_mm": [31.1, 26.8, 14.0],
        }
    )
    assert res_pca.ok is True
    assert res_pca.summary["align_mode"] == "pca"
    assert res_pca.summary["bbox_mm"] == pytest.approx([31.1, 26.8, 14.0], abs=0.01)
    assert all(abs(sf - 1.0 / 1.10) < 0.02 for sf in res_pca.summary["scale_factors"])
    aligned_stl = tmp_path / res_pca.summary["aligned_path"]
    assert aligned_stl.is_file()
    assert len(json.dumps(res_pca.to_compact_dict(), ensure_ascii=False).encode("utf-8")) <= 1536

    # Reload aligned STL: bottom strictly rests on Z=0 and XY centered at X=0, Y=0
    reloaded = trimesh.load(str(aligned_stl), force="mesh")
    assert float(reloaded.bounds[0][2]) == pytest.approx(0.0, abs=1e-3)
    assert float(0.5 * (reloaded.bounds[0][0] + reloaded.bounds[1][0])) == pytest.approx(0.0, abs=1e-3)

    # 2) Three-point leveling onto Z=0 parting plane (supports PLY)
    base_box = trimesh.creation.box(extents=[24.0, 18.0, 10.0])
    base_box.apply_translation([0.0, 0.0, 5.0])  # bottom sits on Z=0
    tf = trimesh.transformations.euler_matrix(math.radians(25.0), math.radians(15.0), math.radians(-10.0))
    tf[:3, 3] = [6.0, -4.0, 11.0]
    base_box.apply_transform(tf)
    p0 = (tf @ np.array([0.0, 0.0, 0.0, 1.0]))[:3].tolist()
    p1 = (tf @ np.array([10.0, 0.0, 0.0, 1.0]))[:3].tolist()
    p2 = (tf @ np.array([0.0, 8.0, 0.0, 1.0]))[:3].tolist()
    ply_path = _export_mesh(base_box, tmp_path / "tilted_part.ply", fmt="ply")

    res_3pt = engine.mesh_align(
        {
            "mesh_path": str(ply_path),
            "plane_points_mm": [p0, p1, p2],
            "x_axis_points_mm": [p0, p1],
            "output_path": str(tmp_path / "leveled.stl"),
        }
    )
    assert res_3pt.summary["align_mode"] == "three_point"
    leveled = trimesh.load(str(tmp_path / "leveled.stl"), force="mesh")
    assert float(leveled.bounds[0][2]) == pytest.approx(0.0, abs=1e-3)
    assert list(leveled.extents) == pytest.approx([24.0, 18.0, 10.0], abs=0.02)

    # 3) Origin modes (center_xyz / min_xyz) & error paths
    box_orig = trimesh.creation.box(extents=[10.0, 10.0, 10.0])
    box_orig.apply_translation([5.0, 5.0, 5.0])
    orig_stl = _export_mesh(box_orig, tmp_path / "orig.stl")
    r_cxyz = align_mesh_to_skeleton(orig_stl, tmp_path / "cxyz.stl", origin_mode="center_xyz")
    assert r_cxyz.aligned_bbox_mm == pytest.approx((10.0, 10.0, 10.0), abs=1e-2)
    r_mxyz = align_mesh_to_skeleton(orig_stl, tmp_path / "mxyz.stl", origin_mode="min_xyz")
    assert r_mxyz.aligned_bbox_mm == pytest.approx((10.0, 10.0, 10.0), abs=1e-2)

    # 4) Forbid shrinkage scaling & invalid inputs
    with pytest.raises(CreoV2Error) as exc_shrink:
        engine.mesh_align({"mesh_path": str(raw_obj), "apply_shrinkage": True})
    assert exc_shrink.value.error.code == ErrorCode.VALIDATION_ERROR
    with pytest.raises(CreoV2Error):
        align_mesh_to_skeleton(ply_path, tmp_path / "x.stl", align_mode="three_point", plane_points_mm=[[0, 0, 0], [1, 0, 0], [2, 0, 0]])
    with pytest.raises(CreoV2Error):
        align_mesh_to_skeleton(ply_path, tmp_path / "x.stl", align_mode="unknown")
    with pytest.raises(CreoV2Error):
        align_mesh_to_skeleton(ply_path, tmp_path / "x.stl", origin_mode="bad_origin")
    bad_ext = tmp_path / "mesh.txt"
    bad_ext.write_text("not a mesh", encoding="utf-8")
    with pytest.raises(CreoV2Error):
        align_mesh_to_skeleton(bad_ext, tmp_path / "x.stl")
    with pytest.raises(CreoV2Error):
        engine.mesh_align({"mesh_path": str(ply_path), "caliper_bbox_mm": [10.0, 10.0]})


def test_mesh_slice_multi_height_polyline_arc_bspline_under_0_05mm(tmp_path: Path) -> None:
    store = LocalWorkspaceStore(tmp_path)
    engine = ReverseExtEngine(store)

    # A) Rounded-rectangle shell prism -> mixed polyline + 4 circular R3.0mm arcs at multiple Z heights
    prism = _make_rounded_rect_prism(26.8, 31.1, 14.0, radius=3.0)
    prism_stl = _export_mesh(prism, tmp_path / "shell_prism.stl")
    sl_prism = slice_mesh_profiles(prism_stl, axis="z", heights_mm=[3.0, 7.0, 11.0], fit_tol_mm=0.03, part_id="c_1")
    assert sl_prism.slice_count == 3
    assert sl_prism.loop_count == 3
    assert sl_prism.max_fit_error_mm <= 0.05
    assert sl_prism.entity_counts["polyline"] >= 3
    assert sl_prism.entity_counts["arc"] >= 12  # 4 fillets x 3 heights
    parsed = yaml.safe_load(sl_prism.sketch_yaml)["sketch_slices"]
    assert parsed["part_id"] == "c_1"
    assert parsed["slices"][0]["loops"][0]["bbox_uv_mm"] == pytest.approx([26.8, 31.1], abs=0.05)

    # B) Precision Ø3.0mm cylinder -> full_circle arc + <5mm caliper verification warning
    pin = trimesh.creation.cylinder(radius=1.5, height=12.0, sections=64)
    pin.apply_translation([0.0, 0.0, 6.0])
    pin_stl = _export_mesh(pin, tmp_path / "mini_pin.stl")
    sl_pin = slice_mesh_profiles(pin_stl, axis="z", heights_mm=[4.0, 8.0], fit_tol_mm=0.02)
    assert sl_pin.max_fit_error_mm <= 0.05
    assert sl_pin.entity_counts["arc"] == 2
    assert sl_pin.small_precision_diameters_mm == pytest.approx([3.0], abs=0.02)
    assert any("Ø<5mm" in w for w in sl_pin.warnings)

    # C) Elliptic streamline prism -> smooth closed B-spline with error <= 0.05mm
    ell = _make_elliptic_cylinder(15.0, 9.0, 10.0, sections=96)
    ell_stl = _export_mesh(ell, tmp_path / "streamline.stl")
    sl_ell = slice_mesh_profiles(ell_stl, axis="z", heights_mm=[5.0], fit_tol_mm=0.03)
    assert sl_ell.max_fit_error_mm <= 0.05
    assert sl_ell.entity_counts["b_spline"] == 1
    ell_doc = yaml.safe_load(sl_ell.sketch_yaml)["sketch_slices"]
    bsp = ell_doc["slices"][0]["loops"][0]["entities"][0]
    assert bsp["type"] == "b_spline" and bsp["degree"] == 3 and bsp["closed"] is True

    # D) X & Y axis slicing via ReverseExtEngine (auto-archives long YAML & stays <= 1,536B)
    res_x = engine.mesh_slice({"mesh_path": str(prism_stl), "axis": "x", "heights_mm": [-5.0, 0.0, 5.0], "part_id": "c_1"})
    assert res_x.ok is True
    assert res_x.summary["axis"] == "x"
    assert res_x.summary["slice_count"] == 3
    assert res_x.summary["max_fit_error_mm"] <= 0.05
    assert len(json.dumps(res_x.to_compact_dict(), ensure_ascii=False).encode("utf-8")) <= 1536

    res_y = engine.mesh_slice({"mesh_path": str(prism_stl), "axis": "y", "offset_mm": 0.0})
    assert res_y.ok is True and res_y.summary["axis"] == "y"

    # E) Out-of-bounds height or bad axis raises VALIDATION_ERROR
    with pytest.raises(CreoV2Error):
        engine.mesh_slice({"mesh_path": str(prism_stl), "z_mm": 99.0})
    with pytest.raises(CreoV2Error):
        engine.mesh_slice({"mesh_path": str(prism_stl), "axis": "w", "z_mm": 5.0})


def test_mesh_missing_deps_still_returns_capability_unavailable(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    store = LocalWorkspaceStore(tmp_path)
    engine = ReverseExtEngine(store)
    real_import = importlib.import_module

    def _no_mesh(name: str, pkg: str | None = None) -> Any:
        if name in ("trimesh", "scipy", "scipy.interpolate"):
            raise ModuleNotFoundError(f"No module named {name!r}")
        return real_import(name, pkg)

    monkeypatch.setattr(importlib, "import_module", _no_mesh)
    for fn in (engine.mesh_align, engine.mesh_slice):
        with pytest.raises(CreoV2Error) as exc:
            fn({"mesh_path": "part.stl"})
        assert exc.value.error.code == ErrorCode.CAPABILITY_UNAVAILABLE
        assert "pip install trimesh scipy" in (exc.value.error.fix_hint or "")


def test_fit_feedback_spoken_chinese_updates_skeleton_and_emits_batch_creo_model_plan(tmp_path: Path) -> None:
    store = LocalWorkspaceStore(tmp_path)
    engine = ReverseExtEngine(store)

    # Seed asymmetric left/right shell mating pairs in skeleton.yaml
    engine.caliper_blueprint(
        {
            "product_name": "q_tank_d",
            "mating_pairs": [
                {
                    "pair_id": "pin_fl",
                    "fit_category": "locating_pin",
                    "male_part": "c_1",
                    "female_part": "c_1_1",
                    "nominal_diameter_mm": 3.0,
                    "center_xyz_mm": [10.0, 8.0, 0.0],
                    "verified": True,
                },
                {
                    "pair_id": "pin_fr",
                    "fit_category": "locating_pin",
                    "male_part": "c_1",
                    "female_part": "c_1_1",
                    "nominal_diameter_mm": 3.0,
                    "center_xyz_mm": [10.0, -8.0, 0.0],
                    "verified": True,
                },
                {
                    "pair_id": "lip_main",
                    "fit_category": "shell_lip_groove",
                    "male_part": "c_1",
                    "female_part": "c_1_1",
                    "nominal_diameter_mm": 24.0,
                    "center_xyz_mm": [0.0, 0.0, 0.0],
                    "verified": True,
                },
            ],
        }
    )

    skel_before = store.load_skeleton()
    parsed = parse_fit_feedback_text(
        "前左定位销偏紧 0.05mm，止口偏松 0.03mm，pin_fr 底隙顶死 0.1mm",
        skel_before,
    )
    assert len(parsed) == 3

    res = engine.fit_feedback(
        {"feedback_text": "前左定位销偏紧 0.05mm，止口偏松 0.03mm，pin_fr 底隙顶死 0.1mm"}
    )
    assert res.ok is True
    assert res.summary["adjusted_count"] == 3
    assert res.summary["plan_ready"] is True
    assert res.ingest_artifact_path is not None
    assert len(json.dumps(res.to_compact_dict(), ensure_ascii=False).encode("utf-8")) <= 1536

    # Verify atomic skeleton updates
    skel = store.load_skeleton()
    assert skel.mating_pairs["pin_fl"].radial_clearance_mm == pytest.approx(0.11)  # 0.06 + 0.05
    assert skel.mating_pairs["lip_main"].radial_clearance_mm == pytest.approx(0.05)  # 0.08 - 0.03
    assert skel.mating_pairs["pin_fr"].axial_clearance_mm == pytest.approx(0.50)  # 0.40 + 0.10

    # Verify persisted batch creo_model YAML execution plan compiles cleanly with Phase 2 compiler!
    from creo_v2.compiler import compile_model_plan

    artifact = json.loads((tmp_path / res.ingest_artifact_path).read_text(encoding="utf-8"))
    plan = yaml.safe_load(artifact["plan_yaml"])["fit_feedback_plan"]
    targets = {call["target"]: call["ops"] for call in plan["batch_creo_model_calls"]}
    assert "parts/c_1.prt" in targets
    assert "parts/c_1_1.prt" in targets
    for target_ops in targets.values():
        compiled = compile_model_plan(target_ops, part_profile="raw", create=False, skeleton=skel)
        assert compiled.macros_lowered == 0
        assert len(compiled.ops) == len(target_ops)
        assert all(op.op == "modify_dim" for op in compiled.ops)
    c1_ops = {op["label"]: op for op in targets["parts/c_1.prt"]}
    c11_ops = {op["label"]: op for op in targets["parts/c_1_1.prt"]}
    assert c1_ops["fit_lip_main_male_radial"]["op"] == "modify_dim"
    assert c1_ops["fit_lip_main_male_radial"]["clearance_mm"] == pytest.approx(0.05)
    assert c11_ops["fit_pin_fl_female_dia"]["op"] == "modify_dim"
    assert c11_ops["fit_pin_fl_female_dia"]["radial_clearance_mm"] == pytest.approx(0.11)
    assert "pin_fl" in plan["post_verify"][0]["verify_mating_pairs"]

    # Also test structured adjustment embedding feedback_text & category propagation
    res2 = engine.fit_feedback(
        {
            "adjustments": [
                {"pair_id": "pin_fl", "feedback_text": "还是略紧 0.02mm"},
                {"fit_category": "moving_joint", "delta_radial_mm": 0.04},
            ]
        }
    )
    assert res2.ok is True
    assert store.load_skeleton().mating_pairs["pin_fl"].radial_clearance_mm == pytest.approx(0.13)
    assert store.load_skeleton().tolerance_overrides["moving_joint"]["radial_clearance_mm"] == pytest.approx(0.14)
