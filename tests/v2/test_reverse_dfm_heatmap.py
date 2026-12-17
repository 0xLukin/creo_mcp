"""Offline tests for zero-CUDA NumPy+Pillow 2x2 DFM pseudocolor heatmap renderer."""

from __future__ import annotations

import importlib
import io
from pathlib import Path
from typing import Any

import numpy as np
import pytest
import trimesh
from PIL import Image

from creo_v2.adapters.reverse_ext import SoftwareDfmHeatmapRenderer, create_dfm_heatmap_renderer
from creo_v2.domain.dfm_rules import DfmFinding, DfmSeverity, MoldComplexityEstimate
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.ports.dfm_heatmap import (
    DFM_FLAG_DRAFT_FAIL,
    DFM_FLAG_HOTSPOT,
    DFM_FLAG_SHUTOFF_FAIL,
    DFM_FLAG_SOLID_CORE,
    DFM_FLAG_THIN_STEEL,
    DFM_FLAG_THIN_WALL,
    DfmHeatmapPort,
    DfmHeatmapRequest,
    DfmMeshScalars,
)


def _build_synthetic_shell_mesh() -> tuple[list[list[float]], list[list[int]], list[list[float]]]:
    """Create a subdivided ~2k-triangle synthetic plastic shell box with crisp normals."""
    box = trimesh.creation.box(extents=[30.0, 24.0, 14.0])
    box = box.subdivide().subdivide().subdivide()
    return (
        box.vertices.tolist(),
        box.faces.tolist(),
        box.face_normals.tolist(),
    )


def test_dfm_heatmap_2x2_multi_defect_size_speed_and_colors(tmp_path: Path) -> None:
    renderer = create_dfm_heatmap_renderer()
    assert isinstance(renderer, DfmHeatmapPort)
    assert isinstance(renderer, SoftwareDfmHeatmapRenderer)

    verts, tris, normals = _build_synthetic_shell_mesh()
    n_tri = len(tris)
    assert n_tri >= 500

    # Paint distinct regions with all 6 DFM flag categories + healthy OK zone
    tri_flags = [0] * n_tri
    tri_thick = [1.4] * n_tri
    tri_draft = [1.5] * n_tri
    tri_steel = [2.5] * n_tri
    v_arr = np.asarray(verts)
    t_arr = np.asarray(tris)
    centers = v_arr[t_arr].mean(axis=1)

    for i in range(n_tri):
        cx, cy, cz = float(centers[i, 0]), float(centers[i, 1]), float(centers[i, 2])
        if cx > 14.5:
            tri_flags[i] = DFM_FLAG_DRAFT_FAIL
            tri_draft[i] = 0.0
        elif cx < -14.5:
            tri_flags[i] = DFM_FLAG_SHUTOFF_FAIL
            tri_draft[i] = 1.2
        elif cy > 11.5:
            tri_flags[i] = DFM_FLAG_THIN_WALL
            tri_thick[i] = 0.55
        elif cy < -11.5:
            tri_flags[i] = DFM_FLAG_HOTSPOT
            tri_thick[i] = 3.10
        elif cz < -6.5 and abs(cx) < 5.0:
            tri_flags[i] = DFM_FLAG_THIN_STEEL
            tri_steel[i] = 0.55
        elif cz > 6.5 and abs(cx) < 4.0 and abs(cy) < 4.0:
            tri_flags[i] = DFM_FLAG_SOLID_CORE
            tri_thick[i] = -1.0

    findings = [
        DfmFinding(category="thin_wall", severity=DfmSeverity.FAIL, message="Wall 0.55mm < 0.80mm", measured_value=0.55, limit_value=0.8, anchor_point=(0.0, 12.0, 0.0)),
        DfmFinding(category="thick_hotspot", severity=DfmSeverity.FAIL, message="Hotspot 3.10mm > 2.10mm", measured_value=3.1, limit_value=2.1, anchor_point=(0.0, -12.0, 0.0)),
        DfmFinding(category="thin_steel", severity=DfmSeverity.FAIL, message="Steel gap 0.55mm < 0.80mm", measured_value=0.55, limit_value=0.8, anchor_point=(0.0, 0.0, -7.0)),
        DfmFinding(category="undercut_draft", severity=DfmSeverity.FAIL, message="Zero draft 0.0deg < 1.0deg", measured_value=0.0, limit_value=1.0, anchor_point=(15.0, 0.0, 0.0)),
        DfmFinding(category="shutoff_draft", severity=DfmSeverity.FAIL, message="Shutoff 1.2deg < 3.0deg", measured_value=1.2, limit_value=3.0, anchor_point=(-15.0, 0.0, 0.0)),
    ]
    complexity = MoldComplexityEstimate(
        sliders=1, lifters=0, dead_undercut_faces=4, thin_wall_zones=1, hotspot_zones=1, thin_steel_zones=1, shutoff_violations=1
    )

    out_file = tmp_path / "中文目录" / "dfm_heatmap_test.jpg"
    req = DfmHeatmapRequest(
        model_name="p3_test_shell",
        nominal_wall_mm=1.4,
        min_draft_deg=1.0,
        main_pull_dir=(0.0, 0.0, 1.0),
        mesh=DfmMeshScalars(
            vertices=verts,
            triangles=tris,
            tri_normals=normals,
            tri_draft_deg=tri_draft,
            tri_thickness_mm=tri_thick,
            tri_steel_gap_mm=tri_steel,
            tri_flags=tri_flags,
        ),
        findings=findings,
        complexity=complexity,
        output_path=str(out_file),
    )

    out = renderer.render_heatmap(req)
    assert out.image_mime == "image/jpeg"
    assert out.image_bytes[:2] == b"\xff\xd8"
    assert len(out.image_bytes) <= 150 * 1024
    assert out.elapsed_ms < 500
    assert out.width == 1040 and out.height == 780
    assert out.image_path == str(out_file) and out_file.is_file()

    # Decode image and confirm rich pseudocolor pixels are actually rendered (not blank/black)
    img = Image.open(io.BytesIO(out.image_bytes))
    arr = np.asarray(img)
    assert arr.shape == (780, 1040, 3)
    # Check distinct vibrant color channels (red/green/blue/orange regions present)
    assert int(np.sum((arr[:, :, 0] > 170) & (arr[:, :, 1] < 90))) > 200  # red draft fail
    assert int(np.sum((arr[:, :, 1] > 120) & (arr[:, :, 0] < 90))) > 200  # green ok
    assert int(np.sum((arr[:, :, 2] > 160) & (arr[:, :, 0] < 90))) > 200  # blue thin wall


def test_dfm_heatmap_scalars_only_pass_empty_and_tight_byte_budget() -> None:
    renderer = create_dfm_heatmap_renderer()
    verts, tris, _ = _build_synthetic_shell_mesh()
    n_tri = len(tris)

    # 1) Scalars-only (no tri_flags, no tri_normals) + X-axis pull direction + tight 35KB JPEG budget
    req = DfmHeatmapRequest(
        model_name="scalars_only_x_pull",
        nominal_wall_mm=1.4,
        min_draft_deg=1.5,
        main_pull_dir=(1.0, 0.0, 0.0),
        mesh=DfmMeshScalars(
            vertices=verts,
            triangles=tris,
            tri_draft_deg=[0.5 if i % 4 == 0 else 2.0 for i in range(n_tri)],
            tri_thickness_mm=[0.6 if i % 5 == 0 else (2.8 if i % 7 == 0 else 1.4) for i in range(n_tri)],
            tri_steel_gap_mm=[0.5 if i % 9 == 0 else 99.0 for i in range(n_tri)],
        ),
        findings=[DfmFinding(category="marginal_draft", severity=DfmSeverity.WARNING, message="0.5deg < 1.5deg")],
        max_bytes=35 * 1024,
    )
    out = renderer.render_heatmap(req)
    assert len(out.image_bytes) <= 35 * 1024
    assert out.elapsed_ms < 500

    # 2) Clean PASS with empty mesh still renders a valid compact JPEG without crashing
    empty_req = DfmHeatmapRequest(model_name="clean_part", mesh=DfmMeshScalars())
    empty_out = renderer.render_heatmap(empty_req)
    assert empty_out.image_bytes[:2] == b"\xff\xd8"
    assert len(empty_out.image_bytes) <= 150 * 1024


def test_dfm_heatmap_missing_deps_raises_capability_unavailable(monkeypatch: pytest.MonkeyPatch) -> None:
    renderer = create_dfm_heatmap_renderer()
    real_import = importlib.import_module

    def _no_pil_or_np(name: str, pkg: str | None = None) -> Any:
        if name in ("numpy", "PIL.Image", "PIL.ImageDraw", "PIL.ImageFont"):
            raise ModuleNotFoundError(f"No module named {name!r}")
        return real_import(name, pkg)

    monkeypatch.setattr(importlib, "import_module", _no_pil_or_np)
    with pytest.raises(CreoV2Error) as exc:
        renderer.render_heatmap(DfmHeatmapRequest(model_name="p", mesh=DfmMeshScalars()))
    assert exc.value.error.code == ErrorCode.CAPABILITY_UNAVAILABLE
    assert "pip install numpy pillow" in (exc.value.error.fix_hint or "")
