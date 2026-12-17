"""Offline tests for CPU-only orthographic image_trace, parallax caliper anchoring, and ortho keyframe extraction."""

from __future__ import annotations

import importlib
import json
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pytest
import yaml

from creo_v2.adapters.reverse_ext import ReverseExtEngine
from creo_v2.adapters.reverse_ext.image_trace import (
    estimate_mat_grid_and_tilt,
    extract_ortho_keyframes,
    trace_orthographic_image,
)
from creo_v2.adapters.workspace import LocalWorkspaceStore
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.reverse import KeyframeHint


def _draw_cutting_mat(width: int = 800, height: int = 700, grid_px: int = 100) -> np.ndarray:
    """Synthesize a dark-green 10mm cutting mat with crisp 1px white grid lines."""
    img = np.full((height, width, 3), (58, 102, 42), dtype=np.uint8)
    for x in range(grid_px // 2, width, grid_px):
        cv2.line(img, (x, 0), (x, height - 1), (215, 225, 215), 1, lineType=cv2.LINE_AA)
    for y in range(grid_px // 2, height, grid_px):
        cv2.line(img, (0, y), (width - 1, y), (215, 225, 215), 1, lineType=cv2.LINE_AA)
    return img


def _draw_rounded_rect_part(
    img: np.ndarray,
    *,
    center_xy: tuple[float, float],
    width_px: float,
    height_px: float,
    radius_px: float,
    color_bgr: tuple[int, int, int] = (230, 232, 236),
) -> None:
    """Draw a high-contrast rounded-rectangle plastic shell top projection on the mat."""
    cx, cy = center_xy
    x0 = int(round(cx - width_px / 2.0))
    y0 = int(round(cy - height_px / 2.0))
    x1 = int(round(cx + width_px / 2.0))
    y1 = int(round(cy + height_px / 2.0))
    r = int(round(radius_px))

    cv2.rectangle(img, (x0 + r, y0), (x1 - r, y1), color_bgr, thickness=-1)
    cv2.rectangle(img, (x0, y0 + r), (x1, y1 - r), color_bgr, thickness=-1)
    for px, py in ((x0 + r, y0 + r), (x1 - r, y0 + r), (x1 - r, y1 - r), (x0 + r, y1 - r)):
        cv2.circle(img, (px, py), r, color_bgr, thickness=-1, lineType=cv2.LINE_AA)


def _save_png(path: Path, img: np.ndarray) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    ok, buf = cv2.imencode(".png", img)
    assert ok
    path.write_bytes(buf.tobytes())
    return path


def test_synthetic_mat_with_28mm_parallax_caliper_anchor_under_0_1mm(tmp_path: Path) -> None:
    """Verify caliper_bbox_mm eliminates +12.5% height parallax and keeps outer bbox error <= 0.1 mm."""
    # Cutting mat: 10mm grid = 100 px -> 10 px/mm at z=0
    img = _draw_cutting_mat(width=800, height=700, grid_px=100)

    # Real shell envelope: 26.8 x 31.1 mm (c-1 shell); 28mm height causes +12.5% X and +14.0% Y parallax
    true_w_mm, true_h_mm = 26.8, 31.1
    parallax_w_px = true_w_mm * 10.0 * 1.125  # 301.5 px (looks like 30.15 mm on mat!)
    parallax_h_px = true_h_mm * 10.0 * 1.140  # 354.5 px (looks like 35.45 mm on mat!)
    _draw_rounded_rect_part(
        img,
        center_xy=(400.0, 350.0),
        width_px=parallax_w_px,
        height_px=parallax_h_px,
        radius_px=36.0,
    )

    # Also test Chinese path handling on Windows
    img_path = _save_png(tmp_path / "标定样本" / "c1_俯拍视差图.png", img)

    # 1) Without caliper_bbox_mm: cutting-mat grid alone exhibits ~12.5%~14% parallax bloat + warning
    raw_trace = trace_orthographic_image(img_path, grid_spacing_mm=10.0)
    assert raw_trace.scale_source == "cutting_mat_grid"
    assert raw_trace.fitted_bbox_mm[0] > 29.0  # bloated by parallax
    assert raw_trace.warnings

    # 2) With caliper_bbox_mm: independent X/Y scaling eliminates parallax; error strictly <= 0.1mm
    anchored = trace_orthographic_image(
        img_path,
        caliper_bbox_mm=(true_w_mm, true_h_mm),
        grid_spacing_mm=10.0,
        part_id="c_1",
        origin="center",
    )
    assert anchored.scale_source == "caliper_bbox_mm"
    assert anchored.bbox_error_mm is not None
    assert anchored.bbox_error_mm[0] <= 0.1
    assert anchored.bbox_error_mm[1] <= 0.1
    assert anchored.parallax_correction_pct is not None
    assert anchored.parallax_correction_pct[0] > 8.0
    assert anchored.parallax_correction_pct[1] > 8.0
    assert anchored.entity_counts["line"] >= 4
    assert anchored.entity_counts["arc"] >= 2

    # Valid compact YAML sketch consumable by creo_model
    parsed = yaml.safe_load(anchored.sketch_yaml)
    profile = parsed["sketch_profile"]
    assert profile["units"] == "mm"
    assert profile["closed"] is True
    assert profile["part_id"] == "c_1"
    assert abs(profile["bbox_mm"][0] - true_w_mm) <= 0.1
    assert abs(profile["bbox_mm"][1] - true_h_mm) <= 0.1

    # End-to-end through ReverseExtEngine saving envelope to skeleton.yaml
    store = LocalWorkspaceStore(tmp_path)
    engine = ReverseExtEngine(store)
    res = engine.image_trace(
        {
            "image_path": str(img_path),
            "caliper_bbox_mm": [true_w_mm, true_h_mm],
            "part_id": "c_1",
            "save_to_skeleton": True,
        }
    )
    assert res.ok is True
    assert res.summary["bbox_error_mm"][0] <= 0.1
    assert res.summary["bbox_error_mm"][1] <= 0.1
    assert store.load_skeleton().dimensions["c_1_trace_w"].value_mm == pytest.approx(26.8)


def test_perspective_warped_mat_rectification_and_caliper_accuracy(tmp_path: Path) -> None:
    """Synthesize a perspective-tilted cutting mat photo, rectify with mat_corners_px, verify <= 0.1mm."""
    base = _draw_cutting_mat(width=700, height=700, grid_px=100)
    _draw_rounded_rect_part(
        base,
        center_xy=(350.0, 350.0),
        width_px=240.0,
        height_px=180.0,
        radius_px=22.0,
    )
    src_quad = np.array([[50, 50], [650, 50], [650, 650], [50, 650]], dtype=np.float32)
    # Apply noticeable keystone perspective distortion (~18 deg tilt)
    dst_quad = np.array([[130, 80], [580, 95], [645, 620], [55, 635]], dtype=np.float32)
    h_mat = cv2.getPerspectiveTransform(src_quad, dst_quad)
    tilted = cv2.warpPerspective(base, h_mat, (700, 700), borderValue=(40, 70, 30))

    img_path = _save_png(tmp_path / "tilted_mat.png", tilted)
    metrics = estimate_mat_grid_and_tilt(
        type("D", (), {"cv2": cv2, "np": np, "pil_image": None})(), tilted
    )
    assert metrics.tilt_deg > 5.0

    traced = trace_orthographic_image(
        img_path,
        mat_corners_px=[(float(p[0]), float(p[1])) for p in dst_quad],
        mat_size_mm=(60.0, 60.0),
        caliper_bbox_mm=(24.0, 18.0),
    )
    assert traced.rectified is True
    assert traced.bbox_error_mm is not None
    assert traced.bbox_error_mm[0] <= 0.1
    assert traced.bbox_error_mm[1] <= 0.1


def test_extract_ortho_keyframes_filters_blur_and_tilted_frames(tmp_path: Path) -> None:
    """Synthesize a video mixing blurry frames, >15 deg tilted frames, and sharp <5 deg ortho frames."""
    ortho = _draw_cutting_mat(width=480, height=360, grid_px=60)
    _draw_rounded_rect_part(ortho, center_xy=(240.0, 180.0), width_px=140.0, height_px=110.0, radius_px=16.0)

    blurry = cv2.GaussianBlur(ortho, (25, 25), 10.0)

    src_q = np.array([[30, 30], [450, 30], [450, 330], [30, 330]], dtype=np.float32)
    dst_q = np.array([[105, 40], [375, 50], [455, 320], [25, 315]], dtype=np.float32)
    h_tilt = cv2.getPerspectiveTransform(src_q, dst_q)
    tilted = cv2.warpPerspective(ortho, h_tilt, (480, 360), borderValue=(35, 60, 25))

    video_path = tmp_path / "orbit_test.mp4"
    writer = cv2.VideoWriter(str(video_path), cv2.VideoWriter_fourcc(*"mp4v"), 10.0, (480, 360))
    assert writer.isOpened()
    # 0.0s..0.4s blurry, 0.5s..0.9s tilted (>5 deg), 1.0s..1.4s sharp ortho (<5 deg)
    for _ in range(5):
        writer.write(blurry)
    for _ in range(5):
        writer.write(tilted)
    for _ in range(5):
        writer.write(ortho)
    writer.release()

    out_dir = tmp_path / "keyframes_auto"
    frames = extract_ortho_keyframes(video_path, out_dir, max_frames=3, min_sharpness=25.0, max_tilt_deg=5.0)
    assert len(frames) >= 1
    for kf in frames:
        assert Path(kf.path).is_file()
        assert kf.tilt_deg < 5.0
        assert kf.timestamp_s >= 0.9  # strictly selected from the sharp ortho segment

    # Guided extraction with keyframe_hints
    out_guided = tmp_path / "keyframes_guided"
    guided = extract_ortho_keyframes(
        video_path,
        out_guided,
        keyframe_hints=[KeyframeHint(part_id="c_1", view="top", timestamp_s=1.2)],
        max_frames=2,
        min_sharpness=25.0,
        max_tilt_deg=5.0,
    )
    assert len(guided) == 1
    assert guided[0].part_id == "c_1"
    assert guided[0].view == "top"
    assert guided[0].tilt_deg < 5.0


def test_missing_optional_deps_return_capability_unavailable(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    store = LocalWorkspaceStore(tmp_path)
    engine = ReverseExtEngine(store)

    real_import = importlib.import_module

    def _fake_import_no_cv(name: str, package: str | None = None) -> Any:
        if name in ("cv2", "PIL.Image", "numpy"):
            raise ModuleNotFoundError(f"No module named {name!r}")
        return real_import(name, package)

    monkeypatch.setattr(importlib, "import_module", _fake_import_no_cv)
    with pytest.raises(CreoV2Error) as exc_cv:
        engine.image_trace({"image_path": str(tmp_path / "dummy.png"), "caliper_bbox_mm": [20.0, 20.0]})
    assert exc_cv.value.error.code == ErrorCode.CAPABILITY_UNAVAILABLE
    assert "pip install" in (exc_cv.value.error.fix_hint or "")
    assert "opencv-python-headless" in (exc_cv.value.error.fix_hint or "")

    # Also verify mesh_align / mesh_slice lazy missing dependency error
    def _fake_import_no_mesh(name: str, package: str | None = None) -> Any:
        if name in ("trimesh", "scipy"):
            raise ModuleNotFoundError(f"No module named {name!r}")
        return real_import(name, package)

    monkeypatch.setattr(importlib, "import_module", _fake_import_no_mesh)
    for mode_fn in (engine.mesh_align, engine.mesh_slice):
        with pytest.raises(CreoV2Error) as exc_mesh:
            mode_fn({"mesh_path": "part.stl"})
        assert exc_mesh.value.error.code == ErrorCode.CAPABILITY_UNAVAILABLE
        assert "pip install" in (exc_mesh.value.error.fix_hint or "")
        env = exc_mesh.value.to_envelope()
        assert len(json.dumps(env, ensure_ascii=False).encode("utf-8")) <= 1536


def test_image_trace_spline_bottom_left_auto_rectify_errors_and_size_limit(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Cover freeform spline fitting, bottom_left origin, auto rectification, validation errors, and 512MB ffmpeg limit."""
    import shutil
    import subprocess

    from creo_v2.adapters.reverse_ext.image_trace import ensure_media_within_size_limit

    # 1) Freeform S-inflection streamline contour -> exercises spline fitting & bottom_left origin
    img = _draw_cutting_mat(width=700, height=700, grid_px=100)
    angles = np.linspace(0, 2 * np.pi, 400, endpoint=False)
    xs = 350.0 + 210.0 * np.cos(angles)
    ys = 350.0 + 75.0 * np.sin(angles) + 45.0 * np.sin(2.0 * angles)
    pts = np.stack([xs, ys], axis=1).astype(np.int32)
    cv2.fillPoly(img, [pts], (235, 225, 215))
    wavy_path = _save_png(tmp_path / "wavy_shell.png", img)

    traced = trace_orthographic_image(
        wavy_path,
        caliper_bbox_mm=(42.0, 24.0),
        origin="bottom_left",
        part_id="wavy_1",
        fit_tol_mm=0.04,
    )
    assert traced.entity_counts["spline"] >= 1
    assert traced.bbox_error_mm is not None and traced.bbox_error_mm[0] <= 0.1

    # 2) Engine relative path + long sketch_yaml artifact archival + validation errors
    store = LocalWorkspaceStore(tmp_path)
    engine = ReverseExtEngine(store)
    res_rel = engine.image_trace(
        {"image_path": "wavy_shell.png", "caliper_bbox_mm": [30.0, 30.0], "part_id": "wavy_1"}
    )
    assert res_rel.ok is True
    assert res_rel.sketch_yaml is not None and "spline" in res_rel.sketch_yaml

    # Auto perspective rectification without mat_corners_px (slight tilt >= 0.8 deg)
    base = _draw_cutting_mat(width=600, height=600, grid_px=80)
    _draw_rounded_rect_part(base, center_xy=(300.0, 300.0), width_px=200.0, height_px=160.0, radius_px=20.0)
    src_q = np.array([[0, 0], [599, 0], [599, 599], [0, 599]], dtype=np.float32)
    dst_q = np.array([[20, 10], [575, 18], [592, 588], [8, 590]], dtype=np.float32)
    slightly_tilted = cv2.warpPerspective(base, cv2.getPerspectiveTransform(src_q, dst_q), (600, 600), borderValue=(58, 102, 42))
    tilt_path = _save_png(tmp_path / "slight_tilt.png", slightly_tilted)
    auto_traced = trace_orthographic_image(tilt_path, caliper_bbox_mm=(20.0, 16.0))
    assert auto_traced.bbox_error_mm is not None and auto_traced.bbox_error_mm[0] <= 0.1

    # 3) Error branches: invalid origin, non-positive bbox, missing/corrupt image, blank image no grid/contour
    with pytest.raises(CreoV2Error):
        trace_orthographic_image(wavy_path, origin="top_right")
    with pytest.raises(CreoV2Error):
        trace_orthographic_image(wavy_path, caliper_bbox_mm=(0.0, 10.0))
    with pytest.raises(CreoV2Error):
        trace_orthographic_image(tmp_path / "absent.png", caliper_bbox_mm=(10.0, 10.0))
    bad_img = tmp_path / "corrupt.png"
    bad_img.write_bytes(b"not-an-image")
    with pytest.raises(CreoV2Error):
        trace_orthographic_image(bad_img, caliper_bbox_mm=(10.0, 10.0))
    blank = _save_png(tmp_path / "blank.png", np.full((300, 300, 3), (60, 100, 45), dtype=np.uint8))
    with pytest.raises(CreoV2Error):
        trace_orthographic_image(blank, caliper_bbox_mm=(10.0, 10.0))
    # Plain background with foreground but no grid & no caliper_bbox_mm -> cannot determine scale
    no_grid = np.full((300, 300, 3), (60, 100, 45), dtype=np.uint8)
    cv2.rectangle(no_grid, (80, 80), (220, 220), (240, 240, 240), -1)
    no_grid_path = _save_png(tmp_path / "no_grid.png", no_grid)
    with pytest.raises(CreoV2Error):
        trace_orthographic_image(no_grid_path)
    with pytest.raises(CreoV2Error):
        engine.image_trace({})
    with pytest.raises(CreoV2Error):
        engine.image_trace({"image_path": "wavy_shell.png", "caliper_bbox_mm": [10.0]})
    with pytest.raises(CreoV2Error):
        extract_ortho_keyframes(tmp_path / "no_video.mp4", tmp_path / "out")

    # 4) Oversize media > 512MB check (no ffmpeg -> VALIDATION_ERROR; with mocked ffmpeg -> compresses)
    big_stub = tmp_path / "huge.mp4"
    big_stub.write_bytes(b"0" * 1024)
    monkeypatch.setattr(shutil, "which", lambda _cmd: None)
    with pytest.raises(CreoV2Error) as exc_big:
        ensure_media_within_size_limit(big_stub, max_bytes=100, temp_dir=tmp_path / "tc")
    assert exc_big.value.error.code == ErrorCode.VALIDATION_ERROR

    monkeypatch.setattr(shutil, "which", lambda cmd: "ffmpeg.exe" if cmd == "ffmpeg" else None)

    def _fake_ffmpeg(cmd: list[str], **_kwargs: Any) -> subprocess.CompletedProcess[str]:
        Path(cmd[-1]).write_bytes(b"small")
        return subprocess.CompletedProcess(cmd, 0, "", "")

    monkeypatch.setattr(subprocess, "run", _fake_ffmpeg)
    compressed = ensure_media_within_size_limit(big_stub, max_bytes=100, temp_dir=tmp_path / "tc")
    assert compressed.is_file() and compressed.stat().st_size <= 100

    with pytest.raises(CreoV2Error):
        engine.mesh_align({"mesh_path": "missing.stl"})
    with pytest.raises(CreoV2Error):
        engine.mesh_align({})
