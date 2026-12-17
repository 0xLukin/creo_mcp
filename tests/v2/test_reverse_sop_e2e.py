"""End-to-end offline drill of the 5-Step Zero-CAD Reverse-Engineering SOP.

Walks through a full asymmetric toy shell workflow without Creo:
  Step 1A/1B: video_ingest(auto -> 0.114.0 fallback_required -> paste) + <5 deg ortho keyframe extraction
  Step 1C/2 : factory_package hard block -> image_trace(caliper_bbox_mm) <=0.1mm -> 1-min L1_HARD promotion
  Step 3/4  : Dual-route plastic macro compilation against verified skeleton + <150KB DFM heatmap
  Step 5    : Spoken SLA try-fit fit_feedback -> atomic skeleton update -> executable batch creo_model YAML -> ready for factory_package
"""

from __future__ import annotations

import json
import subprocess
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pytest
import trimesh
import yaml

from creo_v2.adapters.reverse_ext import (
    CodexCliConfig,
    MultiBackendMediaAnalyzer,
    create_dfm_heatmap_renderer,
    create_reverse_engine,
)
from creo_v2.adapters.workspace import LocalWorkspaceStore
from creo_v2.application.job_manager import JobManager
from creo_v2.application.reverse_service import ReverseService
from creo_v2.compiler import compile_model_plan
from creo_v2.domain.dfm_rules import DfmFinding, DfmSeverity, MoldComplexityEstimate
from creo_v2.domain.reverse import AnomalyCode, DimensionSource
from creo_v2.ports.dfm_heatmap import (
    DFM_FLAG_DRAFT_FAIL,
    DFM_FLAG_HOTSPOT,
    DfmHeatmapRequest,
    DfmMeshScalars,
)


def _synthesize_parallax_mat_frame(width: int = 500, height: int = 440, grid_px: int = 60) -> np.ndarray:
    """Create a sharp 0-tilt cutting-mat frame with a 26.8x31.1mm rounded shell magnified +12.5% by 28mm height parallax."""
    img = np.full((height, width, 3), (58, 102, 42), dtype=np.uint8)
    for x in range(grid_px // 2, width, grid_px):
        cv2.line(img, (x, 0), (x, height - 1), (215, 225, 215), 1, lineType=cv2.LINE_AA)
    for y in range(grid_px // 2, height, grid_px):
        cv2.line(img, (0, y), (width - 1, y), (215, 225, 215), 1, lineType=cv2.LINE_AA)

    # 6 px/mm at mat z=0; +12.5% height parallax makes 26.8x31.1mm appear ~181x210px
    w_px, h_px, r = int(round(26.8 * 6.0 * 1.125)), int(round(31.1 * 6.0 * 1.125)), 20
    cx, cy = width // 2, height // 2
    x0, y0, x1, y1 = cx - w_px // 2, cy - h_px // 2, cx + w_px // 2, cy + h_px // 2
    col = (232, 234, 238)
    cv2.rectangle(img, (x0 + r, y0), (x1 - r, y1), col, thickness=-1)
    cv2.rectangle(img, (x0, y0 + r), (x1, y1 - r), col, thickness=-1)
    for px, py in ((x0 + r, y0 + r), (x1 - r, y0 + r), (x1 - r, y1 - r), (x0 + r, y1 - r)):
        cv2.circle(img, (px, py), r, col, thickness=-1, lineType=cv2.LINE_AA)
    return img


def _make_orbit_mp4(path: Path, ortho_frame: np.ndarray) -> Path:
    h, w = ortho_frame.shape[:2]
    blurry = cv2.GaussianBlur(ortho_frame, (21, 21), 9.0)
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), 10.0, (w, h))
    assert writer.isOpened()
    for _ in range(3):
        writer.write(blurry)
    for _ in range(5):
        writer.write(ortho_frame)
    writer.release()
    return path


def _make_fake_0_114_analyzer(tmp_path: Path) -> MultiBackendMediaAnalyzer:
    npm_dir = tmp_path / "npm_bin"
    js_path = npm_dir / "node_modules" / "@openai" / "codex" / "bin" / "codex.js"
    js_path.parent.mkdir(parents=True, exist_ok=True)
    js_path.write_text("// stub\n", encoding="utf-8")
    (npm_dir / "node.exe").write_bytes(b"stub")
    shim = npm_dir / "codex.cmd"
    shim.write_text('@ECHO off\n"%~dp0\\node.exe" "%~dp0\\node_modules\\@openai\\codex\\bin\\codex.js" %*\n', encoding="utf-8")

    def _fake_run(cmd: list[str], **_kw: Any) -> subprocess.CompletedProcess[str]:
        if "--version" in cmd:
            return subprocess.CompletedProcess(cmd, 0, "codex-cli 0.114.0\n", "")
        return subprocess.CompletedProcess(cmd, 0, "  -i, --image <FILE>...\n", "")

    return MultiBackendMediaAnalyzer(config=CodexCliConfig(codex_bin=str(shim)), run_cmd_fn=_fake_run)


def test_five_step_zero_cad_sop_end_to_end_offline(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Full 5-step SOP drill: auto->paste fallback, ortho trace <=0.1mm, L1_HARD gate, macro compile, DFM heatmap, fit_feedback."""
    monkeypatch.setenv("OPENAI_API_KEY", "sk-must-never-be-called-by-auto")

    store = LocalWorkspaceStore(tmp_path)
    analyzer = _make_fake_0_114_analyzer(tmp_path)
    engine = create_reverse_engine(store, media_analyzer=analyzer)
    reverse_svc = ReverseService(engine, JobManager(default_sync_budget_s=10.0), sync_budget_s=10.0)

    # ── Step 1A/1B: Teardown + 10s orbit video -> auto safely falls back to zero-fee paste ──
    ortho_img = _synthesize_parallax_mat_frame()
    orbit_mp4 = _make_orbit_mp4(tmp_path / "c1_orbit.mp4", ortho_img)

    step1_auto = reverse_svc.run(
        mode="video_ingest",
        inputs={"backend": "auto", "media_paths": [str(orbit_mp4)]},
    )
    assert step1_auto["ok"] is True
    assert step1_auto["status"] == "fallback_required"
    assert step1_auto["fallback_backend"] == "paste"
    assert step1_auto["fallback_reason"] == "CODEX_CLI_OUTDATED"
    assert step1_auto["prompt_resource"] == "creo://guide/astra_prompt"
    assert len(json.dumps(step1_auto, ensure_ascii=False).encode("utf-8")) <= 1536

    # User pastes ChatGPT Work web response (with chatter + fenced JSON) + local orbit video
    pasted = """分析完成，以下是结构化逆向草稿：
```json
{
  "schema_version": "1.0",
  "product_name": "demo_product_sop",
  "parts": [
    {"part_id": "c_1", "display_name": "左公壳", "material": "ABS", "bbox_mm": [26.8, 31.1, 28.2], "nominal_wall_mm": 1.4},
    {"part_id": "c_1_1", "display_name": "右母壳", "material": "ABS", "symmetry_pair_of": "c_1", "asymmetry_notes": "左公右母非完全对称", "bbox_mm": [23.5, 31.1, 28.2], "nominal_wall_mm": 1.4}
  ],
  "dimensions": {
    "c1_len_x": {"value_mm": 26.8, "source": "audio_spoken", "audio_value_mm": 26.0, "screen_value_mm": 26.82, "evidence_ts": "00:42.5", "criticality": "envelope", "part_id": "c_1"},
    "c1_wall_t": {"value_mm": 14.0, "source": "audio_spoken", "evidence_ts": "00:48.0", "criticality": "wall_draft", "part_id": "c_1"},
    "c1_pin_dia": {"value_mm": 2.37, "source": "audio_spoken", "is_diameter": null, "evidence_ts": "00:52.0", "criticality": "critical_mating", "part_id": "c_1"},
    "c1_vis_h": {"value_mm": 29.0, "source": "astra_vision", "evidence_ts": "00:58.0", "criticality": "envelope", "part_id": "c_1"}
  },
  "mating_pairs": [
    {"pair_id": "pin_fl", "fit_category": "locating_pin", "male_part": "c_1", "female_part": "c_1_1", "nominal_diameter_mm": 3.0, "center_xyz_mm": [10.0, 8.0, 0.0]},
    {"pair_id": "lip_main", "fit_category": "shell_lip_groove", "male_part": "c_1", "female_part": "c_1_1", "nominal_diameter_mm": 24.0, "center_xyz_mm": [0.0, 0.0, 0.0]}
  ],
  "keyframe_hints": [
    {"part_id": "c_1", "view": "top", "timestamp_s": 0.5}
  ],
  "audio_track_analyzed": true
}
```
请先核销清单再建终模。
"""
    step1_paste = reverse_svc.run(
        mode="video_ingest",
        inputs={
            "backend": "paste",
            "raw_payload": pasted,
            "orbit_video_path": str(orbit_mp4),
            "extract_ortho_frames": True,
        },
    )
    assert step1_paste["ok"] is True and step1_paste["status"] == "ok"
    assert len(step1_paste["ortho_keyframes"]) >= 1
    assert len(json.dumps(step1_paste, ensure_ascii=False).encode("utf-8")) <= 1536
    ortho_frame_path = tmp_path / step1_paste["ortho_keyframes"][0]
    assert ortho_frame_path.is_file()

    # Verify 3 anomalies were caught & factory_package is strictly HARD-BLOCKED before verification
    skel_draft = store.load_skeleton()
    anom_codes = {a.code for a in skel_draft.anomalies}
    assert {AnomalyCode.AUDIO_VISION_MISMATCH, AnomalyCode.SANITY_OUTLIER, AnomalyCode.DIAMETER_RADIUS_AMBIGUITY} <= anom_codes
    can_export_before, blockers_before = skel_draft.can_export_factory_package()
    assert can_export_before is False
    assert "c1_wall_t" in blockers_before and "mating_pair:pin_fl" in blockers_before

    # ── Step 1C: Parallax-free image_trace on the extracted ortho keyframe anchored to caliper_bbox_mm ──
    step1c_trace = reverse_svc.run(
        mode="image_trace",
        inputs={
            "image_path": str(ortho_frame_path),
            "caliper_bbox_mm": [26.8, 31.1],
            "grid_spacing_mm": 10.0,
            "part_id": "c_1",
            "save_to_skeleton": True,
        },
    )
    assert step1c_trace["ok"] is True
    assert step1c_trace["summary"]["bbox_error_mm"][0] <= 0.1
    assert step1c_trace["summary"]["bbox_error_mm"][1] <= 0.1
    assert step1c_trace["summary"]["parallax_correction_pct"][0] > 6.0
    sketch_doc = yaml.safe_load(step1c_trace["sketch_yaml"])["sketch_profile"]
    assert sketch_doc["closed"] is True and sketch_doc["units"] == "mm"

    # ── Step 2: 1-minute critical checklist verification -> promote all to L1_HARD (1:1 nominal) ──
    step2_verify = reverse_svc.run(
        mode="caliper_blueprint",
        inputs={
            "source_is_molded_sample": True,
            "verify_dimensions": {
                "c1_len_x": 26.82,
                "c1_wall_t": 1.42,
                "c1_pin_dia": {"value_mm": 2.94, "is_diameter": True},
                "c1_vis_h": 28.18,
            },
            "confirm_mating_pairs": ["pin_fl", "lip_main"],
        },
    )
    assert step2_verify["ok"] is True
    assert step2_verify["summary"]["factory_package_ready"] is True
    skel_verified = store.load_skeleton()
    assert skel_verified.dimensions["c1_pin_dia"].value_mm == pytest.approx(3.0)
    assert skel_verified.dimensions["c1_wall_t"].value_mm == pytest.approx(1.4)
    assert skel_verified.can_export_factory_package() == (True, [])

    # Monotonic guard: re-ingesting noisy astra_vision paste NEVER overwrites verified L1_HARD values
    noisy_reingest = json.dumps(
        {"product_name": "demo_product_sop", "dimensions": {"c1_wall_t": {"value_mm": 2.9, "source": "astra_vision"}}}
    )
    reverse_svc.run(mode="video_ingest", inputs={"backend": "paste", "raw_payload": noisy_reingest, "extract_ortho_frames": False})
    assert store.load_skeleton().dimensions["c1_wall_t"].value_mm == pytest.approx(1.4)
    assert store.load_skeleton().dimensions["c1_wall_t"].source == DimensionSource.CALIPER

    # ── Step 3/4: Compile Route-A thin_shell + skeleton-synced plastic macros + DFM heatmap ──
    shell_ops = [
        {"op": "extrude", "label": "main_solid", "depth_mm": 28.2},
        {"op": "split_body", "label": "split_lr", "split_plane": "RIGHT"},
        {"op": "draft", "label": "outer_draft", "angle_deg": 1.5},
        {"op": "round", "label": "outer_r", "radius_mm": 2.0},
        {"op": "shell", "label": "open_shell", "thickness_mm": 1.4, "open_faces": [{"select": "face", "where": {"feature": "@main_solid", "role": "bottom"}}]},
        {"op": "macro:mating_half", "label": "pin_fl_m", "pair_id": "pin_fl", "side": "male"},
        {"op": "macro:lip_groove", "label": "lip_m", "side": "lip", "wall_t_mm": 1.4},
    ]
    compiled = compile_model_plan(shell_ops, part_profile="thin_shell", create=True, skeleton=skel_verified)
    assert compiled.process_report.detected_route == "route_a_split_then_open_shell"
    assert compiled.macros_lowered == 2

    box = trimesh.creation.box(extents=[26.8, 31.1, 28.2]).subdivide()
    hm = create_dfm_heatmap_renderer().render_heatmap(
        DfmHeatmapRequest(
            model_name="c_1",
            nominal_wall_mm=1.4,
            mesh=DfmMeshScalars(
                vertices=box.vertices.tolist(),
                triangles=box.faces.tolist(),
                tri_normals=box.face_normals.tolist(),
                tri_flags=[DFM_FLAG_DRAFT_FAIL if i == 0 else (DFM_FLAG_HOTSPOT if i == 1 else 0) for i in range(len(box.faces))],
            ),
            findings=[DfmFinding(category="low_draft", severity=DfmSeverity.FAIL, message="0 deg", measured_value=0.0, limit_value=1.0, anchor_point=(13.4, 0.0, 0.0))],
            complexity=MoldComplexityEstimate(dead_undercut_faces=1, hotspot_zones=1),
        )
    )
    assert len(hm.image_bytes) <= 150 * 1024 and hm.elapsed_ms < 500

    # ── Step 5: SLA prototype try-fit feedback -> update skeleton + batch creo_model YAML -> ready for factory_package ──
    step5_fb = reverse_svc.run(
        mode="fit_feedback",
        inputs={"feedback_text": "前左定位销偏紧 0.05mm，止口偏松 0.02mm"},
    )
    assert step5_fb["ok"] is True
    assert step5_fb["summary"]["adjusted_count"] == 2
    assert len(json.dumps(step5_fb, ensure_ascii=False).encode("utf-8")) <= 1536

    skel_final = store.load_skeleton()
    assert skel_final.mating_pairs["pin_fl"].radial_clearance_mm == pytest.approx(0.11)
    assert skel_final.mating_pairs["lip_main"].radial_clearance_mm == pytest.approx(0.06)
    assert skel_final.can_export_factory_package() == (True, [])

    art = json.loads((tmp_path / step5_fb["ingest_artifact_path"]).read_text(encoding="utf-8"))
    batch_calls = yaml.safe_load(art["plan_yaml"])["fit_feedback_plan"]["batch_creo_model_calls"]
    assert len(batch_calls) == 2
    for call in batch_calls:
        recompiled = compile_model_plan(call["ops"], part_profile="raw", create=False, skeleton=skel_final)
        assert recompiled.macros_lowered == 0
        assert all(op.op == "modify_dim" for op in recompiled.ops)
