"""Offline tests for zero-extra-fee video_ingest: auto no-paid-API, 0.114.0 fallback, paste + ortho frames, cross-volume staging, security."""

from __future__ import annotations

import json
import subprocess
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pytest

from creo_v2.adapters.reverse_ext import (
    CodexCliConfig,
    MultiBackendMediaAnalyzer,
    ReadOnlyStagingArea,
    ReverseExtEngine,
    build_minimal_env,
    create_reverse_engine,
    parse_untrusted_payload,
    resolve_codex_invocation,
    validate_media_path,
)
from creo_v2.adapters.workspace import LocalWorkspaceStore
from creo_v2.application.job_manager import JobManager
from creo_v2.application.reverse_service import ReverseService
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.reverse import (
    AnomalyCode,
    DimensionCriticality,
    DimensionProvenance,
    DimensionSource,
    VideoIngestDraft,
)
from creo_v2.ports.media import (
    MediaAnalysisPort,
    MediaAnalysisRequest,
    MediaBackendName,
    MediaBackendStatus,
    ProgressCallback,
    RawMediaOutput,
)


class FakeMediaAnalyzer(MediaAnalysisPort):
    """Deterministic fake implementing MediaAnalysisPort for fast CI verification."""

    def __init__(self, output: RawMediaOutput) -> None:
        self.output = output
        self.requests: list[MediaAnalysisRequest] = []
        self.api_called = False

    def probe(self, backend: MediaBackendName = "auto") -> MediaBackendStatus:
        return MediaBackendStatus(backend=backend, available=True, supports_video=False, supports_images=True)

    def analyze(
        self,
        request: MediaAnalysisRequest,
        *,
        progress_cb: ProgressCallback | None = None,
    ) -> RawMediaOutput:
        if request.backend == "api":
            self.api_called = True
        self.requests.append(request)
        if progress_cb:
            progress_cb("analyzing", 0.5)
        return self.output


def _make_sample_video(path: Path) -> Path:
    """Create a tiny valid MP4 video with crisp cutting-mat ortho frames for paste keyframe tests."""
    img = np.full((240, 320, 3), (58, 102, 42), dtype=np.uint8)
    for x in range(30, 320, 60):
        cv2.line(img, (x, 0), (x, 239), (220, 230, 220), 1)
    for y in range(30, 240, 60):
        cv2.line(img, (0, y), (319, y), (220, 230, 220), 1)
    cv2.rectangle(img, (100, 70), (220, 170), (235, 235, 240), thickness=-1)

    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), 10.0, (320, 240))
    assert writer.isOpened()
    for _ in range(6):
        writer.write(img)
    writer.release()
    return path


def _make_fake_codex_shim(tmp_path: Path) -> tuple[Path, Path, Path]:
    npm_dir = tmp_path / "npm_bin"
    js_path = npm_dir / "node_modules" / "@openai" / "codex" / "bin" / "codex.js"
    js_path.parent.mkdir(parents=True, exist_ok=True)
    js_path.write_text("// fake codex js\n", encoding="utf-8")
    node_exe = npm_dir / "node.exe"
    node_exe.write_bytes(b"fake")
    cmd_shim = npm_dir / "codex.cmd"
    cmd_shim.write_text(
        '@ECHO off\n"%~dp0\\node.exe" "%~dp0\\node_modules\\@openai\\codex\\bin\\codex.js" %*\n',
        encoding="utf-8",
    )
    return cmd_shim, node_exe, js_path


def test_resolve_codex_shim_direct_node_no_shell(tmp_path: Path) -> None:
    cmd_shim, node_exe, js_path = _make_fake_codex_shim(tmp_path)
    resolved = resolve_codex_invocation(str(cmd_shim))
    assert resolved == [str(node_exe), str(js_path)]
    assert not any(tok.lower().endswith((".cmd", ".ps1", "cmd.exe")) for tok in resolved)


def test_auto_never_calls_paid_api_and_0_114_video_falls_back_to_paste(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Iron law: even with OPENAI_API_KEY set, auto NEVER calls paid api; 0.114.0 video returns fallback_required."""
    monkeypatch.setenv("OPENAI_API_KEY", "sk-test-must-never-be-used-by-auto")
    cmd_shim, _, _ = _make_fake_codex_shim(tmp_path)
    video = tmp_path / "teardown.mp4"
    video.write_bytes(b"\x00\x00\x00\x18ftypmp42")

    api_invoked = False

    def _forbid_api(_req: MediaAnalysisRequest, _frames: list[str]) -> tuple[str, dict[str, Any]]:
        nonlocal api_invoked
        api_invoked = True
        return ("{}", {})

    def _fake_run(cmd: list[str], **_kwargs: Any) -> subprocess.CompletedProcess[str]:
        if "--version" in cmd:
            return subprocess.CompletedProcess(cmd, 0, "codex-cli 0.114.0\n", "")
        if "--help" in cmd:
            return subprocess.CompletedProcess(
                cmd, 0, "Options:\n  -i, --image <FILE>...\n  -m, --model <MODEL>\n", ""
            )
        raise AssertionError(f"Unexpected command: {cmd}")

    analyzer = MultiBackendMediaAnalyzer(
        config=CodexCliConfig(codex_bin=str(cmd_shim)),
        run_cmd_fn=_fake_run,
        api_caller=_forbid_api,
    )
    probe = analyzer.probe("codex_cli")
    assert probe.available is True
    assert probe.version == "0.114.0"
    assert probe.supports_images is True
    assert probe.supports_video is False
    assert probe.fallback_reason == "CODEX_CLI_OUTDATED"

    store = LocalWorkspaceStore(tmp_path)
    engine = create_reverse_engine(store, media_analyzer=analyzer)
    res = engine.video_ingest({"backend": "auto", "media_paths": [str(video)]})

    assert api_invoked is False
    assert res.ok is True
    assert res.status == "fallback_required"
    compact = res.to_compact_dict()
    assert compact["status"] == "fallback_required"
    assert compact["fallback_backend"] == "paste"
    assert compact["fallback_reason"] == "CODEX_CLI_OUTDATED"
    assert compact["prompt_resource"] == "creo://guide/astra_prompt"
    assert "npm i -g @openai/codex@latest" in compact["upgrade_cmd"]
    assert len(json.dumps(compact, ensure_ascii=False).encode("utf-8")) <= 1536

    # Explicit backend="codex_cli" raises canonical CAPABILITY_UNAVAILABLE
    with pytest.raises(CreoV2Error) as exc_explicit:
        engine.video_ingest({"backend": "codex_cli", "media_paths": [str(video)]})
    assert exc_explicit.value.error.code == ErrorCode.CAPABILITY_UNAVAILABLE
    assert api_invoked is False


def test_codex_cli_image_execution_env_allowlist_and_timeout_fallback(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("OPENAI_API_KEY", "sk-secret-must-not-leak")
    monkeypatch.setenv("CODEX_PROFILE", "toy_re")
    env = build_minimal_env()
    assert "OPENAI_API_KEY" not in env
    assert env.get("CODEX_PROFILE") == "toy_re"

    cmd_shim, node_exe, js_path = _make_fake_codex_shim(tmp_path)
    img_file = tmp_path / "photo.png"
    img_file.write_bytes(b"\x89PNG\r\n\x1a\n")

    def _fake_run(cmd: list[str], **_kwargs: Any) -> subprocess.CompletedProcess[str]:
        if "--version" in cmd:
            return subprocess.CompletedProcess(cmd, 0, "codex-cli 0.114.0\n", "")
        return subprocess.CompletedProcess(cmd, 0, "  -i, --image <FILE>...\n", "")

    captured_cmd: list[str] = []
    captured_env: dict[str, str] = {}
    captured_shell: bool | None = None

    class _FakeSuccessPopen:
        def __init__(self, cmd: list[str], **kwargs: Any) -> None:
            nonlocal captured_cmd, captured_env, captured_shell
            captured_cmd = list(cmd)
            captured_env = dict(kwargs.get("env") or {})
            captured_shell = kwargs.get("shell")
            self.returncode = 0
            self._out_path = Path(cmd[cmd.index("-o") + 1])

        def communicate(self, input: str | None = None, timeout: float | None = None) -> tuple[str, str]:
            assert input and "塑料玩具" in input
            payload = {
                "product_name": "q_tank_d",
                "dimensions": {
                    "c1_vis_w": {
                        "value_mm": 27.0,
                        "source": "astra_vision",
                        "evidence_ts": "00:05.0",
                    }
                },
            }
            self._out_path.write_text(json.dumps(payload), encoding="utf-8")
            return ("", "")

        def poll(self) -> int:
            return 0

        def kill(self) -> None:
            pass

    analyzer = MultiBackendMediaAnalyzer(
        config=CodexCliConfig(codex_bin=str(cmd_shim)),
        run_cmd_fn=_fake_run,
        popen_fn=_FakeSuccessPopen,  # type: ignore[arg-type]
    )
    out = analyzer.analyze(
        MediaAnalysisRequest(
            backend="auto",
            media_paths=[str(img_file)],
            workspace_root=str(tmp_path),
            extract_ortho_frames=False,
        )
    )
    assert out.status == "ok"
    assert out.backend_used == "codex_cli"
    assert captured_shell is False
    assert captured_cmd[:3] == [str(node_exe), str(js_path), "exec"]
    assert "-s" in captured_cmd and "read-only" in captured_cmd
    assert captured_cmd[-1] == "-"
    assert "OPENAI_API_KEY" not in captured_env
    # Staging directory must be completely cleaned up after run
    tmp_root = tmp_path / ".creo_v2" / "tmp"
    assert not tmp_root.exists() or list(tmp_root.iterdir()) == []

    # Timeout fallback in auto mode
    class _FakeTimeoutPopen(_FakeSuccessPopen):
        def communicate(self, input: str | None = None, timeout: float | None = None) -> tuple[str, str]:
            raise subprocess.TimeoutExpired(cmd="codex", timeout=timeout or 10)

    analyzer_timeout = MultiBackendMediaAnalyzer(
        config=CodexCliConfig(codex_bin=str(cmd_shim)),
        run_cmd_fn=_fake_run,
        popen_fn=_FakeTimeoutPopen,  # type: ignore[arg-type]
    )
    out_to = analyzer_timeout.analyze(
        MediaAnalysisRequest(
            backend="auto",
            media_paths=[str(img_file)],
            workspace_root=str(tmp_path),
            timeout_seconds=5,
            extract_ortho_frames=False,
        )
    )
    assert out_to.status == "fallback_required"
    assert out_to.fallback_reason == "CODEX_EXEC_TIMEOUT"
    assert not tmp_root.exists() or list(tmp_root.iterdir()) == []


def test_cross_volume_staging_winerror_17_fallback_and_cleanup(tmp_path: Path) -> None:
    """Simulate cross-drive WinError 17 (C:\\Downloads -> F:\\cad_workspace): falls back to copy and cleans up."""
    src = tmp_path / "external_download.mp4"
    src.write_bytes(b"video-content-bytes")

    def _raise_exdev(_src: Path, _dst: Path) -> None:
        err = OSError(17, "Invalid cross-device link")
        err.winerror = 17  # type: ignore[attr-defined]
        raise err

    staging_dir_ref: Path | None = None
    with pytest.raises(RuntimeError, match="simulated timeout"):
        with ReadOnlyStagingArea(tmp_path, link_fn=_raise_exdev) as staging:
            staging_dir_ref = staging.staging_dir
            staged, method = staging.stage_media(src, 0)
            assert method == "copy"
            assert staged.is_file()
            assert staged.read_bytes() == b"video-content-bytes"
            raise RuntimeError("simulated timeout")

    # Even after exception/timeout, read-only copied file & staging_dir must be completely removed
    assert staging_dir_ref is not None
    assert not staging_dir_ref.exists()


def test_paste_backend_strips_markdown_guards_l1_hard_and_extracts_ortho_frames(tmp_path: Path) -> None:
    store = LocalWorkspaceStore(tmp_path)
    engine = ReverseExtEngine(store)

    # Seed verified L1_HARD caliper dimension first
    engine.caliper_blueprint(
        {
            "dimensions": {
                "c1_len_x": {"value_mm": 26.8, "source": "caliper", "verified": True},
            }
        }
    )

    orbit_mp4 = _make_sample_video(tmp_path / "c1_orbit.mp4")
    # Simulate ChatGPT Work web response with Chinese chatter + fenced JSON block
    pasted_text = """好的，已为您完成 2 分钟拆机视频与口述卡尺记录解析：
```json
{
  "schema_version": "1.0",
  "product_name": "q_tank_d",
  "parts": [
    {"part_id": "c_1", "display_name": "左壳", "material": "ABS", "bbox_mm": [26.8, 31.1, 28.2]}
  ],
  "dimensions": {
    "c1_len_x": {
      "value_mm": 29.9,
      "source": "astra_vision",
      "evidence_ts": "00:15.0"
    },
    "c1_width_x": {
      "value_mm": 26.8,
      "source": "audio_spoken",
      "audio_value_mm": 26.0,
      "screen_value_mm": 26.82,
      "evidence_ts": "00:42.5",
      "part_id": "c_1"
    },
    "c1_wall_t": {
      "value_mm": 15.0,
      "source": "audio_spoken",
      "criticality": "wall_draft",
      "evidence_ts": "00:48.0",
      "part_id": "c_1"
    },
    "c1_pin_dia": {
      "value_mm": 2.37,
      "source": "audio_spoken",
      "criticality": "critical_mating",
      "is_diameter": null,
      "evidence_ts": "00:52.0",
      "part_id": "c_1"
    }
  },
  "keyframe_hints": [
    {"part_id": "c_1", "view": "top", "timestamp_s": 0.5}
  ],
  "audio_track_analyzed": true
}
```
请核对以上复核清单后再建模。
"""

    res = engine.video_ingest(
        {
            "backend": "paste",
            "raw_payload": pasted_text,
            "orbit_video_path": str(orbit_mp4),
            "extract_ortho_frames": True,
        }
    )
    assert res.ok is True
    assert res.status == "ok"
    assert res.summary["backend"] == "paste"
    assert res.summary["l1_protected"] == 1
    assert len(res.ortho_keyframes) >= 1
    assert (tmp_path / res.ortho_keyframes[0]).is_file()
    assert res.ingest_artifact_path is not None and (tmp_path / res.ingest_artifact_path).is_file()

    # L1_HARD dimension was NEVER overwritten
    skel = store.load_skeleton()
    assert skel.dimensions["c1_len_x"].value_mm == pytest.approx(26.8)
    assert skel.dimensions["c1_len_x"].source == DimensionSource.CALIPER

    # Anomalies detected and compact response stays within 1,536 bytes budget
    codes = {a.code for a in res.anomalies}
    assert AnomalyCode.AUDIO_VISION_MISMATCH in codes
    assert AnomalyCode.SANITY_OUTLIER in codes
    assert AnomalyCode.DIAMETER_RADIUS_AMBIGUITY in codes
    compact_bytes = len(json.dumps(res.to_compact_dict(), ensure_ascii=False).encode("utf-8"))
    assert compact_bytes <= 1536


def test_prompt_injection_and_unsafe_paths_rejected() -> None:
    # 1) Prompt injection trying to smuggle extra command fields fails Pydantic extra="forbid"
    malicious_payload = json.dumps(
        {
            "product_name": "toy",
            "creo_model": {"ops": [{"op": "delete_all"}]},
            "dimensions": {},
        }
    )
    with pytest.raises(CreoV2Error) as exc_inj:
        parse_untrusted_payload(malicious_payload)
    assert exc_inj.value.error.code == ErrorCode.VALIDATION_ERROR
    assert "extra" in exc_inj.value.error.message.lower() or "forbid" in exc_inj.value.error.message.lower()

    # 2) Illegal part_id path traversal rejected
    bad_part = json.dumps({"parts": [{"part_id": "../evil", "display_name": "pwn"}]})
    with pytest.raises(CreoV2Error) as exc_part:
        parse_untrusted_payload(bad_part)
    assert exc_part.value.error.code == ErrorCode.VALIDATION_ERROR

    # 3) Unsafe UNC, device, traversal, and disallowed extension paths rejected
    for bad_path in (
        r"\\server\share\video.mp4",
        r"\\.\COM1",
        "../escape.mp4",
        "payload.exe",
    ):
        with pytest.raises(CreoV2Error) as exc_path:
            validate_media_path(bad_path)
        assert exc_path.value.error.code == ErrorCode.VALIDATION_ERROR


def test_explicit_api_backend_honestly_declares_audio_track_false(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # Missing OPENAI_API_KEY -> CAPABILITY_UNAVAILABLE
    monkeypatch.delenv("OPENAI_API_KEY", raising=False)
    bare_analyzer = MultiBackendMediaAnalyzer()
    with pytest.raises(CreoV2Error) as exc_key:
        bare_analyzer.analyze(MediaAnalysisRequest(backend="api", media_paths=["a.mp4"]))
    assert exc_key.value.error.code == ErrorCode.CAPABILITY_UNAVAILABLE

    # Explicit backend="api" with injected caller + synthetic video -> audio_track_analyzed MUST be False
    orbit_mp4 = _make_sample_video(tmp_path / "clip.mp4")

    def _fake_api_caller(_req: MediaAnalysisRequest, frames: list[str]) -> tuple[str, dict[str, Any]]:
        assert len(frames) >= 1
        # Even if upstream model claims audio_track_analyzed=True, adapter forces honest False
        body = json.dumps(
            {
                "product_name": "api_toy",
                "audio_track_analyzed": True,
                "dimensions": {
                    "c1_len_x": {
                        "value_mm": 27.2,
                        "source": "astra_vision",
                        "criticality": "envelope",
                    }
                },
            }
        )
        return (body, {"frames": len(frames)})

    analyzer = MultiBackendMediaAnalyzer(api_caller=_fake_api_caller)
    store = LocalWorkspaceStore(tmp_path)
    engine = create_reverse_engine(store, media_analyzer=analyzer)
    res = engine.video_ingest(
        {
            "backend": "api",
            "orbit_video_path": str(orbit_mp4),
            "extract_ortho_frames": True,
        }
    )
    assert res.ok is True
    assert res.summary["audio_track_analyzed"] is False
    assert any("audio_track_analyzed=false" in w for w in res.warnings)


def test_fake_media_analyzer_and_reverse_service_async_fallback_passthrough(tmp_path: Path) -> None:
    """Verify ReverseService + JobManager propagates fallback_required cleanly."""
    store = LocalWorkspaceStore(tmp_path)
    fake = FakeMediaAnalyzer(
        RawMediaOutput(
            status="fallback_required",
            backend_used="codex_cli",
            fallback_backend="paste",
            fallback_reason="MODEL_ROLLOUT_UNAVAILABLE",
            upgrade_cmd="npm i -g @openai/codex@latest",
            next_step="Switch to paste backend.",
        )
    )
    engine = create_reverse_engine(store, media_analyzer=fake)
    jobs = JobManager(default_sync_budget_s=5.0)
    svc = ReverseService(engine, jobs, sync_budget_s=5.0)
    out = svc.run(mode="video_ingest", inputs={"backend": "auto", "media_paths": ["dummy.mp4"]})
    assert out["status"] == "fallback_required"
    assert out["fallback_backend"] == "paste"
    assert out["fallback_reason"] == "MODEL_ROLLOUT_UNAVAILABLE"
    assert fake.api_called is False
    assert len(json.dumps(out, ensure_ascii=False).encode("utf-8")) <= 1536

    # Also verify FakeMediaAnalyzer success merge path
    ok_fake = FakeMediaAnalyzer(
        RawMediaOutput(
            status="ok",
            backend_used="codex_cli",
            draft=VideoIngestDraft(
                product_name="fake_ok",
                dimensions={
                    "part_w": DimensionProvenance(
                        value_mm=20.0,
                        source=DimensionSource.AUDIO_SPOKEN,
                        criticality=DimensionCriticality.ENVELOPE,
                    )
                },
            ),
            audio_track_analyzed=True,
        )
    )
    ok_engine = create_reverse_engine(store, media_analyzer=ok_fake)
    ok_out = ReverseService(ok_engine, jobs).run(
        mode="video_ingest", inputs={"backend": "auto", "media_paths": ["dummy.mp4"]}
    )
    assert ok_out["ok"] is True
    assert ok_out["summary"]["dims_added"] == 1


def test_video_ingest_probe_cache_rollout_errors_yaml_paste_and_job_object(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Cover probe branches, YAML paste, rollout/invalid-output fallbacks, and real Win32 Job Object kill."""
    import sys

    from creo_v2.adapters.reverse_ext.video_ingest import _ProcessTreeGuard

    # 1) Probe paste, api (with/without key), missing codex, and 60s probe cache
    monkeypatch.delenv("OPENAI_API_KEY", raising=False)
    missing_analyzer = MultiBackendMediaAnalyzer(which_fn=lambda _name: None)
    assert missing_analyzer.probe("paste").available is True
    assert missing_analyzer.probe("api").available is False
    monkeypatch.setenv("OPENAI_API_KEY", "sk-dummy")
    api_st = missing_analyzer.probe("api")
    assert api_st.backend == "api"

    st_miss = missing_analyzer.probe("codex_cli")
    assert st_miss.available is False and st_miss.fallback_reason == "CODEX_CLI_MISSING"
    # Second probe hits 60s cache
    assert missing_analyzer.probe("auto").fallback_reason == "CODEX_CLI_MISSING"

    # Missing codex in auto -> fallback_required; explicit codex_cli -> CAPABILITY_UNAVAILABLE
    img = tmp_path / "p.png"
    img.write_bytes(b"\x89PNG\r\n\x1a\n")
    fb_miss = missing_analyzer.analyze(MediaAnalysisRequest(backend="auto", media_paths=[str(img)]))
    assert fb_miss.status == "fallback_required" and fb_miss.fallback_reason == "CODEX_CLI_MISSING"
    with pytest.raises(CreoV2Error) as exc_miss:
        missing_analyzer.analyze(MediaAnalysisRequest(backend="codex_cli", media_paths=[str(img)]))
    assert exc_miss.value.error.code == ErrorCode.CAPABILITY_UNAVAILABLE

    # 2) YAML paste & raw JSON embedded in prose + auto routing raw_payload -> paste + >2MB rejection
    yaml_paste = "这是解析结果：\n```yaml\nproduct_name: yaml_toy\ndimensions:\n  d1:\n    value_mm: 12.5\n    source: audio_spoken\n```\n"
    draft_y, _ = parse_untrusted_payload(yaml_paste)
    assert draft_y.product_name == "yaml_toy"
    draft_prose, _ = parse_untrusted_payload('前文废话 {"product_name": "prose_toy", "dimensions": {}} 后文废话')
    assert draft_prose.product_name == "prose_toy"
    auto_paste_out = missing_analyzer.analyze(
        MediaAnalysisRequest(backend="auto", raw_payload=yaml_paste, extract_ortho_frames=False)
    )
    assert auto_paste_out.backend_used == "paste" and auto_paste_out.status == "ok"

    for bad_raw in ("", "   ", "not valid { json [", "a" * (2 * 1024 * 1024 + 10)):
        with pytest.raises(CreoV2Error):
            parse_untrusted_payload(bad_raw)
    with pytest.raises(CreoV2Error):
        missing_analyzer.analyze(MediaAnalysisRequest(backend="paste"))

    # 3) Rollout failure (#67375 / 403) and invalid JSON output in codex_cli -> fallback_required in auto
    cmd_shim, _, _ = _make_fake_codex_shim(tmp_path)

    def _run_ok(cmd: list[str], **_kw: Any) -> subprocess.CompletedProcess[str]:
        if "--version" in cmd:
            return subprocess.CompletedProcess(cmd, 0, "codex-cli 0.178.0\n", "")
        return subprocess.CompletedProcess(cmd, 0, "  -i, --image <FILE>\n  --video <FILE>\n", "")

    class _RolloutFailPopen:
        def __init__(self, *_a: Any, **_kw: Any) -> None:
            self.returncode = 1

        def communicate(self, **_kw: Any) -> tuple[str, str]:
            return ("", "Error 403: model rollout not enabled (#67375)")

        def poll(self) -> int:
            return 1

        def kill(self) -> None:
            pass

    rollout_analyzer = MultiBackendMediaAnalyzer(
        config=CodexCliConfig(codex_bin=str(cmd_shim)),
        run_cmd_fn=_run_ok,
        popen_fn=_RolloutFailPopen,  # type: ignore[arg-type]
    )
    out_r = rollout_analyzer.analyze(
        MediaAnalysisRequest(backend="auto", media_paths=[str(img)], workspace_root=str(tmp_path), extract_ortho_frames=False)
    )
    assert out_r.status == "fallback_required" and out_r.fallback_reason == "MODEL_ROLLOUT_UNAVAILABLE"

    class _BadOutputPopen(_RolloutFailPopen):
        def __init__(self, *_a: Any, **_kw: Any) -> None:
            self.returncode = 0

        def communicate(self, **_kw: Any) -> tuple[str, str]:
            return ('{"forbidden_extra_cmd": 1}', "")

    bad_out_analyzer = MultiBackendMediaAnalyzer(
        config=CodexCliConfig(codex_bin=str(cmd_shim)),
        run_cmd_fn=_run_ok,
        popen_fn=_BadOutputPopen,  # type: ignore[arg-type]
    )
    out_inv = bad_out_analyzer.analyze(
        MediaAnalysisRequest(backend="auto", media_paths=[str(img)], workspace_root=str(tmp_path), extract_ortho_frames=False)
    )
    assert out_inv.status == "fallback_required" and out_inv.fallback_reason == "CODEX_OUTPUT_INVALID"

    # 4) Native exe resolution & real Win32 Job Object process tree termination test
    exe_path = tmp_path / "codex.exe"
    exe_path.write_bytes(b"exe")
    assert resolve_codex_invocation(str(exe_path)) == [str(exe_path)]

    guard = _ProcessTreeGuard()
    child = subprocess.Popen(
        [sys.executable, "-S", "-c", "import time; time.sleep(10)"],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    guard.assign(child)
    guard.terminate_and_close(child)
    child.wait(timeout=5)
    assert child.poll() is not None

    # 5) Engine chain_checks & validation errors
    store = LocalWorkspaceStore(tmp_path)
    engine = ReverseExtEngine(store, media_analyzer=FakeMediaAnalyzer(RawMediaOutput(status="ok", backend_used="paste", draft=None)))
    with pytest.raises(CreoV2Error):
        engine.video_ingest({"backend": "paste"})
    with pytest.raises(CreoV2Error):
        engine.video_ingest({"backend": "invalid_backend"})
    with pytest.raises(CreoV2Error):
        validate_media_path("")
    with pytest.raises(CreoV2Error):
        validate_media_path("CON.mp4")
    with pytest.raises(CreoV2Error):
        validate_media_path(str(tmp_path / "missing_file.mp4"))
