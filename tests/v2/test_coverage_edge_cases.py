"""Comprehensive edge-case, Win32 Named Pipe loopback, and full-service branch coverage tests."""

from __future__ import annotations

import asyncio
import ctypes
import json
import os
import threading
import time
import uuid
from ctypes import wintypes
from pathlib import Path
from typing import Any

import pytest
from PIL import Image

from creo_v2.adapters.native_pipe import (
    FRAME_HEADER_SIZE,
    MAX_FRAME_BYTES,
    NativePipeCreoEngine,
    cross_process_mutex,
    decode_frame_header,
    decode_frame_payload,
    default_pipe_name,
    encode_frame,
    send_v2_frame_over_pipe,
)
from creo_v2.adapters.native_pipe.daemon_client import _build_creo_env
from creo_v2.adapters.workspace import LocalWorkspaceStore
from creo_v2.application import (
    ExportService,
    InspectService,
    JobManager,
    ModelTxService,
    RecoverService,
    RenderService,
    ReverseService,
)
from creo_v2.compiler import compile_model_plan
from creo_v2.domain import (
    CreoV2Error,
    DimensionCriticality,
    DimensionProvenance,
    DimensionSource,
    ErrorCode,
    GeometryFingerprint,
    LockState,
    MatingPairSpec,
    ModelRef,
    ModelSummary,
    SkeletonDocument,
    detect_dimension_anomalies,
    merge_dimension_monotonic,
    parse_selector,
    snap_to_nominal_mm,
)
from creo_v2.domain.tolerances import FitCategory
from creo_v2.mcp import build_container, create_mcp_server, get_guide_text
from creo_v2.ports import IdempotencyRecord, ModelIndexEntry, ReverseResult
from tests.v2.fakes import FakeCreoEngine, FakeReverseEngine


@pytest.mark.skipif(os.name != "nt", reason="Win32 Named Pipe loopback requires Windows")
def test_win32_overlapped_named_pipe_loopback_and_large_frame() -> None:
    """End-to-end Win32 OVERLAPPED Named Pipe roundtrip with a >64KB payload."""
    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    pipe_name = rf"\\.\pipe\creo_v2_ut_{uuid.uuid4().hex[:12]}"

    PIPE_ACCESS_DUPLEX = 0x00000003
    PIPE_TYPE_BYTE = 0x00000000
    PIPE_WAIT = 0x00000000
    INVALID_HANDLE = ctypes.c_void_p(-1).value

    k32.CreateNamedPipeW.restype = wintypes.HANDLE
    k32.CreateNamedPipeW.argtypes = (
        wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, wintypes.DWORD,
        wintypes.DWORD, wintypes.DWORD, wintypes.DWORD, wintypes.LPVOID,
    )
    k32.ConnectNamedPipe.argtypes = (wintypes.HANDLE, wintypes.LPVOID)
    k32.ConnectNamedPipe.restype = wintypes.BOOL
    k32.ReadFile.argtypes = (wintypes.HANDLE, wintypes.LPVOID, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), wintypes.LPVOID)
    k32.WriteFile.argtypes = (wintypes.HANDLE, wintypes.LPCVOID, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), wintypes.LPVOID)
    k32.FlushFileBuffers.argtypes = (wintypes.HANDLE,)
    k32.DisconnectNamedPipe.argtypes = (wintypes.HANDLE,)
    k32.CloseHandle.argtypes = (wintypes.HANDLE,)

    srv = k32.CreateNamedPipeW(pipe_name, PIPE_ACCESS_DUPLEX, PIPE_TYPE_BYTE | PIPE_WAIT, 1, 65536, 65536, 0, None)
    assert srv != INVALID_HANDLE

    server_err: list[str] = []

    def _read_exact(h: int, n: int) -> bytes:
        out = bytearray()
        while len(out) < n:
            buf = ctypes.create_string_buffer(min(n - len(out), 65536))
            got = wintypes.DWORD(0)
            ok = k32.ReadFile(h, buf, len(buf), ctypes.byref(got), None)
            if not ok or got.value == 0:
                raise OSError("Server pipe read failed")
            out.extend(buf.raw[: got.value])
        return bytes(out)

    def _server() -> None:
        try:
            k32.ConnectNamedPipe(srv, None)
            hdr = _read_exact(srv, FRAME_HEADER_SIZE)
            _, body_len = decode_frame_header(hdr)
            req = decode_frame_payload(_read_exact(srv, body_len))
            reply = encode_frame({"ok": True, "echo_len": len(str(req.get("blob", "")))})
            offset = 0
            while offset < len(reply):
                written = wintypes.DWORD(0)
                chunk = reply[offset : offset + 32768]
                assert k32.WriteFile(srv, chunk, len(chunk), ctypes.byref(written), None)
                offset += written.value
            k32.FlushFileBuffers(srv)
        except Exception as exc:
            server_err.append(str(exc))
        finally:
            k32.DisconnectNamedPipe(srv)
            k32.CloseHandle(srv)

    t = threading.Thread(target=_server, daemon=True)
    t.start()
    try:
        with cross_process_mutex(f"Local\\CreoV2Test_{uuid.uuid4().hex[:8]}", timeout_ms=1000):
            resp = send_v2_frame_over_pipe(
                pipe_name, {"cmd": "v2_ping", "blob": "A" * 90_000}, io_timeout_s=5.0
            )
        assert resp == {"ok": True, "echo_len": 90_000}
    finally:
        t.join(timeout=3.0)
    assert not server_err

    # Connecting to a non-existent pipe raises ConnectionError
    with pytest.raises(ConnectionError):
        send_v2_frame_over_pipe(rf"\\.\pipe\creo_v2_nonexistent_{uuid.uuid4().hex[:8]}", {"cmd": "v2_ping"}, connect_timeout_ms=50, io_timeout_s=1.0)


def test_framing_and_native_pipe_engine_all_branches(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr("creo_v2.adapters.native_pipe.daemon_client.time.sleep", lambda _s: None)
    with pytest.raises(ValueError):
        encode_frame({}, flags=300)
    with pytest.raises(CreoV2Error):
        decode_frame_header(b"\x02\x00")
    with pytest.raises(CreoV2Error):
        decode_frame_header(b"\x02\x00" + (MAX_FRAME_BYTES + 1).to_bytes(4, "little"))
    with pytest.raises(CreoV2Error):
        decode_frame_payload(b"{bad json")
    with pytest.raises(CreoV2Error):
        decode_frame_payload(b"[1,2,3]")

    # _build_creo_env with UTF-8 BOM config.json & parametric.psf & libs/dfor/lib
    creo_root = tmp_path / "creo"
    (creo_root / "Common Files/x86e_win64/lib").mkdir(parents=True)
    (creo_root / "Common Files/libs/dfor/lib").mkdir(parents=True)
    psf = creo_root / "Parametric/bin/parametric.psf"
    psf.parent.mkdir(parents=True)
    psf.write_text("# comment\nENV=PTC_D_LICENSE_FILE=7788@localhost\n", encoding="utf-8")
    (tmp_path / "config.json").write_text(json.dumps({"creo_root": str(creo_root)}), encoding="utf-8-sig")
    env = _build_creo_env(tmp_path)
    assert "x86e_win64" in env["PATH"]
    assert "dfor" in env["PATH"]

    # Pipe discovery via build/worker_daemon.json
    state_file = tmp_path / "build/worker_daemon.json"
    state_file.parent.mkdir(parents=True)
    state_file.write_text(json.dumps({"pipe_name": r"\\.\pipe\custom_v2_pipe", "pid": 0}), encoding="utf-8")
    assert default_pipe_name(tmp_path).startswith(r"\\.\pipe\creo_mcp_worker_")

    mode = {"fail": None}

    def mock_transport(pipe: str, payload: dict[str, object], conn_ms: int, io_s: float) -> dict[str, object]:
        cmd = str(payload.get("cmd"))
        if mode["fail"] == "conn":
            raise ConnectionError("offline")
        if mode["fail"] == "timeout":
            raise TimeoutError("hung")
        if mode["fail"] == "os":
            raise OSError("broken")
        if cmd == "health_probe":
            return {"ok": False, "state": "offline"} if mode["fail"] == "probe_off" else {"ok": True, "data": {"ok": True, "state": "busy", "pid": 77, "creo_alive": True}}
        if cmd == "v2_ping":
            return {"ok": True, "data": {"pid": 77, "gui_available": True}}
        if cmd == "v2_session":
            act = payload.get("action")
            if act == "list":
                return {"ok": True, "data": {"models": [{"name": "c_1.prt"}, "other.asm"]}}
            return {"ok": True, "data": {"active_model": "c_1.prt", "open_models": ["c_1.prt"], "work_dir": str(tmp_path)}}
        if cmd == "v2_fast_inspect":
            return {"ok": True, "data": {"state_hash": "sh1", "items": [{"id": 1}], "selector_anchors": [{"select": "face"}]}}
        if cmd == "v2_render":
            return {"ok": True, "data": {"mode": "section", "images": [{"name": "sec_x", "path": "a.png"}, "b.png"], "model_contaminated": False}}
        if cmd == "v2_exec_plan":
            out_data: dict[str, Any] = {
                "model": {"state_hash": "sh2"},
                "summary": {"solid": True, "volume_mm3": 100.0, "bbox_mm": [10, 10, 10], "features": 3},
                "changes": {"created": ["f1"], "modified": [], "deleted": []},
                "verified": {"saved_reloaded": True, "assertions_passed": True},
            }
            if payload.get("render_preview_path"):
                out_data["preview_path"] = str(payload["render_preview_path"])
            return {"ok": True, "data": out_data}
        if cmd == "v2_export":
            return {"ok": True, "data": {"output_path": "out.stl", "warnings": []}}
        if cmd == "v2_probe_licenses":
            return {"ok": True, "data": {"fmx_flex_mirror": {"available": True}}}
        if cmd == "v2_setup_callback":
            return {"ok": True, "data": {"configured": True}}
        return {"ok": False, "reason": "unknown_cmd"}

    cli = NativePipeCreoEngine(tmp_path, transport=mock_transport, auto_spawn=False)
    assert cli.pipe_name == r"\\.\pipe\custom_v2_pipe"
    assert cli.ctrl_pipe_name == r"\\.\pipe\custom_v2_pipe_ctrl"

    snap = cli.session_snapshot()
    assert snap.daemon_state == "busy" and snap.active_model == "c_1.prt"
    assert cli.model_exists_in_session(ModelRef.parse("parts/c_1.prt")) is True
    assert cli.model_exists_in_session(ModelRef.parse("parts/missing.prt")) is False
    assert cli.session_action("open", target=ModelRef.parse("parts/c_1.prt"), work_dir=str(tmp_path))["active_model"] == "c_1.prt"
    assert cli.session_action("restart_daemon")["restarted"] is False

    insp = cli.inspect(ModelRef.parse("parts/c_1.prt"), level="tree", filter_spec={"type": "extrude"}, near={"point": [0, 0, 0]})
    assert insp.total_items == 1
    rend = cli.render(ModelRef.parse("parts/c_1.prt"), mode="section", output_dir=str(tmp_path), section_planes=[{"axis": "z", "offset_mm": 0}], exclude_parts=["p2"])
    assert len(rend.image_paths) == 2
    ex = cli.execute_plan(ModelRef.parse("parts/c_1.prt"), create=True, model_type="part", ops=[{"op": "extrude"}], verify={"min_vol": 1}, work_dir=str(tmp_path), render_preview_path="p.jpg")
    assert ex.model.state_hash == "sh2" and ex.preview_path == "p.jpg"
    assert cli.restore_from_checkpoint(ModelRef.parse("parts/c_1.prt"), "cp.prt").model.state_hash == "sh1"
    exp = cli.export_model(ModelRef.parse("parts/c_1.prt"), fmt="stl", output_path="out.stl", sla_preset={"chord_height": 0.015, "angle_control": 0.5})
    assert exp.exported_files == ["out.stl"]
    assert cli.probe_licenses()["fmx_flex_mirror"]["available"] is True
    assert cli.setup_callback(apply=True)["configured"] is True

    # Probe offline -> fallback to ping
    mode["fail"] = "probe_off"
    assert cli.session_snapshot().connected is True

    # Timeout -> TOOLKIT_BUSY on read, UNKNOWN_OUTCOME on execute_plan
    mode["fail"] = "timeout"
    with pytest.raises(CreoV2Error) as e_busy:
        cli.ping()
    assert e_busy.value.error.code == ErrorCode.TOOLKIT_BUSY
    with pytest.raises(CreoV2Error) as e_unk:
        cli.execute_plan(ModelRef.parse("parts/c_1.prt"), create=True, model_type="part", ops=[])
    assert e_unk.value.error.code == ErrorCode.UNKNOWN_OUTCOME

    # OSError & ConnectionError
    mode["fail"] = "os"
    with pytest.raises(CreoV2Error) as e_os:
        cli.ping()
    assert e_os.value.error.code == ErrorCode.DAEMON_UNAVAILABLE

    mode["fail"] = "conn"
    with pytest.raises(CreoV2Error):
        cli.ping()
    assert cli.session_snapshot().daemon_state == "offline"
    assert cli.model_exists_in_session(ModelRef.parse("parts/c_1.prt")) is False

    # auto_spawn with missing exe fails cleanly
    cli_spawn = NativePipeCreoEngine(tmp_path, transport=mock_transport, auto_spawn=True)
    with pytest.raises(CreoV2Error) as e_exe:
        cli_spawn.ping()
    assert e_exe.value.error.code == ErrorCode.DAEMON_UNAVAILABLE


def test_workspace_store_versioned_files_pruning_and_skeleton(tmp_path: Path) -> None:
    store = LocalWorkspaceStore(tmp_path, max_checkpoints=2)
    parts = tmp_path / "parts"
    parts.mkdir()
    (parts / "c-1.prt.2").write_text("v2", encoding="utf-8")
    (parts / "c-1.prt.10").write_text("v10", encoding="utf-8")
    ref = ModelRef.parse("parts/c-1.prt")
    assert store.model_exists_on_disk(ref) is True

    # Rolling checkpoint pruning keeps at most 2
    cps = []
    for i in range(3):
        cp = store.create_checkpoint(ref, revision=i, state_hash=f"h{i}")
        cps.append(cp)
        time.sleep(0.02)
    assert store.get_checkpoint(cps[-1].checkpoint_id) is not None
    assert len(list((tmp_path / ".creo_v2/checkpoints").iterdir())) <= 2

    # Absent model checkpoint restore cleans up created file
    new_ref = ModelRef.parse("parts/brand_new.prt")
    cp_new = store.create_checkpoint(new_ref, revision=0, state_hash="")
    created_path = parts / "brand_new.prt"
    created_path.write_text("partial", encoding="utf-8")
    store.restore_checkpoint_file(cp_new, new_ref)
    assert not created_path.exists()

    # Rolling idempotency trimming (>32 entries)
    idem = {
        f"k{i:02d}": IdempotencyRecord(key=f"k{i:02d}", request_sha256="abc", receipt={"ok": True}, created_at=f"2026-01-01T00:00:{i:02d}Z")
        for i in range(36)
    }
    store.save_model_entry(ref, ModelIndexEntry(ref=ref.ref, revision=1, idempotency=idem))
    loaded = store.get_model_entry(ref)
    assert len(loaded.idempotency) == 32

    # Ingest artifact + skeleton persistence
    art = store.save_ingest_artifact("ing/01!", {"parts": []})
    assert art.is_file()
    skel_path = store.save_skeleton(SkeletonDocument(product_name="tank"))
    assert skel_path.is_file()
    assert store.load_skeleton().product_name == "tank"


def test_services_and_mcp_error_and_edge_branches(tmp_path: Path) -> None:
    engine = FakeCreoEngine()
    store = LocalWorkspaceStore(tmp_path)
    jobs = JobManager(default_sync_budget_s=1.0)
    tx = ModelTxService(engine, store, jobs)
    insp = InspectService(engine, store)
    rend = RenderService(engine, store)
    exp = ExportService(engine, store)
    rec = RecoverService(engine, store)
    rev_none = ReverseService(None, jobs)
    rev_ok = ReverseService(FakeReverseEngine(), jobs)

    # Dry run & writing lock & assertion failure rollback & daemon crash escalation
    dry = tx.execute_model_tx(target="parts/dry.prt", create=True, ops=[{"op": "extrude", "depth_mm": 5}], part_profile="raw", dry_run=True)
    assert dry["dry_run"] is True

    tx.execute_model_tx(target="parts/m1.prt", create=True, ops=[{"op": "extrude", "depth_mm": 5}], part_profile="raw")
    ref_m1 = ModelRef.parse("parts/m1.prt")
    entry_m1 = store.get_model_entry(ref_m1)
    store.save_model_entry(ref_m1, entry_m1.model_copy(update={"lock": LockState(status="writing")}))
    with pytest.raises(CreoV2Error) as e_writing:
        tx.execute_model_tx(target="parts/m1.prt", create=False, expected_revision=1, ops=[{"op": "round", "radius_mm": 1}], part_profile="raw")
    assert e_writing.value.error.code == ErrorCode.TOOLKIT_BUSY

    # Unlock and test assertion failure -> auto rollback
    store.save_model_entry(ref_m1, entry_m1.model_copy(update={"lock": LockState(status="unlocked")}))
    engine.fail_assertions = True
    with pytest.raises(CreoV2Error) as e_assert:
        tx.execute_model_tx(target="parts/m1.prt", create=False, expected_revision=1, ops=[{"op": "round", "radius_mm": 1}], part_profile="raw")
    assert e_assert.value.error.code == ErrorCode.ASSERTION_FAILED
    assert e_assert.value.error.rollback is not None and e_assert.value.error.rollback.succeeded is True
    engine.fail_assertions = False

    # Daemon crash -> UNKNOWN_OUTCOME write lock -> reconcile_accept unlocks
    engine.fail_next_exec = CreoV2Error(ErrorCode.DAEMON_UNAVAILABLE, "Daemon died", stage="native_ipc")
    with pytest.raises(CreoV2Error) as e_crash:
        tx.execute_model_tx(target="parts/m1.prt", create=False, expected_revision=1, ops=[{"op": "round", "radius_mm": 1}], part_profile="raw")
    assert e_crash.value.error.code == ErrorCode.UNKNOWN_OUTCOME
    accepted = rec.recover(action="reconcile_accept", target="parts/m1.prt")
    assert accepted["lock_status"] == "unlocked" and accepted["model"]["revision"] == 2

    # Recover validation & utility branches
    cb_applied = rec.recover(action="setup_callback", apply=True)
    assert cb_applied["requires_creo_restart"] is True
    assert "details" not in cb_applied and "restart_creo_required" not in cb_applied
    assert len(json.dumps(cb_applied, ensure_ascii=False).encode("utf-8")) <= 1536
    assert rec.recover(action="rebuild_worker")["ok"] is True
    with pytest.raises(CreoV2Error):
        rec.recover(action="bad_action")
    with pytest.raises(CreoV2Error):
        rec.recover(action="reconcile_accept")
    with pytest.raises(CreoV2Error):
        rec.recover(action="reconcile_rollback")

    # InspectService branches
    assert insp.session("list")["ok"] is True
    assert insp.inspect(target="parts/m1.prt", level="tree")["total_items"] == 4
    with pytest.raises(CreoV2Error):
        insp.session("bad")
    with pytest.raises(CreoV2Error):
        insp.inspect(target="parts/m1.prt", level="bad")

    # RenderService branches (single, section, no GUI, bad mode, missing ref image, large noisy image compression)
    r_single = rend.render(target="parts/m1.prt", mode="single", inline_image=False)
    assert r_single.image_bytes is None
    r_sec = rend.render(target="parts/m1.prt", mode="section", section_planes=[{"axis": "x", "offset_mm": 0}])
    assert r_sec.image_bytes is not None
    with pytest.raises(CreoV2Error):
        rend.render(target="parts/m1.prt", mode="invalid")
    with pytest.raises(CreoV2Error):
        rend.render(target="parts/m1.prt", mode="compare", reference_image=str(tmp_path / "nope.png"))
    engine.gui_available = False
    with pytest.raises(CreoV2Error) as e_gui:
        rend.render(target="parts/m1.prt", mode="single")
    assert e_gui.value.error.code == ErrorCode.CAPABILITY_UNAVAILABLE
    engine.gui_available = True

    # ExportService single mode + SLA draft gate + empty-skeleton factory_package
    s_exp = exp.export(target="parts/m1.prt", output_dir=str(tmp_path / "exp1"), mode="single", formats=["step", "stl"])
    assert len(s_exp["exported_files"]) == 2
    store.save_skeleton(
        SkeletonDocument(
            dimensions={
                "w": DimensionProvenance(value_mm=10.0, source=DimensionSource.ASTRA_VISION, criticality=DimensionCriticality.ENVELOPE)
            }
        )
    )
    with pytest.raises(CreoV2Error):
        exp.export(target="parts/m1.prt", output_dir=str(tmp_path / "exp2"), mode="single", formats=["stl"])
    draft_stl = exp.export(
        target="parts/m1.prt", output_dir=str(tmp_path / "exp2"), mode="single", formats=["stl"],
        sla_preset={"allow_draft_sla": True, "chord_height": 0.05},
    )
    assert draft_stl["ok"] is True
    with pytest.raises(CreoV2Error):
        exp.export(target="parts/m1.prt", output_dir=str(tmp_path / "exp2"), mode="bad_mode")
    with pytest.raises(CreoV2Error):
        exp.export(target="parts/m1.prt", output_dir=str(tmp_path / "exp2"), mode="single", formats=["bad_fmt"])

    # ReverseService all modes + None engine
    with pytest.raises(CreoV2Error) as e_no_rev:
        rev_none.run(mode="video_ingest", inputs={})
    assert e_no_rev.value.error.code == ErrorCode.CAPABILITY_UNAVAILABLE
    with pytest.raises(CreoV2Error):
        rev_ok.run(mode="invalid_mode", inputs={})
    for m in ("video_ingest", "image_trace", "caliper_blueprint", "mesh_align", "mesh_slice", "fit_feedback"):
        assert rev_ok.run(mode=m, inputs={})["ok"] is True

    # JobManager cancel & unknown job
    with pytest.raises(CreoV2Error):
        jobs.get_status("missing")
    with pytest.raises(CreoV2Error):
        jobs.wait_job("missing")
    with pytest.raises(CreoV2Error):
        jobs.cancel_job("missing")

    # ReverseResult compact dict with all optional fields
    rich = ReverseResult(
        ok=True, mode="video_ingest", summary={"a": 1}, skeleton_path="s.yaml",
        ingest_artifact_path="i.json", review_checklist=[{"k": "v"}], ortho_keyframes=["k1.png"],
        warnings=["w1"], next_step="next",
    ).to_compact_dict()
    assert rich["review_checklist_count"] == 1 and rich["ortho_keyframes"] == ["k1.png"]


def test_compiler_domain_and_mcp_tool_edge_cases(tmp_path: Path) -> None:
    # Compiler edge cases
    for bad_ops in ("", "   ", "key: val", "[]", [123], [{}], [{"op": "shell"}]):
        with pytest.raises(CreoV2Error):
            compile_model_plan(bad_ops, part_profile="raw")  # type: ignore[arg-type]

    # Duplicate label & bad label
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "extrude", "label": "a"}, {"op": "round", "label": "a"}], part_profile="raw")
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "extrude", "label": "  "}], part_profile="raw")

    # Plastic process warnings: thin_shell without shell, low draft angle, route B single draft, solid_mechanism thin wall
    p1 = compile_model_plan([{"op": "extrude", "depth_mm": 10}, {"op": "draft", "angle_deg": 0.4}], part_profile="thin_shell", surface_finish="texture_fine", create=True)
    assert len(p1.warnings) >= 2
    p2 = compile_model_plan(
        [
            {"op": "extrude", "depth_mm": 10}, {"op": "draft", "angle_deg": 1.5},
            {"op": "fillet", "radius_mm": 2.0}, {"op": "shell", "thickness_mm": 1.4},
            {"op": "split_body", "split_plane": "TOP"},
        ],
        part_profile="thin_shell",
    )
    assert p2.process_report.detected_route == "route_b_closed_shell_then_split"
    assert any("双向拔模" in w for w in p2.warnings)

    # Thin wall < 0.8mm blocked on thin_shell, warned on solid_mechanism
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "extrude"}, {"op": "draft", "angle_deg": 1.5}, {"op": "round", "radius_mm": 2.0}, {"op": "shell", "thickness_mm": 0.5}], part_profile="thin_shell")
    p_mech = compile_model_plan([{"op": "shell", "thickness_mm": 0.5}], part_profile="solid_mechanism")
    assert p_mech.warnings

    # Selector edge errors
    with pytest.raises(CreoV2Error):
        parse_selector("not_a_dict")
    with pytest.raises(CreoV2Error):
        parse_selector({"id": -1, "at_revision": 0})
    with pytest.raises(CreoV2Error):
        parse_selector({"select": "face", "where": {}})

    # Domain helpers edge cases
    with pytest.raises(ValueError):
        snap_to_nominal_mm(3.0, step_mm=0)
    assert ModelSummary(other_features=1, failed_features=1, bodies=2, external_refs_count=1).to_compact_dict()["bodies"] == 2
    assert not GeometryFingerprint(units="mmNs").matches(GeometryFingerprint(units="inch"))
    assert not GeometryFingerprint(active_bodies=1).matches(GeometryFingerprint(active_bodies=2))
    assert not GeometryFingerprint(feature_digest="a").matches(GeometryFingerprint(feature_digest="b"))
    d1 = DimensionProvenance(value_mm=5.0, source=DimensionSource.AUDIO_SPOKEN)
    d2 = DimensionProvenance(value_mm=5.2, source=DimensionSource.CALIPER, verified=True)
    merged, _ = merge_dimension_monotonic(d1, d2)
    assert merged.source == DimensionSource.CALIPER
    pair = MatingPairSpec(pair_id="p1", fit_category=FitCategory.LOCATING_PIN, male_part="c_1", female_part="c_2", nominal_diameter_mm=2.0, center_xyz_mm=(0, 0, 0))
    assert not SkeletonDocument(mating_pairs={"p1": pair}).can_export_factory_package()[0]
    assert detect_dimension_anomalies({"pin_dia": DimensionProvenance(value_mm=25.0, source=DimensionSource.AUDIO_SPOKEN)})

    # Guides & MCP server tool error paths
    assert "No dedicated snippet" in get_guide_text("dsl_ops", op_name="nonexistent_op")
    with pytest.raises(CreoV2Error):
        get_guide_text("unknown_topic")

    engine = FakeCreoEngine()
    store = LocalWorkspaceStore(tmp_path)
    container = build_container(tmp_path, engine=engine, store=store, reverse_engine=FakeReverseEngine(), load_reverse_ext=False)
    server = create_mcp_server(container)

    async def _run_mcp() -> None:
        r_exp = await server.call_tool("creo_export", {"target": "parts/x.prt", "output_dir": str(tmp_path / "mcp_exp")})
        assert not r_exp.is_error
        r_job_err = await server.call_tool("creo_job", {"action": "bad", "job_id": "j1"})
        assert r_job_err.is_error is True
        r_guide_err = await server.call_tool("creo_guide", {"topic": "nope"})
        assert r_guide_err.is_error is True
        r_sess_err = await server.call_tool("creo_session", {"action": "nope"})
        assert r_sess_err.is_error is True
        r_insp_err = await server.call_tool("creo_inspect", {"target": "parts/x.prt", "level": "nope"})
        assert r_insp_err.is_error is True
        r_rend_err = await server.call_tool("creo_render", {"target": "parts/x.prt", "mode": "nope"})
        assert r_rend_err.is_error is True
        r_rev_err = await server.call_tool("creo_reverse", {"mode": "nope", "inputs": {}})
        assert r_rev_err.is_error is True
        r_rec_err = await server.call_tool("creo_recover", {"action": "nope"})
        assert r_rec_err.is_error is True

    asyncio.run(_run_mcp())

    # Compress large random-looking image under 150KB
    big = tmp_path / "noisy.png"
    img = Image.effect_noise((900, 650), 80).convert("RGB")
    img.save(big)
    from creo_v2.application.render_service import MAX_INLINE_IMAGE_BYTES, _encode_single_file
    compressed = _encode_single_file(str(big), tmp_path / "noisy.jpg")
    assert len(compressed) <= MAX_INLINE_IMAGE_BYTES


def test_extra_branches_for_90pct_coverage(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Cover remaining error, bootstrap, job cancel/fail, and DSL branches."""
    # Bootstrap default root resolution & reverse_ext lazy load path
    monkeypatch.setenv("CREO_V2_WORKSPACE", str(tmp_path))
    c_env = build_container(load_reverse_ext=False)
    assert c_env.workspace_root == tmp_path.resolve()
    monkeypatch.delenv("CREO_V2_WORKSPACE", raising=False)
    c_auto = build_container(load_reverse_ext=True)
    assert c_auto.workspace_root.is_dir()

    # JobManager: failed CreoV2Error job, unhandled exception job, and cancel_job
    jobs = JobManager(default_sync_budget_s=0.01)

    def _fail_v2() -> dict[str, Any]:
        time.sleep(0.03)
        raise CreoV2Error(ErrorCode.REGEN_FAILED, "boom", stage="native_exec")

    def _fail_unhandled() -> dict[str, Any]:
        time.sleep(0.03)
        raise RuntimeError("unexpected")

    def _slow_ok() -> dict[str, Any]:
        time.sleep(0.04)
        return {"ok": True}

    j1 = jobs.run_sync_or_async("test_v2_err", _fail_v2)
    j1_done = jobs.wait_job(j1["job_id"], timeout_s=2.0)
    assert j1_done["status"] == "failed" and j1_done["error"]["code"] == "REGEN_FAILED"

    j2 = jobs.run_sync_or_async("test_unhandled", _fail_unhandled)
    j2_done = jobs.wait_job(j2["job_id"], timeout_s=2.0)
    assert j2_done["status"] == "failed" and j2_done["error"]["code"] == "UNKNOWN_OUTCOME"

    j3 = jobs.run_sync_or_async("test_cancel", _slow_ok)
    st3 = jobs.get_status(j3["job_id"])
    assert st3["job_id"] == j3["job_id"]
    c3 = jobs.cancel_job(j3["job_id"])
    assert c3["job_id"] == j3["job_id"]
    jobs.wait_job(j3["job_id"], timeout_s=2.0)

    # MCP creo_job status / wait / cancel
    engine = FakeCreoEngine()
    store = LocalWorkspaceStore(tmp_path)
    container = build_container(tmp_path, engine=engine, store=store, reverse_engine=FakeReverseEngine(), load_reverse_ext=False, sync_budget_s=0.01)
    server = create_mcp_server(container)
    engine.exec_delay_s = 0.04

    async def _run_job_tools() -> None:
        r_mod = await server.call_tool("creo_model", {"target": "parts/j.prt", "create": True, "part_profile": "raw", "ops": [{"op": "extrude"}]})
        jid = r_mod.structured_content["job_id"]
        r_st = await server.call_tool("creo_job", {"action": "status", "job_id": jid})
        assert not r_st.is_error
        r_wt = await server.call_tool("creo_job", {"action": "wait", "job_id": jid})
        assert r_wt.structured_content["status"] == "succeeded"
        r_cn = await server.call_tool("creo_job", {"action": "cancel", "job_id": jid})
        assert not r_cn.is_error

    asyncio.run(_run_job_tools())

    # ExportService empty-skeleton factory_package (fallback single BOM row)
    engine.exec_delay_s = 0.0
    exp = ExportService(engine, store)
    pkg = exp.export(target="parts/j.prt", output_dir=str(tmp_path / "empty_skel_pkg"), mode="factory_package", bom_metadata={"material": "POM"})
    assert pkg["ok"] is True
    assert "POM,2.0" in (tmp_path / "empty_skel_pkg/05_Mold_BOM.csv").read_text(encoding="utf-8")

    # RecoverService missing checkpoint & missing checkpoint on disk
    rec = RecoverService(engine, store)
    with pytest.raises(CreoV2Error):
        rec.recover(action="reconcile_rollback", target="parts/no_cp.prt")
    store.save_model_entry(ModelRef.parse("parts/bad_cp.prt"), ModelIndexEntry(ref="parts/bad_cp.prt", last_checkpoint="cp_missing"))
    with pytest.raises(CreoV2Error):
        rec.recover(action="reconcile_rollback", target="parts/bad_cp.prt")

    # DSL parser nested params, selector pinned stale revision inside op, @label forward ref, >250 ops
    compiled = compile_model_plan("ops:\n  - op: extrude\n    label: b1\n    params:\n      depth_mm: 10\n", part_profile="raw")
    assert compiled.ops[0].params["depth_mm"] == 10
    with pytest.raises(CreoV2Error) as e_stale_sel:
        compile_model_plan(
            [{"op": "round", "radius_mm": 1.0, "edges": [{"id": 12, "at_revision": 1}]}],
            part_profile="raw",
            current_revision=2,
        )
    assert e_stale_sel.value.error.code == ErrorCode.STALE_REVISION
    with pytest.raises(CreoV2Error):
        compile_model_plan(
            [{"op": "round", "radius_mm": 1.0, "selector": {"select": "face", "where": {"feature": "@missing"}}}],
            part_profile="raw",
        )
    with pytest.raises(CreoV2Error):
        compile_model_plan(
            [{"op": "round", "radius_mm": 1.0, "target_ref": "@later"}, {"op": "extrude", "label": "later"}],
            part_profile="raw",
        )
    with pytest.raises(CreoV2Error):
        compile_model_plan([{"op": "extrude"}] * 251, part_profile="raw")

