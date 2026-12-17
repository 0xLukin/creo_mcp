"""Tests for ModelTxService state machine, idempotency, rollback/UNKNOWN_OUTCOME, jobs, export gate, and IPC framing."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest

from creo_v2.adapters.native_pipe import (
    FRAME_HEADER_SIZE,
    FRAME_MAGIC,
    NativePipeCreoEngine,
    decode_frame_header,
    decode_frame_payload,
    encode_frame,
    mutex_name_for_session,
)
from creo_v2.adapters.workspace import LocalWorkspaceStore
from creo_v2.application import (
    ExportService,
    InspectService,
    JobManager,
    ModelTxService,
    RecoverService,
    ReverseService,
)
from creo_v2.domain import (
    CreoV2Error,
    DimensionCriticality,
    DimensionProvenance,
    DimensionSource,
    ErrorCode,
    ModelRef,
    PartInventoryEntry,
    SkeletonDocument,
)
from tests.v2.fakes import FakeCreoEngine, FakeReverseEngine

VALID_SHELL_OPS: list[dict[str, Any]] = [
    {"op": "extrude", "label": "body_main", "depth_mm": 14.0},
    {"op": "draft", "label": "outer_draft", "angle_deg": 1.5},
    {"op": "round", "label": "outer_fillet", "radius_mm": 2.0},
    {
        "op": "shell",
        "label": "shell_main",
        "thickness_mm": 1.4,
        "open_faces": [{"select": "face", "where": {"feature": "@body_main", "role": "bottom"}}],
    },
]


def _setup_tx(tmp_path: Path, *, sync_budget_s: float = 25.0) -> tuple[ModelTxService, FakeCreoEngine, LocalWorkspaceStore, JobManager, RecoverService]:
    engine = FakeCreoEngine()
    store = LocalWorkspaceStore(tmp_path)
    jobs = JobManager(default_sync_budget_s=sync_budget_s)
    tx = ModelTxService(engine, store, jobs, sync_budget_s=sync_budget_s)
    rec = RecoverService(engine, store)
    return tx, engine, store, jobs, rec


def test_create_overwrite_guards_and_modify_revision_guards(tmp_path: Path) -> None:
    tx, engine, _, _, _ = _setup_tx(tmp_path)

    # Disk collision blocks create=True
    existing_file = tmp_path / "parts" / "dup.prt"
    existing_file.parent.mkdir(parents=True)
    existing_file.write_text("dummy", encoding="utf-8")
    with pytest.raises(CreoV2Error) as e_disk:
        tx.execute_model_tx(target="parts/dup.prt", create=True, ops=VALID_SHELL_OPS)
    assert e_disk.value.error.code == ErrorCode.VALIDATION_ERROR

    # Session collision blocks create=True
    engine.session_models.add("in_mem")
    with pytest.raises(CreoV2Error) as e_sess:
        tx.execute_model_tx(target="parts/in_mem.prt", create=True, ops=VALID_SHELL_OPS)
    assert e_sess.value.error.code == ErrorCode.VALIDATION_ERROR

    # Modify without expected_revision rejected
    with pytest.raises(CreoV2Error) as e_no_rev:
        tx.execute_model_tx(target="parts/shell.prt", create=False, ops=[{"op": "round", "radius_mm": 1.0}], part_profile="raw")
    assert e_no_rev.value.error.code == ErrorCode.VALIDATION_ERROR


def test_idempotency_same_key_same_body_vs_different_body(tmp_path: Path) -> None:
    tx, engine, _, _, _ = _setup_tx(tmp_path)

    r1 = tx.execute_model_tx(
        target="parts/shell_a.prt",
        create=True,
        ops=VALID_SHELL_OPS,
        idempotency_key="tx-001",
    )
    assert r1["ok"] is True
    assert r1["model"]["revision"] == 1
    assert engine.exec_calls == 1

    # Modify with idempotency_key
    mod_ops = [{"op": "macro:boss", "label": "boss_1", "screw_size": "M2.0"}]
    m1 = tx.execute_model_tx(
        target="parts/shell_a.prt",
        create=False,
        expected_revision=1,
        ops=mod_ops,
        part_profile="raw",
        idempotency_key="tx-mod-1",
    )
    assert m1["model"]["revision"] == 2
    assert engine.exec_calls == 2

    # Replay same key + same body -> cached receipt, zero duplicate engine call
    m1_replay = tx.execute_model_tx(
        target="parts/shell_a.prt",
        create=False,
        expected_revision=1,
        ops=mod_ops,
        part_profile="raw",
        idempotency_key="tx-mod-1",
    )
    assert m1_replay == m1
    assert engine.exec_calls == 2

    # Same key + DIFFERENT body -> VALIDATION_ERROR!
    with pytest.raises(CreoV2Error) as e_diff:
        tx.execute_model_tx(
            target="parts/shell_a.prt",
            create=False,
            expected_revision=1,
            ops=[{"op": "macro:boss", "label": "boss_2", "screw_size": "M1.6"}],
            part_profile="raw",
            idempotency_key="tx-mod-1",
        )
    assert e_diff.value.error.code == ErrorCode.VALIDATION_ERROR


def test_stale_revision_and_baseline_drift(tmp_path: Path) -> None:
    tx, engine, _, _, _ = _setup_tx(tmp_path)
    tx.execute_model_tx(target="parts/c1.prt", create=True, ops=VALID_SHELL_OPS)

    # Stale revision
    with pytest.raises(CreoV2Error) as e_stale:
        tx.execute_model_tx(
            target="parts/c1.prt",
            create=False,
            expected_revision=0,
            ops=[{"op": "round", "radius_mm": 0.5}],
            part_profile="raw",
        )
    assert e_stale.value.error.code == ErrorCode.STALE_REVISION

    # Baseline drift: external mutation changes live state_hash
    engine.model_hashes["parts/c1.prt"] = "externally_modified_hash"
    with pytest.raises(CreoV2Error) as e_drift:
        tx.execute_model_tx(
            target="parts/c1.prt",
            create=False,
            expected_revision=1,
            ops=[{"op": "round", "radius_mm": 0.5}],
            part_profile="raw",
        )
    assert e_drift.value.error.code == ErrorCode.BASELINE_DRIFT


def test_auto_rollback_and_rollback_failure_escalates_unknown_outcome(tmp_path: Path) -> None:
    tx, engine, store, _, recover = _setup_tx(tmp_path)
    part_file = tmp_path / "parts" / "shell_rb.prt"
    tx.execute_model_tx(target="parts/shell_rb.prt", create=True, ops=VALID_SHELL_OPS)
    part_file.parent.mkdir(parents=True, exist_ok=True)
    part_file.write_text("v1_bytes", encoding="utf-8")

    # Case 1: Native regen fails -> automatic rollback succeeds -> model unchanged, unlocked
    engine.fail_next_exec = CreoV2Error(
        ErrorCode.SELECTOR_AMBIGUOUS,
        "2 candidate edges found.",
        stage="native_exec",
        op_index=0,
        candidates=[{"id": 1}, {"id": 2}],
    )
    with pytest.raises(CreoV2Error) as e_rb_ok:
        tx.execute_model_tx(
            target="parts/shell_rb.prt",
            create=False,
            expected_revision=1,
            ops=[{"op": "round", "radius_mm": 0.4}],
            part_profile="raw",
        )
    assert e_rb_ok.value.error.code == ErrorCode.SELECTOR_AMBIGUOUS
    assert e_rb_ok.value.error.rollback is not None
    assert e_rb_ok.value.error.rollback.attempted is True
    assert e_rb_ok.value.error.rollback.succeeded is True
    assert e_rb_ok.value.error.rollback.model_unchanged is True
    assert store.get_model_entry(ModelRef.parse("parts/shell_rb.prt")).lock.status == "unlocked"

    # Case 2: Native regen fails AND rollback fails -> MUST escalate to UNKNOWN_OUTCOME write lock!
    engine.fail_next_exec = CreoV2Error(ErrorCode.REGEN_FAILED, "Geom regen crashed", stage="native_exec")
    engine.fail_next_restore = RuntimeError("Creo failed to reload checkpoint")
    with pytest.raises(CreoV2Error) as e_escalated:
        tx.execute_model_tx(
            target="parts/shell_rb.prt",
            create=False,
            expected_revision=1,
            ops=[{"op": "round", "radius_mm": 0.4}],
            part_profile="raw",
        )
    assert e_escalated.value.error.code == ErrorCode.UNKNOWN_OUTCOME
    assert e_escalated.value.error.rollback is not None
    assert e_escalated.value.error.rollback.succeeded is False
    assert store.get_model_entry(ModelRef.parse("parts/shell_rb.prt")).lock.status == "unknown_outcome"

    # Subsequent write is blocked until creo_recover reconciles
    with pytest.raises(CreoV2Error) as e_locked:
        tx.execute_model_tx(
            target="parts/shell_rb.prt",
            create=False,
            expected_revision=1,
            ops=[{"op": "round", "radius_mm": 0.4}],
            part_profile="raw",
        )
    assert e_locked.value.error.code == ErrorCode.UNKNOWN_OUTCOME

    # Inspect lock -> reconcile_rollback -> unlocked and writable again
    lock_info = recover.recover(action="inspect_lock", target="parts/shell_rb.prt")
    assert lock_info["lock"]["status"] == "unknown_outcome"

    rec_res = recover.recover(action="reconcile_rollback", target="parts/shell_rb.prt")
    assert rec_res["lock_status"] == "unlocked"
    assert rec_res["model"]["revision"] == 1

    # Write now succeeds cleanly
    ok_after = tx.execute_model_tx(
        target="parts/shell_rb.prt",
        create=False,
        expected_revision=1,
        ops=[{"op": "round", "radius_mm": 0.4}],
        part_profile="raw",
    )
    assert ok_after["model"]["revision"] == 2


def test_sync_timeout_promotes_to_async_job_and_fallback_propagates(tmp_path: Path) -> None:
    tx, engine, _, jobs, _ = _setup_tx(tmp_path, sync_budget_s=0.02)
    engine.exec_delay_s = 0.06
    promoted = tx.execute_model_tx(target="parts/slow.prt", create=True, ops=VALID_SHELL_OPS)
    assert promoted["async"] is True
    job_id = promoted["job_id"]
    final = jobs.wait_job(job_id, timeout_s=2.0)
    assert final["status"] == "succeeded"
    assert final["result"]["model"]["revision"] == 1

    # Async reverse video_ingest propagates status="fallback_required" at terminal state
    rev_svc = ReverseService(FakeReverseEngine(delay_s=0.05, fallback=True), jobs, sync_budget_s=0.015)
    rev_async = rev_svc.run(mode="video_ingest", inputs={"backend": "auto"})
    assert rev_async["async"] is True
    rev_done = jobs.wait_job(rev_async["job_id"], timeout_s=2.0)
    assert rev_done["status"] == "fallback_required"
    assert rev_done["fallback_backend"] == "paste"


def test_draft_dim_gate_and_factory_package_hard_block(tmp_path: Path) -> None:
    tx, engine, store, _, _ = _setup_tx(tmp_path)
    export_svc = ExportService(engine, store)

    # Skeleton with unverified L3_DRAFT dimension
    skel = SkeletonDocument(
        parts={"c_1": PartInventoryEntry(part_id="c_1", display_name="Left Shell")},
        dimensions={
            "c1_len_x": DimensionProvenance(
                value_mm=26.8,
                source=DimensionSource.ASTRA_VISION,
                verified=False,
                criticality=DimensionCriticality.ENVELOPE,
                part_id="c_1",
            )
        },
    )
    store.save_skeleton(skel)

    # creo_model blocked by default, allowed with verify.allow_draft_dims=True
    with pytest.raises(CreoV2Error) as e_gate:
        tx.execute_model_tx(target="parts/c_1.prt", create=True, ops=VALID_SHELL_OPS)
    assert e_gate.value.error.code == ErrorCode.VALIDATION_ERROR

    draft_ok = tx.execute_model_tx(
        target="parts/c_1.prt",
        create=True,
        ops=VALID_SHELL_OPS,
        verify={"allow_draft_dims": True},
    )
    assert draft_ok["verified"]["unverified_critical_dims_count"] == 1

    # factory_package is ABSOLUTELY HARD BLOCKED (no bypass flag!)
    with pytest.raises(CreoV2Error) as e_factory:
        export_svc.export(target="parts/c_1.prt", output_dir=str(tmp_path / "out"), mode="factory_package")
    assert e_factory.value.error.code == ErrorCode.VALIDATION_ERROR

    # Promote dimension to verified L1_HARD -> factory_package succeeds + graceful .x_t fallback
    skel.dimensions["c1_len_x"] = DimensionProvenance(
        value_mm=26.8,
        source=DimensionSource.CALIPER,
        verified=True,
        criticality=DimensionCriticality.ENVELOPE,
        part_id="c_1",
    )
    store.save_skeleton(skel)
    engine.fail_parasolid_license = True
    pkg = export_svc.export(target="parts/c_1.prt", output_dir=str(tmp_path / "pkg"), mode="factory_package")
    assert pkg["ok"] is True
    assert pkg["roundtrip_verified"] is True
    assert (tmp_path / "pkg" / "05_Mold_BOM.csv").is_file()
    assert any("Parasolid" in w for w in pkg["warnings"])


def test_ipc_0x02_framing_large_payload_and_native_pipe_client(tmp_path: Path) -> None:
    # > 64 KB payload (e.g. 256 KB) encodes/decodes cleanly without 64KB truncation
    big_payload = {"cmd": "v2_fast_inspect", "blob": "x" * 262_144}
    frame = encode_frame(big_payload)
    assert frame[0] == FRAME_MAGIC
    flags, body_len = decode_frame_header(frame[:FRAME_HEADER_SIZE])
    assert flags == 0
    assert body_len == len(frame) - FRAME_HEADER_SIZE
    decoded = decode_frame_payload(frame[FRAME_HEADER_SIZE:])
    assert len(decoded["blob"]) == 262_144

    # Bad magic rejected
    with pytest.raises(CreoV2Error) as e_magic:
        decode_frame_header(b"\x7b\x00\x04\x00\x00\x00")
    assert e_magic.value.error.code == ErrorCode.DAEMON_UNAVAILABLE

    assert mutex_name_for_session("abc123").startswith("Local\\CreoMcpV2PipeLock_")

    # Mock transport exercises NativePipeCreoEngine protocol mapping
    calls: list[dict[str, object]] = []

    def fake_transport(pipe: str, payload: dict[str, object], conn_ms: int, io_s: float) -> dict[str, object]:
        calls.append(payload)
        cmd = str(payload.get("cmd"))
        if cmd == "health_probe":
            return {"ok": True, "data": {"ok": True, "state": "idle", "creo_alive": True, "pid": 999}}
        if cmd == "v2_ping":
            return {"ok": True, "data": {"pid": 999, "protocol_version": 2, "gui_available": True}}
        if cmd == "v2_fast_inspect":
            return {
                "ok": True,
                "elapsed_ms": 22,
                "data": {
                    "state_hash": "hash42",
                    "accuracy_mm": 0.001,
                    "external_refs_count": 0,
                    "summary": {"solid": True, "volume_mm3": 100.0, "bbox_mm": [10, 20, 30], "features": 5},
                },
            }
        if cmd == "v2_export":
            return {"ok": False, "error": {"code": "CAPABILITY_UNAVAILABLE", "tk_code": -40, "message": "No license"}}
        return {"ok": True, "data": {"open_models": ["c_1.prt"]}}

    cli = NativePipeCreoEngine(tmp_path, transport=fake_transport, auto_spawn=False)
    assert cli.ping()["protocol_version"] == 2
    snap = cli.session_snapshot()
    assert snap.connected is True and snap.daemon_pid == 999
    insp = cli.inspect(ModelRef.parse("parts/c_1.prt"), level="summary")
    assert insp.model.state_hash == "hash42" and insp.summary.accuracy_mm == 0.001
    with pytest.raises(CreoV2Error) as e_lic:
        cli.export_model(ModelRef.parse("parts/c_1.prt"), fmt="parasolid", output_path="out.x_t")
    assert e_lic.value.error.code == ErrorCode.CAPABILITY_UNAVAILABLE


def test_inspect_service_zero_disk_write(tmp_path: Path) -> None:
    engine = FakeCreoEngine()
    store = LocalWorkspaceStore(tmp_path)
    svc = InspectService(engine, store)
    res = svc.inspect(target="parts/c_1.prt", level="summary")
    assert res["ok"] is True
    assert not (tmp_path / ".creo_v2").exists()
