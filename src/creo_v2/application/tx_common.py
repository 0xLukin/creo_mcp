"""Shared transactional guardrails (create/revision/idempotency/lock/checkpoint/rollback) for Model & Assemble."""

from __future__ import annotations

import hashlib
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

from creo_v2.compiler import canonical_plan_json
from creo_v2.domain.errors import CreoV2Error, ErrorCode, RollbackStatus
from creo_v2.domain.models import LockState, ModelRef
from creo_v2.ports.creo_engine import CreoEnginePort
from creo_v2.ports.workspace_store import (
    CheckpointRecord,
    IdempotencyRecord,
    ModelIndexEntry,
    WorkspaceStorePort,
)


def utc_now_iso() -> str:
    return datetime.now(UTC).isoformat().replace("+00:00", "Z")


def request_digest(payload: dict[str, Any]) -> str:
    return hashlib.sha256(canonical_plan_json(payload).encode("utf-8")).hexdigest()


def check_create_or_revision(
    *, ref: ModelRef, create: bool, expected_revision: int | None,
    engine: CreoEnginePort, store: WorkspaceStorePort,
) -> None:
    if create:
        ref.validate_creo_name()
        if store.model_exists_on_disk(ref):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Cannot create '{ref.ref}': file already exists on disk.", stage="guard_create", fix_hint="Use create=False with expected_revision or pick a new name.")
        if engine.model_exists_in_session(ref):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Cannot create '{ref.ref}': model already open in Creo session.", stage="guard_create", fix_hint="Erase the session model first or pick a new name.")
    elif expected_revision is None:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "create=False requires 'expected_revision'.", stage="guard_revision", fix_hint="Call creo_inspect(level='summary') first.")


def check_idempotency_only(
    *, entry: ModelIndexEntry, idempotency_key: str | None, req_sha: str
) -> dict[str, Any] | None:
    """Return cached receipt on exact idempotency hit (even for create=True retries), or raise on conflict."""
    if idempotency_key and (existing_rec := entry.idempotency.get(idempotency_key)) is not None:
        if existing_rec.request_sha256 == req_sha:
            return dict(existing_rec.receipt)
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Idempotency key '{idempotency_key}' reused with different request body.", stage="guard_idempotency", fix_hint="Use a fresh idempotency_key for modified requests.")
    return None


def check_idempotency_lock_and_baseline(
    *, ref: ModelRef, entry: ModelIndexEntry, create: bool, expected_revision: int | None,
    idempotency_key: str | None, req_sha: str, engine: CreoEnginePort,
) -> dict[str, Any] | None:
    """Return cached receipt on exact idempotency hit, or raise on conflict/lock/drift."""
    if (cached := check_idempotency_only(entry=entry, idempotency_key=idempotency_key, req_sha=req_sha)) is not None:
        return cached

    if entry.lock.status == "unknown_outcome":
        raise CreoV2Error(ErrorCode.UNKNOWN_OUTCOME, f"Model '{ref.ref}' is locked in UNKNOWN_OUTCOME: {entry.lock.reason or 'reconciliation required'}.", stage="guard_lock", fix_hint="Run creo_recover(action='inspect_lock|reconcile_accept|reconcile_rollback').", guide_topic="error_recovery")
    if entry.lock.status == "writing":
        raise CreoV2Error(ErrorCode.TOOLKIT_BUSY, f"Model '{ref.ref}' is locked by another active write.", stage="guard_lock")

    if not create:
        if expected_revision != entry.revision:
            raise CreoV2Error(ErrorCode.STALE_REVISION, f"Expected revision {expected_revision}, stored is {entry.revision}.", stage="guard_revision", fix_hint="Re-inspect and retry with current revision.")
        if entry.state_hash:
            live = engine.inspect(ref, level="summary")
            if live.model.state_hash and live.model.state_hash != entry.state_hash:
                raise CreoV2Error(ErrorCode.BASELINE_DRIFT, f"Model '{ref.ref}' state_hash drifted externally ({entry.state_hash} -> {live.model.state_hash}).", stage="guard_baseline", guide_topic="error_recovery")
    return None


def acquire_write_lock_and_checkpoint(
    *, ref: ModelRef, entry: ModelIndexEntry, owner: str, store: WorkspaceStorePort,
) -> tuple[CheckpointRecord, ModelIndexEntry]:
    cp = store.create_checkpoint(ref, revision=entry.revision, state_hash=entry.state_hash)
    locked = entry.model_copy(
        update={
            "lock": LockState(status="writing", owner=owner, reason=f"active_{owner}", since=utc_now_iso(), checkpoint_id=cp.checkpoint_id, expected_revision=entry.revision),
            "last_checkpoint": cp.checkpoint_id,
        }
    )
    store.save_model_entry(ref, locked)
    return cp, locked


def escalate_unknown_outcome(
    *, ref: ModelRef, entry: ModelIndexEntry, cp: CheckpointRecord, owner: str, reason: str, store: WorkspaceStorePort,
) -> None:
    store.save_model_entry(
        ref,
        entry.model_copy(
            update={
                "lock": LockState(status="unknown_outcome", owner=owner, reason=reason[:200], since=utc_now_iso(), checkpoint_id=cp.checkpoint_id, expected_revision=entry.revision),
                "last_checkpoint": cp.checkpoint_id,
            }
        ),
    )


def rollback_or_escalate(
    *, ref: ModelRef, original: ModelIndexEntry, locked: ModelIndexEntry, cp: CheckpointRecord,
    create: bool, owner: str, cause: CreoV2Error, engine: CreoEnginePort, store: WorkspaceStorePort,
) -> RollbackStatus:
    # Fast-path: when IPC mutex or daemon rejected before mutating geometry, unlock cleanly without hitting busy pipe.
    if cause.error.code == ErrorCode.TOOLKIT_BUSY:
        store.save_model_entry(
            ref,
            original.model_copy(update={"lock": LockState(status="unlocked"), "last_checkpoint": cp.checkpoint_id}),
        )
        return RollbackStatus(
            attempted=True, succeeded=True, model_unchanged=True,
            current_revision=original.revision, detail="Unlocked after TOOLKIT_BUSY (no mutation committed).",
        )

    try:
        restored = store.restore_checkpoint_file(cp, ref)
        is_absent = create or Path(cp.backup_path).name.endswith(".absent") or not restored.is_file()
        if is_absent:
            try:
                engine.session_action("erase", target=ref, force_erase=True)
            except Exception:
                pass
        else:
            reloaded = engine.restore_from_checkpoint(ref, str(restored))
            if original.state_hash and reloaded.model.state_hash and reloaded.model.state_hash != original.state_hash:
                raise RuntimeError(f"Post-rollback state_hash mismatch: {original.state_hash} != {reloaded.model.state_hash}")
    except Exception as rb_exc:
        escalate_unknown_outcome(ref=ref, entry=locked, cp=cp, owner=owner, reason=f"Rollback failed after {cause.error.code.value}: {rb_exc}", store=store)
        raise CreoV2Error(
            ErrorCode.UNKNOWN_OUTCOME,
            f"Write failed ({cause.error.code.value}) AND rollback failed: {rb_exc}. Write-locked until reconciled.",
            stage="rollback", op_index=cause.error.op_index, op_label=cause.error.op_label,
            rollback=RollbackStatus(attempted=True, succeeded=False, model_unchanged=False, current_revision=original.revision, detail=str(rb_exc)),
            fix_hint="Run creo_recover(action='inspect_lock') then reconcile_rollback or reconcile_accept.",
            guide_topic="error_recovery",
        ) from rb_exc

    store.save_model_entry(ref, original.model_copy(update={"lock": LockState(status="unlocked"), "last_checkpoint": cp.checkpoint_id}))
    return RollbackStatus(attempted=True, succeeded=True, model_unchanged=True, current_revision=original.revision)


def commit_entry(
    *, ref: ModelRef, prev: ModelIndexEntry, new_rev: int, state_hash: str, cp: CheckpointRecord,
    idempotency_key: str | None, req_sha: str, receipt: dict[str, Any], store: WorkspaceStorePort,
) -> None:
    new_idem = dict(prev.idempotency)
    if idempotency_key:
        new_idem[idempotency_key] = IdempotencyRecord(key=idempotency_key, request_sha256=req_sha, receipt=receipt, created_at=utc_now_iso())
    store.save_model_entry(
        ref,
        ModelIndexEntry(ref=ref.ref, revision=new_rev, state_hash=state_hash, lock=LockState(status="unlocked"), idempotency=new_idem, last_checkpoint=cp.checkpoint_id),
    )
