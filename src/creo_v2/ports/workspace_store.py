"""Workspace persistence abstract port (.creo_v2/ index, checkpoints, skeleton, ingest archive)."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Protocol, runtime_checkable

from pydantic import BaseModel, ConfigDict, Field

from creo_v2.domain.models import LockState, ModelRef
from creo_v2.domain.reverse import SkeletonDocument


class IdempotencyRecord(BaseModel):
    """Idempotency cache entry binding key -> canonical request_sha256 -> receipt."""

    model_config = ConfigDict(extra="forbid")

    key: str
    request_sha256: str
    receipt: dict[str, Any]
    created_at: str


class ModelIndexEntry(BaseModel):
    """Per-model metadata entry in .creo_v2/index.json."""

    model_config = ConfigDict(extra="forbid")

    ref: str
    revision: int = 0
    state_hash: str = ""
    lock: LockState = Field(default_factory=LockState)
    idempotency: dict[str, IdempotencyRecord] = Field(default_factory=dict)
    last_checkpoint: str | None = None


class CheckpointRecord(BaseModel):
    """Lightweight rolling checkpoint metadata (<4 KB state.json + .prt/.asm copy)."""

    model_config = ConfigDict(extra="forbid")

    checkpoint_id: str
    model_ref: str
    revision: int
    state_hash: str
    backup_path: str
    state_path: str
    created_at: str


@runtime_checkable
class WorkspaceStorePort(Protocol):
    """Port abstracting .creo_v2 workspace state persistence."""

    def root_dir(self) -> Path: ...

    def resolve_model_path(self, target: ModelRef) -> Path: ...

    def model_exists_on_disk(self, target: ModelRef) -> bool: ...

    def get_model_entry(self, target: ModelRef) -> ModelIndexEntry: ...

    def save_model_entry(self, target: ModelRef, entry: ModelIndexEntry) -> None: ...

    def create_checkpoint(
        self,
        target: ModelRef,
        *,
        revision: int,
        state_hash: str,
    ) -> CheckpointRecord: ...

    def restore_checkpoint_file(self, checkpoint: CheckpointRecord, target: ModelRef) -> Path: ...

    def get_checkpoint(self, checkpoint_id: str) -> CheckpointRecord | None: ...

    def load_skeleton(self) -> SkeletonDocument: ...

    def save_skeleton(self, doc: SkeletonDocument) -> Path: ...

    def save_ingest_artifact(self, ingest_id: str, payload: dict[str, Any]) -> Path: ...

    def save_report(self, report_id: str, payload: dict[str, Any]) -> Path: ...

    def list_locks(self) -> list[ModelIndexEntry]: ...
