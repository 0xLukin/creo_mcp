"""Local filesystem adapter implementing WorkspaceStorePort under .creo_v2/."""

from __future__ import annotations

import json
import os
import re
import shutil
import uuid
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import yaml

from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.models import ModelRef, strip_creo_version_suffix
from creo_v2.domain.reverse import SkeletonDocument
from creo_v2.ports.workspace_store import CheckpointRecord, ModelIndexEntry, WorkspaceStorePort

MAX_ROLLING_CHECKPOINTS = 20
MAX_IDEMPOTENCY_ENTRIES = 32


def _utc_now_iso() -> str:
    return datetime.now(UTC).isoformat().replace("+00:00", "Z")


def _atomic_write_text(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f"{path.name}.{uuid.uuid4().hex[:8]}.tmp")
    try:
        tmp.write_text(text, encoding="utf-8")
        os.replace(tmp, path)
    finally:
        if tmp.exists():
            tmp.unlink(missing_ok=True)


def _iter_creo_versioned_files(stripped: Path) -> list[tuple[int, Path]]:
    """Return all Creo numeric iteration files (e.g. c-1.prt.1, c-1.prt.2) matching stripped base path."""
    parent = stripped.parent
    if not parent.is_dir():
        return []
    prefix = stripped.name.lower() + "."
    pattern = re.compile(r"^" + re.escape(stripped.name) + r"\.(\d+)$", re.IGNORECASE)
    found: list[tuple[int, Path]] = []
    try:
        for child in parent.iterdir():
            if child.is_file() and child.name.lower().startswith(prefix):
                m = pattern.match(child.name)
                if m:
                    found.append((int(m.group(1)), child))
    except OSError:
        return []
    found.sort(key=lambda kv: kv[0])
    return found


def _find_latest_creo_file(base_path: Path) -> Path | None:
    """Locate exact versioned file or highest Creo numeric iteration (e.g. c-1.prt.10)."""
    stripped = Path(strip_creo_version_suffix(str(base_path)))
    # Caller explicitly passed a concrete numeric iteration path (e.g. foo.prt.2)
    if str(stripped) != str(base_path) and base_path.is_file():
        return base_path
    versioned = _iter_creo_versioned_files(stripped)
    best_ver_path = versioned[-1][1] if versioned else None
    if best_ver_path is not None:
        if stripped.is_file():
            try:
                if stripped.stat().st_mtime > best_ver_path.stat().st_mtime:
                    return stripped
            except OSError:
                pass
        return best_ver_path
    if stripped.is_file():
        return stripped
    return base_path if base_path.is_file() else None


class LocalWorkspaceStore(WorkspaceStorePort):
    """Stores .creo_v2/index.json, checkpoints/, skeleton.yaml, and ingest/ without touching existing files."""

    def __init__(self, workspace_root: Path, *, max_checkpoints: int = MAX_ROLLING_CHECKPOINTS) -> None:
        self._root = workspace_root.resolve()
        self._max_checkpoints = max(1, max_checkpoints)

    @property
    def _meta_dir(self) -> Path:
        return self._root / ".creo_v2"

    @property
    def _index_path(self) -> Path:
        return self._meta_dir / "index.json"

    @property
    def _checkpoints_dir(self) -> Path:
        return self._meta_dir / "checkpoints"

    @property
    def _skeleton_path(self) -> Path:
        return self._meta_dir / "skeleton.yaml"

    @property
    def _ingest_dir(self) -> Path:
        return self._meta_dir / "ingest"

    @property
    def _reports_dir(self) -> Path:
        return self._meta_dir / "reports"

    def root_dir(self) -> Path:
        return self._root

    def resolve_model_path(self, target: ModelRef) -> Path:
        raw_path = Path(target.ref)
        if raw_path.is_absolute():
            candidate = raw_path.resolve()
        else:
            candidate = (self._root / raw_path).resolve()
            try:
                candidate.relative_to(self._root)
            except ValueError as exc:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Model path escapes workspace root: {target.ref!r}") from exc
        if candidate.suffix == "" and not target.ref.lower().endswith((".prt", ".asm", ".drw")):
            return candidate.with_name(target.filename)
        return candidate

    def model_exists_on_disk(self, target: ModelRef) -> bool:
        return _find_latest_creo_file(self.resolve_model_path(target)) is not None

    def _read_index_raw(self) -> dict[str, Any]:
        if not self._index_path.is_file():
            return {"version": 2, "models": {}}
        try:
            data = json.loads(self._index_path.read_text(encoding="utf-8"))
            if isinstance(data, dict) and isinstance(data.get("models"), dict):
                return data
        except (OSError, ValueError):
            pass
        return {"version": 2, "models": {}}

    def _index_key(self, target: ModelRef) -> str:
        """Canonical index key: normalize workspace-local absolute paths to relative, strip Creo .N suffix."""
        try:
            resolved = self.resolve_model_path(target)
            stripped = Path(strip_creo_version_suffix(str(resolved)))
            try:
                rel = stripped.relative_to(self._root).as_posix()
                return rel.lower()
            except ValueError:
                return stripped.as_posix().lower()
        except CreoV2Error:
            return target.normalized_key

    def get_model_entry(self, target: ModelRef) -> ModelIndexEntry:
        models = self._read_index_raw()["models"]
        raw_entry = models.get(self._index_key(target)) or models.get(target.normalized_key)
        if isinstance(raw_entry, dict):
            try:
                return ModelIndexEntry.model_validate(raw_entry)
            except Exception:
                pass
        return ModelIndexEntry(ref=target.ref)

    def save_model_entry(self, target: ModelRef, entry: ModelIndexEntry) -> None:
        if len(entry.idempotency) > MAX_IDEMPOTENCY_ENTRIES:
            sorted_items = sorted(entry.idempotency.items(), key=lambda kv: kv[1].created_at)
            entry = entry.model_copy(update={"idempotency": dict(sorted_items[-MAX_IDEMPOTENCY_ENTRIES:])})
        data = self._read_index_raw()
        data["models"][self._index_key(target)] = entry.model_dump(mode="json")
        _atomic_write_text(self._index_path, json.dumps(data, ensure_ascii=False, indent=2, sort_keys=True))

    def create_checkpoint(self, target: ModelRef, *, revision: int, state_hash: str) -> CheckpointRecord:
        cp_id = f"cp_{datetime.now(UTC).strftime('%Y%m%dT%H%M%S')}_{uuid.uuid4().hex[:8]}"
        cp_dir = self._checkpoints_dir / cp_id
        cp_dir.mkdir(parents=True, exist_ok=True)
        src_file = _find_latest_creo_file(self.resolve_model_path(target))
        backup_path = cp_dir / target.filename
        if src_file is not None and src_file.is_file():
            shutil.copy2(src_file, backup_path)
        else:
            backup_path = cp_dir / f"{target.filename}.absent"
            backup_path.write_text("", encoding="utf-8")
        state_path = cp_dir / "state.json"
        record = CheckpointRecord(
            checkpoint_id=cp_id, model_ref=target.ref, revision=revision, state_hash=state_hash,
            backup_path=str(backup_path), state_path=str(state_path), created_at=_utc_now_iso(),
        )
        _atomic_write_text(state_path, json.dumps(record.model_dump(mode="json"), ensure_ascii=False, indent=2))
        self._prune_old_checkpoints()
        return record

    def _prune_old_checkpoints(self) -> None:
        if not self._checkpoints_dir.is_dir():
            return
        dirs = sorted((p for p in self._checkpoints_dir.iterdir() if p.is_dir()), key=lambda p: p.stat().st_mtime)
        for old_dir in dirs[: max(0, len(dirs) - self._max_checkpoints)]:
            shutil.rmtree(old_dir, ignore_errors=True)

    def get_checkpoint(self, checkpoint_id: str) -> CheckpointRecord | None:
        state_path = self._checkpoints_dir / checkpoint_id / "state.json"
        if not state_path.is_file():
            return None
        try:
            return CheckpointRecord.model_validate(json.loads(state_path.read_text(encoding="utf-8")))
        except Exception:
            return None

    def restore_checkpoint_file(self, checkpoint: CheckpointRecord, target: ModelRef) -> Path:
        backup, dest = Path(checkpoint.backup_path), self.resolve_model_path(target)
        stripped = Path(strip_creo_version_suffix(str(dest)))
        versioned = _iter_creo_versioned_files(stripped)
        if backup.name.endswith(".absent"):
            dest.unlink(missing_ok=True)
            stripped.unlink(missing_ok=True)
            for _, vpath in versioned:
                vpath.unlink(missing_ok=True)
            return dest
        if not backup.is_file():
            raise CreoV2Error(ErrorCode.UNKNOWN_OUTCOME, f"Checkpoint backup missing: {backup}", stage="rollback")
        dest.parent.mkdir(parents=True, exist_ok=True)
        # Purge newer dirty Creo iterations (e.g. .prt.2 written before rollback) so ProMdlFiletypeLoad
        # never reloads a post-failure iteration instead of the checkpoint backup!
        had_versioned = bool(versioned)
        for _, vpath in versioned:
            vpath.unlink(missing_ok=True)
        dest.unlink(missing_ok=True)
        stripped.unlink(missing_ok=True)
        restore_dest = stripped.with_name(f"{stripped.name}.1") if had_versioned else dest
        shutil.copy2(backup, restore_dest)
        return restore_dest

    def load_skeleton(self) -> SkeletonDocument:
        if not self._skeleton_path.is_file():
            return SkeletonDocument()
        raw = yaml.safe_load(self._skeleton_path.read_text(encoding="utf-8"))
        if not raw:
            return SkeletonDocument()
        if not isinstance(raw, dict):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Corrupted skeleton file: {self._skeleton_path}")
        return SkeletonDocument.model_validate(raw)

    def save_skeleton(self, doc: SkeletonDocument) -> Path:
        _atomic_write_text(self._skeleton_path, yaml.safe_dump(doc.model_dump(mode="json"), allow_unicode=True, sort_keys=False))
        return self._skeleton_path

    def save_ingest_artifact(self, ingest_id: str, payload: dict[str, Any]) -> Path:
        safe_id = re.sub(r"[^A-Za-z0-9_-]", "_", ingest_id)[:64] or uuid.uuid4().hex[:12]
        out_path = self._ingest_dir / f"{safe_id}.json"
        _atomic_write_text(out_path, json.dumps(payload, ensure_ascii=False, indent=2))
        return out_path

    def save_report(self, report_id: str, payload: dict[str, Any]) -> Path:
        safe_id = re.sub(r"[^A-Za-z0-9_-]", "_", report_id)[:64] or uuid.uuid4().hex[:12]
        out_path = self._reports_dir / f"{safe_id}.json"
        _atomic_write_text(out_path, json.dumps(payload, ensure_ascii=False, indent=2))
        return out_path

    def list_locks(self) -> list[ModelIndexEntry]:
        locked: list[ModelIndexEntry] = []
        for raw_entry in self._read_index_raw()["models"].values():
            if not isinstance(raw_entry, dict):
                continue
            try:
                entry = ModelIndexEntry.model_validate(raw_entry)
                if entry.lock.status != "unlocked":
                    locked.append(entry)
            except Exception:
                continue
        return locked
