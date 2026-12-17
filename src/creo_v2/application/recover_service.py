"""RecoverService: lock inspection, UNKNOWN_OUTCOME reconciliation, worker rebuild, and callback wizard."""

from __future__ import annotations

import subprocess
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.models import LockState, ModelRef
from creo_v2.ports.creo_engine import CreoEnginePort
from creo_v2.ports.workspace_store import WorkspaceStorePort

VALID_RECOVER_ACTIONS = frozenset(
    {"inspect_lock", "reconcile_accept", "reconcile_rollback", "rebuild_worker", "setup_callback"}
)
BuildRunner = Callable[[list[str], Path, float], subprocess.CompletedProcess[str]]


def _default_build_runner(cmd: list[str], cwd: Path, timeout_s: float) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        cmd,
        cwd=str(cwd),
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout_s,
        check=False,
    )


def _locate_build_script(workspace_root: Path) -> tuple[Path | None, Path]:
    """Find tools/build_worker.ps1 in workspace root or repo root fallback."""
    for base in (workspace_root, Path(__file__).resolve().parents[3]):
        cand = base / "tools" / "build_worker.ps1"
        if cand.is_file():
            return cand, base
    return None, workspace_root


def _read_sha256_file(base: Path) -> str | None:
    sha_file = base / "build" / "source.sha256"
    if sha_file.is_file():
        try:
            text = sha_file.read_text(encoding="utf-8", errors="ignore").strip()
            return text[:64] if text else None
        except OSError:
            return None
    return None


class RecoverService:
    """Isolates infrequent recovery, lock reconciliation, worker rebuild, and callback setup."""

    def __init__(
        self,
        engine: CreoEnginePort,
        store: WorkspaceStorePort,
        *,
        build_runner: BuildRunner | None = None,
    ) -> None:
        self._engine = engine
        self._store = store
        self._build_runner: BuildRunner = build_runner or _default_build_runner

    def recover(
        self, *, action: str, target: str | dict[str, Any] | ModelRef | None = None, apply: bool = False
    ) -> dict[str, Any]:
        if action not in VALID_RECOVER_ACTIONS:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Invalid recover action '{action}'. Allowed: {', '.join(sorted(VALID_RECOVER_ACTIONS))}.",
                stage="recover", guide_topic="error_recovery",
            )

        if action == "inspect_lock":
            if target is not None:
                ref = ModelRef.parse(target)
                entry = self._store.get_model_entry(ref)
                return {
                    "ok": True, "action": action,
                    "model": {"ref": ref.ref, "revision": entry.revision, "state_hash": entry.state_hash},
                    "lock": entry.lock.model_dump(exclude_none=True),
                    "last_checkpoint": entry.last_checkpoint,
                }
            locks = self._store.list_locks()
            return {
                "ok": True, "action": action, "locked_count": len(locks),
                "locks": [
                    {"ref": e.ref, "revision": e.revision, "status": e.lock.status, "reason": e.lock.reason, "checkpoint_id": e.lock.checkpoint_id}
                    for e in locks[:10]
                ],
            }

        if action == "reconcile_accept":
            if target is None:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "reconcile_accept requires 'target'.", stage="recover")
            ref = ModelRef.parse(target)
            entry = self._store.get_model_entry(ref)
            live = self._engine.inspect(ref, level="summary")
            updated = entry.model_copy(
                update={"revision": entry.revision + 1, "state_hash": live.model.state_hash or entry.state_hash, "lock": LockState(status="unlocked")}
            )
            self._store.save_model_entry(ref, updated)
            return {
                "ok": True, "action": action,
                "model": {"ref": ref.ref, "revision": updated.revision, "state_hash": updated.state_hash},
                "lock_status": "unlocked",
            }

        if action == "reconcile_rollback":
            if target is None:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "reconcile_rollback requires 'target'.", stage="recover")
            ref = ModelRef.parse(target)
            entry = self._store.get_model_entry(ref)
            cp_id = entry.lock.checkpoint_id or entry.last_checkpoint
            if not cp_id:
                if apply and not self._store.model_exists_on_disk(ref):
                    try:
                        self._engine.session_action("erase", target=ref, force_erase=True)
                    except Exception:
                        pass
                    updated = entry.model_copy(update={"lock": LockState(status="unlocked")})
                    self._store.save_model_entry(ref, updated)
                    return {
                        "ok": True, "action": action, "removed_uncommitted_file": True,
                        "model": {"ref": ref.ref, "revision": updated.revision, "state_hash": updated.state_hash},
                        "lock_status": "unlocked",
                    }
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"No checkpoint recorded for '{ref.ref}'; use reconcile_accept instead.", stage="recover")
            cp = self._store.get_checkpoint(cp_id)
            if cp is None:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Checkpoint '{cp_id}' was not found on disk.", stage="recover")
            restored = self._store.restore_checkpoint_file(cp, ref)
            is_absent = Path(cp.backup_path).name.endswith(".absent") or not restored.is_file()
            if is_absent:
                try:
                    self._engine.session_action("erase", target=ref, force_erase=True)
                except Exception:
                    pass
                new_state_hash = cp.state_hash
            else:
                reloaded = self._engine.restore_from_checkpoint(ref, str(restored))
                new_state_hash = reloaded.model.state_hash or cp.state_hash
            updated = entry.model_copy(
                update={"revision": cp.revision, "state_hash": new_state_hash, "lock": LockState(status="unlocked")}
            )
            self._store.save_model_entry(ref, updated)
            out_rb: dict[str, Any] = {
                "ok": True, "action": action, "restored_checkpoint": cp_id,
                "model": {"ref": ref.ref, "revision": updated.revision, "state_hash": updated.state_hash},
                "lock_status": "unlocked",
            }
            if is_absent:
                out_rb["removed_uncommitted_file"] = True
            return out_rb

        if action == "setup_callback":
            res = self._engine.setup_callback(apply=apply)
            readiness = str(res.get("readiness") or ("ready" if res.get("configured") else "unknown"))
            requires_restart = bool(
                res["requires_creo_restart"] if "requires_creo_restart" in res else (apply or readiness != "ready")
            )
            instruction = str(
                res.get("instruction")
                or "Add protkdat to config.pro and restart Creo once (not required for hard-surface plastic toys)."
            )[:180]
            out: dict[str, Any] = {
                "ok": True, "action": action, "readiness": readiness,
                "requires_creo_restart": requires_restart,
                "config_pro_updated": bool(res.get("config_pro_updated", res.get("configured", False))),
                "instruction": instruction,
            }
            for key in ("reason", "protkdat_line", "config_pro_path"):
                val = res.get(key)
                if isinstance(val, str) and val:
                    out[key] = val[:240]
            return out

        return self._rebuild_worker(apply=apply)

    def _rebuild_worker(self, *, apply: bool) -> dict[str, Any]:
        script_path, repo_base = _locate_build_script(self._store.root_dir())
        worker_exe = repo_base / "build" / "creo_worker.exe"
        if script_path is None:
            raise CreoV2Error(
                ErrorCode.CAPABILITY_UNAVAILABLE,
                "Build script tools/build_worker.ps1 not found.",
                stage="rebuild_worker",
                fix_hint="Ensure tools/build_worker.ps1 exists in the repository root.",
            )
        if not apply:
            return {
                "ok": True,
                "action": "rebuild_worker",
                "applied": False,
                "script_path": str(script_path),
                "worker_exe_exists": worker_exe.is_file(),
                "source_sha256": _read_sha256_file(repo_base),
                "next_step": "Pass apply=True to run tools/build_worker.ps1 and rebuild build/creo_worker.exe.",
            }

        started = time.monotonic()
        cmd = ["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", str(script_path)]
        try:
            proc = self._build_runner(cmd, repo_base, 300.0)
        except subprocess.TimeoutExpired as exc:
            raise CreoV2Error(
                ErrorCode.REGEN_FAILED,
                "tools/build_worker.ps1 timed out after 300s.",
                stage="rebuild_worker",
            ) from exc
        except OSError as exc:
            raise CreoV2Error(
                ErrorCode.CAPABILITY_UNAVAILABLE,
                f"Failed to launch PowerShell build script: {exc}",
                stage="rebuild_worker",
            ) from exc

        elapsed_ms = int((time.monotonic() - started) * 1000)
        combined = f"{proc.stdout or ''}\n{proc.stderr or ''}".strip()
        tail = combined[-320:] if combined else ""
        if proc.returncode != 0:
            raise CreoV2Error(
                ErrorCode.REGEN_FAILED,
                f"rebuild_worker failed (exit={proc.returncode}): {tail[:240]}",
                stage="rebuild_worker",
                fix_hint="Inspect MSVC / Creo Toolkit SDK environment and retry tools/build_worker.ps1.",
            )
        return {
            "ok": True,
            "action": "rebuild_worker",
            "applied": True,
            "exit_code": proc.returncode,
            "worker_exe": str(worker_exe),
            "worker_exe_exists": worker_exe.is_file(),
            "source_sha256": _read_sha256_file(repo_base),
            "elapsed_ms": elapsed_ms,
            "output_tail": tail[-180:] if tail else "build succeeded",
            "next_step": "Call creo_session(action='restart_daemon') to load the rebuilt worker.",
        }
