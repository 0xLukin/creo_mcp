"""In-process async job manager for operations exceeding the 25s synchronous budget.

Strictly decouples:
- `sync_budget_s` (default 25s): how long an MCP call waits synchronously before promoting to `job_id`.
- `background_timeout_s` (default 300s): how long a promoted background task may run natively before daemon kill.
"""

from __future__ import annotations

import os
import threading
import time
import uuid
from collections.abc import Callable
from concurrent.futures import Future, ThreadPoolExecutor
from concurrent.futures import TimeoutError as FuturesTimeoutError
from typing import Any

from creo_v2.domain.errors import ActionableError, CreoV2Error, ErrorCode
from creo_v2.domain.models import JobStatus
from creo_v2.ports.media import ProgressCallback

DEFAULT_SYNC_BUDGET_SECONDS = 25.0
DEFAULT_BACKGROUND_TIMEOUT_SECONDS = float(os.environ.get("CREO_V2_NATIVE_TIMEOUT_S", "300.0"))


def _clamp_progress(value: float) -> float:
    return max(0.0, min(1.0, float(value)))


class _ManagedJob:
    def __init__(
        self,
        job_id: str,
        kind: str,
        *,
        on_cancel: Callable[[], None] | None = None,
    ) -> None:
        self.job_id = job_id
        self.kind = kind
        self.started_at = time.monotonic()
        self.stage = "queued"
        self.progress = 0.0
        self.cancelled = False
        self.cancel_event = threading.Event()
        self.on_cancel = on_cancel
        self.status_str: str = "running"
        self.result: dict[str, Any] | None = None
        self.error: ActionableError | None = None
        self.finished_at: float | None = None
        self.future: Future[dict[str, Any]] | None = None

    def elapsed_ms(self) -> int:
        end = self.finished_at if self.finished_at is not None else time.monotonic()
        return int((end - self.started_at) * 1000)

    def to_status(self) -> JobStatus:
        return JobStatus(
            job_id=self.job_id,
            kind=self.kind,
            status=self.status_str,  # type: ignore[arg-type]
            stage=self.stage,
            progress=self.progress,
            result=self.result,
            error=self.error,
            elapsed_ms=self.elapsed_ms(),
        )


class JobManager:
    """Sync-first executor that transparently promotes slow calls (>25s) into tracked job_ids."""

    def __init__(
        self,
        *,
        max_workers: int = 4,
        default_sync_budget_s: float = DEFAULT_SYNC_BUDGET_SECONDS,
        default_background_timeout_s: float = DEFAULT_BACKGROUND_TIMEOUT_SECONDS,
    ) -> None:
        self._executor = ThreadPoolExecutor(max_workers=max_workers, thread_name_prefix="creo_v2_job")
        self._default_sync_budget_s = default_sync_budget_s
        self._default_background_timeout_s = max(default_background_timeout_s, default_sync_budget_s + 30.0)
        self._lock = threading.Lock()
        self._jobs: dict[str, _ManagedJob] = {}

    @property
    def background_timeout_s(self) -> float:
        return self._default_background_timeout_s

    def run_sync_or_async(
        self,
        kind: str,
        fn: Callable[[], dict[str, Any]],
        *,
        sync_budget_s: float | None = None,
        progress_cb: ProgressCallback | None = None,
        on_cancel: Callable[[], None] | None = None,
    ) -> dict[str, Any]:
        """Run `fn` synchronously up to `sync_budget_s`; degrade cleanly to `job_id` if slower."""
        return self.run_with_progress(
            kind,
            lambda _report, _cancel: fn(),
            sync_budget_s=sync_budget_s,
            progress_cb=progress_cb,
            on_cancel=on_cancel,
        )

    def run_with_progress(
        self,
        kind: str,
        fn: Callable[[ProgressCallback, threading.Event], dict[str, Any]],
        *,
        sync_budget_s: float | None = None,
        progress_cb: ProgressCallback | None = None,
        on_cancel: Callable[[], None] | None = None,
    ) -> dict[str, Any]:
        """Run `fn(report, cancel_event)` with multi-stage progress reporting and clean async promotion."""
        budget = self._default_sync_budget_s if sync_budget_s is None else sync_budget_s
        job_id = f"job_{uuid.uuid4().hex[:10]}"
        managed = _ManagedJob(job_id=job_id, kind=kind, on_cancel=on_cancel)

        def _report(stage: str, value: float) -> None:
            clamped = _clamp_progress(value)
            with self._lock:
                if managed.finished_at is None:
                    managed.stage = stage
                    managed.progress = max(managed.progress, clamped)
            if progress_cb is not None:
                try:
                    progress_cb(stage, clamped)
                except Exception:
                    pass

        def _wrapped() -> dict[str, Any]:
            _report("starting", 0.02)
            try:
                res = fn(_report, managed.cancel_event)
                with self._lock:
                    managed.result = res
                    managed.progress = 1.0
                    managed.finished_at = time.monotonic()
                    if managed.cancelled:
                        managed.status_str = "cancelled"
                        managed.stage = "cancelled"
                    elif res.get("status") == "fallback_required":
                        managed.status_str = "fallback_required"
                        managed.stage = "fallback_required"
                    else:
                        managed.status_str = "succeeded"
                        managed.stage = "done"
                if progress_cb is not None:
                    try:
                        progress_cb(managed.stage, 1.0)
                    except Exception:
                        pass
                return res
            except CreoV2Error as exc:
                with self._lock:
                    managed.error = exc.error
                    managed.status_str = "cancelled" if managed.cancelled else "failed"
                    managed.stage = "cancelled" if managed.cancelled else exc.error.stage
                    managed.finished_at = time.monotonic()
                raise
            except Exception as exc:
                err = ActionableError(
                    code=ErrorCode.UNKNOWN_OUTCOME,
                    stage=kind,
                    message=f"Unexpected error in async job '{kind}': {exc}",
                )
                with self._lock:
                    managed.error = err
                    managed.status_str = "cancelled" if managed.cancelled else "failed"
                    managed.stage = "cancelled" if managed.cancelled else kind
                    managed.finished_at = time.monotonic()
                raise CreoV2Error(err.code, err.message, stage=kind) from exc

        future = self._executor.submit(_wrapped)
        managed.future = future
        with self._lock:
            self._jobs[job_id] = managed

        try:
            return future.result(timeout=max(0.01, budget))
        except FuturesTimeoutError:
            with self._lock:
                cur_stage = managed.stage
                cur_prog = round(managed.progress, 2)
                elapsed = managed.elapsed_ms()
            return {
                "ok": True,
                "async": True,
                "job_id": job_id,
                "kind": kind,
                "status": "running",
                "stage": cur_stage,
                "progress": cur_prog,
                "elapsed_ms": elapsed,
                "next_step": f"Call creo_job(action='wait', job_id='{job_id}') to track completion.",
            }

    def get_status(self, job_id: str) -> dict[str, Any]:
        with self._lock:
            managed = self._jobs.get(job_id)
            if managed is None:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"Unknown job_id '{job_id}'.",
                    stage="job_query",
                )
            st = managed.to_status()
        return self._compact_job_response(st)

    def wait_job(self, job_id: str, *, timeout_s: float = 20.0) -> dict[str, Any]:
        with self._lock:
            managed = self._jobs.get(job_id)
            if managed is None:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"Unknown job_id '{job_id}'.",
                    stage="job_query",
                )
            future = managed.future
        if future is not None:
            try:
                future.result(timeout=max(0.1, timeout_s))
            except (FuturesTimeoutError, Exception):
                pass
        return self.get_status(job_id)

    def cancel_job(self, job_id: str) -> dict[str, Any]:
        cleanup_cb: Callable[[], None] | None = None
        with self._lock:
            managed = self._jobs.get(job_id)
            if managed is None:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"Unknown job_id '{job_id}'.",
                    stage="job_cancel",
                )
            already_done = managed.finished_at is not None
            if not already_done:
                managed.cancelled = True
                managed.cancel_event.set()
                cleanup_cb = managed.on_cancel
                if managed.future is not None and managed.future.cancel():
                    managed.status_str = "cancelled"
                    managed.stage = "cancelled"
                    managed.finished_at = time.monotonic()
                else:
                    managed.status_str = "cancelled"
                    managed.stage = "cancelling"
            st = managed.to_status()
        if cleanup_cb is not None:
            try:
                cleanup_cb()
            except Exception:
                pass
        return self._compact_job_response(st)

    @staticmethod
    def _compact_job_response(st: JobStatus) -> dict[str, Any]:
        out: dict[str, Any] = {
            "ok": st.status != "failed",
            "job_id": st.job_id,
            "kind": st.kind,
            "status": st.status,
            "stage": st.stage,
            "progress": round(st.progress, 2),
            "elapsed_ms": st.elapsed_ms,
        }
        if st.result is not None:
            # Propagate fallback_required fields transparently at terminal state
            if st.status == "fallback_required":
                for key in ("fallback_backend", "fallback_reason", "upgrade_cmd", "prompt_resource", "next_step"):
                    if key in st.result:
                        out[key] = st.result[key]
            else:
                out["result"] = st.result
        if st.error is not None:
            out["error"] = st.error.to_envelope()["error"]
        return out
