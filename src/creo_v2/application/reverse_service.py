"""ReverseService: zero-Creo reverse engineering orchestration delegating through ReverseEnginePort."""

from __future__ import annotations

import inspect
import threading
from typing import Any

from creo_v2.application.job_manager import DEFAULT_SYNC_BUDGET_SECONDS, JobManager
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.ports.media import ProgressCallback
from creo_v2.ports.reverse_engine import ReverseEnginePort, ReverseMode

VALID_REVERSE_MODES: frozenset[ReverseMode] = frozenset(
    {
        "video_ingest",
        "image_trace",
        "caliper_blueprint",
        "mesh_align",
        "mesh_slice",
        "fit_feedback",
    }
)


def _supports_kwarg(fn: Any, kwarg: str) -> bool:
    try:
        sig = inspect.signature(fn)
    except (TypeError, ValueError):
        return False
    for param in sig.parameters.values():
        if param.name == kwarg or param.kind == inspect.Parameter.VAR_KEYWORD:
            return True
    return False


class ReverseService:
    """Delegates reverse-engineering workflows strictly through ReverseEnginePort (DIP)."""

    def __init__(
        self,
        reverse_engine: ReverseEnginePort | None,
        jobs: JobManager,
        *,
        sync_budget_s: float = DEFAULT_SYNC_BUDGET_SECONDS,
    ) -> None:
        self._engine = reverse_engine
        self._jobs = jobs
        self._sync_budget_s = sync_budget_s

    def run(
        self,
        *,
        mode: str,
        inputs: dict[str, Any],
        progress_cb: ProgressCallback | None = None,
    ) -> dict[str, Any]:
        if mode not in VALID_REVERSE_MODES:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Invalid reverse mode '{mode}'. Allowed: {', '.join(sorted(VALID_REVERSE_MODES))}.",
                stage="reverse",
                guide_topic="sop",
            )
        if self._engine is None:
            raise CreoV2Error(
                ErrorCode.CAPABILITY_UNAVAILABLE,
                "Reverse-engineering extension (adapters/reverse_ext) is not installed or enabled.",
                stage="reverse",
                fix_hint="Install optional extras via: pip install -e '.[re]'",
            )
        engine = self._engine

        def _invoke(report: ProgressCallback, _cancel: threading.Event) -> dict[str, Any]:
            if mode == "video_ingest":
                if _supports_kwarg(engine.video_ingest, "progress_cb"):
                    res = engine.video_ingest(inputs, progress_cb=report)
                else:
                    report("analyzing", 0.35)
                    res = engine.video_ingest(inputs)
            elif mode == "image_trace":
                report("image_trace", 0.4)
                res = engine.image_trace(inputs)
            elif mode == "caliper_blueprint":
                report("caliper_blueprint", 0.5)
                res = engine.caliper_blueprint(inputs)
            elif mode == "mesh_align":
                report("mesh_align", 0.4)
                res = engine.mesh_align(inputs)
            elif mode == "mesh_slice":
                report("mesh_slice", 0.4)
                res = engine.mesh_slice(inputs)
            else:
                report("fit_feedback", 0.5)
                res = engine.fit_feedback(inputs)
            return res.to_compact_dict()

        if mode == "video_ingest":
            return self._jobs.run_with_progress(
                "creo_reverse:video_ingest",
                _invoke,
                sync_budget_s=self._sync_budget_s,
                progress_cb=progress_cb,
            )

        def _direct_report(stage: str, prog: float) -> None:
            if progress_cb is not None:
                try:
                    progress_cb(stage, prog)
                except Exception:
                    pass

        out = _invoke(_direct_report, threading.Event())
        _direct_report("done", 1.0)
        return out
