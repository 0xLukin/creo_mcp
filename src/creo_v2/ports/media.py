"""Media analysis abstract port (Protocol) for zero-extra-fee audio/video reverse ingestion."""

from __future__ import annotations

from collections.abc import Callable
from typing import Any, Literal, Protocol, runtime_checkable

from pydantic import BaseModel, ConfigDict, Field

from creo_v2.domain.reverse import VideoIngestDraft

MediaBackendName = Literal["auto", "codex_cli", "paste", "api"]
FallbackReason = Literal[
    "CODEX_CLI_MISSING",
    "CODEX_CLI_OUTDATED",
    "MODEL_ROLLOUT_UNAVAILABLE",
    "CODEX_EXEC_TIMEOUT",
    "CODEX_OUTPUT_INVALID",
]
ProgressCallback = Callable[[str, float], None]


class MediaBackendStatus(BaseModel):
    """Two-stage probe status of a media analysis backend."""

    model_config = ConfigDict(extra="forbid")

    backend: MediaBackendName
    available: bool
    supports_video: bool = False
    supports_images: bool = False
    version: str | None = None
    fallback_reason: FallbackReason | None = None
    detail: str | None = None
    upgrade_cmd: str | None = None


class MediaAnalysisRequest(BaseModel):
    """Normalized request passed to MediaAnalysisPort.analyze."""

    model_config = ConfigDict(extra="forbid")

    backend: MediaBackendName = "auto"
    media_paths: list[str] = Field(default_factory=list)
    orbit_video_path: str | None = None
    raw_payload: str | None = None
    model_override: str | None = None
    extract_ortho_frames: bool = True
    timeout_seconds: int = Field(default=120, ge=5, le=300)
    prompt_text: str | None = None
    workspace_root: str | None = None


class RawMediaOutput(BaseModel):
    """Output returned by MediaAnalysisPort.analyze (strictly validated or fallback_required)."""

    model_config = ConfigDict(extra="forbid")

    status: Literal["ok", "fallback_required"] = "ok"
    backend_used: MediaBackendName
    draft: VideoIngestDraft | None = None
    raw_json: dict[str, Any] = Field(default_factory=dict)
    audio_track_analyzed: bool = True
    ortho_keyframes: list[str] = Field(default_factory=list)
    fallback_backend: MediaBackendName | None = None
    fallback_reason: FallbackReason | None = None
    upgrade_cmd: str | None = None
    prompt_resource: str = "creo://guide/astra_prompt"
    next_step: str | None = None
    warnings: list[str] = Field(default_factory=list)


@runtime_checkable
class MediaAnalysisPort(Protocol):
    """Provider-agnostic media analysis port implemented by reverse_ext adapters."""

    def probe(self, backend: MediaBackendName = "auto") -> MediaBackendStatus: ...

    def analyze(
        self,
        request: MediaAnalysisRequest,
        *,
        progress_cb: ProgressCallback | None = None,
    ) -> RawMediaOutput: ...
