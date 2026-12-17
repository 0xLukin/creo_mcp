"""Offline reverse-engineering engine abstract port (Protocol) and compact result DTO."""

from __future__ import annotations

from typing import Any, Literal, Protocol, runtime_checkable

from pydantic import BaseModel, ConfigDict, Field

from creo_v2.domain.reverse import AnomalyAlert
from creo_v2.ports.media import ProgressCallback

ReverseMode = Literal[
    "video_ingest",
    "image_trace",
    "caliper_blueprint",
    "mesh_align",
    "mesh_slice",
    "fit_feedback",
]


class ReverseResult(BaseModel):
    """Compact result returned by ReverseEnginePort operations (envelope <= 1,536 bytes)."""

    model_config = ConfigDict(extra="forbid")

    ok: bool = True
    mode: ReverseMode
    status: Literal["ok", "fallback_required"] = "ok"
    summary: dict[str, Any] = Field(default_factory=dict)
    skeleton_path: str | None = None
    ingest_artifact_path: str | None = None
    review_checklist: list[dict[str, Any]] = Field(default_factory=list)
    anomalies: list[AnomalyAlert] = Field(default_factory=list)
    ortho_keyframes: list[str] = Field(default_factory=list)
    sketch_yaml: str | None = None
    fallback: dict[str, Any] | None = None
    warnings: list[str] = Field(default_factory=list)
    next_step: str | None = None

    def to_compact_dict(self) -> dict[str, Any]:
        """Produce a compact dict keeping responses within the 1,536-byte MCP budget."""
        out: dict[str, Any] = {
            "ok": self.ok,
            "mode": self.mode,
            "status": self.status,
        }
        if self.summary:
            out["summary"] = self.summary
        if self.skeleton_path:
            out["skeleton_path"] = self.skeleton_path
        if self.ingest_artifact_path:
            out["ingest_artifact_path"] = self.ingest_artifact_path
        if self.ortho_keyframes:
            out["ortho_keyframes"] = self.ortho_keyframes[:6]
        if self.anomalies:
            out["anomalies"] = [
                {
                    "code": a.code.value,
                    "dim_key": a.dim_key,
                    "severity": a.severity,
                    "message": a.message[:100],
                }
                for a in self.anomalies[:5]
            ]
        if self.review_checklist:
            out["review_checklist_count"] = len(self.review_checklist)
            out["review_checklist_preview"] = self.review_checklist[:5]
        if self.sketch_yaml is not None:
            out["sketch_yaml"] = self.sketch_yaml
        if self.fallback:
            out.update(self.fallback)
        if self.warnings:
            out["warnings"] = self.warnings[:4]
        if self.next_step:
            out["next_step"] = self.next_step
        return out


@runtime_checkable
class ReverseEnginePort(Protocol):
    """Port abstracting all zero-Creo reverse-engineering modes."""

    def video_ingest(
        self, inputs: dict[str, Any], *, progress_cb: ProgressCallback | None = None
    ) -> ReverseResult: ...

    def image_trace(self, inputs: dict[str, Any]) -> ReverseResult: ...

    def caliper_blueprint(self, inputs: dict[str, Any]) -> ReverseResult: ...

    def mesh_align(self, inputs: dict[str, Any]) -> ReverseResult: ...

    def mesh_slice(self, inputs: dict[str, Any]) -> ReverseResult: ...

    def fit_feedback(self, inputs: dict[str, Any]) -> ReverseResult: ...
