"""Abstract port (Protocol) and DTO for quantitative CPU visual comparison (IoU, Chamfer, overlay)."""

from __future__ import annotations

from typing import Any, Protocol, runtime_checkable

from pydantic import BaseModel, ConfigDict, Field


class VisualDiffResult(BaseModel):
    """Quantitative comparison result between reference photo and CAD render."""

    model_config = ConfigDict(extra="ignore")

    iou: float = 0.0
    chamfer_px: float = 0.0
    chamfer_norm_pct: float = 0.0
    aspect_ratio_ref: float = 1.0
    aspect_ratio_rendered: float = 1.0
    aspect_ratio_diff_pct: float = 0.0
    registration_shift_px: tuple[float, float] = (0.0, 0.0)
    registration_scale: float = 1.0
    quadrant_diff_pct: dict[str, float] = Field(default_factory=dict)
    verdict: str = "PASS"
    suggestions: list[str] = Field(default_factory=list)
    overlay_path: str | None = None
    overlay_size_bytes: int = 0
    overlay_bytes: bytes | None = None
    backend: str = "opencv_cpu"
    elapsed_ms: int = 0
    raw_metrics: dict[str, Any] = Field(default_factory=dict)


@runtime_checkable
class VisualDiffPort(Protocol):
    """Port implemented via adapters/reverse_ext/visual_diff.py (wired only in mcp/bootstrap.py)."""

    def compare(
        self,
        ref_img_path: str,
        rendered_img_path: str,
        out_overlay_path: str,
        *,
        max_overlay_kb: int = 150,
    ) -> VisualDiffResult: ...
