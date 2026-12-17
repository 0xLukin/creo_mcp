"""Abstract port (Protocol) and DTOs for zero-CUDA multi-view DFM pseudocolor heatmap rendering."""

from __future__ import annotations

from typing import Protocol, runtime_checkable

from pydantic import BaseModel, ConfigDict, Field

from creo_v2.domain.dfm_rules import DfmFinding, MoldComplexityEstimate

# Bitmask constants for per-triangle DFM flags emitted by C++ v2_dfm_audit.
DFM_FLAG_DRAFT_FAIL: int = 1 << 0
DFM_FLAG_THIN_WALL: int = 1 << 1
DFM_FLAG_HOTSPOT: int = 1 << 2
DFM_FLAG_THIN_STEEL: int = 1 << 3
DFM_FLAG_SHUTOFF_FAIL: int = 1 << 4
DFM_FLAG_SOLID_CORE: int = 1 << 5


class DfmMeshScalars(BaseModel):
    """Lightweight tessellated mesh & per-triangle scalar fields from C++ v2_dfm_audit."""

    model_config = ConfigDict(extra="ignore")

    vertices: list[list[float]] = Field(default_factory=list)
    triangles: list[list[int]] = Field(default_factory=list)
    tri_normals: list[list[float]] = Field(default_factory=list)
    tri_draft_deg: list[float] = Field(default_factory=list)
    tri_thickness_mm: list[float] = Field(default_factory=list)
    tri_steel_gap_mm: list[float] = Field(default_factory=list)
    tri_flags: list[int] = Field(default_factory=list)


class DfmHeatmapRequest(BaseModel):
    """Input bundle for software-rasterized 2x2 multi-view DFM pseudocolor heatmap."""

    model_config = ConfigDict(extra="forbid")

    model_name: str
    nominal_wall_mm: float = 1.4
    min_draft_deg: float = 1.0
    main_pull_dir: tuple[float, float, float] = (0.0, 0.0, 1.0)
    mesh: DfmMeshScalars
    findings: list[DfmFinding] = Field(default_factory=list)
    complexity: MoldComplexityEstimate = Field(default_factory=MoldComplexityEstimate)
    output_path: str | None = None
    max_bytes: int = 150 * 1024


class DfmHeatmapOutput(BaseModel):
    """Encoded <150KB JPEG heatmap output returned to DfmService / MCP ImageContent."""

    model_config = ConfigDict(extra="forbid")

    image_bytes: bytes
    image_mime: str = "image/jpeg"
    image_path: str | None = None
    width: int = 0
    height: int = 0
    elapsed_ms: int = 0


@runtime_checkable
class DfmHeatmapPort(Protocol):
    """Port implemented by adapters/reverse_ext/dfm_heatmap.py (zero-CUDA NumPy+Pillow)."""

    def render_heatmap(self, request: DfmHeatmapRequest) -> DfmHeatmapOutput: ...
