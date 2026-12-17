"""Reverse-engineering skeleton, dimension provenance/tier gate, and 4 offline anomaly rules.

Strictly vendor-agnostic and zero-I/O: contains no external SDK or provider names.
"""

from __future__ import annotations

import math
import re
from enum import Enum
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

from creo_v2.domain.models import MaterialProfile, PartProfile, SurfaceFinish
from creo_v2.domain.tolerances import FitCategory

PART_ID_RE = re.compile(r"^[a-zA-Z0-9_-]{1,31}$")
DIM_MIN_MM = 0.1
DIM_MAX_MM = 2000.0
AUDIO_VISION_MISMATCH_MM = 0.1
CHAIN_MISMATCH_MM = 0.3

# Standard diameters (mm) used to flag ambiguous Ø/R spoken values.
STANDARD_DIAMETERS_MM: tuple[float, ...] = (
    1.0,
    1.2,
    1.5,
    1.6,
    2.0,
    2.5,
    3.0,
    3.5,
    4.0,
    4.5,
    5.0,
    6.0,
    8.0,
    10.0,
    12.0,
)


class DimensionSource(str, Enum):
    """Mandatory 5-level provenance enum for every skeleton dimension."""

    CALIPER = "caliper"
    STL_SLICE = "stl_slice"
    ASTRA_VISION = "astra_vision"
    AUDIO_SPOKEN = "audio_spoken"
    INFERRED = "inferred"


class ConfidenceTier(str, Enum):
    """Derived 3-tier gating classification."""

    L1_HARD = "L1_HARD"
    L2_SOFT = "L2_SOFT"
    L3_DRAFT = "L3_DRAFT"


class DimensionCriticality(str, Enum):
    """Criticality bucket controlling draft preview vs factory_package hard blocking."""

    CRITICAL_MATING = "critical_mating"
    ENVELOPE = "envelope"
    WALL_DRAFT = "wall_draft"
    COSMETIC = "cosmetic"


class AnomalyCode(str, Enum):
    """Four offline anomaly detection rules."""

    AUDIO_VISION_MISMATCH = "AUDIO_VISION_MISMATCH"
    SANITY_OUTLIER = "SANITY_OUTLIER"
    DIAMETER_RADIUS_AMBIGUITY = "Ø_R_AMBIGUITY"
    CHAIN_MISMATCH = "CHAIN_MISMATCH"


SOURCE_DEFAULT_TIER: dict[DimensionSource, ConfidenceTier] = {
    DimensionSource.CALIPER: ConfidenceTier.L1_HARD,
    DimensionSource.STL_SLICE: ConfidenceTier.L1_HARD,
    DimensionSource.AUDIO_SPOKEN: ConfidenceTier.L2_SOFT,
    DimensionSource.INFERRED: ConfidenceTier.L2_SOFT,
    DimensionSource.ASTRA_VISION: ConfidenceTier.L3_DRAFT,
}

SOURCE_AUTHORITY_RANK: dict[DimensionSource, int] = {
    DimensionSource.CALIPER: 5,
    DimensionSource.STL_SLICE: 4,
    DimensionSource.AUDIO_SPOKEN: 3,
    DimensionSource.INFERRED: 2,
    DimensionSource.ASTRA_VISION: 1,
}

CRITICAL_BUCKETS: frozenset[DimensionCriticality] = frozenset(
    {
        DimensionCriticality.CRITICAL_MATING,
        DimensionCriticality.ENVELOPE,
        DimensionCriticality.WALL_DRAFT,
    }
)


class DimensionProvenance(BaseModel):
    """Single dimension entry inside .creo_v2/skeleton.yaml with provenance & tier gate."""

    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    value_mm: float = Field(ge=DIM_MIN_MM, le=DIM_MAX_MM)
    raw_value_mm: float | None = Field(default=None, ge=DIM_MIN_MM, le=DIM_MAX_MM)
    source: DimensionSource
    tier: ConfidenceTier | None = None
    confidence: float = Field(default=1.0, ge=0.0, le=1.0)
    verified: bool = False
    evidence_ts: str | None = Field(default=None, max_length=32)
    criticality: DimensionCriticality = DimensionCriticality.ENVELOPE
    part_id: str | None = Field(default=None, max_length=31)
    is_diameter: bool | None = None
    screen_value_mm: float | None = Field(default=None, ge=DIM_MIN_MM, le=DIM_MAX_MM)
    audio_value_mm: float | None = Field(default=None, ge=DIM_MIN_MM, le=DIM_MAX_MM)
    notes: str | None = Field(default=None, max_length=200)

    @field_validator("part_id")
    @classmethod
    def _validate_part_id(cls, value: str | None) -> str | None:
        if value is not None and not PART_ID_RE.match(value):
            raise ValueError(f"Invalid part_id {value!r}: must match ^[a-zA-Z0-9_-]{{1,31}}$")
        return value

    @model_validator(mode="after")
    def _derive_tier(self) -> DimensionProvenance:
        if self.raw_value_mm is None:
            self.raw_value_mm = self.value_mm
        default_tier = SOURCE_DEFAULT_TIER[self.source]
        if self.tier is None:
            if self.verified and self.source == DimensionSource.CALIPER:
                self.tier = ConfidenceTier.L1_HARD
            else:
                self.tier = default_tier
        # Never allow an unverified low-authority source to claim L1_HARD.
        if self.source in (DimensionSource.ASTRA_VISION, DimensionSource.AUDIO_SPOKEN):
            if not self.verified and self.tier == ConfidenceTier.L1_HARD:
                self.tier = default_tier
        return self

    @property
    def is_l1_verified(self) -> bool:
        return self.tier == ConfidenceTier.L1_HARD and self.verified

    @property
    def is_factory_ready(self) -> bool:
        if self.criticality not in CRITICAL_BUCKETS:
            return True
        return self.is_l1_verified


class MatingPairSpec(BaseModel):
    """Cross-part mating specification anchored to the shared skeleton."""

    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    pair_id: str
    fit_category: FitCategory
    male_part: str
    female_part: str
    nominal_diameter_mm: float = Field(ge=0.5, le=200.0)
    center_xyz_mm: tuple[float, float, float]
    axis: tuple[float, float, float] = (0.0, 0.0, 1.0)
    parting_z_mm: float = 0.0
    radial_clearance_mm: float | None = Field(default=None, ge=-0.5, le=2.0)
    axial_clearance_mm: float | None = Field(default=None, ge=0.0, le=5.0)
    verified: bool = False
    feature_dim_map: dict[str, str] = Field(default_factory=dict)

    @field_validator("pair_id", "male_part", "female_part")
    @classmethod
    def _validate_identifier(cls, value: str) -> str:
        if not PART_ID_RE.match(value):
            raise ValueError(f"Invalid identifier {value!r}: must match ^[a-zA-Z0-9_-]{{1,31}}$")
        return value


class PartInventoryEntry(BaseModel):
    """Part inventory record inside a skeleton or ingest draft."""

    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    part_id: str
    display_name: str = Field(max_length=80)
    quantity: int = Field(default=1, ge=1, le=100)
    material: MaterialProfile = "ABS"
    surface_finish: SurfaceFinish = "spark_erode"
    part_profile: PartProfile = "thin_shell"
    symmetry_pair_of: str | None = None
    asymmetry_notes: str | None = Field(default=None, max_length=200)
    bbox_mm: tuple[float, float, float] | None = None
    nominal_wall_mm: float | None = Field(default=None, ge=0.4, le=10.0)
    main_pull_dir: tuple[float, float, float] | None = None
    file_ref: str | None = Field(default=None, max_length=160)

    @field_validator("part_id", "symmetry_pair_of")
    @classmethod
    def _validate_part_ids(cls, value: str | None) -> str | None:
        if value is not None and not PART_ID_RE.match(value):
            raise ValueError(f"Invalid part_id {value!r}: must match ^[a-zA-Z0-9_-]{{1,31}}$")
        return value

    @field_validator("file_ref")
    @classmethod
    def _validate_file_ref(cls, value: str | None) -> str | None:
        if value is None:
            return None
        cleaned = value.strip().replace("\\", "/")
        if not cleaned or cleaned.startswith("//") or ".." in cleaned.split("/"):
            raise ValueError(f"Invalid or unsafe file_ref {value!r}")
        return cleaned


class AnomalyAlert(BaseModel):
    """Structured offline anomaly alert for the critical-dimension checklist."""

    model_config = ConfigDict(extra="forbid")

    code: AnomalyCode
    dim_key: str = Field(max_length=64)
    severity: Literal["error", "warning"] = "error"
    message: str = Field(max_length=240)
    evidence_ts: str | None = Field(default=None, max_length=32)
    suggested_action: str | None = Field(default=None, max_length=200)


class KeyframeHint(BaseModel):
    """Timestamp hint indicating when a part sits orthogonal on the cutting mat."""

    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    part_id: str
    view: Literal["front", "back", "left", "right", "top", "bottom"]
    timestamp_s: float = Field(ge=0.0, le=36000.0)
    notes: str | None = Field(default=None, max_length=120)

    @field_validator("part_id")
    @classmethod
    def _validate_part_id(cls, value: str) -> str:
        if not PART_ID_RE.match(value):
            raise ValueError(f"Invalid part_id {value!r}")
        return value


class VideoIngestDraft(BaseModel):
    """Untrusted external media-analysis payload strictly validated against prompt injection."""

    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    schema_version: str = Field(default="1.0", max_length=16)
    product_name: str = Field(default="toy_assembly", max_length=80)
    parts: list[PartInventoryEntry] = Field(default_factory=list, max_length=128)
    dimensions: dict[str, DimensionProvenance] = Field(default_factory=dict)
    mating_pairs: list[MatingPairSpec] = Field(default_factory=list, max_length=128)
    keyframe_hints: list[KeyframeHint] = Field(default_factory=list, max_length=128)
    kinematic_notes: list[str] = Field(default_factory=list, max_length=64)
    audio_track_analyzed: bool = True
    raw_transcript_summary: str | None = Field(default=None, max_length=500)

    @field_validator("dimensions")
    @classmethod
    def _validate_dimension_keys(
        cls, value: dict[str, DimensionProvenance]
    ) -> dict[str, DimensionProvenance]:
        for key in value:
            if not re.match(r"^[a-zA-Z0-9_.-]{1,63}$", key):
                raise ValueError(f"Invalid dimension key {key!r}")
        return value


class SkeletonDocument(BaseModel):
    """Persistent master skeleton stored in .creo_v2/skeleton.yaml."""

    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    schema_version: str = "2.2"
    product_name: str = Field(default="toy_assembly", max_length=80)
    scale_policy: Literal["1_to_1_finished_nominal"] = "1_to_1_finished_nominal"
    symmetry_plane: str = "RIGHT"
    parting_plane: str = "TOP"
    parts: dict[str, PartInventoryEntry] = Field(default_factory=dict)
    dimensions: dict[str, DimensionProvenance] = Field(default_factory=dict)
    mating_pairs: dict[str, MatingPairSpec] = Field(default_factory=dict)
    tolerance_overrides: dict[str, dict[str, float]] = Field(default_factory=dict)
    anomalies: list[AnomalyAlert] = Field(default_factory=list)

    def unverified_critical_dimensions(self) -> list[str]:
        """Return sorted keys of critical dimensions not yet promoted to verified L1_HARD."""
        return sorted(
            key for key, dim in self.dimensions.items() if not dim.is_factory_ready
        )

    def can_export_factory_package(self) -> tuple[bool, list[str]]:
        """Hard gate: factory_package blocks if ANY critical dimension is unverified."""
        missing = self.unverified_critical_dimensions()
        unverified_pairs = sorted(
            f"mating_pair:{pid}"
            for pid, pair in self.mating_pairs.items()
            if not pair.verified
        )
        blockers = missing + unverified_pairs
        return (len(blockers) == 0, blockers)


def merge_dimension_monotonic(
    existing: DimensionProvenance | None,
    incoming: DimensionProvenance,
    *,
    dim_key: str = "",
) -> tuple[DimensionProvenance, AnomalyAlert | None]:
    """Monotonic authority merge: verified L1_HARD is NEVER overwritten by lower authority."""
    if existing is None:
        return incoming, None

    if existing.is_l1_verified:
        same_or_higher = (
            incoming.is_l1_verified
            and SOURCE_AUTHORITY_RANK[incoming.source] >= SOURCE_AUTHORITY_RANK[existing.source]
        )
        if not same_or_higher:
            alert: AnomalyAlert | None = None
            if abs(existing.value_mm - incoming.value_mm) > AUDIO_VISION_MISMATCH_MM:
                alert = AnomalyAlert(
                    code=AnomalyCode.AUDIO_VISION_MISMATCH,
                    dim_key=dim_key or "unknown",
                    severity="warning",
                    message=(
                        f"保留已核销 L1_HARD 值 {existing.value_mm:.2f}mm，"
                        f"忽略低权威来源 {incoming.source.value} ({incoming.value_mm:.2f}mm)。"
                    ),
                    evidence_ts=incoming.evidence_ts,
                    suggested_action="确认是否需要以卡尺实测重新覆盖该尺寸。",
                )
            return existing, alert

    existing_rank = SOURCE_AUTHORITY_RANK[existing.source]
    incoming_rank = SOURCE_AUTHORITY_RANK[incoming.source]
    if incoming.verified and not existing.verified:
        return incoming, None
    if incoming_rank > existing_rank:
        return incoming, None
    if incoming_rank == existing_rank and incoming.confidence >= existing.confidence:
        return incoming, None
    return existing, None


def detect_dimension_anomalies(
    dimensions: dict[str, DimensionProvenance],
    *,
    parts: dict[str, PartInventoryEntry] | None = None,
    chain_checks: list[tuple[str, list[str], float]] | None = None,
) -> list[AnomalyAlert]:
    """Run all 4 mandatory offline anomaly guards over skeleton dimensions."""
    alerts: list[AnomalyAlert] = []
    parts_map = parts or {}

    for key, dim in dimensions.items():
        # Rule 1: Audio vs screen caliper reading mismatch (> 0.1 mm)
        if (
            dim.screen_value_mm is not None
            and dim.audio_value_mm is not None
            and abs(dim.screen_value_mm - dim.audio_value_mm) > AUDIO_VISION_MISMATCH_MM
        ):
            diff = abs(dim.screen_value_mm - dim.audio_value_mm)
            alerts.append(
                AnomalyAlert(
                    code=AnomalyCode.AUDIO_VISION_MISMATCH,
                    dim_key=key,
                    severity="error",
                    message=(
                        f"口述值 {dim.audio_value_mm:.2f}mm 与液晶屏读数 "
                        f"{dim.screen_value_mm:.2f}mm 偏差 {diff:.2f}mm (>0.1mm)。"
                    ),
                    evidence_ts=dim.evidence_ts,
                    suggested_action="回看时间戳卡尺屏并用 caliper_blueprint 锁定实测值。",
                )
            )

        # Rule 2: Sanity outlier (wall/hole magnitude or exceeding parent part bbox)
        lower_key = key.lower()
        if ("wall" in lower_key or "thickness" in lower_key) and (
            dim.value_mm < 0.4 or dim.value_mm > 6.0
        ):
            alerts.append(
                AnomalyAlert(
                    code=AnomalyCode.SANITY_OUTLIER,
                    dim_key=key,
                    severity="error",
                    message=f"壁厚尺寸 {key}={dim.value_mm:.2f}mm 超出塑料玩具合理范围 [0.4, 6.0]mm。",
                    evidence_ts=dim.evidence_ts,
                    suggested_action="检查是否漏读小数点（例如 1.5mm 误听为 15mm）。",
                )
            )
        elif ("pin" in lower_key or "hole" in lower_key or "shaft" in lower_key) and (
            dim.value_mm > 20.0
        ):
            alerts.append(
                AnomalyAlert(
                    code=AnomalyCode.SANITY_OUTLIER,
                    dim_key=key,
                    severity="error",
                    message=f"插销/孔径 {key}={dim.value_mm:.2f}mm 超出常规玩具合理上限 (20mm)。",
                    evidence_ts=dim.evidence_ts,
                    suggested_action="核对是否少读小数点并用卡尺复测。",
                )
            )
        elif dim.part_id and dim.part_id in parts_map:
            bbox = parts_map[dim.part_id].bbox_mm
            if bbox is not None:
                max_span = max(bbox) * 1.15 + 1.0
                if dim.value_mm > max_span:
                    alerts.append(
                        AnomalyAlert(
                            code=AnomalyCode.SANITY_OUTLIER,
                            dim_key=key,
                            severity="error",
                            message=(
                                f"尺寸 {key}={dim.value_mm:.2f}mm 超过所属零件 {dim.part_id} "
                                f"最大外包络 ({max(bbox):.2f}mm)。"
                            ),
                            evidence_ts=dim.evidence_ts,
                            suggested_action="复核小数位与所属零件归属。",
                        )
                    )

        # Rule 3: Diameter (Ø) vs Radius (R) ambiguity
        looks_circular = any(
            tok in lower_key for tok in ("dia", "hole", "pin", "shaft", "boss", "bore", "radius")
        )
        if (
            looks_circular
            and dim.is_diameter is None
            and not dim.verified
            and dim.source != DimensionSource.CALIPER
        ):
            near_std = any(math.isclose(dim.value_mm, s, abs_tol=0.05) for s in STANDARD_DIAMETERS_MM)
            if not near_std:
                alerts.append(
                    AnomalyAlert(
                        code=AnomalyCode.DIAMETER_RADIUS_AMBIGUITY,
                        dim_key=key,
                        severity="error",
                        message=(
                            f"圆形特征 {key}={dim.value_mm:.2f}mm 未标明直径 Ø / 半径 R，"
                            "且不落标准直径序列。"
                        ),
                        evidence_ts=dim.evidence_ts,
                        suggested_action="SOP 统一以直径 Ø 录入，请在复核清单明确标注直径值。",
                    )
                )

    # Rule 4: Cross-part dimensional closure chain (> 0.3 mm)
    if chain_checks:
        for chain_name, member_keys, expected_total_mm in chain_checks:
            if all(k in dimensions for k in member_keys):
                actual_sum = sum(dimensions[k].value_mm for k in member_keys)
                delta = abs(actual_sum - expected_total_mm)
                if delta > CHAIN_MISMATCH_MM:
                    alerts.append(
                        AnomalyAlert(
                            code=AnomalyCode.CHAIN_MISMATCH,
                            dim_key=chain_name,
                            severity="error",
                            message=(
                                f"闭合链 {chain_name} 累加值 {actual_sum:.2f}mm 与总控尺寸 "
                                f"{expected_total_mm:.2f}mm 偏差 {delta:.2f}mm (>0.3mm)。"
                            ),
                            suggested_action="用卡尺复测跨件总宽/对称链并统一至主骨架。",
                        )
                    )

    # Automatic left/right symmetric pair envelope check (> 0.3 mm on height/length)
    for part_id, entry in parts_map.items():
        if entry.symmetry_pair_of and entry.symmetry_pair_of in parts_map:
            peer = parts_map[entry.symmetry_pair_of]
            if entry.bbox_mm and peer.bbox_mm:
                # Non-identical width (X) is legal for male/female halves; check length/height (Y, Z)
                for axis_name, idx in (("Y", 1), ("Z", 2)):
                    diff = abs(entry.bbox_mm[idx] - peer.bbox_mm[idx])
                    if diff > CHAIN_MISMATCH_MM:
                        alerts.append(
                            AnomalyAlert(
                                code=AnomalyCode.CHAIN_MISMATCH,
                                dim_key=f"{part_id}_vs_{peer.part_id}_{axis_name}",
                                severity="warning",
                                message=(
                                    f"配对壳体 {part_id} 与 {peer.part_id} 的 {axis_name} 向尺寸"
                                    f"偏差 {diff:.2f}mm (>0.3mm)。"
                                ),
                                suggested_action="确认是否为非对称外造型差异，或存在测量误差。",
                            )
                        )

    return alerts
