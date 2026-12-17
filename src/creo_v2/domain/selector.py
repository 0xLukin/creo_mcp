"""Frozen Selector v2 specification: semantic queries, version-pinned raw IDs, and tri-state results."""

from __future__ import annotations

from enum import Enum
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, ValidationError, model_validator

from creo_v2.domain.errors import CreoV2Error, ErrorCode

SelectEntityKind = Literal["face", "edge", "body", "datum", "feature"]
SelectorRole = Literal["top", "bottom", "side", "inner", "outer"]
CurveType = Literal["line", "arc", "circle"]
SelectorCardinality = Literal["one", "many"]


class SelectorStatus(str, Enum):
    """Strict tri-state selector resolution result."""

    MATCHED = "MATCHED"
    AMBIGUOUS = "AMBIGUOUS"
    NOT_FOUND = "NOT_FOUND"


class BBoxFilter(BaseModel):
    """Axis-aligned 3D bounding box constraint."""

    model_config = ConfigDict(extra="forbid")

    min: tuple[float, float, float]
    max: tuple[float, float, float]

    @model_validator(mode="after")
    def _validate_bounds(self) -> BBoxFilter:
        for idx, (lo, hi) in enumerate(zip(self.min, self.max, strict=True)):
            if lo > hi:
                raise ValueError(f"bbox.min[{idx}] ({lo}) > bbox.max[{idx}] ({hi})")
        return self


class SelectorWhere(BaseModel):
    """Frozen unified predicate set for Selector v2."""

    model_config = ConfigDict(extra="forbid")

    feature: str | None = None
    role: SelectorRole | None = None
    normal: tuple[float, float, float] | None = None
    adjacent_normals: list[tuple[float, float, float]] | None = None
    point: tuple[float, float, float] | None = None
    bbox: BBoxFilter | None = None
    curve_type: CurveType | None = None
    radius_mm: float | tuple[float, float] | None = None
    length_mm: float | tuple[float, float] | None = None
    area_mm2: float | tuple[float, float] | None = None
    tol_mm: float = Field(default=0.05, gt=0.0, le=50.0)
    tol_deg: float = Field(default=1.0, gt=0.0, le=45.0)

    @model_validator(mode="after")
    def _validate_non_empty_and_ranges(self) -> SelectorWhere:
        predicate_fields = (
            self.feature,
            self.role,
            self.normal,
            self.adjacent_normals,
            self.point,
            self.bbox,
            self.curve_type,
            self.radius_mm,
            self.length_mm,
            self.area_mm2,
        )
        if all(v is None for v in predicate_fields):
            raise ValueError("Selector 'where' must specify at least one predicate")
        for name in ("radius_mm", "length_mm", "area_mm2"):
            val = getattr(self, name)
            if isinstance(val, tuple) and val[0] > val[1]:
                raise ValueError(f"{name} range lower bound exceeds upper bound")
            if isinstance(val, (int, float)) and val <= 0:
                raise ValueError(f"{name} must be positive")
        return self


class SemanticSelector(BaseModel):
    """Semantic geometry selector with strict cardinality checks."""

    model_config = ConfigDict(extra="forbid")

    select: SelectEntityKind
    where: SelectorWhere
    cardinality: SelectorCardinality = "one"
    expected_count: int | None = Field(default=None, ge=1)


class PinnedIdSelector(BaseModel):
    """Fast-path raw geometric ID selector pinned to an exact model revision."""

    model_config = ConfigDict(extra="forbid")

    id: int = Field(gt=0)
    at_revision: int = Field(ge=0)
    select: SelectEntityKind | None = None


SelectorV2 = SemanticSelector | PinnedIdSelector


class SelectorCandidate(BaseModel):
    """Candidate geometric entity returned on AMBIGUOUS or NOT_FOUND."""

    model_config = ConfigDict(extra="forbid")

    id: int
    feature: str = ""
    role: str | None = None
    point: tuple[float, float, float] | None = None
    normal: tuple[float, float, float] | None = None
    length_mm: float | None = None
    area_mm2: float | None = None
    deviation: float | None = None


class SelectorResolution(BaseModel):
    """Tri-state selector resolution envelope."""

    model_config = ConfigDict(extra="forbid")

    status: SelectorStatus
    matched_ids: list[int] = Field(default_factory=list)
    candidates: list[SelectorCandidate] = Field(default_factory=list)

    @model_validator(mode="after")
    def _validate_tri_state(self) -> SelectorResolution:
        if self.status == SelectorStatus.MATCHED and not self.matched_ids:
            raise ValueError("MATCHED selector resolution must contain matched_ids")
        if self.status != SelectorStatus.MATCHED and self.matched_ids:
            raise ValueError("AMBIGUOUS or NOT_FOUND resolution must not report matched_ids")
        return self


def parse_selector(raw: Any) -> SelectorV2:
    """Validate and parse a Selector v2 payload (semantic or revision-pinned raw ID)."""
    if isinstance(raw, (SemanticSelector, PinnedIdSelector)):
        return raw
    if not isinstance(raw, dict):
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            f"Selector v2 must be an object, got {type(raw).__name__}.",
            guide_topic="selector_v2",
            fix_hint="Use {'select': 'face', 'where': {...}} or {'id': 42, 'at_revision': 7}.",
        )
    if "id" in raw:
        if "at_revision" not in raw:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                "Raw ID selector requires 'at_revision' version pin.",
                guide_topic="selector_v2",
                fix_hint="Provide {'id': <int>, 'at_revision': <current_revision>} or use a semantic selector.",
            )
        try:
            return PinnedIdSelector.model_validate(raw)
        except ValidationError as exc:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Invalid pinned ID selector: {exc.errors()[0]['msg']}",
                guide_topic="selector_v2",
            ) from exc
    try:
        return SemanticSelector.model_validate(raw)
    except ValidationError as exc:
        first = exc.errors()[0]
        loc = ".".join(str(p) for p in first.get("loc", ()))
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            f"Invalid Selector v2 at '{loc}': {first['msg']}",
            guide_topic="selector_v2",
            fix_hint="Allowed where keys: feature, role, normal, adjacent_normals, point, bbox, curve_type, radius_mm, length_mm, area_mm2, tol_mm, tol_deg.",
        ) from exc


def verify_selector_revision(selector: SelectorV2, current_revision: int) -> None:
    """Reject stale revision-pinned raw ID selectors offline before touching Creo."""
    if isinstance(selector, PinnedIdSelector) and selector.at_revision != current_revision:
        raise CreoV2Error(
            ErrorCode.STALE_REVISION,
            f"Pinned selector id={selector.id} expects revision {selector.at_revision}, "
            f"but current model revision is {current_revision}.",
            guide_topic="selector_v2",
            fix_hint="Re-inspect the model to obtain fresh IDs or switch to a semantic Selector v2.",
        )
