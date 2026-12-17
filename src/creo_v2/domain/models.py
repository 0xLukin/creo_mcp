"""Core domain models: ModelRef, fingerprints, receipts, lock states, jobs."""

from __future__ import annotations

import re
from pathlib import PurePosixPath
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, field_validator

from creo_v2.domain.errors import ActionableError, CreoV2Error, ErrorCode

ModelType = Literal["part", "assembly", "drawing"]
PartProfile = Literal["thin_shell", "solid_mechanism", "wheel_revolve", "raw"]
MaterialProfile = Literal["ABS", "POM", "PP", "PVC", "PC"]
SurfaceFinish = Literal["polish", "spark_erode", "texture_fine", "texture_heavy"]

_EXT_TO_TYPE: dict[str, ModelType] = {
    ".prt": "part",
    ".asm": "assembly",
    ".drw": "drawing",
}
_TYPE_TO_EXT: dict[ModelType, str] = {
    "part": ".prt",
    "assembly": ".asm",
    "drawing": ".drw",
}
_CREO_VERSION_SUFFIX_RE = re.compile(r"^(.*?\.(?:prt|asm|drw))\.\d+$", re.IGNORECASE)
_SAFE_MODEL_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,30}$")


def strip_creo_version_suffix(raw: str) -> str:
    """Strip trailing Creo numeric iteration suffix such as '.prt.10' -> '.prt'."""
    match = _CREO_VERSION_SUFFIX_RE.match(raw)
    return match.group(1) if match else raw


class ModelRef(BaseModel):
    """Unified workspace-relative path or Creo session model reference."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    ref: str
    model_name: str
    model_type: ModelType = "part"
    is_path: bool = True

    @field_validator("ref")
    @classmethod
    def _validate_ref(cls, value: str) -> str:
        cleaned = value.strip()
        if not cleaned:
            raise ValueError("ModelRef cannot be empty")
        if cleaned.startswith("\\\\") or cleaned.startswith("//"):
            raise ValueError("UNC or device paths are forbidden in ModelRef")
        normalized = cleaned.replace("\\", "/")
        parts = PurePosixPath(normalized).parts
        if ".." in parts:
            raise ValueError("Parent directory traversal ('..') is forbidden in ModelRef")
        return normalized

    @classmethod
    def parse(
        cls,
        raw: str | dict[str, Any] | ModelRef,
        *,
        default_type: ModelType = "part",
    ) -> ModelRef:
        """Parse string, mapping, or ModelRef into a normalized ModelRef."""
        if isinstance(raw, cls):
            return raw
        if isinstance(raw, dict):
            ref_val = raw.get("ref")
            if not isinstance(ref_val, str):
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    "ModelRef object requires a string 'ref' field.",
                    fix_hint="Pass a relative path like 'parts/shell_l.prt' or a model name.",
                )
            mtype = raw.get("model_type")
            override_type: ModelType = (
                mtype if mtype in ("part", "assembly", "drawing") else default_type
            )
            return cls.parse(ref_val, default_type=override_type)
        if not isinstance(raw, str):
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Invalid ModelRef type: {type(raw).__name__}",
                fix_hint="Pass a path string such as 'parts/shell_l.prt'.",
            )
        cleaned = raw.strip()
        if not cleaned or cleaned.startswith("\\\\") or cleaned.startswith("//"):
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Invalid or unsafe ModelRef: {raw!r}",
                fix_hint="Use a clean workspace path or session model name without UNC/device prefixes.",
            )
        normalized = cleaned.replace("\\", "/")
        if ".." in PurePosixPath(normalized).parts:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Path traversal forbidden in ModelRef: {raw!r}",
                fix_hint="Keep all ModelRef paths inside the workspace.",
            )
        base_no_ver = strip_creo_version_suffix(normalized)
        posix = PurePosixPath(base_no_ver)
        suffix = posix.suffix.lower()
        inferred_type: ModelType = _EXT_TO_TYPE.get(suffix, default_type)
        stem = posix.stem if suffix in _EXT_TO_TYPE else posix.name
        is_path = "/" in normalized or ":" in normalized or suffix in _EXT_TO_TYPE
        if not stem:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Cannot extract model name from ModelRef: {raw!r}",
            )
        return cls(
            ref=normalized,
            model_name=stem,
            model_type=inferred_type,
            is_path=is_path,
        )

    @property
    def filename(self) -> str:
        """Canonical Creo base filename (without numeric iteration suffix)."""
        ext = _TYPE_TO_EXT[self.model_type]
        return f"{self.model_name}{ext}"

    @property
    def normalized_key(self) -> str:
        """Case-insensitive canonical lookup key for index and lock tables."""
        return strip_creo_version_suffix(self.ref).lower()

    def validate_creo_name(self) -> None:
        """Ensure model_name satisfies Creo ASCII naming constraints."""
        if not _SAFE_MODEL_NAME_RE.match(self.model_name):
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Invalid Creo model name {self.model_name!r}: must match ^[A-Za-z0-9][A-Za-z0-9_-]{{0,30}}$.",
                fix_hint="Use ASCII letters, digits, underscores, or hyphens (1-31 chars, starting alphanumeric).",
            )


class ModelIdentity(BaseModel):
    """Compact model version identity."""

    model_config = ConfigDict(extra="forbid")

    ref: str
    revision: int = 0
    state_hash: str = ""


class ModelSummary(BaseModel):
    """Lightweight L1 geometry & health summary."""

    model_config = ConfigDict(extra="forbid")

    solid: bool = True
    volume_mm3: float = 0.0
    area_mm2: float = 0.0
    mass_g: float | None = None
    bbox_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)
    features: int = 0
    other_features: int = 0
    failed_features: int = 0
    bodies: int = 1
    accuracy_mm: float = 0.001
    external_refs_count: int = 0
    units: str = "mmNs"

    def to_compact_dict(self) -> dict[str, Any]:
        data: dict[str, Any] = {
            "solid": self.solid,
            "volume_mm3": round(self.volume_mm3, 3),
            "bbox_mm": [round(v, 3) for v in self.bbox_mm],
            "features": self.features,
            "accuracy_mm": self.accuracy_mm,
        }
        if self.other_features:
            data["other_features"] = self.other_features
        if self.failed_features:
            data["failed_features"] = self.failed_features
        if self.bodies != 1:
            data["bodies"] = self.bodies
        if self.external_refs_count:
            data["external_refs_count"] = self.external_refs_count
        return data


class GeometryFingerprint(BaseModel):
    """Lightweight geometry fingerprint used for write-transaction reload verification."""

    model_config = ConfigDict(extra="forbid")

    units: str = "mmNs"
    active_bodies: int = 1
    volume_mm3: float = 0.0
    area_mm2: float = 0.0
    bbox_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)
    feature_digest: str = ""

    def matches(self, other: GeometryFingerprint, *, tol: float = 1e-3) -> bool:
        if self.units != other.units:
            return False
        if self.active_bodies != other.active_bodies:
            return False
        if self.feature_digest != other.feature_digest:
            return False
        if abs(self.volume_mm3 - other.volume_mm3) > max(tol, abs(self.volume_mm3) * 1e-4):
            return False
        if abs(self.area_mm2 - other.area_mm2) > max(tol, abs(self.area_mm2) * 1e-4):
            return False
        return all(abs(a - b) <= tol for a, b in zip(self.bbox_mm, other.bbox_mm, strict=True))


class ModelChanges(BaseModel):
    """Summary of created/modified/deleted feature labels."""

    model_config = ConfigDict(extra="forbid")

    created: list[str] = Field(default_factory=list)
    modified: list[str] = Field(default_factory=list)
    deleted: list[str] = Field(default_factory=list)


class VerificationSummary(BaseModel):
    """Post-write verification indicators."""

    model_config = ConfigDict(extra="forbid")

    saved_reloaded: bool = False
    assertions_passed: bool = False
    unverified_critical_dims_count: int = 0


class ModelReceipt(BaseModel):
    """Standard compact success receipt (<= 1,536 bytes serialized)."""

    model_config = ConfigDict(extra="forbid")

    ok: bool = True
    model: ModelIdentity
    summary: ModelSummary
    changes: ModelChanges = Field(default_factory=ModelChanges)
    verified: VerificationSummary = Field(default_factory=VerificationSummary)
    produced_models: list[ModelReceipt] = Field(default_factory=list)
    warnings: list[str] = Field(default_factory=list)
    elapsed_ms: int = 0

    def to_compact_dict(self) -> dict[str, Any]:
        verified_dict: dict[str, Any] = {
            "saved_reloaded": self.verified.saved_reloaded,
            "assertions_passed": self.verified.assertions_passed,
        }
        if self.verified.unverified_critical_dims_count > 0:
            verified_dict["unverified_critical_dims_count"] = (
                self.verified.unverified_critical_dims_count
            )
        payload: dict[str, Any] = {
            "ok": self.ok,
            "model": self.model.model_dump(),
            "summary": self.summary.to_compact_dict(),
            "changes": self.changes.model_dump(),
            "verified": verified_dict,
            "produced_models": [
                {"model": m.model.model_dump(), "summary": m.summary.to_compact_dict()}
                for m in self.produced_models[:6]
            ],
            "elapsed_ms": self.elapsed_ms,
        }
        if self.warnings:
            payload["warnings"] = self.warnings[:5]
        return payload


class LockState(BaseModel):
    """Per-model write lock and UNKNOWN_OUTCOME reconciliation state."""

    model_config = ConfigDict(extra="forbid")

    status: Literal["unlocked", "writing", "unknown_outcome"] = "unlocked"
    owner: str | None = None
    reason: str | None = None
    since: str | None = None
    checkpoint_id: str | None = None
    expected_revision: int | None = None


class JobStatus(BaseModel):
    """Async background job status for operations exceeding the 25s sync budget."""

    model_config = ConfigDict(extra="forbid")

    job_id: str
    kind: str
    status: Literal[
        "queued", "running", "succeeded", "failed", "cancelled", "fallback_required"
    ] = "queued"
    stage: str = ""
    progress: float = Field(default=0.0, ge=0.0, le=1.0)
    result: dict[str, Any] | None = None
    error: ActionableError | None = None
    elapsed_ms: int = 0
