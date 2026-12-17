"""Canonical 11 error codes and Actionable Error schema (zero I/O)."""

from __future__ import annotations

from enum import Enum
from typing import Any

from pydantic import BaseModel, ConfigDict, Field


class ErrorCode(str, Enum):
    """Frozen set of 11 top-level canonical error codes."""

    VALIDATION_ERROR = "VALIDATION_ERROR"
    STALE_REVISION = "STALE_REVISION"
    BASELINE_DRIFT = "BASELINE_DRIFT"
    SELECTOR_AMBIGUOUS = "SELECTOR_AMBIGUOUS"
    SELECTOR_NOT_FOUND = "SELECTOR_NOT_FOUND"
    REGEN_FAILED = "REGEN_FAILED"
    ASSERTION_FAILED = "ASSERTION_FAILED"
    TOOLKIT_BUSY = "TOOLKIT_BUSY"
    DAEMON_UNAVAILABLE = "DAEMON_UNAVAILABLE"
    CAPABILITY_UNAVAILABLE = "CAPABILITY_UNAVAILABLE"
    UNKNOWN_OUTCOME = "UNKNOWN_OUTCOME"


class RollbackStatus(BaseModel):
    """Transactional rollback outcome attached to write errors."""

    model_config = ConfigDict(extra="forbid")

    attempted: bool = False
    succeeded: bool = False
    model_unchanged: bool = False
    current_revision: int | None = None
    detail: str | None = None


class ActionableError(BaseModel):
    """Structured error designed for single-turn AI self-recovery."""

    model_config = ConfigDict(extra="forbid")

    code: ErrorCode
    stage: str = "validation"
    message: str
    op_index: int | None = None
    op_label: str | None = None
    rollback: RollbackStatus | None = None
    candidates: list[dict[str, Any]] = Field(default_factory=list)
    fix_hint: str | None = None
    guide_topic: str | None = None
    details: dict[str, Any] = Field(default_factory=dict)

    def to_envelope(self) -> dict[str, Any]:
        """Serialize into a compact error envelope <= 1,536 bytes."""
        err: dict[str, Any] = {
            "code": self.code.value,
            "stage": self.stage,
            "message": self.message,
        }
        if self.op_index is not None:
            err["op_index"] = self.op_index
        if self.op_label:
            err["op_label"] = self.op_label
        if self.rollback is not None:
            rb = self.rollback.model_dump(exclude_none=True)
            err["rollback"] = rb
        if self.candidates:
            err["candidates"] = self.candidates[:5]
        if self.fix_hint:
            err["fix_hint"] = self.fix_hint
        if self.guide_topic:
            err["guide_topic"] = self.guide_topic
        if self.details:
            err["details"] = self.details
        return {"ok": False, "error": err}


class CreoV2Error(Exception):
    """Domain/application exception wrapping an ActionableError."""

    def __init__(
        self,
        code: ErrorCode,
        message: str,
        *,
        stage: str = "validation",
        op_index: int | None = None,
        op_label: str | None = None,
        rollback: RollbackStatus | None = None,
        candidates: list[dict[str, Any]] | None = None,
        fix_hint: str | None = None,
        guide_topic: str | None = None,
        details: dict[str, Any] | None = None,
    ) -> None:
        self.error = ActionableError(
            code=code,
            stage=stage,
            message=message,
            op_index=op_index,
            op_label=op_label,
            rollback=rollback,
            candidates=candidates or [],
            fix_hint=fix_hint,
            guide_topic=guide_topic,
            details=details or {},
        )
        super().__init__(message)

    def to_envelope(self) -> dict[str, Any]:
        return self.error.to_envelope()
