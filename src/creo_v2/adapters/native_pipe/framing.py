"""v2 0x02 Length-Prefixed Framing encoder/decoder (32 MB frame ceiling)."""

from __future__ import annotations

import json
import struct
from typing import Any

from creo_v2.domain.errors import CreoV2Error, ErrorCode

FRAME_MAGIC: int = 0x02
FRAME_HEADER_FORMAT: str = "<BBI"
FRAME_HEADER_SIZE: int = struct.calcsize(FRAME_HEADER_FORMAT)  # 6 bytes
MAX_FRAME_BYTES: int = 32 * 1024 * 1024  # 32 MB


def encode_frame(payload: dict[str, Any], *, flags: int = 0) -> bytes:
    """Encode a JSON dict into `[magic:1B=0x02][flags:1B][len:4B uint32 LE][UTF-8 JSON]`."""
    if not (0 <= flags <= 0xFF):
        raise ValueError(f"Frame flags must be 0..255, got {flags}")
    body = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
    if len(body) > MAX_FRAME_BYTES:
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            f"IPC frame payload ({len(body)} bytes) exceeds 32 MB limit.",
            stage="native_ipc",
        )
    header = struct.pack(FRAME_HEADER_FORMAT, FRAME_MAGIC, flags, len(body))
    return header + body


def decode_frame_header(header: bytes) -> tuple[int, int]:
    """Validate 6-byte v2 frame header and return `(flags, payload_len)`."""
    if len(header) != FRAME_HEADER_SIZE:
        raise CreoV2Error(
            ErrorCode.DAEMON_UNAVAILABLE,
            f"Incomplete IPC frame header: expected {FRAME_HEADER_SIZE} bytes, got {len(header)}.",
            stage="native_ipc",
        )
    magic, flags, payload_len = struct.unpack(FRAME_HEADER_FORMAT, header)
    if magic != FRAME_MAGIC:
        raise CreoV2Error(
            ErrorCode.DAEMON_UNAVAILABLE,
            f"Invalid IPC frame magic 0x{magic:02x}; expected 0x{FRAME_MAGIC:02x}.",
            stage="native_ipc",
        )
    if payload_len > MAX_FRAME_BYTES:
        raise CreoV2Error(
            ErrorCode.DAEMON_UNAVAILABLE,
            f"Incoming IPC frame ({payload_len} bytes) exceeds 32 MB ceiling.",
            stage="native_ipc",
        )
    return int(flags), int(payload_len)


def decode_frame_payload(body: bytes) -> dict[str, Any]:
    """Decode UTF-8 JSON body of a v2 frame into a dictionary."""
    try:
        parsed: Any = json.loads(body.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise CreoV2Error(
            ErrorCode.DAEMON_UNAVAILABLE,
            f"Corrupted JSON in IPC frame payload: {exc}",
            stage="native_ipc",
        ) from exc
    if not isinstance(parsed, dict):
        raise CreoV2Error(
            ErrorCode.DAEMON_UNAVAILABLE,
            f"IPC frame payload must be a JSON object, got {type(parsed).__name__}.",
            stage="native_ipc",
        )
    return parsed
