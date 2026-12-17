"""Native pipe IPC adapter public exports."""

from __future__ import annotations

from creo_v2.adapters.native_pipe.daemon_client import NativePipeCreoEngine, default_pipe_name
from creo_v2.adapters.native_pipe.framing import (
    FRAME_HEADER_SIZE,
    FRAME_MAGIC,
    MAX_FRAME_BYTES,
    decode_frame_header,
    decode_frame_payload,
    encode_frame,
)
from creo_v2.adapters.native_pipe.win32_ipc import (
    cross_process_mutex,
    mutex_name_for_session,
    send_v2_frame_over_pipe,
)

__all__ = [
    "FRAME_HEADER_SIZE",
    "FRAME_MAGIC",
    "MAX_FRAME_BYTES",
    "NativePipeCreoEngine",
    "cross_process_mutex",
    "decode_frame_header",
    "decode_frame_payload",
    "default_pipe_name",
    "encode_frame",
    "mutex_name_for_session",
    "send_v2_frame_over_pipe",
]
