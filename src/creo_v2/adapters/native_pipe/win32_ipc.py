"""Strict Win32 OVERLAPPED Named Pipe I/O and Local\\ cross-process mutex."""

from __future__ import annotations

import ctypes
import os
import threading
import time
from collections.abc import Iterator
from contextlib import contextmanager
from ctypes import wintypes

from creo_v2.adapters.native_pipe.framing import (
    FRAME_HEADER_SIZE,
    decode_frame_header,
    decode_frame_payload,
    encode_frame,
)
from creo_v2.domain.errors import CreoV2Error, ErrorCode

_GENERIC_RW = 0x80000000 | 0x40000000
_OPEN_EXISTING = 3
_FILE_FLAG_OVERLAPPED = 0x40000000
_INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
_ERROR_PIPE_BUSY = 231
_ERROR_IO_PENDING = 997
_WAIT_OBJECT_0 = 0x00000000
_WAIT_ABANDONED = 0x00000080
_WAIT_TIMEOUT = 0x00000102

_FALLBACK_LOCKS: dict[str, threading.Lock] = {}
_FALLBACK_GUARD = threading.Lock()


class _OVERLAPPED(ctypes.Structure):
    _fields_ = [
        ("Internal", ctypes.c_size_t),
        ("InternalHigh", ctypes.c_size_t),
        ("Offset", wintypes.DWORD),
        ("OffsetHigh", wintypes.DWORD),
        ("hEvent", wintypes.HANDLE),
    ]


if os.name == "nt":
    _k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    _CreateFileW = _k32.CreateFileW
    _CreateFileW.argtypes = (wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, wintypes.LPVOID, wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE)
    _CreateFileW.restype = wintypes.HANDLE
    _WaitNamedPipeW = _k32.WaitNamedPipeW
    _WaitNamedPipeW.argtypes = (wintypes.LPCWSTR, wintypes.DWORD)
    _WaitNamedPipeW.restype = wintypes.BOOL
    _CreateEventW = _k32.CreateEventW
    _CreateEventW.argtypes = (wintypes.LPVOID, wintypes.BOOL, wintypes.BOOL, wintypes.LPCWSTR)
    _CreateEventW.restype = wintypes.HANDLE
    _ResetEvent = _k32.ResetEvent
    _ResetEvent.argtypes = (wintypes.HANDLE,)
    _ResetEvent.restype = wintypes.BOOL
    _WriteFile = _k32.WriteFile
    _WriteFile.argtypes = (wintypes.HANDLE, wintypes.LPCVOID, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), ctypes.POINTER(_OVERLAPPED))
    _WriteFile.restype = wintypes.BOOL
    _ReadFile = _k32.ReadFile
    _ReadFile.argtypes = (wintypes.HANDLE, wintypes.LPVOID, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), ctypes.POINTER(_OVERLAPPED))
    _ReadFile.restype = wintypes.BOOL
    _GetOverlappedResult = _k32.GetOverlappedResult
    _GetOverlappedResult.argtypes = (wintypes.HANDLE, ctypes.POINTER(_OVERLAPPED), ctypes.POINTER(wintypes.DWORD), wintypes.BOOL)
    _GetOverlappedResult.restype = wintypes.BOOL
    _CancelIoEx = _k32.CancelIoEx
    _CancelIoEx.argtypes = (wintypes.HANDLE, ctypes.POINTER(_OVERLAPPED))
    _CancelIoEx.restype = wintypes.BOOL
    _WaitForSingleObject = _k32.WaitForSingleObject
    _WaitForSingleObject.argtypes = (wintypes.HANDLE, wintypes.DWORD)
    _WaitForSingleObject.restype = wintypes.DWORD
    _CreateMutexW = _k32.CreateMutexW
    _CreateMutexW.argtypes = (wintypes.LPVOID, wintypes.BOOL, wintypes.LPCWSTR)
    _CreateMutexW.restype = wintypes.HANDLE
    _ReleaseMutex = _k32.ReleaseMutex
    _ReleaseMutex.argtypes = (wintypes.HANDLE,)
    _ReleaseMutex.restype = wintypes.BOOL
    _CloseHandle = _k32.CloseHandle
    _CloseHandle.argtypes = (wintypes.HANDLE,)
    _CloseHandle.restype = wintypes.BOOL


def mutex_name_for_session(session_fp: str) -> str:
    """Return non-privileged Local\\ cross-process mutex name."""
    safe = "".join(ch if ch.isalnum() or ch in "_-" else "_" for ch in (session_fp or "default"))
    return f"Local\\CreoMcpV2PipeLock_{safe[:48]}"


@contextmanager
def cross_process_mutex(name: str, *, timeout_ms: int = 5000) -> Iterator[None]:
    """Acquire a Local\\ Win32 named mutex (or in-process lock on non-Windows)."""
    if os.name != "nt":
        with _FALLBACK_GUARD:
            lock = _FALLBACK_LOCKS.setdefault(name, threading.Lock())
        if not lock.acquire(timeout=timeout_ms / 1000.0):
            raise CreoV2Error(ErrorCode.TOOLKIT_BUSY, f"Timed out waiting for mutex {name}.", stage="native_ipc")
        try:
            yield
        finally:
            lock.release()
        return

    handle = _CreateMutexW(None, False, name)
    if not handle:
        raise CreoV2Error(ErrorCode.DAEMON_UNAVAILABLE, f"CreateMutexW({name}) failed ({ctypes.get_last_error()}).", stage="native_ipc")
    try:
        wait_res = _WaitForSingleObject(handle, wintypes.DWORD(max(0, timeout_ms)))
        if wait_res == _WAIT_TIMEOUT:
            raise CreoV2Error(ErrorCode.TOOLKIT_BUSY, f"Another Creo MCP process holds {name}.", stage="native_ipc")
        if wait_res not in (_WAIT_OBJECT_0, _WAIT_ABANDONED):
            raise CreoV2Error(ErrorCode.DAEMON_UNAVAILABLE, f"WaitForSingleObject({name}) failed (0x{wait_res:x}).", stage="native_ipc")
        try:
            yield
        finally:
            _ReleaseMutex(handle)
    finally:
        _CloseHandle(handle)


def _await_overlapped(handle: wintypes.HANDLE, event: wintypes.HANDLE, ov: _OVERLAPPED, deadline: float, op: str) -> int:
    remaining_ms = int((deadline - time.monotonic()) * 1000.0)
    if remaining_ms <= 0:
        _CancelIoEx(handle, ctypes.byref(ov))
        raise TimeoutError(f"Timed out awaiting overlapped {op}")
    wait_res = _WaitForSingleObject(event, wintypes.DWORD(remaining_ms))
    if wait_res != _WAIT_OBJECT_0:
        _CancelIoEx(handle, ctypes.byref(ov))
        if wait_res == _WAIT_TIMEOUT:
            raise TimeoutError(f"Timed out awaiting overlapped {op}")
        raise OSError(f"WaitForSingleObject failed during {op} (0x{wait_res:x})")
    transferred = wintypes.DWORD(0)
    if not _GetOverlappedResult(handle, ctypes.byref(ov), ctypes.byref(transferred), False):
        raise OSError(f"GetOverlappedResult failed after {op} (Win32={ctypes.get_last_error()})")
    return int(transferred.value)


def _overlapped_write_all(handle: wintypes.HANDLE, event: wintypes.HANDLE, data: bytes, deadline: float) -> None:
    view, offset, total = memoryview(data), 0, len(data)
    while offset < total:
        if time.monotonic() >= deadline:
            raise TimeoutError("Timed out writing to Creo daemon pipe")
        chunk = bytes(view[offset:])
        _ResetEvent(event)
        ov = _OVERLAPPED(hEvent=event)
        written = wintypes.DWORD(0)
        ok = _WriteFile(handle, chunk, len(chunk), ctypes.byref(written), ctypes.byref(ov))
        n = int(written.value)
        if not ok:
            err = ctypes.get_last_error()
            if err != _ERROR_IO_PENDING:
                raise OSError(f"WriteFile failed (Win32={err})")
            n = _await_overlapped(handle, event, ov, deadline, "WriteFile")
        if n == 0:
            raise OSError("WriteFile transferred 0 bytes")
        offset += n


def _overlapped_read_exact(handle: wintypes.HANDLE, event: wintypes.HANDLE, length: int, deadline: float) -> bytes:
    if length == 0:
        return b""
    chunks: list[bytes] = []
    remaining = length
    while remaining > 0:
        if time.monotonic() >= deadline:
            raise TimeoutError("Timed out reading from Creo daemon pipe")
        read_size = min(remaining, 65536)
        buf = ctypes.create_string_buffer(read_size)
        _ResetEvent(event)
        ov = _OVERLAPPED(hEvent=event)
        got = wintypes.DWORD(0)
        ok = _ReadFile(handle, buf, read_size, ctypes.byref(got), ctypes.byref(ov))
        n = int(got.value)
        if not ok:
            err = ctypes.get_last_error()
            if err != _ERROR_IO_PENDING:
                raise OSError(f"ReadFile failed (Win32={err})")
            n = _await_overlapped(handle, event, ov, deadline, "ReadFile")
        if n == 0:
            raise OSError("Pipe closed before complete frame arrived")
        chunks.append(buf.raw[:n])
        remaining -= n
    return b"".join(chunks)


def send_v2_frame_over_pipe(
    pipe_name: str, payload: dict[str, object], *, connect_timeout_ms: int = 2000, io_timeout_s: float = 30.0
) -> dict[str, object]:
    """Perform one strict OVERLAPPED 0x02 frame exchange over a Win32 Named Pipe."""
    if os.name != "nt":
        raise CreoV2Error(ErrorCode.DAEMON_UNAVAILABLE, "Win32 Named Pipe is Windows-only.", stage="native_ipc")
    raw_out = encode_frame(payload)
    deadline = time.monotonic() + max(0.5, io_timeout_s)
    handle = _CreateFileW(pipe_name, _GENERIC_RW, 0, None, _OPEN_EXISTING, _FILE_FLAG_OVERLAPPED, None)
    if handle == _INVALID_HANDLE_VALUE:
        if ctypes.get_last_error() == _ERROR_PIPE_BUSY and _WaitNamedPipeW(pipe_name, wintypes.DWORD(connect_timeout_ms)):
            handle = _CreateFileW(pipe_name, _GENERIC_RW, 0, None, _OPEN_EXISTING, _FILE_FLAG_OVERLAPPED, None)
    if handle == _INVALID_HANDLE_VALUE:
        raise ConnectionError(f"Unable to connect to pipe {pipe_name} (Win32={ctypes.get_last_error()})")

    event = _CreateEventW(None, True, False, None)
    if not event:
        _CloseHandle(handle)
        raise OSError(f"CreateEventW failed (Win32={ctypes.get_last_error()})")
    try:
        _overlapped_write_all(handle, event, raw_out, deadline)
        header = _overlapped_read_exact(handle, event, FRAME_HEADER_SIZE, deadline)
        _, body_len = decode_frame_header(header)
        body = _overlapped_read_exact(handle, event, body_len, deadline)
        return decode_frame_payload(body)
    finally:
        _CloseHandle(event)
        _CloseHandle(handle)
