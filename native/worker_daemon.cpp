// worker_daemon.cpp - Single-instance dual-protocol persistent Creo 12.4 worker daemon.
//
// Protocol auto-dispatch by first byte on the named pipe:
//   '{' (0x7B) : Legacy newline-delimited JSON line protocol (100% backward compatible).
//   0x02       : v2 Length-Prefixed Framing [magic:1B=0x02][flags:1B][len:4B uint32 LE][UTF-8 JSON] (max 32MB).
//
// Concurrency & safety:
//   - Strict Win32 OVERLAPPED I/O (OVERLAPPED + manual-reset Event + WaitForSingleObject + CancelIoEx).
//   - Cross-process singleton mutex: Local\CreoMcpV2PipeLock_<session_fp>.
//   - Dedicated Ctrl-probe control pipe (<pipe_name>_ctrl) thread serving lock-free health_probe without calling Toolkit.
#include "pch.h"
#include "worker_daemon.h"
#include "worker_core.h"
#include "generic_api.h"
#include "generic_internal.h"
#include "v2_context.h"

#include <atomic>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <thread>
#include <vector>

namespace {

constexpr uint8_t kV2FrameMagic = 0x02;
constexpr uint32_t kV2MaxFrameBytes = 32U * 1024U * 1024U; // 32 MB
constexpr size_t kLegacyMaxLineBytes = 4U * 1024U * 1024U; // 4 MB safety cap for legacy lines
constexpr DWORD kIoReadTimeoutMs = 30000U;
constexpr DWORD kIoWriteTimeoutMs = 30000U;
constexpr DWORD kKeepAliveNextFrameMs = 5000U;

bool write_daemon_state(const std::wstring &state_file, const J &payload) {
    if (state_file.empty())
        return true;
    const std::wstring tmp = state_file + L".tmp";
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out)
            return false;
        const std::string body = payload.dump(2);
        out.write(body.data(), static_cast<std::streamsize>(body.size()));
        out.flush();
        if (!out)
            return false;
    }
    return MoveFileExW(tmp.c_str(), state_file.c_str(),
                       MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) != 0;
}

void remove_daemon_state(const std::wstring &state_file) {
    if (!state_file.empty())
        DeleteFileW(state_file.c_str());
}

// Strict OVERLAPPED single read with timeout + CancelIoEx on timeout/abort.
bool read_some_overlapped(HANDLE pipe, HANDLE io_event, void *buf, DWORD max_bytes,
                          DWORD &out_read, DWORD timeout_ms, HANDLE stop_event = nullptr) {
    out_read = 0;
    ResetEvent(io_event);
    OVERLAPPED ov = {};
    ov.hEvent = io_event;

    BOOL ok = ReadFile(pipe, buf, max_bytes, &out_read, &ov);
    if (ok)
        return out_read > 0;

    DWORD err = GetLastError();
    if (err == ERROR_MORE_DATA) {
        GetOverlappedResult(pipe, &ov, &out_read, FALSE);
        return out_read > 0;
    }
    if (err != ERROR_IO_PENDING)
        return false;

    DWORD wait_res = WAIT_FAILED;
    if (stop_event) {
        HANDLE handles[2] = {io_event, stop_event};
        wait_res = WaitForMultipleObjects(2, handles, FALSE, timeout_ms);
    } else {
        wait_res = WaitForSingleObject(io_event, timeout_ms);
    }

    if (wait_res != WAIT_OBJECT_0) {
        CancelIoEx(pipe, &ov);
        DWORD ignored = 0;
        GetOverlappedResult(pipe, &ov, &ignored, TRUE);
        return false;
    }

    if (!GetOverlappedResult(pipe, &ov, &out_read, FALSE)) {
        DWORD gerr = GetLastError();
        if (gerr == ERROR_MORE_DATA && out_read > 0)
            return true;
        return false;
    }
    return out_read > 0;
}

// Strict OVERLAPPED exact byte loop: reads exactly `need` bytes or fails.
bool read_exact_overlapped(HANDLE pipe, HANDLE io_event, void *dst, size_t need, DWORD timeout_ms,
                           HANDLE stop_event = nullptr) {
    auto *p = static_cast<uint8_t *>(dst);
    size_t got = 0;
    while (got < need) {
        DWORD chunk = static_cast<DWORD>(std::min<size_t>(need - got, 65536U));
        DWORD n = 0;
        if (!read_some_overlapped(pipe, io_event, p + got, chunk, n, timeout_ms, stop_event))
            return false;
        got += n;
    }
    return true;
}

// Strict OVERLAPPED full-write loop: handles partial/short writes reliably for up to 32MB payloads.
bool write_all_overlapped(HANDLE pipe, HANDLE io_event, const void *src, size_t total_bytes,
                          DWORD timeout_ms, HANDLE stop_event = nullptr) {
    const auto *p = static_cast<const uint8_t *>(src);
    size_t sent = 0;
    while (sent < total_bytes) {
        DWORD chunk = static_cast<DWORD>(std::min<size_t>(total_bytes - sent, 65536U));
        ResetEvent(io_event);
        OVERLAPPED ov = {};
        ov.hEvent = io_event;
        DWORD written = 0;
        BOOL ok = WriteFile(pipe, p + sent, chunk, &written, &ov);
        if (!ok) {
            DWORD err = GetLastError();
            if (err != ERROR_IO_PENDING)
                return false;
            DWORD wait_res = WAIT_FAILED;
            if (stop_event) {
                HANDLE handles[2] = {io_event, stop_event};
                wait_res = WaitForMultipleObjects(2, handles, FALSE, timeout_ms);
            } else {
                wait_res = WaitForSingleObject(io_event, timeout_ms);
            }
            if (wait_res != WAIT_OBJECT_0) {
                CancelIoEx(pipe, &ov);
                DWORD ignored = 0;
                GetOverlappedResult(pipe, &ov, &ignored, TRUE);
                return false;
            }
            if (!GetOverlappedResult(pipe, &ov, &written, FALSE))
                return false;
        }
        if (written == 0)
            return false;
        sent += written;
    }
    return true;
}

bool write_v2_frame(HANDLE pipe, HANDLE io_event, const J &payload, uint8_t flags = 0,
                    HANDLE stop_event = nullptr) {
    std::string body = payload.dump();
    if (body.size() > kV2MaxFrameBytes) {
        J fallback = {{"ok", false},
                      {"error",
                       {{"code", "VALIDATION_ERROR"},
                        {"message", "Response payload exceeds 32MB framing limit"}}}};
        body = fallback.dump();
    }
    uint32_t len = static_cast<uint32_t>(body.size());
    uint8_t header[6] = {
        kV2FrameMagic,
        flags,
        static_cast<uint8_t>(len & 0xFFU),
        static_cast<uint8_t>((len >> 8) & 0xFFU),
        static_cast<uint8_t>((len >> 16) & 0xFFU),
        static_cast<uint8_t>((len >> 24) & 0xFFU),
    };
    if (!write_all_overlapped(pipe, io_event, header, sizeof(header), kIoWriteTimeoutMs,
                              stop_event))
        return false;
    if (!body.empty() && !write_all_overlapped(pipe, io_event, body.data(), body.size(),
                                               kIoWriteTimeoutMs, stop_event))
        return false;
    return true;
}

bool write_legacy_line(HANDLE pipe, HANDLE io_event, const J &payload,
                       HANDLE stop_event = nullptr) {
    std::string line = payload.dump() + "\n";
    return write_all_overlapped(pipe, io_event, line.data(), line.size(), kIoWriteTimeoutMs,
                                stop_event);
}

// Read remainder of a legacy newline-delimited JSON line after first byte (`first_byte` == '{').
bool read_legacy_line_after_first(HANDLE pipe, HANDLE io_event, uint8_t first_byte,
                                  std::string &out_line, HANDLE stop_event = nullptr) {
    out_line.clear();
    out_line.push_back(static_cast<char>(first_byte));
    char ch = 0;
    for (;;) {
        DWORD n = 0;
        if (!read_some_overlapped(pipe, io_event, &ch, 1, n, kIoReadTimeoutMs, stop_event))
            return !out_line.empty();
        if (ch == '\n') {
            if (!out_line.empty() && out_line.back() == '\r')
                out_line.pop_back();
            return true;
        }
        out_line.push_back(ch);
        if (out_line.size() > kLegacyMaxLineBytes)
            return false;
    }
}

// Read remainder of a v2 framed JSON payload after first byte (`first_byte` == 0x02).
bool read_v2_frame_after_magic(HANDLE pipe, HANDLE io_event, uint8_t &out_flags,
                               std::string &out_body, std::string &out_err,
                               HANDLE stop_event = nullptr) {
    uint8_t rest[5] = {};
    if (!read_exact_overlapped(pipe, io_event, rest, sizeof(rest), kIoReadTimeoutMs, stop_event)) {
        out_err = "Truncated v2 frame header";
        return false;
    }
    out_flags = rest[0];
    uint32_t len = static_cast<uint32_t>(rest[1]) | (static_cast<uint32_t>(rest[2]) << 8) |
                   (static_cast<uint32_t>(rest[3]) << 16) |
                   (static_cast<uint32_t>(rest[4]) << 24);
    if (len == 0 || len > kV2MaxFrameBytes) {
        out_err = "Invalid v2 frame payload length: " + std::to_string(len);
        return false;
    }
    out_body.resize(len);
    if (!read_exact_overlapped(pipe, io_event, out_body.data(), len, kIoReadTimeoutMs,
                               stop_event)) {
        out_err = "Truncated v2 frame payload";
        return false;
    }
    return true;
}

bool session_still_alive(std::string &connect_id_out) {
    ProConnectionId actual = {};
    ProError err = ProEngineerConnectIdGet(actual);
    if (err != PRO_TK_NO_ERROR)
        return false;
    connect_id_out = actual;
    return true;
}

// Ctrl-probe auxiliary control pipe thread: NEVER touches Pro/TOOLKIT APIs.
// Responds immediately to health_probe (both 0x02 framed and '{' legacy line).
void ctrl_probe_control_thread(HANDLE ctrl_pipe, creov2::CtrlProbeState *wd, HANDLE stop_event) {
    HANDLE connect_ev = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    HANDLE io_ev = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    if (!connect_ev || !io_ev) {
        if (connect_ev) CloseHandle(connect_ev);
        if (io_ev) CloseHandle(io_ev);
        CloseHandle(ctrl_pipe);
        return;
    }

    while (WaitForSingleObject(stop_event, 0) != WAIT_OBJECT_0) {
        ResetEvent(connect_ev);
        OVERLAPPED ov = {};
        ov.hEvent = connect_ev;
        BOOL connected = ConnectNamedPipe(ctrl_pipe, &ov);
        if (!connected) {
            DWORD err = GetLastError();
            if (err == ERROR_IO_PENDING) {
                HANDLE handles[2] = {connect_ev, stop_event};
                DWORD wr = WaitForMultipleObjects(2, handles, FALSE, INFINITE);
                if (wr != WAIT_OBJECT_0) {
                    CancelIoEx(ctrl_pipe, &ov);
                    DWORD ignored = 0;
                    GetOverlappedResult(ctrl_pipe, &ov, &ignored, TRUE);
                    break;
                }
                DWORD tr = 0;
                if (!GetOverlappedResult(ctrl_pipe, &ov, &tr, FALSE)) {
                    DisconnectNamedPipe(ctrl_pipe);
                    continue;
                }
            } else if (err != ERROR_PIPE_CONNECTED) {
                break;
            }
        }

        uint8_t first = 0;
        DWORD n = 0;
        if (read_some_overlapped(ctrl_pipe, io_ev, &first, 1, n, 2000, stop_event) && n == 1) {
            if (first == kV2FrameMagic) {
                uint8_t flags = 0;
                std::string body, ferr;
                if (read_v2_frame_after_magic(ctrl_pipe, io_ev, flags, body, ferr, stop_event)) {
                    J snap = wd->snapshot();
                    write_v2_frame(ctrl_pipe, io_ev, snap, 0, stop_event);
                    FlushFileBuffers(ctrl_pipe);
                }
            } else if (first == '{') {
                std::string line;
                if (read_legacy_line_after_first(ctrl_pipe, io_ev, first, line, stop_event)) {
                    J snap = wd->snapshot();
                    write_legacy_line(ctrl_pipe, io_ev, snap, stop_event);
                    FlushFileBuffers(ctrl_pipe);
                }
            }
        }
        DisconnectNamedPipe(ctrl_pipe);
    }

    CloseHandle(ctrl_pipe);
    CloseHandle(connect_ev);
    CloseHandle(io_ev);
}

void handle_legacy_request(creov2::DaemonSessionState &session, HANDLE pipe, HANDLE io_ev,
                           const std::string &line, DWORD pid, const std::string &session_fp) {
    try {
        J req = J::parse(line);
        std::string cmd = req.value("cmd", "");
        if (cmd == "ping") {
            std::string live_id;
            if (session_still_alive(live_id)) {
                write_legacy_line(pipe, io_ev,
                                  {{"ok", true},
                                   {"pid", pid},
                                   {"connect_id", live_id},
                                   {"session_fingerprint", session_fp}});
            } else {
                session.ctrl_probe.creo_alive = false;
                write_legacy_line(pipe, io_ev, {{"ok", false}, {"reason", "session_disconnected"}});
                session.running = false;
            }
        } else if (cmd == "health_probe") {
            write_legacy_line(pipe, io_ev, session.ctrl_probe.snapshot());
        } else if (cmd == "shutdown") {
            write_legacy_line(pipe, io_ev, {{"ok", true}, {"stopping", true}});
            session.running = false;
        } else if (cmd == "generic") {
            session.ctrl_probe.mark_busy("generic", "legacy_generic");
            std::string job_dir_utf8 = req.value("job_dir", "");
            std::wstring job_dir = wide(job_dir_utf8);
            std::string model_type = "part";
            try {
                std::ifstream rf(job_dir + L"\\request.json");
                J rj;
                rf >> rj;
                model_type = rj["model"].value("model_type", "part");
            } catch (...) {
            }
            if (model_type == "drawing") {
                write_legacy_line(pipe, io_ev,
                                  {{"ok", false},
                                   {"fallback_cold", true},
                                   {"reason", "drawing_uses_cold_worker"}});
            } else {
                std::string live_id;
                if (!session_still_alive(live_id)) {
                    session.ctrl_probe.creo_alive = false;
                    write_legacy_line(pipe, io_ev,
                                      {{"ok", false},
                                       {"fallback_cold", true},
                                       {"reason", "session_disconnected"}});
                    session.running = false;
                } else {
                    int rc = run_generic_with_session(job_dir, &session.process);
                    write_legacy_line(pipe, io_ev, {{"ok", true}, {"returncode", rc}});
                    if (!session_still_alive(live_id)) {
                        session.ctrl_probe.creo_alive = false;
                        session.running = false;
                    }
                }
            }
            session.ctrl_probe.mark_idle();
        } else {
            write_legacy_line(pipe, io_ev, {{"ok", false}, {"reason", "unknown_command"}});
        }
    } catch (const std::exception &exc) {
        session.ctrl_probe.mark_idle();
        write_legacy_line(pipe, io_ev, {{"ok", false}, {"reason", exc.what()}});
    }
}

} // namespace

int run_worker_daemon(const std::wstring &pipe_name, unsigned int idle_seconds,
                      const std::wstring &state_file) {
    if (pipe_name.empty())
        return 2;
    if (idle_seconds == 0)
        idle_seconds = 90;

    creov2::DaemonSessionState session;
    ProError conn_err = connect_creo(&session.process, 30);
    if (conn_err != PRO_TK_NO_ERROR)
        return 20;

    std::string connect_id;
    session_still_alive(connect_id);
    std::string session_fp = recovery_session_fingerprint();
    int rel_num = 0;
    ProEngineerReleaseNumericversionGet(&rel_num);
    int win_id = -1;
    bool gui_avail = (ProWindowCurrentGet(&win_id) == PRO_TK_NO_ERROR && win_id >= 0);

    // Cross-process singleton mutex: Local\CreoMcpV2PipeLock_<session_fp>
    const std::string lock_key =
        "Local\\CreoMcpV2PipeLock_" + (session_fp.empty() ? "default" : session_fp);
    const std::wstring lock_key_w = wide(lock_key);
    HANDLE singleton_mutex = CreateMutexW(nullptr, FALSE, lock_key_w.c_str());
    if (!singleton_mutex) {
        ProEngineerDisconnect(&session.process, 15);
        return 23;
    }
    DWORD lock_wait = WaitForSingleObject(singleton_mutex, 0);
    if (lock_wait != WAIT_OBJECT_0 && lock_wait != WAIT_ABANDONED) {
        CloseHandle(singleton_mutex);
        ProEngineerDisconnect(&session.process, 15);
        return 23; // Another daemon instance already owns this Creo session
    }

    const DWORD pid = GetCurrentProcessId();
    const unsigned long long started_tick = GetTickCount64();
    wchar_t exe_buf[MAX_PATH] = {};
    GetModuleFileNameW(nullptr, exe_buf, MAX_PATH);

    {
        std::lock_guard<std::mutex> lk(session.ctrl_probe.mu);
        session.ctrl_probe.pid = pid;
        session.ctrl_probe.connect_id = connect_id;
        session.ctrl_probe.session_fingerprint = session_fp;
        session.ctrl_probe.creo_release_numeric = rel_num;
        session.ctrl_probe.gui_available = gui_avail;
        session.ctrl_probe.creo_alive = true;
        session.ctrl_probe.started_tick = started_tick;
    }

    HANDLE connect_event = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    HANDLE io_event = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    HANDLE stop_event = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    if (!connect_event || !io_event || !stop_event) {
        if (connect_event) CloseHandle(connect_event);
        if (io_event) CloseHandle(io_event);
        if (stop_event) CloseHandle(stop_event);
        ReleaseMutex(singleton_mutex);
        CloseHandle(singleton_mutex);
        ProEngineerDisconnect(&session.process, 15);
        return 21;
    }

    HANDLE pipe = CreateNamedPipeW(
        pipe_name.c_str(),
        PIPE_ACCESS_DUPLEX | FILE_FLAG_OVERLAPPED | FILE_FLAG_FIRST_PIPE_INSTANCE,
        PIPE_TYPE_BYTE | PIPE_READMODE_BYTE | PIPE_WAIT, 1, 262144, 262144, 0, nullptr);
    if (pipe == INVALID_HANDLE_VALUE) {
        CloseHandle(connect_event);
        CloseHandle(io_event);
        CloseHandle(stop_event);
        ReleaseMutex(singleton_mutex);
        CloseHandle(singleton_mutex);
        ProEngineerDisconnect(&session.process, 15);
        return 22;
    }

    const std::wstring ctrl_pipe_name = pipe_name + L"_ctrl";
    HANDLE ctrl_pipe = CreateNamedPipeW(
        ctrl_pipe_name.c_str(),
        PIPE_ACCESS_DUPLEX | FILE_FLAG_OVERLAPPED | FILE_FLAG_FIRST_PIPE_INSTANCE,
        PIPE_TYPE_BYTE | PIPE_READMODE_BYTE | PIPE_WAIT, 1, 16384, 16384, 0, nullptr);
    std::thread wd_thread;
    if (ctrl_pipe != INVALID_HANDLE_VALUE) {
        wd_thread = std::thread(ctrl_probe_control_thread, ctrl_pipe, &session.ctrl_probe, stop_event);
    }

    write_daemon_state(state_file, {{"pid", pid},
                                    {"pipe_name", utf8(pipe_name)},
                                    {"ctrl_pipe_name", utf8(ctrl_pipe_name)},
                                    {"mutex_name", lock_key},
                                    {"protocol_version", 2},
                                    {"connect_id", connect_id},
                                    {"session_fingerprint", session_fp},
                                    {"creo_release_numeric", rel_num},
                                    {"gui_available", gui_avail},
                                    {"idle_seconds", idle_seconds},
                                    {"started_tick_ms", started_tick},
                                    {"exe_path", utf8(exe_buf)},
                                    {"status", "ready"}});

    while (session.running) {
        ResetEvent(connect_event);
        OVERLAPPED ov = {};
        ov.hEvent = connect_event;
        BOOL connected_now = ConnectNamedPipe(pipe, &ov);
        if (!connected_now) {
            DWORD err = GetLastError();
            if (err == ERROR_IO_PENDING) {
                DWORD wait_ms = idle_seconds * 1000U;
                DWORD wait_res = WaitForSingleObject(connect_event, wait_ms);
                if (wait_res != WAIT_OBJECT_0) {
                    CancelIoEx(pipe, &ov);
                    DWORD ignored = 0;
                    GetOverlappedResult(pipe, &ov, &ignored, TRUE);
                    break;
                }
                DWORD transferred = 0;
                if (!GetOverlappedResult(pipe, &ov, &transferred, FALSE)) {
                    DisconnectNamedPipe(pipe);
                    continue;
                }
            } else if (err != ERROR_PIPE_CONNECTED) {
                break;
            }
        }

        // First-byte protocol auto-dispatch (supports multi-frame persistent v2 connections)
        bool first_msg = true;
        while (session.running) {
            uint8_t first_byte = 0;
            DWORD n = 0;
            DWORD read_wait = first_msg ? kIoReadTimeoutMs : kKeepAliveNextFrameMs;
            if (!read_some_overlapped(pipe, io_event, &first_byte, 1, n, read_wait) || n != 1)
                break;
            first_msg = false;

            if (first_byte == kV2FrameMagic) {
                uint8_t flags = 0;
                std::string body, ferr;
                if (!read_v2_frame_after_magic(pipe, io_event, flags, body, ferr)) {
                    write_v2_frame(pipe, io_event,
                                   {{"ok", false},
                                    {"error", {{"code", "VALIDATION_ERROR"}, {"message", ferr}}}});
                    break;
                }
                J resp;
                try {
                    J req = J::parse(body);
                    resp = creov2::v2_dispatch_request(session, req);
                } catch (const std::exception &exc) {
                    resp = {{"ok", false},
                            {"error",
                             {{"code", "VALIDATION_ERROR"},
                              {"message", std::string("Invalid JSON frame: ") + exc.what()}}}};
                }
                if (!write_v2_frame(pipe, io_event, resp, 0))
                    break;
                if (!session.running) {
                    FlushFileBuffers(pipe);
                    break;
                }
                // Keep loop open so client can pipeline multiple v2 frames on one connection
            } else if (first_byte == '{') {
                std::string line;
                if (read_legacy_line_after_first(pipe, io_event, first_byte, line))
                    handle_legacy_request(session, pipe, io_event, line, pid, session_fp);
                FlushFileBuffers(pipe);
                // Legacy protocol is one request per pipe connection
                break;
            } else {
                // Unknown protocol byte
                write_legacy_line(pipe, io_event,
                                  {{"ok", false}, {"reason", "unknown_protocol_magic"}});
                FlushFileBuffers(pipe);
                break;
            }
        }

        DisconnectNamedPipe(pipe);
    }

    SetEvent(stop_event);
    if (wd_thread.joinable())
        wd_thread.join();

    session.cleanup_all_daemon_loaded();

    CloseHandle(pipe);
    CloseHandle(connect_event);
    CloseHandle(io_event);
    CloseHandle(stop_event);
    remove_daemon_state(state_file);
    ReleaseMutex(singleton_mutex);
    CloseHandle(singleton_mutex);
    ProEngineerDisconnect(&session.process, 15);
    return 0;
}
