#pragma once

#include <string>

// FEAT-151: Persistent warm-connection worker daemon over a local Win32 Named
// Pipe. Holds a single ProEngineerConnect session across consecutive generic
// jobs, resets all per-job global state before each dispatch, and cleanly
// disconnects and exits after idle_seconds without work.
int run_worker_daemon(const std::wstring &pipe_name, unsigned int idle_seconds,
                      const std::wstring &state_file);
