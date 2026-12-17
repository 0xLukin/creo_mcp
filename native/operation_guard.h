// operation_guard.h - C++ execution-entry state guard and mutex for creo_worker.
//
// Inspired by OperationGuard's pre-flight vs post-mutation separation, adapted
// natively for PTC Creo Pro/TOOLKIT (Win32 named mutex + ProModeCurrentGet +
// ProMdlCurrentGet/ProMdlTypeGet).
#pragma once

#include "worker_core.h"
#include <ProMode.h>

namespace creo_mcp::guard {

// Structured error codes returned in native_result.json ("error_code" / "guard.error_code").
inline constexpr const char *ERR_EXECUTION_LOCKED = "ERR_EXECUTION_LOCKED";
inline constexpr const char *ERR_SKETCH_ACTIVE = "ERR_SKETCH_ACTIVE";
inline constexpr const char *ERR_NO_ACTIVE_MODEL = "ERR_NO_ACTIVE_MODEL";
inline constexpr const char *ERR_WRONG_MODEL_TYPE = "ERR_WRONG_MODEL_TYPE";
inline constexpr const char *ERR_MODEL_HANDLE_INVALID = "ERR_MODEL_HANDLE_INVALID";
inline constexpr const char *ERR_STATE_GUARD_FAILED = "ERR_STATE_GUARD_FAILED";

struct GuardSnapshot {
    int creo_mode = PRO_MODE_UNUSED;
    std::string creo_mode_name = "unknown";
    int mode_query_code = PRO_TK_NO_ERROR;
    bool has_active_model = false;
    int active_model_type = -1;
    std::string active_model_name;
    int active_model_query_code = PRO_TK_NO_ERROR;
};

class GuardFailure : public std::runtime_error {
  public:
    GuardFailure(std::string error_code, std::string message, bool pre_flight_rejection,
                 bool mutation_started, GuardSnapshot snapshot = {});

    const std::string &code() const noexcept {
        return code_;
    }
    bool pre_flight_rejection() const noexcept {
        return pre_flight_rejection_;
    }
    bool mutation_started() const noexcept {
        return mutation_started_;
    }
    const GuardSnapshot &snapshot() const noexcept {
        return snapshot_;
    }

  private:
    std::string code_;
    bool pre_flight_rejection_;
    bool mutation_started_;
    GuardSnapshot snapshot_;
};

// Cross-process RAII mutex guarding Pro/TOOLKIT execution inside creo_worker.exe.
// Complements Python's toolkit.lock so stray workers or direct invocations cannot
// touch the same Creo session concurrently.
class NativeExecutionMutex {
  public:
    explicit NativeExecutionMutex(unsigned long timeout_ms = 2000);
    ~NativeExecutionMutex();

    NativeExecutionMutex(const NativeExecutionMutex &) = delete;
    NativeExecutionMutex &operator=(const NativeExecutionMutex &) = delete;

    bool acquired() const noexcept {
        return acquired_;
    }
    bool abandoned_recovered() const noexcept {
        return abandoned_recovered_;
    }
    const std::string &mutex_name() const noexcept {
        return mutex_name_;
    }

  private:
    HANDLE handle_ = nullptr;
    bool acquired_ = false;
    bool abandoned_recovered_ = false;
    std::string mutex_name_;
};

const char *creo_mode_name(int mode) noexcept;
const char *creo_mdl_type_name(int mdl_type) noexcept;
bool is_pre_flight_guard_code(const std::string &code) noexcept;

// Capture current Creo mode and active model without mutating state.
GuardSnapshot capture_guard_snapshot();

// Intercept suspended Sketcher mode before any feature/model API runs.
GuardSnapshot check_sketcher_not_active(bool mutation_started = false);

// Check active session model presence and optional expected ProMdlType.
GuardSnapshot check_active_model_guard(bool require_active, ProMdlType expected_type,
                                       bool check_expected_type, bool mutation_started = false);

// Validate target model handle and type before dispatching a feature operation.
void check_target_model_handle(ProMdl target, ProMdlType expected_type, bool mutation_started);

// Serialize a GuardFailure into the structured "guard" receipt block.
J build_guard_receipt(const GuardFailure &failure, bool lock_acquired,
                      bool abandoned_recovered = false);

// Serialize a healthy pre-flight snapshot (attached to successful or normal receipts).
J build_guard_ok_receipt(const GuardSnapshot &snapshot, bool lock_acquired,
                         bool abandoned_recovered = false);

} // namespace creo_mcp::guard
