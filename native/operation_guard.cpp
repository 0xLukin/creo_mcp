// operation_guard.cpp - C++ execution-entry state guard and mutex for creo_worker.
#include "pch.h"
#include "operation_guard.h"

namespace creo_mcp::guard {

namespace {

unsigned long long fnv1a_64(const std::string &input) noexcept {
    unsigned long long hash = 14695981039346656037ULL;
    for (unsigned char c : input) {
        hash ^= static_cast<unsigned long long>(c);
        hash *= 1099511628211ULL;
    }
    return hash;
}

std::string build_mutex_key() {
    std::string scope;
    char *session_id = nullptr;
    size_t len = 0;
    if (_dupenv_s(&session_id, &len, "CREO_MCP_SESSION_ID") == 0 && session_id != nullptr) {
        scope = session_id;
        free(session_id);
    }
    if (scope.empty()) {
        wchar_t exe_path[MAX_PATH] = {};
        if (GetModuleFileNameW(nullptr, exe_path, MAX_PATH) > 0) {
            std::wstring dir(exe_path);
            const size_t slash = dir.find_last_of(L"\\/");
            if (slash != std::wstring::npos)
                dir.resize(slash);
            scope = utf8(dir);
        } else {
            scope = "default";
        }
    }
    char buf[64] = {};
    sprintf_s(buf, "Local\\creo_mcp_Exec_%016llx", fnv1a_64(scope));
    return std::string(buf);
}

} // namespace

GuardFailure::GuardFailure(std::string error_code, std::string message, bool pre_flight_rejection,
                           bool mutation_started, GuardSnapshot snapshot)
    : std::runtime_error(std::move(message)), code_(std::move(error_code)),
      pre_flight_rejection_(pre_flight_rejection), mutation_started_(mutation_started),
      snapshot_(std::move(snapshot)) {
}

NativeExecutionMutex::NativeExecutionMutex(unsigned long timeout_ms)
    : mutex_name_(build_mutex_key()) {
    const std::wstring wide_name = wide(mutex_name_);
    handle_ = CreateMutexW(nullptr, FALSE, wide_name.c_str());
    if (!handle_) {
        throw GuardFailure(ERR_EXECUTION_LOCKED,
                           "Failed to create native execution mutex '" + mutex_name_ +
                               "' (win32_error=" + std::to_string(GetLastError()) + ")",
                           true, false);
    }
    const DWORD wait_result = WaitForSingleObject(handle_, timeout_ms);
    if (wait_result == WAIT_OBJECT_0) {
        acquired_ = true;
        return;
    }
    if (wait_result == WAIT_ABANDONED) {
        acquired_ = true;
        abandoned_recovered_ = true;
        log("GUARD_MUTEX_ABANDONED_RECOVERED=%s\n", mutex_name_.c_str());
        return;
    }
    CloseHandle(handle_);
    handle_ = nullptr;
    if (wait_result == WAIT_TIMEOUT) {
        throw GuardFailure(ERR_EXECUTION_LOCKED,
                           "Another native creo_worker process holds the Creo execution mutex '" +
                               mutex_name_ + "'; wait for the active job to finish and retry",
                           true, false);
    }
    throw GuardFailure(
        ERR_EXECUTION_LOCKED,
        "Waiting on native execution mutex failed (wait_result=" + std::to_string(wait_result) +
            ", win32_error=" + std::to_string(GetLastError()) + ")",
        true, false);
}

NativeExecutionMutex::~NativeExecutionMutex() {
    if (handle_) {
        if (acquired_)
            ReleaseMutex(handle_);
        CloseHandle(handle_);
        handle_ = nullptr;
    }
}

const char *creo_mode_name(int mode) noexcept {
    switch (mode) {
    case PRO_MODE_UNUSED:
        return "unused";
    case PRO_MODE_SKETCHER:
        return "sketcher";
    case PRO_MODE_PART:
        return "part";
    case PRO_MODE_SHEET_METAL:
        return "sheet_metal";
    case PRO_MODE_ASSEMBLY:
        return "assembly";
    case PRO_MODE_DRAWING:
        return "drawing";
    case PRO_MODE_MANUFACTURE:
        return "manufacture";
    case PRO_MODE_MOLD:
        return "mold";
    case PRO_MODE_CAST:
        return "cast";
    case PRO_MODE_LAYOUT:
        return "layout";
    case PRO_MODE_FORMAT:
        return "format";
    case PRO_MODE_REPORT:
        return "report";
    case PRO_MODE_MARKUP:
        return "markup";
    case PRO_MODE_DIAGRAM:
        return "diagram";
    default:
        return "other";
    }
}

const char *creo_mdl_type_name(int mdl_type) noexcept {
    switch (mdl_type) {
    case PRO_MDL_PART:
        return "part";
    case PRO_MDL_ASSEMBLY:
        return "assembly";
    case PRO_MDL_DRAWING:
        return "drawing";
    case PRO_MDL_2DSECTION:
        return "section";
    case PRO_MDL_LAYOUT:
        return "layout";
    default:
        return "other";
    }
}

bool is_pre_flight_guard_code(const std::string &code) noexcept {
    return code == ERR_EXECUTION_LOCKED || code == ERR_SKETCH_ACTIVE ||
           code == ERR_NO_ACTIVE_MODEL || code == ERR_WRONG_MODEL_TYPE ||
           code == ERR_MODEL_HANDLE_INVALID || code == ERR_STATE_GUARD_FAILED;
}

GuardSnapshot capture_guard_snapshot() {
    GuardSnapshot snap;
    ProMode mode = PRO_MODE_UNUSED;
    snap.mode_query_code = ProModeCurrentGet(&mode);
    if (snap.mode_query_code == PRO_TK_NO_ERROR) {
        snap.creo_mode = static_cast<int>(mode);
        snap.creo_mode_name = creo_mode_name(snap.creo_mode);
    } else {
        snap.creo_mode = PRO_MODE_UNUSED;
        snap.creo_mode_name = "unavailable";
    }

    ProMdl current = nullptr;
    snap.active_model_query_code = ProMdlCurrentGet(&current);
    if (snap.active_model_query_code == PRO_TK_NO_ERROR && current != nullptr) {
        snap.has_active_model = true;
        ProMdlType t = PRO_MDL_UNUSED;
        if (ProMdlTypeGet(current, &t) == PRO_TK_NO_ERROR)
            snap.active_model_type = static_cast<int>(t);
        ProMdlName name_buf = {};
        if (ProMdlMdlnameGet(current, name_buf) == PRO_TK_NO_ERROR)
            snap.active_model_name = utf8(name_buf);
    }
    return snap;
}

GuardSnapshot check_sketcher_not_active(bool mutation_started) {
    GuardSnapshot snap = capture_guard_snapshot();
    if (snap.mode_query_code == PRO_TK_NO_ERROR && snap.creo_mode == PRO_MODE_SKETCHER) {
        throw GuardFailure(
            ERR_SKETCH_ACTIVE,
            "Creo is currently in suspended Sketcher mode (PRO_MODE_SKETCHER). "
            "Close or finish the active sketch in Creo before running automated modeling.",
            !mutation_started, mutation_started, snap);
    }
    return snap;
}

GuardSnapshot check_active_model_guard(bool require_active, ProMdlType expected_type,
                                       bool check_expected_type, bool mutation_started) {
    GuardSnapshot snap = check_sketcher_not_active(mutation_started);
    if (require_active && !snap.has_active_model) {
        throw GuardFailure(
            ERR_NO_ACTIVE_MODEL,
            "No active Creo model is open in the current session (ProMdlCurrentGet=" +
                std::to_string(snap.active_model_query_code) + ").",
            !mutation_started, mutation_started, snap);
    }
    if (snap.has_active_model && check_expected_type &&
        snap.active_model_type != static_cast<int>(expected_type)) {
        throw GuardFailure(ERR_WRONG_MODEL_TYPE,
                           std::string("Active model '") + snap.active_model_name + "' has type '" +
                               creo_mdl_type_name(snap.active_model_type) + "', expected '" +
                               creo_mdl_type_name(static_cast<int>(expected_type)) + "'.",
                           !mutation_started, mutation_started, snap);
    }
    return snap;
}

void check_target_model_handle(ProMdl target, ProMdlType expected_type, bool mutation_started) {
    GuardSnapshot snap = check_sketcher_not_active(mutation_started);
    if (target == nullptr) {
        throw GuardFailure(ERR_MODEL_HANDLE_INVALID,
                           "Target Creo model handle is null before operation dispatch.",
                           !mutation_started, mutation_started, snap);
    }
    ProMdlType actual = PRO_MDL_UNUSED;
    const ProError code = ProMdlTypeGet(target, &actual);
    if (code != PRO_TK_NO_ERROR) {
        throw GuardFailure(
            ERR_MODEL_HANDLE_INVALID,
            "Target Creo model handle is invalid (ProMdlTypeGet=" + std::to_string(code) + ").",
            !mutation_started, mutation_started, snap);
    }
    if (actual != expected_type) {
        throw GuardFailure(ERR_WRONG_MODEL_TYPE,
                           std::string("Target model handle has type '") +
                               creo_mdl_type_name(static_cast<int>(actual)) + "', expected '" +
                               creo_mdl_type_name(static_cast<int>(expected_type)) + "'.",
                           !mutation_started, mutation_started, snap);
    }
}

J build_guard_receipt(const GuardFailure &failure, bool lock_acquired, bool abandoned_recovered) {
    const GuardSnapshot &snap = failure.snapshot();
    return J{
        {"error_code", failure.code()},
        {"pre_flight_rejection", failure.pre_flight_rejection()},
        {"mutation_started", failure.mutation_started()},
        {"lock_acquired", lock_acquired},
        {"abandoned_lock_recovered", abandoned_recovered},
        {"creo_mode", snap.creo_mode},
        {"creo_mode_name", snap.creo_mode_name},
        {"mode_query_code", snap.mode_query_code},
        {"has_active_model", snap.has_active_model},
        {"active_model", snap.active_model_name.empty() ? J(nullptr) : J(snap.active_model_name)},
        {"active_model_type", snap.active_model_type},
    };
}

J build_guard_ok_receipt(const GuardSnapshot &snapshot, bool lock_acquired,
                         bool abandoned_recovered) {
    return J{
        {"error_code", nullptr},
        {"pre_flight_rejection", false},
        {"lock_acquired", lock_acquired},
        {"abandoned_lock_recovered", abandoned_recovered},
        {"creo_mode", snapshot.creo_mode},
        {"creo_mode_name", snapshot.creo_mode_name},
        {"mode_query_code", snapshot.mode_query_code},
        {"has_active_model", snapshot.has_active_model},
        {"active_model",
         snapshot.active_model_name.empty() ? J(nullptr) : J(snapshot.active_model_name)},
        {"active_model_type", snapshot.active_model_type},
    };
}

} // namespace creo_mcp::guard
