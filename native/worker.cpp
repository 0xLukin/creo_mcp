#include "pch.h"
#include "worker_core.h"
#include "surface_loft_panel.h"
#include "panel_protocol.h"
#include "callback_runtime.h"
#include "worker_daemon.h"

std::string utf8(const std::wstring &s) {
    int n = WideCharToMultiByte(CP_UTF8, 0, s.data(), (int)s.size(), nullptr, 0, nullptr, nullptr);
    std::string r(n, '\0');
    WideCharToMultiByte(CP_UTF8, 0, s.data(), (int)s.size(), &r[0], n, nullptr, nullptr);
    return r;
}
std::wstring wide(const std::string &s) {
    int n = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, s.data(), (int)s.size(), nullptr, 0);
    if (!n && !s.empty())
        throw PRO_TK_BAD_INPUTS;
    std::wstring r(n, L'\0');
    if (n)
        MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), &r[0], n);
    return r;
}
std::string json_string(const std::wstring &s) {
    std::string r = "\"";
    for (unsigned char c : utf8(s)) {
        if (c == '"' || c == '\\') {
            r += '\\';
            r += c;
        } else if (c < 32) {
            char b[7];
            sprintf_s(b, "\\u%04x", c);
            r += b;
        } else
            r += c;
    }
    return r + '"';
}
void path(ProPath dest, const std::wstring &value) {
    if (value.size() >= PRO_PATH_SIZE)
        throw PRO_TK_BAD_INPUTS;
    wcscpy_s(dest, PRO_PATH_SIZE, value.c_str());
}
ProError connect_creo(ProProcessHandle *process, unsigned int timeout_seconds) {
    char empty[] = "";
    char *selected = nullptr;
    size_t length = 0;
    _dupenv_s(&selected, &length, "CREO_MCP_SESSION_ID");
    std::string expected = selected ? selected : "";
    free(selected);
    ProBoolean random = PRO_B_FALSE;
    ProError error = ProEngineerConnect(expected.empty() ? empty : expected.data(), empty, empty,
                                        empty, PRO_B_FALSE, timeout_seconds, &random, process);
    // Toolkit can fall back to another session if the requested session vanished.
    // Reject that fallback before reading or modifying any model.
    if (!error && !expected.empty()) {
        ProConnectionId actual;
        error = ProEngineerConnectIdGet(actual);
        if (error || expected != actual) {
            ProEngineerDisconnect(process, timeout_seconds < 15 ? timeout_seconds : 15);
            return error ? error : PRO_TK_E_NOT_FOUND;
        }
    }
    return error;
}

int wmain(int argc, wchar_t *argv[]) {
    // H13: a no-Toolkit build identity probe. The digest and every feature flag
    // below are compile-time facts of this executable; nothing is read from the
    // machine's SDK headers or from the Creo release at run time.
    if (argc == 2 && !wcscmp(argv[1], L"build-info")) {
        const char *loft_state = creo_mcp_surface_loft_sdk_state();
        J info = {
            {"identity_schema", 1},
#ifdef CREO_MCP_BUILD_SOURCE_DIGEST
            {"source_digest", CREO_MCP_BUILD_SOURCE_DIGEST},
#else
            {"source_digest", nullptr},
#endif
            {"features",
             {{"surface_loft",
               {{"available", std::string(loft_state) == "compiled"},
                {"state", loft_state},
                {"sdk_requirements",
                 J::array({"PRO_E_BNBLN_CURVES", "PRO_E_BNBLN_1DIR", "PRO_E_BNBLN_2DIR",
                           "PRO_E_BNBLN_DIR_CURVES", "PRO_E_BNBLN_TAN_COND"})},
                {"missing_sdk_requirements",
                 std::string(loft_state) == "compiled"
                     ? J::array()
                     : J::array({"PRO_E_BNBLN_CURVES", "PRO_E_BNBLN_1DIR", "PRO_E_BNBLN_2DIR",
                                 "PRO_E_BNBLN_DIR_CURVES", "PRO_E_BNBLN_TAN_COND"})}}},
              {"surface_loft_panel",
               {{"available", std::string(creo_mcp_surface_loft_panel_state()) == "ready"},
                {"state", creo_mcp_surface_loft_panel_state()},
                {"sdk_requirements",
                 J::array({"ProMacroLoad", "ProCmdCmdIdFind", "ProCmdBracketFuncAdd"})},
                {"missing_sdk_requirements", J::array()},
                {"missing_backend", std::string(creo_mcp_surface_loft_panel_state()) == "ready"
                                        ? J::array()
                                        : J::array({"surface_loft_panel"})}}}}},
        };
        printf("%s\n", info.dump().c_str());
        return 0;
    }
    if (argc == 5 && !wcscmp(argv[1], L"daemon")) {
        wchar_t *end = nullptr;
        long idle = wcstol(argv[3], &end, 10);
        if (!end || *end || idle < 5 || idle > 3600)
            return 2;
        return run_worker_daemon(argv[2], static_cast<unsigned int>(idle), argv[4]);
    }
    if (argc == 3 && !wcscmp(argv[1], L"generic")) {
        std::ifstream f(std::wstring(argv[2]) + L"\\request.json");
        J request;
        f >> request;
        return request["model"].value("model_type", "part") == "drawing" ? run_drawing(argv[2])
                                                                         : run_generic(argv[2]);
    }
    if (argc == 2 && !wcscmp(argv[1], L"constants")) {
        J result = J::object();
        for (auto p : creo_mcp_toolkit_constants())
            result[p.first] = p.second;
        printf("%s\n", result.dump().c_str());
        return 0;
    }

    const bool callback_probe =
        (argc == 2 || argc == 3) && wcscmp(argv[1], L"callback-status") == 0;
    const bool probe =
        callback_probe || ((argc == 2 || argc == 3) && wcscmp(argv[1], L"status") == 0);
    if (!probe)
        return 2;

    unsigned int probe_timeout = 30;
    if (argc == 3) {
        wchar_t *end = nullptr;
        long value = wcstol(argv[2], &end, 10);
        if (!end || *end || value < 1 || value > 30)
            return 2;
        probe_timeout = (unsigned int)value;
    }

    ProProcessHandle process = {};
    ProError result = connect_creo(&process, probe_timeout);
    const bool connected = (result == PRO_TK_NO_ERROR);
    ProError disconnect_code = PRO_TK_NO_ERROR;

    if (callback_probe) {
        J state = {{"connected", connected},
                   {"toolkit_code", result},
                   {"connection_state", connected ? "connected" : "connection_failed"}};
        if (connected) {
            wchar_t executable[MAX_PATH];
            GetModuleFileNameW(nullptr, executable, MAX_PATH);
            ProToolkitDllHandle verified = nullptr;
            std::string command;
            state["direct_blend_callback"] = callback_runtime_status(
                std::filesystem::path(executable).parent_path(), verified, command);
            disconnect_code =
                ProEngineerDisconnect(&process, probe_timeout < 15 ? probe_timeout : 15);
            if (disconnect_code) {
                state["connected"] = false;
                state["connection_state"] = "disconnect_failed";
            }
        }
        state["disconnect_code"] = disconnect_code;
        printf("%s\n", state.dump().c_str());
        return result ? 20 : 0;
    }

    std::wstring name;
    int type = -1, current_code = -8, release = 0, name_code = 0;
    if (connected) {
        ProMdl current = nullptr;
        current_code = ProMdlCurrentGet(&current);
        if (!current_code) {
            ProMdlName value = {};
            name_code = ProMdlMdlnameGet(current, value);
            if (!name_code)
                name = value;
            ProMdlType t;
            ProMdlTypeGet(current, &t);
            type = t;
        }
        ProEngineerReleaseNumericversionGet(&release);
        disconnect_code =
            ProEngineerDisconnect(&process, probe_timeout < 15 ? probe_timeout : 15);
    }
    const char *connection_state = connected ? "connected" : "connection_failed";
    if (result == PRO_TK_NOT_EXIST)
        connection_state = "no_session";
    else if (result == PRO_TK_E_NOT_FOUND)
        connection_state = "not_found_or_unreadable";
    else if (result == PRO_TK_E_AMBIGUOUS)
        connection_state = "ambiguous";
    printf("{\"connected\":%s,\"connection_state\":\"%s\",\"toolkit_code\":%d,\"current_"
           "model\":%s,\"current_model_code\":%d,\"name_read_code\":%d,\"model_type\":%d,"
           "\"release_numeric\":%d,\"disconnect_code\":%d,\"feature_creation_license\":"
           "\"requires_actual_modeling_test\"}\n",
           connected ? "true" : "false", connection_state, result, json_string(name).c_str(),
           current_code, name_code, type, release, disconnect_code);
    return result ? 20 : 0;
}
