// Read-only runtime verification shared by status and both direct-loft entry points.
#pragma once
#include <ProToolkitDll.h>
#include <ProArray.h>
#include "callback_identity.h"

static J read_callback_json(const std::filesystem::path &file) {
    std::ifstream input(file, std::ios::binary);
    J value;
    input >> value;
    if (!value.is_object())
        throw std::runtime_error("Invalid callback metadata object");
    return value;
}

static J callback_live_identity(ProToolkitDllHandle handle) {
    unsigned char random[16];
    if (BCryptGenRandom(nullptr, random, sizeof(random), BCRYPT_USE_SYSTEM_PREFERRED_RNG) < 0)
        throw std::runtime_error("Cannot create callback probe nonce");
    constexpr char hex[] = "0123456789abcdef";
    std::string nonce;
    for (auto byte : random) {
        nonce += hex[byte >> 4];
        nonce += hex[byte & 15];
    }
    ProArgument *inputs = nullptr, *outputs = nullptr;
    J identity;
    try {
        ProError code = ProArrayAlloc(1, sizeof(ProArgument), 1, (ProArray *)&inputs);
        if (code)
            throw std::runtime_error("Cannot allocate callback probe");
        inputs[0] = {};
        wcscpy_s(inputs[0].label, L"nonce");
        inputs[0].value.type = PRO_VALUE_TYPE_WSTRING;
        auto value = wide(nonce);
        code = ProValuedataWstringSet(&inputs[0].value, value.data());
        if (code)
            throw std::runtime_error("Cannot encode callback probe");
        ProCharPath function = "CreoMcpBlendIdentity";
        ProError returned = PRO_TK_GENERAL_ERROR;
        code = ProToolkitTaskExecute(handle, function, inputs, &outputs, &returned);
        int count = 0;
        if (code || returned || !outputs || ProArraySizeGet((ProArray)outputs, &count) ||
            count != 1 || outputs[0].value.type != PRO_VALUE_TYPE_WSTRING || !outputs[0].value.v.w)
            throw std::runtime_error("Callback live identity unavailable (Toolkit " +
                                     std::to_string(code) + ", callback " +
                                     std::to_string(returned) + ")");
        identity = J::parse(utf8(outputs[0].value.v.w));
        if (identity.value("nonce", "") != nonce)
            throw std::runtime_error("Callback live identity nonce mismatch");
    } catch (...) {
        if (outputs)
            ProArgumentProarrayFree(&outputs);
        if (inputs)
            ProArgumentProarrayFree(&inputs);
        throw;
    }
    ProError freed_output = ProArgumentProarrayFree(&outputs);
    ProError freed_input = ProArgumentProarrayFree(&inputs);
    if (freed_output || freed_input)
        throw std::runtime_error("Cannot free callback probe arguments");
    identity.erase("nonce");
    return identity;
}

// BUG-120/D6: the payload DLL serves two wire generations. The probe must compare
// a deployment with the generation it declares; comparing a panel deployment with
// the blend constants read every complete panel setup as "version_mismatch".
static bool callback_matches_generation(const J &value, int protocol, int loader_abi,
                                        const char *contract) {
    return value.value("protocol", 0) == protocol && value.value("loader_abi", 0) == loader_abi &&
           value.value("contract", "") == contract;
}

static bool callback_setup_declares_panel(const J &setup) {
    return callback_matches_generation(setup, creo_mcp_panel::protocol, creo_mcp_panel::loader_abi,
                                       creo_mcp_panel::contract);
}

static bool callback_setup_generation_supported(const J &setup) {
    return callback_setup_declares_panel(setup) ||
           callback_matches_generation(setup, creo_mcp_callback::protocol,
                                       creo_mcp_callback::loader_abi, creo_mcp_callback::contract);
}

static J callback_runtime_status(const std::filesystem::path &build,
                                 ProToolkitDllHandle &verified_module, std::string &command) {
    verified_module = nullptr;
    J status = {{"readiness", "unknown"}, {"registration_status", "unknown"}};
    try {
        J setup = read_callback_json(build / L"blend_callback_setup.json");
        status["deployed"] = {
            {"dll_sha256", setup.at("dll_sha256")},   {"loader_sha256", setup.at("loader_sha256")},
            {"loader_file", setup.at("loader_file")}, {"module_file", setup.at("module_file")},
            {"protocol", setup.at("protocol")},       {"contract", setup.at("contract")}};
        status["registry_file"] = setup.at("registry_file");
        if (!callback_setup_generation_supported(setup) ||
            creo_mcp_callback::sha256(wide(setup.at("module_file"))) != setup.at("dll_sha256") ||
            creo_mcp_callback::sha256(wide(setup.at("loader_file"))) != setup.at("loader_sha256")) {
            status["readiness"] = "version_mismatch";
            status["reason"] = "worker_or_artifact_incompatible";
            status["instruction"] =
                "Rebuild this worker and prepare a matching deployment; do not model";
            return status;
        }
        std::vector<std::filesystem::path> records = {wide(setup.at("ready_file"))};
        // Old loader generations are candidates only. Their files never establish readiness.
        auto loaders = build / L"blend_loader";
        if (std::filesystem::is_directory(loaders))
            for (const auto &entry : std::filesystem::directory_iterator(loaders))
                if (entry.is_directory())
                    records.push_back(entry.path() / L"callback_result.json");
        bool recorded = false, identity_failed = false;
        J mismatch;
        for (const auto &record : records) {
            if (!std::filesystem::is_regular_file(record))
                continue;
            J state;
            try {
                state = read_callback_json(record);
            } catch (const std::exception &) {
                identity_failed = true;
                continue;
            }
            if (!state.contains("application_id"))
                continue;
            recorded = true;
            std::wstring id_value = wide(state.at("application_id"));
            if (id_value.size() >= PRO_NAME_SIZE)
                continue;
            ProName id;
            wcscpy_s(id, id_value.c_str());
            ProToolkitDllHandle handle = nullptr;
            ProError lookup = ProToolkitDllHandleGet(id, &handle);
            if (lookup == PRO_TK_E_NOT_FOUND || lookup == PRO_TK_BAD_CONTEXT)
                continue;
            if (lookup || !handle) {
                identity_failed = true;
                continue;
            }
            J loaded;
            try {
                loaded = callback_live_identity(handle);
            } catch (const std::exception &error) {
                status["probe_error"] = error.what();
                identity_failed = true;
                continue;
            }
            const bool panel_generation = callback_setup_declares_panel(setup);
            const int want_protocol =
                panel_generation ? creo_mcp_panel::protocol : creo_mcp_callback::protocol;
            const int want_abi =
                panel_generation ? creo_mcp_panel::loader_abi : creo_mcp_callback::loader_abi;
            const std::string want_contract =
                panel_generation ? creo_mcp_panel::contract : creo_mcp_callback::contract;
            bool matches = loaded.value("protocol", 0) == want_protocol &&
                           loaded.value("contract", "") == want_contract &&
                           loaded.value("loader_abi", 0) == want_abi &&
                           loaded.value("initialize_code", -1) == 0 &&
                           // A stopped loader/identity handler cannot answer the nonce.
                           // Early v3 payloads omit the optional false termination flag.
                           !loaded.value("terminated", false);
            for (const char *field : {"dll_sha256", "loader_sha256", "command", "module_file",
                                      "loader_file", "resource_root"})
                matches = matches && loaded.value(field, "") == setup.value(field, "");
            if (!matches) {
                mismatch = loaded;
                continue;
            }
            status["loaded"] = loaded;
            status["readiness"] = loaded.value("active_request", true) ? "unknown" : "ready";
            status["reason"] =
                loaded.value("active_request", true) ? "callback_busy" : "live_identity_verified";
            status["instruction"] =
                loaded.value("active_request", true)
                    ? "Inspect the previous Blend job; never reset or replay an unknown request"
                    : "Callback verified in the selected session; this is a point-in-time "
                      "observation";
            if (!loaded.value("active_request", true)) {
                verified_module = handle;
                command = setup.at("command");
            }
            return status;
        }
        if (!mismatch.is_null()) {
            status["loaded"] = mismatch;
            status["readiness"] = "version_mismatch";
            status["reason"] = "loaded_deployment_differs";
            status["next_action"] = "restart_creo_then_start_registered_application";
            if (mismatch.value("loader_file", "") != setup.value("loader_file", ""))
                status["next_action"] =
                    "restart_creo_read_persistent_registration_or_refresh_session_entry";
            status["instruction"] =
                "Preserve loaded files. Finish known jobs, normally restart Creo, then start the "
                "registered application. If loader/SDK generation changed, let persistent config "
                "read the same registry_file on restart; a session-only registration may need "
                "refreshing from that fixed file. Query again before modeling.";
        } else {
            // not_loaded is provable for both a never-loaded generation and a
            // registered-but-inactive one; only failed identity evidence keeps
            // the unconfirmable unknown state (0.3.4 dual-meaning feedback).
            status["readiness"] = identity_failed ? "unknown" : "not_loaded";
            status["reason"] = identity_failed ? "live_identity_unavailable"
                               : recorded      ? "recorded_application_not_active"
                                               : "no_runtime_identity_record";
            status["next_action"] = "start_or_register_application_manually";
            if (identity_failed)
                status["instruction"] =
                    "The loaded state cannot be confirmed (probe or record failure). Preserve "
                    "unknown jobs and models, normally restart Creo, then query again before "
                    "modeling.";
            else if (recorded)
                status["instruction"] =
                    "The registered callback generation is not running: start it in Creo "
                    "Auxiliary Applications. If it was stopped or its entry is missing, "
                    "normally restart Creo first, then Start it. Query again before modeling.";
            else
                status["instruction"] =
                    "One-time setup: in Creo Auxiliary Applications register \"" +
                    setup.at("registry_file").get<std::string>() +
                    "\", Start it once and review its DLL prompt yourself. To keep the entry "
                    "across Creo restarts, merge the protkdat line from "
                    "\"build/blend_callback.config.pro\" into the config.pro your Creo "
                    "actually loads; the generated snippet is never loaded automatically. "
                    "Query creo_callback_status again before modeling; only readiness=ready "
                    "allows a direct Blend.";
        }
    } catch (const std::exception &error) {
        status["readiness"] = "unknown";
        status["reason"] = "invalid_or_missing_artifacts";
        status["probe_error"] = error.what();
        status["instruction"] =
            "Build and verify this installation's callback artifacts before manual setup";
    }
    return status;
}
