// panel_protocol.h — BUG-120/D3: the wire contract for the resident panel.
//
// Protocol 3 / ABI 1 is the boundary-blend callback contract shipped in 0.27.0. The
// panel route needs more than that boundary offers: a macro load call (the route
// replays UI commands rather than building an element tree), and the SDK queries
// that make a curve reference and a panel exit observable. Those arrive as protocol
// 4 / ABI 2. The two are never mixed: a payload built for 3/1 cannot speak 4/2, and
// a loader that cannot see both halves reports not_ready instead of guessing.
//
// Everything here is SDK-free on purpose so the rules can be proven by
// tests/native/test_panel_selection_state.cpp with the local compiler.
#ifndef CREO_MCP_PANEL_PROTOCOL_H
#define CREO_MCP_PANEL_PROTOCOL_H

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>
#include <thread>

namespace creo_mcp_panel {

//: The panel wire contract. Changing either number is an incompatible change.
constexpr int protocol = 4;
constexpr int loader_abi = 2;
constexpr const char *contract = "resident-panel-selection-v4-ticketed-mm";

//: One entry per selection position the protocol will accept in a single run.
//: Sized by the documented resource boundary, not by the section bound: the
//: tickets also cover probes that never become sections.
constexpr int ticket_capacity = 512;

//: BUG-120/D7: the largest live shape is 7 first-direction curves, one
//: convergence point and 3 guides (11 positions). This is a boundary of the
//: accepted workflow, not of the ticket buffer; raise it only with a new live
//: receipt. Sections and guides keep their own 2-8 bounds below that total.
constexpr int position_limit = 11;

//: The token a profile's selection step carries instead of a recorded screen-pick
//: pause. It is substituted with the resident command at run time; the same literal
//: is frozen in the Python profile library, and a test keeps the two in step.
constexpr const char *select_placeholder = "%CREO_MCP_COMMAND%";

//: Exports an ABI2 payload must provide. The panel generation uses its own prepare /
//: finalize / event / state / release entry points (the blend ones keep the blend
//: rules), plus the identity probe and the Toolkit-required terminate.
constexpr const char *panel_exports[] = {
    "CreoMcpPanelInitialize", "user_terminate",    "CreoMcpPanelPrepare", "CreoMcpPanelFinalize",
    "CreoMcpPanelEvent",      "CreoMcpPanelState", "CreoMcpPanelRelease", "CreoMcpBlendIdentity",
};

//: Why a deployment cannot serve the panel route. ``Ready`` is the only value a
//: caller may treat as usable; every other value keeps the route closed.
enum class ContractState {
    Ready,
    ProtocolMismatch,
    AbiMismatch,
    DeploymentMismatch,
};

inline const char *contract_state_name(ContractState state) {
    switch (state) {
    case ContractState::Ready:
        return "ready";
    case ContractState::ProtocolMismatch:
        return "protocol_mismatch";
    case ContractState::AbiMismatch:
        return "abi_mismatch";
    case ContractState::DeploymentMismatch:
        return "deployment_mismatch";
    }
    return "unknown";
}

//: Judge a deployment's declared numbers against this build. A 3/1 payload is a
//: valid *blend* deployment and an invalid *panel* one: that is a mismatch, not a
//: fallback opportunity.
inline ContractState contract_state(int deployment_protocol, int deployment_abi,
                                    bool digest_matches) {
    if (!digest_matches)
        return ContractState::DeploymentMismatch;
    if (deployment_protocol != protocol)
        return ContractState::ProtocolMismatch;
    if (deployment_abi != loader_abi)
        return ContractState::AbiMismatch;
    return ContractState::Ready;
}

//: A marker read from the job directory. Filled by the native reader; the rules
//: below never parse text, so they cannot accept a half-read file.
struct PanelMarkerRead {
    bool read = false;
    bool valid = false;
    std::string reason;
    std::string job_id;
    std::string nonce;
    std::string kind;
    int event_seq = 0;
    bool model_matches = false;
};

//: A marker counts only when it was read, names this job and nonce, carries a
//: positive sequence and names a known event kind. A marker from another job, a
//: stale nonce or a typo in the kind is "no progress", never progress.
inline bool marker_valid(const PanelMarkerRead &marker, const std::string &job_id,
                         const std::string &nonce, const std::string *known_kinds,
                         int known_count) {
    if (!marker.read || job_id.empty() || nonce.empty() || marker.job_id != job_id ||
        marker.nonce != nonce || marker.event_seq <= 0 || !marker.model_matches)
        return false;
    for (int index = 0; index < known_count; ++index)
        if (marker.kind == known_kinds[index])
            return true;
    return false;
}

//: Write a marker atomically: a temporary sibling is flushed and closed, then
//: renamed over the target. A failed rename reports the error; the old file is not
//: deleted first, because losing the previous marker is worse than a stale one.
//: BUG-210: a rename fails for as long as a poller holds the target without
//: FILE_SHARE_DELETE (the worker's ifstream, Python's open). The collision lasts
//: microseconds, so the rename is retried for a bounded time before the failure is
//: reported. The report names the error code instead of quoting the system message:
//: it is persisted inside callback_result.json, and the localized text (CP936 here)
//: is not valid UTF-8, which made the JSON dump throw after the file was truncated.
inline constexpr int marker_rename_attempts = 12;
inline constexpr int marker_rename_sleep_ms = 5;

inline bool write_marker_atomic(const std::filesystem::path &target, const std::string &text,
                                std::string &error) {
    std::error_code code;
    error.clear();
    const std::filesystem::path temporary = target.string() + ".tmp";
    {
        std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
        if (!output) {
            error = "cannot open " + temporary.string();
            return false;
        }
        output.write(text.data(), (std::streamsize)text.size());
        output.flush();
        if (!output) {
            error = "cannot write " + temporary.string();
            return false;
        }
    }
    for (int attempt = 1; attempt <= marker_rename_attempts; ++attempt) {
        code.clear();
        std::filesystem::rename(temporary, target, code);
        if (!code)
            return true;
        if (attempt < marker_rename_attempts)
            std::this_thread::sleep_for(std::chrono::milliseconds(marker_rename_sleep_ms));
    }
    // The marker is lost either way; a stale temporary would only be mistaken for one.
    std::error_code ignored;
    std::filesystem::remove(temporary, ignored);
    error = "cannot replace " + target.u8string() + " after " +
            std::to_string(marker_rename_attempts) + " attempts: " + code.category().name() + " " +
            std::to_string(code.value());
    return false;
}

} // namespace creo_mcp_panel

#endif // CREO_MCP_PANEL_PROTOCOL_H
