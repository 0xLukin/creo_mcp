// generic_verify.cpp - DEV-004 P3: one domain of the generic job.
// The split of generic.cpp; shared symbols live in generic_internal.h.
#include "pch.h"
#include "generic_api.h"
#include "generic_internal.h"
#include "quilt_query.h"
#include "appearance.h"

static J measured_bbox_mm(const J &state) {
    const MillimeterScale scale = length_scale_to_mm(board, inspect_length_units(board));
    if (!scale.known)
        return {{"available", false},
                {"reason", "the model length unit cannot be converted to millimetres"}};
    double low[3] = {0.0, 0.0, 0.0}, high[3] = {0.0, 0.0, 0.0};
    bool any = false;
    if (state.contains("bodies") && state["bodies"].is_array())
        for (const auto &body : state["bodies"]) {
            if (!body.contains("bbox") || !body["bbox"].is_array() || body["bbox"].size() != 2)
                continue;
            for (int corner = 0; corner < 2; corner++) {
                const J &point = body["bbox"][corner];
                if (!point.is_array() || point.size() != 3)
                    continue;
                for (int axis = 0; axis < 3; axis++) {
                    if (!point[axis].is_number())
                        continue;
                    const double value = point[axis].get<double>() * scale.scale;
                    low[axis] = any ? std::min(low[axis], value) : value;
                    high[axis] = any ? std::max(high[axis], value) : value;
                    any = true;
                }
            }
        }
    if (!any)
        return {{"available", false}, {"reason", "no material body bounding box was measured"}};
    return {{"available", true},
            {"min", J::array({low[0], low[1], low[2]})},
            {"max", J::array({high[0], high[1], high[2]})}};
}

J verify_seed_solid(const J &binding, const J &state) {
    const J bounds = measured_bbox_mm(state);
    const J volume = state.value("volume_mm3", J(nullptr));
    if (!bounds.value("available", false) || !volume.is_number() || volume.get<double>() <= 0)
        throw std::runtime_error("Rebound seed Blend has no measurable solid");
    double min_z = std::numeric_limits<double>::infinity(), max_z = -min_z;
    for (const auto &label : binding.at("sections")) {
        const J &alias = aliases.at(label.get<std::string>());
        const double z = alias.at("origin").at(2).get<double>();
        min_z = std::min(min_z, z);
        max_z = std::max(max_z, z);
    }
    const double tolerance = std::max(0.01, (max_z - min_z) * 1e-6);
    const double measured_min_z = bounds["min"][2].get<double>();
    const double measured_max_z = bounds["max"][2].get<double>();
    if (measured_min_z > min_z + tolerance || measured_max_z < max_z - tolerance) {
        char buf[256];
        std::snprintf(buf, sizeof(buf),
                      "Rebound seed Blend solid does not reach the requested end planes "
                      "(measured Z=[%.6g, %.6g] mm vs requested section Z=[%.6g, %.6g] mm)",
                      measured_min_z, measured_max_z, min_z, max_z);
        throw std::runtime_error(buf);
    }
    return {{"volume_mm3", volume}, {"bbox_mm", bounds}, {"section_z_mm", {min_z, max_z}}};
}
// FEAT-067: the total area of a part, summed over every face the kernel reports.
// Unlike quilt_area_native this walks the whole solid, so "the area of the model"
// is one number instead of one quilt's worth; a failed face fails the sum.
struct TotalAreaAccumulator {
    bool ok = true;
    int count = 0;
    ProError code = PRO_TK_NO_ERROR;
    double area = 0.0;
};
static ProError total_area_surface_cb(ProSurface surface, ProError status, ProAppData data) {
    auto *acc = (TotalAreaAccumulator *)data;
    if (status) {
        acc->ok = false;
        acc->code = status;
        return PRO_TK_NO_ERROR;
    }
    const MeasurementOutcome per = surface_area_native(surface);
    if (!per.available) {
        acc->ok = false;
        acc->code = per.query_code;
        return PRO_TK_NO_ERROR;
    }
    acc->count++;
    acc->area += per.value;
    return PRO_TK_NO_ERROR;
}
static MeasurementOutcome total_surface_area_native() {
    TotalAreaAccumulator acc;
    const ProError code =
        ProSolidSurfaceVisit((ProSolid)board, total_area_surface_cb, nullptr, &acc);
    MeasurementOutcome out;
    if (code == PRO_TK_E_NOT_FOUND) {
        out.reason = "the model has no surfaces";
        return out;
    }
    if (code) {
        out.query_code = code;
        out.reason = "solid_surface_visit_failed";
        return out;
    }
    if (!acc.ok) {
        out.query_code = acc.code;
        out.reason = "surface_area_eval_failed";
        return out;
    }
    out.available = true;
    out.value = acc.area;
    return out;
}
// Millimetres squared only: the scale is applied twice, and an unknown unit
// leaves the area unmeasured rather than comparing native area against mm2.
static J measured_surface_area_mm2(const J &state) {
    const std::string kind = state.value("model_type", std::string("part"));
    if (kind == "assembly" || kind == "drawing")
        return {{"available", false},
                {"reason", "the surface area assertion measures a part, not a " + kind}};
    const MillimeterScale scale = length_scale_to_mm(board, inspect_length_units(board));
    if (!scale.known)
        return {{"available", false},
                {"reason", "the model length unit cannot be converted to millimetres"}};
    const MeasurementOutcome area = total_surface_area_native();
    if (!area.available)
        return {{"available", false},
                {"reason", area.reason ? std::string(area.reason)
                                       : std::string("no surface area was measured")}};
    return {{"available", true}, {"value", area.value * scale.scale * scale.scale}};
}
void verify_assertions(const J &state, const J &a) {
    if (a.contains("volume_mm3")) {
        if (state["volume_mm3"].is_null() ||
            fabs(state["volume_mm3"].get<double>() - a["volume_mm3"].get<double>()) >
                a.value("volume_tolerance", 0.01))
            throw std::runtime_error("Volume assertion failed");
    }
    if (a.value("require_solid", false) && !state["has_solid"].get<bool>())
        throw std::runtime_error("Solid assertion failed");
    // FEAT-067: the expected millimetre box of the material bodies. The measured
    // side is the projection above; a box the model cannot express in
    // millimetres fails here instead of passing on native units.
    if (a.contains("bbox_mm") && a["bbox_mm"].is_object()) {
        const J &want = a["bbox_mm"];
        const double tolerance = want.value("tolerance_mm", 1e-3);
        const J measured = measured_bbox_mm(state);
        if (!measured.value("available", false))
            throw std::runtime_error(
                "Bounding box assertion failed: " +
                measured.value("reason", std::string("no measured bounding box")));
        for (int axis = 0; axis < 3; axis++) {
            const double low = measured["min"][axis].get<double>();
            const double high = measured["max"][axis].get<double>();
            const double want_low = want["min"][axis].get<double>();
            const double want_high = want["max"][axis].get<double>();
            if (fabs(low - want_low) > tolerance || fabs(high - want_high) > tolerance)
                throw std::runtime_error(
                    std::string("Bounding box assertion failed on ") + "XYZ"[axis] +
                    ": measured [" + std::to_string(low) + ", " + std::to_string(high) +
                    "] expected [" + std::to_string(want_low) + ", " + std::to_string(want_high) +
                    "] tolerance " + std::to_string(tolerance) + " mm");
        }
    }
    // FEAT-067: the expected total surface area of the part. The measured side
    // walks every face once; an unknown unit or a failed face measurement fails
    // here instead of passing on native area units.
    if (a.contains("surface_area_mm2")) {
        const double want = a["surface_area_mm2"].get<double>();
        const double tolerance = a.value("surface_area_tolerance_mm2", 0.01);
        const J measured = measured_surface_area_mm2(state);
        if (!measured.value("available", false))
            throw std::runtime_error(
                "Surface area assertion failed: " +
                measured.value("reason", std::string("no measured surface area")));
        const double value = measured["value"].get<double>();
        if (fabs(value - want) > tolerance)
            throw std::runtime_error("Surface area assertion failed: measured " +
                                     std::to_string(value) + " mm2 expected " +
                                     std::to_string(want) + " mm2 tolerance " +
                                     std::to_string(tolerance) + " mm2");
    }
    // DEV-077/R01: plan-level fidelity gates. Every sketch result already
    // carries its own geometry_deviation block, so the plan asserts over the
    // measured population instead of inventing a second measurement.
    const bool exact = a.value("require_exact_solve", false);
    const bool preserve = a.value("preserve_input_geometry", false);
    if (a.contains("max_geometry_deviation_mm") || exact || preserve) {
        bool measured = false;
        double worst = 0.0;
        bool shifted = false;
        for (const auto &entry : operation_results) {
            if (!entry.contains("geometry_deviation") || !entry["geometry_deviation"].is_object())
                continue;
            const J &deviation = entry["geometry_deviation"];
            if (!deviation.value("available", false))
                continue;
            measured = true;
            if (deviation.contains("max_deviation_mm") && deviation["max_deviation_mm"].is_number())
                worst = std::max(worst, deviation["max_deviation_mm"].get<double>());
            if (deviation.contains("shift_detected") && deviation["shift_detected"].is_boolean() &&
                deviation["shift_detected"].get<bool>())
                shifted = true;
        }
        if (!measured)
            throw std::runtime_error(
                "Geometry deviation assertion failed: no measured sketch deviation");
        if (a.contains("max_geometry_deviation_mm")) {
            const double limit = a["max_geometry_deviation_mm"].get<double>();
            if (worst > limit)
                throw std::runtime_error("Geometry deviation assertion failed: max_deviation_mm " +
                                         std::to_string(worst) + " exceeds " +
                                         std::to_string(limit));
        }
        if (exact && (worst > 0.0 || shifted))
            throw std::runtime_error(
                "Exact solve assertion failed: the solver changed the input geometry");
        if (preserve && shifted)
            throw std::runtime_error(
                "Input geometry assertion failed: the solver shifted the sketch");
    }
}
void verify_saved(const J &before, const J &after, bool feature_state_commit) {
    // A committed feature_state plan is the only case where the saved model may
    // legitimately lose features (delete), gain status changes (suppress/resume)
    // and change volume. Every other path keeps the strict comparison.
    std::set<int> deleted_ids;
    J expected_status = J::object();
    if (feature_state_commit) {
        for (auto &id : feature_state_effects.value("deleted_ids", J::array()))
            deleted_ids.insert(id.get<int>());
        expected_status = feature_state_effects.value("status_expectations", J::object());
    }
    if (!feature_state_commit) {
        if (before["features"].size() != after["features"].size() ||
            before["bodies"].size() != after["bodies"].size())
            throw std::runtime_error("Saved feature/body count changed");
    }
    std::map<int, J> after_by_id;
    for (auto &f : after["features"])
        after_by_id[f["id"].get<int>()] = f;
    auto status_of = [](const J &f, const char *key) {
        return f.contains(key) && f[key].is_number_integer() ? f[key].get<int>() : -1;
    };
    if (feature_state_commit)
        for (int id : deleted_ids)
            if (after_by_id.count(id))
                throw std::runtime_error("Saved model still contains a deleted feature");
    for (size_t i = 0; i < before["features"].size(); i++) {
        auto a = before["features"][i];
        int id = a["id"].get<int>();
        auto found = after_by_id.find(id);
        if (found == after_by_id.end()) {
            if (!feature_state_commit)
                throw std::runtime_error("Saved feature/body count changed");
            // A grouped/patterned member follows its header and is removed
            // with it; only such covered removals may be implicit.
            bool member = status_of(a, "group_status") == PRO_GROUP_MEMBER ||
                          status_of(a, "pattern_status") == PRO_PATTERN_MEMBER ||
                          status_of(a, "grppattern_status") == PRO_GRP_PATTERN_MEMBER;
            if (!member)
                throw std::runtime_error(
                    "Saved feature disappeared outside the explicitly deleted set");
            continue;
        }
        auto b = found->second;
        int expected = a["status"].get<int>();
        if (feature_state_commit) {
            std::string key = std::to_string(id);
            if (expected_status.contains(key))
                expected = expected_status[key].get<int>();
        }
        // A suppressed feature's dimensions are not part of the geometry that
        // regenerates; the status comparison below is the real assertion for
        // that transition. Resumed and untouched features keep the full check.
        bool dimensions_compare = expected != PRO_FEAT_SUPPRESSED;
        if (a["id"] != b["id"] || a["type"] != b["type"] || a["name"] != b["name"] ||
            (dimensions_compare && a["dimensions"].size() != b["dimensions"].size()))
            throw std::runtime_error("Saved feature or dimensions changed");
        if (dimensions_compare)
            for (size_t j = 0; j < a["dimensions"].size(); j++)
                if (a["dimensions"][j]["id"] != b["dimensions"][j]["id"] ||
                    fabs(a["dimensions"][j]["value"].get<double>() -
                         b["dimensions"][j]["value"].get<double>()) > 1e-6)
                    throw std::runtime_error("Saved dimension value changed");
        if (b["status"].get<int>() != expected)
            throw std::runtime_error(
                "Saved feature status does not match the requested feature_state");
    }
    if (!feature_state_commit && !before["volume_mm3"].is_null() &&
        (after["volume_mm3"].is_null() ||
         fabs(before["volume_mm3"].get<double>() - after["volume_mm3"].get<double>()) > 0.01))
        throw std::runtime_error("Saved solid volume changed");
    if (before["parameters"].size() != after["parameters"].size())
        throw std::runtime_error("Saved parameter count changed");
    for (auto it = before["parameters"].begin(); it != before["parameters"].end(); ++it) {
        if (!after["parameters"].contains(it.key()))
            throw std::runtime_error("Saved parameter disappeared: " + it.key());
        auto a = it.value(), b = after["parameters"][it.key()];
        bool equal = a["type"] == b["type"];
        if (equal && a["type"].get<int>() == PRO_PARAM_DOUBLE) {
            double x = a["value"], y = b["value"];
            equal = fabs(x - y) <= 1e-10 * std::max(1.0, std::max(fabs(x), fabs(y)));
        } else
            equal = equal && a["value"] == b["value"];
        if (!equal)
            throw std::runtime_error("Saved parameter value changed: " + it.key());
    }
    if (before.contains("components"))
        for (size_t i = 0; i < before["components"].size(); i++) {
            if (i >= after["components"].size())
                throw std::runtime_error("Saved component count changed");
            auto a = before["components"][i], b = after["components"][i];
            if (a.value("packaged", false) != b.value("packaged", false) ||
                a.value("underconstrained", false) != b.value("underconstrained", false))
                throw std::runtime_error("Saved assembly placement state changed");
            // Compare through the shared projection: checkpoints saved before
            // constraints gained the display-only type_name symbol must stay
            // compatible, while numeric type, offsets, references, sides and
            // count/order stay fully verified (constraint_compare.h).
            if (a.contains("constraints") &&
                !creo_mcp_constraints::match_for_verification(a["constraints"],
                                                             b.value("constraints", J::array())))
                throw std::runtime_error("Saved assembly constraints changed");
        }
    if (before.value("model_type", "part") != after.value("model_type", "part"))
        throw std::runtime_error("Saved model type changed");
    if (before.contains("components")) {
        if (before["components"].size() != after["components"].size())
            throw std::runtime_error("Saved component count changed");
        for (size_t i = 0; i < before["components"].size(); i++) {
            auto a = before["components"][i], b = after["components"][i];
            if (a["feature_id"] != b["feature_id"] || a["model_name"] != b["model_name"])
                throw std::runtime_error("Saved component changed");
            // FEAT-052: the component appearance must survive save/reload and
            // rollback. Baselines recorded before FEAT-052 carry no appearance
            // field and stay compatible; the recolor op refuses components
            // without an appearance baseline instead of guessing one.
            if (a.contains("appearance") && b.contains("appearance") &&
                !appearance_records_equal(a["appearance"], b["appearance"]))
                throw std::runtime_error("Saved component appearance changed");
            const auto &verified_transform = component_transform_for_verification(a, b);
            for (int r = 0; r < 4; r++)
                for (int c = 0; c < 4; c++)
                    if (fabs(a["transform"][r][c].get<double>() -
                             verified_transform[r][c].get<double>()) > 1e-7)
                        throw std::runtime_error("Saved component transform changed");
        }
    }
}
std::wstring latest_model_file(bool required) {
    std::wstring extension = assembly_model() ? L".asm." : L".prt.",
                 mask = folder + L"\\" + model_name + extension + L"*";
    WIN32_FIND_DATAW info;
    HANDLE search = FindFirstFileW(mask.c_str(), &info);
    if (search == INVALID_HANDLE_VALUE) {
        if (!required && GetLastError() == ERROR_FILE_NOT_FOUND)
            return L"";
        throw std::runtime_error("Could not enumerate saved model versions");
    }
    int best = -1;
    std::wstring found;
    do {
        std::wstring name = info.cFileName;
        auto pos = name.rfind(extension);
        if (pos == std::wstring::npos || (info.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY))
            continue;
        auto suffix = name.substr(pos + extension.size());
        if (suffix.empty() || suffix.find_first_not_of(L"0123456789") != std::wstring::npos)
            continue;
        try {
            int version = std::stoi(suffix);
            if (version > best) {
                best = version;
                found = folder + L"\\" + name;
            }
        } catch (...) {
        }
    } while (FindNextFileW(search, &info));
    auto enumeration_error = GetLastError();
    FindClose(search);
    if (enumeration_error != ERROR_NO_MORE_FILES)
        throw std::runtime_error("Could not enumerate all saved model versions");
    if (required && found.empty())
        throw std::runtime_error("Saved native model version not found");
    return found;
}

// ProMdlErase can return while the active model is still in memory. Never let
// FiletypeLoad satisfy a checkpoint request with that same-name session object.
void reload_managed_checkpoint(const std::wstring &checkpoint_file, ProMdlType type,
                               bool report_substages) {
    if (board) {
        CK(ProMdlErase(board));
        board = nullptr;
    }
    ProName name;
    wcscpy_s(name, model_name.c_str());
    const auto deadline = GetTickCount64() + 1000;
    for (;;) {
        ProMdl resident = nullptr;
        ProError found = ProMdlInit(name, type, &resident);
        if (found == PRO_TK_E_NOT_FOUND)
            break;
        check(found, "ProMdlInit(checkpoint absence)");
        if (GetTickCount64() >= deadline)
            throw std::runtime_error(
                "Checkpoint reload blocked: the managed model is still in Creo memory after "
                "erase. Close its window and retry recovery during an idle Creo session.");
        Sleep(25);
    }
    ProPath source;
    path(source, checkpoint_file);
    if (report_substages)
        generic_substage("verify_model_reload");
    CK(ProMdlFiletypeLoad(source, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &board));
    ProPath origin;
    CK(ProMdlOriginGet(board, origin));
    std::error_code error;
    if (!std::filesystem::equivalent(origin, checkpoint_file, error)) {
        board = nullptr;
        throw std::runtime_error("Creo did not load the exact managed checkpoint requested");
    }
}

J save_failure_report(ProError code, const char *stage, const std::wstring &checkpoint,
                      const std::wstring &directory, const std::wstring &model_name, bool assembly,
                      const char *call);
// The only path allowed to replace a diverged owned session model. Python has
// already bound the selected source and explicit action to a durable intent.
static bool recovery_geometry_equal(const J &a, const J &b) {
    if (a.is_number_integer() && b.is_number_integer())
        return a == b;
    if (a.is_number() && b.is_number()) {
        double x = a.get<double>(), y = b.get<double>();
        return std::isfinite(x) && std::isfinite(y) &&
               fabs(x - y) <= 1e-6 * std::max(1.0, std::max(fabs(x), fabs(y)));
    }
    if (a.type() != b.type() || a.size() != b.size())
        return false;
    if (a.is_object()) {
        for (auto it = a.begin(); it != a.end(); ++it)
            if (!b.contains(it.key()) || !recovery_geometry_equal(it.value(), b.at(it.key())))
                return false;
        return true;
    }
    if (a.is_array()) {
        for (size_t i = 0; i < a.size(); ++i)
            if (!recovery_geometry_equal(a[i], b[i]))
                return false;
        return true;
    }
    return a == b;
}

void verify_recovery(const J &before, const J &after) {
    verify_saved(before, after);
    for (const char *key : {"bodies", "surfaces", "edges", "datum_planes"})
        if (!recovery_geometry_equal(before.at(key), after.at(key)))
            throw std::runtime_error(std::string("Recovery geometry changed: ") + key);
}

std::string recovery_session_fingerprint() {
    ProConnectionId value;
    CK(ProEngineerConnectIdGet(value));
    // Bind the session without persisting or returning its connection secret.
    return std::to_string(std::hash<std::string>{}(std::string(value)));
}

bool dependency_free(ProMdl mdl, bool cleanup) {
    if (cleanup)
        CK(ProMdlDependenciesCleanup(mdl));
    ProMdlnameShortdata *names = nullptr;
    ProMdlfileType *types = nullptr;
    int count = 0;
    ProError code = ProMdlDependenciesDataList(mdl, &names, &types, &count);
    if (names)
        ProArrayFree((ProArray *)&names);
    if (types)
        ProArrayFree((ProArray *)&types);
    if (code == PRO_TK_E_NOT_FOUND)
        return true;
    check(code, "RecoveryDependencies");
    return count == 0;
}

static bool recovery_dependency_free() {
    return dependency_free(board);
}

std::wstring save_managed_checkpoint(const std::wstring &checkpoint, const char *stage, J &report) {
    const std::wstring previous = latest_model_file(false);
    ProName iteration_option = L"save_file_iterations";
    ProPath iterations = {};
    if (!previous.empty() && ProConfigoptionGet(iteration_option, iterations) == PRO_TK_NO_ERROR &&
        !_wcsicmp(iterations, L"no"))
        throw std::runtime_error("Managed saves require Creo save_file_iterations=yes to preserve "
                                 "the previous checkpoint");
    const char *call = "ProMdlnameBackup";
    ProPath target;
    std::error_code error;
    // Save in place only when Toolkit confirms that the write destination is
    // the managed directory and the part cannot propagate saves to dependents.
    if (!checkpoint.empty() && !assembly_model() &&
        ProMdlDirectoryPathGet(board, target) == PRO_TK_NO_ERROR &&
        std::filesystem::equivalent(target, folder, error) && dependency_free(board, false)) {
        call = "ProMdlSave";
        const ProError code = ProMdlSave(board);
        if (code != PRO_TK_NO_ERROR)
            report["save_failure"] =
                save_failure_report(code, stage, checkpoint, folder, model_name, false, call);
        check(code, call);
        std::wstring saved = latest_model_file(false);
        if (!saved.empty() && saved != previous)
            return saved;
        // A successful Save can leave an unmodified file at its current
        // version. Explicit and implicit saves both promise a new version.
        call = "ProMdlnameBackup";
    }
    path(target, folder);
    const ProError code = ProMdlnameBackup(board, target);
    if (code != PRO_TK_NO_ERROR)
        report["save_failure"] = save_failure_report(code, stage, checkpoint, folder, model_name,
                                                     assembly_model(), call);
    check(code, call);
    std::wstring saved = latest_model_file();
    if (saved == previous)
        throw std::runtime_error("Creo did not produce a new managed model version");
    return saved;
}

J read_inspection_ref(const J &ref) {
    if (!ref.is_object() || !ref.contains("file") || !ref.contains("sha256"))
        throw std::runtime_error("Inspection reference is malformed");
    const std::filesystem::path file(wide(ref.at("file").get<std::string>()));
    if (creo_mcp_callback::sha256(file) != ref.at("sha256").get<std::string>())
        throw std::runtime_error(
            "Inspection reference hash mismatch: the referenced full inspection "
            "changed since it was recorded");
    std::ifstream input(file, std::ios::binary);
    if (!input)
        throw std::runtime_error("Inspection reference file is missing");
    J value;
    input >> value;
    return value;
}

J choice_inspection(const J &holder, const char *key) {
    const std::string ref_key = std::string(key) + "_ref";
    if (holder.contains(ref_key))
        return read_inspection_ref(holder.at(ref_key));
    if (holder.contains(key))
        return holder.at(key);
    throw std::runtime_error(std::string("Request is missing ") + key);
}
// Controlled inspection references (BUG-076/DEV-048): full payloads stay next
// to the job as content-addressed sidecar files; control results carry only
// {file, sha256, bytes} and the Python closeout adds a small summary. The
// write/publish policy lives in inspection_sidecar.h so it can be compiled and
// exercised offline. Legacy inline payloads inside requests keep working
// through choice_inspection.
void split_report_inspections(const J &request, J &report) {
    // Ordinary modeling plans keep their inline inspection: the
    // registry/query snapshot contract for created models is unchanged. A
    // sidecar failure keeps the inline payload and records the fixed stage and
    // reason on the report; the Python closeout tries the same split again.
    try {
        creo_mcp_sidecar::split_report(request, report, std::filesystem::path(folder));
    } catch (const std::exception &error) {
        log("INSPECTION_SPLIT_FAILED=%s\n", error.what());
    }
}

bool millimeter_units(ProMdl mdl) {
    ProUnitsystem us;
    ProUnititem unit;
    CK(ProMdlPrincipalunitsystemGet(mdl, &us));
    CK(ProUnitsystemUnitGet(&us, PRO_UNITTYPE_LENGTH, &unit));
    return !wcscmp(unit.name, L"mm");
}

// BUG-157: an assembly always references its component models, so the plain
// "dependency free" rule can never accept one. A dependency counts as owned
// only when Toolkit reports it in session and its origin lies inside this
// model's own output directory or the managed models root. Unresolved or
// outside paths are returned with their names so the refusal can list them.
static bool inside_managed_directory(const std::wstring &candidate, const std::wstring &root) {
    if (candidate.empty() || root.empty())
        return false;
    auto normalized = [](std::wstring value) {
        std::replace(value.begin(), value.end(), L'/', L'\\');
        while (value.size() > 3 && value.back() == L'\\')
            value.pop_back();
        return value;
    };
    const std::wstring path_value = normalized(candidate), root_value = normalized(root);
    if (!_wcsicmp(path_value.c_str(), root_value.c_str()))
        return true;
    return path_value.size() > root_value.size() &&
           !_wcsnicmp(path_value.c_str(), root_value.c_str(), root_value.size()) &&
           path_value[root_value.size()] == L'\\';
}

static J unowned_recovery_dependencies(const std::string &managed_root) {
    J refused = J::array();
    CK(ProMdlDependenciesCleanup(board));
    ProMdlnameShortdata *names = nullptr;
    ProMdlfileType *types = nullptr;
    int count = 0;
    const ProError code = ProMdlDependenciesDataList(board, &names, &types, &count);
    const std::wstring root = wide(managed_root);
    if (code != PRO_TK_E_NOT_FOUND)
        for (int i = 0; i < count; ++i) {
            ProMdl dependency = nullptr;
            const ProError found = ProMdlnameInit(names[i].name, types[i], &dependency);
            if (found != PRO_TK_NO_ERROR) {
                refused.push_back(
                    {{"name", utf8(names[i].name)},
                     {"origin", nullptr},
                     {"reason", "not in session; dependency ownership cannot be proven"}});
                continue;
            }
            ProPath origin = {};
            const ProError origin_code = ProMdlOriginGet(dependency, origin);
            if (origin_code != PRO_TK_NO_ERROR) {
                refused.push_back({{"name", utf8(names[i].name)},
                                   {"origin", nullptr},
                                   {"reason", "origin unreadable"},
                                   {"origin_query_code", (int)origin_code}});
                continue;
            }
            const std::wstring value(origin);
            if (!inside_managed_directory(value, folder) && !inside_managed_directory(value, root))
                refused.push_back(
                    {{"name", utf8(names[i].name)},
                     {"origin", utf8(value)},
                     {"reason", "outside this model's output and the managed models root"}});
        }
    if (names)
        ProArrayFree((ProArray *)&names);
    if (types)
        ProArrayFree((ProArray *)&types);
    if (code != PRO_TK_E_NOT_FOUND)
        check(code, "RecoveryDependencies");
    return refused;
}

static void verify_recovery_dependencies(const J &request) {
    if (!assembly_model()) {
        if (!recovery_dependency_free())
            throw std::runtime_error(
                "Recovery refused: external dependencies require separate ownership verification");
        return;
    }
    const J refused = unowned_recovery_dependencies(request.value("managed_root", std::string()));
    if (!refused.empty())
        throw std::runtime_error(
            "Recovery refused: assembly dependencies outside managed directories: " +
            refused.dump());
}

static ProError count_recovery_feature(ProFeature *, ProError status, ProAppData data) {
    if (status == PRO_TK_NO_ERROR)
        (*static_cast<int *>(data))++;
    return PRO_TK_NO_ERROR;
}

// BUG-157: identity verification for restore_baseline. The two full inspections
// and their deep comparison are the expensive part of a recovery on a large
// model; this proves the reloaded checkpoint is this model in the recorded state
// using name, type, units, feature count and volume only. The receipt labels the
// weaker claim (full_inspection_verified=false) and never fabricates geometry.
static void verify_recovery_identity(const J &expected, J &report) {
    ProMdlName actual_name = {};
    CK(ProMdlMdlnameGet(board, actual_name));
    // Creo returns the stored name upper-cased while the registry keeps the
    // generated lower-case name; the reload is the same model either way.
    if (_wcsicmp(actual_name, model_name.c_str()))
        throw std::runtime_error("Recovery identity check: reloaded model name changed");
    ProMdlType type;
    CK(ProMdlTypeGet(board, &type));
    std::string actual_type = "part";
    if (type == PRO_MDL_ASSEMBLY)
        actual_type = "assembly";
    else if (type == PRO_MDL_PART) {
        ProMdlsubtype subtype;
        if (!ProMdlSubtypeGet(board, &subtype) && subtype == PROMDLSTYPE_PART_SHEETMETAL)
            actual_type = "sheetmetal";
    }
    if (expected.value("model_type", "part") != actual_type)
        throw std::runtime_error("Recovery identity check: model type changed");
    int features = 0;
    CK(ProSolidFeatVisit((ProSolid)board, count_recovery_feature, nullptr, &features));
    const int recorded = expected.contains("features") && expected["features"].is_array()
                             ? (int)expected["features"].size()
                             : -1;
    if (recorded >= 0 && features != recorded)
        throw std::runtime_error("Recovery identity check: feature count changed (" +
                                 std::to_string(recorded) + " recorded, " +
                                 std::to_string(features) + " live)");
    J volume = nullptr;
    if (expected.contains("volume_mm3") && expected["volume_mm3"].is_number()) {
        ProMassProperty property;
        const ProError code = ProSolidMassPropertyWithDensityGet(
            (ProSolid)board, nullptr, PRO_MP_DENS_USE_ALWAYS, 1, &property);
        if (code != PRO_TK_NO_ERROR)
            throw std::runtime_error("Recovery identity check: volume query failed with code " +
                                     std::to_string((int)code));
        const auto units = inspect_length_units(board);
        const auto measured = units.volume_mm3(property.volume);
        if (!measured)
            throw std::runtime_error("Recovery identity check: volume unit conversion unavailable");
        if (fabs(*measured - expected["volume_mm3"].get<double>()) > 0.01)
            throw std::runtime_error("Recovery identity check: volume changed");
        volume = *measured;
    }
    report["verification"] = "identity";
    report["full_inspection_verified"] = false;
    report["feature_count"] = features;
    report["volume_mm3"] = volume;
}

void reconcile_native(const J &request, const std::wstring &checkpoint, J &report) {
    const J &choice = request.at("reconciliation");
    const std::string action = choice.at("action");
    const std::string session = recovery_session_fingerprint();
    if (choice.contains("session_fingerprint") && choice["session_fingerprint"] != session)
        throw std::runtime_error("Recovery refused: Creo session changed since recorded evidence");
    ProName name;
    wcscpy_s(name, model_name.c_str());
    ProMdlType type = request["model"].value("model_type", "part") == "assembly" ? PRO_MDL_ASSEMBLY
                                                                                 : PRO_MDL_PART;
    ProError found = ProMdlInit(name, type, &board);
    if (found != PRO_TK_E_NOT_FOUND)
        check(found, "FindRecoveryModel");
    bool loaded = found == PRO_TK_NO_ERROR, owned = false;
    std::wstring origin;
    if (loaded) {
        ProPath value;
        CK(ProMdlOriginGet(board, value));
        origin = value;
        std::wstring prefix = folder + L"\\";
        owned = !_wcsnicmp(origin.c_str(), prefix.c_str(), prefix.size());
    }
    report["live"] = {{"loaded", loaded},
                      {"owned", owned},
                      {"origin", utf8(origin)},
                      {"session_fingerprint", session}};
    if (action == "inspect") {
        if (loaded && owned) {
            report["live"]["inspection"] = inspection(false);
            ProUnitsystem us;
            ProUnititem unit;
            CK(ProMdlPrincipalunitsystemGet(board, &us));
            CK(ProUnitsystemUnitGet(&us, PRO_UNITTYPE_LENGTH, &unit));
            report["live"]["millimeter_units"] = !wcscmp(unit.name, L"mm");
            report["live"]["dependency_free"] = recovery_dependency_free();
            // BUG-157: an assembly's components are dependencies by definition,
            // so admission reads the directory ownership answer instead.
            if (assembly_model())
                report["live"]["dependencies_owned"] =
                    unowned_recovery_dependencies(request.value("managed_root", std::string()))
                        .empty();
            try {
                if (request["model"].contains("inspection") ||
                    request["model"].contains("inspection_ref")) {
                    verify_recovery(choice_inspection(request["model"], "inspection"),
                                    report["live"]["inspection"]);
                    report["live"]["matches_baseline"] = true;
                }
            } catch (const std::exception &error) {
                report["live"]["matches_baseline"] = false;
                report["live"]["baseline_mismatch"] = error.what();
            }
        }
        report["success"] = true;
        return;
    }
    if (loaded && !owned)
        throw std::runtime_error("Recovery refused: session model origin is not owned");
    if (action == "abandon_new") {
        if (loaded) {
            CK(ProMdlErase(board));
            board = nullptr;
        }
        report.update({{"success", true}, {"abandoned", true}, {"files_preserved", true}});
        return;
    }
    if (action == "accept_live") {
        if (!loaded ||
            (!choice.contains("live_inspection") && !choice.contains("live_inspection_ref")))
            throw std::runtime_error(
                "accept_live requires an owned loaded model and live evidence");
        verify_recovery(choice_inspection(choice, "live_inspection"), inspection());
    } else if (action == "restore_baseline" || action == "accept_saved") {
        generic_stage("recovery_reload_source");
        reload_managed_checkpoint(wide(choice.at("source_file")), type);
    } else
        throw std::runtime_error("Unknown reconciliation action");
    ProUnitsystem us;
    ProUnititem unit;
    CK(ProMdlPrincipalunitsystemGet(board, &us));
    CK(ProUnitsystemUnitGet(&us, PRO_UNITTYPE_LENGTH, &unit));
    if (wcscmp(unit.name, L"mm"))
        throw std::runtime_error("Recovery requires millimeter model units");
    verify_recovery_dependencies(request);
    generic_stage("recovery_verify_source");
    CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
    const std::string verify_mode = choice.value("verify_mode", "full");
    if (verify_mode != "full" && verify_mode != "identity")
        throw std::runtime_error("Unknown verify_mode; use 'full' or 'identity'");
    // BUG-157: only restore_baseline has a recorded baseline state the reload
    // can be bound to without a second full inspection.
    if (verify_mode == "identity" && action != "restore_baseline")
        throw std::runtime_error("verify_mode=identity is only available for restore_baseline");
    if (verify_mode == "identity") {
        generic_stage("recovery_identity_check");
        verify_recovery_identity(choice_inspection(choice, "source_inspection"), report);
        CK(ProMdlDisplay(board));
        report.update({{"success", true},
                       {"saved_file_reloaded_and_verified", true},
                       {"part_file", choice.at("source_file")}});
        return;
    }
    J before = inspection();
    if (action != "accept_live")
        verify_recovery(choice_inspection(choice, "source_inspection"), before);
    report["loft_checks"]["recovery_source"] = verify_loft_settings(L"recovery_source");
    std::wstring saved = action == "restore_baseline" ? wide(choice.at("source_file")) : L"";
    J after = before;
    if (action != "restore_baseline") {
        generic_stage("recovery_save_and_reload");
        const auto source = action == "accept_saved" ? wide(choice.at("source_file")) : checkpoint;
        saved = save_managed_checkpoint(source, "recovery_save_and_reload", report);
        reload_managed_checkpoint(saved, type);
        CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
        after = inspection();
        verify_recovery(before, after);
    }
    report["loft_checks"]["recovery_reloaded"] = verify_loft_settings(L"recovery_reloaded");
    after["inspection_source"] = "reconciliation_verified";
    after["inspection_available"] = true;
    CK(ProMdlDisplay(board));
    report.update({{"success", true},
                   {"saved_file_reloaded_and_verified", true},
                   {"inspection", after},
                   {"aliases", aliases},
                   {"part_file", utf8(saved)}});
}

// Explicit adoption of the user's current window model as a managed copy. The
// source model is never erased, saved or renamed; adoption copies the in-memory
// state into this job's output directory and verifies the copy like any save.
void display_adopted_model() {
    CK(ProMdlDisplay(board));
    int window = -1;
    CK(ProMdlWindowGet(board, &window));
    CK(ProWindowCurrentSet(window));
    CK(ProWindowRefit(window));
    CK(ProWindowRepaint(window));
    CK(ProWindowActivate(window));
}

void confirm_adoption_snapshot(const J &choice, J &report) {
    std::wstring saved = wide(choice.at("source_file"));
    auto candidate = std::filesystem::path(saved).lexically_normal();
    auto output = std::filesystem::path(folder).lexically_normal();
    if (!candidate.is_absolute() || _wcsicmp(candidate.parent_path().c_str(), output.c_str()) ||
        candidate.filename().wstring().find(model_name + L".prt.") != 0)
        throw std::runtime_error("Prepared snapshot is outside its owned output");
    ProMdlName name = {};
    wcscpy_s(name, model_name.c_str());
    ProError found = ProMdlInit(name, PRO_MDL_PART, &board);
    if (found == PRO_TK_NO_ERROR) {
        ProPath origin = {};
        CK(ProMdlOriginGet(board, origin));
        if (_wcsicmp(origin, saved.c_str()))
            throw std::runtime_error("Prepared snapshot name conflicts with another session model");
        // Refuse rather than discard manual changes to the staged copy.
        verify_recovery(choice_inspection(choice, "source_inspection"), inspection(false));
        CK(ProMdlErase(board));
        board = nullptr;
    } else if (found != PRO_TK_E_NOT_FOUND)
        check(found, "FindPreparedSnapshot");
    ProPath file;
    path(file, saved);
    CK(ProMdlFiletypeLoad(file, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &board));
    CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
    if (!millimeter_units(board) || !dependency_free(board))
        throw std::runtime_error("Prepared snapshot units or dependencies changed");
    J after = inspection();
    verify_recovery(choice_inspection(choice, "source_inspection"), after);
    after["inspection_source"] = "adoption_snapshot_verified";
    after["inspection_available"] = true;
    display_adopted_model();
    report.update({{"success", true},
                   {"saved_file_reloaded_and_verified", true},
                   {"inspection", after},
                   {"aliases", J::object()},
                   {"part_file", utf8(saved)},
                   {"adopted", true}});
}

// Single-handle session observation shared by the session inventory and the
// open-file result; the field set stays identical so clients can compare
// entries from either source. current_code mirrors ProMdlCurrentGet's own
// outcome: when it failed, is_current is null rather than a guess.
J observe_session_model(ProMdl mdl, const char *model_type, ProMdl current, int current_code) {
    ProMdlName name = {};
    ProPath origin = {};
    ProBoolean modified = PRO_B_FALSE;
    int id = -1;
    ProError nc = ProMdlMdlnameGet(mdl, name);
    ProError oc = ProMdlOriginGet(mdl, origin);
    ProError mc = ProMdlModificationVerify(mdl, &modified);
    ProError ic = ProMdlIdGet(mdl, &id);
    return {{"name", nc ? J(nullptr) : J(utf8(name))},
            {"model_type", model_type},
            {"is_current", current_code ? J(nullptr) : J(mdl == current)},
            {"origin", oc ? J(nullptr) : J(utf8(origin))},
            {"has_saved_origin", oc ? J(nullptr) : J(origin[0] != 0)},
            {"modified", mc ? J(nullptr) : J(modified == PRO_B_TRUE)},
            {"session_model_id", ic ? J(nullptr) : J(id)},
            {"query_codes", {{"name", nc}, {"origin", oc}, {"modified", mc}, {"id", ic}}}};
}

void collect_session_models(SessionInventory &inventory) {
    ProMdl current = nullptr;
    inventory.current_code = ProMdlCurrentGet(&current);
    J models = J::array(), errors = J::array();
    const std::pair<ProMdlType, const char *> types[] = {{PRO_MDL_PART, "part"},
                                                         {PRO_MDL_ASSEMBLY, "assembly"},
                                                         {PRO_MDL_DRAWING, "drawing"},
                                                         {PRO_MDL_3DSECTION, "section3d"},
                                                         {PRO_MDL_2DSECTION, "section2d"},
                                                         {PRO_MDL_LAYOUT, "notebook"},
                                                         {PRO_MDL_DWGFORM, "drawing_format"},
                                                         {PRO_MDL_MFG, "manufacturing"},
                                                         {PRO_MDL_REPORT, "report"},
                                                         {PRO_MDL_MARKUP, "markup"},
                                                         {PRO_MDL_DIAGRAM, "diagram"}};
    bool truncated = false;
    for (const auto &entry : types) {
        ProMdl *list = nullptr;
        int count = 0;
        ProError listed = ProSessionMdlList(entry.first, &list, &count);
        if (listed != PRO_TK_NO_ERROR && listed != PRO_TK_E_NOT_FOUND) {
            errors.push_back({{"model_type", entry.second}, {"code", listed}});
        } else if (listed == PRO_TK_NO_ERROR) {
            try {
                for (int i = 0; i < count; ++i) {
                    if (models.size() >= 4096) {
                        truncated = true;
                        break;
                    }
                    J item = observe_session_model(list[i], entry.second, current,
                                                   inventory.current_code);
                    if (entry.first == PRO_MDL_PART) {
                        ProMdlsubtype subtype;
                        ProError sc = ProMdlSubtypeGet(list[i], &subtype);
                        item["query_codes"]["subtype"] = sc;
                        if (!sc && subtype == PROMDLSTYPE_PART_SHEETMETAL)
                            item["model_type"] = "sheetmetal";
                    }
                    models.push_back(item);
                }
            } catch (...) {
                if (list)
                    ProArrayFree((ProArray *)&list);
                throw;
            }
        }
        if (list)
            CK(ProArrayFree((ProArray *)&list));
    }
    inventory.models = models;
    inventory.type_errors = errors;
    inventory.truncated = truncated;
}

void session_models_native(J &report) {
    SessionInventory inventory;
    collect_session_models(inventory);
    report.update({{"success", true},
                   {"models", inventory.models},
                   {"type_errors", inventory.type_errors},
                   {"complete", inventory.type_errors.empty() && !inventory.truncated},
                   {"truncated", inventory.truncated},
                   {"current_model_code", inventory.current_code}});
}

// FEAT-045: read-only inspection of a resident assembly. The walk selects an
// already-loaded assembly by name, never loads, activates, regenerates, saves
// or adopts anything, and reports every node in tree order with occurrence
// paths, resolved 4x4 transforms and constraint snapshots. Per-node failures
// are marked with their raw query codes instead of failing the whole report.
// The walk's mutable report state (recorded nodes plus the truncated/
// incomplete/depth_limited judgements) is the shared AssemblyWalkState from
// assembly_walk.h, executed by the offline harness too.

// BUG-080: WalkContext (both member-to-root chains with independent validity)
// lives in generic_internal.h because the session half constructs it too.

// Creo ProMatrix is row-major with row-vector convention p' = p * M, so the
// translation lives in the last row. BUG-080: entries are raw Creo values in
// the source/target model length units (see assembly_units.h); millimeter
// maps are produced separately and stay null when units are unknown.
J matrix_json(const ProMatrix matrix) {
    J rows = J::array();
    for (int r = 0; r < 4; ++r) {
        J row = J::array();
        for (int c = 0; c < 4; ++c)
            row.push_back(matrix[r][c]);
        rows.push_back(row);
    }
    return rows;
}

// BUG-080: one model's real length unit with its millimeter scale and every
// raw query code; name and scale stay null on failure instead of pretending
// millimeters.
J length_unit_json(const InspectionLengthUnits &units, const MillimeterScale &scale) {
    return {{"name", units.code || !units.length.name[0] ? J(nullptr) : J(utf8(units.length.name))},
            {"query_code", units.code},
            {"scale_to_mm", scale.known ? J(scale.scale) : J(nullptr)},
            {"scale_to_mm_known", scale.known},
            {"scale_query_codes",
             {{"unit", scale.unit_query_code},
              {"mm_unit", sdk_query_code_json(scale.mm_unit_queried, scale.mm_unit_query_code)},
              {"conversion",
               sdk_query_code_json(scale.conversion_queried, scale.conversion_query_code)}}}};
}

// Component feature name (the occurrence label the assembly tree shows) for one
// sibling component id. Used by the snapshot so a reference can be described by
// its owning same-level component instead of an id that only means something in
// the source model. A failed query stays null with its raw code.
static J component_label_json(ProSolid assembly, int component_id, J &codes, const char *key) {
    ProModelitem item = {};
    ProError init_code = ProModelitemInit(assembly, component_id, PRO_FEATURE, &item);
    ProName name = {};
    ProError name_code = init_code ? init_code : ProModelitemNameGet(&item, name);
    codes[key] = name_code;
    return {{"occurrence_label", name_code ? J(nullptr) : J(utf8(name))},
            {"occurrence_label_query_code", name_code}};
}

// T09: describe one constraint reference side. The occurrence scope distinguishes
// the assembly's own datum (root reference) from a same-level sibling component;
// a nested path is reported as "nested" and can never be replayed in this phase.
static J assembly_selection_json(ProSelection selection, ProSolid assembly, J &codes) {
    J reference = J::object();
    reference["owner_scope"] = "unknown";
    ProAsmcomppath component_path;
    ProError path_code = ProSelectionAsmcomppathGet(selection, &component_path);
    reference["comppath_query_code"] = path_code;
    if (!path_code) {
        ProMdlName owner_name = {};
        if (!ProMdlMdlnameGet(component_path.owner, owner_name))
            reference["owner_name"] = utf8(owner_name);
        J ids = J::array();
        int levels = component_path.table_num;
        if (levels > PRO_MAX_ASSEM_LEVEL)
            levels = PRO_MAX_ASSEM_LEVEL; // clamp a garbage count defensively
        for (int i = 0; i < levels; ++i)
            ids.push_back(component_path.comp_id_table[i]);
        reference["occurrence_path"] = ids;
        if (levels == 0)
            reference["owner_scope"] = "assembly";
        else {
            reference["owner_scope"] = levels == 1 ? "component" : "nested";
            const int sibling_id = component_path.comp_id_table[0];
            reference["occurrence_component_id"] = sibling_id;
            J label = component_label_json(assembly, sibling_id, codes,
                                           levels == 1 ? "asm_sibling_label" : "nested_label");
            for (auto it = label.begin(); it != label.end(); ++it)
                reference[it.key()] = it.value();
        }
    } else {
        // Some root-level assembly selections carry no component path; the
        // owning model still tells us this is the assembly's own datum instead
        // of leaving an unidentifiable scope.
        ProModelitem selected;
        if (!ProSelectionModelitemGet(selection, &selected) && selected.owner == (ProMdl)assembly)
            reference["owner_scope"] = "assembly";
    }
    ProModelitem item;
    ProError item_code = ProSelectionModelitemGet(selection, &item);
    reference["item_query_code"] = item_code;
    if (!item_code) {
        reference["item_type"] = item.type;
        reference["item_id"] = item.id;
    }
    return reference;
}

static bool reference_identity_known(const J &reference) {
    return reference.is_object() && reference.value("item_query_code", -1) == 0 &&
           reference.contains("item_type") && reference.contains("item_id");
}

static const char *datum_side_name(ProDatumside side) {
    static const std::map<int, const char *> side_names = {{PRO_DATUM_SIDE_YELLOW, "yellow"},
                                                           {PRO_DATUM_SIDE_RED, "red"},
                                                           {PRO_DATUM_SIDE_NONE, "none"}};
    auto found = side_names.find((int)side);
    return found == side_names.end() ? "unknown" : found->second;
}

// T09: one constraint snapshot with both reference identities, both datum
// directions, the offset unit and an explicit replay verdict. The six write
// types this phase can rebuild are mate/align/mate_offset/align_offset/insert/
// csys; fixed and default placements are reported with their real semantics so
// the planner never substitutes one for a constraint it cannot replay.
static J constraint_json(ProAsmcompconstraint constraint, ProAsmcomp *component,
                         const InspectionLengthUnits &owner_units,
                         const MillimeterScale &owner_scale) {
// The shared mapping pins the published ProAsmcompConstrType values; SDK enum
// drift fails the build instead of silently renaming production symbols.
#ifndef CREO_CONSTRAINT_CODES_FALLBACK
    static_assert(PRO_ASM_MATE == 0 && PRO_ASM_MATE_OFF == 1 && PRO_ASM_ALIGN == 2 &&
                      PRO_ASM_ALIGN_OFF == 3 && PRO_ASM_INSERT == 4 && PRO_ASM_ORIENT == 5 &&
                      PRO_ASM_CSYS == 6 && PRO_ASM_TANGENT == 7 && PRO_ASM_PNT_ON_SRF == 8 &&
                      PRO_ASM_EDGE_ON_SRF == 9 && PRO_ASM_DEF_PLACEMENT == 10 &&
                      PRO_ASM_FIX == 13 && PRO_ASM_AUTO == 14,
                  "ProAsmcompConstrType drifted; refresh native/constraint_names.h");
#endif
    J item = J::object();
    J codes = J::object();
    ProAsmcompConstrType type = PRO_ASM_FIX;
    const int type_code = ProAsmcompconstraintTypeGet(constraint, &type);
    codes["type"] = type_code;
    const bool type_known = type_code == PRO_TK_NO_ERROR;
    const char *type_name = type_known ? assembly_constraint_type_name((int)type) : nullptr;
    item["type"] = type_name ? type_name : "unknown";
    if (type_known)
        item["type_code"] = (int)type;
    double offset = 0.0;
    const int offset_code = ProAsmcompconstraintOffsetGet(constraint, &offset);
    codes["offset"] = offset_code;
    const bool offset_known = offset_code == PRO_TK_NO_ERROR && std::isfinite(offset);
    item["offset"] = offset_known ? J(offset) : J(nullptr);
    item["offset_unit"] = length_unit_json(owner_units, owner_scale);
    item["offset_mm"] =
        offset_known && owner_scale.known ? J(offset * owner_scale.scale) : J(nullptr);
    ProSelection selection = nullptr;
    ProDatumside asm_side = PRO_DATUM_SIDE_NONE;
    const int asm_code = ProAsmcompconstraintAsmreferenceGet(constraint, &selection, &asm_side);
    codes["asm_reference"] = asm_code;
    item["asm_reference"] =
        asm_code || !selection
            ? J(nullptr)
            : assembly_selection_json(selection, (ProSolid)component->owner, codes);
    if (!asm_code && selection)
        ProSelectionFree(&selection);
    selection = nullptr;
    ProDatumside comp_side = PRO_DATUM_SIDE_NONE;
    const int comp_code = ProAsmcompconstraintCompreferenceGet(constraint, &selection, &comp_side);
    codes["comp_reference"] = comp_code;
    item["comp_reference"] =
        comp_code || !selection
            ? J(nullptr)
            : assembly_selection_json(selection, (ProSolid)component->owner, codes);
    if (!comp_code && selection)
        ProSelectionFree(&selection);
    // Both directions are kept separately; "orientation" stays the legacy
    // single field and follows the component side unless that query failed.
    item["asm_side"] = asm_code ? J(nullptr) : J(datum_side_name(asm_side));
    item["comp_side"] = comp_code ? J(nullptr) : J(datum_side_name(comp_side));
    item["orientation"] = comp_code ? (asm_code ? J("unknown") : J(datum_side_name(asm_side)))
                                    : J(datum_side_name(comp_side));
    // Placement-only constraints keep their real semantics. Anything else must
    // be one of the six supported write types to be replayable.
    const bool placement = type_known && (type == PRO_ASM_FIX || type == PRO_ASM_DEF_PLACEMENT);
    const bool automatic = type_known && type == PRO_ASM_AUTO;
    if (placement)
        item["placement_kind"] = type == PRO_ASM_FIX ? "fixed" : "default";
    else if (automatic)
        item["placement_kind"] = "auto";
    const bool supported =
        type_known && (type == PRO_ASM_MATE || type == PRO_ASM_MATE_OFF || type == PRO_ASM_ALIGN ||
                       type == PRO_ASM_ALIGN_OFF || type == PRO_ASM_INSERT || type == PRO_ASM_CSYS);
    const J &asm_reference = item["asm_reference"];
    const J &comp_reference = item["comp_reference"];
    const bool asm_known = reference_identity_known(asm_reference);
    const bool comp_known = reference_identity_known(comp_reference);
    const std::string asm_scope =
        asm_reference.is_object() ? asm_reference.value("owner_scope", "unknown") : "unknown";
    const std::string comp_scope =
        comp_reference.is_object() ? comp_reference.value("owner_scope", "unknown") : "unknown";
    const bool comp_own = comp_known && comp_scope == "component" &&
                          comp_reference.value("occurrence_component_id", -1) == component->id;
    const bool offset_type = type_known && (type == PRO_ASM_MATE_OFF || type == PRO_ASM_ALIGN_OFF);
    bool replayable = false;
    const char *reason = nullptr;
    if (!type_known) {
        reason = "type_query_failed";
    } else if (placement) {
        replayable = true; // a real fixed/default placement, not a constraint replay
    } else if (automatic) {
        reason = "automatic_placement";
    } else if (!supported) {
        reason = "unsupported_type";
    } else if (!asm_known) {
        reason = "missing_assembly_reference";
    } else if (!comp_known) {
        reason = "missing_component_reference";
    } else if (asm_scope == "nested" || comp_scope == "nested") {
        reason = "nested_reference";
    } else if (!comp_own) {
        reason = "component_reference_not_own_component";
    } else if (!offset_known) {
        reason = "offset_query_failed";
    } else if (offset_type && !owner_scale.known) {
        reason = "offset_unit_unknown";
    } else {
        replayable = true;
    }
    item["replayable"] = replayable;
    item["reason"] = reason ? J(reason) : J(nullptr);
    item["query_codes"] = codes;
    return item;
}

static J component_constraints_json(ProAsmcomp *component, J &codes,
                                    const InspectionLengthUnits &owner_units,
                                    const MillimeterScale &owner_scale) {
    J constraints = J::array();
    ProAsmcompconstraint *list = nullptr;
    // The comppath form with the owning-assembly path is the supported read;
    // a NULL path crashed native runs on Creo 12, so the path is always built.
    ProIdTable ids = {};
    ids[0] = component->id;
    ProAsmcomppath owner_path;
    ProError path_code = ProAsmcomppathInit((ProSolid)component->owner, ids, 1, &owner_path);
    codes["constraint_comppath"] = path_code;
    ProError code =
        path_code ? path_code : ProAsmcompConstraintsWithComppathGet(component, &owner_path, &list);
    codes["constraints"] = code;
    if (code == PRO_TK_NO_ERROR && list) {
        int count = 0;
        if (!ProArraySizeGet((ProArray)list, &count))
            for (int i = 0; i < count; ++i) {
                constraints.push_back(
                    constraint_json(list[i], component, owner_units, owner_scale));
            }
        ProAsmcompconstraintArrayFree(list);
    } else if (code == PRO_TK_E_NOT_FOUND) {
        codes["constraints"] = 0; // no constraints recorded: packaged placement
    }
    return constraints;
}

ProError assembly_feature_callback(ProFeature *feature, ProError status, ProAppData data) {
    auto *context = (WalkContext *)data;
    AssemblyWalkState &walk = *context->walk;
    if (status)
        return status;
    if (walk.truncated)
        return PRO_TK_NO_ERROR;
    ProFeattype type;
    ProError type_code = ProFeatureTypeGet(feature, &type);
    if (!walk.apply_query_outcome(type_code)) {
        // An unclassifiable feature may be a component whose whole subtree
        // would silently drop out of the walk; keep visiting siblings but
        // drop the tree completeness claim.
        log("WALK_TYPE_QUERY_FAILED=%d\n", (int)type_code);
        return PRO_TK_NO_ERROR;
    }
    if (type != PRO_FEAT_COMPONENT)
        return PRO_TK_NO_ERROR;
    auto *component = (ProAsmcomp *)feature;
    J item = J::object();
    J codes = J::object();
    std::vector<int> occurrence = context->path;
    occurrence.push_back(feature->id);
    J path_json = J::array();
    for (int id : occurrence)
        path_json.push_back(id);
    J parent_json = J::array();
    for (int id : context->path)
        parent_json.push_back(id);
    item["component_id"] = feature->id;
    item["occurrence_path"] = path_json;
    item["parent_path"] = parent_json;
    item["depth"] = context->depth;
    // T09: the occurrence label is the same-level component identity a replay
    // mapping names; the numeric id stays for traceability.
    J component_label =
        component_label_json((ProSolid)component->owner, feature->id, codes, "occurrence_label");
    for (auto it = component_label.begin(); it != component_label.end(); ++it)
        item[it.key()] = it.value();
    ProFeatStatus feature_status = PRO_FEAT_ACTIVE;
    int status_code = ProFeatureStatusGet(feature, &feature_status);
    codes["feature_status"] = status_code;
    item["feature_status"] = status_code ? J(nullptr) : J((int)feature_status);
    // The component's own feature state (active or suppressed) must stay
    // confirmable; a failed query drops completeness through the shared
    // query outcome judgement instead of a duplicated condition (BUG-080).
    walk.apply_query_outcome((ProError)status_code);
    item["suppressed"] = status_code ? J(nullptr)
                                     : J(feature_status == PRO_FEAT_SUPPRESSED ||
                                         feature_status == PRO_FEAT_FAMTAB_SUPPRESSED ||
                                         feature_status == PRO_FEAT_SIMP_REP_SUPPRESSED ||
                                         feature_status == PRO_FEAT_PROG_SUPPRESSED);
    ProBoolean packaged = PRO_B_FALSE;
    int packaged_code = ProAsmcompIsPackaged(component, &packaged);
    codes["packaged"] = packaged_code;
    item["packaged"] = packaged_code ? J(nullptr) : J(packaged == PRO_B_TRUE);
    ProMdl child = nullptr;
    ProError model_code = ProAsmcompMdlGet(component, &child);
    codes["model"] = model_code;
    if (model_code || !child) {
        // The component feature exists but its model did not resolve (for
        // example a missing file); keep the node observable instead of
        // failing. The shared missing-node operation stamps the resolved /
        // subtree flags itself and drops completeness.
        item.update({{"name", nullptr}, {"model_type", nullptr}, {"constraints", J::array()}});
        item["query_codes"] = codes;
        walk.record_missing_component(item);
        return PRO_TK_NO_ERROR;
    }
    item["resolved"] = true;
    J observed = observe_session_model(child, "", context->current, context->current_code);
    ProMdlType kind = PRO_MDL_PART;
    ProError kind_code = ProMdlTypeGet(child, &kind);
    codes["model_type"] = kind_code;
    // An unclassifiable child model may hide a whole sub-assembly; the node
    // stays observable but the tree completeness claim is dropped through
    // the shared query outcome judgement.
    walk.apply_query_outcome(kind_code);
    const char *kind_name = kind_code ? "" : kind == PRO_MDL_ASSEMBLY ? "assembly" : "part";
    observed["model_type"] = kind_code ? J(nullptr) : J(kind_name);
    ProMdlsubtype subtype = PROMDLSTYPE_PART_SOLID;
    if (!kind_code && kind == PRO_MDL_PART && !ProMdlSubtypeGet(child, &subtype) &&
        subtype == PROMDLSTYPE_PART_SHEETMETAL)
        observed["model_type"] = "sheetmetal";
    for (auto it = observed.begin(); it != observed.end(); ++it)
        item[it.key()] = it.value();
    // observed carries the child's session-identity query codes
    // (name/origin/modified/id); merge them into the node codes so that
    // executed diagnosis survives instead of being overwritten below.
    if (observed.contains("query_codes")) {
        for (auto it = observed["query_codes"].begin(); it != observed["query_codes"].end(); ++it)
            codes[it.key()] = it.value();
    }
    // BUG-080: query the real component/owner units next to the transform and
    // normalize to a full millimeter coordinate map; the raw matrix is always
    // kept, and the normalized map stays null (never pretend-mm) whenever the
    // transform or any required unit scale is unknown.
    InspectionLengthUnits component_units = inspect_length_units(child);
    InspectionLengthUnits parent_units = inspect_length_units((ProMdl)component->owner);
    MillimeterScale component_scale = length_scale_to_mm(child, component_units);
    MillimeterScale parent_scale = length_scale_to_mm((ProMdl)component->owner, parent_units);
    item["units"] = {{"component", length_unit_json(component_units, component_scale)},
                     {"parent", length_unit_json(parent_units, parent_scale)}};
    ProMatrix to_parent = {};
    ProError transform_code = component_to_assembly_transform(component, to_parent);
    codes["transform"] = transform_code;
    // BUG-080 follow-up: a successful query whose returned matrix contains
    // NaN/Infinity is not a known map; serializing it would emit null entries
    // while transform_known stayed true, so the raw map is dropped instead.
    const bool raw_map_known = local_transform_known(transform_code, to_parent);
    ProMatrix to_parent_mm = {};
    bool parent_map_known =
        raw_map_known && component_scale.known && parent_scale.known &&
        normalize_transform_mm(to_parent, component_scale.scale, parent_scale.scale, to_parent_mm);
    item["transform_to_parent"] = parent_map_known ? matrix_json(to_parent_mm) : J(nullptr);
    item["transform_to_parent_raw"] = raw_map_known ? matrix_json(to_parent) : J(nullptr);
    item["transform_known"] = raw_map_known;
    item["transform_mm_known"] = parent_map_known;
    if (!transform_code && !parent_map_known)
        item["transform_unknown_reason"] = !raw_map_known ? "non_finite"
                                           : (!component_scale.known || !parent_scale.known)
                                               ? "unknown_units"
                                               : "invalid_scale";
    // Root maps come from the shared chain composition: a chain exists only
    // while this local map and every ancestor step stayed known, and finite
    // overflow poisons the chain instead of serializing null inside a
    // "known" transform. A failed parent transform or unknown ancestor unit
    // therefore yields null root maps here, never a reused grandparent.
    WalkChainStep step = walk_chain_compose(context->chain, to_parent, raw_map_known, to_parent_mm,
                                            parent_map_known);
    item["transform_to_root_raw"] =
        step.root_raw_known ? matrix_json(step.to_root_raw) : J(nullptr);
    item["transform_to_root"] = step.root_mm_known ? matrix_json(step.to_root_mm) : J(nullptr);
    item["transform_root_known"] = step.root_mm_known;
    // An unknown local or root chain, or an overflowing combination, makes
    // the report incomplete; the node's own known local maps stay observable.
    if (!parent_map_known || !step.root_mm_known || !step.root_raw_known)
        walk.mark_incomplete();
    item["constraints"] = component_constraints_json(component, codes, parent_units, parent_scale);
    item["query_codes"] = codes;
    const size_t node_index = walk.record_node(item);
    if (walk.truncated)
        return PRO_TK_NO_ERROR;
    if (!kind_code && kind == PRO_MDL_ASSEMBLY) {
        WalkContext sub;
        sub.owner = (ProSolid)child;
        sub.path = occurrence;
        // Propagate both chains through the shared step: a failed local
        // transform, unknown unit or overflow poisons the descendant
        // root maps instead of reusing the grandparent matrix.
        sub.chain = walk_chain_descend(context->chain, step);
        sub.walk = context->walk;
        sub.current = context->current;
        sub.current_code = context->current_code;
        sub.depth = context->depth + 1;
        // The shared visit operation enforces the depth limit before the
        // visit and diagnoses a failed sub-assembly walk on the stored node
        // (node_index) instead of failing the whole report �?sibling
        // components stay observable.
        walk.visit_subtree(context->depth, node_index, [&sub]() -> ProError {
            return ProSolidFeatVisit(sub.owner, assembly_feature_callback, nullptr,
                                     (ProAppData)&sub);
        });
    }
    return PRO_TK_NO_ERROR;
}
