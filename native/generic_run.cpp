// generic_run.cpp - DEV-004 P3: one domain of the generic job.
// The split of generic.cpp; shared symbols live in generic_internal.h.
#include "pch.h"
#include "generic_api.h"
#include "generic_internal.h"
#include "appearance.h"
#include "surface_loft_panel.h"
#include "panel_references_sdk.h"
#include "panel_selection_state.h"
#include "loft_precheck_sdk.h"
#include "quilt_query.h"
#include "panel_run.h"
#include "planar_wall.h"
#include "operation_guard.h"

void reset_generic_job_state() {
    board = nullptr;
    model_name.clear();
    folder.clear();
    template_file.clear();
    aliases = J::object();
    gfeatures = J::array();
    gsurfaces = J::array();
    gedges = J::array();
    visited_edges.clear();
    wall_contour_query_enabled = false;
    wall_contour_checked = 0;
    wall_contour_bounded = false;
    wall_contour_edges = J::array();
    pre_solved_with_autodim = false;
    temporarily_suppressed_loft = 0;
    operation_results = J::array();
    staged_operation_result = nullptr;
    has_staged_operation_result = false;
    operation_position = -1;
    datum_axes = J::array();
    feature_tombstones = J::object();
    suppressed_features = J::object();
    recorded_suppressed.clear();
    feature_state_effects = J::object();
    feature_state_touched = false;
    failed_features = J::array();
    verify_stages = J::array();
    inspect_mm_scale = 1.0;
    arc_endpoint_swapped.clear();
    arc_logical_swapped.clear();
    last_feature_error_report = nullptr;
    material_probe_before = VolumeProbe();
    material_probe_active = false;
    new_model_evidence = NewModelEvidence();
    last_sketch_solver_info = nullptr;
    last_sketch_reference_info = nullptr;
    component_sources = J::object();
    pending_constraint_placements.clear();
    constraint_placement_failure = nullptr;
    last_constraint_failure = AssemblyConstraintFailure();
    last_toolkit_error.clear();
    recolor_reset();
    import_geometry_reset();
    g_recolor_readonly = false;
}

int run_generic(const std::wstring &job) {
    return run_generic_with_session(job, nullptr);
}

int run_generic_with_session(const std::wstring &job, ProProcessHandle *shared_process) {
    const ULONGLONG job_start_tick = GetTickCount64();
    ULONGLONG connect_elapsed_ms = 0;
    ULONGLONG solve_elapsed_ms = 0;
    ULONGLONG preview_elapsed_ms = 0;
    const bool using_shared_session = (shared_process != nullptr);
    reset_generic_job_state();
    last_feature_error_report = nullptr;
    generic_job = job;
    generic_phase = "loading_request";
    J report = {{"success", false},
                {"saved_file_reloaded_and_verified", false},
                {"rollback_succeeded", false}};
    J request;
    ProProcessHandle process = {};
    bool connected = false, mutated = false;
    bool guard_lock_acquired = false, guard_lock_abandoned = false;
    creo_mcp::guard::GuardSnapshot guard_snapshot;
    std::unique_ptr<creo_mcp::guard::NativeExecutionMutex> exec_mutex;
    std::unique_ptr<RecoveryDeadline> recovery_deadline;
    int operation_index = -1;
    J operation_in_flight;
    bool executing_operation = false;
    // FEAT-012/FEAT-008: the raw Toolkit code of the caught failure, with its
    // provenance. A non-Toolkit failure keeps null/"unsupported" instead of the
    // general error code assigned to toolkit_code.
    J failure_pro_error = nullptr;
    std::string failure_pro_error_source = "unsupported";
    std::wstring checkpoint;
    board_log = _wfsopen((job + L"\\native.log").c_str(), L"w", _SH_DENYNO);
    if (!board_log)
        return 3;
    try {
        std::ifstream input(job + L"\\request.json");
        input >> request;
        generic_stage("operation_guard_lock");
        exec_mutex = std::make_unique<creo_mcp::guard::NativeExecutionMutex>(2000);
        guard_lock_acquired = exec_mutex->acquired();
        guard_lock_abandoned = exec_mutex->abandoned_recovered();
        FILETIME created, exited, kernel, user;
        if (!GetProcessTimes(GetCurrentProcess(), &created, &exited, &kernel, &user) ||
            !publish_native_json(
                job + L"\\native_owner.json",
                {{"pid", GetCurrentProcessId()},
                 {"created", (static_cast<unsigned long long>(created.dwHighDateTime) << 32) |
                                 created.dwLowDateTime}}))
            throw std::runtime_error("Cannot persist native process identity");
        if (request.contains("reconciliation")) {
            // BUG-157/BUG-171: recovery gets its own phase budget (default 300 s,
            // clamped to 30-1800) and never outlives the job's total budget.
            double phase = request.value("recovery_phase_seconds", 300.0);
            if (!std::isfinite(phase))
                phase = 300.0;
            phase = std::min(1800.0, std::max(30.0, phase));
            const double total = request.value("timeout_seconds", phase);
            if (std::isfinite(total) && total > 0)
                phase = std::min(phase, total);
            recovery_deadline = std::make_unique<RecoveryDeadline>(job, (DWORD)(phase * 1000.0));
        }
        auto model = request.at("model");
        model_name = wide(model.at("model_name"));
        folder = wide(model.at("output_directory"));
        // Split registry records pass a controlled reference instead of an
        // inline aliases payload; legacy requests keep the inline dict (BUG-077).
        aliases = model.contains("aliases_ref") ? read_inspection_ref(model.at("aliases_ref"))
                                                : model.at("aliases");
        feature_tombstones =
            model.contains("feature_tombstones") && model["feature_tombstones"].is_object()
                ? model["feature_tombstones"]
                : J::object();
        suppressed_features =
            model.contains("suppressed_features") && model["suppressed_features"].is_object()
                ? model["suppressed_features"]
                : J::object();
        refresh_recorded_suppressed();
        component_sources = request.value("components", J::object());
        for (auto item = component_sources.begin(); item != component_sources.end(); ++item) {
            if (item.value().contains("aliases_ref"))
                item.value()["aliases"] = read_inspection_ref(item.value().at("aliases_ref"));
            if (item.value().contains("inspection_ref"))
                item.value()["inspection"] = read_inspection_ref(item.value().at("inspection_ref"));
        }
        // FEAT-052: recolor evidence is job-scoped; reset before any op can run.
        recolor_reset();
        // BUG-124: the import receipt comes from the model-setup step of this job.
        import_geometry_reset();
        g_recolor_readonly = request.value("readonly", false);
        template_file = wide(request.at("template_file"));
        if (!model["part_file"].is_null())
            checkpoint = wide(model["part_file"]);
        char empty[] = "";
        ProBoolean random = PRO_B_FALSE;
        generic_stage("connect");
        // BUG-109/R12: a stage on each side of the Toolkit connect lets the
        // bounded stall report attribute a slow session attach instead of folding
        // it into the first operation stage. "connected" carries the elapsed
        // milliseconds the attach itself took.
        generic_substage("connect");
        if (using_shared_session) {
            ProConnectionId active_id = {};
            CK(ProEngineerConnectIdGet(active_id));
            process = *shared_process;
            connect_elapsed_ms = 0;
            log("DAEMON_CONNECTION_REUSED=1\n");
        } else {
            const ULONGLONG t_conn = GetTickCount64();
            CK(connect_creo(&process));
            connect_elapsed_ms = GetTickCount64() - t_conn;
        }
        generic_substage("connected");
        connected = true;
        report["connected"] = true;
        int release_numeric = 0;
        ProError release_code = ProEngineerReleaseNumericversionGet(&release_numeric);
        report["creo_release_query_code"] = release_code;
        report["creo_release_numeric"] = release_code ? J(nullptr) : J(release_numeric);
        report["session_fingerprint"] = recovery_session_fingerprint();
        if (!publish_native_json(
                job + L"\\native_owner.json",
                {{"pid", GetCurrentProcessId()},
                 {"created", (static_cast<unsigned long long>(created.dwHighDateTime) << 32) |
                                 created.dwLowDateTime},
                 {"session_fingerprint", report["session_fingerprint"]}}))
            throw std::runtime_error("Cannot persist connected session ownership evidence");
        if (request.contains("reconciliation")) {
            guard_snapshot = creo_mcp::guard::capture_guard_snapshot();
            generic_stage("recovery_" + request["reconciliation"]["action"].get<std::string>());
            reconcile_native(request, checkpoint, report);
        } else if (request.contains("session_models")) {
            guard_snapshot = creo_mcp::guard::capture_guard_snapshot();
            generic_stage("list_session_models");
            session_models_native(report);
        } else if (request.contains("session_assembly")) {
            guard_snapshot = creo_mcp::guard::capture_guard_snapshot();
            generic_stage("inspect_session_assembly");
            session_assembly_native(request, report);
        } else if (request.contains("open_file")) {
            guard_snapshot = creo_mcp::guard::check_sketcher_not_active(false);
            generic_stage("open_file_" + request["open_file"]["model_kind"].get<std::string>());
            open_file_native(request, report);
        } else if (request.contains("session_erase")) {
            guard_snapshot = creo_mcp::guard::check_sketcher_not_active(false);
            generic_stage("session_erase_" + request["session_erase"]["action"].get<std::string>());
            session_erase_native(request, report);
        } else if (request.contains("adoption")) {
            guard_snapshot = creo_mcp::guard::check_sketcher_not_active(false);
            generic_stage("adoption_" + request["adoption"]["action"].get<std::string>());
            adopt_native(request, report);
        } else {
            generic_stage("operation_guard_preflight");
            guard_snapshot = creo_mcp::guard::check_sketcher_not_active(false);
            // Recovery has its own evidence-bound path. Check callback readiness
            // only for a normal plan that will create a direct Blend.
            for (const auto &operation : request.at("operations")) {
                if (operation.value("op", "") == "loft") {
                    generic_stage("callback_preflight");
                    wchar_t executable[MAX_PATH];
                    GetModuleFileNameW(nullptr, executable, MAX_PATH);
                    std::string command;
                    resident_blend_callback(std::filesystem::path(executable).parent_path(),
                                            command);
                    break;
                }
            }
            ProName name;
            wcscpy_s(name, model_name.c_str());
            ProMdlType mdltype =
                model.value("model_type", "part") == "assembly" ? PRO_MDL_ASSEMBLY : PRO_MDL_PART;
            ProError found = ProMdlInit(name, mdltype, &board);
            bool material_fast_path = false;
            J material_admission;
            auto lightweight_mass_matches = [](ProMdl target, const J &ref_insp,
                                               ProMassProperty &out_mp) -> bool {
                if (!ref_insp.is_object() || !ref_insp.contains("volume_mm3") ||
                    !ref_insp["volume_mm3"].is_number() ||
                    !ref_insp.contains("total_surface_area_mm2") ||
                    !ref_insp["total_surface_area_mm2"].is_number())
                    return false;
                if (ProSolidMassPropertyGet((ProSolid)target, nullptr, &out_mp) != PRO_TK_NO_ERROR)
                    return false;
                auto lu = inspect_length_units(target);
                auto ls = length_scale_to_mm(target, lu);
                double s = (ls.known && ls.scale > 0.0) ? ls.scale : 1.0;
                double vol_mm3 = out_mp.volume * s * s * s;
                double area_mm2 = out_mp.surface_area * s * s;
                double ref_vol = ref_insp["volume_mm3"].get<double>();
                double ref_area = ref_insp["total_surface_area_mm2"].get<double>();
                double vol_tol = std::max(1e-3, 1e-4 * std::fabs(ref_vol));
                double area_tol = std::max(1e-3, 1e-4 * std::fabs(ref_area));
                return std::fabs(vol_mm3 - ref_vol) <= vol_tol &&
                       std::fabs(area_mm2 - ref_area) <= area_tol;
            };
            if (request.at("new").get<bool>()) {
                if (found == PRO_TK_NO_ERROR)
                    throw std::runtime_error("New model name already exists in the Creo session");
                if (found != PRO_TK_E_NOT_FOUND)
                    check(found, "CheckNewModelName");
                const J *import_op = import_geometry_choice(request);
                if (import_op) {
                    // BUG-124/C1: the importer creates the part itself, so the
                    // template copy every other new part goes through must not run
                    // first. The operation below only republishes this receipt.
                    generic_stage("import_geometry");
                    board = import_geometry_create(*import_op, model_name, report);
                } else {
                    ProPath original, destination, tfile;
                    CK(ProDirectoryCurrentGet(original));
                    path(destination, folder);
                    path(tfile, template_file);
                    CK(ProDirectoryChange(destination));
                    try {
                        ProMdl templ;
                        if (request.contains("loft_seed"))
                            templ =
                                load_isolated_loft_seed(template_file, report["seed_native_load"]);
                        else
                            CK(ProMdlFiletypeLoad(tfile, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &templ));
                        ProMdlName new_name;
                        wcscpy_s(new_name, model_name.c_str());
                        CK(ProMdlnameCopy(templ, new_name, &board));
                        if (request.contains("loft_seed"))
                            CK(ProMdlErase(templ));
                    } catch (...) {
                        ProDirectoryChange(original);
                        throw;
                    }
                    CK(ProDirectoryChange(original));
                }
                mutated = true;
                new_model_evidence.created = true;
                new_model_evidence.id_known =
                    ProMdlIdGet(board, &new_model_evidence.id) == PRO_TK_NO_ERROR;
                ProBoolean baseline = PRO_B_FALSE;
                new_model_evidence.baseline_known =
                    ProMdlModificationVerify(board, &baseline) == PRO_TK_NO_ERROR;
                new_model_evidence.baseline_modified = baseline == PRO_B_TRUE;
            } else {
                // BUG-124/C1: the documented import creates its own model, so an
                // existing model can never receive it. Python refuses this first.
                if (import_geometry_choice(request))
                    throw std::runtime_error(
                        "import_geometry creates its own new part and cannot be appended to an "
                        "existing model; submit it as the only operation of a new plan");
                if (found == PRO_TK_E_NOT_FOUND) {
                    if (checkpoint.empty())
                        throw std::runtime_error(
                            "model_reconciliation_required: no saved baseline");
                    ProPath file;
                    path(file, checkpoint);
                    CK(ProMdlFiletypeLoad(file, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &board));
                } else
                    check(found, "FindOwnedModel");
                if (checkpoint.empty() && !request.value("readonly", false))
                    throw std::runtime_error("model_reconciliation_required: refusing to adopt a "
                                             "checkpointless session model");
                ProPath origin;
                CK(ProMdlOriginGet(board, origin));
                std::wstring actual = origin, prefix = folder + L"\\";
                if (_wcsnicmp(actual.c_str(), prefix.c_str(), prefix.size()))
                    // BUG-106: name the unlock path. A same-name copy saved by
                    // another program, the GUI or a previous session has to be
                    // erased first; the refusal never erases it for the caller.
                    throw std::runtime_error(
                        "Loaded model origin does not match this MCP model's output directory. "
                        "The session holds a same-name model saved elsewhere: read "
                        "creo_erase_session_models(action='inspect'), then call "
                        "creo_erase_session_models(targets=[{name: 'MODEL_NAME', "
                        "model_type: 'part'}]) with that target and retry creo_save_model. "
                        "The session copy is never erased automatically.");
                if ((model.contains("inspection") || model.contains("inspection_ref")) &&
                    !request.value("readonly", false)) {
                    try {
                        // FEAT-052: keep the admission appearance records; the
                        // recolor op refuses components without this baseline.
                        const J admission = choice_inspection(model, "inspection");
                        recolor_set_admission(admission);
                        // BUG-104: refresh_baseline is an explicit per-op request;
                        // only then may the admission appearance come from the
                        // live pre-job read instead of the saved checkpoint.
                        bool refresh_baseline = false;
                        bool all_set_material =
                            mdltype == PRO_MDL_PART && !request.contains("loft_seed") &&
                            request.contains("operations") && request["operations"].is_array() &&
                            !request["operations"].empty();
                        if (request.contains("operations") && request["operations"].is_array())
                            for (const auto &op : request["operations"]) {
                                if (op.value("op", "") == "recolor_assembly" &&
                                    op.value("refresh_baseline", false))
                                    refresh_baseline = true;
                                if (op.value("op", "") != "set_material")
                                    all_set_material = false;
                            }
                        if (refresh_baseline)
                            recolor_prime_admission_from_board();
                        ProMassProperty pre_mp{};
                        if (all_set_material &&
                            lightweight_mass_matches(board, admission, pre_mp)) {
                            // FEAT-154: pure set_material on an existing part with a matching
                            // verified baseline skips the 3x full tessellation inspection.
                            material_fast_path = true;
                            material_admission = admission;
                        } else {
                            verify_saved(admission, inspection());
                        }
                    } catch (const std::exception &error) {
                        throw std::runtime_error(std::string("model_reconciliation_required: ") +
                                                 error.what());
                    }
                }
            }
            ProUnitsystem us;
            ProUnititem unit;
            CK(ProMdlPrincipalunitsystemGet(board, &us));
            CK(ProUnitsystemUnitGet(&us, PRO_UNITTYPE_LENGTH, &unit));
            if (wcscmp(unit.name, L"mm"))
                throw std::runtime_error("Expected millimeter model units");
            generic_stage("loaded_blend_validation");
            report["loft_checks"]["loaded"] = verify_loft_settings(L"loaded");
            J seed_profiles;
            if (request.contains("loft_seed")) {
                if (!request.at("new").get<bool>() || request.value("readonly", false))
                    throw std::runtime_error("Loft seed binding requires a new writable part");
                seed_profiles = validate_loft_seed(request["loft_seed"]);
                suppress_seed_for_profiles(request["loft_seed"]["feature_id"], true);
            }
            int operation_total = static_cast<int>(request["operations"].size());
            for (auto op : request["operations"]) {
                last_sketch_solver_info = nullptr;
                last_sketch_reference_info = nullptr;
                ++operation_index;
                operation_position = operation_index;
                operation_in_flight = op;
                executing_operation = true;
                generic_stage("execute_" + op["op"].get<std::string>());
                generic_progress(operation_index + 1, operation_total, op, "start");
                log("OPERATION_INDEX=%d INPUT=%s\n", operation_index, op.dump().c_str());
                if (!request.value("readonly", false)) {
                    mutated = true;
                    new_model_evidence.ops_mutated = true;
                }
                creo_mcp::guard::check_target_model_handle(board, mdltype, mutated);
                const ULONGLONG t_op = GetTickCount64();
                execute_operation(op);
                solve_elapsed_ms += (GetTickCount64() - t_op);
                generic_progress(operation_index + 1, operation_total, op, "done");
                executing_operation = false;
            }
            generic_stage("verify_model");
            generic_substage("verify_model_start");
            auto verify_pending_placements = [&](const char *phase) {
                for (const auto &[id, pending] : pending_constraint_placements) {
                    operation_index = pending.operation_index;
                    operation_in_flight = request["operations"].at(operation_index);
                    executing_operation = true;
                    ProAsmcomp component = {};
                    component.id = id;
                    constraint_placement_failure = nullptr;
                    last_constraint_failure = {true, -1, "", phase, "placement_unverified"};
                    CK(ProModelitemInit(board, id, PRO_FEATURE, &component));
                    verify_constraint_placement(&component, pending, phase,
                                                constraint_placement_failure);
                    operation_results.at(operation_index)["constraint_placement"] =
                        std::move(constraint_placement_failure);
                    constraint_placement_failure = nullptr;
                    executing_operation = false;
                }
            };
            if (request.contains("loft_seed")) {
                suppress_seed_for_profiles(request["loft_seed"]["feature_id"], false);
                // The seed rebinding is a plan-level construction step, not a
                // requested operation: report it beside the operations instead
                // of appending an extra result (T02: N inputs, N results).
                report["loft_seed_feature"] = bind_loft_seed(request["loft_seed"], seed_profiles);
                generic_substage("verify_model_loft_seed");
            }
            if (!request.value("readonly", false)) {
                generic_substage("verify_model_regenerate");
                CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
                verify_pending_placements("after_regenerate");
            }
            generic_substage("verify_model_inspect");
            J state;
            std::wstring saved = checkpoint;
            if (material_fast_path) {
                // FEAT-154: save, erase, reload and verify material + mass properties without
                // re-running full surface/edge tessellation twice on unchanged geometry.
                state = material_admission;
                report["aliases"] = aliases;
                generic_stage("save_and_reload");
                generic_substage("verify_model_save");
                saved = save_managed_checkpoint(checkpoint, "verify_model_save", report);
                generic_substage("verify_model_erase");
                reload_managed_checkpoint(saved, mdltype, true);
                generic_substage("verify_model_reload_regenerate");
                CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
                generic_substage("verify_model_compare");
                ProMaterial reloaded_mat{};
                ProMaterialdata reloaded_mdata{};
                CK(ProMaterialCurrentGet((ProSolid)board, &reloaded_mat));
                CK(ProMaterialDataGet(&reloaded_mat, &reloaded_mdata));
                if (!operation_results.empty()) {
                    const J &last_mat_op = operation_results.back();
                    if (last_mat_op.contains("native_mass_density") &&
                        last_mat_op["native_mass_density"].is_number()) {
                        double expected_d = last_mat_op["native_mass_density"].get<double>();
                        double actual_d = reloaded_mdata.mass_density;
                        double d_tol = std::max(1e-12, 1e-4 * std::fabs(expected_d));
                        if (std::fabs(actual_d - expected_d) > d_tol)
                            throw std::runtime_error(
                                "Reloaded material density does not match set_material value");
                    }
                }
                ProMassProperty post_mp{};
                if (!lightweight_mass_matches(board, material_admission, post_mp))
                    throw std::runtime_error(
                        "Reloaded solid mass properties drifted from admission baseline");
                auto lu = inspect_length_units(board);
                auto ls = length_scale_to_mm(board, lu);
                double s = (ls.known && ls.scale > 0.0) ? ls.scale : 1.0;
                state["center_of_gravity"] = {post_mp.center_of_gravity[0] * s,
                                              post_mp.center_of_gravity[1] * s,
                                              post_mp.center_of_gravity[2] * s};
                verify_assertions(state, request.value("assertions", J::object()));
                report["inspection"] = state;
                report["saved_file_reloaded_and_verified"] = true;
                report["material_fast_path"] = true;
            } else {
                state = inspection();
                if (request.contains("loft_seed"))
                    report["loft_seed_feature"]["before_save_geometry"] =
                        verify_seed_solid(request.at("loft_seed"), state);
                report["inspection"] = state;
                report["aliases"] = aliases;
                generic_substage("verify_model_assertions");
                verify_assertions(state, request.value("assertions", J::object()));
                if (!request.value("readonly", false)) {
                    generic_stage("before_save_blend_validation");
                    generic_substage("verify_model_before_save");
                    report["loft_checks"]["before_save"] = verify_loft_settings(L"before_save");
                    generic_stage("save_and_reload");
                    generic_substage("verify_model_save");
                    saved = save_managed_checkpoint(checkpoint, "verify_model_save", report);
                    J before = state;
                    generic_substage("verify_model_erase");
                    reload_managed_checkpoint(saved, mdltype, true);
                    generic_substage("verify_model_reload_regenerate");
                    CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
                    verify_pending_placements("after_reload");
                    generic_substage("verify_model_reload_inspect");
                    state = inspection();
                    if (request.contains("loft_seed"))
                        report["loft_seed_feature"]["reloaded_geometry"] =
                            verify_seed_solid(request.at("loft_seed"), state);
                    // FEAT-052: extend the recolor block with the persisted
                    // appearance readback before the strict comparison, so the
                    // evidence exists even when the comparison throws.
                    recolor_after_reload(state, report);
                    generic_substage("verify_model_compare");
                    verify_saved(before, state, feature_state_touched);
                    verify_assertions(state, request.value("assertions", J::object()));
                    // The reloaded model must reproduce the recorded intentional
                    // suppression set exactly: recorded == actually suppressed.
                    if (feature_state_touched) {
                        std::set<int> reloaded_suppressed;
                        for (auto &f : state["features"])
                            if (f["status"].get<int>() == PRO_FEAT_SUPPRESSED)
                                reloaded_suppressed.insert(f["id"].get<int>());
                        if (reloaded_suppressed != recorded_suppressed)
                            throw std::runtime_error(
                                "Saved model suppression set does not match the recorded registry");
                    }
                    // BUG-120 task 3: measure the panel loft's own quilt on the saved,
                    // reloaded model. Best effort: a measurement failure is receipt
                    // evidence and never rewrites the save/reload outcome.
                    panel_finalize_reloaded_geometry();
                    generic_substage("verify_model_after_reload");
                    generic_stage("after_reload_blend_validation");
                    report["loft_checks"]["after_reload"] = verify_loft_settings(L"after_reload");
                    report["saved_file_reloaded_and_verified"] = true;
                }
            }
            state["inspection_source"] =
                request.value("readonly", false) ? "live_query" : "saved_reloaded";
            state["inspection_available"] = true;
            generic_substage("verify_model_preview");
            generic_stage("display_preview");
            // Shared capture (T07): target window selection, current-window and
            // identity checks, fixed view matrix, refit/refresh/repaint order and
            // the raster call live in native/preview.h. A failed capture is
            // recorded with its raw codes beside the successful save; it never
            // turns this job into a failure and never masks the save outcome.
            J preview_json;
            J preview_file;
            int preview_code = 0;
            const ULONGLONG t_prev = GetTickCount64();
            if (request.value("readonly", false) && operation_results.size() == 1 &&
                operation_results[0].value("op", "") == "export" &&
                operation_results[0].contains("preview")) {
                // The requested JPEG is the preview for this read-only job.
                const J &rendered = operation_results[0];
                preview_json = rendered.at("preview");
                preview_code = rendered.at("preview_code");
                preview_file = rendered.at("file");
            } else if (request.value("readonly", false) && !mutated) {
                // FEAT-150: skip redundant rasterization on read-only / dry_run queries.
                preview_json = {{"status", "skipped"}, {"reason", "readonly_fast_path"}};
                preview_code = 0;
                preview_file = nullptr;
                log("PREVIEW=%s\n", preview_json.dump().c_str());
            } else {
                PreviewStepOutcome preview = capture_preview(board, job + L"\\output\\preview.jpg",
                                                             true, 8, 6, PRORASTERTYPE_JPEG);
                preview_json = preview_outcome_json(preview);
                preview_code = preview.raster_code;
                preview_file = preview_written(preview) ? J(utf8(preview.path)) : J(nullptr);
                log("PREVIEW=%s\n", preview_json.dump().c_str());
            }
            preview_elapsed_ms = GetTickCount64() - t_prev;
            finalize_operation_results(request, true, false, request.value("readonly", false),
                                       false);
            report.update({{"success", true},
                           {"toolkit_code", 0},
                           {"inspection", state},
                           {"aliases", aliases},
                           {"part_file", utf8(saved)},
                           {"preview_code", preview_code},
                           {"preview", preview_json},
                           {"preview_file", preview_file},
                           {"operations", operation_results}});
            if (feature_state_touched) {
                // Model-level registries ride with the confirmed terminal
                // state; they are never published from a failed job.
                report["feature_tombstones"] = feature_tombstones;
                report["suppressed_features"] = suppressed_features;
            }
            log("BUILD_SUCCESS=1\n");
        }
        report["guard"] = creo_mcp::guard::build_guard_ok_receipt(
            guard_snapshot, guard_lock_acquired, guard_lock_abandoned);
    } catch (const creo_mcp::guard::GuardFailure &error) {
        report["error_code"] = error.code();
        report["code"] = error.code();
        report["message"] = error.what();
        report["toolkit_code"] = PRO_TK_GENERAL_ERROR;
        report["guard"] =
            creo_mcp::guard::build_guard_receipt(error, guard_lock_acquired, guard_lock_abandoned);
        if (error.pre_flight_rejection())
            report["model_unchanged"] = true;
        log("GUARD_FAILED=%s MESSAGE=%s\n", error.code().c_str(), error.what());
    } catch (ProError error) {
        report["toolkit_code"] = error;
        // FEAT-012/FEAT-008: this is the failing call's own return code.
        failure_pro_error = J(error);
        failure_pro_error_source = "toolkit";
        report["message"] = "Toolkit call " + last_toolkit_error + " failed with code " +
                            std::to_string(error) + " during " + generic_phase;
        // BUG-097 L2: a failure with a captured ProErrorlist keeps its bounded
        // element/type/error triples and the original section solver messages
        // in the receipt; the text above stays a summary, never the only copy.
        if (!last_feature_error_report.is_null()) {
            report["feature_errors"] = last_feature_error_report;
            const J &element_errors = last_feature_error_report["element_errors"];
            std::string detail;
            for (const auto &entry : element_errors["sample"]) {
                if (!detail.empty())
                    detail += "; ";
                detail += "element=" + std::to_string(entry["element"].get<int>()) +
                          " type=" + std::to_string(entry["type"].get<int>()) +
                          " error=" + std::to_string(entry["error"].get<int>());
            }
            if (element_errors["truncated"].get<bool>())
                detail += "; ...(total " + std::to_string(element_errors["total"].get<int>()) +
                          ", sample capped)";
            if (!detail.empty())
                report["message"] += " Element errors: " + detail + ".";
        }
        log("BUILD_FAILED=%d\n", error);
    } catch (const std::exception &error) {
        report["message"] = error.what();
        if (std::string(error.what()).find("model_reconciliation_required:") == 0)
            report["code"] = "model_reconciliation_required";
        report["toolkit_code"] = PRO_TK_GENERAL_ERROR;
        if (!last_feature_error_report.is_null())
            report["feature_errors"] = last_feature_error_report;
        log("BUILD_FAILED=%s\n", error.what());
    }
    // BUG-109: the completed verify_model sub-stages ride both outcomes, so a
    // stalled save/reload is identifiable from the receipt alone. Old receipts
    // without this key stay valid; nothing is derived from it.
    if (!verify_stages.empty())
        report["verify_stages"] = verify_stages;
    if (!report["success"].get<bool>()) {
        // BUG-105: "mutated" means an operation was dispatched (or a new model
        // was created). A failure with no dispatch left the registered model
        // exactly as it was, whatever the stage, so publish that evidence for
        // the registry to keep the model ready instead of unrecoverable.
        if (!mutated)
            report["model_unchanged"] = true;
        report["failed_stage"] = generic_phase;
        report["failed_toolkit_call"] =
            last_toolkit_error.empty() ? J(nullptr) : J(last_toolkit_error);
        report["failed_operation_index"] = executing_operation ? J(operation_index) : J(nullptr);
        // FEAT-012/FEAT-008: bounded structured context for the failing input
        // (index, operation, stage, names, raw code, bounded text, and the
        // caller's own placement matrix when applicable).
        const std::string failure_message =
            report.contains("message") && report["message"].is_string()
                ? report["message"].get<std::string>()
                : std::string();
        report["failed_operation"] = failed_operation_context(
            operation_in_flight, operation_index, executing_operation, generic_phase,
            failure_pro_error, failure_pro_error_source, last_toolkit_error, failure_message);
        if (constraint_placement_failure.is_object())
            report["constraint_placement_failure"] = constraint_placement_failure;
        // BUG-111: a failed transform names its own backend, angles and reference
        // count instead of leaving only a Toolkit code and the phase name.
        if (executing_operation && operation_in_flight.is_object() &&
            operation_in_flight.value("op", "") == "geometry_transform")
            report["failed_transform"] = transform_failure_report(operation_in_flight);
        // An intermediate inspection is useful diagnostic evidence but is not
        // the restored/current model. Publish it separately, never as a baseline.
        if (report.contains("inspection"))
            report["failure_inspection"] = report["inspection"];
        if (!failed_features.empty())
            report["failed_features"] = failed_features;
        report["inspection"] = nullptr;
        report["inspection_source"] = "unavailable";
    }
    if (!report["success"].get<bool>() && connected && mutated && !checkpoint.empty()) {
        log("PHASE=rollback_to_saved_checkpoint\n");
        // BUG-113: the baseline and the restored state stay readable in the
        // catch blocks, so a rejected comparison reports the actual
        // difference instead of only the comparison's message.
        J rollback_baseline = nullptr;
        J rollback_restored = nullptr;
        try {
            const bool assembly = request["model"].value("model_type", "part") == "assembly";
            reload_managed_checkpoint(checkpoint, assembly ? PRO_MDL_ASSEMBLY : PRO_MDL_PART);
            // Restore the model-level feature registries from the request
            // before verifying the restored state: a partially executed
            // suppress/delete must not leak into the accepted set.
            const J &rollback_model = request["model"];
            feature_tombstones = rollback_model.contains("feature_tombstones") &&
                                         rollback_model["feature_tombstones"].is_object()
                                     ? rollback_model["feature_tombstones"]
                                     : J::object();
            suppressed_features = rollback_model.contains("suppressed_features") &&
                                          rollback_model["suppressed_features"].is_object()
                                      ? rollback_model["suppressed_features"]
                                      : J::object();
            refresh_recorded_suppressed();
            feature_state_effects = J::object();
            feature_state_touched = false;
            rollback_baseline = rollback_model.contains("inspection_ref")
                                    ? read_inspection_ref(rollback_model.at("inspection_ref"))
                                    : rollback_model["inspection"];
            CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
            J restored = inspection();
            rollback_restored = restored;
            verify_saved(rollback_baseline, restored);
            // FEAT-052: after the checkpoint reload, compare the restored
            // appearance against the baseline captured before the first
            // appearance write; an unprovable or mismatching restore keeps
            // the existing unknown protection.
            recolor_rollback_check(restored);
            aliases = rollback_model.contains("aliases_ref")
                          ? read_inspection_ref(rollback_model.at("aliases_ref"))
                          : rollback_model["aliases"];
            report["loft_checks"]["rollback"] = verify_loft_settings(L"rollback");
            CK(ProMdlDisplay(board));
            restored["inspection_source"] = "rollback_verified";
            restored["inspection_available"] = true;
            report["inspection"] = restored;
            report["inspection_source"] = "rollback_verified";
            report["aliases"] = aliases;
            report["rollback_succeeded"] = true;
        } catch (const std::exception &e) {
            report["rollback_message"] = e.what();
            report["rollback_difference"] =
                rollback_difference_report(rollback_baseline, rollback_restored, e.what());
        } catch (ProError e) {
            report["rollback_code"] = e;
            report["rollback_message"] = "Checkpoint rollback failed at " + last_toolkit_error;
            report["rollback_difference"] = rollback_difference_report(
                rollback_baseline, rollback_restored, report["rollback_message"]);
        }
    }
    // BUG-096: failed new-model orphan cleanup runs in the same Toolkit lock,
    // after the restore-checkpoint block (the two domains are mutually
    // exclusive: cleanup only ever erases a never-saved job-created orphan,
    // rollback only ever restores a saved checkpoint).
    if (!report["success"].get<bool>()) {
        try {
            report["failed_model_cleanup"] = failed_model_cleanup_receipt(request, connected);
        } catch (...) {
            report["failed_model_cleanup"] =
                cleanup_receipt(false, "unknown", "not_reported", nullptr, false);
        }
    }
    if (!report["success"].get<bool>()) {
        finalize_operation_results(request, false, report.value("rollback_succeeded", false),
                                   request.is_object() && request.value("readonly", false),
                                   cleanup_clears_managed_effect(report));
        // Accepted plans always report their per-operation outcome, including
        // the operations that were never started.
        report["operations"] = operation_results;
    }
    // FEAT-052: publish the final recolor evidence (including the rollback
    // appearance check on the failure path) into the job terminal state.
    recolor_publish(report);
    report["timings_ms"] = {{"daemon_reused", using_shared_session},
                            {"connect_ms", connect_elapsed_ms},
                            {"solve_ms", solve_elapsed_ms},
                            {"preview_ms", preview_elapsed_ms},
                            {"native_total_ms", GetTickCount64() - job_start_tick}};
    generic_stage("disconnect");
    if (recovery_deadline)
        recovery_deadline->complete();
    split_report_inspections(request, report);
    int delivered = deliver_worker_result(job, report, connected && !using_shared_session, [&]() {
        int code = ProEngineerDisconnect(&process, 15);
        log("DISCONNECT=%d\n", code);
        return code;
    });
    generic_stage("result_delivery_complete");
    fclose(board_log);
    board_log = nullptr;
    if (using_shared_session)
        reset_generic_job_state();
    return delivered;
}
