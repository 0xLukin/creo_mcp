#include "pch.h"
#include "generic_api.h"
#include "inspection_units.h"
#include "assembly_units.h"
#include "surface_measure.h"
#include "callback_identity.h"
#include "panel_protocol.h"
// Creo 10 ordinary Blend: asynchronous orchestration with a small synchronous
// external-selection callback. All references are resolved before the dashboard.
#include <ProToolkitDll.h>
#include <ProSelbuffer.h>
#include <ProMenu.h>
#include <ProUtil.h>
#include "callback_runtime.h"

// F01/B1: a client rejected by the resident-callback preflight must be able to
// discover the callback-free seed route at the point of failure. This is guidance
// only; it never loads a DLL and never changes Creo security settings.
static const char *const SEED_ROUTE_NOTE =
    "Callback-free alternative: creo_new_loft_part (new_part_only) creates a NEW part by "
    "rebinding a published native Blend seed and does not need a resident DLL callback. Bundled "
    "seeds cover 2/3/4/6 straight and 2/3/4/5/6 smooth (5/straight is not bundled; 7-20 sections "
    "require an explicit compatible seed_file and seed_feature_id). Call creo_list_seeds to read "
    "verified_combinations and callback_free_route, and creo_validate_seed to check installed "
    "bytes. This route cannot append a Blend to an existing model, and available seeds do not "
    "prove the current Creo session can load them.";

ProToolkitDllHandle resident_blend_callback(const std::filesystem::path &build,
                                            std::string &command) {
    ProToolkitDllHandle module = nullptr;
    J status = callback_runtime_status(build, module, command);
    log("BLEND_CALLBACK_PREFLIGHT=%s\n", status.dump().c_str());
    if (!module) {
        J route = J::object();
        route["tool"] = "creo_new_loft_part";
        route["callback_required"] = false;
        route["preflight_tools"] = J::array({"creo_list_seeds", "creo_validate_seed"});
        route["note"] = SEED_ROUTE_NOTE;
        status["callback_free_route"] = route;
        throw std::runtime_error("BLEND_CALLBACK_SETUP_REQUIRED: " + status.dump());
    }
    return module;
}

[[noreturn]] void require_blend_callback_setup(const std::filesystem::path &build) {
    ProName option = L"open_protk_unsigned_apps";
    ProPath value = L"";
    ProError code =
        trace_blend_call("blend_loader_policy", [&] { return ProConfigoptionGet(option, value); });
    std::wstring policy = value;
    for (auto &c : policy)
        if (c >= L'A' && c <= L'Z')
            c += L'a' - L'A';
    log("BLEND_LOADER_POLICY code=%d policy=%s\n", code, utf8(policy).c_str());
    throw std::runtime_error(
        "BLEND_CALLBACK_SETUP_REQUIRED: No DLL load or Blend creation was attempted. "
        "The unsigned Toolkit callback is not initialized, and Creo loader policy is " +
        (code ? std::string("unverified (Toolkit code ") + std::to_string(code) + ")"
              : utf8(policy)) +
        ". Modeling never loads a DLL, including under ALWAYS policy. Register and "
        "start the callback using Creo Auxiliary Applications and " +
        utf8((build / L"blend_callback_setup.json").wstring()) +
        " (registry_file), review its DLL prompt before modeling, then retry a new "
        "confirmed request. MCP never changes Creo security settings. " +
        std::string(SEED_ROUTE_NOTE));
}

void resident_blend_task(ProToolkitDllHandle module, const char *function,
                         const std::wstring &request_file) {
    ProArgument *inputs = nullptr, *outputs = nullptr;
    CK(ProArrayAlloc(1, sizeof(ProArgument), 1, (ProArray *)&inputs));
    inputs[0] = {};
    wcscpy_s(inputs[0].label, L"request_file");
    inputs[0].value.type = PRO_VALUE_TYPE_WSTRING;
    try {
        CK(ProValuedataWstringSet(&inputs[0].value, const_cast<wchar_t *>(request_file.c_str())));
        ProCharPath name;
        strcpy_s(name, function);
        ProError returned = PRO_TK_GENERAL_ERROR;
        ProError code = trace_blend_call(function, [&] {
            return ProToolkitTaskExecute(module, name, inputs, &outputs, &returned);
        });
        if (code || returned)
            throw std::runtime_error(
                std::string(function) + " rejected the resident callback request (Toolkit code " +
                std::to_string(code) + ", callback code " + std::to_string(returned) +
                "); inspect the active model/window and the previous Blend "
                "job before retrying; unknown requests are never reset automatically");
    } catch (...) {
        if (outputs)
            ProArgumentProarrayFree(&outputs);
        ProArgumentProarrayFree(&inputs);
        throw;
    }
    if (outputs)
        CK(ProArgumentProarrayFree(&outputs));
    CK(ProArgumentProarrayFree(&inputs));
}

static void cancel_active_blend_dashboard() {
    try {
        std::wstring cancel_macro =
            L"~ Activate `UI Message Dialog` `ok`; ~ Activate `UI Message Dialog` `confirm`; "
            L"~ Activate `UI Message Dialog` `cancel`; ~ Activate `main_dlg_cur` `dashInst0.Quit`; "
            L"~ Activate `UI Message Dialog` `yes`; ~ Activate `UI Message Dialog` `ok`;";
        ProError code = ProMacroLoad(cancel_macro.data());
        log("BLEND_DASHBOARD_CANCEL code=%d\n", (int)code);
    } catch (...) {
        log("BLEND_DASHBOARD_CANCEL_EXCEPTION=1\n");
    }
}

static bool segments_cross_2d(const std::array<double, 2> &a0, const std::array<double, 2> &a1,
                              const std::array<double, 2> &b0, const std::array<double, 2> &b1) {
    auto dist = [](const std::array<double, 2> &p, const std::array<double, 2> &q) {
        return hypot(p[0] - q[0], p[1] - q[1]);
    };
    const double shared_eps = 1e-4;
    if (dist(a0, b0) <= shared_eps || dist(a0, b1) <= shared_eps || dist(a1, b0) <= shared_eps ||
        dist(a1, b1) <= shared_eps)
        return false;
    auto cross2 = [](const std::array<double, 2> &o, const std::array<double, 2> &p,
                     const std::array<double, 2> &q) {
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0]);
    };
    const double d1 = cross2(a0, a1, b0);
    const double d2 = cross2(a0, a1, b1);
    const double d3 = cross2(b0, b1, a0);
    const double d4 = cross2(b0, b1, a1);
    const double eps = 1e-6;
    return ((d1 > eps && d2 < -eps) || (d1 < -eps && d2 > eps)) &&
           ((d3 > eps && d4 < -eps) || (d3 < -eps && d4 > eps));
}

J generic_loft(const J &op) {
    if (op.value("mode", "add") != "add" || op.value("new_body", false))
        throw std::runtime_error(
            "Direct Blend currently supports solid add into the default body only");
    wchar_t executable[MAX_PATH];
    GetModuleFileNameW(nullptr, executable, MAX_PATH);
    const auto build = std::filesystem::path(executable).parent_path();
    J before = inspection(), curves = J::array();

    // C1: support arbitrary parallel section planes (XY, YZ, XZ or custom parallel datums)
    // with strictly monotonic offsets along the first section's plane normal.
    bool has_ref_plane = false;
    V ref_normal = {0, 0, 1};
    V actual_ref_normal = {0, 0, 1};
    double prev_meta_offset = 0.0;
    double prev_actual_offset = 0.0;
    int meta_dir = 0;
    int actual_dir = 0;

    struct SectionSummaryInfo {
        int feature_id = 0;
        double plane_offset = 0.0;
        V centroid = {0, 0, 0};
        V bb_min = {HUGE_VAL, HUGE_VAL, HUGE_VAL};
        V bb_max = {-HUGE_VAL, -HUGE_VAL, -HUGE_VAL};
        bool has_bbox = false;
    };
    std::vector<SectionSummaryInfo> section_infos;

    for (auto reference : op.at("sections")) {
        int id = feature_id(reference);
        J meta;
        for (auto item : aliases)
            if (item.value("feature_id", -1) == id &&
                (item.value("op", "") == "sketch" || item.value("op", "") == "airfoil_sketch"))
                meta = item;
        if (meta.is_null() || !meta.contains("origin") || !meta.contains("normal"))
            throw std::runtime_error("Direct Blend requires MCP-owned independent sketches");
        V normal = normalized(vec(meta["normal"])), origin = vec(meta["origin"]);
        if (!has_ref_plane) {
            ref_normal = normal;
            prev_meta_offset = dot(origin, ref_normal);
        } else {
            if (fabs(dot(normal, ref_normal)) < 1.0 - 1e-6)
                throw std::runtime_error(
                    "LOFT_SECTION_FRAME_UNSUPPORTED: Blend sections must lie on parallel planes");
            double cur_offset = dot(origin, ref_normal);
            double delta = cur_offset - prev_meta_offset;
            if (fabs(delta) <= 1e-6 || (meta_dir != 0 && delta * meta_dir <= 0.0))
                throw std::runtime_error(
                    "LOFT_SECTION_ORDER: Blend section planes must be strictly monotonic along "
                    "the plane normal");
            if (meta_dir == 0)
                meta_dir = delta > 0.0 ? 1 : -1;
            prev_meta_offset = cur_offset;
        }
        ProFeature profile;
        CK(ProFeatureInit((ProSolid)board, id, &profile));
        ProFeattype type;
        CK(ProFeatureTypeGet(&profile, &type));
        if (type != PRO_FEAT_CURVE)
            throw std::runtime_error("Blend section is not an independent sketch");
        ProSection actual = nullptr;
        CK(ProFeatureSectionCopy(&profile, 0, &actual));
        ProMatrix location;
        ProError positioned = ProSectionLocationGet(actual, location);
        // C2: inspect the actual solved native section before ever opening the
        // Blend dashboard, so unclosed/branched/degenerate profiles cannot hang Creo.
        J profile_diag = section_profile_summary(actual, "blend_section_preflight");
        CK(ProSectionFree(&actual));
        check(positioned, "InspectActualBlendSectionPlane");
        if (profile_diag.value("available", false)) {
            int closed_cnt = profile_diag.value("closed_contours", 0);
            int total_cnt = profile_diag.value("contours", 0);
            int open_cnt = profile_diag.value("open_ends", 0);
            int branch_cnt = profile_diag.value("branched_points", 0);
            if (closed_cnt != 1 || total_cnt != 1 || open_cnt != 0 || branch_cnt != 0)
                throw std::runtime_error(
                    "LOFT_SECTION_NOT_CLOSED: Blend section feature " + std::to_string(id) +
                    " is not one closed contour (contours=" + std::to_string(total_cnt) +
                    ", closed=" + std::to_string(closed_cnt) +
                    ", open_ends=" + std::to_string(open_cnt) +
                    ", branched=" + std::to_string(branch_cnt) + ", max_endpoint_gap_mm=" +
                    std::to_string(profile_diag.value("max_endpoint_gap_mm", 0.0)) +
                    "); refused before opening Blend dashboard");
            if (profile_diag.contains("solved_section_area_mm2") &&
                profile_diag["solved_section_area_mm2"].is_number() &&
                profile_diag["solved_section_area_mm2"].get<double>() <= 1e-6)
                throw std::runtime_error(
                    "LOFT_SECTION_DEGENERATE: Blend section feature " + std::to_string(id) +
                    " has zero/degenerate closed area; refused before opening Blend dashboard");
        }
        V actual_n = normalized({location[2][0], location[2][1], location[2][2]});
        V actual_o = {location[3][0], location[3][1], location[3][2]};
        double actual_offset = 0.0;
        if (!has_ref_plane) {
            actual_ref_normal = actual_n;
            actual_offset = dot(actual_o, actual_ref_normal);
            prev_actual_offset = actual_offset;
            has_ref_plane = true;
        } else {
            if (fabs(dot(actual_n, actual_ref_normal)) < 1.0 - 1e-6)
                throw std::runtime_error(
                    "LOFT_SECTION_FRAME_UNSUPPORTED: Actual Blend section planes must be parallel");
            actual_offset = dot(actual_o, actual_ref_normal);
            double delta = actual_offset - prev_actual_offset;
            if (fabs(delta) <= 1e-6 || (actual_dir != 0 && delta * actual_dir <= 0.0))
                throw std::runtime_error(
                    "LOFT_SECTION_ORDER: Actual Blend section planes must be strictly monotonic "
                    "along the plane normal");
            if (actual_dir == 0)
                actual_dir = delta > 0.0 ? 1 : -1;
            prev_actual_offset = actual_offset;
        }
        log("BLEND_ACTUAL_SECTION_PLANE feature=%d offset=%.12f normal=(%.6f,%.6f,%.6f)\n", id,
            actual_offset, actual_ref_normal[0], actual_ref_normal[1], actual_ref_normal[2]);

        SectionSummaryInfo sec_info;
        sec_info.feature_id = id;
        sec_info.plane_offset = actual_offset;
        V sum_pt = {0, 0, 0};
        int sample_count = 0;

        J items = J::array();
        CK(ProFeatureGeomitemVisit(&profile, PRO_CURVE, collect_geom_ids, nullptr, &items));
        bool found = false;
        for (auto item : items) {
            ProCurve curve;
            CK(ProCurveInit((ProSolid)board, item["id"], &curve));
            ProEnttype kind;
            CK(ProCurveTypeGet(curve, &kind));
            if (kind != PRO_ENT_CMP_CRV) {
                if (!found) {
                    curves.push_back(item["id"]);
                    found = true;
                }
                for (int k = 0; k <= 4; k++) {
                    ProVector pt = {0, 0, 0};
                    if (ProCurveXyzdataEval(curve, 0.25 * k, pt, nullptr, nullptr) ==
                        PRO_TK_NO_ERROR) {
                        for (int ax = 0; ax < 3; ax++) {
                            sec_info.bb_min[ax] = std::min(sec_info.bb_min[ax], pt[ax]);
                            sec_info.bb_max[ax] = std::max(sec_info.bb_max[ax], pt[ax]);
                            sum_pt[ax] += pt[ax];
                        }
                        sec_info.has_bbox = true;
                        sample_count++;
                    }
                }
            }
        }
        if (!found)
            throw std::runtime_error("Blend section has no selectable curve");
        if (sample_count > 0)
            sec_info.centroid = scale(sum_pt, 1.0 / sample_count);
        section_infos.push_back(sec_info);
    }
    std::string resident_command;
    ProToolkitDllHandle module = resident_blend_callback(build, resident_command);
    if (!module)
        require_blend_callback_setup(build);
    activate_blend_context();
    CK(ProSelbufferClear());
    std::string token = "CreoMcpBlend_" + std::to_string(GetCurrentProcessId()) + "_" +
                        std::to_string(GetTickCount64());
    std::string command = resident_command;
    std::filesystem::path callback_dir = std::filesystem::path(generic_job) / token;
    std::filesystem::create_directory(callback_dir);
    std::ofstream request(callback_dir / L"callback_request.json", std::ios::binary);
    request << J{
        {"protocol", creo_mcp_callback::protocol},
        {"model_name", utf8(model_name)},
        {"command", command},
        {"curve_ids",
         curves}}.dump(2);
    request.close();
    bool prepared = false;
    log("BLEND_CALLBACK_MODE=resident\n");
    J loft_geometry = J::object();
    try {
        resident_blend_task(module, "CreoMcpBlendPrepare",
                            (callback_dir / L"callback_request.json").wstring());
        prepared = true;
        std::wstring macro =
            L"~ Command `ProCmdFtPBlend`; ~ Activate `main_dlg_cur` `chkbn.blend_sectionspage.0` "
            L"1; ~ Select `blend_sectionspage.0.0` `PH.sketchselopt` 1 `Selected`; ~ Activate `UI "
            L"Message Dialog` `confirm`;";
        for (size_t i = 0; i < curves.size(); i++) {
            if (i)
                macro += L"~ Activate `blend_sectionspage.0.0` `PH.insertbtn`;";
            macro += L"~ Focus `blend_sectionspage.0.0` `PH.curve_coll_repr`; ~ Select "
                     L"`blend_sectionspage.0.0` `PH.curve_coll_repr` 0; ~ Activate "
                     L"`blend_sectionspage.0.0` `PH.chain_btn`; ~ Select `chain_dlg` `ChainMethod` "
                     L"1 `others`; ~ Select `chain_dlg` `RuleOptions` 1 `all_curves_in_feature`; ~ "
                     L"Command `" +
                     wide(command) + L"`; ~ Activate `chain_dlg` `OKButton`;";
        }
        // C2: dismiss any modal error/warning dialog before quitting the dashboard
        // so a failed Blend never leaves Creo wedged on a modal prompt.
        macro += L"~ Activate `main_dlg_cur` `chkbn.blend_optionspage.0` 1; ~ Select "
                 L"`blend_optionspage.0.0` `PH.blendoptions` 1 `" +
                 wide(op.value("interpolation", "straight") == "smooth" ? "Smooth" : "Straight") +
                 L"`; ~ Activate `main_dlg_cur` `dashInst0.Done`;"
                 L" ~ Activate `UI Message Dialog` `ok`; ~ Activate `UI Message Dialog` `confirm`;"
                 L" ~ Activate `main_dlg_cur` `dashInst0.Quit`;"
                 L" ~ Activate `UI Message Dialog` `yes`; ~ Activate `UI Message Dialog` `ok`;";
        CK(trace_blend_call("blend_macro_submit", [&] { return ProMacroLoad(macro.data()); }));
        log("PHASE=blend_feature_validation\n");
        J after = inspection();
        std::ifstream file(callback_dir / L"callback_result.json");
        J selected;
        file >> selected;
        if (selected.value("selected", 0) != (int)curves.size() ||
            selected.value("exception", false))
            throw std::runtime_error(
                "Blend callback did not select every section; inspect callback_result.json");
        std::set<int> original;
        for (auto f : before["features"])
            original.insert(f["id"].get<int>());
        std::vector<int> candidates;
        for (auto f : after["features"])
            if (!original.count(f["id"]) && f["type"].get<int>() == PRO_FEAT_PROTRUSION) {
                ProFeature native;
                CK(ProFeatureInit((ProSolid)board, f["id"], &native));
                ProLine subtype;
                CK(ProFeatureSubtypeGet(&native, subtype));
                if (!wcscmp(subtype, L"\u6df7\u5408") || !_wcsicmp(subtype, L"Blend"))
                    candidates.push_back(native.id);
            }
        if (candidates.size() != 1)
            throw std::runtime_error(
                "Blend command did not create exactly one active native solid Blend");
        ProFeature created;
        CK(ProFeatureInit((ProSolid)board, candidates[0], &created));
        int count = 0;
        CK(ProFeatureNumSectionsGet(&created, &count));
        if (count != (int)curves.size())
            throw std::runtime_error("Created Blend section count differs from request");
        const std::string interpolation = op.value("interpolation", "straight");
        if (read_blend_setting(created.id, L"created")["interpolation"] != interpolation)
            throw std::runtime_error("Created Blend interpolation differs from request");

        // C3: inspect created Blend bounding box & lateral vertex correspondence,
        // and reject crossed/twisted straight-blend lateral edges.
        V feat_min = {HUGE_VAL, HUGE_VAL, HUGE_VAL};
        V feat_max = {-HUGE_VAL, -HUGE_VAL, -HUGE_VAL};
        bool has_feat_bbox = false;
        J feat_surfaces = J::array();
        if (ProFeatureGeomitemVisit(&created, PRO_SURFACE, collect_geom_ids, nullptr,
                                    &feat_surfaces) == PRO_TK_NO_ERROR) {
            for (const auto &s_item : feat_surfaces) {
                ProSurface surf = nullptr;
                if (ProSurfaceInit((ProSolid)board, s_item["id"], &surf) == PRO_TK_NO_ERROR) {
                    ProGeomitemdata *sdata = nullptr;
                    if (ProSurfaceDataGet(surf, &sdata) == PRO_TK_NO_ERROR && sdata &&
                        sdata->data.p_surface_data) {
                        for (int ax = 0; ax < 3; ax++) {
                            feat_min[ax] =
                                std::min(feat_min[ax], sdata->data.p_surface_data->xyz_min[ax]);
                            feat_max[ax] =
                                std::max(feat_max[ax], sdata->data.p_surface_data->xyz_max[ax]);
                        }
                        has_feat_bbox = true;
                        ProGeomitemdataFree(&sdata);
                    }
                }
            }
        }
        // Build orthonormal basis (basis_u, basis_v) in the section plane for 2D twist checks.
        V helper_axis = fabs(actual_ref_normal[0]) < 0.9 ? V{1, 0, 0} : V{0, 1, 0};
        V basis_u = normalized(cross(actual_ref_normal, helper_axis));
        V basis_v = cross(actual_ref_normal, basis_u);
        auto project_2d = [&](const V &p) -> std::array<double, 2> {
            return {dot(p, basis_u), dot(p, basis_v)};
        };

        struct LateralEdge {
            int edge_id = 0;
            size_t sec_from = 0;
            size_t sec_to = 0;
            V p0 = {0, 0, 0};
            V p1 = {0, 0, 0};
            double length = 0.0;
        };
        std::vector<LateralEdge> lateral_edges;
        J feat_edges = J::array();
        if (ProFeatureGeomitemVisit(&created, PRO_EDGE, collect_geom_ids, nullptr, &feat_edges) ==
            PRO_TK_NO_ERROR) {
            for (const auto &e_item : feat_edges) {
                ProEdge edge = nullptr;
                if (ProEdgeInit((ProSolid)board, e_item["id"], &edge) != PRO_TK_NO_ERROR)
                    continue;
                ProVector ep0 = {0, 0, 0}, ep1 = {0, 0, 0};
                if (ProEdgeXyzdataEval(edge, 0.0, ep0, nullptr, nullptr, nullptr) !=
                        PRO_TK_NO_ERROR ||
                    ProEdgeXyzdataEval(edge, 1.0, ep1, nullptr, nullptr, nullptr) !=
                        PRO_TK_NO_ERROR)
                    continue;
                V vp0 = {ep0[0], ep0[1], ep0[2]};
                V vp1 = {ep1[0], ep1[1], ep1[2]};
                for (int ax = 0; ax < 3; ax++) {
                    feat_min[ax] = std::min(feat_min[ax], std::min(vp0[ax], vp1[ax]));
                    feat_max[ax] = std::max(feat_max[ax], std::max(vp0[ax], vp1[ax]));
                }
                has_feat_bbox = true;
                double s0 = dot(vp0, actual_ref_normal);
                double s1 = dot(vp1, actual_ref_normal);
                auto match_section = [&](double s_val) -> int {
                    int best = -1;
                    double best_err = HUGE_VAL;
                    for (size_t idx = 0; idx < section_infos.size(); idx++) {
                        double err = fabs(s_val - section_infos[idx].plane_offset);
                        if (err < best_err) {
                            best_err = err;
                            best = (int)idx;
                        }
                    }
                    if (best >= 0 && best_err <= 0.1)
                        return best;
                    return -1;
                };
                int idx0 = match_section(s0);
                int idx1 = match_section(s1);
                if (idx0 >= 0 && idx1 >= 0 && std::abs(idx1 - idx0) == 1) {
                    if (idx0 > idx1) {
                        std::swap(idx0, idx1);
                        std::swap(vp0, vp1);
                    }
                    V diff = add(vp1, scale(vp0, -1.0));
                    lateral_edges.push_back({e_item["id"].get<int>(), (size_t)idx0, (size_t)idx1,
                                             vp0, vp1, sqrt(dot(diff, diff))});
                }
            }
        }

        V exp_min = {HUGE_VAL, HUGE_VAL, HUGE_VAL};
        V exp_max = {-HUGE_VAL, -HUGE_VAL, -HUGE_VAL};
        bool has_exp_bbox = false;
        for (const auto &si : section_infos) {
            if (!si.has_bbox)
                continue;
            for (int ax = 0; ax < 3; ax++) {
                exp_min[ax] = std::min(exp_min[ax], si.bb_min[ax]);
                exp_max[ax] = std::max(exp_max[ax], si.bb_max[ax]);
            }
            has_exp_bbox = true;
        }
        double bbox_overshoot_mm = 0.0;
        if (has_feat_bbox && has_exp_bbox) {
            for (int ax = 0; ax < 3; ax++) {
                bbox_overshoot_mm = std::max(bbox_overshoot_mm, exp_min[ax] - feat_min[ax]);
                bbox_overshoot_mm = std::max(bbox_overshoot_mm, feat_max[ax] - exp_max[ax]);
            }
        }

        int crossed_pairs = 0;
        double max_twist_deg = 0.0;
        J correspondence = J::array();
        for (size_t i = 0; i < lateral_edges.size(); i++) {
            const auto &le = lateral_edges[i];
            if (correspondence.size() < 64) {
                correspondence.push_back({{"edge_id", le.edge_id},
                                          {"section_from", le.sec_from},
                                          {"section_to", le.sec_to},
                                          {"start", J::array({le.p0[0], le.p0[1], le.p0[2]})},
                                          {"end", J::array({le.p1[0], le.p1[1], le.p1[2]})},
                                          {"length_mm", le.length}});
            }
            auto p0_2d = project_2d(add(le.p0, scale(section_infos[le.sec_from].centroid, -1.0)));
            auto p1_2d = project_2d(add(le.p1, scale(section_infos[le.sec_to].centroid, -1.0)));
            if (hypot(p0_2d[0], p0_2d[1]) > 1e-4 && hypot(p1_2d[0], p1_2d[1]) > 1e-4) {
                double a0 = atan2(p0_2d[1], p0_2d[0]);
                double a1 = atan2(p1_2d[1], p1_2d[0]);
                double d = fabs(a1 - a0) * 180.0 / 3.14159265358979323846;
                if (d > 180.0)
                    d = 360.0 - d;
                max_twist_deg = std::max(max_twist_deg, d);
            }
            auto seg_a0 = project_2d(le.p0);
            auto seg_a1 = project_2d(le.p1);
            for (size_t j = i + 1; j < lateral_edges.size(); j++) {
                if (lateral_edges[j].sec_from != le.sec_from ||
                    lateral_edges[j].sec_to != le.sec_to)
                    continue;
                if (segments_cross_2d(seg_a0, seg_a1, project_2d(lateral_edges[j].p0),
                                      project_2d(lateral_edges[j].p1)))
                    crossed_pairs++;
            }
        }

        loft_geometry = {
            {"section_normal",
             J::array({actual_ref_normal[0], actual_ref_normal[1], actual_ref_normal[2]})},
            {"feature_bbox_mm", has_feat_bbox
                                    ? J::array({J::array({feat_min[0], feat_min[1], feat_min[2]}),
                                                J::array({feat_max[0], feat_max[1], feat_max[2]})})
                                    : J(nullptr)},
            {"expected_sections_bbox_mm",
             has_exp_bbox ? J::array({J::array({exp_min[0], exp_min[1], exp_min[2]}),
                                      J::array({exp_max[0], exp_max[1], exp_max[2]})})
                          : J(nullptr)},
            {"bbox_overshoot_mm", bbox_overshoot_mm},
            {"lateral_edge_count", (int)lateral_edges.size()},
            {"vertex_correspondence", correspondence},
            {"crossed_edge_pairs", crossed_pairs},
            {"max_angular_twist_deg", max_twist_deg},
            {"post_check_passed", crossed_pairs == 0}};
        log("BLEND_POST_CHECK=%s\n", loft_geometry.dump().c_str());

        if (interpolation == "straight" && crossed_pairs > 0) {
            throw std::runtime_error(
                "LOFT_TWIST_DETECTED: Created straight Blend has " + std::to_string(crossed_pairs) +
                " crossed lateral edge pair(s) (max_angular_twist_deg=" +
                std::to_string(max_twist_deg) +
                ", bbox_overshoot_mm=" + std::to_string(bbox_overshoot_mm) +
                "), indicating scrambled vertex correspondence between sections");
        }

        ProName label;
        wcscpy_s(label, wide(op["label"]).c_str());
        CK(ProModelitemNameSet(&created, label));
        remember(op, created,
                 {{"sections", op["sections"]},
                  {"interpolation", interpolation},
                  {"construction", "native_blend_synchronous_selection"},
                  {"loft_geometry", loft_geometry}});
    } catch (...) {
        cancel_active_blend_dashboard();
        if (prepared) {
            try {
                resident_blend_task(module, "CreoMcpBlendRelease",
                                    (callback_dir / L"callback_request.json").wstring());
            } catch (...) {
                log("RESIDENT_BLEND_RELEASE_FAILED=1\n");
            }
        }
        throw;
    }
    resident_blend_task(module, "CreoMcpBlendRelease",
                        (callback_dir / L"callback_request.json").wstring());
    return J{{"loft_geometry", loft_geometry}};
}
