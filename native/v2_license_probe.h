#pragma once
// v2_license_probe.h - Lightweight Creo 12.4 license capability probe for Phase 1 gate & v2_probe_licenses.
// Zero dependency on legacy generic_internal globals; cleans up all temporary models and files.

#include "third_party/json.hpp"
#include <ProArray.h>
#include <ProBodyOpts.h>
#include <ProCollect.h>
#include <ProCore.h>
#include <ProDataShareFeat.h>
#include <ProDtmPln.h>
#include <ProElemId.h>
#include <ProElement.h>
#include <ProFeatType.h>
#include <ProFeature.h>
#include <ProFlexMirror.h>
#include <ProFlxmdlOpts.h>
#include <ProGeomitem.h>
#include <ProIntf3Dexport.h>
#include <ProIntfimport.h>
#include <ProMdl.h>
#include <ProModelitem.h>
#include <ProReference.h>
#include <ProSelection.h>
#include <ProSolid.h>
#include <ProSolidBody.h>
#include <ProSrfcollection.h>
#include <ProSurface.h>
#include <ProToolkit.h>
#include <ProUtil.h>
#include <ProValue.h>
#include <ProWindows.h>
#include <windows.h>

#include <chrono>
#include <filesystem>
#include <string>
#include <vector>

namespace creov2 {

namespace detail_lic {

inline std::string wide_to_utf8(const std::wstring &s) {
    if (s.empty())
        return {};
    int n = WideCharToMultiByte(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0,
                                nullptr, nullptr);
    std::string out(static_cast<size_t>(n), '\0');
    WideCharToMultiByte(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), out.data(), n, nullptr,
                        nullptr);
    return out;
}

inline std::wstring utf8_to_wide(const std::string &s) {
    if (s.empty())
        return {};
    int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0);
    std::wstring out(static_cast<size_t>(n), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), out.data(), n);
    return out;
}

inline std::string tk_err_name(ProError e) {
    switch (e) {
    case PRO_TK_NO_ERROR:
        return "PRO_TK_NO_ERROR";
    case PRO_TK_GENERAL_ERROR:
        return "PRO_TK_GENERAL_ERROR";
    case PRO_TK_BAD_INPUTS:
        return "PRO_TK_BAD_INPUTS";
    case PRO_TK_E_NOT_FOUND:
        return "PRO_TK_E_NOT_FOUND";
    case PRO_TK_E_FOUND:
        return "PRO_TK_E_FOUND";
    case PRO_TK_NOT_IMPLEMENTED:
        return "PRO_TK_NOT_IMPLEMENTED";
    case PRO_TK_BAD_CONTEXT:
        return "PRO_TK_BAD_CONTEXT";
    case PRO_TK_CANT_OPEN:
        return "PRO_TK_CANT_OPEN";
    case PRO_TK_E_IN_USE:
        return "PRO_TK_E_IN_USE";
    case PRO_TK_NO_LICENSE:
        return "PRO_TK_NO_LICENSE";
    case PRO_TK_UNSUPPORTED:
        return "PRO_TK_UNSUPPORTED";
    case PRO_TK_APP_NO_LICENSE:
        return "PRO_TK_APP_NO_LICENSE";
    case PRO_TK_INVALID_TYPE:
        return "PRO_TK_INVALID_TYPE";
    default:
        return "PRO_TK_ERR_" + std::to_string(static_cast<int>(e));
    }
}

inline nlohmann::json errlist_to_json(const ProErrorlist &errs) {
    nlohmann::json arr = nlohmann::json::array();
    for (int i = 0; i < errs.error_number && i < 16; ++i) {
        arr.push_back({{"elem_id", errs.error_list[i].err_item_id},
                       {"err_item_type", errs.error_list[i].err_item_type},
                       {"error", static_cast<int>(errs.error_list[i].error)},
                       {"error_name", tk_err_name(errs.error_list[i].error)}});
    }
    return arr;
}

inline ProElement add_elem(ProElement parent, ProElemId id) {
    ProElement child = nullptr;
    ProElementAlloc(id, &child);
    if (parent && child)
        ProElemtreeElementAdd(parent, nullptr, child);
    return child;
}

inline void set_int(ProElement parent, ProElemId id, int val) {
    ProElement e = add_elem(parent, id);
    if (e)
        ProElementIntegerSet(e, val);
}

inline void set_wstr(ProElement parent, ProElemId id, const wchar_t *val) {
    ProElement e = add_elem(parent, id);
    if (e)
        ProElementWstringSet(e, const_cast<wchar_t *>(val));
}

inline void set_ref(ProElement parent, ProElemId id, ProSelection sel) {
    ProElement e = add_elem(parent, id);
    if (!e || !sel)
        return;
    ProReference r = nullptr;
    if (ProSelectionToReference(sel, &r) == PRO_TK_NO_ERROR && r) {
        ProElementReferenceSet(e, r);
        ProReferenceFree(r);
    }
}

struct SurfCollector {
    std::vector<int> ids;
    int limit = 10000;
};

inline ProError visit_surf_id(ProSurface s, ProError status, ProAppData data) {
    if (status != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    auto *c = static_cast<SurfCollector *>(data);
    int id = -1;
    if (ProSurfaceIdGet(s, &id) == PRO_TK_NO_ERROR && id >= 0) {
        c->ids.push_back(id);
        if (static_cast<int>(c->ids.size()) >= c->limit)
            return PRO_TK_USER_ABORT;
    }
    return PRO_TK_NO_ERROR;
}

struct DatumPlaneFinder {
    int surface_id = -1;
    int feat_id = -1;
};

inline ProError visit_datum_geom(ProGeomitem *gi, ProError status, ProAppData data) {
    if (status != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    auto *out = static_cast<int *>(data);
    if (gi->type == PRO_SURFACE) {
        *out = gi->id;
        return PRO_TK_USER_ABORT;
    }
    return PRO_TK_NO_ERROR;
}

inline ProError visit_datum_feat(ProFeature *f, ProError status, ProAppData data) {
    if (status != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    auto *finder = static_cast<DatumPlaneFinder *>(data);
    ProFeattype ft = PRO_FEAT_FIRST_FEAT;
    ProFeatStatus fs = PRO_FEAT_INVALID;
    if (ProFeatureTypeGet(f, &ft) != PRO_TK_NO_ERROR ||
        ProFeatureStatusGet(f, &fs) != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    if (ft == PRO_FEAT_DATUM && fs == PRO_FEAT_ACTIVE) {
        int sid = -1;
        ProFeatureGeomitemVisit(f, PRO_SURFACE, visit_datum_geom, nullptr, &sid);
        if (sid >= 0) {
            finder->surface_id = sid;
            finder->feat_id = f->id;
            return PRO_TK_USER_ABORT;
        }
    }
    return PRO_TK_NO_ERROR;
}

inline ProError build_surf_collection(ProMdl owner, const std::vector<int> &surf_ids,
                                      ProElement target_elem) {
    ProCollection coll = nullptr;
    ProError err = ProSrfcollectionAlloc(&coll);
    if (err != PRO_TK_NO_ERROR)
        return err;
    for (int sid : surf_ids) {
        ProModelitem mi = {};
        if (ProModelitemInit(owner, sid, PRO_SURFACE, &mi) != PRO_TK_NO_ERROR)
            continue;
        ProSelection sel = nullptr;
        if (ProSelectionAlloc(nullptr, &mi, &sel) != PRO_TK_NO_ERROR)
            continue;
        ProReference ref = nullptr;
        if (ProSelectionToReference(sel, &ref) == PRO_TK_NO_ERROR && ref) {
            ProSrfcollref cr = nullptr;
            if (ProSrfcollrefAlloc(PRO_SURFCOLL_REF_SINGLE, ref, &cr) == PRO_TK_NO_ERROR) {
                ProSrfcollinstr instr = nullptr;
                if (ProSrfcollinstrAlloc(PRO_SURFCOLL_SINGLE_SURF, PRO_B_TRUE, &instr) ==
                    PRO_TK_NO_ERROR) {
                    ProSrfcollinstrReferenceAdd(instr, cr);
                    ProSrfcollectionInstructionAdd(coll, instr);
                }
            }
        }
        ProSelectionFree(&sel);
    }
    err = ProElementCollectionSet(target_elem, coll);
    ProCollectionFree(&coll);
    return err;
}

inline void safe_erase_name(const wchar_t *name, ProMdlType type) {
    ProMdlName mn = {};
    wcscpy_s(mn, name);
    ProMdl m = nullptr;
    if (ProMdlnameInit(mn, static_cast<ProMdlfileType>(type == PRO_MDL_PART ? PRO_MDLFILE_PART
                                                                            : PRO_MDLFILE_ASSEMBLY),
                       &m) == PRO_TK_NO_ERROR &&
        m) {
        ProMdlEraseNotDisplayed();
        ProMdlErase(m);
    }
}

inline std::filesystem::path find_exported_file(const std::filesystem::path &base_no_ext,
                                                const std::vector<std::wstring> &exts) {
    namespace fs = std::filesystem;
    const fs::path parent = base_no_ext.parent_path();
    const std::wstring stem = base_no_ext.filename().wstring();
    for (const auto &ext : exts) {
        fs::path direct = parent / (stem + ext);
        if (fs::is_regular_file(direct))
            return direct;
    }
    if (fs::is_directory(parent)) {
        for (const auto &entry : fs::directory_iterator(parent)) {
            if (!entry.is_regular_file())
                continue;
            std::wstring fn = entry.path().filename().wstring();
            std::wstring fn_low = fn;
            std::wstring stem_low = stem;
            for (auto &ch : fn_low)
                ch = towlower(ch);
            for (auto &ch : stem_low)
                ch = towlower(ch);
            if (fn_low.rfind(stem_low, 0) == 0) {
                for (const auto &ext : exts) {
                    if (fn_low.find(ext) != std::wstring::npos)
                        return entry.path();
                }
            }
        }
    }
    return {};
}

inline int count_solid_bodies(ProMdl mdl) {
    if (!mdl)
        return 0;
    ProSolidBody *bodies = nullptr;
    if (ProSolidBodiesCollect(static_cast<ProSolid>(mdl), &bodies) != PRO_TK_NO_ERROR || !bodies)
        return 0;
    int n = 0;
    ProArraySizeGet(reinterpret_cast<ProArray>(bodies), &n);
    ProArrayFree(reinterpret_cast<ProArray *>(&bodies));
    return n;
}

} // namespace detail_lic

// Run live Creo 12.4 license capability probe on an already-connected Pro/TOOLKIT session.
// sample_part_path: optional path to a solid part used as read-only template source (copied in memory).
// template_part_path: optional path to mmns_part_solid_abs.prt for AAX empty target.
inline nlohmann::json v2_run_license_probe(
    const std::wstring &sample_part_path = L"",
    const std::wstring &template_part_path = L"") {
    namespace fs = std::filesystem;
    using namespace detail_lic;

    const auto t0 = std::chrono::steady_clock::now();
    nlohmann::json out = nlohmann::json::object();

    // 1. Session & GUI info
    int win_id = -1;
    ProError win_err = ProWindowCurrentGet(&win_id);
    int rel_num = 0;
    ProEngineerReleaseNumericversionGet(&rel_num);
    ProConnectionId conn_id = {};
    ProEngineerConnectIdGet(conn_id);
    out["session"] = {
        {"connect_id", std::string(conn_id)},
        {"creo_release_numeric", rel_num},
        {"gui_window_id", win_id},
        {"gui_available", win_err == PRO_TK_NO_ERROR && win_id >= 0},
        {"pro_tk_no_license_code", static_cast<int>(PRO_TK_NO_LICENSE)},
    };

    // Determine sample part & empty template paths
    std::wstring src_path = sample_part_path;
    if (src_path.empty()) {
        const wchar_t *candidates[] = {
            L"C:\cad_samples\sample.prt.1",
            L"C:\cad_samples\sample.prt.1",
            L"C:\cad_samples\sample.prt.1",
        };
        for (const wchar_t *cand : candidates) {
            if (fs::is_regular_file(cand)) {
                src_path = cand;
                break;
            }
        }
    }
    std::wstring tmpl_path = template_part_path;
    if (tmpl_path.empty()) {
        tmpl_path = resolve_creo_template_path(
            {L"mmns_part_solid_abs.prt", L"mmns_part_solid.prt"});
    }

    // Prepare temporary directory under %TEMP%
    wchar_t tmp_root_buf[MAX_PATH] = {};
    GetTempPathW(MAX_PATH, tmp_root_buf);
    fs::path tmp_dir =
        fs::path(tmp_root_buf) / (L"creo_v2_lic_probe_" + std::to_wstring(GetCurrentProcessId()) +
                                  L"_" + std::to_wstring(GetTickCount64()));
    std::error_code ec;
    fs::create_directories(tmp_dir, ec);

    // Track models loaded strictly by this probe for safe cleanup
    std::vector<ProMdl> erase_on_exit;
    auto cleanup = [&]() {
        for (auto it = erase_on_exit.rbegin(); it != erase_on_exit.rend(); ++it) {
            if (*it)
                ProMdlErase(*it);
        }
        erase_on_exit.clear();
        std::error_code rm_ec;
        fs::remove_all(tmp_dir, rm_ec);
    };

    ProMdl src_orig = nullptr;
    bool src_orig_was_loaded = false;
    ProMdl src_copy = nullptr;

    // Clean any leftover probe names
    safe_erase_name(L"_v2_lic_src", PRO_MDL_PART);
    safe_erase_name(L"_v2_lic_fmx", PRO_MDL_PART);
    safe_erase_name(L"_v2_lic_fmx_mv", PRO_MDL_PART);
    safe_erase_name(L"_v2_lic_aax_dst", PRO_MDL_PART);
    safe_erase_name(L"_v2_lic_xt_imp", PRO_MDL_PART);
    safe_erase_name(L"_v2_lic_stp_imp", PRO_MDL_PART);

    if (!src_path.empty() && fs::is_regular_file(src_path)) {
        // Check if model with same stem is already in session
        std::wstring fname = fs::path(src_path).filename().wstring();
        size_t dot_prt = fname.find(L".prt");
        std::wstring stem = (dot_prt != std::wstring::npos) ? fname.substr(0, dot_prt) : fname;
        ProMdlName stem_name = {};
        if (stem.size() < PRO_MDLNAME_SIZE) {
            wcscpy_s(stem_name, stem.c_str());
            ProMdl existing = nullptr;
            if (ProMdlnameInit(stem_name, PRO_MDLFILE_PART, &existing) == PRO_TK_NO_ERROR &&
                existing) {
                src_orig = existing;
                src_orig_was_loaded = true;
            }
        }
        if (!src_orig) {
            ProPath p = {};
            wcscpy_s(p, src_path.c_str());
            ProError lerr = ProMdlFiletypeLoad(p, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &src_orig);
            if (lerr == PRO_TK_NO_ERROR && src_orig) {
                erase_on_exit.push_back(src_orig);
            } else {
                out["probe_setup_error"] = {
                    {"step", "load_sample"},
                    {"path", wide_to_utf8(src_path)},
                    {"code", static_cast<int>(lerr)},
                    {"code_name", tk_err_name(lerr)},
                };
            }
        }
    }

    if (src_orig) {
        ProMdlName copy_name = L"_v2_lic_src";
        ProError cerr = ProMdlnameCopy(src_orig, copy_name, &src_copy);
        if (cerr == PRO_TK_NO_ERROR && src_copy) {
            erase_on_exit.push_back(src_copy);
        } else {
            src_copy = src_orig;
        }
    }

    out["sample_source"] = {
        {"path", wide_to_utf8(src_path)},
        {"loaded", src_copy != nullptr},
        {"was_already_in_session", src_orig_was_loaded},
        {"solid_bodies", count_solid_bodies(src_copy)},
    };

    if (!src_copy) {
        cleanup();
        out["ok"] = false;
        out["error"] = "No solid sample part available for license probing.";
        return out;
    }

    // Helper: collect surfaces from active body & find a datum plane on a part
    auto collect_body_surfs = [](ProMdl part, std::vector<int> &out_surfs) {
        out_surfs.clear();
        ProSolidBody *bodies = nullptr;
        if (ProSolidBodiesCollect(static_cast<ProSolid>(part), &bodies) == PRO_TK_NO_ERROR &&
            bodies) {
            int n = 0;
            ProArraySizeGet(reinterpret_cast<ProArray>(bodies), &n);
            for (int i = 0; i < n; ++i) {
                SurfCollector sc;
                ProSolidBodySurfaceVisit(&bodies[i], visit_surf_id, &sc);
                if (!sc.ids.empty()) {
                    out_surfs = std::move(sc.ids);
                    break;
                }
            }
            ProArrayFree(reinterpret_cast<ProArray *>(&bodies));
        }
    };

    // =========================================================================
    // Probe 1: FMX (ProFlexMirror & ProFlexMove fallback check)
    // =========================================================================
    {
        nlohmann::json fmx_res = nlohmann::json::object();
        ProMdl fmx_part = nullptr;
        ProMdlName fmx_name = L"_v2_lic_fmx";
        ProError cerr = ProMdlnameCopy(src_copy, fmx_name, &fmx_part);
        if (cerr == PRO_TK_NO_ERROR && fmx_part) {
            erase_on_exit.push_back(fmx_part);
            std::vector<int> surfs;
            collect_body_surfs(fmx_part, surfs);
            DatumPlaneFinder dpf;
            ProSolidFeatVisit(static_cast<ProSolid>(fmx_part), visit_datum_feat, nullptr, &dpf);

            fmx_res["input_surface_count"] = surfs.size();
            fmx_res["mirror_datum_surface_id"] = dpf.surface_id;

            if (!surfs.empty() && dpf.surface_id >= 0) {
                ProElement root = nullptr;
                ProElementAlloc(PRO_E_FEATURE_TREE, &root);
                set_int(root, PRO_E_FEATURE_TYPE, PRO_FEAT_GROUP_HEAD);
                set_wstr(root, PRO_E_STD_FEATURE_NAME, L"V2_LIC_FMX_MIR");

                ProElement refs = add_elem(root, PRO_E_MGF_REFS);
                ProElement scoll = add_elem(refs, PRO_E_STD_SURF_COLLECTION_APPL);
                build_surf_collection(fmx_part, surfs, scoll);

                ProModelitem dtm_mi = {};
                ProModelitemInit(fmx_part, dpf.surface_id, PRO_SURFACE, &dtm_mi);
                ProSelection dtm_sel = nullptr;
                ProSelectionAlloc(nullptr, &dtm_mi, &dtm_sel);
                set_ref(refs, PRO_E_MGF_MIRROR_PLANE, dtm_sel);
                if (dtm_sel)
                    ProSelectionFree(&dtm_sel);

                ProElement opts = add_elem(root, PRO_E_FLEX_OPTS_CMPND);
                set_int(opts, PRO_E_FLEX_ATTACH_GEOM, PRO_FLEXMODEL_OPT_NO);
                set_int(opts, PRO_E_FLEX_TRF_SEL_ATT_GEOM, PRO_FLEXMODEL_OPT_NO);
                set_int(opts, PRO_E_FLEX_CR_RND_GEOM, PRO_FLEXMODEL_OPT_NO);
                set_int(opts, PRO_E_FLEX_KEEP_ORIG_GEOM, PRO_FLEXMODEL_OPT_YES);
                set_int(opts, PRO_E_FLEX_PROPAGATE_TANGENCY, PRO_FLEXMODEL_OPT_NO);
                set_int(opts, PRO_E_FLEX_DFLT_CONDITIONS, PRO_FLEXMODEL_OPT_YES);
                set_int(opts, PRO_E_FLEX_MAINTAIN_TOPO, PRO_FLEXMODEL_OPT_YES);

                ProModelitem mdl_item = {};
                ProMdlToModelitem(fmx_part, &mdl_item);
                ProSelection mdl_sel = nullptr;
                ProSelectionAlloc(nullptr, &mdl_item, &mdl_sel);

                ProFeatureCreateOptions *create_opts = nullptr;
                ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1,
                              reinterpret_cast<ProArray *>(&create_opts));
                create_opts[0] = PRO_FEAT_CR_NO_OPTS;

                ProFeature feat = {};
                ProErrorlist errlist = {};
                ProError fmx_err =
                    ProFeatureWithoptionsCreate(mdl_sel, root, create_opts, PRO_REGEN_NO_FLAGS,
                                                &feat, &errlist);
                ProArrayFree(reinterpret_cast<ProArray *>(&create_opts));
                ProSelectionFree(&mdl_sel);
                ProElementFree(&root);

                fmx_res["pro_flex_mirror_code"] = static_cast<int>(fmx_err);
                fmx_res["pro_flex_mirror_code_name"] = tk_err_name(fmx_err);
                fmx_res["pro_flex_mirror_feat_id"] =
                    (fmx_err == PRO_TK_NO_ERROR) ? feat.id : -1;
                fmx_res["pro_flex_mirror_errors"] = errlist_to_json(errlist);
                bool no_lic = (fmx_err == PRO_TK_NO_LICENSE || fmx_err == PRO_TK_APP_NO_LICENSE);
                for (int i = 0; i < errlist.error_number; ++i) {
                    if (errlist.error_list[i].error == PRO_TK_NO_LICENSE ||
                        errlist.error_list[i].error == PRO_TK_APP_NO_LICENSE)
                        no_lic = true;
                }
                fmx_res["no_license"] = no_lic;
                fmx_res["available"] = (fmx_err == PRO_TK_NO_ERROR);
            } else {
                fmx_res["error"] = "sample_missing_surfaces_or_datum_plane";
            }
        } else {
            fmx_res["error"] = "copy_failed_" + tk_err_name(cerr);
        }
        out["fmx_flex_mirror"] = fmx_res;
    }

    // =========================================================================
    // Probe 2: Parasolid Export & Import (PRO_INTF_EXPORT/IMPORT_PARASOLID)
    // =========================================================================
    {
        nlohmann::json ps_res = nlohmann::json::object();
        fs::path xt_base = tmp_dir / L"v2_lic_probe_xt";
        ProPath xt_out_path = {};
        wcscpy_s(xt_out_path, xt_base.wstring().c_str());

        ProError exp_err = ProIntf3DFileWriteWithDefaultProfile(
            static_cast<ProSolid>(src_copy), PRO_INTF_EXPORT_PARASOLID, xt_out_path);
        fs::path actual_xt = find_exported_file(xt_base, {L".x_t", L".xmt_txt", L".x_b"});
        ps_res["export_code"] = static_cast<int>(exp_err);
        ps_res["export_code_name"] = tk_err_name(exp_err);
        ps_res["export_no_license"] =
            (exp_err == PRO_TK_NO_LICENSE || exp_err == PRO_TK_APP_NO_LICENSE);
        ps_res["export_file_found"] = !actual_xt.empty();
        if (!actual_xt.empty()) {
            std::error_code sz_ec;
            ps_res["export_file_bytes"] =
                static_cast<long long>(fs::file_size(actual_xt, sz_ec));
            ProPath imp_path = {};
            wcscpy_s(imp_path, actual_xt.wstring().c_str());
            ProMdlName imp_name = L"_v2_lic_xt_imp";
            ProMdl imp_mdl = nullptr;
            ProError imp_err = ProIntfimportModelWithOptionsMdlnameCreate(
                imp_path, nullptr, PRO_INTF_IMPORT_PARASOLID, PRO_MDL_PART, PRO_IMPORTREP_MASTER,
                imp_name, nullptr, nullptr, &imp_mdl);
            ps_res["import_code"] = static_cast<int>(imp_err);
            ps_res["import_code_name"] = tk_err_name(imp_err);
            ps_res["import_no_license"] =
                (imp_err == PRO_TK_NO_LICENSE || imp_err == PRO_TK_APP_NO_LICENSE);
            ps_res["import_solid_bodies"] = count_solid_bodies(imp_mdl);
            if (imp_mdl)
                erase_on_exit.push_back(imp_mdl);
        } else {
            ps_res["import_code"] = nullptr;
            ps_res["import_skipped_reason"] = "export_did_not_produce_file";
        }
        ps_res["available"] = (exp_err == PRO_TK_NO_ERROR && !actual_xt.empty() &&
                               ps_res.contains("import_code") &&
                               ps_res["import_code"].is_number_integer() &&
                               ps_res["import_code"].get<int>() == 0);
        out["parasolid"] = ps_res;
    }

    // =========================================================================
    // Probe 3: STEP Export & Import (control baseline)
    // =========================================================================
    {
        nlohmann::json stp_res = nlohmann::json::object();
        fs::path stp_base = tmp_dir / L"v2_lic_probe_stp";
        ProPath stp_out_path = {};
        wcscpy_s(stp_out_path, stp_base.wstring().c_str());

        ProError exp_err = ProIntf3DFileWriteWithDefaultProfile(
            static_cast<ProSolid>(src_copy), PRO_INTF_EXPORT_STEP, stp_out_path);
        fs::path actual_stp = find_exported_file(stp_base, {L".stp", L".step"});
        stp_res["export_code"] = static_cast<int>(exp_err);
        stp_res["export_code_name"] = tk_err_name(exp_err);
        stp_res["export_file_found"] = !actual_stp.empty();
        if (!actual_stp.empty()) {
            std::error_code sz_ec;
            stp_res["export_file_bytes"] =
                static_cast<long long>(fs::file_size(actual_stp, sz_ec));
            ProPath imp_path = {};
            wcscpy_s(imp_path, actual_stp.wstring().c_str());
            ProMdlName imp_name = L"_v2_lic_stp_imp";
            ProMdl imp_mdl = nullptr;
            ProError imp_err = ProIntfimportModelWithOptionsMdlnameCreate(
                imp_path, nullptr, PRO_INTF_IMPORT_STEP, PRO_MDL_PART, PRO_IMPORTREP_MASTER,
                imp_name, nullptr, nullptr, &imp_mdl);
            stp_res["import_code"] = static_cast<int>(imp_err);
            stp_res["import_code_name"] = tk_err_name(imp_err);
            stp_res["import_solid_bodies"] = count_solid_bodies(imp_mdl);
            if (imp_mdl)
                erase_on_exit.push_back(imp_mdl);
        }
        stp_res["available"] = (exp_err == PRO_TK_NO_ERROR && !actual_stp.empty() &&
                                stp_res.contains("import_code") &&
                                stp_res["import_code"].is_number_integer() &&
                                stp_res["import_code"].get<int>() == 0);
        out["step_baseline"] = stp_res;
    }

    // =========================================================================
    // Probe 4: AAX External Copy Geometry (PRO_FEAT_GEOM_COPY)
    // =========================================================================
    {
        nlohmann::json aax_res = nlohmann::json::object();
        ProMdl tmpl_mdl = nullptr;
        ProMdl dst_mdl = nullptr;
        if (!tmpl_path.empty() && fs::is_regular_file(tmpl_path)) {
            ProMdlName tmpl_name = L"mmns_part_solid_abs";
            bool tmpl_already =
                (ProMdlnameInit(tmpl_name, PRO_MDLFILE_PART, &tmpl_mdl) == PRO_TK_NO_ERROR &&
                 tmpl_mdl);
            if (!tmpl_already) {
                ProPath tp = {};
                wcscpy_s(tp, tmpl_path.c_str());
                if (ProMdlFiletypeLoad(tp, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &tmpl_mdl) ==
                        PRO_TK_NO_ERROR &&
                    tmpl_mdl) {
                    erase_on_exit.push_back(tmpl_mdl);
                }
            }
            if (tmpl_mdl) {
                ProMdlName dst_name = L"_v2_lic_aax_dst";
                if (ProMdlnameCopy(tmpl_mdl, dst_name, &dst_mdl) == PRO_TK_NO_ERROR && dst_mdl) {
                    erase_on_exit.push_back(dst_mdl);
                }
            }
        }
        if (dst_mdl) {
            std::vector<int> src_surfs;
            collect_body_surfs(src_copy, src_surfs);
            aax_res["source_surface_count"] = src_surfs.size();

            ProElement root = nullptr;
            ProElementAlloc(PRO_E_FEATURE_TREE, &root);
            set_int(root, PRO_E_FEATURE_TYPE, PRO_FEAT_GEOM_COPY);
            set_wstr(root, PRO_E_STD_FEATURE_NAME, L"V2_LIC_AAX_CG");
            set_int(root, PRO_E_CG_FEAT_SUB_TYPE, PRO_CG_COPY_GEOM);
            set_int(root, PRO_E_CG_REFS_TYPE, PRO_CG_COLL_REFS);

            ProElement loc = add_elem(root, PRO_E_CG_LOCATION);
            set_int(loc, PRO_E_DSF_EXT_LOCAL_TYPE, PRO_DSF_PLACE_EXTERNAL);
            ProModelitem src_mi = {};
            ProMdlToModelitem(src_copy, &src_mi);
            ProSelection src_mdl_sel = nullptr;
            ProSelectionAlloc(nullptr, &src_mi, &src_mdl_sel);
            set_ref(loc, PRO_E_DSF_SEL_REF_MDL, src_mdl_sel);
            if (src_mdl_sel)
                ProSelectionFree(&src_mdl_sel);

            ProElement plc = add_elem(loc, PRO_E_CG_PLACEMENT);
            set_int(plc, PRO_E_CG_PLACE_TYPE, PRO_CG_PLC_DEFAULT);

            ProElement pg_or_refs = add_elem(root, PRO_E_CG_PG_OR_REFS);
            ProElement refs_coll = add_elem(pg_or_refs, PRO_E_CG_REFS_COLL);
            ProElement scoll = add_elem(refs_coll, PRO_E_STD_SURF_COLLECTION_APPL);
            // Use up to first 3 surfaces for quick external copy geometry license test
            std::vector<int> subset(src_surfs.begin(),
                                    src_surfs.begin() + std::min<size_t>(src_surfs.size(), 3));
            build_surf_collection(src_copy, subset, scoll);

            set_int(root, PRO_E_DSF_DEPENDENCY, PRO_DSF_UPDATE_AUTOMATICALLY);

            ProModelitem dst_mi = {};
            ProMdlToModelitem(dst_mdl, &dst_mi);
            ProSelection dst_sel = nullptr;
            ProSelectionAlloc(nullptr, &dst_mi, &dst_sel);

            ProFeatureCreateOptions *create_opts = nullptr;
            ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1,
                          reinterpret_cast<ProArray *>(&create_opts));
            create_opts[0] = PRO_FEAT_CR_NO_OPTS;

            ProFeature feat = {};
            ProErrorlist errlist = {};
            ProError aax_err = ProFeatureWithoptionsCreate(
                dst_sel, root, create_opts, PRO_REGEN_NO_FLAGS, &feat, &errlist);
            ProArrayFree(reinterpret_cast<ProArray *>(&create_opts));
            ProSelectionFree(&dst_sel);
            ProElementFree(&root);

            aax_res["geom_copy_code"] = static_cast<int>(aax_err);
            aax_res["geom_copy_code_name"] = tk_err_name(aax_err);
            aax_res["geom_copy_feat_id"] = (aax_err == PRO_TK_NO_ERROR) ? feat.id : -1;
            aax_res["geom_copy_errors"] = errlist_to_json(errlist);
            bool no_lic = (aax_err == PRO_TK_NO_LICENSE || aax_err == PRO_TK_APP_NO_LICENSE);
            for (int i = 0; i < errlist.error_number; ++i) {
                if (errlist.error_list[i].error == PRO_TK_NO_LICENSE ||
                    errlist.error_list[i].error == PRO_TK_APP_NO_LICENSE)
                    no_lic = true;
            }
            aax_res["no_license"] = no_lic;
            aax_res["available"] = (aax_err == PRO_TK_NO_ERROR);
        } else {
            aax_res["error"] = "failed_to_create_empty_target_part";
        }
        out["aax_geom_copy"] = aax_res;
    }

    cleanup();
    const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - t0)
                                .count();
    out["ok"] = true;
    out["elapsed_ms"] = elapsed_ms;
    return out;
}

} // namespace creov2
