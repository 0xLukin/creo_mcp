// v2_export.cpp - v2_export (STEP AP214/Parasolid/STL/3MF/DXF + part/assembly roundtrip verify),
// v2_factory_archive (01_Creo_Native purge+accuracy+naming / 02_Mold_CAD_Universal / 03_SLA_STL / BOM),
// v2_probe_licenses, v2_setup_callback, and v2_dispatch_request.
#include "pch.h"
#include "v2_context.h"
#include "v2_phase3_api.h"
#include "v2_license_probe.h"
#include "generic_internal.h"
#include "panel_protocol.h"
#include "callback_runtime.h"
#include <ProAsmcomp.h>
#include <ProIntf3Dexport.h>
#include <ProIntfimport.h>
#include <ProQuilt.h>
#include <ProSkeleton.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <vector>

namespace creov2 {

namespace {

namespace fs = std::filesystem;

std::string to_lower_ascii(std::string s) {
    for (char &c : s)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

std::string to_upper_ascii(std::string s) {
    for (char &c : s)
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

double round4(double v) {
    if (!std::isfinite(v))
        return 0.0;
    return std::round(v * 10000.0) / 10000.0;
}

std::string get_mdl_name_utf8(ProMdl mdl) {
    ProMdlName mn = {};
    if (mdl && ProMdlMdlnameGet(mdl, mn) == PRO_TK_NO_ERROR)
        return utf8(mn);
    return "";
}

ProMdlType get_mdl_type(ProMdl mdl) {
    ProMdlType mt = PRO_MDL_PART;
    if (mdl)
        ProMdlTypeGet(mdl, &mt);
    return mt;
}

std::string mdl_type_str(ProMdlType mt) {
    if (mt == PRO_MDL_ASSEMBLY)
        return "assembly";
    if (mt == PRO_MDL_DRAWING)
        return "drawing";
    return "part";
}

std::string mdl_ext_str(ProMdlType mt) {
    if (mt == PRO_MDL_ASSEMBLY)
        return "asm";
    if (mt == PRO_MDL_DRAWING)
        return "drw";
    return "prt";
}

bool is_compliant_model_name(const std::string &name, std::string &reason_out) {
    if (name.empty()) {
        reason_out = "empty_model_name";
        return false;
    }
    if (name.size() > 31) {
        reason_out = "exceeds_31_chars";
        return false;
    }
    for (unsigned char c : name) {
        if (c >= 0x80) {
            reason_out = "contains_non_ascii_or_chinese";
            return false;
        }
        if (c == ' ' || c == '\t') {
            reason_out = "contains_whitespace";
            return false;
        }
        bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
                  c == '_' || c == '-';
        if (!ok) {
            reason_out = std::string("contains_illegal_char_") + static_cast<char>(c);
            return false;
        }
    }
    reason_out.clear();
    return true;
}

// Resolve/load target model with optional work_dir and fallback_dir support for relative paths.
ProError resolve_target_with_workdir(DaemonSessionState &session, const std::string &target,
                                     const std::string &work_dir, const std::string &fallback_dir,
                                     ProMdl &out_mdl, bool &out_loaded_by_daemon,
                                     std::string &out_errmsg) {
    ProError err = session.resolve_or_load_model(target, out_mdl, out_loaded_by_daemon, out_errmsg);
    if (err == PRO_TK_NO_ERROR && out_mdl)
        return PRO_TK_NO_ERROR;

    std::vector<fs::path> search_dirs;
    if (!work_dir.empty())
        search_dirs.emplace_back(wide(work_dir));
    if (!fallback_dir.empty())
        search_dirs.emplace_back(wide(fallback_dir));

    std::wstring raw_w = wide(target);
    fs::path raw_p(raw_w);
    if (raw_p.is_absolute())
        return err;

    for (const auto &sdir : search_dirs) {
        std::wstring cand = DaemonSessionState::resolve_disk_file((sdir / raw_w).wstring());
        if (cand.empty() && !raw_p.has_extension()) {
            cand = DaemonSessionState::resolve_disk_file((sdir / (raw_w + L".asm")).wstring());
            if (cand.empty())
                cand = DaemonSessionState::resolve_disk_file((sdir / (raw_w + L".prt")).wstring());
        }
        if (!cand.empty()) {
            ScopedWorkDir wd(fs::path(cand).parent_path().wstring());
            return session.resolve_or_load_model(utf8(cand), out_mdl, out_loaded_by_daemon,
                                                 out_errmsg);
        }
    }
    return err;
}

// RAII guard to ensure STEP exports use AP214 ISO (with colors + single-file assembly hierarchy).
struct ScopedStepAp214Guard {
    bool has_fmt = false;
    bool has_asm_mode = false;
    std::wstring prev_fmt;
    std::wstring prev_asm_mode;

    ScopedStepAp214Guard() {
        ProName k1 = L"STEP_EXPORT_FORMAT";
        ProPath v1 = {};
        if (ProConfigoptionGet(k1, v1) == PRO_TK_NO_ERROR) {
            prev_fmt = v1;
            has_fmt = true;
        }
        ProPath ap214 = L"ap214_is";
        ProConfigoptSet(k1, ap214);

        ProName k2 = L"STEP_EXPORT_AP214_ASM_DEF_MODE";
        ProPath v2 = {};
        if (ProConfigoptionGet(k2, v2) == PRO_TK_NO_ERROR) {
            prev_asm_mode = v2;
            has_asm_mode = true;
        }
        ProPath single_f = L"single_file";
        ProConfigoptSet(k2, single_f);
    }

    ~ScopedStepAp214Guard() {
        if (has_fmt && !prev_fmt.empty()) {
            ProName k1 = L"STEP_EXPORT_FORMAT";
            ProPath v1 = {};
            wcscpy_s(v1, PRO_PATH_SIZE, prev_fmt.c_str());
            ProConfigoptSet(k1, v1);
        }
        if (has_asm_mode && !prev_asm_mode.empty()) {
            ProName k2 = L"STEP_EXPORT_AP214_ASM_DEF_MODE";
            ProPath v2 = {};
            wcscpy_s(v2, PRO_PATH_SIZE, prev_asm_mode.c_str());
            ProConfigoptSet(k2, v2);
        }
    }
};

// Snapshot all models currently loaded in Creo session.
std::set<ProMdl> snapshot_session_mdls() {
    std::set<ProMdl> out;
    const ProMdlType types[3] = {PRO_MDL_ASSEMBLY, PRO_MDL_PART, PRO_MDL_DRAWING};
    for (ProMdlType t : types) {
        ProMdl *arr = nullptr;
        int count = 0;
        if (ProSessionMdlList(t, &arr, &count) == PRO_TK_NO_ERROR && arr) {
            for (int i = 0; i < count; ++i) {
                if (arr[i])
                    out.insert(arr[i]);
            }
            ProArrayFree(reinterpret_cast<ProArray *>(&arr));
        }
    }
    return out;
}

// Erase ONLY models newly introduced into session after `before` snapshot (zero residue, never touches user models).
void erase_newly_imported_mdls(const std::set<ProMdl> &before, ProMdl primary_imp) {
    bool primary_was_part = (primary_imp && get_mdl_type(primary_imp) == PRO_MDL_PART);
    if (primary_imp && before.find(primary_imp) == before.end()) {
        if (ProMdlErase(primary_imp) == PRO_TK_NO_ERROR && primary_was_part)
            return; // Fast-path for single-part roundtrip: 0 extra ProSessionMdlList RPCs!
    }

    // Multi-pass: erase assemblies top-down first (multiple passes for nested sub-assemblies), then parts.
    for (int pass = 0; pass < 4; ++pass) {
        std::set<ProMdl> cur = snapshot_session_mdls();
        int erased_any = 0;
        for (ProMdl m : cur) {
            if (before.find(m) != before.end())
                continue;
            if (get_mdl_type(m) == PRO_MDL_ASSEMBLY) {
                if (ProMdlErase(m) == PRO_TK_NO_ERROR)
                    erased_any++;
            }
        }
        if (erased_any == 0)
            break;
    }
    // Erase newly created parts / drawings.
    std::set<ProMdl> cur = snapshot_session_mdls();
    for (ProMdl m : cur) {
        if (before.find(m) != before.end())
            continue;
        ProMdlErase(m);
    }
}

// Count genuinely open (non-closed, non-backup) quilts on a single part.
int count_part_open_quilts(ProMdl part_mdl) {
    int open_quilts = 0;
    if (!part_mdl || get_mdl_type(part_mdl) != PRO_MDL_PART)
        return 0;
    auto qcb = [](ProQuilt q, ProError st, ProAppData d) -> ProError {
        if (st != PRO_TK_NO_ERROR || !q)
            return PRO_TK_NO_ERROR;
        ProBoolean is_backup = PRO_B_FALSE;
        if (ProQuiltIsBackupgeometry(q, &is_backup) == PRO_TK_NO_ERROR && is_backup == PRO_B_TRUE)
            return PRO_TK_NO_ERROR;
        double qvol = 0.0;
        if (ProQuiltVolumeEval(q, &qvol) != PRO_TK_NO_ERROR)
            (*static_cast<int *>(d))++;
        return PRO_TK_NO_ERROR;
    };
    ProSolidQuiltVisit(static_cast<ProSolid>(part_mdl), qcb, nullptr, &open_quilts);
    return open_quilts;
}

// Detect Creo AAX skeleton models or empty reference skeleton parts (0 solid bodies & 0 open quilts).
// Regular parts carrying solid volume are never misclassified even if their name contains "SKEL".
bool is_reference_skeleton_part(ProMdl mdl,
                                const std::set<std::string> *known_skel_upper = nullptr) {
    if (!mdl || get_mdl_type(mdl) != PRO_MDL_PART)
        return false;
    ProBoolean is_skel = PRO_B_FALSE;
    if (ProMdlIsSkeleton(mdl, &is_skel) == PRO_TK_NO_ERROR && is_skel == PRO_B_TRUE)
        return true;

    const std::string name_up = to_upper_ascii(get_mdl_name_utf8(mdl));
    bool name_matches = false;
    if (known_skel_upper && !known_skel_upper->empty()) {
        if (known_skel_upper->find(name_up) != known_skel_upper->end()) {
            name_matches = true;
        } else {
            // STEP/Parasolid re-import may suffix duplicate component names (e.g. SKEL_1).
            for (const auto &sk : *known_skel_upper) {
                if (!sk.empty() && name_up.size() > sk.size() &&
                    name_up.compare(0, sk.size(), sk) == 0 && name_up[sk.size()] == '_') {
                    name_matches = true;
                    break;
                }
            }
        }
    }
    if (!name_matches && name_up.find("SKEL") != std::string::npos)
        name_matches = true;
    if (!name_matches)
        return false;

    FastSummaryResult s = compute_fast_summary(mdl, nullptr, false, false);
    if (s.active_bodies > 0 || s.volume_mm3 > 1e-6)
        return false;
    return count_part_open_quilts(mdl) == 0;
}

// Recursive inspection of part or assembly tree for volume & closed-solid / open-quilt verification.
struct TreeVerifyStats {
    double total_volume_mm3 = 0.0;
    int total_active_bodies = 0;
    int open_quilts = 0;
    int leaf_parts_checked = 0;
    bool all_closed = true;
    std::set<ProMdl> visited_parts_for_quilt;
    std::set<std::string> skipped_skeletons_upper;
};

void inspect_solid_tree_for_verify(ProMdl mdl, TreeVerifyStats &stats, int depth = 0,
                                   const std::set<std::string> *known_skel_upper = nullptr) {
    if (!mdl || depth > PRO_MAX_ASSEM_LEVEL)
        return;
    ProMdlType mt = get_mdl_type(mdl);
    if (mt == PRO_MDL_PART) {
        if (is_reference_skeleton_part(mdl, known_skel_upper)) {
            std::string up = to_upper_ascii(get_mdl_name_utf8(mdl));
            if (!up.empty())
                stats.skipped_skeletons_upper.insert(std::move(up));
            return;
        }
        FastSummaryResult s = compute_fast_summary(mdl, nullptr, false, false);
        stats.leaf_parts_checked++;
        stats.total_volume_mm3 += s.volume_mm3;
        stats.total_active_bodies += s.active_bodies;
        if (s.active_bodies <= 0)
            stats.all_closed = false;
        if (stats.visited_parts_for_quilt.insert(mdl).second)
            stats.open_quilts += count_part_open_quilts(mdl);
        return;
    }
    if (mt == PRO_MDL_ASSEMBLY) {
        struct VisitData {
            TreeVerifyStats *stats;
            int depth;
            const std::set<std::string> *known_skel_upper;
        } vd{&stats, depth, known_skel_upper};
        auto cb = [](ProFeature *f, ProError st, ProAppData d) -> ProError {
            if (st != PRO_TK_NO_ERROR || !f)
                return PRO_TK_NO_ERROR;
            ProFeattype ft = PRO_FEAT_FIRST_FEAT;
            ProFeatStatus fs = PRO_FEAT_INVALID;
            if (ProFeatureTypeGet(f, &ft) != PRO_TK_NO_ERROR || ft != PRO_FEAT_COMPONENT)
                return PRO_TK_NO_ERROR;
            if (ProFeatureStatusGet(f, &fs) != PRO_TK_NO_ERROR || fs != PRO_FEAT_ACTIVE)
                return PRO_TK_NO_ERROR;
            ProAsmcomp comp = *f;
            ProMdl child = nullptr;
            if (ProAsmcompMdlGet(&comp, &child) == PRO_TK_NO_ERROR && child) {
                auto *v = static_cast<VisitData *>(d);
                inspect_solid_tree_for_verify(child, *v->stats, v->depth + 1, v->known_skel_upper);
            }
            return PRO_TK_NO_ERROR;
        };
        ProSolidFeatVisit(static_cast<ProSolid>(mdl), cb, nullptr, &vd);
    }
}

// Re-import exported STEP / Parasolid back into Creo, verify 100% closed solid, 0 open quilts, <0.1% vol err, and erase cleanly.
J run_roundtrip_verify(ProMdl orig_mdl, const fs::path &exported_file, ProIntfImportType itype,
                       const std::string &fmt, std::vector<std::string> &warnings_out) {
    static std::atomic<int> rt_counter{0};
    const int seq = ++rt_counter;
    TreeVerifyStats orig_stats;
    inspect_solid_tree_for_verify(orig_mdl, orig_stats, 0, nullptr);
    double orig_vol = orig_stats.total_volume_mm3;
    if (orig_vol <= 1e-6)
        orig_vol = compute_fast_summary(orig_mdl, nullptr, false, false).volume_mm3;

    std::wstring imp_wname = L"_v2_rt_" + std::to_wstring(seq);
    detail_lic::safe_erase_name(imp_wname.c_str(), PRO_MDL_ASSEMBLY);
    detail_lic::safe_erase_name(imp_wname.c_str(), PRO_MDL_PART);

    std::set<ProMdl> before_mdls = snapshot_session_mdls();

    ProPath imp_p = {};
    if (exported_file.wstring().size() >= PRO_PATH_SIZE) {
        warnings_out.push_back("reimport_path_too_long");
        return J{{"verified", false}, {"reason", "path_too_long"}};
    }
    wcscpy_s(imp_p, PRO_PATH_SIZE, exported_file.wstring().c_str());

    ProMdlName imp_name = {};
    wcscpy_s(imp_name, PRO_MDLNAME_SIZE, imp_wname.c_str());

    ProMdl imp_mdl = nullptr;
    ProError ierr = ProIntfimportModelWithOptionsMdlnameCreate(
        imp_p, nullptr, itype, PRO_MDL_UNUSED, PRO_IMPORTREP_MASTER, imp_name, nullptr, nullptr,
        &imp_mdl);

    if (ierr == PRO_TK_NO_LICENSE || ierr == PRO_TK_APP_NO_LICENSE) {
        erase_newly_imported_mdls(before_mdls, imp_mdl);
        warnings_out.push_back(fmt + "_import_no_license");
        return J{{"verified", false},
                 {"reason", "import_no_license"},
                 {"tk_code", static_cast<int>(ierr)}};
    }
    if (ierr != PRO_TK_NO_ERROR || !imp_mdl) {
        erase_newly_imported_mdls(before_mdls, imp_mdl);
        warnings_out.push_back(fmt + "_reimport_failed");
        return J{{"verified", false},
                 {"reason", "reimport_failed"},
                 {"tk_code", static_cast<int>(ierr)}};
    }

    TreeVerifyStats rt_stats;
    inspect_solid_tree_for_verify(imp_mdl, rt_stats, 0, &orig_stats.skipped_skeletons_upper);
    double rt_vol = rt_stats.total_volume_mm3;
    if (rt_vol <= 1e-6)
        rt_vol = compute_fast_summary(imp_mdl, nullptr, false, false).volume_mm3;

    double vol_err_pct = 0.0;
    if (orig_vol > 1e-6)
        vol_err_pct = std::fabs(rt_vol - orig_vol) / orig_vol * 100.0;

    bool closed = (rt_stats.leaf_parts_checked > 0) && rt_stats.all_closed &&
                  (rt_stats.total_active_bodies > 0);
    bool ok_rt = closed && (rt_stats.open_quilts == 0) && (vol_err_pct < 0.1);
    double rounded_err = round4(vol_err_pct);

    erase_newly_imported_mdls(before_mdls, imp_mdl);

    if (!ok_rt)
        warnings_out.push_back(fmt + "_roundtrip_check_failed");

    return J{
        {"verified", ok_rt},
        {"closed_solid", closed},
        {"solid_bodies", rt_stats.total_active_bodies},
        {"open_quilts", rt_stats.open_quilts},
        {"volume_error_pct", rounded_err},
        {"orig_volume_mm3", round4(orig_vol)},
        {"reimport_volume_mm3", round4(rt_vol)},
        {"leaf_parts_checked", rt_stats.leaf_parts_checked},
    };
}

// ============================================================================
// Assembly traversal & BOM / Native Archive helpers
// ============================================================================
struct UniqueModelEntry {
    ProMdl mdl = nullptr;
    ProMdlType type = PRO_MDL_PART;
    std::string name;       // original Creo name
    std::string key;        // UPPER(name) + "|" + ext
    bool is_skeleton = false;
};

struct MissingCompEntry {
    std::string parent_model;
    int feature_id = 0;
    int feat_status = 0;
    std::string reason;
};

void collect_tree_unique_models(ProMdl mdl, std::vector<UniqueModelEntry> &out_models,
                                std::set<std::string> &seen_keys,
                                std::vector<MissingCompEntry> &missing_out, int depth = 0) {
    if (!mdl || depth > PRO_MAX_ASSEM_LEVEL)
        return;
    ProMdlType mt = get_mdl_type(mdl);
    std::string mname = get_mdl_name_utf8(mdl);
    std::string key = to_upper_ascii(mname) + "|" + mdl_ext_str(mt);
    if (!seen_keys.insert(key).second)
        return;
    out_models.push_back(
        UniqueModelEntry{mdl, mt, mname, key, is_reference_skeleton_part(mdl)});

    if (mt != PRO_MDL_ASSEMBLY)
        return;

    // Ensure AAX assembly skeleton (if attached) is always archived into 01_Creo_Native.
    ProMdl asm_skel = nullptr;
    if (ProAsmSkeletonGet(static_cast<ProAssembly>(mdl), &asm_skel) == PRO_TK_NO_ERROR && asm_skel) {
        collect_tree_unique_models(asm_skel, out_models, seen_keys, missing_out, depth + 1);
    }

    struct WalkData {
        std::string parent_name;
        std::vector<UniqueModelEntry> *models;
        std::set<std::string> *seen;
        std::vector<MissingCompEntry> *missing;
        int depth;
    } wd{mname, &out_models, &seen_keys, &missing_out, depth};

    auto cb = [](ProFeature *f, ProError st, ProAppData d) -> ProError {
        if (st != PRO_TK_NO_ERROR || !f)
            return PRO_TK_NO_ERROR;
        ProFeattype ft = PRO_FEAT_FIRST_FEAT;
        if (ProFeatureTypeGet(f, &ft) != PRO_TK_NO_ERROR || ft != PRO_FEAT_COMPONENT)
            return PRO_TK_NO_ERROR;
        ProFeatStatus fs = PRO_FEAT_INVALID;
        if (ProFeatureStatusGet(f, &fs) != PRO_TK_NO_ERROR)
            return PRO_TK_NO_ERROR;
        if (fs == PRO_FEAT_SUPPRESSED)
            return PRO_TK_NO_ERROR; // Intentionally suppressed component is skipped

        auto *w = static_cast<WalkData *>(d);
        if (fs != PRO_FEAT_ACTIVE) {
            w->missing->push_back(
                MissingCompEntry{w->parent_name, f->id, static_cast<int>(fs), "component_not_active"});
            return PRO_TK_NO_ERROR;
        }
        ProAsmcomp comp = *f;
        ProMdl child = nullptr;
        ProError merr = ProAsmcompMdlGet(&comp, &child);
        if (merr != PRO_TK_NO_ERROR || !child) {
            w->missing->push_back(
                MissingCompEntry{w->parent_name, f->id, static_cast<int>(fs), "unresolved_component"});
            return PRO_TK_NO_ERROR;
        }
        collect_tree_unique_models(child, *w->models, *w->seen, *w->missing, w->depth + 1);
        return PRO_TK_NO_ERROR;
    };
    ProSolidFeatVisit(static_cast<ProSolid>(mdl), cb, nullptr, &wd);
}

// Count leaf parts (qty_per_set) strictly from a single BOM source assembly (prevents dual-mode doubling).
struct BomPartAccum {
    ProMdl mdl = nullptr;
    std::string name;
    int qty = 0;
};

void collect_bom_leaf_parts(ProMdl mdl, std::vector<std::string> &order,
                            std::map<std::string, BomPartAccum> &accum, int depth = 0,
                            std::set<std::string> *skipped_skeletons_out = nullptr) {
    if (!mdl || depth > PRO_MAX_ASSEM_LEVEL)
        return;
    ProMdlType mt = get_mdl_type(mdl);
    if (mt == PRO_MDL_PART) {
        if (is_reference_skeleton_part(mdl)) {
            if (skipped_skeletons_out) {
                std::string mname = get_mdl_name_utf8(mdl);
                if (!mname.empty())
                    skipped_skeletons_out->insert(std::move(mname));
            }
            return;
        }
        std::string mname = get_mdl_name_utf8(mdl);
        std::string key = to_lower_ascii(mname);
        auto it = accum.find(key);
        if (it == accum.end()) {
            order.push_back(key);
            accum[key] = BomPartAccum{mdl, mname, 1};
        } else {
            it->second.qty++;
        }
        return;
    }
    if (mt != PRO_MDL_ASSEMBLY)
        return;

    struct BomWalk {
        std::vector<std::string> *order;
        std::map<std::string, BomPartAccum> *accum;
        int depth;
        std::set<std::string> *skipped_skeletons;
    } bw{&order, &accum, depth, skipped_skeletons_out};

    auto cb = [](ProFeature *f, ProError st, ProAppData d) -> ProError {
        if (st != PRO_TK_NO_ERROR || !f)
            return PRO_TK_NO_ERROR;
        ProFeattype ft = PRO_FEAT_FIRST_FEAT;
        ProFeatStatus fs = PRO_FEAT_INVALID;
        if (ProFeatureTypeGet(f, &ft) != PRO_TK_NO_ERROR || ft != PRO_FEAT_COMPONENT)
            return PRO_TK_NO_ERROR;
        if (ProFeatureStatusGet(f, &fs) != PRO_TK_NO_ERROR || fs != PRO_FEAT_ACTIVE)
            return PRO_TK_NO_ERROR;
        ProAsmcomp comp = *f;
        ProMdl child = nullptr;
        if (ProAsmcompMdlGet(&comp, &child) == PRO_TK_NO_ERROR && child) {
            auto *b = static_cast<BomWalk *>(d);
            collect_bom_leaf_parts(child, *b->order, *b->accum, b->depth + 1, b->skipped_skeletons);
        }
        return PRO_TK_NO_ERROR;
    };
    ProSolidFeatVisit(static_cast<ProSolid>(mdl), cb, nullptr, &bw);
}

// Parse Creo versioned filename "foo.prt.12" -> base="foo.prt", rev=12. Returns false if not versioned CAD file.
bool parse_creo_versioned_filename(const std::wstring &fname, std::string &base_lower_out,
                                   int &rev_out) {
    std::string u = to_lower_ascii(utf8(fname));
    size_t last_dot = u.rfind('.');
    if (last_dot == std::string::npos || last_dot == 0 || last_dot + 1 >= u.size())
        return false;
    std::string rev_s = u.substr(last_dot + 1);
    for (char c : rev_s) {
        if (!std::isdigit(static_cast<unsigned char>(c)))
            return false;
    }
    std::string base = u.substr(0, last_dot);
    size_t ext_dot = base.rfind('.');
    if (ext_dot == std::string::npos)
        return false;
    std::string ext = base.substr(ext_dot + 1);
    if (ext != "prt" && ext != "asm" && ext != "drw")
        return false;
    try {
        rev_out = std::stoi(rev_s);
    } catch (...) {
        return false;
    }
    base_lower_out = base;
    return rev_out > 0;
}

// Export one model (part or assembly) to STEP or Parasolid, with optional forced roundtrip verify.
struct UniversalExportItemResult {
    bool ok = false;
    bool no_license = false;
    fs::path actual_file;
    long long bytes = 0;
    J roundtrip;
    std::string error_msg;
    ProError tk_code = PRO_TK_NO_ERROR;
};

// Remove Creo-generated CAD interface log files (e.g. `*__out.log.1`, `*__in.log.1`) from delivery dir.
void cleanup_creo_intf_logs(const fs::path &dir) {
    std::error_code ec;
    if (dir.empty() || !fs::is_directory(dir, ec))
        return;
    for (const auto &ent : fs::directory_iterator(dir, ec)) {
        if (!ent.is_regular_file(ec))
            continue;
        std::string low = to_lower_ascii(utf8(ent.path().filename().wstring()));
        if (low.find("__out.log") != std::string::npos ||
            low.find("__in.log") != std::string::npos) {
            fs::remove(ent.path(), ec);
            ec.clear();
        }
    }
}

UniversalExportItemResult export_one_universal(ProMdl mdl, const std::string &fmt,
                                               const fs::path &out_path, bool roundtrip_verify,
                                               std::vector<std::string> &warnings_out) {
    UniversalExportItemResult res;
    ProIntf3DExportType etype = PRO_INTF_EXPORT_STEP;
    ProIntfImportType itype = PRO_INTF_IMPORT_STEP;
    std::vector<std::wstring> exts;
    bool is_step = false;

    if (fmt == "step" || fmt == "stp") {
        etype = PRO_INTF_EXPORT_STEP;
        itype = PRO_INTF_IMPORT_STEP;
        exts = {L".stp", L".step"};
        is_step = true;
    } else if (fmt == "parasolid" || fmt == "x_t") {
        etype = PRO_INTF_EXPORT_PARASOLID;
        itype = PRO_INTF_IMPORT_PARASOLID;
        exts = {L".x_t", L".xmt_txt", L".x_b"};
    } else if (fmt == "3mf") {
        etype = PRO_INTF_EXPORT_3MF;
        itype = PRO_INTF_IMPORT_3MF;
        exts = {L".3mf"};
    } else if (fmt == "dxf") {
        etype = PRO_INTF_EXPORT_DXF;
        itype = PRO_INTF_IMPORT_DXF;
        exts = {L".dxf"};
    } else {
        res.error_msg = "Unsupported export format: " + fmt;
        res.tk_code = PRO_TK_BAD_INPUTS;
        return res;
    }

    fs::path base_no_ext = out_path;
    if (base_no_ext.has_extension())
        base_no_ext.replace_extension();

    if (base_no_ext.wstring().size() >= PRO_PATH_SIZE) {
        res.error_msg = "output_path exceeds PRO_PATH_SIZE";
        res.tk_code = PRO_TK_BAD_INPUTS;
        return res;
    }
    ProPath exp_path = {};
    wcscpy_s(exp_path, PRO_PATH_SIZE, base_no_ext.wstring().c_str());

    ProError eerr = PRO_TK_NO_ERROR;
    if (is_step) {
        ScopedStepAp214Guard step_guard;
        eerr = ProIntf3DFileWriteWithDefaultProfile(static_cast<ProSolid>(mdl), etype, exp_path);
    } else {
        eerr = ProIntf3DFileWriteWithDefaultProfile(static_cast<ProSolid>(mdl), etype, exp_path);
    }

    res.tk_code = eerr;
    if (eerr == PRO_TK_NO_LICENSE || eerr == PRO_TK_APP_NO_LICENSE) {
        res.no_license = true;
        res.error_msg = "Creo license does not permit exporting format '" + fmt + "' (-40).";
        return res;
    }
    if (eerr != PRO_TK_NO_ERROR) {
        res.error_msg = "Export failed for format '" + fmt + "' (ProError=" +
                        std::to_string(static_cast<int>(eerr)) + ").";
        return res;
    }

    std::error_code ec;
    res.actual_file = detail_lic::find_exported_file(base_no_ext, exts);
    if (res.actual_file.empty()) {
        res.error_msg = "Export succeeded but output file not found on disk.";
        res.tk_code = PRO_TK_E_NOT_FOUND;
        return res;
    }
    res.bytes = static_cast<long long>(fs::file_size(res.actual_file, ec));
    res.ok = true;

    if (roundtrip_verify && (is_step || fmt == "parasolid" || fmt == "x_t")) {
        res.roundtrip = run_roundtrip_verify(mdl, res.actual_file, itype, fmt, warnings_out);
    }
    if (out_path.has_parent_path())
        cleanup_creo_intf_logs(out_path.parent_path());
    return res;
}

// ============================================================================
// Ultra-fast, zero-infinite-loop, watertight Binary STL exporter:
//   Primary : Creo native SLA binary engine (ProIntfSliceFileWithOptionsMdlnameExport)
//   Fallback: Single-RPC ProPartTessellate Binary STL (O(N), outward-normal verified)
// ============================================================================
double read_export_mm_scale(DaemonSessionState &session, ProMdl mdl) {
    auto it = session.mm_scale_cache.find(mdl);
    if (it != session.mm_scale_cache.end() && it->second > 0.0)
        return it->second;
    InspectionLengthUnits lu = inspect_length_units(mdl);
    double s = 1.0;
    if (lu.length.name == L"cm")
        s = 10.0;
    else if (lu.length.name == L"m")
        s = 1000.0;
    else if (lu.length.name == L"in" || lu.length.name == L"inch")
        s = 25.4;
    else if (lu.length.name == L"ft")
        s = 304.8;
    session.mm_scale_cache[mdl] = s;
    return s;
}

#pragma pack(push, 1)
struct BinaryStlTri {
    float n[3];
    float v0[3];
    float v1[3];
    float v2[3];
    uint16_t attr;
};
#pragma pack(pop)
static_assert(sizeof(BinaryStlTri) == 50, "Binary STL triangle record must be 50 bytes");

void set_identity_4x4(double m[4][4]) {
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            m[i][j] = (i == j) ? 1.0 : 0.0;
}

void mul_row_4x4(const double a[4][4], const double b[4][4], double out[4][4]) {
    double r[4][4] = {};
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            r[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] + a[i][3] * b[3][j];
    memcpy(out, r, sizeof(r));
}

void append_tess_tris_recursive(DaemonSessionState &session, ProMdl mdl, const double trf[4][4],
                                double chord_mm, double angle_ctrl,
                                std::vector<BinaryStlTri> &out_tris, int depth = 0) {
    if (!mdl || depth > PRO_MAX_ASSEM_LEVEL)
        return;
    ProMdlType mt = get_mdl_type(mdl);
    if (mt == PRO_MDL_PART) {
        if (is_reference_skeleton_part(mdl))
            return;
        const double s = read_export_mm_scale(session, mdl);
        const double chord_native = std::max(1e-5, chord_mm / s);
        ProSurfaceTessellationData *tess = nullptr;
        ProError terr = ProPartTessellate(static_cast<ProPart>(mdl), chord_native, angle_ctrl,
                                          PRO_B_FALSE, &tess);
        if ((terr != PRO_TK_NO_ERROR && terr != PRO_TK_INCOMPLETE_TESS) || !tess)
            return;
        int nsurf = 0;
        ProArraySizeGet(reinterpret_cast<ProArray>(tess), &nsurf);
        for (int i = 0; i < nsurf; ++i) {
            const int nf = tess[i].n_facets;
            const int nv = tess[i].n_vertices;
            if (!tess[i].facets || !tess[i].vertices || nf <= 0 || nv <= 0)
                continue;
            for (int f = 0; f < nf; ++f) {
                int idx[3] = {tess[i].facets[f][0], tess[i].facets[f][1], tess[i].facets[f][2]};
                if (idx[0] < 0 || idx[0] >= nv || idx[1] < 0 || idx[1] >= nv || idx[2] < 0 ||
                    idx[2] >= nv)
                    continue;
                double p[3][3];
                for (int c = 0; c < 3; ++c) {
                    // Convert local part vertex to mm first; `trf` is maintained strictly in mm world space!
                    const double lx = tess[i].vertices[idx[c]][0] * s;
                    const double ly = tess[i].vertices[idx[c]][1] * s;
                    const double lz = tess[i].vertices[idx[c]][2] * s;
                    p[c][0] = lx * trf[0][0] + ly * trf[1][0] + lz * trf[2][0] + trf[3][0];
                    p[c][1] = lx * trf[0][1] + ly * trf[1][1] + lz * trf[2][1] + trf[3][1];
                    p[c][2] = lx * trf[0][2] + ly * trf[1][2] + lz * trf[2][2] + trf[3][2];
                }
                double e1[3] = {p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]};
                double e2[3] = {p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]};
                double cr[3] = {e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2],
                                e1[0] * e2[1] - e1[1] * e2[0]};
                double clen = std::sqrt(cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]);
                if (!std::isfinite(clen) || clen <= 1e-12)
                    continue;
                double nx = cr[0] / clen, ny = cr[1] / clen, nz = cr[2] / clen;

                // Enforce outward winding using Creo's exact surface vertex normals
                if (tess[i].normals) {
                    double anx = tess[i].normals[idx[0]][0] + tess[i].normals[idx[1]][0] +
                                 tess[i].normals[idx[2]][0];
                    double any = tess[i].normals[idx[0]][1] + tess[i].normals[idx[1]][1] +
                                 tess[i].normals[idx[2]][1];
                    double anz = tess[i].normals[idx[0]][2] + tess[i].normals[idx[1]][2] +
                                 tess[i].normals[idx[2]][2];
                    double wnx = anx * trf[0][0] + any * trf[1][0] + anz * trf[2][0];
                    double wny = anx * trf[0][1] + any * trf[1][1] + anz * trf[2][1];
                    double wnz = anx * trf[0][2] + any * trf[1][2] + anz * trf[2][2];
                    if (nx * wnx + ny * wny + nz * wnz < 0.0) {
                        std::swap(p[1][0], p[2][0]);
                        std::swap(p[1][1], p[2][1]);
                        std::swap(p[1][2], p[2][2]);
                        nx = -nx;
                        ny = -ny;
                        nz = -nz;
                    }
                }

                BinaryStlTri t{};
                t.n[0] = static_cast<float>(nx);
                t.n[1] = static_cast<float>(ny);
                t.n[2] = static_cast<float>(nz);
                for (int k = 0; k < 3; ++k) {
                    t.v0[k] = static_cast<float>(p[0][k]);
                    t.v1[k] = static_cast<float>(p[1][k]);
                    t.v2[k] = static_cast<float>(p[2][k]);
                }
                t.attr = 0;
                out_tris.push_back(t);
            }
        }
        ProPartTessellationFree(&tess);
        return;
    }

    if (mt == PRO_MDL_ASSEMBLY) {
        const double asm_scale = read_export_mm_scale(session, mdl);
        struct WalkStl {
            DaemonSessionState *session;
            const double (*parent_trf)[4];
            double asm_scale;
            double chord_mm;
            double angle_ctrl;
            std::vector<BinaryStlTri> *tris;
            int depth;
        } ws{&session, trf, asm_scale, chord_mm, angle_ctrl, &out_tris, depth};

        auto cb = [](ProFeature *f, ProError st, ProAppData d) -> ProError {
            if (st != PRO_TK_NO_ERROR || !f)
                return PRO_TK_NO_ERROR;
            ProFeattype ft = PRO_FEAT_FIRST_FEAT;
            ProFeatStatus fs = PRO_FEAT_INVALID;
            if (ProFeatureTypeGet(f, &ft) != PRO_TK_NO_ERROR || ft != PRO_FEAT_COMPONENT)
                return PRO_TK_NO_ERROR;
            if (ProFeatureStatusGet(f, &fs) != PRO_TK_NO_ERROR || fs != PRO_FEAT_ACTIVE)
                return PRO_TK_NO_ERROR;
            ProAsmcomp comp = *f;
            ProMdl child = nullptr;
            if (ProAsmcompMdlGet(&comp, &child) != PRO_TK_NO_ERROR || !child)
                return PRO_TK_NO_ERROR;
            ProMatrix local_m = {};
            set_identity_4x4(local_m);
            ProAsmcompPositionGet(&comp, local_m);
            auto *w = static_cast<WalkStl *>(d);
            // Convert local translation from current assembly's native length unit to mm before composing
            local_m[3][0] *= w->asm_scale;
            local_m[3][1] *= w->asm_scale;
            local_m[3][2] *= w->asm_scale;
            double combined[4][4];
            mul_row_4x4(local_m, w->parent_trf, combined);
            append_tess_tris_recursive(*w->session, child, combined, w->chord_mm, w->angle_ctrl,
                                       *w->tris, w->depth + 1);
            return PRO_TK_NO_ERROR;
        };
        ProSolidFeatVisit(static_cast<ProSolid>(mdl), cb, nullptr, &ws);
    }
}

bool write_sla_binary_stl_v2(DaemonSessionState &session, ProMdl mdl, const fs::path &out_path,
                             double chord_height_mm, double angle_control, J &details_out,
                             std::string &err_out) {
    if (!std::isfinite(chord_height_mm) || chord_height_mm <= 0.0)
        chord_height_mm = 0.015;
    if (!std::isfinite(angle_control) || angle_control < 0.0)
        angle_control = 0.5;
    if (angle_control > 1.0)
        angle_control = 1.0;

    std::error_code ec;
    fs::path out_dir = out_path.has_parent_path() ? out_path.parent_path() : fs::current_path(ec);
    fs::create_directories(out_dir, ec);
    if (ec) {
        err_out = "Cannot create STL output directory: " + ec.message();
        return false;
    }

    const double s = read_export_mm_scale(session, mdl);
    const double chord_native = std::max(1e-5, chord_height_mm / s);

    // 1. Primary path: Creo native SLA binary exporter (watertight manifold, fast, zero seam-stitching loop)
    static std::atomic<int> sla_seq{0};
    const std::wstring tmp_name_w = L"_v2s" + std::to_wstring(++sla_seq) + L".stl";
    const fs::path tmp_file = out_dir / tmp_name_w;
    fs::remove(tmp_file, ec);

    ProError slice_err = PRO_TK_GENERAL_ERROR;
    if (out_dir.wstring().size() < PRO_PATH_SIZE && tmp_name_w.size() < PRO_FILE_MDLNAME_SIZE) {
        ProArray params = nullptr;
        if (ProArrayAlloc(3, sizeof(double), 1, &params) == PRO_TK_NO_ERROR && params) {
            double *vals = static_cast<double *>(params);
            vals[0] = chord_native;
            vals[1] = angle_control;
            vals[2] = 0.0;
            ProMdlFileName mfn = {};
            wcscpy_s(mfn, PRO_FILE_MDLNAME_SIZE, tmp_name_w.c_str());
            {
                ScopedWorkDir wd(out_dir.wstring());
                slice_err = ProIntfSliceFileWithOptionsMdlnameExport(
                    mdl, mfn, PRO_SLA_BINARY_FILE, vals, PRO_FACET_STEP_SIZE_OFF, nullptr, nullptr);
            }
            ProArrayFree(&params);
        }
    }

    if (slice_err == PRO_TK_NO_ERROR && fs::is_regular_file(tmp_file, ec)) {
        const auto fsize = fs::file_size(tmp_file, ec);
        uint32_t tri_cnt = 0;
        if (!ec && fsize >= 84) {
            std::ifstream in(tmp_file, std::ios::binary);
            in.seekg(80, std::ios::beg);
            in.read(reinterpret_cast<char *>(&tri_cnt), sizeof(tri_cnt));
        }
        if (tri_cnt > 0 && static_cast<uint64_t>(fsize) == 84ULL + static_cast<uint64_t>(tri_cnt) * 50ULL) {
            fs::remove(out_path, ec);
            fs::rename(tmp_file, out_path, ec);
            if (ec) {
                ec.clear();
                fs::copy_file(tmp_file, out_path, fs::copy_options::overwrite_existing, ec);
                fs::remove(tmp_file, ec);
            }
            if (!ec) {
                details_out = {
                    {"method", "creo_sla_binary"},
                    {"binary", true},
                    {"triangles", tri_cnt},
                    {"bytes", static_cast<long long>(fsize)},
                    {"chord_height_mm", chord_height_mm},
                    {"angle_control", angle_control},
                };
                return true;
            }
        }
    }
    fs::remove(tmp_file, ec);

    // 2. Fallback path: Single-RPC ProPartTessellate Binary STL (strict O(N), guaranteed finite runtime)
    double ident[4][4];
    set_identity_4x4(ident);
    std::vector<BinaryStlTri> tris;
    append_tess_tris_recursive(session, mdl, ident, chord_height_mm, angle_control, tris, 0);
    if (tris.empty()) {
        err_out = "STL export produced 0 triangles (ProIntfSlice err=" +
                  std::to_string(static_cast<int>(slice_err)) + ").";
        return false;
    }

    std::ofstream out(out_path, std::ios::binary | std::ios::trunc);
    if (!out) {
        err_out = "Cannot open STL output file for write: " + utf8(out_path.wstring());
        return false;
    }
    char header[80] = {};
    std::snprintf(header, sizeof(header),
                  "Creo MCP v2 Binary STL (mm) chord=%.4f angle=%.3f", chord_height_mm,
                  angle_control);
    const uint32_t tri_cnt = static_cast<uint32_t>(tris.size());
    out.write(header, 80);
    out.write(reinterpret_cast<const char *>(&tri_cnt), sizeof(tri_cnt));
    out.write(reinterpret_cast<const char *>(tris.data()),
              static_cast<std::streamsize>(tris.size() * sizeof(BinaryStlTri)));
    out.flush();
    if (!out.good()) {
        err_out = "Failed writing Binary STL data to disk.";
        return false;
    }

    const long long total_bytes = 84LL + static_cast<long long>(tri_cnt) * 50LL;
    details_out = {
        {"method", "part_tessellate_binary"},
        {"binary", true},
        {"triangles", tri_cnt},
        {"bytes", total_bytes},
        {"chord_height_mm", chord_height_mm},
        {"angle_control", angle_control},
        {"primary_slice_code", static_cast<int>(slice_err)},
    };
    return true;
}

} // namespace

// ============================================================================
// v2_export (single format export + optional factory_archive alias)
// ============================================================================
J handle_v2_export(JobContext &ctx, const J &req) {
    if (req.value("mode", "") == "factory_archive")
        return handle_v2_factory_archive(ctx, req);

    const std::string target = req.value("target", "");
    const std::string work_dir = req.value("work_dir", "");
    const std::string fmt = to_lower_ascii(req.value("format", "step"));
    const std::string out_path_utf8 = req.value("output_path", "");
    const bool roundtrip = req.value("roundtrip_verify", false);

    if (target.empty() || out_path_utf8.empty())
        return ctx.err("VALIDATION_ERROR", "target and output_path are required for v2_export");

    ctx.set_stage("export_load");
    ProMdl mdl = nullptr;
    bool loaded_by_daemon = false;
    std::string errmsg;
    ProError lerr =
        resolve_target_with_workdir(ctx.session, target, work_dir, "", mdl, loaded_by_daemon, errmsg);
    if (lerr != PRO_TK_NO_ERROR || !mdl)
        return ctx.err("VALIDATION_ERROR", errmsg, "export_load", static_cast<int>(lerr));

    fs::path out_p(wide(out_path_utf8));
    std::error_code ec;
    if (out_p.has_parent_path())
        fs::create_directories(out_p.parent_path(), ec);

    ctx.set_stage("export_" + fmt);

    if (fmt == "stl") {
        double chord = 0.015;
        double angle = 0.5;
        if (req.contains("chord_height") && req["chord_height"].is_number())
            chord = req["chord_height"].get<double>();
        if (req.contains("angle_control") && req["angle_control"].is_number())
            angle = req["angle_control"].get<double>();
        J stl_rep;
        std::string stl_err;
        if (!write_sla_binary_stl_v2(ctx.session, mdl, out_p, chord, angle, stl_rep, stl_err))
            return ctx.err("REGEN_FAILED", stl_err, "export_stl");
        long long bytes = fs::is_regular_file(out_p, ec)
                              ? static_cast<long long>(fs::file_size(out_p, ec))
                              : 0;
        return ctx.ok({{"format", "stl"},
                       {"output_path", utf8(out_p.wstring())},
                       {"exported_files", J::array({utf8(out_p.wstring())})},
                       {"bytes", bytes},
                       {"warnings", J::array()},
                       {"details", std::move(stl_rep)}});
    }

    std::vector<std::string> warnings;
    UniversalExportItemResult ures = export_one_universal(mdl, fmt, out_p, roundtrip, warnings);
    if (ures.no_license) {
        return ctx.err("CAPABILITY_UNAVAILABLE", ures.error_msg, "export_" + fmt,
                       static_cast<int>(ures.tk_code), -1, "", nullptr,
                       "Use STEP AP214 instead or enable the required Creo interface license.");
    }
    if (!ures.ok) {
        return ctx.err(ures.tk_code == PRO_TK_BAD_INPUTS ? "VALIDATION_ERROR" : "REGEN_FAILED",
                       ures.error_msg, "export_" + fmt, static_cast<int>(ures.tk_code));
    }

    J w_arr = J::array();
    for (const auto &w : warnings)
        w_arr.push_back(w);

    J result = {
        {"format", fmt},
        {"output_path", utf8(ures.actual_file.wstring())},
        {"exported_files", J::array({utf8(ures.actual_file.wstring())})},
        {"bytes", ures.bytes},
        {"warnings", std::move(w_arr)},
    };
    if (!ures.roundtrip.is_null()) {
        result["roundtrip_verified"] = ures.roundtrip.value("verified", false);
        if (ures.roundtrip.contains("closed_solid"))
            result["closed_solid"] = ures.roundtrip["closed_solid"];
        if (ures.roundtrip.contains("open_quilts"))
            result["open_quilts"] = ures.roundtrip["open_quilts"];
        if (ures.roundtrip.contains("volume_error_pct"))
            result["volume_error_pct"] = ures.roundtrip["volume_error_pct"];
        result["roundtrip"] = std::move(ures.roundtrip);
    }
    return ctx.ok(std::move(result));
}

// ============================================================================
// v2_factory_archive (Phase 4 5-in-1 native archive + universal CAD + SLA + BOM)
// ============================================================================
J handle_v2_factory_archive(JobContext &ctx, const J &req) {
    const std::string target = req.value("target", "");
    const std::string work_dir = req.value("work_dir", "");
    const std::string output_dir_utf8 = req.value("output_dir", "");
    const std::string bom_source_spec = req.value("bom_source_assembly", "");

    const bool do_native = req.value("archive_native", true);
    const bool do_universal = req.value("export_universal_cad", true);
    const bool do_parts_universal = req.value("export_parts_universal", false);
    const bool do_sla_stl = req.value("export_sla_stl", true);
    const bool do_parts_stl = req.value("export_parts_stl", true);
    const bool do_roundtrip = req.value("roundtrip_verify", true);
    const double target_acc_mm = req.value("enforce_accuracy_mm", 0.001);
    const bool auto_fix_acc = req.value("auto_fix_accuracy", false);
    double sla_chord = req.value("chord_height", 0.015);
    double sla_angle = req.value("angle_control", 0.5);
    if (!std::isfinite(sla_chord) || sla_chord <= 0.0 || sla_chord > 0.015)
        sla_chord = 0.015;
    if (!std::isfinite(sla_angle) || sla_angle <= 0.0 || sla_angle > 0.5)
        sla_angle = 0.5;

    if (target.empty() || output_dir_utf8.empty())
        return ctx.err("VALIDATION_ERROR",
                       "target and output_dir are required for v2_factory_archive");

    ctx.set_stage("archive_load_target");
    fs::path target_p(wide(target));
    std::string target_parent = target_p.has_parent_path() ? utf8(target_p.parent_path().wstring())
                                                           : "";
    ProMdl target_mdl = nullptr;
    bool loaded_by_daemon = false;
    std::string errmsg;
    ProError lerr = resolve_target_with_workdir(ctx.session, target, work_dir, target_parent,
                                                target_mdl, loaded_by_daemon, errmsg);
    if (lerr != PRO_TK_NO_ERROR || !target_mdl)
        return ctx.err("VALIDATION_ERROR", errmsg, "archive_load_target", static_cast<int>(lerr));

    const std::string target_name = get_mdl_name_utf8(target_mdl);
    const ProMdlType target_type = get_mdl_type(target_mdl);

    fs::path out_root(wide(output_dir_utf8));
    std::error_code ec;
    fs::create_directories(out_root, ec);

    // 1. Walk full target tree to collect unique models and check missing components.
    ctx.set_stage("archive_walk_tree");
    std::vector<UniqueModelEntry> unique_models;
    std::set<std::string> seen_keys;
    std::vector<MissingCompEntry> missing_comps;
    collect_tree_unique_models(target_mdl, unique_models, seen_keys, missing_comps, 0);

    // 2. Resolve bom_source_assembly (prevent dual-mode doubling when specified).
    ProMdl bom_mdl = target_mdl;
    std::string bom_source_ref = target;
    if (!bom_source_spec.empty()) {
        ctx.set_stage("archive_resolve_bom_source");
        std::wstring raw_w, want_name_w;
        ProMdlType want_type = PRO_MDL_ASSEMBLY;
        DaemonSessionState::parse_target_spec(bom_source_spec, raw_w, want_name_w, want_type);
        std::string want_upper = to_upper_ascii(utf8(want_name_w));
        ProMdl matched = nullptr;
        for (const auto &u : unique_models) {
            if (to_upper_ascii(u.name) == want_upper) {
                matched = u.mdl;
                break;
            }
        }
        if (matched) {
            bom_mdl = matched;
            bom_source_ref = bom_source_spec;
        } else {
            bool bom_loaded = false;
            std::string bom_err;
            ProError berr = resolve_target_with_workdir(ctx.session, bom_source_spec, work_dir,
                                                        target_parent, matched, bom_loaded, bom_err);
            if (berr != PRO_TK_NO_ERROR || !matched) {
                return ctx.err("VALIDATION_ERROR",
                               "Failed to resolve bom_source_assembly '" + bom_source_spec +
                                   "': " + bom_err,
                               "archive_resolve_bom_source", static_cast<int>(berr));
            }
            bom_mdl = matched;
            bom_source_ref = bom_source_spec;
            collect_tree_unique_models(bom_mdl, unique_models, seen_keys, missing_comps, 0);
        }
    }

    std::vector<std::string> exported_files;
    std::vector<std::string> warnings;

    // 3. Collect unique leaf parts from BOM source assembly (single source of truth!),
    // automatically skipping pure reference AAX/fallback skeletons while recording them for native_audit.
    std::vector<std::string> bom_order;
    std::map<std::string, BomPartAccum> bom_accum;
    std::set<std::string> skeleton_models_set;
    for (const auto &u : unique_models) {
        if (u.is_skeleton && !u.name.empty())
            skeleton_models_set.insert(u.name);
    }
    collect_bom_leaf_parts(bom_mdl, bom_order, bom_accum, 0, &skeleton_models_set);
    J skeleton_models_json = J::array();
    for (const auto &sk : skeleton_models_set)
        skeleton_models_json.push_back(sk);

    // 4. 01_Creo_Native: compliance check (naming + 0.001mm abs accuracy + missing comps) & Purged .1 archive
    // Cache per-model FastSummaryResult across native_audit + BOM extraction to eliminate redundant RPCs!
    std::unordered_map<ProMdl, FastSummaryResult> summary_cache;
    auto get_cached_summary = [&](ProMdl m) -> const FastSummaryResult & {
        auto it = summary_cache.find(m);
        if (it != summary_cache.end())
            return it->second;
        return summary_cache.emplace(m, compute_fast_summary(m, &ctx.session, false, true))
            .first->second;
    };

    J native_archive_json = J::object();
    std::map<std::string, std::string> archived_rel_by_key; // lower(name) -> "01_Creo_Native/foo.prt.1"
    if (do_native) {
        ctx.set_stage("archive_native_audit");
        fs::path native_dir = out_root / L"01_Creo_Native";
        fs::create_directories(native_dir, ec);

        J naming_issues = J::array();
        J acc_issues = J::array();
        J acc_fixed = J::array();
        J missing_json = J::array();
        for (const auto &mc : missing_comps) {
            missing_json.push_back({{"parent_model", mc.parent_model},
                                    {"feature_id", mc.feature_id},
                                    {"feat_status", mc.feat_status},
                                    {"reason", mc.reason}});
        }

        for (const auto &u : unique_models) {
            std::string nreason;
            if (!is_compliant_model_name(u.name, nreason)) {
                naming_issues.push_back({{"model_name", u.name},
                                         {"model_type", mdl_type_str(u.type)},
                                         {"reason", nreason}});
            }
            if (u.type == PRO_MDL_PART || u.type == PRO_MDL_ASSEMBLY) {
                FastSummaryResult fsr = get_cached_summary(u.mdl);
                bool ok_acc = (fsr.accuracy_type == "absolute") &&
                              (std::fabs(fsr.accuracy_mm - target_acc_mm) <= 1e-5);
                if (!ok_acc && auto_fix_acc) {
                    if (apply_absolute_accuracy_mm(ctx.session, u.mdl, target_acc_mm) ==
                        PRO_TK_NO_ERROR) {
                        acc_fixed.push_back(u.name);
                        summary_cache.erase(u.mdl);
                        fsr = get_cached_summary(u.mdl);
                        ok_acc = (fsr.accuracy_type == "absolute") &&
                                 (std::fabs(fsr.accuracy_mm - target_acc_mm) <= 1e-5);
                    }
                }
                if (!ok_acc) {
                    if (u.is_skeleton) {
                        warnings.push_back("skeleton_accuracy_mismatch:" + u.name);
                    } else {
                        acc_issues.push_back({{"model_name", u.name},
                                              {"model_type", mdl_type_str(u.type)},
                                              {"accuracy_type", fsr.accuracy_type},
                                              {"accuracy_mm", round4(fsr.accuracy_mm)}});
                    }
                }
            }
        }

        // Backup directly into 01_Creo_Native (never a deleted temp dir so Creo model origin stays valid),
        // purging any pre-existing or duplicate iterations to leave only clean `.1` files.
        ctx.set_stage("archive_native_backup");
        if (native_dir.wstring().size() >= PRO_PATH_SIZE)
            return ctx.err("VALIDATION_ERROR", "01_Creo_Native path exceeds PRO_PATH_SIZE");

        bool same_as_source = false;
        if (!target_parent.empty()) {
            std::error_code ec1, ec2;
            fs::path c_nat = fs::weakly_canonical(native_dir, ec1);
            fs::path c_src = fs::weakly_canonical(fs::path(wide(target_parent)), ec2);
            if (!ec1 && !ec2 && _wcsicmp(c_nat.wstring().c_str(), c_src.wstring().c_str()) == 0)
                same_as_source = true;
        }

        int purged_removed = 0;
        if (!same_as_source) {
            for (const auto &ent : fs::directory_iterator(native_dir, ec)) {
                if (!ent.is_regular_file(ec))
                    continue;
                std::string b;
                int rv = 0;
                if (parse_creo_versioned_filename(ent.path().filename().wstring(), b, rv)) {
                    fs::remove(ent.path(), ec);
                    if (!ec)
                        purged_removed++;
                }
            }
        }

        ProPath nat_pro = {};
        wcscpy_s(nat_pro, PRO_PATH_SIZE, native_dir.wstring().c_str());

        {
            ScopedWorkDir wd_guard;
            ProError berr = ProMdlnameBackup(target_mdl, nat_pro);
            if (berr != PRO_TK_NO_ERROR) {
                return ctx.err("REGEN_FAILED",
                               "ProMdlnameBackup failed for target (" +
                                   std::to_string(static_cast<int>(berr)) + ").",
                               "archive_native_backup", static_cast<int>(berr));
            }
            std::set<std::string> backed_bases;
            for (const auto &ent : fs::directory_iterator(native_dir, ec)) {
                if (!ent.is_regular_file(ec))
                    continue;
                std::string b;
                int rv = 0;
                if (parse_creo_versioned_filename(ent.path().filename().wstring(), b, rv))
                    backed_bases.insert(b);
            }
            for (const auto &u : unique_models) {
                std::string want_base = to_lower_ascii(u.name) + "." + mdl_ext_str(u.type);
                if (backed_bases.find(want_base) == backed_bases.end())
                    ProMdlnameBackup(u.mdl, nat_pro);
            }
        }

        // Purge any duplicate iterations in native_dir & normalize each newest file to `.1`
        struct FilePick {
            int max_rev = -1;
            fs::path max_path;
            std::vector<fs::path> all_paths;
        };
        std::map<std::string, FilePick> picks;
        for (const auto &ent : fs::directory_iterator(native_dir, ec)) {
            if (!ent.is_regular_file(ec))
                continue;
            std::string b;
            int rv = 0;
            if (!parse_creo_versioned_filename(ent.path().filename().wstring(), b, rv))
                continue;
            auto &pk = picks[b];
            pk.all_paths.push_back(ent.path());
            if (rv > pk.max_rev) {
                pk.max_rev = rv;
                pk.max_path = ent.path();
            }
        }

        J native_files = J::array();
        for (const auto &kv : picks) {
            for (const auto &p : kv.second.all_paths) {
                if (p != kv.second.max_path) {
                    fs::remove(p, ec);
                    if (!ec)
                        purged_removed++;
                }
            }
            std::string clean_name = kv.first + ".1";
            fs::path dst = native_dir / wide(clean_name);
            if (_wcsicmp(kv.second.max_path.filename().wstring().c_str(),
                         wide(clean_name).c_str()) != 0) {
                fs::remove(dst, ec);
                fs::rename(kv.second.max_path, dst, ec);
                if (ec) {
                    ec.clear();
                    fs::copy_file(kv.second.max_path, dst, fs::copy_options::overwrite_existing,
                                  ec);
                    fs::remove(kv.second.max_path, ec);
                }
            }
            std::string full_s = utf8(dst.wstring());
            native_files.push_back(full_s);
            exported_files.push_back(full_s);
            size_t dot = kv.first.rfind('.');
            std::string stem_low = (dot == std::string::npos) ? kv.first : kv.first.substr(0, dot);
            archived_rel_by_key[stem_low] = "01_Creo_Native/" + clean_name;
        }

        const bool accuracy_ok = acc_issues.empty();
        const bool naming_ok = naming_issues.empty();
        const bool passed = accuracy_ok && naming_ok && missing_json.empty();
        if (!accuracy_ok)
            warnings.push_back("native_archive_accuracy_mismatch");
        if (!naming_ok)
            warnings.push_back("native_archive_naming_noncompliant");
        if (!missing_json.empty())
            warnings.push_back("native_archive_missing_components");

        native_archive_json = {
            {"dir", utf8(native_dir.wstring())},
            {"files", std::move(native_files)},
            {"purged_versions_removed", purged_removed},
            {"unique_models_count", static_cast<int>(unique_models.size())},
            {"missing_components", std::move(missing_json)},
            {"skeleton_models", skeleton_models_json},
            {"accuracy_target_mm", target_acc_mm},
            {"accuracy_auto_fixed", std::move(acc_fixed)},
            {"accuracy_ok", accuracy_ok},
            {"accuracy_issues", std::move(acc_issues)},
            {"naming_ok", naming_ok},
            {"naming_issues", std::move(naming_issues)},
            {"passed", passed},
        };
    }

    // 5. 02_Mold_CAD_Universal: STEP AP214 + Parasolid .x_t + forced roundtrip verify
    J universal_json = J::object();
    bool all_roundtrip_ok = true;
    bool had_roundtrip = false;
    if (do_universal) {
        ctx.set_stage("archive_universal_cad");
        fs::path univ_dir = out_root / L"02_Mold_CAD_Universal";
        fs::create_directories(univ_dir, ec);

        J step_files = J::array();
        J xt_files = J::array();
        J rt_results = J::array();
        bool parasolid_avail = true;

        std::vector<std::pair<ProMdl, std::string>> univ_targets;
        univ_targets.push_back({target_mdl, target_name});
        if (do_parts_universal && target_type == PRO_MDL_ASSEMBLY) {
            for (const auto &k : bom_order) {
                const auto &acc = bom_accum[k];
                univ_targets.push_back({acc.mdl, acc.name});
            }
        }

        for (const auto &ut : univ_targets) {
            std::string file_stem = to_lower_ascii(ut.second);
            // STEP AP214 (mandatory)
            ctx.set_stage("archive_export_step_" + file_stem);
            fs::path stp_target = univ_dir / wide(file_stem + ".stp");
            UniversalExportItemResult sres =
                export_one_universal(ut.first, "step", stp_target, do_roundtrip, warnings);
            if (!sres.ok) {
                return ctx.err(sres.no_license ? "CAPABILITY_UNAVAILABLE" : "REGEN_FAILED",
                               "STEP export failed for " + ut.second + ": " + sres.error_msg,
                               "archive_universal_cad", static_cast<int>(sres.tk_code));
            }
            std::string stp_utf8 = utf8(sres.actual_file.wstring());
            step_files.push_back(stp_utf8);
            exported_files.push_back(stp_utf8);
            if (do_roundtrip && !sres.roundtrip.is_null()) {
                had_roundtrip = true;
                bool v = sres.roundtrip.value("verified", false);
                if (!v)
                    all_roundtrip_ok = false;
                J item = sres.roundtrip;
                item["format"] = "step";
                item["model_name"] = ut.second;
                item["file"] = stp_utf8;
                item["bytes"] = sres.bytes;
                rt_results.push_back(std::move(item));
            }

            // Parasolid .x_t (graceful soft-degrade on -40 NO_LICENSE)
            if (parasolid_avail) {
                ctx.set_stage("archive_export_parasolid_" + file_stem);
                fs::path xt_target = univ_dir / wide(file_stem + ".x_t");
                UniversalExportItemResult xres =
                    export_one_universal(ut.first, "parasolid", xt_target, do_roundtrip, warnings);
                if (xres.no_license) {
                    parasolid_avail = false;
                    warnings.push_back(
                        "Parasolid (.x_t) license unavailable (-40); delivered verified STEP AP214.");
                } else if (!xres.ok) {
                    warnings.push_back("Parasolid export failed for " + ut.second + ": " +
                                       xres.error_msg);
                } else {
                    std::string xt_utf8 = utf8(xres.actual_file.wstring());
                    xt_files.push_back(xt_utf8);
                    exported_files.push_back(xt_utf8);
                    if (do_roundtrip && !xres.roundtrip.is_null()) {
                        had_roundtrip = true;
                        bool v = xres.roundtrip.value("verified", false);
                        if (!v)
                            all_roundtrip_ok = false;
                        J item = xres.roundtrip;
                        item["format"] = "parasolid";
                        item["model_name"] = ut.second;
                        item["file"] = xt_utf8;
                        item["bytes"] = xres.bytes;
                        rt_results.push_back(std::move(item));
                    }
                }
            }
        }

        cleanup_creo_intf_logs(univ_dir);
        universal_json = {
            {"dir", utf8(univ_dir.wstring())},
            {"step_files", std::move(step_files)},
            {"parasolid_files", std::move(xt_files)},
            {"parasolid_available", parasolid_avail},
            {"roundtrip_results", std::move(rt_results)},
            {"all_roundtrip_verified", had_roundtrip ? J(all_roundtrip_ok) : J(nullptr)},
        };
    }

    // 6. 03_SLA_Prototype_STL: clamped high-precision SLA Binary STL (chord <= 0.015mm, angle <= 0.5)
    J sla_json = J::object();
    if (do_sla_stl) {
        ctx.set_stage("archive_sla_stl");
        fs::path sla_dir = out_root / L"03_SLA_Prototype_STL";
        fs::create_directories(sla_dir, ec);

        J stl_files = J::array();
        J stl_details = J::array();
        auto export_one_stl = [&](ProMdl m, const std::string &stem) {
            fs::path dst = sla_dir / wide(to_lower_ascii(stem) + ".stl");
            J det;
            std::string serr;
            if (write_sla_binary_stl_v2(ctx.session, m, dst, sla_chord, sla_angle, det, serr)) {
                std::string s = utf8(dst.wstring());
                stl_files.push_back(s);
                exported_files.push_back(s);
                det["file"] = s;
                det["model_name"] = stem;
                stl_details.push_back(std::move(det));
            } else {
                warnings.push_back("STL export failed for " + stem + ": " + serr);
            }
        };

        if (target_type == PRO_MDL_PART || (!do_parts_stl && target_type == PRO_MDL_ASSEMBLY)) {
            export_one_stl(target_mdl, target_name);
        } else {
            // Export unique leaf parts from BOM source assembly so dual-mode assemblies don't duplicate prints
            for (const auto &k : bom_order) {
                const auto &acc = bom_accum[k];
                export_one_stl(acc.mdl, acc.name);
            }
        }

        sla_json = {
            {"dir", utf8(sla_dir.wstring())},
            {"files", std::move(stl_files)},
            {"details", std::move(stl_details)},
            {"chord_height_mm", sla_chord},
            {"angle_control_deg", sla_angle},
        };
    }

    // 7. Build deduplicated precision BOM strictly from bom_mdl
    ctx.set_stage("archive_extract_bom");
    J bom_items = J::array();
    int total_instances = 0;
    double total_vol_mm3 = 0.0;

    for (const auto &k : bom_order) {
        const auto &acc = bom_accum[k];
        const FastSummaryResult &s = get_cached_summary(acc.mdl);
        std::string nreason;
        bool naming_ok = is_compliant_model_name(acc.name, nreason);
        bool acc_ok = (s.accuracy_type == "absolute") &&
                      (std::fabs(s.accuracy_mm - target_acc_mm) <= 1e-5);
        total_instances += acc.qty;
        total_vol_mm3 += s.volume_mm3 * static_cast<double>(acc.qty);

        std::string disk_rel;
        auto it_rel = archived_rel_by_key.find(k);
        if (it_rel != archived_rel_by_key.end())
            disk_rel = it_rel->second;

        bom_items.push_back({
            {"part_id", k},
            {"model_name", acc.name},
            {"model_type", "part"},
            {"qty_per_set", acc.qty},
            {"volume_mm3", round4(s.volume_mm3)},
            {"area_mm2", round4(s.area_mm2)},
            {"bbox_mm",
             J::array({round4(s.bbox_mm[0]), round4(s.bbox_mm[1]), round4(s.bbox_mm[2])})},
            {"accuracy_type", s.accuracy_type},
            {"accuracy_mm", round4(s.accuracy_mm)},
            {"accuracy_ok", acc_ok},
            {"external_refs_count", s.external_refs_count},
            {"naming_ok", naming_ok},
            {"disk_file", disk_rel},
        });
    }

    J bom_json = {
        {"source_assembly", get_mdl_name_utf8(bom_mdl)},
        {"source_ref", bom_source_ref},
        {"total_unique_parts", static_cast<int>(bom_order.size())},
        {"total_instances", total_instances},
        {"total_volume_mm3", round4(total_vol_mm3)},
        {"items", std::move(bom_items)},
    };

    J exp_arr = J::array();
    for (const auto &f : exported_files)
        exp_arr.push_back(f);
    J warn_arr = J::array();
    for (const auto &w : warnings)
        warn_arr.push_back(w);

    return ctx.ok({
        {"target", target},
        {"target_model_name", target_name},
        {"target_model_type", mdl_type_str(target_type)},
        {"output_dir", utf8(out_root.wstring())},
        {"skeleton_models", std::move(skeleton_models_json)},
        {"native_archive", std::move(native_archive_json)},
        {"universal_cad", std::move(universal_json)},
        {"sla_stl", std::move(sla_json)},
        {"bom", std::move(bom_json)},
        {"exported_files", std::move(exp_arr)},
        {"roundtrip_verified", had_roundtrip ? J(all_roundtrip_ok) : J(nullptr)},
        {"warnings", std::move(warn_arr)},
    });
}

// ============================================================================
// v2_probe_licenses / v2_setup_callback / v2_dispatch_request
// ============================================================================
J handle_v2_probe_licenses(JobContext &ctx, const J &req) {
    ctx.set_stage("probe_licenses");
    std::wstring sample = wide(req.value("sample_part_path", ""));
    std::wstring tmpl = wide(req.value("template_part_path", ""));
    J res = v2_run_license_probe(sample, tmpl);
    return ctx.ok(std::move(res));
}

J handle_v2_setup_callback(JobContext &ctx, const J &req) {
    ctx.set_stage("setup_callback");
    wchar_t exe_buf[MAX_PATH] = {};
    GetModuleFileNameW(nullptr, exe_buf, MAX_PATH);
    fs::path build_dir = fs::path(exe_buf).parent_path();

    ProToolkitDllHandle verified = nullptr;
    std::string cmd_name;
    J status = callback_runtime_status(build_dir, verified, cmd_name);

    std::string protkdat_line;
    fs::path snippet = build_dir / L"blend_callback.config.pro";
    if (fs::is_regular_file(snippet)) {
        std::ifstream in(snippet);
        std::getline(in, protkdat_line);
    }

    const std::string action = req.value("action", "status");
    const bool apply = req.value("apply", false) || action == "write_config";
    bool updated = false;
    std::string config_pro_path = req.value("config_pro_path", "");

    if (apply && !protkdat_line.empty() && !config_pro_path.empty()) {
        fs::path cfg(wide(config_pro_path));
        std::string existing;
        if (fs::is_regular_file(cfg)) {
            std::ifstream in(cfg, std::ios::binary);
            std::ostringstream ss;
            ss << in.rdbuf();
            existing = ss.str();
        }
        if (existing.find(protkdat_line) == std::string::npos) {
            std::ofstream out(cfg, std::ios::binary | std::ios::app);
            if (!out)
                return ctx.err("VALIDATION_ERROR",
                               "Cannot open config.pro for append: " + config_pro_path);
            if (!existing.empty() && existing.back() != '\n')
                out << "\n";
            out << protkdat_line << "\n";
            updated = true;
        }
    }

    return ctx.ok({
        {"readiness", status.value("readiness", "unknown")},
        {"reason", status.value("reason", "")},
        {"protkdat_line", protkdat_line},
        {"config_pro_path", config_pro_path},
        {"config_pro_updated", updated},
        {"requires_creo_restart", status.value("readiness", "") != "ready"},
        {"instruction",
         status.value("instruction",
                      "Merge protkdat line into config.pro and restart Creo once to activate.")},
        {"details", std::move(status)},
    });
}

J handle_v2_import(JobContext &ctx, const J &req) {
    ctx.set_stage("import_geometry");
    std::string src_str = req.value("source_path", req.value("file", req.value("path", "")));
    std::string target = req.value("target", "");
    std::string fmt = to_lower_ascii(req.value("format", ""));
    const std::string model_type_str = to_lower_ascii(req.value("model_type", "part"));
    const bool do_save = req.value("save", true);
    const bool do_verify_reload = req.value("verify_reload", true);
    const bool overwrite = req.value("overwrite", false);

    if (src_str.empty())
        return ctx.err("VALIDATION_ERROR", "source_path/file is required for v2_import");
    std::error_code ec;
    fs::path src_p(wide(src_str));
    if (!fs::is_regular_file(src_p, ec))
        return ctx.err("VALIDATION_ERROR", "Source file does not exist: " + src_str);
    src_p = fs::absolute(src_p, ec);

    if (fmt.empty()) {
        std::string ext = to_lower_ascii(utf8(src_p.extension().wstring()));
        if (ext == ".stp" || ext == ".step")
            fmt = "step";
        else if (ext == ".igs" || ext == ".iges")
            fmt = "iges";
        else if (ext == ".x_t" || ext == ".x_b" || ext == ".xmt_txt" || ext == ".xmt_bin")
            fmt = "parasolid";
        else if (ext == ".stl")
            fmt = "stl";
        else if (ext == ".3mf")
            fmt = "3mf";
    }
    ProIntfImportType itype = PRO_INTF_IMPORT_NONE;
    if (fmt == "step" || fmt == "stp")
        itype = PRO_INTF_IMPORT_STEP;
    else if (fmt == "iges" || fmt == "igs")
        itype = PRO_INTF_IMPORT_IGES;
    else if (fmt == "parasolid" || fmt == "x_t" || fmt == "x_b")
        itype = PRO_INTF_IMPORT_PARASOLID;
    else if (fmt == "stl")
        itype = PRO_INTF_IMPORT_STL;
    else if (fmt == "3mf")
        itype = PRO_INTF_IMPORT_3MF;
    if (itype == PRO_INTF_IMPORT_NONE)
        return ctx.err("VALIDATION_ERROR", "Unsupported v2_import format: " + fmt);

    if (target.empty())
        target = utf8(src_p.stem().wstring()) + (model_type_str == "assembly" ? ".asm" : ".prt");

    std::wstring raw_path, mname;
    ProMdlType mdl_type = PRO_MDL_PART;
    DaemonSessionState::parse_target_spec(target, raw_path, mname, mdl_type);
    if (model_type_str == "assembly")
        mdl_type = PRO_MDL_ASSEMBLY;
    if (mname.empty() || mname.size() >= PRO_MDLNAME_SIZE)
        return ctx.err("VALIDATION_ERROR", "Target model name exceeds Creo 31-char limit: " + utf8(mname));

    fs::path target_p(raw_path);
    fs::path out_dir;
    if (req.contains("work_dir") && req["work_dir"].is_string() &&
        !req["work_dir"].get<std::string>().empty()) {
        fs::path wd(wide(req["work_dir"].get<std::string>()));
        target_p = target_p.is_absolute() ? target_p : (wd / target_p);
        out_dir = target_p.parent_path();
    } else {
        out_dir = target_p.has_parent_path() ? target_p.parent_path() : src_p.parent_path();
    }
    fs::create_directories(out_dir, ec);
    out_dir = fs::absolute(out_dir, ec);

    ProMdlName mn = {};
    wcscpy_s(mn, PRO_MDLNAME_SIZE, mname.c_str());
    ProMdlfileType ftype = (mdl_type == PRO_MDL_ASSEMBLY) ? PRO_MDLFILE_ASSEMBLY : PRO_MDLFILE_PART;

    ProMdl existing = nullptr;
    if (ProMdlnameInit(mn, ftype, &existing) == PRO_TK_NO_ERROR && existing) {
        if (!overwrite) {
            return ctx.err("VALIDATION_ERROR",
                           "Model '" + utf8(mname) + "' already exists in session (pass overwrite=true).");
        }
        ctx.session.forget_loaded(existing);
        int wid = -1;
        if (ProMdlWindowGet(existing, &wid) == PRO_TK_NO_ERROR && wid >= 0)
            ProWindowDelete(wid);
        ProMdlErase(existing);
    }

    ProPath imp_path = {};
    if (src_p.wstring().size() >= PRO_PATH_SIZE)
        return ctx.err("VALIDATION_ERROR", "Source path exceeds PRO_PATH_SIZE.");
    wcscpy_s(imp_path, PRO_PATH_SIZE, src_p.wstring().c_str());

    ProMdl created = nullptr;
    ProError ierr = ProIntfimportModelWithOptionsMdlnameCreate(
        imp_path, nullptr, itype, mdl_type, PRO_IMPORTREP_MASTER, mn, nullptr, nullptr, &created);
    if (ierr != PRO_TK_NO_ERROR || !created) {
        return ctx.err("REGEN_FAILED",
                       "ProIntfimportModelWithOptionsMdlnameCreate failed (code=" +
                           std::to_string(static_cast<int>(ierr)) + ")",
                       "import_geometry", static_cast<int>(ierr));
    }

    FastSummaryResult pre_s = compute_fast_summary(created, &ctx.session);
    FastSummaryResult final_s = pre_s;
    std::wstring saved_disk;
    bool saved_reloaded = false;
    bool fp_matched = true;

    if (do_save) {
        ctx.set_stage("import_save");
        ScopedWorkDir wd_s(out_dir.wstring());
        ProPath dest = {};
        wcscpy_s(dest, PRO_PATH_SIZE, out_dir.wstring().c_str());
        ProError serr = ProMdlnameBackup(created, dest);
        if (serr != PRO_TK_NO_ERROR) {
            ProMdlErase(created);
            return ctx.err("REGEN_FAILED",
                           "Failed to save imported model (code=" +
                               std::to_string(static_cast<int>(serr)) + ")",
                           "import_save", static_cast<int>(serr));
        }
        saved_disk = DaemonSessionState::resolve_disk_file(
            (out_dir / (mname + (mdl_type == PRO_MDL_ASSEMBLY ? L".asm" : L".prt"))).wstring());
        if (do_verify_reload && !saved_disk.empty()) {
            ctx.set_stage("import_reload_verify");
            ctx.session.forget_loaded(created);
            ProMdlErase(created);
            created = nullptr;
            ProPath rp = {};
            wcscpy_s(rp, PRO_PATH_SIZE, saved_disk.c_str());
            ProError lerr = ProMdlFiletypeLoad(rp, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &created);
            if (lerr != PRO_TK_NO_ERROR || !created) {
                return ctx.err("REGEN_FAILED", "Reload verification of imported model failed",
                               "import_reload", static_cast<int>(lerr));
            }
            final_s = compute_fast_summary(created, &ctx.session);
            fp_matched = pre_s.fingerprint_matches(final_s);
            saved_reloaded = true;
        }
    }

    if (created && !ctx.session.is_daemon_loaded(created)) {
        ctx.session.loaded_lru.push_back(DaemonLoadedEntry{
            created, DaemonSessionState::to_upper(mname), mdl_type,
            saved_disk.empty() ? raw_path : saved_disk, ++ctx.session.access_seq});
        ctx.session.enforce_lru_cap(created);
    }

    return ctx.ok({
        {"model",
         {{"name", final_s.model_name},
          {"type", final_s.model_type},
          {"path", saved_disk.empty() ? final_s.origin_path : utf8(saved_disk)},
          {"state_hash", final_s.state_hash}}},
        {"source_path", utf8(src_p.wstring())},
        {"format", fmt},
        {"state_hash", final_s.state_hash},
        {"summary", final_s.to_summary_json()},
        {"fingerprint", final_s.to_fingerprint_json()},
        {"verified", {{"saved_reloaded", saved_reloaded}, {"fingerprint_matched", fp_matched}}},
    });
}

J v2_dispatch_request(DaemonSessionState &session, const J &req) {
    JobContext ctx(session, req);
    try {
        if (ctx.cmd == "v2_ping" || ctx.cmd == "ping")
            return handle_v2_ping(ctx, req);
        if (ctx.cmd == "v2_shutdown" ||
            (ctx.cmd == "v2_session" && req.value("action", "") == "shutdown")) {
            session.running = false;
            return ctx.ok({{"shutting_down", true}});
        }
        if (ctx.cmd == "health_probe")
            return session.ctrl_probe.snapshot();
        if (ctx.cmd == "v2_session")
            return handle_v2_session(ctx, req);
        if (ctx.cmd == "v2_fast_inspect")
            return handle_v2_fast_inspect(ctx, req);
        if (ctx.cmd == "v2_render")
            return handle_v2_render(ctx, req);
        if (ctx.cmd == "v2_exec_plan")
            return handle_v2_exec_plan(ctx, req);
        if (ctx.cmd == "v2_mirror_part")
            return handle_v2_mirror_part(ctx, req);
        if (ctx.cmd == "v2_split_bodies")
            return handle_v2_split_bodies(ctx, req);
        if (ctx.cmd == "v2_assemble")
            return handle_v2_assemble(ctx, req);
        if (ctx.cmd == "v2_dfm_audit")
            return handle_v2_dfm_audit(ctx, req);
        if (ctx.cmd == "v2_dfm_optimize_pull")
            return handle_v2_dfm_optimize_pull(ctx, req);
        if (ctx.cmd == "v2_skeleton_create")
            return handle_v2_skeleton_create(ctx, req);
        if (ctx.cmd == "v2_publish_geom")
            return handle_v2_publish_geom(ctx, req);
        if (ctx.cmd == "v2_copy_geom")
            return handle_v2_copy_geom(ctx, req);
        if (ctx.cmd == "v2_transform_sequence")
            return handle_v2_transform_sequence(ctx, req);
        if (ctx.cmd == "v2_simprep")
            return handle_v2_simprep(ctx, req);
        if (ctx.cmd == "v2_famtable")
            return handle_v2_famtable(ctx, req);
        if (ctx.cmd == "v2_exploded_view")
            return handle_v2_exploded_view(ctx, req);
        if (ctx.cmd == "v2_drawing")
            return handle_v2_drawing(ctx, req);
        if (ctx.cmd == "v2_export")
            return handle_v2_export(ctx, req);
        if (ctx.cmd == "v2_import")
            return handle_v2_import(ctx, req);
        if (ctx.cmd == "v2_batch_exec")
            return handle_v2_batch_exec(ctx, req);
        if (ctx.cmd == "v2_batch_dfm")
            return handle_v2_batch_dfm(ctx, req);
        if (ctx.cmd == "v2_batch_inspect")
            return handle_v2_batch_inspect(ctx, req);
        if (ctx.cmd == "v2_factory_archive")
            return handle_v2_factory_archive(ctx, req);
        if (ctx.cmd == "v2_probe_licenses")
            return handle_v2_probe_licenses(ctx, req);
        if (ctx.cmd == "v2_setup_callback")
            return handle_v2_setup_callback(ctx, req);
        return ctx.err("VALIDATION_ERROR", "Unknown v2 command: " + ctx.cmd);
    } catch (const std::exception &ex) {
        return ctx.err("REGEN_FAILED", ex.what(), ctx.cmd);
    } catch (ProError perr) {
        return ctx.err("REGEN_FAILED",
                       "Creo Toolkit error code: " + std::to_string(static_cast<int>(perr)),
                       ctx.cmd, static_cast<int>(perr));
    }
}

} // namespace creov2
