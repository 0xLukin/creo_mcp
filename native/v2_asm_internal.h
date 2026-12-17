#pragma once
// v2_asm_internal.h - Shared internal declarations between v2_assemble.cpp and v2_kinematics.cpp.
#include "v2_context.h"
#include <ProAsmcomp.h>
#include <ProAsmcomppath.h>
#include <ProFit.h>

#include <algorithm>
#include <map>
#include <string>
#include <vector>

namespace creov2 {
namespace asm_detail {

struct LeafInstance {
    std::string instance_name;
    std::string model_name;
    std::string model_type;
    ProMdl mdl = nullptr;
    std::vector<int> comp_id_path;
    ProMatrix world_trf = {};
    double world_bbox_min[3] = {0, 0, 0};
    double world_bbox_max[3] = {0, 0, 0};
    bool bbox_valid = false;
};

struct WalkCtx {
    ProSolid root_asm = nullptr;
    double root_mm_scale = 1.0;
    std::vector<int> cur_path;
    std::vector<LeafInstance> *leaves = nullptr;
    std::map<std::string, int> *bom_counts = nullptr;
    std::map<std::string, std::string> *bom_types = nullptr;
    std::map<std::string, std::vector<int>> *alias_paths = nullptr;
    std::string cur_prefix;
    bool collect_geom = true;
};

struct AllowlistRule {
    std::string a_upper;
    std::string b_upper;
    double max_vol_mm3 = 0.15;
    std::string reason;
};

// Enumerate all open Creo GUI window IDs sorted ascending (lowest ID is typically base window 0).
inline std::vector<int> list_open_windows() {
    std::vector<int> wids;
    auto cb = [](int wid, ProAppData data) -> ProError {
        if (wid >= 0)
            static_cast<std::vector<int> *>(data)->push_back(wid);
        return PRO_TK_NO_ERROR;
    };
    ProWindowsVisit(cb, &wids);
    std::sort(wids.begin(), wids.end());
    wids.erase(std::unique(wids.begin(), wids.end()), wids.end());
    return wids;
}

// Helper: check whether a Creo window is currently displaying a PRO_MDL_DRAWING.
// Creo 12.4 binds MT Draw toolbars (uitools_sh) to Drawing object windows and crashes with
// EXCEPTION_ACCESS_VIOLATION if ProWindowDelete destroys a drawing window synchronously!
inline bool is_drawing_window(int win_id) {
    if (win_id < 0)
        return false;
    ProMdl wmdl = nullptr;
    if (ProWindowMdlGet(win_id, &wmdl) == PRO_TK_NO_ERROR && wmdl) {
        ProMdlType wmt = PRO_MDL_PART;
        if (ProMdlTypeGet(wmdl, &wmt) == PRO_TK_NO_ERROR && wmt == PRO_MDL_DRAWING)
            return true;
    }
    return false;
}

// Find a surviving non-drawing window (preferring `prefer_win`, excluding `exclude_win`).
// Prevents restoring ProWindowCurrentSet onto an idle PRO_MDL_DRAWING window before/after
// deleting a 3D BareWindow (which triggers Creo 12.4 uitools_sh AV during ODUI/window teardown).
inline int find_non_drawing_window(int prefer_win = -1, int exclude_win = -1) {
    std::vector<int> wids = list_open_windows();
    if (prefer_win >= 0 && prefer_win != exclude_win && !is_drawing_window(prefer_win) &&
        std::find(wids.begin(), wids.end(), prefer_win) != wids.end()) {
        return prefer_win;
    }
    for (int w : wids) {
        if (w != exclude_win && !is_drawing_window(w))
            return w;
    }
    return -1;
}

// Safely delete a Creo window: per ProWindows.h, ProWindowDelete returns PRO_TK_BAD_CONTEXT
// if target_win is currently active, and deleting the sole base window or a PRO_MDL_DRAWING
// window synchronously must be avoided (uitools_sh AV protection).
// Always switches ProWindowCurrentSet to a surviving NON-DRAWING fallback window BEFORE ProWindowDelete!
inline bool safe_delete_window(int target_win, int prefer_fallback_win = -1) {
    if (target_win < 0)
        return false;
    if (is_drawing_window(target_win)) {
        ProWindowClear(target_win);
        return false; // NEVER synchronously ProWindowDelete a Drawing window (prevents uitools_sh AV)
    }
    std::vector<int> wids = list_open_windows();
    if (wids.size() <= 1)
        return false; // Never delete the sole remaining base window
    if (std::find(wids.begin(), wids.end(), target_win) == wids.end())
        return false;
    const int base_win = wids.front();
    if (target_win == base_win && base_win == 0)
        return false; // Protect Creo's primary base window

    int fallback = find_non_drawing_window(prefer_fallback_win, target_win);
    if (fallback < 0) {
        for (int w : wids) {
            if (w != target_win) {
                fallback = w;
                break;
            }
        }
    }
    if (fallback < 0)
        return false;

    int cur = -1;
    ProWindowCurrentGet(&cur);
    if (cur == target_win || cur < 0) {
        if (ProWindowCurrentSet(fallback) != PRO_TK_NO_ERROR)
            return false;
    }
    ProError derr = ProWindowDelete(target_win);
    return derr == PRO_TK_NO_ERROR;
}

// Self-healing window pool guard before calling ProObjectwindowMdlnameCreate / ProBarewindowMdlnameCreate:
// Creo 12.4 enforces a hard open-window ceiling (~18) above which window creation blocks indefinitely
// on a modal warning dialog ("Too many open windows").
// Whenever open windows >= max_allowed, safely closes idle non-base non-drawing windows down to target_keep.
inline int prune_excess_windows_before_create(int keep_win = -1, int max_allowed = 8,
                                              int target_keep = 3) {
    std::vector<int> wids = list_open_windows();
    if (static_cast<int>(wids.size()) < max_allowed)
        return 0;

    const int base_win = wids.front();
    int safe_cur = find_non_drawing_window(keep_win);
    if (safe_cur < 0)
        safe_cur = base_win;

    int cur = -1;
    ProWindowCurrentGet(&cur);
    if (cur != safe_cur)
        ProWindowCurrentSet(safe_cur);

    int remaining = static_cast<int>(wids.size());
    int closed = 0;
    for (auto it = wids.rbegin(); it != wids.rend() && remaining > target_keep; ++it) {
        const int wid = *it;
        if (wid == base_win || wid == keep_win || wid == safe_cur || is_drawing_window(wid))
            continue;
        if (ProWindowDelete(wid) == PRO_TK_NO_ERROR) {
            --remaining;
            ++closed;
        }
    }
    return closed;
}

// Lightweight RAII window context guard so ProFitGlobalinterferenceCompute / ProFitInterferenceCompute
// never suffer silent misses when a prior v2_render call switched/closed GUI windows.
// Uses ProBarewindowMdlnameCreate (no ModelTree Dock / Ribbon / Palette) and avoids async
// ProWindowActivate calls so ProWindowDelete never triggers Creo 12.4 MainTreeTabLay / dbg_err_crash UAF!
struct ScopedAsmFitWindow {
    int win_id = -1;
    int prev_win = -1;
    bool created_new = false;
    bool switched = false;

    void ensure(ProMdl asm_mdl) {
        if (!asm_mdl)
            return;
        prev_win = -1;
        ProWindowCurrentGet(&prev_win);
        prev_win = find_non_drawing_window(prev_win);
        int existing = -1;
        if (ProMdlWindowGet(asm_mdl, &existing) == PRO_TK_NO_ERROR && existing >= 0) {
            win_id = existing;
            created_new = false;
            if (existing != prev_win) {
                if (ProWindowCurrentSet(existing) == PRO_TK_NO_ERROR)
                    switched = true;
            }
            return;
        }
        ProMdlName mn = {};
        if (ProMdlMdlnameGet(asm_mdl, mn) != PRO_TK_NO_ERROR || !mn[0])
            return;
        prune_excess_windows_before_create(prev_win);
        int new_wid = -1;
        ProError werr = ProBarewindowMdlnameCreate(mn, PRO_ASSEMBLY, &new_wid);
        if (werr != PRO_TK_NO_ERROR || new_wid < 0) {
            new_wid = -1;
            werr = ProObjectwindowMdlnameCreate(mn, PRO_ASSEMBLY, &new_wid);
        }
        if (werr == PRO_TK_NO_ERROR && new_wid >= 0) {
            win_id = new_wid;
            created_new = (new_wid != prev_win);
            switched = true;
            ProWindowCurrentSet(win_id);
            ProMdlDisplay(asm_mdl);
        }
    }

    void release() {
        const int closed_id = win_id;
        const int restore_win = prev_win;
        const bool should_del = (created_new && closed_id >= 0 && closed_id != restore_win);
        // MUST switch away from closed_id BEFORE ProWindowDelete (otherwise PRO_TK_BAD_CONTEXT!)
        if (switched && restore_win >= 0 && restore_win != closed_id) {
            ProWindowCurrentSet(restore_win);
        }
        if (should_del) {
            safe_delete_window(closed_id, restore_win);
        }
        created_new = false;
        switched = false;
        prev_win = -1;
        win_id = -1;
    }

    ~ScopedAsmFitWindow() {
        release();
    }
};

struct ExactInterfPair {
    size_t leaf_i = 0;
    size_t leaf_j = 0;
    std::string part_1;
    std::string instance_1;
    std::vector<int> path_1;
    std::string part_2;
    std::string instance_2;
    std::vector<int> path_2;
    double volume_mm3 = 0.0;
    int status_kind = 0; // 0=penetrating, 1=boolean_error, 2=touching
    int volume_error_code = 0;
};

// Hard safety guard: verify a ProSelection belongs strictly to expected_asm_mdl (zero crosstalk!).
inline bool verify_interference_sel_owner(ProSelection sel, ProMdl expected_asm_mdl) {
    if (!sel || !expected_asm_mdl)
        return false;
    ProAsmcomppath cp = {};
    if (ProSelectionAsmcomppathGet(sel, &cp) != PRO_TK_NO_ERROR)
        return false;
    return cp.owner == static_cast<ProSolid>(expected_asm_mdl);
}

// Implemented in v2_assemble.cpp
std::string to_upper_ascii(const std::string &s);
double get_asm_mm_scale(DaemonSessionState &session, ProMdl mdl);
void set_identity_matrix(ProMatrix m);
void walk_assembly_recursive(WalkCtx &wctx, ProMdl cur_asm, const std::string &prefix);
int find_datum_plane_sid(ProMdl mdl, const std::string &spec);
bool resolve_asm_component_target(ProSolid root_asm, const J &cdef,
                                  const std::map<std::string, std::vector<int>> &alias_paths,
                                  ProMdl &out_mdl, std::vector<int> &out_path,
                                  std::string &out_err);
ProError resolve_constraint_selection(DaemonSessionState &session, ProSolid root_asm,
                                      ProMdl target_mdl, const std::vector<int> &comp_path_ids,
                                      const J &ref_spec, ProSelection &out_sel,
                                      ProDatumside &out_side, std::string &out_err);
std::vector<AllowlistRule> parse_allowlist(const J &req);
// Zero-crosstalk exact B-Rep assembly interference engine (explicit ProAsmcomppath ProSelections
// + AABB broad-phase + ProFitInterferenceCompute; 100% immune to Creo active-window crosstalk!).
void compute_assembly_interference_exact(
    ProMdl asm_mdl, double mm_scale, const std::vector<LeafInstance> &leaves,
    std::vector<ExactInterfPair> &out_pairs,
    std::set<std::pair<size_t, size_t>> *out_interf_leaf_pairs = nullptr,
    bool include_touching = false);
void compute_assembly_interference_exact_for_asm(
    ProMdl asm_mdl, double mm_scale, std::vector<ExactInterfPair> &out_pairs,
    bool include_touching = false);
void evaluate_interference_and_clearance(ProMdl asm_mdl, double mm_scale,
                                         const std::vector<LeafInstance> &leaves,
                                         const std::vector<AllowlistRule> &allow_rules,
                                         bool check_interf, bool compute_clr,
                                         J &out_interference, J &out_clearances,
                                         double &out_min_clearance_mm,
                                         double clearance_max_dist_mm = 10.0);

// Implemented in v2_kinematics.cpp
ProError apply_kinematic_joint(DaemonSessionState &session, ProSolid asm_solid, ProMdl child_mdl,
                               ProAsmcomp &comp, const J &joint_spec, double mm_scale,
                               const std::map<std::string, std::vector<int>> &alias_paths,
                               std::string &out_err);

bool execute_snapshot_action(ProMdl asm_mdl, const J &act, double mm_scale,
                             const std::map<std::string, std::vector<int>> &alias_paths,
                             J &out_snapshot_names, std::string &out_err);

bool execute_kinematic_sweep(DaemonSessionState &session, ProMdl asm_mdl, double mm_scale,
                             const J &sweep_spec, const std::vector<AllowlistRule> &allow_rules,
                             const std::map<std::string, std::vector<int>> &alias_paths,
                             J &out_sweep_report, J &out_snapshots_created, std::string &out_err);

bool execute_transform_sequence(DaemonSessionState &session, ProMdl asm_mdl, double mm_scale,
                                const J &seq_spec, const std::vector<AllowlistRule> &allow_rules,
                                const std::map<std::string, std::vector<int>> &alias_paths,
                                J &out_report, std::string &out_err);

} // namespace asm_detail
} // namespace creov2
