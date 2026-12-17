// v2_render.cpp - GUI capability check, 6-view orthogonal rendering, and zero-pollution
// true 3D planar cross-section rendering via ProXSectionPlanarCreate + ProMdlCombStateCreate/Activate.
#include "pch.h"
#include "v2_phase3_api.h"
#include "v2_asm_internal.h"
#include "preview.h"
#include <ProAssembly.h>
#include <ProAsmcomp.h>
#include <ProAsmcomppath.h>
#include <ProColor.h>
#include <ProExpldstate.h>
#include <ProSkeleton.h>
#include <ProXsec.h>
#include <ProCombstate.h>
#include <ProDtmPln.h>
#include <ProWindows.h>
#include <ProView.h>
#include <objbase.h>
#include <wincodec.h>

#pragma comment(lib, "ole32.lib")
#pragma comment(lib, "oleaut32.lib")
#pragma comment(lib, "windowscodecs.lib")

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <map>
#include <set>

namespace creov2 {

namespace {

std::wstring strip_name_ext_upper(std::wstring s) {
    s = DaemonSessionState::to_upper(DaemonSessionState::strip_creo_version(s));
    size_t slash = s.find_last_of(L"\\/");
    if (slash != std::wstring::npos)
        s = s.substr(slash + 1);
    if (s.size() >= 4 && (s.substr(s.size() - 4) == L".PRT" || s.substr(s.size() - 4) == L".ASM"))
        s = s.substr(0, s.size() - 4);
    return s;
}

struct XsecExcludeCollector {
    ProSolid root_asm = nullptr;
    const std::set<std::wstring> *exclude_upper = nullptr;
    std::vector<int> cur_path;
    std::vector<ProSelection> selections;
};

ProError collect_xsec_exclude_cb(ProFeature *f, ProError st, ProAppData data) {
    if (st != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    auto *ctx = static_cast<XsecExcludeCollector *>(data);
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
    if (ctx->cur_path.size() >= PRO_MAX_ASSEM_LEVEL)
        return PRO_TK_NO_ERROR;
    ctx->cur_path.push_back(f->id);

    ProMdlName cmn = {};
    std::wstring mname_up;
    if (ProMdlMdlnameGet(child, cmn) == PRO_TK_NO_ERROR)
        mname_up = strip_name_ext_upper(cmn);

    ProName fname = {};
    std::wstring iname_up;
    if (ProModelitemNameGet(f, fname) == PRO_TK_NO_ERROR && fname[0])
        iname_up = strip_name_ext_upper(fname);

    bool matched = (!mname_up.empty() && ctx->exclude_upper->count(mname_up) > 0) ||
                   (!iname_up.empty() && ctx->exclude_upper->count(iname_up) > 0);

    ProMdlType ctype = PRO_MDL_PART;
    ProMdlTypeGet(child, &ctype);
    if (matched) {
        ProIdTable id_tab = {};
        int depth = static_cast<int>(ctx->cur_path.size());
        for (int i = 0; i < depth; ++i)
            id_tab[i] = ctx->cur_path[static_cast<size_t>(i)];
        ProAsmcomppath cpath = {};
        ProModelitem mi = {};
        ProSelection sel = nullptr;
        if (ProAsmcomppathInit(ctx->root_asm, id_tab, depth, &cpath) == PRO_TK_NO_ERROR &&
            ProMdlToModelitem(child, &mi) == PRO_TK_NO_ERROR &&
            ProSelectionAlloc(&cpath, &mi, &sel) == PRO_TK_NO_ERROR && sel) {
            ctx->selections.push_back(sel);
        }
    } else if (ctype == PRO_MDL_ASSEMBLY) {
        ProSolidFeatVisit(static_cast<ProSolid>(child), collect_xsec_exclude_cb, nullptr, ctx);
    }

    ctx->cur_path.pop_back();
    return PRO_TK_NO_ERROR;
}

void build_view_matrix(const double eye_in[3], const double up_in[3], ProMatrix out) {
    auto norm3 = [](double v[3]) {
        double l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        if (l > 1e-12) {
            v[0] /= l;
            v[1] /= l;
            v[2] /= l;
        }
    };
    double eye[3] = {eye_in[0], eye_in[1], eye_in[2]};
    double up[3] = {up_in[0], up_in[1], up_in[2]};
    norm3(eye);
    // right = up x eye
    double right[3] = {up[1] * eye[2] - up[2] * eye[1], up[2] * eye[0] - up[0] * eye[2],
                       up[0] * eye[1] - up[1] * eye[0]};
    double rl = std::sqrt(right[0] * right[0] + right[1] * right[1] + right[2] * right[2]);
    if (rl < 1e-6) {
        // Fallback up vector if parallel to eye
        double alt_up[3] = {0, 0, 1};
        right[0] = alt_up[1] * eye[2] - alt_up[2] * eye[1];
        right[1] = alt_up[2] * eye[0] - alt_up[0] * eye[2];
        right[2] = alt_up[0] * eye[1] - alt_up[1] * eye[0];
    }
    norm3(right);
    // Re-orthogonalize up = eye x right
    double true_up[3] = {eye[1] * right[2] - eye[2] * right[1],
                         eye[2] * right[0] - eye[0] * right[2],
                         eye[0] * right[1] - eye[1] * right[0]};
    norm3(true_up);

    // Creo ProViewMatrixSet uses column vectors: col0=+ScreenX, col1=+ScreenY, col2=+ScreenZ(eye)
    memset(out, 0, sizeof(ProMatrix));
    for (int r = 0; r < 3; ++r) {
        out[r][0] = right[r];
        out[r][1] = true_up[r];
        out[r][2] = eye[r];
    }
    out[3][3] = 1.0;
}

bool named_view_matrix(const std::string &name, ProMatrix out) {
    if (name == "iso" || name == "isometric") {
        memcpy(out, preview_isometric_view, sizeof(ProMatrix));
        return true;
    }
    if (name == "front") {
        const double eye[3] = {0, 0, 1}, up[3] = {0, 1, 0};
        build_view_matrix(eye, up, out);
        return true;
    }
    if (name == "back") {
        const double eye[3] = {0, 0, -1}, up[3] = {0, 1, 0};
        build_view_matrix(eye, up, out);
        return true;
    }
    if (name == "right") {
        const double eye[3] = {1, 0, 0}, up[3] = {0, 1, 0};
        build_view_matrix(eye, up, out);
        return true;
    }
    if (name == "left") {
        const double eye[3] = {-1, 0, 0}, up[3] = {0, 1, 0};
        build_view_matrix(eye, up, out);
        return true;
    }
    if (name == "top") {
        const double eye[3] = {0, 1, 0}, up[3] = {0, 0, -1};
        build_view_matrix(eye, up, out);
        return true;
    }
    if (name == "bottom") {
        const double eye[3] = {0, -1, 0}, up[3] = {0, 0, 1};
        build_view_matrix(eye, up, out);
        return true;
    }
    return false;
}

struct ScopedInstantViewGuard {
    std::wstring prev_max_time;
    std::wstring prev_min_steps;
    bool has_max_time = false;
    bool has_min_steps = false;

    ScopedInstantViewGuard() {
        ProName k1 = L"MAX_ANIMATION_TIME";
        ProPath v1 = {};
        if (ProConfigoptionGet(k1, v1) == PRO_TK_NO_ERROR) {
            prev_max_time = v1;
            has_max_time = true;
            ProPath z = L"0.0";
            ProConfigoptSet(k1, z);
        }
        ProName k2 = L"MIN_ANIMATION_STEPS";
        ProPath v2 = {};
        if (ProConfigoptionGet(k2, v2) == PRO_TK_NO_ERROR) {
            prev_min_steps = v2;
            has_min_steps = true;
            ProPath one = L"1";
            ProConfigoptSet(k2, one);
        }
    }

    ~ScopedInstantViewGuard() {
        if (has_max_time) {
            ProName k1 = L"MAX_ANIMATION_TIME";
            ProPath v1 = {};
            wcscpy_s(v1, PRO_PATH_SIZE, prev_max_time.c_str());
            ProConfigoptSet(k1, v1);
        }
        if (has_min_steps) {
            ProName k2 = L"MIN_ANIMATION_STEPS";
            ProPath v2 = {};
            wcscpy_s(v2, PRO_PATH_SIZE, prev_min_steps.c_str());
            ProConfigoptSet(k2, v2);
        }
    }
};

struct ScopedRenderWindow {
    int win_id = -1;
    int prev_win = -1;
    bool created_new = false;

    bool bind(ProMdl mdl, std::string &err_out, ProError &code_out) {
        ProWindowCurrentGet(&prev_win);
        // Never restore focus back onto a PRO_MDL_DRAWING window after a 3D render/section session;
        // pick a non-drawing surviving window (base window) as restore target to avoid uitools_sh AV.
        prev_win = asm_detail::find_non_drawing_window(prev_win);
        int existing = -1;
        if (ProMdlWindowGet(mdl, &existing) == PRO_TK_NO_ERROR && existing >= 0) {
            win_id = existing;
            created_new = false;
        } else {
            asm_detail::prune_excess_windows_before_create(prev_win);
            ProMdlName mn = {};
            ProMdlMdlnameGet(mdl, mn);
            ProMdlType mt = PRO_MDL_PART;
            ProMdlTypeGet(mdl, &mt);
            ProType ptype = (mt == PRO_MDL_ASSEMBLY)  ? PRO_ASSEMBLY
                            : (mt == PRO_MDL_DRAWING) ? PRO_DRAWING
                                                      : PRO_PART;
            // Prefer ProBarewindowMdlnameCreate (no ModelTree Dock / Ribbon / Palette) so closing
            // temporary render windows never triggers Creo 12.4 MainTreeTabLay / dbg_err_crash UAF.
            code_out = ProBarewindowMdlnameCreate(mn, ptype, &win_id);
            if (code_out != PRO_TK_NO_ERROR || win_id < 0) {
                win_id = -1;
                code_out = ProObjectwindowMdlnameCreate(mn, ptype, &win_id);
            }
            if (code_out != PRO_TK_NO_ERROR || win_id < 0) {
                err_out = "ProBarewindowMdlnameCreate/ProObjectwindowMdlnameCreate failed (no GUI session? code=" +
                          std::to_string(static_cast<int>(code_out)) + ")";
                return false;
            }
            // Never mark as newly deletable if Creo reused the existing base window (win_id == prev_win)
            created_new = (win_id != prev_win);
        }
        code_out = ProWindowCurrentSet(win_id);
        if (code_out != PRO_TK_NO_ERROR) {
            err_out = "ProWindowCurrentSet failed";
            return false;
        }
        code_out = ProMdlDisplay(mdl);
        if (code_out != PRO_TK_NO_ERROR) {
            err_out = "ProMdlDisplay failed (no GUI session? code=" +
                      std::to_string(static_cast<int>(code_out)) + ")";
            return false;
        }
        return true;
    }

    void close() {
        const int closed_id = win_id;
        const int restore_win = prev_win;
        const bool should_del = (created_new && closed_id >= 0 && closed_id != restore_win);
        // MUST switch ProWindowCurrentSet away from closed_id BEFORE ProWindowDelete;
        // omit async ProWindowActivate so Creo UI queue never references a deleted window.
        if (restore_win >= 0 && restore_win != closed_id) {
            ProWindowCurrentSet(restore_win);
        }
        if (should_del) {
            asm_detail::safe_delete_window(closed_id, restore_win);
        }
        win_id = -1;
        prev_win = -1;
        created_new = false;
    }

    ~ScopedRenderWindow() {
        close();
    }
};

struct DatumPlaneInfo {
    int feat_id = -1;
    int surf_id = -1;
    std::string name;
    double normal[3] = {0, 0, 0};
    double origin[3] = {0, 0, 0};
};

ProError collect_datum_surf_cb(ProGeomitem *gi, ProError status, ProAppData data) {
    if (status != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    if (gi->type == PRO_SURFACE) {
        *static_cast<int *>(data) = gi->id;
        return PRO_TK_USER_ABORT;
    }
    return PRO_TK_NO_ERROR;
}

struct DatumCollectCtx {
    ProMdl mdl = nullptr;
    std::vector<DatumPlaneInfo> planes;
};

ProError collect_datum_feat_cb(ProFeature *f, ProError status, ProAppData data) {
    if (status != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    auto *ctx = static_cast<DatumCollectCtx *>(data);
    ProFeattype ft = PRO_FEAT_FIRST_FEAT;
    ProFeatStatus fs = PRO_FEAT_INVALID;
    if (ProFeatureTypeGet(f, &ft) != PRO_TK_NO_ERROR ||
        ProFeatureStatusGet(f, &fs) != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    if (ft != PRO_FEAT_DATUM || fs != PRO_FEAT_ACTIVE)
        return PRO_TK_NO_ERROR;
    int sid = -1;
    ProFeatureGeomitemVisit(f, PRO_SURFACE, collect_datum_surf_cb, nullptr, &sid);
    if (sid < 0)
        return PRO_TK_NO_ERROR;
    ProSurface surf = nullptr;
    if (ProSurfaceInit(static_cast<ProSolid>(ctx->mdl), sid, &surf) != PRO_TK_NO_ERROR || !surf)
        return PRO_TK_NO_ERROR;
    ProGeomitemdata *gd = nullptr;
    if (ProSurfaceDataGet(surf, &gd) == PRO_TK_NO_ERROR && gd && gd->data.p_surface_data &&
        gd->data.p_surface_data->type == PRO_SRF_PLANE) {
        DatumPlaneInfo info;
        info.feat_id = f->id;
        info.surf_id = sid;
        ProName fn = {};
        if (ProModelitemNameGet(f, fn) == PRO_TK_NO_ERROR)
            info.name = utf8(fn);
        const auto &pl = gd->data.p_surface_data->srf_shape.plane;
        const double orient_sign =
            (gd->data.p_surface_data->orient == PRO_SURF_ORIENT_IN) ? -1.0 : 1.0;
        double nlen = std::sqrt(pl.e3[0] * pl.e3[0] + pl.e3[1] * pl.e3[1] + pl.e3[2] * pl.e3[2]);
        if (nlen > 1e-9) {
            for (int k = 0; k < 3; ++k) {
                info.normal[k] = (pl.e3[k] / nlen) * orient_sign;
                info.origin[k] = pl.origin[k];
            }
            ctx->planes.push_back(std::move(info));
        }
    }
    if (gd)
        ProGeomitemdataFree(&gd);
    return PRO_TK_NO_ERROR;
}

// Create an offset datum plane from an existing parallel datum plane in `mdl`.
// Returns surface_id >= 0 on success and populates out_created_feat_id.
int create_temp_offset_plane(ProMdl mdl, int base_surf_id, double offset_native,
                             const wchar_t *feat_name, int &out_created_feat_id) {
    out_created_feat_id = -1;
    ProElement root = nullptr;
    ProElementAlloc(PRO_E_FEATURE_TREE, &root);

    auto add = [](ProElement parent, ProElemId id) -> ProElement {
        ProElement e = nullptr;
        ProElementAlloc(id, &e);
        if (parent && e) ProElemtreeElementAdd(parent, nullptr, e);
        return e;
    };
    ProElement ft = add(root, PRO_E_FEATURE_TYPE);
    ProElementIntegerSet(ft, PRO_FEAT_DATUM);
    ProElement nm = add(root, PRO_E_STD_FEATURE_NAME);
    ProElementWstringSet(nm, const_cast<wchar_t *>(feat_name));

    ProElement constrs = add(root, PRO_E_DTMPLN_CONSTRAINTS);
    ProElement c = add(constrs, PRO_E_DTMPLN_CONSTRAINT);
    ProElement ct = add(c, PRO_E_DTMPLN_CONSTR_TYPE);
    ProElementIntegerSet(ct, PRO_DTMPLN_OFFS);

    ProModelitem ref_mi = {};
    ProModelitemInit(mdl, base_surf_id, PRO_SURFACE, &ref_mi);
    ProSelection ref_sel = nullptr;
    ProSelectionAlloc(nullptr, &ref_mi, &ref_sel);
    ProReference ref = nullptr;
    ProSelectionToReference(ref_sel, &ref);
    ProElement cr = add(c, PRO_E_DTMPLN_CONSTR_REF);
    ProElementReferenceSet(cr, ref);
    if (ref) ProReferenceFree(ref);
    if (ref_sel) ProSelectionFree(&ref_sel);

    ProElement co = add(c, PRO_E_DTMPLN_CONSTR_REF_OFFSET);
    ProElementDoubleSet(co, offset_native);

    ProModelitem mdl_mi = {};
    ProMdlToModelitem(mdl, &mdl_mi);
    ProSelection mdl_sel = nullptr;
    ProSelectionAlloc(nullptr, &mdl_mi, &mdl_sel);

    ProFeatureCreateOptions *opts = nullptr;
    ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, reinterpret_cast<ProArray *>(&opts));
    opts[0] = PRO_FEAT_CR_NO_OPTS;
    ProFeature feat = {};
    ProErrorlist errs = {};
    ProError err =
        ProFeatureWithoptionsCreate(mdl_sel, root, opts, PRO_REGEN_NO_FLAGS, &feat, &errs);
    ProArrayFree(reinterpret_cast<ProArray *>(&opts));
    ProSelectionFree(&mdl_sel);
    ProElementFree(&root);

    if (err != PRO_TK_NO_ERROR)
        return -1;
    out_created_feat_id = feat.id;
    int sid = -1;
    ProFeatureGeomitemVisit(&feat, PRO_SURFACE, collect_datum_surf_cb, nullptr, &sid);
    return sid;
}

struct ScopedCleanRenderDisplayGuard {
    struct SavedOpt {
        std::wstring key;
        std::wstring prev;
    };
    std::vector<SavedOpt> saved;
    bool armed = false;

    void hide(ProMdl model, int win_id = -1) {
        if (armed || !model)
            return;
        ProMdlType mt = PRO_MDL_UNUSED;
        if (ProMdlTypeGet(model, &mt) != PRO_TK_NO_ERROR ||
            (mt != PRO_MDL_PART && mt != PRO_MDL_ASSEMBLY))
            return;

        // Hide both legacy Pro/E aliases and modern Creo 12 datum/tag/annotation/spin-center options.
        // Every option is read first via ProConfigoptionGet so it is 100% restored on scope exit.
        static const wchar_t *kHideOpts[] = {
            L"DATUM_DISPLAY",
            L"AXIS_DISPLAY",
            L"DATUM_POINT_DISPLAY",
            L"DISPLAY_COORDINATE_SYS",
            L"DISPLAY_PLANES",
            L"DISPLAY_PLANE_TAGS",
            L"DISPLAY_AXES",
            L"DISPLAY_AXIS_TAGS",
            L"DISPLAY_POINTS",
            L"DISPLAY_POINT_TAGS",
            L"DISPLAY_COORD_SYS",
            L"DISPLAY_COORD_SYS_TAGS",
            L"DISPLAY_ANNOTATIONS",
            L"DISPLAY_ALL_DIMS",
            L"SPIN_CENTER_DISPLAY",
            L"DISPLAY_COMBINED_VIEWS",
        };
        for (const wchar_t *opt_name : kHideOpts) {
            ProName k = {};
            wcscpy_s(k, PRO_NAME_SIZE, opt_name);
            ProPath cur_val = {};
            if (ProConfigoptionGet(k, cur_val) != PRO_TK_NO_ERROR)
                continue;
            ProPath no_val = {};
            wcscpy_s(no_val, PRO_PATH_SIZE, L"no");
            if (ProConfigoptSet(k, no_val) == PRO_TK_NO_ERROR) {
                saved.push_back({opt_name, cur_val});
                armed = true;
            }
        }
        if (armed && win_id >= 0) {
            ProWindowRepaint(win_id);
        }
    }

    void restore() {
        if (!armed)
            return;
        armed = false;
        for (auto it = saved.rbegin(); it != saved.rend(); ++it) {
            ProName k = {};
            ProPath v = {};
            wcscpy_s(k, PRO_NAME_SIZE, it->key.c_str());
            wcscpy_s(v, PRO_PATH_SIZE, it->prev.c_str());
            ProConfigoptSet(k, v);
        }
        saved.clear();
    }

    ~ScopedCleanRenderDisplayGuard() {
        restore();
    }
};

// Temporarily matches system text/dimmed/halftone HUD color channels to the current
// graphics background during 3D captures so Creo's lower-left viewport status labels
// (e.g. "横截面: V2XSEC_1", view orientation hints, exploded state tags) blend cleanly
// into the background. Never alters PRO_COLOR_SHADED_EDGE or solid material appearances,
// and 100% restores on scope exit.
struct ScopedViewportHudColorGuard {
    struct SavedColor {
        ProColortype slot;
        ProColormap prev;
    };
    std::vector<SavedColor> saved;
    bool armed = false;

    void hide() {
        if (armed)
            return;
        ProColormap bg = {};
        if (ProColormapGet(PRO_COLOR_BACKGROUND, &bg) != PRO_TK_NO_ERROR)
            return;
        static const ProColortype kTextSlots[] = {
            PRO_COLOR_LETTER,
            PRO_COLOR_DIMMED,
            PRO_COLOR_HALF_TONE,
        };
        for (ProColortype slot : kTextSlots) {
            ProColormap prev = {};
            if (ProColormapGet(slot, &prev) == PRO_TK_NO_ERROR) {
                if (ProColormapSet(slot, &bg) == PRO_TK_NO_ERROR) {
                    saved.push_back({slot, prev});
                    armed = true;
                }
            }
        }
    }

    void restore() {
        if (!armed)
            return;
        armed = false;
        for (auto it = saved.rbegin(); it != saved.rend(); ++it) {
            ProColormapSet(it->slot, &it->prev);
        }
        saved.clear();
    }

    ~ScopedViewportHudColorGuard() {
        restore();
    }
};

// Local 4x4 row-vector point transform matching ProPntTrfEval without cross-process RPC overhead.
inline void local_pnt_trf(const double in[3], const ProMatrix m, double out[3]) {
    out[0] = in[0] * m[0][0] + in[1] * m[1][0] + in[2] * m[2][0] + m[3][0];
    out[1] = in[0] * m[0][1] + in[1] * m[1][1] + in[2] * m[2][1] + m[3][1];
    out[2] = in[0] * m[0][2] + in[1] * m[1][2] + in[2] * m[2][2] + m[3][2];
}

// Collect tight world-space AABBs of visible active solid leaf geometry (excluding datums,
// hidden components, simplified-rep excluded components, and skeleton reference parts).
// Uses per-model local-bbox & skeleton caches plus Master-Rep fast-path to keep 60-500+
// component assemblies sub-second with zero repeated RPCs.
struct VisibleBoxCollector {
    ProSolid root_asm = nullptr;
    std::vector<int> cur_path;
    std::map<ProMdl, std::pair<bool, Aabb3>> local_cache;
    std::map<ProMdl, bool> skel_cache;
    bool in_master_rep = false;
    std::vector<Aabb3> leaf_boxes;
};

ProError collect_visible_leaf_boxes_cb(ProFeature *f, ProError st, ProAppData data) {
    if (st != PRO_TK_NO_ERROR || !f)
        return PRO_TK_NO_ERROR;
    auto *ctx = static_cast<VisibleBoxCollector *>(data);
    ProFeattype ft = PRO_FEAT_FIRST_FEAT;
    ProFeatStatus fs = PRO_FEAT_INVALID;
    if (ProFeatureTypeGet(f, &ft) != PRO_TK_NO_ERROR || ft != PRO_FEAT_COMPONENT)
        return PRO_TK_NO_ERROR;
    if (ProFeatureStatusGet(f, &fs) != PRO_TK_NO_ERROR || fs != PRO_FEAT_ACTIVE)
        return PRO_TK_NO_ERROR;

    ProBoolean is_hidden = PRO_B_FALSE;
    if (ProModelitemIsHidden(f, &is_hidden) == PRO_TK_NO_ERROR && is_hidden == PRO_B_TRUE)
        return PRO_TK_NO_ERROR;

    ProAsmcomp comp = *f;
    ProMdl child = nullptr;
    if (ProAsmcompMdlGet(&comp, &child) != PRO_TK_NO_ERROR || !child)
        return PRO_TK_NO_ERROR;
    if (ctx->cur_path.size() >= PRO_MAX_ASSEM_LEVEL)
        return PRO_TK_NO_ERROR;

    ctx->cur_path.push_back(f->id);

    ProIdTable id_tab = {};
    const int depth = static_cast<int>(ctx->cur_path.size());
    for (int i = 0; i < depth; ++i)
        id_tab[i] = ctx->cur_path[static_cast<size_t>(i)];

    ProAsmcomppath cpath = {};
    bool path_ok = (ProAsmcomppathInit(ctx->root_asm, id_tab, depth, &cpath) == PRO_TK_NO_ERROR);
    if (path_ok && !ctx->in_master_rep) {
        ProBoolean vis = PRO_B_TRUE;
        ProError verr = ProAsmcompVisibilityGet(&cpath, nullptr, &vis);
        if (verr == PRO_TK_BAD_CONTEXT) {
            // Assembly is in Master Rep: all non-hidden active components are visible
            ctx->in_master_rep = true;
        } else if (verr == PRO_TK_NO_ERROR && vis == PRO_B_FALSE) {
            ctx->cur_path.pop_back();
            return PRO_TK_NO_ERROR;
        }
    }

    auto sit = ctx->skel_cache.find(child);
    if (sit == ctx->skel_cache.end()) {
        ProBoolean is_skel = PRO_B_FALSE;
        bool sk = (ProMdlIsSkeleton(child, &is_skel) == PRO_TK_NO_ERROR && is_skel == PRO_B_TRUE);
        sit = ctx->skel_cache.emplace(child, sk).first;
    }
    if (sit->second) {
        ctx->cur_path.pop_back();
        return PRO_TK_NO_ERROR;
    }

    ProMdlType ctype = PRO_MDL_PART;
    ProMdlTypeGet(child, &ctype);
    if (ctype == PRO_MDL_ASSEMBLY) {
        ProSolidFeatVisit(static_cast<ProSolid>(child), collect_visible_leaf_boxes_cb, nullptr, ctx);
    } else if (ctype == PRO_MDL_PART && path_ok) {
        auto it = ctx->local_cache.find(child);
        if (it == ctx->local_cache.end()) {
            Pro3dPnt lb[2] = {};
            Aabb3 ab;
            bool ok = compute_solid_geom_outline(child, lb);
            if (ok) {
                ab.expand(lb[0][0], lb[0][1], lb[0][2]);
                ab.expand(lb[1][0], lb[1][1], lb[1][2]);
            }
            it = ctx->local_cache.emplace(child, std::make_pair(ok && ab.valid(), ab)).first;
        }
        if (it->second.first) {
            ProMatrix trf = {};
            asm_detail::set_identity_matrix(trf);
            if (ProAsmcomppathTrfGet(&cpath, PRO_B_TRUE, trf) == PRO_TK_NO_ERROR) {
                const Aabb3 &lb = it->second.second;
                Aabb3 wb;
                for (int ix = 0; ix < 2; ++ix)
                    for (int iy = 0; iy < 2; ++iy)
                        for (int iz = 0; iz < 2; ++iz) {
                            const double lp[3] = {ix ? lb.hi[0] : lb.lo[0],
                                                  iy ? lb.hi[1] : lb.lo[1],
                                                  iz ? lb.hi[2] : lb.lo[2]};
                            double wp[3] = {};
                            local_pnt_trf(lp, trf, wp);
                            wb.expand(wp[0], wp[1], wp[2]);
                        }
                if (wb.valid())
                    ctx->leaf_boxes.push_back(wb);
            }
        }
    }

    ctx->cur_path.pop_back();
    return PRO_TK_NO_ERROR;
}

std::vector<Aabb3> collect_visible_render_boxes(ProMdl mdl) {
    std::vector<Aabb3> boxes;
    if (!mdl)
        return boxes;
    ProMdlType mt = PRO_MDL_UNUSED;
    ProMdlTypeGet(mdl, &mt);
    if (mt == PRO_MDL_ASSEMBLY) {
        VisibleBoxCollector vctx;
        vctx.root_asm = static_cast<ProSolid>(mdl);
        ProSolidFeatVisit(static_cast<ProSolid>(mdl), collect_visible_leaf_boxes_cb, nullptr, &vctx);
        boxes = std::move(vctx.leaf_boxes);
    }
    if (boxes.empty()) {
        Pro3dPnt bb[2] = {};
        if (compute_solid_geom_outline(mdl, bb)) {
            Aabb3 ab;
            ab.expand(bb[0][0], bb[0][1], bb[0][2]);
            ab.expand(bb[1][0], bb[1][1], bb[1][2]);
            if (ab.valid())
                boxes.push_back(ab);
        }
    }
    return boxes;
}

std::vector<std::array<double, 3>> boxes_to_corner_points(const std::vector<Aabb3> &boxes) {
    std::vector<std::array<double, 3>> pts;
    pts.reserve(boxes.size() * 8);
    for (const auto &b : boxes) {
        if (!b.valid())
            continue;
        for (int ix = 0; ix < 2; ++ix)
            for (int iy = 0; iy < 2; ++iy)
                for (int iz = 0; iz < 2; ++iz) {
                    pts.push_back({ix ? b.hi[0] : b.lo[0], iy ? b.hi[1] : b.lo[1],
                                   iz ? b.hi[2] : b.lo[2]});
                }
    }
    return pts;
}

// Clip visible boxes to the kept (unremoved) half-space of a planar cross-section.
// `removed_dir` is the sign of the camera-side normal along `axis_idx` (positive means
// coordinates > cut_coord were removed, so <= cut_coord is kept).
std::vector<Aabb3> clip_boxes_to_section_halfspace(const std::vector<Aabb3> &src_boxes,
                                                   int axis_idx, double cut_coord,
                                                   double removed_dir) {
    std::vector<Aabb3> clipped;
    clipped.reserve(src_boxes.size());
    const double eps = 1e-6;
    for (Aabb3 b : src_boxes) {
        if (!b.valid())
            continue;
        if (removed_dir > 0.0) {
            if (b.lo[axis_idx] >= cut_coord - eps)
                continue;
            if (b.hi[axis_idx] > cut_coord)
                b.hi[axis_idx] = cut_coord;
        } else {
            if (b.hi[axis_idx] <= cut_coord + eps)
                continue;
            if (b.lo[axis_idx] < cut_coord)
                b.lo[axis_idx] = cut_coord;
        }
        if (b.valid())
            clipped.push_back(b);
    }
    return clipped.empty() ? src_boxes : clipped;
}

// Immutable bare-screen pixel calibration captured once right after ProWindowRefit (when
// window Pan/Zoom is clean baseline W_ref). Reusing this invariant calibration across all
// 6 orthographic views / multi-section cuts / exploded views completely eliminates any
// view-to-view Pan/Zoom feedback oscillation (even/odd scale bounce or stale pan drift on
// off-origin parts) while reducing total pixel-probe RPCs to 3 constant calls per render!
struct WindowPixelCalibration {
    bool valid = false;
    double X0 = 0.0, X1 = 0.0, Y0 = 0.0, Y1 = 0.0;
    double W_win = 0.0, H_win = 0.0;
    double Uc = 0.0, Vc = 0.0;
    double p0_raw[2] = {0.0, 0.0};
    double k_raw[2] = {1.0, 1.0};
    double tz_ref = 0.0;
};

WindowPixelCalibration calibrate_window_pixel_frame(int win_id) {
    WindowPixelCalibration cal;
    if (win_id < 0)
        return cal;
    ProMatrix W_ref = {};
    if (ProWindowCurrentMatrixGet(W_ref) != PRO_TK_NO_ERROR)
        return cal;
    const double s_ref = W_ref[0][0];
    if (!std::isfinite(s_ref) || s_ref <= 1e-9 ||
        std::fabs(W_ref[1][1] - s_ref) > 1e-3 * s_ref ||
        std::fabs(W_ref[2][2] - s_ref) > 1e-3 * s_ref)
        return cal;

    ProOutline pix_out = {};
    if (ProWindowPixelOutlineGet(win_id, pix_out) != PRO_TK_NO_ERROR)
        return cal;
    cal.X0 = std::min(pix_out[0][0], pix_out[1][0]);
    cal.X1 = std::max(pix_out[0][0], pix_out[1][0]);
    cal.Y0 = std::min(pix_out[0][1], pix_out[1][1]);
    cal.Y1 = std::max(pix_out[0][1], pix_out[1][1]);
    cal.W_win = cal.X1 - cal.X0;
    cal.H_win = cal.Y1 - cal.Y0;
    if (cal.W_win < 32.0 || cal.H_win < 32.0)
        return cal;
    cal.Uc = 0.5 * (cal.X0 + cal.X1);
    cal.Vc = 0.5 * (cal.Y0 + cal.Y1);

    Pro3dPnt q0 = {0.0, 0.0, 0.0};
    Pro3dPnt qx = {100.0, 0.0, 0.0};
    Pro3dPnt qy = {0.0, 100.0, 0.0};
    Pro2dPnt p0 = {}, px = {}, py = {};
    if (ProWindowCoordinatePixelGet(win_id, q0, p0) != PRO_TK_NO_ERROR ||
        ProWindowCoordinatePixelGet(win_id, qx, px) != PRO_TK_NO_ERROR ||
        ProWindowCoordinatePixelGet(win_id, qy, py) != PRO_TK_NO_ERROR)
        return cal;

    const double kx_meas = (px[0] - p0[0]) / 100.0;
    const double ky_meas = (py[1] - p0[1]) / 100.0;
    const double cross_xy = std::fabs(px[1] - p0[1]) + std::fabs(py[0] - p0[0]);
    if (!std::isfinite(kx_meas) || !std::isfinite(ky_meas) || std::fabs(kx_meas) <= 1e-5 ||
        std::fabs(ky_meas) <= 1e-5 || cross_xy >= 2.0)
        return cal;

    // Strip any non-identity baseline W_ref so (p0_raw, k_raw) maps directly from window-space Q -> pixel
    cal.k_raw[0] = kx_meas / s_ref;
    cal.k_raw[1] = ky_meas / s_ref;
    cal.p0_raw[0] = p0[0] - cal.k_raw[0] * W_ref[3][0];
    cal.p0_raw[1] = p0[1] - cal.k_raw[1] * W_ref[3][1];
    cal.tz_ref = W_ref[3][2];
    cal.valid = std::isfinite(cal.k_raw[0]) && std::isfinite(cal.k_raw[1]) &&
                std::isfinite(cal.p0_raw[0]) && std::isfinite(cal.p0_raw[1]);
    return cal;
}

// Closed-form viewport centering and fill-framing via ProViewMatrixGet + pre-calibrated
// WindowPixelCalibration + ProWindowPanZoomMatrixSet.
// Completely stateless across views (never reads dirty prior-view W0!), so off-origin parts
// and 60-500+ component assemblies frame identically at 84% fill centered on every single view.
bool fit_window_to_geom_points(ProMdl mdl, int win_id,
                               const std::vector<std::array<double, 3>> &pts,
                               double fill_ratio, std::string &mode_used,
                               const WindowPixelCalibration *cal_opt = nullptr) {
    mode_used = "refit_default";
    if (!mdl || win_id < 0 || pts.size() < 2)
        return false;

    ProMatrix V = {};
    if (ProViewMatrixGet(mdl, nullptr, V) != PRO_TK_NO_ERROR)
        return false;

    // 1. Project all 3D geometry points locally into Creo logical screen space S (zero RPC!)
    double smin[3] = {1e30, 1e30, 1e30};
    double smax[3] = {-1e30, -1e30, -1e30};
    int valid_cnt = 0;
    for (const auto &pt : pts) {
        double s[3] = {};
        local_pnt_trf(pt.data(), V, s);
        if (!std::isfinite(s[0]) || !std::isfinite(s[1]) || !std::isfinite(s[2]))
            continue;
        for (int k = 0; k < 3; ++k) {
            if (s[k] < smin[k]) smin[k] = s[k];
            if (s[k] > smax[k]) smax[k] = s[k];
        }
        ++valid_cnt;
    }
    if (valid_cnt < 2)
        return false;
    const double dSx = smax[0] - smin[0];
    const double dSy = smax[1] - smin[1];
    if (dSx < 1e-6 && dSy < 1e-6)
        return false;
    const double Scx = 0.5 * (smin[0] + smax[0]);
    const double Scy = 0.5 * (smin[1] + smax[1]);
    const double Scz = 0.5 * (smin[2] + smax[2]);

    // 2. Primary path: closed-form invariant bare-screen pixel calibration (0 feedback drift!)
    WindowPixelCalibration local_cal;
    const WindowPixelCalibration *cal = (cal_opt && cal_opt->valid) ? cal_opt : nullptr;
    if (!cal) {
        local_cal = calibrate_window_pixel_frame(win_id);
        if (local_cal.valid)
            cal = &local_cal;
    }
    if (cal && cal->valid) {
        const double raw_w = std::fabs(cal->k_raw[0]) * dSx;
        const double raw_h = std::fabs(cal->k_raw[1]) * dSy;
        if (raw_w > 1e-3 && raw_h > 1e-3) {
            const double s1_x = (fill_ratio * cal->W_win) / raw_w;
            const double s1_y = (fill_ratio * cal->H_win) / raw_h;
            const double s1 = std::clamp(std::min(s1_x, s1_y), 0.05, 25.0);
            const double Qcx = (cal->Uc - cal->p0_raw[0]) / cal->k_raw[0];
            const double Qcy = (cal->Vc - cal->p0_raw[1]) / cal->k_raw[1];

            ProMatrix W1 = {};
            W1[0][0] = s1;
            W1[1][1] = s1;
            W1[2][2] = s1;
            W1[3][0] = Qcx - Scx * s1;
            W1[3][1] = Qcy - Scy * s1;
            W1[3][2] = cal->tz_ref - Scz * s1;
            W1[3][3] = 1.0;

            // Closed-form local verification that projected extrema land centered inside viewport
            const double q0x = smin[0] * s1 + W1[3][0];
            const double q1x = smax[0] * s1 + W1[3][0];
            const double q0y = smin[1] * s1 + W1[3][1];
            const double q1y = smax[1] * s1 + W1[3][1];
            const double u0 = cal->p0_raw[0] + cal->k_raw[0] * q0x;
            const double u1 = cal->p0_raw[0] + cal->k_raw[0] * q1x;
            const double v0 = cal->p0_raw[1] + cal->k_raw[1] * q0y;
            const double v1 = cal->p0_raw[1] + cal->k_raw[1] * q1y;
            const double umin = std::min(u0, u1), umax = std::max(u0, u1);
            const double vmin = std::min(v0, v1), vmax = std::max(v0, v1);
            const double c_err_x = std::fabs(0.5 * (umin + umax) - cal->Uc);
            const double c_err_y = std::fabs(0.5 * (vmin + vmax) - cal->Vc);
            if (umin >= cal->X0 - 3.0 && umax <= cal->X1 + 3.0 &&
                vmin >= cal->Y0 - 3.0 && vmax <= cal->Y1 + 3.0 &&
                c_err_x < 4.0 && c_err_y < 4.0) {
                if (ProWindowPanZoomMatrixSet(win_id, W1) == PRO_TK_NO_ERROR) {
                    mode_used = "pixel_calibrated";
                    return true;
                }
            }
        }
    }

    // 3. Fallback path: canonical Creo virtual window [0, 1000] x [0, 843.75] (stateless)
    if (dSx > 1e-3 && dSy > 1e-3) {
        const double vw = 1000.0;
        const double vh = 843.75;
        const double s1 = std::clamp(std::min((fill_ratio * vw) / dSx, (fill_ratio * vh) / dSy),
                                     0.05, 16.0);
        ProMatrix W1 = {};
        W1[0][0] = s1;
        W1[1][1] = s1;
        W1[2][2] = s1;
        W1[3][0] = 0.5 * vw - Scx * s1;
        W1[3][1] = 0.5 * vh - Scy * s1;
        W1[3][2] = -Scz * s1;
        W1[3][3] = 1.0;
        if (ProWindowPanZoomMatrixSet(win_id, W1) == PRO_TK_NO_ERROR) {
            mode_used = "virtual_window_fallback";
            return true;
        }
    }

    return false;
}

// Fail-safe cleaner for isolated bottom-left viewport HUD text (e.g. "横截面: V2XSEC_1",
// default orientation micro-labels, or exploded-state hints) on uniform solid CAD backgrounds
// when Creo's OpenGL overlay ignores ProColormapSet. Supports single or closely-stacked 2-line
// micro-labels while requiring a strict >=6px pure-background moat around the candidate box so
// solid model geometry is never touched. Leaves clean JPEGs untouched (zero re-encoding).
bool scrub_isolated_bottom_left_hud_text(const std::wstring &jpg_path) {
    const HRESULT hr_com = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    const bool need_uninit = (hr_com == S_OK || hr_com == S_FALSE);
    if (FAILED(hr_com) && hr_com != RPC_E_CHANGED_MODE)
        return false;

    auto release_com = [&]() {
        if (need_uninit)
            CoUninitialize();
    };

    IWICImagingFactory *factory = nullptr;
    HRESULT hr = CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER,
                                  IID_PPV_ARGS(&factory));
    if (FAILED(hr) || !factory) {
        release_com();
        return false;
    }

    IWICBitmapDecoder *decoder = nullptr;
    IWICBitmapFrameDecode *frame = nullptr;
    IWICFormatConverter *conv = nullptr;
    UINT w = 0, h = 0;
    std::vector<BYTE> bgr;
    UINT stride = 0;

    bool decoded = false;
    if (SUCCEEDED(factory->CreateDecoderFromFilename(jpg_path.c_str(), nullptr, GENERIC_READ,
                                                     WICDecodeMetadataCacheOnLoad, &decoder)) &&
        decoder && SUCCEEDED(decoder->GetFrame(0, &frame)) && frame &&
        SUCCEEDED(frame->GetSize(&w, &h)) && w >= 128 && h >= 128 &&
        SUCCEEDED(factory->CreateFormatConverter(&conv)) && conv &&
        SUCCEEDED(conv->Initialize(frame, GUID_WICPixelFormat24bppBGR, WICBitmapDitherTypeNone,
                                   nullptr, 0.0, WICBitmapPaletteTypeCustom))) {
        stride = w * 3;
        bgr.resize(static_cast<size_t>(stride) * static_cast<size_t>(h));
        if (SUCCEEDED(conv->CopyPixels(nullptr, stride, static_cast<UINT>(bgr.size()), bgr.data())))
            decoded = true;
    }
    if (conv) conv->Release();
    if (frame) frame->Release();
    if (decoder) decoder->Release();

    if (!decoded) {
        factory->Release();
        release_com();
        return false;
    }

    auto px_at = [&](UINT x, UINT y) -> const BYTE * {
        return &bgr[static_cast<size_t>(y) * stride + static_cast<size_t>(x) * 3];
    };
    auto px_diff = [&](const BYTE *a, const BYTE *b) -> int {
        int d0 = std::abs(static_cast<int>(a[0]) - static_cast<int>(b[0]));
        int d1 = std::abs(static_cast<int>(a[1]) - static_cast<int>(b[1]));
        int d2 = std::abs(static_cast<int>(a[2]) - static_cast<int>(b[2]));
        return std::max({d0, d1, d2});
    };

    // 1. Verify all 4 corners share one uniform solid background color
    const BYTE bg[3] = {px_at(2, 2)[0], px_at(2, 2)[1], px_at(2, 2)[2]};
    const std::array<std::pair<UINT, UINT>, 4> corners = {
        {{2, 2}, {w - 3, 2}, {2, h - 3}, {w - 3, h - 3}}};
    for (const auto &c : corners) {
        if (px_diff(px_at(c.first, c.second), bg) > 12) {
            factory->Release();
            release_com();
            return false;
        }
    }

    // 2. Locate any thin, strictly isolated HUD text strip (1 or 2 stacked micro-lines)
    // hugging the lower-left viewport margin.
    const UINT scan_x_max = std::min(w / 2, std::max<UINT>(200, static_cast<UINT>(w * 0.38)));
    const UINT scan_y_min = static_cast<UINT>(h * 0.62);
    const UINT max_text_x0 = std::max<UINT>(28, static_cast<UINT>(w * 0.055));
    const UINT max_text_h = std::max<UINT>(44, static_cast<UINT>(h * 0.11));
    const UINT max_text_w = static_cast<UINT>(w * 0.35);
    const UINT line_merge_gap = 10;
    const int fg_thr = 14;
    const int moat = 6;

    // Find horizontal bands containing non-bg pixels near the left edge
    std::vector<uint8_t> row_hit(h, 0);
    for (UINT y = scan_y_min; y < h; ++y) {
        for (UINT x = 0; x < max_text_x0 + 24 && x < scan_x_max; ++x) {
            if (px_diff(px_at(x, y), bg) > fg_thr) {
                row_hit[y] = 1;
                break;
            }
        }
    }

    // Collect raw bands and merge closely-stacked HUD micro-lines (<= line_merge_gap px apart)
    std::vector<std::pair<UINT, UINT>> bands;
    UINT y = scan_y_min;
    while (y < h) {
        if (!row_hit[y]) {
            ++y;
            continue;
        }
        UINT by0 = y;
        while (y < h && row_hit[y])
            ++y;
        UINT by1 = y - 1;
        if (!bands.empty() && by0 <= bands.back().second + line_merge_gap + 1 &&
            (by1 - bands.back().first + 1) <= max_text_h) {
            bands.back().second = by1;
        } else {
            bands.push_back({by0, by1});
        }
    }

    struct RectBox {
        UINT x0, y0, x1, y1;
    };
    std::vector<RectBox> scrub_boxes;
    for (const auto &band : bands) {
        const UINT band_y0 = band.first;
        const UINT band_y1 = band.second;
        if (band_y1 - band_y0 + 1 > max_text_h)
            continue;

        // Walk horizontally from left edge until a clean vertical background gap >= 12px
        UINT bx0 = w, bx1 = 0;
        int gap_cols = 0;
        for (UINT x = 0; x < scan_x_max; ++x) {
            bool col_fg = false;
            for (UINT ry = band_y0; ry <= band_y1; ++ry) {
                if (px_diff(px_at(x, ry), bg) > fg_thr) {
                    col_fg = true;
                    break;
                }
            }
            if (col_fg) {
                if (bx0 == w)
                    bx0 = x;
                bx1 = x;
                gap_cols = 0;
            } else if (bx0 < w) {
                ++gap_cols;
                if (gap_cols >= 12)
                    break;
            }
        }
        if (bx0 >= w || bx0 > max_text_x0 || (bx1 - bx0 + 1) > max_text_w)
            continue;

        // Refine vertical extent across full bx0..bx1 width (catches descenders/underscores)
        UINT by0 = band_y0;
        UINT by1 = band_y1;
        const UINT search_y0 = (band_y0 >= 3 ? band_y0 - 3 : scan_y_min);
        const UINT search_y1 = std::min(h - 1, band_y1 + 3);
        for (UINT ry = search_y0; ry <= search_y1; ++ry) {
            for (UINT rx = bx0; rx <= bx1; ++rx) {
                if (px_diff(px_at(rx, ry), bg) > fg_thr) {
                    if (ry < by0) by0 = ry;
                    if (ry > by1) by1 = ry;
                    break;
                }
            }
        }
        if (by1 - by0 + 1 > max_text_h)
            continue;

        // Verify a clean background moat around the candidate box so solid geometry is never touched
        const UINT m_x0 = (bx0 > static_cast<UINT>(moat)) ? (bx0 - moat) : 0;
        const UINT m_x1 = std::min(w - 1, bx1 + moat);
        const UINT m_y0 = (by0 > static_cast<UINT>(moat)) ? (by0 - moat) : 0;
        const UINT m_y1 = std::min(h - 1, by1 + moat);
        bool isolated = true;
        if (by0 >= static_cast<UINT>(moat)) {
            for (UINT mx = m_x0; mx <= m_x1 && isolated; ++mx)
                if (px_diff(px_at(mx, m_y0), bg) > fg_thr)
                    isolated = false;
        }
        if (by1 + static_cast<UINT>(moat) < h) {
            for (UINT mx = m_x0; mx <= m_x1 && isolated; ++mx)
                if (px_diff(px_at(mx, m_y1), bg) > fg_thr)
                    isolated = false;
        }
        if (bx1 + static_cast<UINT>(moat) < w) {
            for (UINT my = m_y0; my <= m_y1 && isolated; ++my)
                if (px_diff(px_at(m_x1, my), bg) > fg_thr)
                    isolated = false;
        }
        if (isolated) {
            scrub_boxes.push_back({(bx0 >= 4 ? bx0 - 4 : 0), (by0 >= 4 ? by0 - 4 : 0),
                                   std::min(w - 1, bx1 + 4), std::min(h - 1, by1 + 4)});
        }
    }

    if (scrub_boxes.empty()) {
        factory->Release();
        release_com();
        return false;
    }

    for (const auto &rb : scrub_boxes) {
        for (UINT fy = rb.y0; fy <= rb.y1; ++fy) {
            for (UINT fx = rb.x0; fx <= rb.x1; ++fx) {
                BYTE *dst = &bgr[static_cast<size_t>(fy) * stride + static_cast<size_t>(fx) * 3];
                dst[0] = bg[0];
                dst[1] = bg[1];
                dst[2] = bg[2];
            }
        }
    }

    // 3. Re-encode cleanly via WIC to temp file then atomically replace target JPEG
    const std::wstring tmp_path = jpg_path + L".clean.tmp";
    bool wrote = false;
    IWICStream *stream = nullptr;
    IWICBitmapEncoder *encoder = nullptr;
    IWICBitmapFrameEncode *enc_frame = nullptr;
    IPropertyBag2 *props = nullptr;
    if (SUCCEEDED(factory->CreateStream(&stream)) && stream &&
        SUCCEEDED(stream->InitializeFromFilename(tmp_path.c_str(), GENERIC_WRITE)) &&
        SUCCEEDED(factory->CreateEncoder(GUID_ContainerFormatJpeg, nullptr, &encoder)) && encoder &&
        SUCCEEDED(encoder->Initialize(stream, WICBitmapEncoderNoCache)) &&
        SUCCEEDED(encoder->CreateNewFrame(&enc_frame, &props)) && enc_frame) {
        if (props) {
            PROPBAG2 opt = {};
            opt.pstrName = const_cast<LPOLESTR>(L"ImageQuality");
            VARIANT v = {};
            v.vt = VT_R4;
            v.fltVal = 0.92f;
            props->Write(1, &opt, &v);
        }
        WICPixelFormatGUID fmt = GUID_WICPixelFormat24bppBGR;
        if (SUCCEEDED(enc_frame->Initialize(props)) && SUCCEEDED(enc_frame->SetSize(w, h)) &&
            SUCCEEDED(enc_frame->SetPixelFormat(&fmt)) &&
            SUCCEEDED(enc_frame->WritePixels(h, stride, static_cast<UINT>(bgr.size()), bgr.data())) &&
            SUCCEEDED(enc_frame->Commit()) && SUCCEEDED(encoder->Commit())) {
            wrote = true;
        }
    }
    if (props) props->Release();
    if (enc_frame) enc_frame->Release();
    if (encoder) encoder->Release();
    if (stream) stream->Release();
    factory->Release();
    release_com();

    if (wrote) {
        std::error_code ec;
        std::filesystem::rename(tmp_path, jpg_path, ec);
        if (ec) {
            std::filesystem::copy_file(tmp_path, jpg_path,
                                       std::filesystem::copy_options::overwrite_existing, ec);
            std::filesystem::remove(tmp_path, ec);
        }
        return !ec;
    }
    std::error_code ec;
    std::filesystem::remove(tmp_path, ec);
    return false;
}

bool capture_raster_view(ProMdl mdl, int win_id, ProMatrix view_mat, const std::wstring &out_file,
                         double w_in, double h_in, long long &out_bytes, std::string &err_msg,
                         bool needs_repaint = false, J *step_ms = nullptr,
                         const std::vector<std::array<double, 3>> *fit_pts = nullptr,
                         double fill_ratio = 0.84, bool scrub_hud = true,
                         bool skip_redundant_refit = false,
                         const WindowPixelCalibration *cal_opt = nullptr) {
    const auto t0 = std::chrono::steady_clock::now();
    ProError err = ProViewMatrixSet(mdl, nullptr, view_mat);
    const auto t1 = std::chrono::steady_clock::now();
    if (err != PRO_TK_NO_ERROR) {
        err_msg = "ProViewMatrixSet failed (" + std::to_string(static_cast<int>(err)) + ")";
        return false;
    }
    std::string fit_mode = "refit_default";
    bool fit_applied = false;
    if (fit_pts && fit_pts->size() >= 2) {
        if (!skip_redundant_refit)
            ProWindowRefit(win_id);
        fit_applied =
            fit_window_to_geom_points(mdl, win_id, *fit_pts, fill_ratio, fit_mode, cal_opt);
        if (!fit_applied && skip_redundant_refit) {
            // Fallback refit if stateless pixel calibration could not verify
            ProWindowRefit(win_id);
            fit_applied =
                fit_window_to_geom_points(mdl, win_id, *fit_pts, fill_ratio, fit_mode, nullptr);
        }
    } else {
        ProWindowRefit(win_id);
    }
    const auto t2 = std::chrono::steady_clock::now();
    if (needs_repaint || fit_applied) {
        err = ProWindowRepaint(win_id);
        if (err != PRO_TK_NO_ERROR) {
            err_msg = "ProWindowRepaint failed (" + std::to_string(static_cast<int>(err)) + ")";
            return false;
        }
    }
    const auto t3 = std::chrono::steady_clock::now();
    ProPath p = {};
    if (out_file.size() >= PRO_PATH_SIZE) {
        err_msg = "Output raster path exceeds PRO_PATH_SIZE";
        return false;
    }
    wcscpy_s(p, PRO_PATH_SIZE, out_file.c_str());
    err = ProRasterFileWrite(win_id, PRORASTERDEPTH_24, w_in, h_in, PRORASTERDPI_100,
                             PRORASTERTYPE_JPEG, p);
    const auto t4 = std::chrono::steady_clock::now();
    if (err != PRO_TK_NO_ERROR) {
        err_msg = "ProRasterFileWrite failed (" + std::to_string(static_cast<int>(err)) + ")";
        return false;
    }
    bool hud_scrubbed = false;
    if (scrub_hud) {
        hud_scrubbed = scrub_isolated_bottom_left_hud_text(out_file);
    }
    if (step_ms) {
        *step_ms = {
            {"mat", std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count()},
            {"refit", std::chrono::duration_cast<std::chrono::milliseconds>(t2 - t1).count()},
            {"repaint", std::chrono::duration_cast<std::chrono::milliseconds>(t3 - t2).count()},
            {"raster", std::chrono::duration_cast<std::chrono::milliseconds>(t4 - t3).count()},
            {"fit_mode", fit_mode},
            {"hud_scrubbed", hud_scrubbed},
        };
    }
    std::error_code ec;
    if (!std::filesystem::is_regular_file(out_file, ec)) {
        err_msg = "Raster output file was not created";
        return false;
    }
    out_bytes = static_cast<long long>(std::filesystem::file_size(out_file, ec));
    return out_bytes > 0;
}

void delete_temp_feature(ProSolid solid, int feat_id) {
    if (feat_id < 0)
        return;
    int *ids = nullptr;
    ProArrayAlloc(1, sizeof(int), 1, reinterpret_cast<ProArray *>(&ids));
    ids[0] = feat_id;
    ProFeatureDeleteOptions *opts = nullptr;
    ProArrayAlloc(1, sizeof(ProFeatureDeleteOptions), 1, reinterpret_cast<ProArray *>(&opts));
    opts[0] = PRO_FEAT_DELETE_CLIP;
    ProFeatureWithoptionsDelete(solid, ids, opts, PRO_REGEN_NO_FLAGS);
    ProArrayFree(reinterpret_cast<ProArray *>(&opts));
    ProArrayFree(reinterpret_cast<ProArray *>(&ids));
}

// ============================================================================
// Phase 3 Exploded View State & Zero-Pollution Color Exploded Render Helpers
// ============================================================================
struct TopCompGeom {
    int comp_id = -1;
    std::string inst_name;
    std::string model_name;
    double center_mm[3] = {0, 0, 0};
    double size_mm[3] = {0, 0, 0};
    bool valid = false;
};

J list_explode_states_json(ProSolid asm_solid, std::string &out_active_name) {
    out_active_name = "Default";
    ProExpldstate act = {};
    if (ProExpldstateActiveGet(asm_solid, &act) == PRO_TK_NO_ERROR) {
        ProName an = {};
        if (ProExpldstateNameGet(&act, an) == PRO_TK_NO_ERROR && an[0])
            out_active_name = utf8(an);
    }
    J arr = J::array({"Default"});
    std::set<std::string> seen = {"DEFAULT"};
    struct Ctx {
        J *arr;
        std::set<std::string> *seen;
    } vctx{&arr, &seen};
    auto cb = [](ProGeomitem *item, ProError st, ProAppData d) -> ProError {
        if (st != PRO_TK_NO_ERROR || !item)
            return PRO_TK_NO_ERROR;
        auto *c = static_cast<Ctx *>(d);
        ProExpldstate *es = static_cast<ProExpldstate *>(item);
        ProName nm = {};
        if (ProExpldstateNameGet(es, nm) == PRO_TK_NO_ERROR && nm[0]) {
            std::string s = utf8(nm);
            if (c->seen->insert(asm_detail::to_upper_ascii(s)).second)
                c->arr->push_back(std::move(s));
        }
        return PRO_TK_NO_ERROR;
    };
    ProSolidExpldstateVisit(asm_solid, cb, nullptr, &vctx);
    return arr;
}

ProExpldAnimMoveData *build_explode_moves_array(ProSolid asm_solid, double mm_scale, const J &req,
                                                J &out_offsets_json,
                                                std::vector<Aabb3> *out_exploded_boxes_native = nullptr) {
    out_offsets_json = J::array();
    if (out_exploded_boxes_native)
        out_exploded_boxes_native->clear();
    // 1. Collect top-level active assembly components & their world centroids/extents
    std::vector<TopCompGeom> comps;
    struct WalkTop {
        ProSolid asm_solid;
        double mm_scale;
        std::vector<TopCompGeom> *out;
    } wt{asm_solid, mm_scale, &comps};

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
        auto *w = static_cast<WalkTop *>(d);

        TopCompGeom g;
        g.comp_id = f->id;
        ProMdlName cmn = {};
        if (ProMdlMdlnameGet(child, cmn) == PRO_TK_NO_ERROR)
            g.model_name = utf8(cmn);
        ProName fn = {};
        if (ProModelitemNameGet(f, fn) == PRO_TK_NO_ERROR && fn[0])
            g.inst_name = utf8(fn);
        if (g.inst_name.empty())
            g.inst_name = g.model_name + "#" + std::to_string(f->id);

        ProMatrix trf = {};
        asm_detail::set_identity_matrix(trf);
        ProIdTable id_tab = {};
        id_tab[0] = f->id;
        ProAsmcomppath cpath = {};
        if (ProAsmcomppathInit(w->asm_solid, id_tab, 1, &cpath) == PRO_TK_NO_ERROR)
            ProAsmcomppathTrfGet(&cpath, PRO_B_TRUE, trf);

        Pro3dPnt box[2] = {};
        if (compute_solid_geom_outline(child, box)) {
            Aabb3 wb;
            for (int ix = 0; ix < 2; ++ix)
                for (int iy = 0; iy < 2; ++iy)
                    for (int iz = 0; iz < 2; ++iz) {
                        ProVector lp = {box[ix][0], box[iy][1], box[iz][2]};
                        ProVector wp = {};
                        ProPntTrfEval(lp, trf, wp);
                        wb.expand(wp[0] * w->mm_scale, wp[1] * w->mm_scale, wp[2] * w->mm_scale);
                    }
            if (wb.valid()) {
                for (int k = 0; k < 3; ++k) {
                    g.center_mm[k] = 0.5 * (wb.lo[k] + wb.hi[k]);
                    g.size_mm[k] = wb.hi[k] - wb.lo[k];
                }
                g.valid = true;
            }
        }
        if (!g.valid) {
            for (int k = 0; k < 3; ++k)
                g.center_mm[k] = trf[3][k] * w->mm_scale;
        }
        w->out->push_back(std::move(g));
        return PRO_TK_NO_ERROR;
    };
    ProSolidFeatVisit(asm_solid, cb, nullptr, &wt);
    if (comps.empty())
        return nullptr;

    // 2. Parse optional custom_offsets override map
    std::map<std::string, std::array<double, 3>> custom_map;
    if (req.contains("custom_offsets") && req["custom_offsets"].is_array()) {
        for (const auto &co : req["custom_offsets"]) {
            if (!co.is_object() || !co.contains("offset_mm") || !co["offset_mm"].is_array() ||
                co["offset_mm"].size() != 3)
                continue;
            std::string key = asm_detail::to_upper_ascii(
                co.value("instance_name", co.value("component", "")));
            if (!key.empty()) {
                custom_map[key] = {co["offset_mm"][0].get<double>(),
                                   co["offset_mm"][1].get<double>(),
                                   co["offset_mm"][2].get<double>()};
            }
        }
    }

    // 3. Compute assembly centroid & characteristic radius
    double asm_center[3] = {0, 0, 0};
    Aabb3 asm_box;
    for (const auto &c : comps) {
        for (int k = 0; k < 3; ++k)
            asm_center[k] += c.center_mm[k];
        asm_box.expand(c.center_mm[0] - 0.5 * c.size_mm[0], c.center_mm[1] - 0.5 * c.size_mm[1],
                       c.center_mm[2] - 0.5 * c.size_mm[2]);
        asm_box.expand(c.center_mm[0] + 0.5 * c.size_mm[0], c.center_mm[1] + 0.5 * c.size_mm[1],
                       c.center_mm[2] + 0.5 * c.size_mm[2]);
    }
    for (int k = 0; k < 3; ++k)
        asm_center[k] /= static_cast<double>(comps.size());
    double diag = 60.0;
    if (asm_box.valid()) {
        double dx = asm_box.hi[0] - asm_box.lo[0];
        double dy = asm_box.hi[1] - asm_box.lo[1];
        double dz = asm_box.hi[2] - asm_box.lo[2];
        diag = std::max(20.0, std::sqrt(dx * dx + dy * dy + dz * dz));
    }

    const double factor = std::max(0.2, req.value("explode_factor", 1.5));
    const double spread = (factor > 1.0) ? (factor - 1.0) : factor;
    double bias[3] = {1.0, 1.0, 1.35};
    if (req.contains("axis_bias") && req["axis_bias"].is_array() && req["axis_bias"].size() == 3) {
        for (int k = 0; k < 3; ++k)
            bias[k] = req["axis_bias"][k].get<double>();
    }

    ProExpldAnimMoveData *move_arr = nullptr;
    if (ProArrayAlloc(0, sizeof(ProExpldAnimMoveData), 1,
                      reinterpret_cast<ProArray *>(&move_arr)) != PRO_TK_NO_ERROR)
        return nullptr;

    for (size_t idx = 0; idx < comps.size(); ++idx) {
        const auto &c = comps[idx];
        double off_mm[3] = {0, 0, 0};
        auto it = custom_map.find(asm_detail::to_upper_ascii(c.inst_name));
        if (it == custom_map.end())
            it = custom_map.find(asm_detail::to_upper_ascii(c.model_name));
        if (it != custom_map.end()) {
            off_mm[0] = it->second[0];
            off_mm[1] = it->second[1];
            off_mm[2] = it->second[2];
        } else {
            double v[3] = {c.center_mm[0] - asm_center[0], c.center_mm[1] - asm_center[1],
                           c.center_mm[2] - asm_center[2]};
            double vlen = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
            double dir[3] = {0, 0, 1};
            if (vlen > 1e-2) {
                dir[0] = v[0] / vlen;
                dir[1] = v[1] / vlen;
                dir[2] = v[2] / vlen;
            } else {
                // Deterministic golden-angle fallback so concentric parts separate cleanly
                double ang = static_cast<double>(idx) * 2.3999632297;
                dir[0] = std::cos(ang) * 0.6;
                dir[1] = std::sin(ang) * 0.6;
                dir[2] = (idx % 2 == 0) ? 0.8 : -0.8;
            }
            double dist_mm = std::max(vlen, diag * 0.35) * spread;
            // Keep index 0 anchor component lightly displaced only if there are >=3 parts and centered
            if (comps.size() >= 3 && vlen < diag * 0.05 && idx == 0)
                dist_mm = 0.0;
            for (int k = 0; k < 3; ++k)
                off_mm[k] = dir[k] * dist_mm * bias[k];
        }

        if (out_exploded_boxes_native && c.valid) {
            Aabb3 eb;
            for (int k = 0; k < 3; ++k) {
                double lo = (c.center_mm[k] - 0.5 * c.size_mm[k] + off_mm[k]) / mm_scale;
                double hi = (c.center_mm[k] + 0.5 * c.size_mm[k] + off_mm[k]) / mm_scale;
                eb.lo[k] = lo;
                eb.hi[k] = hi;
            }
            if (eb.valid())
                out_exploded_boxes_native->push_back(eb);
        }

        if (std::fabs(off_mm[0]) + std::fabs(off_mm[1]) + std::fabs(off_mm[2]) < 1e-4)
            continue;

        ProAsmcomppath *comp_set = nullptr;
        if (ProArrayAlloc(1, sizeof(ProAsmcomppath), 1, reinterpret_cast<ProArray *>(&comp_set)) !=
                PRO_TK_NO_ERROR ||
            !comp_set)
            continue;
        ProIdTable id_tab = {};
        id_tab[0] = c.comp_id;
        if (ProAsmcomppathInit(asm_solid, id_tab, 1, &comp_set[0]) != PRO_TK_NO_ERROR) {
            ProArrayFree(reinterpret_cast<ProArray *>(&comp_set));
            continue;
        }
        ProVector tv = {off_mm[0] / mm_scale, off_mm[1] / mm_scale, off_mm[2] / mm_scale};
        ProExpldAnimMoveData md = {};
        if (ProExpldAnimDataTranslatemoveInit(tv, comp_set, &md) == PRO_TK_NO_ERROR) {
            ProArrayObjectAdd(reinterpret_cast<ProArray *>(&move_arr), PRO_VALUE_UNUSED, 1, &md);
            out_offsets_json.push_back({
                {"instance_name", c.inst_name},
                {"model_name", c.model_name},
                {"offset_mm",
                 {std::round(off_mm[0] * 100.0) / 100.0, std::round(off_mm[1] * 100.0) / 100.0,
                  std::round(off_mm[2] * 100.0) / 100.0}},
            });
        } else {
            ProArrayFree(reinterpret_cast<ProArray *>(&comp_set));
        }
    }
    return move_arr;
}

bool capture_raster_capped_kb(ProMdl mdl, int win_id, ProMatrix view_mat,
                              const std::wstring &out_file, double w_in, double h_in, int max_kb,
                              long long &out_bytes, std::string &err_msg,
                              const std::vector<std::array<double, 3>> *fit_pts = nullptr,
                              const WindowPixelCalibration *cal_opt = nullptr) {
    double cur_w = w_in, cur_h = h_in;
    const long long limit_bytes = static_cast<long long>(std::max(16, max_kb)) * 1024LL;
    for (int attempt = 0; attempt < 3; ++attempt) {
        if (!capture_raster_view(mdl, win_id, view_mat, out_file, cur_w, cur_h, out_bytes, err_msg,
                                 true, nullptr, fit_pts, 0.84, true,
                                 (cal_opt && cal_opt->valid) || attempt > 0, cal_opt))
            return false;
        if (out_bytes <= limit_bytes)
            return true;
        // Scale down gently to stay strictly under max_kb budget
        double ratio = std::sqrt(static_cast<double>(limit_bytes) /
                                 static_cast<double>(std::max<long long>(out_bytes, 1))) *
                       0.85;
        ratio = std::clamp(ratio, 0.45, 0.85);
        cur_w = std::max(2.5, cur_w * ratio);
        cur_h = std::max(2.0, cur_h * ratio);
    }
    return out_bytes > 0;
}

} // namespace

// ============================================================================
// Command: v2_exploded_view (list / create / render / delete)
// ============================================================================
J handle_v2_exploded_view(JobContext &ctx, const J &req) {
    namespace fs = std::filesystem;
    ctx.set_stage("exploded_load");
    const std::string target = req.value("target", req.value("assembly", ""));
    const std::string work_dir = req.value("work_dir", "");
    const std::string action_raw = req.value("action", "render");
    const std::string action = asm_detail::to_upper_ascii(action_raw);
    const std::string state_name = req.value("state_name", "EXPLODED_V2");
    const bool do_save = req.value("save", action == "CREATE" || action == "DELETE");

    if (target.empty())
        return ctx.err("VALIDATION_ERROR", "target (or assembly) is required for v2_exploded_view");

    ProMdl src_mdl = nullptr;
    bool loaded = false;
    std::string lmsg;
    ProError lerr = ctx.session.resolve_or_load_model(target, src_mdl, loaded, lmsg);
    if ((lerr != PRO_TK_NO_ERROR || !src_mdl) && !work_dir.empty()) {
        fs::path wp(wide(work_dir)), tp(wide(target));
        if (!tp.is_absolute()) {
            std::wstring cand = DaemonSessionState::resolve_disk_file((wp / tp).wstring());
            if (cand.empty() && !tp.has_extension())
                cand = DaemonSessionState::resolve_disk_file((wp / (tp.wstring() + L".asm")).wstring());
            if (!cand.empty()) {
                ScopedWorkDir wd(fs::path(cand).parent_path().wstring());
                lerr = ctx.session.resolve_or_load_model(utf8(cand), src_mdl, loaded, lmsg);
            }
        }
    }
    if (lerr != PRO_TK_NO_ERROR || !src_mdl)
        return ctx.err("VALIDATION_ERROR", lmsg, "exploded_load", static_cast<int>(lerr));

    ProMdlType mt = PRO_MDL_PART;
    ProMdlTypeGet(src_mdl, &mt);
    if (mt != PRO_MDL_ASSEMBLY)
        return ctx.err("VALIDATION_ERROR", "Exploded view requires an assembly (.asm) model.");

    ProSolid asm_solid = static_cast<ProSolid>(src_mdl);
    ProAssembly asm_handle = static_cast<ProAssembly>(src_mdl);
    FastSummaryResult before_s = compute_fast_summary(src_mdl, &ctx.session, false, false);
    const double mm_scale = before_s.mm_scale > 0.0 ? before_s.mm_scale : 1.0;

    if (action == "LIST") {
        std::string active_name;
        J states = list_explode_states_json(asm_solid, active_name);
        ProBoolean is_exp = PRO_B_FALSE;
        ProAssemblyIsExploded(asm_handle, &is_exp);
        return ctx.ok({
            {"target", before_s.model_name},
            {"action", "list"},
            {"active_state", active_name},
            {"is_exploded", is_exp == PRO_B_TRUE},
            {"explode_states", std::move(states)},
            {"state_hash", before_s.state_hash},
        });
    }

    if (action == "DELETE") {
        ProName en = {};
        wcscpy_s(en, PRO_NAME_SIZE, wide(state_name).c_str());
        ProExpldstate es = {};
        ProError ie = ProExpldstateInit(en, PRO_VALUE_UNUSED, asm_solid, &es);
        if (ie != PRO_TK_E_FOUND && ie != PRO_TK_NO_ERROR)
            return ctx.err("VALIDATION_ERROR", "Explode state not found: " + state_name);
        ProAssemblyUnexplode(asm_handle);
        ProError de = ProExpldstateDelete(&es);
        if (de != PRO_TK_NO_ERROR)
            return ctx.err("REGEN_FAILED", "ProExpldstateDelete failed", "exploded_delete",
                           static_cast<int>(de));
        if (do_save) {
            ProPath orig = {};
            if (ProMdlOriginGet(src_mdl, orig) == PRO_TK_NO_ERROR && orig[0]) {
                fs::path od = fs::path(orig).parent_path();
                ScopedWorkDir wd(od.wstring());
                ProPath dest = {};
                wcscpy_s(dest, PRO_PATH_SIZE, od.wstring().c_str());
                ProMdlnameBackup(src_mdl, dest);
            }
        }
        std::string active_name;
        J states = list_explode_states_json(asm_solid, active_name);
        FastSummaryResult after_s = compute_fast_summary(src_mdl, &ctx.session, false, false);
        return ctx.ok({
            {"target", before_s.model_name},
            {"action", "delete"},
            {"state_name", state_name},
            {"explode_states", std::move(states)},
            {"state_hash_before", before_s.state_hash},
            {"state_hash_after", after_s.state_hash},
        });
    }

    if (action == "CREATE") {
        ctx.set_stage("exploded_create");
        ProName en = {};
        std::wstring wn = wide(state_name);
        if (wn.size() >= PRO_NAME_SIZE)
            wn = wn.substr(0, PRO_NAME_SIZE - 1);
        wcscpy_s(en, PRO_NAME_SIZE, wn.c_str());

        ProExpldstate old_es = {};
        ProError oe = ProExpldstateInit(en, PRO_VALUE_UNUSED, asm_solid, &old_es);
        if (oe == PRO_TK_E_FOUND || oe == PRO_TK_NO_ERROR) {
            ProAssemblyUnexplode(asm_handle);
            ProExpldstateDelete(&old_es);
        }

        J offsets_json = J::array();
        ProExpldAnimMoveData *moves =
            build_explode_moves_array(asm_solid, mm_scale, req, offsets_json);
        ProExpldstate new_es = {};
        ProError ce = ProExpldstateCreate(asm_solid, en, moves, &new_es);
        if (moves)
            ProExpldanimmovedataProarrayFree(moves);
        if (ce != PRO_TK_NO_ERROR) {
            return ctx.err("REGEN_FAILED",
                           "ProExpldstateCreate failed for '" + state_name + "' (ProError=" +
                               std::to_string(static_cast<int>(ce)) + ").",
                           "exploded_create", static_cast<int>(ce));
        }
        if (do_save) {
            fs::path od;
            if (!work_dir.empty()) {
                od = fs::path(wide(work_dir));
            } else {
                ProPath orig = {};
                if (ProMdlOriginGet(src_mdl, orig) == PRO_TK_NO_ERROR && orig[0])
                    od = fs::path(orig).parent_path();
            }
            if (!od.empty()) {
                ScopedWorkDir wd(od.wstring());
                ProPath dest = {};
                wcscpy_s(dest, PRO_PATH_SIZE, od.wstring().c_str());
                ProMdlnameBackup(src_mdl, dest);
            }
        }
        std::string active_name;
        J states = list_explode_states_json(asm_solid, active_name);
        FastSummaryResult after_s = compute_fast_summary(src_mdl, &ctx.session, false, false);
        return ctx.ok({
            {"target", before_s.model_name},
            {"action", "create"},
            {"state_name", state_name},
            {"explode_states", std::move(states)},
            {"offsets_mm", std::move(offsets_json)},
            {"state_hash_before", before_s.state_hash},
            {"state_hash_after", after_s.state_hash},
        });
    }

    if (action != "RENDER")
        return ctx.err("VALIDATION_ERROR", "Unsupported v2_exploded_view action: " + action_raw);

    // ------------------------------------------------------------------------
    // RENDER: Activate / temp-create explode state -> explode -> render <150KB -> 100% restore!
    // ------------------------------------------------------------------------
    const std::string out_dir_utf8 = req.value("output_dir", "");
    if (out_dir_utf8.empty())
        return ctx.err("VALIDATION_ERROR", "output_dir is required for exploded view rendering.");

    int probe_win = -1;
    if (ProWindowCurrentGet(&probe_win) != PRO_TK_NO_ERROR && !ctx.session.ctrl_probe.gui_available) {
        return ctx.err("CAPABILITY_UNAVAILABLE",
                       "Creo session has no active GUI graphics window (-g:no_graphics?).",
                       "exploded_gui_check");
    }

    ctx.set_stage("exploded_render");
    const int width_px = std::clamp(req.value("width", 800), 256, 2048);
    const int height_px = std::clamp(req.value("height", 600), 256, 2048);
    const int max_kb = std::clamp(req.value("max_kb", 150), 20, 2048);
    const bool hide_datums = req.value("hide_datums", true);
    const double w_in = static_cast<double>(width_px) / 100.0;
    const double h_in = static_cast<double>(height_px) / 100.0;

    fs::path out_dir(wide(out_dir_utf8));
    std::error_code ec;
    fs::create_directories(out_dir, ec);

    // Record exact pre-render explode state so we guarantee zero contamination!
    ProBoolean was_exploded = PRO_B_FALSE;
    ProAssemblyIsExploded(asm_handle, &was_exploded);
    ProExpldstate orig_es = {};
    bool had_orig_es = (ProExpldstateActiveGet(asm_solid, &orig_es) == PRO_TK_NO_ERROR);

    ProExpldstate use_es = {};
    bool created_temp_es = false;
    std::string active_used_name = state_name;
    J offsets_json = J::array();

    const bool has_custom_params =
        req.contains("explode_factor") || req.contains("custom_offsets") || req.contains("axis_bias");
    bool found_existing_es = false;
    if (!state_name.empty() && !has_custom_params) {
        ProName en = {};
        wcscpy_s(en, PRO_NAME_SIZE, wide(state_name).c_str());
        ProError ie = ProExpldstateInit(en, PRO_VALUE_UNUSED, asm_solid, &use_es);
        found_existing_es = (ie == PRO_TK_E_FOUND || ie == PRO_TK_NO_ERROR);
    }

    std::vector<Aabb3> exploded_boxes_native;
    if (!found_existing_es) {
        ProName tmp_n = L"_V2_EXP_TMP";
        ProExpldstate stale = {};
        ProError se = ProExpldstateInit(tmp_n, PRO_VALUE_UNUSED, asm_solid, &stale);
        if (se == PRO_TK_E_FOUND || se == PRO_TK_NO_ERROR) {
            ProAssemblyUnexplode(asm_handle);
            ProExpldstateDelete(&stale);
        }
        ProExpldAnimMoveData *moves =
            build_explode_moves_array(asm_solid, mm_scale, req, offsets_json,
                                      &exploded_boxes_native);
        if (moves && ProExpldstateCreate(asm_solid, tmp_n, moves, &use_es) == PRO_TK_NO_ERROR) {
            created_temp_es = true;
            active_used_name = "_V2_EXP_TMP";
        }
        if (moves)
            ProExpldanimmovedataProarrayFree(moves);
    }
    const std::vector<std::array<double, 3>> exploded_fit_pts =
        boxes_to_corner_points(exploded_boxes_native);

    auto restore_explode_state = [&]() {
        if (was_exploded != PRO_B_TRUE)
            ProAssemblyUnexplode(asm_handle);
        if (had_orig_es)
            ProExpldstateActivate(asm_solid, &orig_es);
        if (created_temp_es) {
            ProExpldstateDelete(&use_es);
            created_temp_es = false;
        }
    };

    ScopedInstantViewGuard instant_view_guard;
    ScopedRenderWindow rwin;
    std::string werr;
    ProError wcode = PRO_TK_NO_ERROR;
    if (!rwin.bind(src_mdl, werr, wcode)) {
        restore_explode_state();
        return ctx.err("CAPABILITY_UNAVAILABLE", werr, "exploded_bind_window",
                       static_cast<int>(wcode));
    }

    ScopedCleanRenderDisplayGuard datum_guard;
    if (hide_datums)
        datum_guard.hide(src_mdl, -1);
    ScopedViewportHudColorGuard hud_color_guard;
    hud_color_guard.hide();

    if (found_existing_es || created_temp_es)
        ProExpldstateActivate(asm_solid, &use_es);
    ProError exp_err = ProAssemblyExplode(asm_handle);
    if (exp_err != PRO_TK_NO_ERROR && exp_err != PRO_TK_NO_CHANGE) {
        hud_color_guard.restore();
        datum_guard.restore();
        rwin.close();
        restore_explode_state();
        return ctx.err("REGEN_FAILED",
                       "ProAssemblyExplode failed (ProError=" +
                           std::to_string(static_cast<int>(exp_err)) + ").",
                       "exploded_activate", static_cast<int>(exp_err));
    }

    std::vector<std::string> view_names;
    if (req.contains("views") && req["views"].is_array() && !req["views"].empty()) {
        for (const auto &v : req["views"])
            if (v.is_string())
                view_names.push_back(v.get<std::string>());
    }
    if (view_names.empty())
        view_names.push_back(req.value("view", "iso"));

    ProWindowRefit(rwin.win_id);
    const WindowPixelCalibration exp_cal = calibrate_window_pixel_frame(rwin.win_id);

    J images = J::array();
    for (const auto &vname : view_names) {
        ProMatrix vm = {};
        if (!named_view_matrix(vname, vm))
            memcpy(vm, preview_isometric_view, sizeof(ProMatrix));
        std::string fname = "exploded_" + vname + ".jpg";
        fs::path img_path = out_dir / wide(fname);
        long long bytes = 0;
        std::string cerr;
        if (!capture_raster_capped_kb(src_mdl, rwin.win_id, vm, img_path.wstring(), w_in, h_in,
                                      max_kb, bytes, cerr,
                                      exploded_fit_pts.empty() ? nullptr : &exploded_fit_pts,
                                      exp_cal.valid ? &exp_cal : nullptr)) {
            hud_color_guard.restore();
            datum_guard.restore();
            rwin.close();
            restore_explode_state();
            return ctx.err("CAPABILITY_UNAVAILABLE",
                           "Exploded render failed for view '" + vname + "': " + cerr,
                           "exploded_raster");
        }
        images.push_back({
            {"name", "exploded_" + vname},
            {"view", vname},
            {"path", utf8(img_path.wstring())},
            {"bytes", bytes},
        });
    }

    // Zero-pollution cleanup BEFORE computing state_hash_after!
    hud_color_guard.restore();
    datum_guard.restore();
    restore_explode_state();
    ProWindowRepaint(rwin.win_id);
    rwin.close();

    std::string active_after;
    J states_after = list_explode_states_json(asm_solid, active_after);
    FastSummaryResult after_s = compute_fast_summary(src_mdl, &ctx.session, false, false);

    return ctx.ok({
        {"target", before_s.model_name},
        {"action", "render"},
        {"mode", "exploded"},
        {"state_name", active_used_name},
        {"explode_states", std::move(states_after)},
        {"offsets_mm", std::move(offsets_json)},
        {"images", std::move(images)},
        {"model_contaminated", before_s.state_hash != after_s.state_hash},
        {"state_hash_before", before_s.state_hash},
        {"state_hash_after", after_s.state_hash},
    });
}

J handle_v2_render(JobContext &ctx, const J &req) {
    namespace fs = std::filesystem;
    const std::string target = req.value("target", "");
    const std::string mode = req.value("mode", "single");
    const std::string out_dir_utf8 = req.value("output_dir", "");
    const int width_px = std::clamp(req.value("width", mode == "six_views" ? 480 : 800), 256, 2048);
    const int height_px = std::clamp(req.value("height", mode == "six_views" ? 360 : 600), 256, 2048);
    const bool hide_datums = req.value("hide_datums", true);

    if (target.empty() || out_dir_utf8.empty())
        return ctx.err("VALIDATION_ERROR", "target and output_dir are required for v2_render");

    // Check GUI capability before touching models
    int probe_win = -1;
    if (ProWindowCurrentGet(&probe_win) != PRO_TK_NO_ERROR && !ctx.session.ctrl_probe.gui_available) {
        return ctx.err("CAPABILITY_UNAVAILABLE",
                       "Creo session has no active GUI graphics window (-g:no_graphics?).",
                       "render_gui_check", nullptr, -1, "", nullptr,
                       "Start Creo Parametric with GUI graphics enabled before calling creo_render.");
    }

    ctx.set_stage("render_load");
    ProMdl src_mdl = nullptr;
    bool loaded_by_daemon = false;
    std::string errmsg;
    ProError lerr = ctx.session.resolve_or_load_model(target, src_mdl, loaded_by_daemon, errmsg);
    if (lerr != PRO_TK_NO_ERROR || !src_mdl)
        return ctx.err("VALIDATION_ERROR", errmsg, "render_load", static_cast<int>(lerr));

    fs::path out_dir(wide(out_dir_utf8));
    std::error_code ec;
    fs::create_directories(out_dir, ec);

    const double w_in = static_cast<double>(width_px) / 100.0;
    const double h_in = static_cast<double>(height_px) / 100.0;

    FastSummaryResult before_s = compute_fast_summary(src_mdl, &ctx.session, false, false);
    J images = J::array();

    // =========================================================================
    // Mode 1 & 2: single | six_views (zero model mutation)
    // =========================================================================
    if (mode == "single" || mode == "six_views") {
        ctx.set_stage("render_" + mode);
        const auto tr0 = std::chrono::steady_clock::now();
        ScopedInstantViewGuard instant_view_guard;
        ScopedRenderWindow rwin;
        std::string werr;
        ProError wcode = PRO_TK_NO_ERROR;
        if (!rwin.bind(src_mdl, werr, wcode)) {
            return ctx.err("CAPABILITY_UNAVAILABLE", werr, "render_bind_window",
                           static_cast<int>(wcode), -1, "", nullptr,
                           "Ensure Creo Parametric is running with an interactive GUI session.");
        }
        const auto tr_bind = std::chrono::duration_cast<std::chrono::milliseconds>(
                                 std::chrono::steady_clock::now() - tr0)
                                 .count();

        ScopedCleanRenderDisplayGuard datum_guard;
        if (hide_datums)
            datum_guard.hide(src_mdl, -1);
        ScopedViewportHudColorGuard hud_color_guard;
        hud_color_guard.hide();
        // Single initial refit primes clean baseline window Pan/Zoom once before calibrating bare pixel frame
        ProWindowRefit(rwin.win_id);
        const WindowPixelCalibration win_cal = calibrate_window_pixel_frame(rwin.win_id);
        const auto tr_hide = std::chrono::duration_cast<std::chrono::milliseconds>(
                                 std::chrono::steady_clock::now() - tr0)
                                 .count();

        // Collect tight visible solid geometry boxes ONCE outside the view loop
        const std::vector<Aabb3> visible_boxes = collect_visible_render_boxes(src_mdl);
        const std::vector<std::array<double, 3>> fit_pts = boxes_to_corner_points(visible_boxes);

        std::vector<std::string> view_names;
        if (mode == "single") {
            view_names.push_back(req.value("view", "iso"));
        } else {
            view_names = {"front", "back", "left", "right", "top", "bottom"};
        }

        J per_view_ms = J::object();
        for (const auto &vname : view_names) {
            const auto tv0 = std::chrono::steady_clock::now();
            ProMatrix vm = {};
            if (!named_view_matrix(vname, vm))
                memcpy(vm, preview_isometric_view, sizeof(ProMatrix));
            fs::path img_path = out_dir / wide(vname + ".jpg");
            long long bytes = 0;
            std::string cerr;
            J step_ms;
            if (!capture_raster_view(src_mdl, rwin.win_id, vm, img_path.wstring(), w_in, h_in,
                                     bytes, cerr, false, &step_ms,
                                     fit_pts.empty() ? nullptr : &fit_pts, 0.84, true,
                                     !fit_pts.empty() && win_cal.valid,
                                     win_cal.valid ? &win_cal : nullptr)) {
                return ctx.err("CAPABILITY_UNAVAILABLE",
                               "Render failed for view '" + vname + "': " + cerr,
                               "render_raster");
            }
            step_ms["total"] = std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::steady_clock::now() - tv0)
                                   .count();
            per_view_ms[vname] = std::move(step_ms);
            images.push_back({{"name", vname},
                              {"path", utf8(img_path.wstring())},
                              {"bytes", bytes}});
        }

        const auto tr_views = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now() - tr0)
                                  .count();
        hud_color_guard.restore();
        datum_guard.restore();
        rwin.close();
        const auto tr_close = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now() - tr0)
                                  .count();

        FastSummaryResult after_s = compute_fast_summary(src_mdl, &ctx.session, false, false);
        return ctx.ok({
            {"mode", mode},
            {"images", std::move(images)},
            {"model_contaminated", false},
            {"state_hash_before", before_s.state_hash},
            {"state_hash_after", after_s.state_hash},
            {"timings_ms",
             {{"bind", tr_bind},
              {"hide_datums", tr_hide - tr_bind},
              {"views_total", tr_views - tr_hide},
              {"close", tr_close - tr_views},
              {"per_view", std::move(per_view_ms)}}},
        });
    }

    // =========================================================================
    // Mode 3: True 3D cross-section via ProXSectionPlanarCreate + ProMdlCombStateCreate/Activate
    // Zero-pollution:
    //   - Parts run on an in-memory copy `_v2_sec_tmp` then ProWindowDelete + ProMdlErase.
    //   - Assemblies record active combined state, restore it before deleting temporary state & xsec.
    // =========================================================================
    if (mode == "section") {
        ctx.set_stage("render_section_setup");
        ProMdlType mt = PRO_MDL_PART;
        ProMdlTypeGet(src_mdl, &mt);
        if (mt != PRO_MDL_PART && mt != PRO_MDL_ASSEMBLY)
            return ctx.err("VALIDATION_ERROR",
                           "3D section render only supports part or assembly models.");

        ProMdl work_mdl = src_mdl;
        bool using_mem_copy = false;
        if (mt == PRO_MDL_PART) {
            // Erase any stale _v2_sec_tmp before copying
            ProMdlName tmp_name = L"_v2_sec_tmp";
            ProMdl stale = nullptr;
            if (ProMdlnameInit(tmp_name, PRO_MDLFILE_PART, &stale) == PRO_TK_NO_ERROR && stale) {
                int sw = -1;
                if (ProMdlWindowGet(stale, &sw) == PRO_TK_NO_ERROR && sw >= 0)
                    asm_detail::safe_delete_window(sw);
                ProMdlErase(stale);
            }
            ProError cerr = ProMdlnameCopy(src_mdl, tmp_name, &work_mdl);
            if (cerr == PRO_TK_NO_ERROR && work_mdl) {
                using_mem_copy = true;
            } else {
                work_mdl = src_mdl;
            }
        }

        // Cleanup lambda guaranteed to execute on exit
        auto cleanup_copy = [&]() {
            if (using_mem_copy && work_mdl) {
                int tw = -1;
                if (ProMdlWindowGet(work_mdl, &tw) == PRO_TK_NO_ERROR && tw >= 0)
                    asm_detail::safe_delete_window(tw);
                ProMdlErase(work_mdl);
                work_mdl = nullptr;
            }
        };

        // Determine requested section planes (default: X, Y, Z through bounding-box center)
        J planes_req = J::array();
        if (req.contains("section_planes") && req["section_planes"].is_array() &&
            !req["section_planes"].empty()) {
            planes_req = req["section_planes"];
        } else {
            planes_req = J::array({
                {{"axis", "x"}, {"auto_center", true}, {"flip", false}},
                {{"axis", "y"}, {"auto_center", true}, {"flip", false}},
                {{"axis", "z"}, {"auto_center", true}, {"flip", false}},
            });
        }

        // Compute active solid geometry bounding box in native units
        ProSolid work_solid = static_cast<ProSolid>(work_mdl);
        Pro3dPnt box[2] = {};
        double bbox_center_native[3] = {0, 0, 0};
        if (compute_solid_geom_outline(work_mdl, box)) {
            for (int k = 0; k < 3; ++k)
                bbox_center_native[k] = 0.5 * (box[0][k] + box[1][k]);
        }
        double mm_scale = before_s.mm_scale > 0.0 ? before_s.mm_scale : 1.0;

        // Collect datum planes on work_mdl
        DatumCollectCtx dctx;
        dctx.mdl = work_mdl;
        ProSolidFeatVisit(work_solid, collect_datum_feat_cb, nullptr, &dctx);

        // Bind render window BEFORE ProCombstateActivate (SDK requires active top model window!)
        ScopedInstantViewGuard instant_view_guard;
        ScopedRenderWindow rwin;
        std::string werr;
        ProError wcode = PRO_TK_NO_ERROR;
        if (!rwin.bind(work_mdl, werr, wcode)) {
            cleanup_copy();
            return ctx.err("CAPABILITY_UNAVAILABLE", werr, "render_section_window",
                           static_cast<int>(wcode));
        }

        ScopedCleanRenderDisplayGuard datum_guard;
        if (hide_datums)
            datum_guard.hide(work_mdl, -1);
        ScopedViewportHudColorGuard section_hud_guard;
        section_hud_guard.hide();
        ProWindowRefit(rwin.win_id);
        const WindowPixelCalibration sec_cal = calibrate_window_pixel_frame(rwin.win_id);

        // Pre-collect tight visible geometry boxes once for exact half-space framing
        const std::vector<Aabb3> visible_boxes = collect_visible_render_boxes(work_mdl);

        // Record original active combined state for in-place assembly restoration
        ProCombstate orig_cs = {};
        bool had_orig_cs =
            (!using_mem_copy && ProCombstateActiveGet(work_solid, &orig_cs) == PRO_TK_NO_ERROR);

        // Track a neutral/unclipped fallback combined state if assembly had no active state
        ProCombstate *existing_cs_arr = nullptr;
        int existing_cs_cnt = 0;
        if (!using_mem_copy && !had_orig_cs) {
            if (ProMdlCombstatesGet(work_solid, &existing_cs_arr) == PRO_TK_NO_ERROR &&
                existing_cs_arr) {
                ProArraySizeGet(reinterpret_cast<ProArray>(existing_cs_arr), &existing_cs_cnt);
            }
        }

        // Optional exclude_parts for assemblies: collect real ProSelection array for ProXSectionPlanarCreate!
        std::set<std::wstring> exclude_upper;
        if (req.contains("exclude_parts") && req["exclude_parts"].is_array()) {
            for (const auto &ep : req["exclude_parts"]) {
                if (ep.is_string()) {
                    std::wstring norm = strip_name_ext_upper(wide(ep.get<std::string>()));
                    if (!norm.empty())
                        exclude_upper.insert(std::move(norm));
                }
            }
        }
        ProSelection *exclude_arr = nullptr;
        int excluded_count = 0;
        if (mt == PRO_MDL_ASSEMBLY && !exclude_upper.empty()) {
            XsecExcludeCollector exc;
            exc.root_asm = work_solid;
            exc.exclude_upper = &exclude_upper;
            ProSolidFeatVisit(work_solid, collect_xsec_exclude_cb, nullptr, &exc);
            if (!exc.selections.empty()) {
                if (ProArrayAlloc(static_cast<int>(exc.selections.size()), sizeof(ProSelection), 1,
                                  reinterpret_cast<ProArray *>(&exclude_arr)) == PRO_TK_NO_ERROR &&
                    exclude_arr) {
                    for (size_t ei = 0; ei < exc.selections.size(); ++ei)
                        exclude_arr[ei] = exc.selections[ei];
                    excluded_count = static_cast<int>(exc.selections.size());
                } else {
                    for (auto &s : exc.selections)
                        ProSelectionFree(&s);
                }
            }
        }
        auto free_exclude_arr = [&]() {
            if (exclude_arr) {
                for (int ei = 0; ei < excluded_count; ++ei) {
                    if (exclude_arr[ei])
                        ProSelectionFree(&exclude_arr[ei]);
                }
                ProArrayFree(reinterpret_cast<ProArray *>(&exclude_arr));
                exclude_arr = nullptr;
                excluded_count = 0;
            }
        };

        int plane_idx = 0;
        for (const auto &pdef : planes_req) {
            ++plane_idx;
            std::string axis_str = pdef.value("axis", "x");
            std::transform(axis_str.begin(), axis_str.end(), axis_str.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            int axis_idx = (axis_str == "y") ? 1 : (axis_str == "z") ? 2 : 0;
            bool flip = pdef.value("flip", false);
            bool has_explicit_offset =
                pdef.contains("offset_mm") && pdef["offset_mm"].is_number();
            bool auto_center = pdef.value("auto_center", !has_explicit_offset);
            double target_coord_native =
                auto_center ? bbox_center_native[axis_idx]
                            : (pdef.value("offset_mm", 0.0) / mm_scale);

            double want_n[3] = {axis_idx == 0 ? 1.0 : 0.0, axis_idx == 1 ? 1.0 : 0.0,
                                axis_idx == 2 ? 1.0 : 0.0};

            // Find an existing datum plane parallel to axis_idx
            const DatumPlaneInfo *base_plane = nullptr;
            for (const auto &dp : dctx.planes) {
                double dotv = dp.normal[0] * want_n[0] + dp.normal[1] * want_n[1] +
                              dp.normal[2] * want_n[2];
                if (std::fabs(dotv) > 0.999) {
                    base_plane = &dp;
                    break;
                }
            }
            if (!base_plane)
                continue;

            double base_dot = base_plane->normal[0] * want_n[0] +
                              base_plane->normal[1] * want_n[1] +
                              base_plane->normal[2] * want_n[2];
            double base_coord = base_plane->origin[axis_idx];
            double delta_native = (target_coord_native - base_coord) * (base_dot >= 0.0 ? 1.0 : -1.0);

            int cut_surf_id = base_plane->surf_id;
            int temp_plane_feat_id = -1;
            double cut_normal[3] = {base_plane->normal[0], base_plane->normal[1],
                                    base_plane->normal[2]};

            if (std::fabs(delta_native) > 0.01 / mm_scale) {
                std::wstring pname = L"V2_SEC_PLN_" + std::to_wstring(plane_idx);
                int new_sid = create_temp_offset_plane(work_mdl, base_plane->surf_id, delta_native,
                                                       pname.c_str(), temp_plane_feat_id);
                if (new_sid >= 0)
                    cut_surf_id = new_sid;
            }

            // Re-read the exact plane geometric normal & orientation of the actual cutting surface!
            double cut_geom_e3[3] = {cut_normal[0], cut_normal[1], cut_normal[2]};
            int cut_orient = 1;
            {
                ProSurface cut_srf = nullptr;
                if (ProSurfaceInit(work_solid, cut_surf_id, &cut_srf) == PRO_TK_NO_ERROR &&
                    cut_srf) {
                    ProGeomitemdata *cgd = nullptr;
                    if (ProSurfaceDataGet(cut_srf, &cgd) == PRO_TK_NO_ERROR && cgd &&
                        cgd->data.p_surface_data &&
                        cgd->data.p_surface_data->type == PRO_SRF_PLANE) {
                        const auto &cpl = cgd->data.p_surface_data->srf_shape.plane;
                        cut_orient =
                            (cgd->data.p_surface_data->orient == PRO_SURF_ORIENT_IN) ? -1 : 1;
                        double cl = std::sqrt(cpl.e3[0] * cpl.e3[0] + cpl.e3[1] * cpl.e3[1] +
                                              cpl.e3[2] * cpl.e3[2]);
                        if (cl > 1e-9) {
                            for (int k = 0; k < 3; ++k) {
                                cut_geom_e3[k] = cpl.e3[k] / cl;
                                cut_normal[k] = cut_geom_e3[k] * static_cast<double>(cut_orient);
                            }
                        }
                    }
                    if (cgd)
                        ProGeomitemdataFree(&cgd);
                }
            }

            ProModelitem cut_mi = {};
            ProModelitemInit(work_mdl, cut_surf_id, PRO_SURFACE, &cut_mi);
            ProSelection cut_sel = nullptr;
            ProSelectionAlloc(nullptr, &cut_mi, &cut_sel);

            std::wstring xsec_wname = L"V2XSEC_" + std::to_wstring(plane_idx);
            ProMdlName xsec_name = {};
            wcscpy_s(xsec_name, PRO_MDLNAME_SIZE, xsec_wname.c_str());

            // Keep ProXSectionPlanarCreate flip=0 so clip_opt alone controls which half is clipped
            // (avoids double-flip cancellation when flip=true). Pass real exclude_arr when provided!
            ProXsecMdlname r_xsec = nullptr;
            ProError xerr = ProXSectionPlanarCreate(
                work_solid, xsec_name, cut_sel, PRO_XSECTYPE_MODEL, nullptr, 0,
                PRO_XSEC_MODEL_EXCLUDE, exclude_arr, nullptr, &r_xsec);
            if (cut_sel)
                ProSelectionFree(&cut_sel);
            // Re-pin current window to rwin after ProXSectionPlanarCreate's internal ODUI session
            // closes so Creo UI cannot stray onto another open window during section capture.
            ProWindowCurrentSet(rwin.win_id);

            if (xerr != PRO_TK_NO_ERROR) {
                if (temp_plane_feat_id >= 0)
                    delete_temp_feature(work_solid, temp_plane_feat_id);
                continue;
            }

            ProXsec xsec_handle = {};
            wcscpy_s(xsec_handle.xsec_name, PRO_NAME_SIZE, xsec_wname.c_str());
            xsec_handle.solid_owner = work_solid;

            int xsec_flip = 1;
            ProXsecFlipGet(&xsec_handle, &xsec_flip);

            ProModelitem xsec_mi = {};
            ProError xmi_err = ProXsecAsModelitemGet(&xsec_handle, &xsec_mi);
            if (xmi_err == PRO_TK_NO_ERROR) {
                ProModelitem *ref_arr = nullptr;
                ProArrayAlloc(1, sizeof(ProModelitem), 1, reinterpret_cast<ProArray *>(&ref_arr));
                ref_arr[0] = xsec_mi;

                std::wstring cs_wname = L"V2CS_" + std::to_wstring(plane_idx);
                ProName cs_name = {};
                wcscpy_s(cs_name, PRO_NAME_SIZE, cs_wname.c_str());

                ProCombstate cs = {};
                ProCrossecClipOpt clip_opt = flip ? PRO_VIS_OPT_BACK : PRO_VIS_OPT_FRONT;
                ProError cserr =
                    ProMdlCombStateCreate(work_solid, cs_name, ref_arr, clip_opt, PRO_B_FALSE, &cs);
                ProArrayFree(reinterpret_cast<ProArray *>(&ref_arr));

                if (cserr == PRO_TK_NO_ERROR) {
                    ProError act_err = ProCombstateActivate(&cs);
                    if (act_err == PRO_TK_NO_ERROR) {
                        // Place camera strictly on the REMOVED/CLIPPED half-space side so it looks
                        // directly INTO the exposed cross-section cut face and internal cavity.
                        // Live Creo 12.4 verification: PRO_VIS_OPT_FRONT removes the -cut_normal side
                        // when xsec_flip==1 (and +cut_normal when PRO_VIS_OPT_BACK).
                        double clip_sign = flip ? 1.0 : -1.0;
                        double flip_sign = (xsec_flip < 0) ? -1.0 : 1.0;
                        double n_cam[3] = {cut_normal[0] * clip_sign * flip_sign,
                                           cut_normal[1] * clip_sign * flip_sign,
                                           cut_normal[2] * clip_sign * flip_sign};
                        // Gentle 3/4 tilt (~22 deg) keeps cut face fully unoccluded while showing 3D cavity depth
                        double eye[3] = {n_cam[0] * 0.92 + (axis_idx == 0 ? 0.0 : 0.28),
                                         n_cam[1] * 0.92 + (axis_idx == 1 ? 0.0 : 0.24),
                                         n_cam[2] * 0.92 + (axis_idx == 2 ? 0.0 : 0.28)};
                        double up[3] = {0.0, axis_idx == 1 ? 0.0 : 1.0, axis_idx == 1 ? -1.0 : 0.0};
                        ProMatrix vm = {};
                        build_view_matrix(eye, up, vm);

                        std::vector<Aabb3> sec_boxes =
                            (excluded_count == 0 && !visible_boxes.empty())
                                ? clip_boxes_to_section_halfspace(visible_boxes, axis_idx,
                                                                  target_coord_native,
                                                                  n_cam[axis_idx])
                                : visible_boxes;
                        const std::vector<std::array<double, 3>> sec_fit_pts =
                            boxes_to_corner_points(sec_boxes);

                        std::string label = "section_" + axis_str;
                        if (planes_req.size() > 3 || has_explicit_offset)
                            label += "_" + std::to_string(plane_idx);
                        fs::path img_path = out_dir / wide(label + ".jpg");
                        long long bytes = 0;
                        std::string rerr;
                        J step_diag;
                        if (capture_raster_view(work_mdl, rwin.win_id, vm, img_path.wstring(), w_in,
                                                h_in, bytes, rerr, true, &step_diag,
                                                sec_fit_pts.empty() ? nullptr : &sec_fit_pts, 0.84,
                                                true, !sec_fit_pts.empty() && sec_cal.valid,
                                                sec_cal.valid ? &sec_cal : nullptr)) {
                            images.push_back({{"name", label},
                                              {"axis", axis_str},
                                              {"offset_mm", std::round(target_coord_native * mm_scale *
                                                                       1000.0) /
                                                                1000.0},
                                              {"cut_orient", cut_orient},
                                              {"xsec_flip", xsec_flip},
                                              {"fit_mode", step_diag.value("fit_mode", "refit_default")},
                                              {"hud_scrubbed", step_diag.value("hud_scrubbed", false)},
                                              {"path", utf8(img_path.wstring())},
                                              {"bytes", bytes}});
                        }
                    }

                    // Deactivate & delete temporary combined state cleanly when in-place (assembly)
                    if (!using_mem_copy) {
                        if (had_orig_cs) {
                            ProCombstateActivate(&orig_cs);
                        } else if (existing_cs_arr && existing_cs_cnt > 0) {
                            ProCombstateActivate(&existing_cs_arr[0]);
                        }
                        ProCombstateDelete(&cs);
                    }
                }
            }

            if (!using_mem_copy) {
                ProXsecDelete(&xsec_handle);
                if (temp_plane_feat_id >= 0)
                    delete_temp_feature(work_solid, temp_plane_feat_id);
            }
            if (r_xsec)
                ProXsecMdlnameFree(&r_xsec);
        }

        const int final_excluded_count = excluded_count;
        free_exclude_arr();
        if (existing_cs_arr)
            ProArrayFree(reinterpret_cast<ProArray *>(&existing_cs_arr));

        section_hud_guard.restore();
        datum_guard.restore();
        rwin.close();
        cleanup_copy();

        if (images.empty()) {
            return ctx.err("REGEN_FAILED",
                           "No 3D section images were produced (model may lack datum planes).",
                           "render_section");
        }

        FastSummaryResult after_s = compute_fast_summary(src_mdl, &ctx.session, false, false);
        return ctx.ok({
            {"mode", "section"},
            {"used_memory_copy", using_mem_copy},
            {"excluded_parts_count", final_excluded_count},
            {"images", std::move(images)},
            {"model_contaminated", before_s.state_hash != after_s.state_hash},
            {"state_hash_before", before_s.state_hash},
            {"state_hash_after", after_s.state_hash},
        });
    }

    // =========================================================================
    // Mode 4: Zero-pollution Exploded View Color Render
    // =========================================================================
    if (mode == "exploded") {
        J exp_req = req;
        exp_req["action"] = "render";
        return handle_v2_exploded_view(ctx, exp_req);
    }

    return ctx.err("VALIDATION_ERROR", "Unsupported render mode: " + mode);
}

} // namespace creov2
