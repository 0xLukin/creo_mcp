// v2_drawing.cpp - Phase 3 True Part & Assembly 2D Engineering Drawing Engine (v2_drawing).
//   - Supports BOTH .prt parts AND .asm assemblies directly WITHOUT destructive renaming/copying!
//   - Auto-selects standard scale from model geometry bbox & sheet size (A0..A4).
//   - Creates orthogonal 3-views (Front General + Top/Right Projected) + Isometric/Exploded view.
//   - Auto-shows key 3D driving dimensions (ProSolidDimensionVisit + ProAnnotationShow).
//   - Creates engineering Title Block table + recursive Assembly BOM table (ProDrawingTableCreate).
//   - Real native export to .drw (ProMdlnameBackup) + .pdf (ProPDFExport) + .dxf (Pro2dExport).
#include "pch.h"
#include "v2_phase3_api.h"
#include "v2_asm_internal.h"
#include <ProAnnotation.h>
#include <ProAsmcomp.h>
#include <ProDimension.h>
#include <ProDrawing.h>
#include <ProDrawingView.h>
#include <ProDtlattach.h>
#include <ProDtlnote.h>
#include <ProDwgtable.h>
#include <ProExpldstate.h>
#include <ProPDF.h>
#include <ProUtil.h>
#include <ProWindows.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace creov2 {

namespace {

namespace fs = std::filesystem;

std::string dwg_upper(std::string s) {
    for (char &c : s)
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

std::string dwg_lower(std::string s) {
    for (char &c : s)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

std::string dwg_mdl_name(ProMdl mdl) {
    ProMdlName mn = {};
    if (mdl && ProMdlMdlnameGet(mdl, mn) == PRO_TK_NO_ERROR)
        return utf8(mn);
    return "";
}

std::string sanitize_dwg_name(std::string s) {
    std::string out;
    out.reserve(s.size());
    for (unsigned char c : s) {
        if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
            c == '_' || c == '-') {
            out.push_back(static_cast<char>(c));
        } else {
            out.push_back('_');
        }
    }
    if (out.empty())
        out = "v2_drawing";
    if (out.size() > 30)
        out.resize(30);
    return out;
}

// Safe RAII window guard for drawings:
// Creo 12.4 binds MT Draw Part Solid toolbars (uitools_sh) to PRO_DRAWING ObjectWindows and
// crashes with EXCEPTION_ACCESS_VIOLATION if either ProWindowDelete OR ProWindowCurrentClose
// closes a Drawing window programmatically during async RPC sessions.
// Therefore close() NEVER calls ProWindowDelete or ProWindowCurrentClose on a Drawing window:
// it clears the canvas via ProWindowClear and ALWAYS restores ProWindowCurrentSet to a surviving
// non-drawing window (e.g. base window 0) so no subsequent 3D/ODUI call inherits a Drawing window!
struct ScopedDrawingWindow {
    int win_id = -1;
    int prev_win = -1;
    bool created_new = false;

    bool bind(ProMdl dwg_mdl, std::string &err_out) {
        ProWindowCurrentGet(&prev_win);
        prev_win = asm_detail::find_non_drawing_window(prev_win);
        int existing = -1;
        if (ProMdlWindowGet(dwg_mdl, &existing) == PRO_TK_NO_ERROR && existing >= 0) {
            win_id = existing;
            created_new = false;
        } else {
            asm_detail::prune_excess_windows_before_create(prev_win);
            ProMdlName mn = {};
            ProMdlMdlnameGet(dwg_mdl, mn);
            ProError cerr = ProObjectwindowMdlnameCreate(mn, PRO_DRAWING, &win_id);
            if (cerr != PRO_TK_NO_ERROR || win_id < 0) {
                err_out = "ProObjectwindowMdlnameCreate failed for drawing (ProError=" +
                          std::to_string(static_cast<int>(cerr)) + ").";
                return false;
            }
            created_new = (win_id != prev_win);
        }
        ProWindowCurrentSet(win_id);
        ProError derr = ProMdlDisplay(dwg_mdl);
        if (derr != PRO_TK_NO_ERROR) {
            err_out = "ProMdlDisplay failed for drawing (ProError=" +
                      std::to_string(static_cast<int>(derr)) + ").";
            return false;
        }
        return true;
    }

    void close() {
        const int closed_id = win_id;
        const int restore_win = asm_detail::find_non_drawing_window(prev_win, closed_id);
        if (closed_id >= 0) {
            ProWindowClear(closed_id);
        }
        if (restore_win >= 0 && restore_win != closed_id) {
            ProWindowCurrentSet(restore_win);
        }
        win_id = -1;
        prev_win = -1;
        created_new = false;
    }

    ~ScopedDrawingWindow() {
        close();
    }
};

bool get_sheet_mm_trf(ProDrawing dwg, int sheet, ProMatrix out_trf, double &out_unit_mm) {
    ProName sname = {};
    if (ProDrawingSheetTrfGet(dwg, sheet, sname, out_trf) != PRO_TK_NO_ERROR)
        return false;
    out_unit_mm = 1.0;
    ProUnititem unit = {};
    if (ProDrawingSheetUnitsGet(dwg, sheet, &unit) == PRO_TK_NO_ERROR) {
        if (_wcsicmp(unit.name, L"inch") == 0 || _wcsicmp(unit.name, L"in") == 0)
            out_unit_mm = 25.4;
        else if (_wcsicmp(unit.name, L"cm") == 0)
            out_unit_mm = 10.0;
        else if (_wcsicmp(unit.name, L"m") == 0)
            out_unit_mm = 1000.0;
    }
    return true;
}

bool sheet_mm_to_point(ProDrawing dwg, int sheet, double x_mm, double y_mm, ProPoint3d out_pt) {
    ProMatrix tr = {};
    double unit_mm = 1.0;
    if (!get_sheet_mm_trf(dwg, sheet, tr, unit_mm))
        return false;
    if (std::fabs(tr[0][0]) < 1e-12 || std::fabs(tr[1][1]) < 1e-12)
        return false;
    out_pt[0] = (x_mm / unit_mm - tr[3][0]) / tr[0][0];
    out_pt[1] = (y_mm / unit_mm - tr[3][1]) / tr[1][1];
    out_pt[2] = 0.0;
    return true;
}

void build_dwg_orient_matrix(const std::string &orient, ProMatrix mat) {
    double rx = 1, ry = 0, rz = 0;
    double ux = 0, uy = 0, uz = 1;
    std::string o = dwg_lower(orient);
    if (o == "front") {
        // Default: +X right, +Y up, +Z toward viewer (standard Creo FRONT view)
        rx = 1; ry = 0; rz = 0;
        ux = 0; uy = 1; uz = 0;
    } else if (o == "back") {
        rx = -1; ry = 0; rz = 0;
        ux = 0; uy = 1; uz = 0;
    } else if (o == "top") {
        rx = 1; ry = 0; rz = 0;
        ux = 0; uy = 0; uz = -1;
    } else if (o == "bottom") {
        rx = 1; ry = 0; rz = 0;
        ux = 0; uy = 0; uz = 1;
    } else if (o == "right") {
        rx = 0; ry = 0; rz = -1;
        ux = 0; uy = 1; uz = 0;
    } else if (o == "left") {
        rx = 0; ry = 0; rz = 1;
        ux = 0; uy = 1; uz = 0;
    } else {
        // Isometric view
        rx = std::sqrt(0.5);
        ry = std::sqrt(0.5);
        rz = 0.0;
        ux = -std::sqrt(1.0 / 6.0);
        uy = std::sqrt(1.0 / 6.0);
        uz = std::sqrt(2.0 / 3.0);
    }
    double nx = ry * uz - rz * uy;
    double ny = rz * ux - rx * uz;
    double nz = rx * uy - ry * ux;
    memset(mat, 0, sizeof(ProMatrix));
    mat[0][0] = rx; mat[0][1] = ux; mat[0][2] = nx;
    mat[1][0] = ry; mat[1][1] = uy; mat[1][2] = ny;
    mat[2][0] = rz; mat[2][1] = uz; mat[2][2] = nz;
    mat[3][3] = 1.0;
}

void set_dwg_view_style(ProDrawing dwg, ProView view, const std::string &style_str) {
    ProDrawingViewDisplay disp = {};
    if (ProDrawingViewDisplayGet(dwg, view, &disp) != PRO_TK_NO_ERROR)
        return;
    std::string s = dwg_lower(style_str);
    if (s == "wireframe")
        disp.style = PRO_DISPSTYLE_WIREFRAME;
    else if (s == "no_hidden")
        disp.style = PRO_DISPSTYLE_NO_HIDDEN;
    else if (s == "shaded")
        disp.style = PRO_DISPSTYLE_SHADED;
    else if (s == "shaded_edges" || s == "shaded_with_edges")
        disp.style = PRO_DISPSTYLE_SHADED_WITH_EDGES;
    else
        disp.style = PRO_DISPSTYLE_HIDDEN_LINE;
    disp.tangent_edge_display = PRO_TANEDGE_NONE;
    ProDrawingViewDisplaySet(dwg, view, &disp);
}

void set_table_cell_text(ProDwgtable *table, int row1, int col1, const std::string &val) {
    std::wstring wt = wide(val);
    ProWstring *lines = nullptr;
    if (ProArrayAlloc(1, sizeof(ProWstring), 1, reinterpret_cast<ProArray *>(&lines)) !=
        PRO_TK_NO_ERROR)
        return;
    lines[0] = const_cast<wchar_t *>(wt.c_str());
    ProDwgtableTextEnter(table, col1, row1, lines);
    ProArrayFree(reinterpret_cast<ProArray *>(&lines));
}

bool create_dwg_table_mm(ProDrawing dwg, int sheet, double x_mm, double y_mm,
                         const std::vector<double> &col_widths_mm, double row_height_mm,
                         const std::vector<std::vector<std::string>> &rows) {
    if (col_widths_mm.empty() || rows.empty())
        return false;
    ProMatrix tr = {};
    double unit_mm = 1.0;
    if (!get_sheet_mm_trf(dwg, sheet, tr, unit_mm))
        return false;
    double sx = unit_mm * std::max(1e-6, std::fabs(tr[0][0]));
    double sy = unit_mm * std::max(1e-6, std::fabs(tr[1][1]));

    ProPoint3d origin = {};
    if (!sheet_mm_to_point(dwg, sheet, x_mm, y_mm, origin))
        return false;

    ProDwgtabledata tdata = nullptr;
    if (ProDwgtabledataAlloc(&tdata) != PRO_TK_NO_ERROR || !tdata)
        return false;
    ProDwgtabledataOriginSet(tdata, origin);
    ProDwgtabledataSizetypeSet(tdata, PRODWGTABLESIZE_SCREEN);

    std::vector<double> w_scr;
    w_scr.reserve(col_widths_mm.size());
    for (double w : col_widths_mm)
        w_scr.push_back(w / sx);
    std::vector<ProHorzJust> just(w_scr.size(), PROHORZJUST_LEFT);
    std::vector<double> h_scr(rows.size(), row_height_mm / sy);

    ProDwgtabledataColumnsSet(tdata, static_cast<int>(w_scr.size()), w_scr.data(), just.data());
    ProDwgtabledataRowsSet(tdata, static_cast<int>(h_scr.size()), h_scr.data());

    ProDwgtable table = {};
    ProError err = ProDrawingTableCreate(dwg, tdata, PRO_B_TRUE, &table);
    if (err != PRO_TK_NO_ERROR)
        return false;

    for (size_t r = 0; r < rows.size(); ++r) {
        for (size_t c = 0; c < col_widths_mm.size() && c < rows[r].size(); ++c) {
            set_table_cell_text(&table, static_cast<int>(r) + 1, static_cast<int>(c) + 1,
                                rows[r][c]);
        }
    }
    return true;
}

void sheet_dimensions_mm(const std::string &size_str, double &w_mm, double &h_mm) {
    std::string u = dwg_upper(size_str);
    if (u == "A4") {
        w_mm = 297.0; h_mm = 210.0;
    } else if (u == "A2") {
        w_mm = 594.0; h_mm = 420.0;
    } else if (u == "A1") {
        w_mm = 841.0; h_mm = 594.0;
    } else if (u == "A0") {
        w_mm = 1189.0; h_mm = 841.0;
    } else {
        // Default A3 landscape
        w_mm = 420.0; h_mm = 297.0;
    }
}

double pick_standard_scale(double model_w_mm, double model_h_mm, double model_d_mm, double sheet_w,
                           double sheet_h) {
    double max_span = std::max({model_w_mm, model_h_mm, model_d_mm, 1.0});
    double slot_w = sheet_w * 0.28;
    double slot_h = sheet_h * 0.30;
    double fit = std::min(slot_w / std::max(model_w_mm, 1.0),
                          slot_h / std::max(std::max(model_h_mm, model_d_mm), 1.0));
    fit = std::min(fit, std::min(slot_w, slot_h) / max_span);

    const double standards[] = {5.0, 2.0, 1.0, 0.5, 0.4, 0.25, 0.2, 0.1, 0.05, 0.02, 0.01};
    for (double sc : standards) {
        if (sc <= fit * 1.05)
            return sc;
    }
    return 0.01;
}

std::string format_scale_label(double scale) {
    if (scale >= 1.0) {
        std::ostringstream ss;
        ss << std::fixed << std::setprecision(scale == std::floor(scale) ? 0 : 1) << scale << ":1";
        return ss.str();
    }
    double inv = 1.0 / std::max(scale, 1e-4);
    std::ostringstream ss;
    ss << "1:" << std::fixed << std::setprecision(std::fabs(inv - std::round(inv)) < 0.05 ? 0 : 1)
       << inv;
    return ss.str();
}

std::string today_iso_date() {
    std::time_t now = std::time(nullptr);
    std::tm tm_val = {};
    localtime_s(&tm_val, &now);
    char buf[32] = {};
    std::strftime(buf, sizeof(buf), "%Y-%m-%d", &tm_val);
    return std::string(buf);
}

// Recursive leaf-part BOM counter for assemblies
struct BomRow {
    std::string model_name;
    std::string type;
    int qty = 0;
};

void collect_bom_for_drawing(ProMdl mdl, std::vector<std::string> &order,
                             std::map<std::string, BomRow> &accum, int depth = 0) {
    if (!mdl || depth > PRO_MAX_ASSEM_LEVEL)
        return;
    ProMdlType mt = PRO_MDL_PART;
    ProMdlTypeGet(mdl, &mt);
    if (mt == PRO_MDL_PART) {
        std::string nm = dwg_mdl_name(mdl);
        std::string key = dwg_upper(nm);
        auto it = accum.find(key);
        if (it == accum.end()) {
            order.push_back(key);
            accum[key] = BomRow{nm, "PART", 1};
        } else {
            it->second.qty++;
        }
        return;
    }
    if (mt == PRO_MDL_ASSEMBLY) {
        struct Walk {
            std::vector<std::string> *order;
            std::map<std::string, BomRow> *accum;
            int depth;
        } w{&order, &accum, depth};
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
                auto *wd = static_cast<Walk *>(d);
                collect_bom_for_drawing(child, *wd->order, *wd->accum, wd->depth + 1);
            }
            return PRO_TK_NO_ERROR;
        };
        ProSolidFeatVisit(static_cast<ProSolid>(mdl), cb, nullptr, &w);
    }
}

struct ScopedDwgConfigOpt {
    ProName key = {};
    std::wstring prev;
    bool had_prev = false;

    ScopedDwgConfigOpt(const wchar_t *k, const wchar_t *val) {
        wcscpy_s(key, PRO_NAME_SIZE, k);
        ProPath cur = {};
        if (ProConfigoptionGet(key, cur) == PRO_TK_NO_ERROR) {
            prev = cur;
            had_prev = true;
        }
        ProPath nv = {};
        wcscpy_s(nv, PRO_PATH_SIZE, val);
        ProConfigoptSet(key, nv);
    }

    ~ScopedDwgConfigOpt() {
        if (had_prev) {
            ProPath pv = {};
            wcscpy_s(pv, PRO_PATH_SIZE, prev.c_str());
            ProConfigoptSet(key, pv);
        }
    }
};

struct KeyDimSummary {
    int id = -1;
    std::string symbol;
    std::string feat_name;
    double value_mm = 0.0;
    bool is_angular = false;
};

std::vector<KeyDimSummary> collect_clean_part_key_dims(ProSolid solid, double mm_scale,
                                                       int max_count) {
    struct Ctx {
        double mm_scale = 1.0;
        int limit = 16;
        std::vector<KeyDimSummary> out;
        std::set<std::string> seen_sig;
    } ctx{mm_scale, std::max(1, max_count), {}, {}};

    auto cb = [](ProDimension *dim, ProError st, ProAppData d) -> ProError {
        if (st != PRO_TK_NO_ERROR || !dim)
            return PRO_TK_NO_ERROR;
        auto *c = static_cast<Ctx *>(d);
        if (static_cast<int>(c->out.size()) >= c->limit)
            return PRO_TK_USER_ABORT;

        ProBoolean accessible = PRO_B_TRUE;
        if (ProDimensionIsAccessibleInModel(dim, &accessible) == PRO_TK_NO_ERROR &&
            accessible != PRO_B_TRUE)
            return PRO_TK_NO_ERROR;

        // Filter out datum / csys / inactive feature internal dimensions
        ProFeature owner_feat = {};
        std::string fname;
        if (ProDimensionOwnerfeatureGet(dim, &owner_feat) == PRO_TK_NO_ERROR) {
            ProFeatStatus fst = PRO_FEAT_INVALID;
            ProFeattype ftype = PRO_FEAT_FIRST_FEAT;
            if (ProFeatureStatusGet(&owner_feat, &fst) == PRO_TK_NO_ERROR && fst != PRO_FEAT_ACTIVE)
                return PRO_TK_NO_ERROR;
            if (ProFeatureTypeGet(&owner_feat, &ftype) == PRO_TK_NO_ERROR) {
                if (ftype == PRO_FEAT_DATUM || ftype == PRO_FEAT_CSYS ||
                    ftype == PRO_FEAT_DATUM_AXIS || ftype == PRO_FEAT_DATUM_POINT)
                    return PRO_TK_NO_ERROR;
            }
            ProName fn = {};
            if (ProModelitemNameGet(&owner_feat, fn) == PRO_TK_NO_ERROR && fn[0])
                fname = utf8(fn);
        }

        double raw_v = 0.0;
        if (ProDimensionValueGet(dim, &raw_v) != PRO_TK_NO_ERROR || !std::isfinite(raw_v) ||
            std::fabs(raw_v) <= 1e-4)
            return PRO_TK_NO_ERROR;

        ProDimensiontype dtype = PRODIMTYPE_LINEAR;
        ProDimensionTypeGet(dim, &dtype);
        const bool is_ang = (dtype == PRODIMTYPE_ANGLE);
        const double val_out = is_ang ? raw_v : (raw_v * c->mm_scale);
        if (!is_ang && (val_out < 0.05 || val_out > 10000.0))
            return PRO_TK_NO_ERROR;

        ProName sym = {};
        std::string sym_s;
        if (ProDimensionSymbolGet(dim, sym) == PRO_TK_NO_ERROR && sym[0])
            sym_s = utf8(sym);
        if (sym_s.empty())
            sym_s = "d" + std::to_string(dim->id);

        std::ostringstream sig;
        sig << fname << "|" << (is_ang ? "A" : "L") << "|" << std::fixed << std::setprecision(2)
            << val_out;
        if (!c->seen_sig.insert(sig.str()).second)
            return PRO_TK_NO_ERROR;

        c->out.push_back(KeyDimSummary{dim->id, sym_s, fname.empty() ? "FEATURE" : fname, val_out,
                                       is_ang});
        return PRO_TK_NO_ERROR;
    };
    ProSolidDimensionVisit(solid, PRO_B_FALSE, cb, nullptr, &ctx);
    return ctx.out;
}

std::wstring find_latest_versioned_drw(const fs::path &dir, const std::wstring &stem_w) {
    std::error_code ec;
    fs::path best_p;
    int best_rev = -1;
    std::wstring prefix = stem_w + L".drw.";
    for (const auto &ent : fs::directory_iterator(dir, ec)) {
        if (!ent.is_regular_file(ec))
            continue;
        std::wstring fn = ent.path().filename().wstring();
        if (fn.size() <= prefix.size())
            continue;
        if (_wcsnicmp(fn.c_str(), prefix.c_str(), prefix.size()) != 0)
            continue;
        try {
            int rev = std::stoi(fn.substr(prefix.size()));
            if (rev > best_rev) {
                best_rev = rev;
                best_p = ent.path();
            }
        } catch (...) {
        }
    }
    return best_p.wstring();
}

} // namespace

// ============================================================================
// Command: v2_drawing (Supports .prt AND .asm, 3-views + iso/exploded + dims + BOM + DRW/PDF/DXF)
// ============================================================================
J handle_v2_drawing(JobContext &ctx, const J &req) {
    ctx.set_stage("drawing_init");
    const std::string target = req.value("target", "");
    const std::string out_dir_utf8 = req.value("output_dir", "");
    const std::string work_dir = req.value("work_dir", "");
    const std::string sheet_size_str = dwg_upper(req.value("sheet_size", "A3"));
    const std::string disp_style = req.value("display_style", "hidden");
    const bool show_dims = req.value("show_dimensions", true);
    const int max_dims = std::clamp(req.value("max_dimensions", 24), 0, 200);
    const bool include_title_block = req.value("include_title_block", true);
    const bool want_exploded = req.value("exploded_view", false);
    const bool keep_in_session = req.value("keep_in_session", false);

    if (target.empty() || out_dir_utf8.empty())
        return ctx.err("VALIDATION_ERROR", "target and output_dir are required for v2_drawing");

    // 1. Resolve/load source part OR assembly (NEVER copies or renames the source model!)
    ProMdl src_mdl = nullptr;
    bool loaded = false;
    std::string lmsg;
    ProError lerr = ctx.session.resolve_or_load_model(target, src_mdl, loaded, lmsg);
    if ((lerr != PRO_TK_NO_ERROR || !src_mdl) && !work_dir.empty()) {
        fs::path wp(wide(work_dir)), tp(wide(target));
        if (!tp.is_absolute()) {
            std::wstring cand = DaemonSessionState::resolve_disk_file((wp / tp).wstring());
            if (cand.empty() && !tp.has_extension()) {
                cand = DaemonSessionState::resolve_disk_file((wp / (tp.wstring() + L".asm")).wstring());
                if (cand.empty())
                    cand = DaemonSessionState::resolve_disk_file(
                        (wp / (tp.wstring() + L".prt")).wstring());
            }
            if (!cand.empty()) {
                ScopedWorkDir wd(fs::path(cand).parent_path().wstring());
                lerr = ctx.session.resolve_or_load_model(utf8(cand), src_mdl, loaded, lmsg);
            }
        }
    }
    if (lerr != PRO_TK_NO_ERROR || !src_mdl)
        return ctx.err("VALIDATION_ERROR", lmsg, "drawing_load_source", static_cast<int>(lerr));

    ProMdlType src_type = PRO_MDL_PART;
    ProMdlTypeGet(src_mdl, &src_type);
    if (src_type != PRO_MDL_PART && src_type != PRO_MDL_ASSEMBLY)
        return ctx.err("VALIDATION_ERROR", "v2_drawing supports part (.prt) and assembly (.asm) models.");

    const bool is_asm = (src_type == PRO_MDL_ASSEMBLY);
    const bool include_bom = req.value("include_bom_table", is_asm);
    const std::string src_name = dwg_mdl_name(src_mdl);

    std::string dwg_name = req.value("drawing_name", "");
    if (dwg_name.empty()) {
        std::string base = src_name.size() > 26 ? src_name.substr(0, 26) : src_name;
        dwg_name = base + "_dwg";
    }
    dwg_name = sanitize_dwg_name(dwg_name);

    fs::path out_dir(wide(out_dir_utf8));
    std::error_code ec;
    fs::create_directories(out_dir, ec);
    out_dir = fs::absolute(out_dir, ec);

    // 2. Discover & load blank drawing template
    ctx.set_stage("drawing_create");
    std::wstring tmpl_path = resolve_creo_template_path(
        {L"a3_drawing.drw", L"a4_drawing.drw", L"a2_drawing.drw", L"a_drawing.drw",
         L"mmns_mold_component_abs.drw"},
        req.value("template_path", ""));
    if (tmpl_path.empty()) {
        return ctx.err("VALIDATION_ERROR",
                       "Creo drawing template (.drw) not found in Common Files/templates.");
    }

    // Clean up any non-displayed stale models first; if a same-name drawing is still attached to
    // a live Drawing window (never synchronously ProWindowDeleted), allocate a collision-free
    // session drawing name while still exporting .drw/.dxf/.pdf to the exact requested `dwg_name`.
    ProMdlEraseNotDisplayed();
    std::string session_dwg_name = dwg_name;
    ProMdlName dwg_mn = {};
    wcscpy_s(dwg_mn, PRO_MDLNAME_SIZE, wide(session_dwg_name).c_str());

    ProMdl stale = nullptr;
    if (ProMdlnameInit(dwg_mn, PRO_MDLFILE_DRAWING, &stale) == PRO_TK_NO_ERROR && stale) {
        int sw = -1;
        bool has_win = (ProMdlWindowGet(stale, &sw) == PRO_TK_NO_ERROR && sw >= 0);
        if (!has_win) {
            ProMdlErase(stale);
        }
        ProMdl still_there = nullptr;
        if (ProMdlnameInit(dwg_mn, PRO_MDLFILE_DRAWING, &still_there) == PRO_TK_NO_ERROR &&
            still_there) {
            static int dwg_retry_seq = 0;
            for (int attempt = 0; attempt < 16; ++attempt) {
                std::string suffix = "_" + std::to_string(++dwg_retry_seq);
                std::string base = dwg_name;
                if (base.size() + suffix.size() > 30)
                    base.resize(30 - suffix.size());
                std::string cand = base + suffix;
                ProMdlName cmn = {};
                wcscpy_s(cmn, PRO_MDLNAME_SIZE, wide(cand).c_str());
                ProMdl probe = nullptr;
                if (ProMdlnameInit(cmn, PRO_MDLFILE_DRAWING, &probe) != PRO_TK_NO_ERROR || !probe) {
                    session_dwg_name = cand;
                    wcscpy_s(dwg_mn, PRO_MDLNAME_SIZE, wide(session_dwg_name).c_str());
                    break;
                }
            }
        }
    }

    std::wstring tmpl_stem = fs::path(tmpl_path).stem().wstring();
    ProMdlName tmn = {};
    wcscpy_s(tmn, PRO_MDLNAME_SIZE, tmpl_stem.c_str());
    ProMdl tmpl_mdl = nullptr;
    bool tmpl_preloaded =
        (ProMdlnameInit(tmn, PRO_MDLFILE_DRAWING, &tmpl_mdl) == PRO_TK_NO_ERROR && tmpl_mdl);
    if (!tmpl_preloaded) {
        ProPath tp = {};
        wcscpy_s(tp, PRO_PATH_SIZE, tmpl_path.c_str());
        ProError terr = ProMdlFiletypeLoad(tp, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &tmpl_mdl);
        if (terr != PRO_TK_NO_ERROR || !tmpl_mdl)
            return ctx.err("REGEN_FAILED", "Failed to load drawing template", "drawing_load_tmpl",
                           static_cast<int>(terr));
    }

    // Copy drawing from template inside ScopedWorkDir(out_dir) so zero temp .drw files leak into Creo startup CWD!
    ProMdl dwg_mdl = nullptr;
    ProError cerr = PRO_TK_GENERAL_ERROR;
    {
        ScopedWorkDir wd_copy(out_dir.wstring());
        cerr = ProMdlnameCopy(tmpl_mdl, dwg_mn, &dwg_mdl);
    }
    if (!tmpl_preloaded && tmpl_mdl)
        ProMdlErase(tmpl_mdl);
    if (cerr != PRO_TK_NO_ERROR || !dwg_mdl)
        return ctx.err("REGEN_FAILED",
                       "ProMdlnameCopy failed creating drawing '" + dwg_name + "' (ProError=" +
                           std::to_string(static_cast<int>(cerr)) + ").",
                       "drawing_create", static_cast<int>(cerr));

    ProDrawing dwg = static_cast<ProDrawing>(dwg_mdl);

    // Scoped cleanup ensures temporary drawing never leaks in session on failure or when keep_in_session=false
    ScopedDrawingWindow dwin;
    auto cleanup_drawing = [&]() {
        dwin.close();
        if (!keep_in_session && dwg_mdl) {
            int rem_win = -1;
            // Only erase if the drawing is no longer attached to any live Drawing window;
            // erasing a displayed Drawing triggers uitools_sh null-deref in Creo 12.4.
            if (ProMdlWindowGet(dwg_mdl, &rem_win) != PRO_TK_NO_ERROR || rem_win < 0) {
                ProMdlErase(dwg_mdl);
                dwg_mdl = nullptr;
            }
        }
    };

    std::string werr;
    if (!dwin.bind(dwg_mdl, werr)) {
        cleanup_drawing();
        return ctx.err("CAPABILITY_UNAVAILABLE", werr, "drawing_bind_window");
    }

    // Replace template placeholder sheets with a single clean metric sheet of exact requested size
    int orig_sheets = 1, blank_sheet = 1;
    if (ProDrawingSheetsCount(dwg, &orig_sheets) == PRO_TK_NO_ERROR &&
        ProDrawingSheetCreate(dwg, &blank_sheet) == PRO_TK_NO_ERROR) {
        ProDrawingCurrentSheetSet(dwg, blank_sheet);
        for (int i = 0; i < orig_sheets; ++i)
            ProDrawingSheetDelete(dwg, 1);
        ProDrawingCurrentSheetSet(dwg, 1);
    }

    double sheet_w_mm = 420.0, sheet_h_mm = 297.0;
    sheet_dimensions_mm(sheet_size_str, sheet_w_mm, sheet_h_mm);
    ProDrawingFormatSizeSet(dwg, 1, VARIABLE_SIZE_IN_MM_PLOT, sheet_w_mm, sheet_h_mm);
    ProDrawingCurrentSheetSet(dwg, 1);

    // 3. Attach real part or assembly directly to the drawing (zero renaming!)
    ProError add_err = ProDrawingSolidAdd(dwg, static_cast<ProSolid>(src_mdl));
    if (add_err != PRO_TK_NO_ERROR && add_err != PRO_TK_E_FOUND) {
        cleanup_drawing();
        return ctx.err("REGEN_FAILED",
                       "ProDrawingSolidAdd failed for '" + src_name + "' (ProError=" +
                           std::to_string(static_cast<int>(add_err)) + ").",
                       "drawing_solid_add", static_cast<int>(add_err));
    }

    // Compute model bbox in mm and choose clean industrial scale
    FastSummaryResult src_sum = compute_fast_summary(src_mdl, &ctx.session, false, false);
    double req_scale = req.value("scale", 0.0);
    double scale = (std::isfinite(req_scale) && req_scale > 0.0)
                       ? req_scale
                       : pick_standard_scale(src_sum.bbox_mm[0], src_sum.bbox_mm[1],
                                             src_sum.bbox_mm[2], sheet_w_mm, sheet_h_mm);

    // 4. Create requested views (default: Front + Top + Right + Iso/Exploded)
    ctx.set_stage("drawing_views");
    std::vector<std::string> view_list;
    if (req.contains("views") && req["views"].is_array() && !req["views"].empty()) {
        for (const auto &v : req["views"])
            if (v.is_string())
                view_list.push_back(dwg_lower(v.get<std::string>()));
    } else {
        view_list = {"front", "top", "right", "iso"};
    }

    J warnings = J::array();
    J views_created = J::array();
    ProView front_view = nullptr;
    ProView top_view = nullptr;
    ProView right_view = nullptr;
    std::vector<ProView> ortho_views;

    auto create_general = [&](const std::string &vname, const std::string &orient, double xm,
                              double ym, double vscale, const std::string &style,
                              bool exploded_flag, ProView &out_v) -> bool {
        ProPoint3d pt = {};
        if (!sheet_mm_to_point(dwg, 1, xm, ym, pt))
            return false;
        ProMatrix mat = {};
        build_dwg_orient_matrix(orient, mat);
        ProError verr = ProDrawingGeneralviewCreate(dwg, static_cast<ProSolid>(src_mdl), 1,
                                                    PRO_B_FALSE, pt, vscale, mat, &out_v);
        if (verr != PRO_TK_NO_ERROR || !out_v) {
            warnings.push_back("Failed to create general view '" + vname + "' (code=" +
                               std::to_string(static_cast<int>(verr)) + ").");
            return false;
        }
        ProName vn = {};
        wcscpy_s(vn, PRO_NAME_SIZE, wide(dwg_upper(vname)).c_str());
        ProDrawingViewNameSet(dwg, out_v, vn);
        set_dwg_view_style(dwg, out_v, style);
        bool exp_applied = false;
        if (exploded_flag && is_asm) {
            if (ProDrawingViewExplodedSet(dwg, out_v, PRO_B_TRUE) == PRO_TK_NO_ERROR)
                exp_applied = true;
            else
                warnings.push_back("ProDrawingViewExplodedSet returned non-OK on iso view.");
        }
        views_created.push_back({
            {"name", vname},
            {"type", "general"},
            {"scale", vscale},
            {"exploded", exp_applied},
        });
        return true;
    };

    auto create_projected = [&](const std::string &vname, ProView parent, double xm, double ym,
                                const std::string &style, ProView &out_v) -> bool {
        if (!parent)
            return false;
        ProPoint3d pt = {};
        if (!sheet_mm_to_point(dwg, 1, xm, ym, pt))
            return false;
        ProError verr = ProDrawingProjectedviewCreate(dwg, parent, PRO_B_FALSE, pt, &out_v);
        if (verr != PRO_TK_NO_ERROR || !out_v) {
            warnings.push_back("Failed to create projected view '" + vname + "' (code=" +
                               std::to_string(static_cast<int>(verr)) + ").");
            return false;
        }
        ProName vn = {};
        wcscpy_s(vn, PRO_NAME_SIZE, wide(dwg_upper(vname)).c_str());
        ProDrawingViewNameSet(dwg, out_v, vn);
        set_dwg_view_style(dwg, out_v, style);
        views_created.push_back({
            {"name", vname},
            {"type", "projected"},
            {"scale", scale},
            {"exploded", false},
        });
        return true;
    };

    // Standard engineering sheet layout coordinates (mm, origin bottom-left)
    const double front_x = sheet_w_mm * 0.24;
    const double front_y = sheet_h_mm * 0.34;
    const double top_x = front_x;
    const double top_y = sheet_h_mm * 0.74;
    const double right_x = sheet_w_mm * 0.54;
    const double right_y = front_y;
    const double iso_x = sheet_w_mm * 0.80;
    const double iso_y = sheet_h_mm * 0.75;

    for (const auto &v : view_list) {
        if (v == "front") {
            if (create_general("FRONT", "front", front_x, front_y, scale, disp_style, false,
                               front_view))
                ortho_views.push_back(front_view);
        } else if (v == "top") {
            if (front_view) {
                if (create_projected("TOP", front_view, top_x, top_y, disp_style, top_view))
                    ortho_views.push_back(top_view);
            } else {
                if (create_general("TOP", "top", top_x, top_y, scale, disp_style, false, top_view))
                    ortho_views.push_back(top_view);
            }
        } else if (v == "right") {
            if (front_view) {
                if (create_projected("RIGHT", front_view, right_x, right_y, disp_style, right_view))
                    ortho_views.push_back(right_view);
            } else {
                if (create_general("RIGHT", "right", right_x, right_y, scale, disp_style, false,
                                   right_view))
                    ortho_views.push_back(right_view);
            }
        } else if (v == "left") {
            ProView lv = nullptr;
            if (front_view)
                create_projected("LEFT", front_view, sheet_w_mm * 0.08, front_y, disp_style, lv);
            else
                create_general("LEFT", "left", sheet_w_mm * 0.08, front_y, scale, disp_style, false,
                               lv);
        } else if (v == "iso" || v == "isometric" || v == "exploded") {
            ProView iv = nullptr;
            bool exp = want_exploded || (v == "exploded");
            // Pure-vector "no_hidden" default avoids raster bitmap capture (*_dwg_img_*.png) &
            // ORDER_DEBUG graphics deadlock during consecutive PDF + DXF exports!
            std::string iso_style = req.value("iso_style", "no_hidden");
            create_general(exp ? "ISO_EXPLODED" : "ISO", "isometric", iso_x, iso_y, scale * 0.85,
                           iso_style, exp, iv);
        }
    }

    ProDwgSheetRegenerate(dwg, 1);

    // 5. Key Engineering Dimensions:
    //    Write clean 2D Key Dimensions schedule table (overall LxWxH + active driving feature dims)
    //    directly into the drawing database! This avoids calling ProAnnotationShow() across
    //    orthogonal views in async mode (which triggers Creo 12.4 "Recreating dim X, db_type 8"
    //    and subsequent Pro2dExport ORDER_DEBUG deadlocks on part drawings).
    int dims_shown = 0;
    if (show_dims && max_dims > 0) {
        ctx.set_stage("drawing_dimensions");
        const double mm_scale = src_sum.mm_scale > 0.0 ? src_sum.mm_scale : 1.0;
        std::vector<KeyDimSummary> kdims;
        if (!is_asm) {
            kdims = collect_clean_part_key_dims(static_cast<ProSolid>(src_mdl), mm_scale,
                                                std::min(max_dims, 14));
        }

        // Optional legacy 3D annotation show ONLY when explicitly opted in by caller AND
        // strictly pre-matched by ProDimensionPlaneGet normal to eliminate blind view-trial errors.
        if (req.value("show_3d_annotations", false) && !is_asm && !ortho_views.empty()) {
            const double view_normals[3][3] = {{0, 0, 1}, {0, 1, 0}, {1, 0, 0}};
            for (const auto &kd : kdims) {
                ProDimension dim = {};
                if (ProModelitemInit(src_mdl, kd.id, PRO_DIMENSION, &dim) != PRO_TK_NO_ERROR)
                    continue;
                ProBoolean can_r = PRO_B_FALSE;
                if (ProDimensionCanRegenerate(&dim, dwg, &can_r) == PRO_TK_NO_ERROR &&
                    can_r != PRO_B_TRUE)
                    continue;
                ProAnnotationPlane aplane = {};
                ProPlanedata pdata = {};
                if (ProDimensionPlaneGet(&dim, &aplane) != PRO_TK_NO_ERROR ||
                    ProAnnotationplanePlaneGet(&aplane, &pdata) != PRO_TK_NO_ERROR)
                    continue;
                int matched_idx = -1;
                for (int vi = 0; vi < 3 && vi < static_cast<int>(ortho_views.size()); ++vi) {
                    double dotv = std::fabs(pdata.e3[0] * view_normals[vi][0] +
                                            pdata.e3[1] * view_normals[vi][1] +
                                            pdata.e3[2] * view_normals[vi][2]);
                    if (dotv > 0.99) {
                        matched_idx = vi;
                        break;
                    }
                }
                if (matched_idx >= 0 &&
                    ProAnnotationShow(&dim, nullptr, ortho_views[matched_idx]) == PRO_TK_NO_ERROR) {
                    dims_shown++;
                }
            }
        }

        // Always render clean pure-2D Key Dimensions schedule table for parts (overall bbox + feature dims)
        if (!is_asm) {
            std::vector<std::vector<std::string>> drows;
            drows.push_back({"DIM", "FEATURE", "VALUE"});
            auto fmt_mm = [](double v) {
                std::ostringstream ss;
                ss << std::fixed << std::setprecision(2) << v << " mm";
                return ss.str();
            };
            drows.push_back({"OVERALL X", "ENVELOPE", fmt_mm(src_sum.bbox_mm[0])});
            drows.push_back({"OVERALL Y", "ENVELOPE", fmt_mm(src_sum.bbox_mm[1])});
            drows.push_back({"OVERALL Z", "ENVELOPE", fmt_mm(src_sum.bbox_mm[2])});
            int table_dims = 3;
            const size_t max_table_rows = 12;
            for (const auto &kd : kdims) {
                if (drows.size() > max_table_rows)
                    break;
                std::ostringstream vs;
                vs << std::fixed << std::setprecision(2) << kd.value_mm
                   << (kd.is_angular ? " deg" : " mm");
                drows.push_back({kd.symbol, kd.feat_name.substr(0, 16), vs.str()});
                table_dims++;
            }
            const double dim_w = std::min(150.0, sheet_w_mm * 0.36);
            const double dim_x = sheet_w_mm - dim_w - 8.0;
            const double row_h = 5.5;
            const double dim_y = std::min(sheet_h_mm * 0.54, 46.0 + row_h * drows.size() + 6.0);
            std::vector<double> dcols = {dim_w * 0.28, dim_w * 0.42, dim_w * 0.30};
            if (create_dwg_table_mm(dwg, 1, dim_x, dim_y, dcols, row_h, drows)) {
                if (dims_shown < table_dims)
                    dims_shown = table_dims;
            } else {
                warnings.push_back("Key dimensions table creation failed.");
            }
        }
    }

    // 6. Create Engineering Title Block (bottom-right)
    if (include_title_block) {
        ctx.set_stage("drawing_title_block");
        const double tb_w = std::min(150.0, sheet_w_mm * 0.36);
        const double tb_x = sheet_w_mm - tb_w - 8.0;
        const double tb_y = 42.0; // Top-left of table in mm (4 rows x 8mm = 32mm -> down to y=10mm)
        std::vector<double> cols = {tb_w * 0.22, tb_w * 0.28, tb_w * 0.22, tb_w * 0.28};
        std::string title_s = req.value("title", src_name);
        std::string mat_s = req.value("material", is_asm ? "ASSY" : "ABS");
        std::string drawn_s = req.value("drawn_by", "CREO_MCP_V2");
        std::vector<std::vector<std::string>> rows = {
            {"TITLE", title_s, "DWG NO.", dwg_name},
            {"MODEL", src_name, "TYPE", is_asm ? "ASSEMBLY" : "PART"},
            {"SCALE", format_scale_label(scale), "SHEET", sheet_size_str},
            {"MATERIAL", mat_s, "UNITS/DATE", "mm / " + today_iso_date()},
            {"DRAWN BY", drawn_s, "ACC.", "0.001mm ABS"},
        };
        if (!create_dwg_table_mm(dwg, 1, tb_x, tb_y, cols, 6.5, rows))
            warnings.push_back("Title block table creation failed.");
    }

    // 7. Create Recursive Assembly BOM Table (right middle, above title block)
    int bom_rows_written = 0;
    if (include_bom && is_asm) {
        ctx.set_stage("drawing_bom_table");
        std::vector<std::string> order;
        std::map<std::string, BomRow> accum;
        collect_bom_for_drawing(src_mdl, order, accum, 0);

        if (!order.empty()) {
            std::vector<std::vector<std::string>> rows;
            rows.push_back({"NO.", "PART NAME", "TYPE", "QTY"});
            const size_t max_rows = 20;
            int idx = 1;
            for (const auto &k : order) {
                if (rows.size() > max_rows) {
                    rows.push_back({"...", "MORE PARTS IN BOM.CSV", "-", std::to_string(order.size())});
                    break;
                }
                const auto &r = accum[k];
                rows.push_back({std::to_string(idx++), r.model_name, r.type, std::to_string(r.qty)});
                bom_rows_written++;
            }
            const double bom_w = std::min(150.0, sheet_w_mm * 0.36);
            const double bom_x = sheet_w_mm - bom_w - 8.0;
            const double row_h = 6.0;
            const double bom_y = std::min(sheet_h_mm * 0.56, 46.0 + row_h * rows.size() + 6.0);
            std::vector<double> bcols = {bom_w * 0.12, bom_w * 0.52, bom_w * 0.20, bom_w * 0.16};
            if (!create_dwg_table_mm(dwg, 1, bom_x, bom_y, bcols, row_h, rows))
                warnings.push_back("BOM table creation failed.");
        }
    }

    // Final sheet regeneration & repaint before export
    ctx.set_stage("drawing_regen");
    ProDwgSheetRegenerate(dwg, 1);
    ProWindowRepaint(dwin.win_id);

    // 8. Export requested formats: .drw, .pdf, .dxf
    std::set<std::string> want_fmts;
    if (req.contains("export_formats") && req["export_formats"].is_array() &&
        !req["export_formats"].empty()) {
        for (const auto &f : req["export_formats"])
            if (f.is_string())
                want_fmts.insert(dwg_lower(f.get<std::string>()));
    } else {
        want_fmts = {"drw", "pdf", "dxf"};
    }

    J files_json = J::object();
    J bytes_json = J::object();

    // 8a. Native .drw backup
    if (want_fmts.count("drw")) {
        ctx.set_stage("drawing_save_drw");
        ScopedWorkDir wd(out_dir.wstring());
        ProPath dest = {};
        wcscpy_s(dest, PRO_PATH_SIZE, out_dir.wstring().c_str());
        ProError berr = ProMdlnameBackup(dwg_mdl, dest);
        if (berr == PRO_TK_NO_ERROR) {
            std::wstring saved = find_latest_versioned_drw(out_dir, wide(session_dwg_name));
            if (!saved.empty() && session_dwg_name != dwg_name) {
                fs::path dst_drw = out_dir / wide(dwg_lower(dwg_name) + ".drw.1");
                fs::remove(dst_drw, ec);
                ec.clear();
                fs::rename(saved, dst_drw, ec);
                if (!ec)
                    saved = dst_drw.wstring();
                else
                    ec.clear();
            }
            if (!saved.empty()) {
                files_json["drw"] = utf8(saved);
                bytes_json["drw"] = static_cast<long long>(fs::file_size(saved, ec));
            } else {
                warnings.push_back("ProMdlnameBackup returned OK but .drw file not located.");
            }
        } else {
            warnings.push_back("Failed saving .drw (ProError=" +
                               std::to_string(static_cast<int>(berr)) + ").");
        }
    }

    // 8b. Real DXF export via Pro2dExport(PRO_DXF_FILE) BEFORE PDF (inside ScopedWorkDir + no log popup)
    if (want_fmts.count("dxf")) {
        ctx.set_stage("drawing_export_dxf");
        fs::path dxf_p = out_dir / wide(dwg_name + ".dxf");
        ProPath pro_dxf = {};
        wcscpy_s(pro_dxf, PRO_PATH_SIZE, dxf_p.wstring().c_str());
        ProError derr = PRO_TK_GENERAL_ERROR;
        {
            ScopedWorkDir wd_dxf(out_dir.wstring());
            ScopedDwgConfigOpt no_log_win(L"intf2d_out_open_log_window", L"no");
            Pro2dExportdata edata = nullptr;
            if (Pro2dExportdataAlloc(&edata) == PRO_TK_NO_ERROR && edata) {
                Pro2dExportdataSheetoptionSet(edata, PRO2DEXPORT_CURRENT_TO_MODEL_SPACE);
                derr = Pro2dExport(PRO_DXF_FILE, pro_dxf, dwg_mdl, edata);
                Pro2dExportdataFree(edata);
            }
            if (derr != PRO_TK_NO_ERROR) {
                derr = Pro2dExport(PRO_DXF_FILE, pro_dxf, dwg_mdl, nullptr);
            }
        }
        // Clean up any Creo 2D export auxiliary log/image artifacts in out_dir
        fs::remove(out_dir / L"dxf_export.log", ec);
        if (derr == PRO_TK_NO_ERROR && fs::is_regular_file(dxf_p, ec)) {
            files_json["dxf"] = utf8(dxf_p.wstring());
            bytes_json["dxf"] = static_cast<long long>(fs::file_size(dxf_p, ec));
        } else {
            warnings.push_back("DXF export failed (ProError=" +
                               std::to_string(static_cast<int>(derr)) + ").");
        }
    }

    // 8c. Real PDF export via ProPDFExport
    if (want_fmts.count("pdf")) {
        ctx.set_stage("drawing_export_pdf");
        fs::path pdf_p = out_dir / wide(dwg_name + ".pdf");
        ProPath pro_pdf = {};
        wcscpy_s(pro_pdf, PRO_PATH_SIZE, pdf_p.wstring().c_str());
        ProError perr = PRO_TK_GENERAL_ERROR;
        {
            ScopedWorkDir wd_pdf(out_dir.wstring());
            ProPDFOptions popts = nullptr;
            perr = ProPDFoptionsAlloc(&popts);
            if (perr == PRO_TK_NO_ERROR && popts) {
                perr = ProPDFExport(dwg_mdl, pro_pdf, popts);
                ProPDFoptionsFree(popts);
            }
        }
        if (perr == PRO_TK_NO_ERROR && fs::is_regular_file(pdf_p, ec)) {
            files_json["pdf"] = utf8(pdf_p.wstring());
            bytes_json["pdf"] = static_cast<long long>(fs::file_size(pdf_p, ec));
        } else {
            warnings.push_back("PDF export failed (ProError=" +
                               std::to_string(static_cast<int>(perr)) + ").");
        }
    }

    cleanup_drawing();

    if (files_json.empty()) {
        return ctx.err("REGEN_FAILED", "v2_drawing produced 0 output files (check warnings).",
                       "drawing_export");
    }

    return ctx.ok({
        {"target", src_name},
        {"target_type", is_asm ? "assembly" : "part"},
        {"drawing_name", dwg_name},
        {"sheet_size", sheet_size_str},
        {"sheet_mm", {sheet_w_mm, sheet_h_mm}},
        {"scale", scale},
        {"scale_label", format_scale_label(scale)},
        {"views_created", std::move(views_created)},
        {"dimensions_shown", dims_shown},
        {"bom_rows", bom_rows_written},
        {"files", std::move(files_json)},
        {"file_bytes", std::move(bytes_json)},
        {"warnings", std::move(warnings)},
    });
}

} // namespace creov2
