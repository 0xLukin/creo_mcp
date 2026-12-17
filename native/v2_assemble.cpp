// v2_assemble.cpp - Phase 2 multi-level nested assembly engine (v2_assemble):
//   - True-name shared ProMdl reuse (permanently abolishes legacy c_<job16>_<n> renaming!)
//   - Multi-level nested sub-assemblies via ProAsmcomppathInit (depth <= 32) & ProAsmcomppathTrfGet
//   - Constraints: default (PRO_ASM_DEF_PLACEMENT), csys, mate/mate_offset, align/align_offset, fix, transform
//   - Three-tier interference engine (FAIL / PASS_WITH_INTENT / PASS) + ProFitClearanceCompute
//   - Full world transform_4x4 & world_bbox_mm export for mating_pairs coaxiality verification (<0.01mm).
#include "pch.h"
#include "v2_phase3_api.h"
#include "v2_asm_internal.h"
#include <ProCsys.h>
#include <ProDimension.h>
#include <ProFaminstance.h>
#include <ProFamtable.h>
#include <ProParameter.h>
#include <ProParamval.h>
#include <ProSimprep.h>
#include <ProSimprepdata.h>
#include <ProSkeleton.h>

#include <cmath>
#include <filesystem>
#include <map>
#include <set>

namespace creov2 {
namespace asm_detail {

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

std::string to_upper_ascii(const std::string &in) {
    std::string s = in;
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return s;
}

std::string strip_model_ext(std::string s) {
    s = to_upper_ascii(std::move(s));
    size_t slash = s.find_last_of("\\/");
    if (slash != std::string::npos)
        s = s.substr(slash + 1);
    // Strip trailing .<digits> Creo version
    size_t dot = s.rfind('.');
    if (dot != std::string::npos && dot + 1 < s.size()) {
        bool digits = true;
        for (size_t i = dot + 1; i < s.size(); ++i)
            if (s[i] < '0' || s[i] > '9')
                digits = false;
        if (digits)
            s = s.substr(0, dot);
    }
    if (s.size() >= 4 && (s.substr(s.size() - 4) == ".PRT" || s.substr(s.size() - 4) == ".ASM"))
        s = s.substr(0, s.size() - 4);
    return s;
}

std::wstring asm_template_path(const J &req) {
    std::string explicit_p;
    if (req.contains("template_path") && req["template_path"].is_string())
        explicit_p = req["template_path"].get<std::string>();
    return resolve_creo_template_path(
        {L"mmns_asm_design_abs.asm", L"mmns_asm_design.asm"}, explicit_p);
}

double get_asm_mm_scale(DaemonSessionState &session, ProMdl mdl) {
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

void set_identity_matrix(ProMatrix m) {
    memset(m, 0, sizeof(ProMatrix));
    m[0][0] = m[1][1] = m[2][2] = m[3][3] = 1.0;
}

// Build rigid-body transform matrix (Creo row-vector convention: translation in row 3).
void build_transform_matrix(const J &trf_json, double mm_scale, ProMatrix out) {
    set_identity_matrix(out);
    if (!trf_json.is_object())
        return;
    double rx = 0.0, ry = 0.0, rz = 0.0;
    if (trf_json.contains("rotation_deg") && trf_json["rotation_deg"].is_array() &&
        trf_json["rotation_deg"].size() == 3) {
        rx = trf_json["rotation_deg"][0].get<double>() * kDegToRad;
        ry = trf_json["rotation_deg"][1].get<double>() * kDegToRad;
        rz = trf_json["rotation_deg"][2].get<double>() * kDegToRad;
    }
    const double cx = std::cos(rx), sx = std::sin(rx);
    const double cy = std::cos(ry), sy = std::sin(ry);
    const double cz = std::cos(rz), sz = std::sin(rz);
    // R = Rz * Ry * Rx in column convention -> transpose for Creo row-vector convention (p_out = p_in * M)
    double r[3][3] = {
        {cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx},
        {sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx},
        {-sy, cy * sx, cy * cx},
    };
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            out[i][j] = r[j][i];

    if (trf_json.contains("translation") && trf_json["translation"].is_array() &&
        trf_json["translation"].size() == 3) {
        out[3][0] = trf_json["translation"][0].get<double>() / mm_scale;
        out[3][1] = trf_json["translation"][1].get<double>() / mm_scale;
        out[3][2] = trf_json["translation"][2].get<double>() / mm_scale;
    }
}

ProError walk_comp_cb(ProFeature *f, ProError st, ProAppData data) {
    if (st != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    auto *wctx = static_cast<WalkCtx *>(data);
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

    ProMdlType ctype = PRO_MDL_PART;
    ProMdlTypeGet(child, &ctype);
    ProMdlName cmn = {};
    ProMdlMdlnameGet(child, cmn);
    std::string mname = utf8(cmn);

    ProName fname = {};
    std::string inst_name;
    if (ProModelitemNameGet(f, fname) == PRO_TK_NO_ERROR && fname[0])
        inst_name = utf8(fname);
    if (inst_name.empty())
        inst_name = mname + "#" + std::to_string(f->id);

    if (wctx->cur_path.size() >= PRO_MAX_ASSEM_LEVEL)
        return PRO_TK_NO_ERROR;
    wctx->cur_path.push_back(f->id);

    // Register qualified path always (prevents nested sub-assembly name collision!)
    // Register unqualified short names only when not already claimed (top-level priority).
    std::string qual_name = wctx->cur_prefix + inst_name;
    if (wctx->alias_paths) {
        (*wctx->alias_paths)[to_upper_ascii(qual_name)] = wctx->cur_path;
        wctx->alias_paths->emplace(to_upper_ascii(inst_name), wctx->cur_path);
        wctx->alias_paths->emplace(to_upper_ascii(mname), wctx->cur_path);
    }

    if (ctype == PRO_MDL_ASSEMBLY) {
        walk_assembly_recursive(*wctx, child, qual_name + "/");
    } else if (wctx->collect_geom && wctx->leaves) {
        LeafInstance leaf;
        leaf.instance_name = wctx->cur_prefix.empty() ? inst_name : qual_name;
        leaf.model_name = mname;
        leaf.model_type = (ctype == PRO_MDL_PART) ? "part" : "other";
        leaf.mdl = child;
        leaf.comp_id_path = wctx->cur_path;

        ProIdTable id_tab = {};
        for (size_t i = 0; i < wctx->cur_path.size() && i < PRO_MAX_ASSEM_LEVEL; ++i)
            id_tab[i] = wctx->cur_path[i];
        ProAsmcomppath cpath = {};
        set_identity_matrix(leaf.world_trf);
        if (ProAsmcomppathInit(wctx->root_asm, id_tab, static_cast<int>(wctx->cur_path.size()),
                               &cpath) == PRO_TK_NO_ERROR) {
            ProAsmcomppathTrfGet(&cpath, PRO_B_TRUE, leaf.world_trf);
        }

        // Compute world bounding box by transforming the 8 local active-geometry outline corners
        Pro3dPnt box[2] = {};
        if (compute_solid_geom_outline(child, box)) {
            Aabb3 wb;
            for (int ix = 0; ix < 2; ++ix) {
                for (int iy = 0; iy < 2; ++iy) {
                    for (int iz = 0; iz < 2; ++iz) {
                        ProVector lp = {box[ix][0], box[iy][1], box[iz][2]};
                        ProVector wp = {};
                        ProPntTrfEval(lp, leaf.world_trf, wp);
                        wb.expand(wp[0] * wctx->root_mm_scale, wp[1] * wctx->root_mm_scale,
                                  wp[2] * wctx->root_mm_scale);
                    }
                }
            }
            if (wb.valid()) {
                for (int k = 0; k < 3; ++k) {
                    leaf.world_bbox_min[k] = wb.lo[k];
                    leaf.world_bbox_max[k] = wb.hi[k];
                }
                leaf.bbox_valid = true;
            }
        }

        if (wctx->bom_counts)
            (*wctx->bom_counts)[mname]++;
        if (wctx->bom_types)
            (*wctx->bom_types)[mname] = leaf.model_type;
        wctx->leaves->push_back(std::move(leaf));
    }

    wctx->cur_path.pop_back();
    return PRO_TK_NO_ERROR;
}

void walk_assembly_recursive(WalkCtx &wctx, ProMdl cur_asm, const std::string &prefix) {
    std::string prev = wctx.cur_prefix;
    wctx.cur_prefix = prefix;
    ProSolidFeatVisit(static_cast<ProSolid>(cur_asm), walk_comp_cb, nullptr, &wctx);
    wctx.cur_prefix = std::move(prev);
}

// Find a coordinate system (PRO_CSYS) item inside `mdl` by optional name (default: first active CSYS).
struct CsysFinder {
    std::string want_upper;
    int geom_id = -1;
};

ProError find_csys_geom_cb(ProGeomitem *gi, ProError st, ProAppData d) {
    if (st == PRO_TK_NO_ERROR && gi->type == PRO_CSYS) {
        *static_cast<int *>(d) = gi->id;
        return PRO_TK_USER_ABORT;
    }
    return PRO_TK_NO_ERROR;
}

ProError find_csys_feat_cb(ProFeature *f, ProError st, ProAppData data) {
    if (st != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    auto *cf = static_cast<CsysFinder *>(data);
    ProFeattype ft = PRO_FEAT_FIRST_FEAT;
    ProFeatStatus fs = PRO_FEAT_INVALID;
    if (ProFeatureTypeGet(f, &ft) != PRO_TK_NO_ERROR || ft != PRO_FEAT_CSYS ||
        ProFeatureStatusGet(f, &fs) != PRO_TK_NO_ERROR || fs != PRO_FEAT_ACTIVE)
        return PRO_TK_NO_ERROR;
    if (!cf->want_upper.empty()) {
        ProName fn = {};
        std::string nm;
        if (ProModelitemNameGet(f, fn) == PRO_TK_NO_ERROR)
            nm = to_upper_ascii(utf8(fn));
        if (nm != cf->want_upper)
            return PRO_TK_NO_ERROR;
    }
    int gid = -1;
    ProFeatureGeomitemVisit(f, PRO_CSYS, find_csys_geom_cb, nullptr, &gid);
    if (gid >= 0) {
        cf->geom_id = gid;
        return PRO_TK_USER_ABORT;
    }
    return PRO_TK_NO_ERROR;
}

int find_csys_id(ProMdl mdl, const std::string &name_opt = "") {
    CsysFinder cf;
    cf.want_upper = to_upper_ascii(name_opt);
    ProSolidFeatVisit(static_cast<ProSolid>(mdl), find_csys_feat_cb, nullptr, &cf);
    if (cf.geom_id < 0 && !name_opt.empty()) {
        cf.want_upper.clear();
        ProSolidFeatVisit(static_cast<ProSolid>(mdl), find_csys_feat_cb, nullptr, &cf);
    }
    return cf.geom_id;
}

// Find a datum plane surface ID in `mdl` by axis ("x"|"y"|"z") or plane name ("YZ"|"XZ"|"XY"|"RIGHT"|"TOP"|"FRONT").
struct PlaneFinder {
    ProMdl mdl = nullptr;
    int axis = -1;
    std::string want_name_upper;
    int surf_id = -1;
};

ProError find_plane_geom_cb(ProGeomitem *gi, ProError st, ProAppData d) {
    if (st == PRO_TK_NO_ERROR && gi->type == PRO_SURFACE) {
        *static_cast<int *>(d) = gi->id;
        return PRO_TK_USER_ABORT;
    }
    return PRO_TK_NO_ERROR;
}

ProError find_plane_feat_cb(ProFeature *f, ProError st, ProAppData data) {
    if (st != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    auto *pf = static_cast<PlaneFinder *>(data);
    ProFeattype ft = PRO_FEAT_FIRST_FEAT;
    ProFeatStatus fs = PRO_FEAT_INVALID;
    if (ProFeatureTypeGet(f, &ft) != PRO_TK_NO_ERROR || ft != PRO_FEAT_DATUM ||
        ProFeatureStatusGet(f, &fs) != PRO_TK_NO_ERROR || fs != PRO_FEAT_ACTIVE)
        return PRO_TK_NO_ERROR;
    if (!pf->want_name_upper.empty()) {
        ProName fn = {};
        if (ProModelitemNameGet(f, fn) == PRO_TK_NO_ERROR &&
            to_upper_ascii(utf8(fn)) == pf->want_name_upper) {
            int sid = -1;
            ProFeatureGeomitemVisit(f, PRO_SURFACE, find_plane_geom_cb, nullptr, &sid);
            if (sid >= 0) {
                pf->surf_id = sid;
                return PRO_TK_USER_ABORT;
            }
        }
    }
    if (pf->axis >= 0) {
        int sid = -1;
        ProFeatureGeomitemVisit(f, PRO_SURFACE, find_plane_geom_cb, nullptr, &sid);
        if (sid >= 0) {
            ProSurface srf = nullptr;
            if (ProSurfaceInit(static_cast<ProSolid>(pf->mdl), sid, &srf) == PRO_TK_NO_ERROR &&
                srf) {
                ProGeomitemdata *gd = nullptr;
                if (ProSurfaceDataGet(srf, &gd) == PRO_TK_NO_ERROR && gd &&
                    gd->data.p_surface_data &&
                    gd->data.p_surface_data->type == PRO_SRF_PLANE) {
                    const auto &pl = gd->data.p_surface_data->srf_shape.plane;
                    if (std::fabs(pl.e3[pf->axis]) > 0.999) {
                        pf->surf_id = sid;
                        ProGeomitemdataFree(&gd);
                        return PRO_TK_USER_ABORT;
                    }
                }
                if (gd)
                    ProGeomitemdataFree(&gd);
            }
        }
    }
    return PRO_TK_NO_ERROR;
}

int find_datum_plane_sid(ProMdl mdl, const std::string &spec) {
    PlaneFinder pf;
    pf.mdl = mdl;
    std::string up = to_upper_ascii(spec);
    if (up == "X" || up == "YZ" || up == "RIGHT" || up == "ASM_RIGHT")
        pf.axis = 0;
    else if (up == "Y" || up == "XZ" || up == "TOP" || up == "ASM_TOP")
        pf.axis = 1;
    else if (up == "Z" || up == "XY" || up == "FRONT" || up == "ASM_FRONT")
        pf.axis = 2;
    pf.want_name_upper = up;
    ProSolidFeatVisit(static_cast<ProSolid>(mdl), find_plane_feat_cb, nullptr, &pf);
    return pf.surf_id;
}

// Find a datum axis (PRO_AXIS) in `mdl` by feature/axis name or cylinder surface Selector v2.
struct AxisFinder {
    std::string want_upper;
    int geom_id = -1;
};

ProError find_axis_geom_cb(ProGeomitem *gi, ProError st, ProAppData d) {
    if (st == PRO_TK_NO_ERROR && gi->type == PRO_AXIS) {
        *static_cast<int *>(d) = gi->id;
        return PRO_TK_USER_ABORT;
    }
    return PRO_TK_NO_ERROR;
}

ProError find_axis_feat_cb(ProFeature *f, ProError st, ProAppData data) {
    if (st != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    auto *af = static_cast<AxisFinder *>(data);
    ProFeatStatus fs = PRO_FEAT_INVALID;
    if (ProFeatureStatusGet(f, &fs) != PRO_TK_NO_ERROR || fs != PRO_FEAT_ACTIVE)
        return PRO_TK_NO_ERROR;
    if (!af->want_upper.empty()) {
        ProName fn = {};
        if (ProModelitemNameGet(f, fn) != PRO_TK_NO_ERROR ||
            to_upper_ascii(utf8(fn)) != af->want_upper)
            return PRO_TK_NO_ERROR;
    }
    int gid = -1;
    ProFeatureGeomitemVisit(f, PRO_AXIS, find_axis_geom_cb, nullptr, &gid);
    if (gid >= 0) {
        af->geom_id = gid;
        return PRO_TK_USER_ABORT;
    }
    return PRO_TK_NO_ERROR;
}

// Resolve a constraint reference (Selector v2, datum_plane, csys, axis, or surface ID) in `target_mdl`.
// If `comp_path_opt` is non-empty, allocates ProSelection with full multi-level ProAsmcomppathInit!
ProError resolve_constraint_selection(DaemonSessionState &session, ProSolid root_asm,
                                      ProMdl target_mdl, const std::vector<int> &comp_path_ids,
                                      const J &ref_spec, ProSelection &out_sel,
                                      ProDatumside &out_side, std::string &out_err) {
    out_sel = nullptr;
    out_side = PRO_DATUM_SIDE_NONE;
    ProModelitem mi = {};

    auto make_sel = [&]() -> ProError {
        ProIdTable id_tab = {};
        int depth = static_cast<int>(
            std::min<size_t>(comp_path_ids.size(), PRO_MAX_ASSEM_LEVEL));
        for (int i = 0; i < depth; ++i)
            id_tab[i] = comp_path_ids[static_cast<size_t>(i)];
        ProAsmcomppath cpath = {};
        ProError perr = ProAsmcomppathInit(root_asm, id_tab, depth, &cpath);
        if (perr != PRO_TK_NO_ERROR)
            return perr;
        return ProSelectionAlloc(&cpath, &mi, &out_sel);
    };

    if (ref_spec.is_string()) {
        std::string s = ref_spec.get<std::string>();
        int sid = find_datum_plane_sid(target_mdl, s);
        if (sid >= 0) {
            ProModelitemInit(target_mdl, sid, PRO_SURFACE, &mi);
            out_side = PRO_DATUM_SIDE_YELLOW;
            return make_sel();
        }
        int cid = find_csys_id(target_mdl, s);
        if (cid >= 0) {
            ProModelitemInit(target_mdl, cid, PRO_CSYS, &mi);
            return make_sel();
        }
        out_err = "Could not resolve string constraint reference: " + s;
        return PRO_TK_E_NOT_FOUND;
    }

    if (!ref_spec.is_object()) {
        out_err = "Constraint reference must be a string or JSON object.";
        return PRO_TK_BAD_INPUTS;
    }

    if (ref_spec.contains("side") && ref_spec["side"].is_string()) {
        std::string ss = to_upper_ascii(ref_spec["side"].get<std::string>());
        if (ss == "YELLOW")
            out_side = PRO_DATUM_SIDE_YELLOW;
        else if (ss == "RED")
            out_side = PRO_DATUM_SIDE_RED;
    }

    const std::string kind = ref_spec.value("kind", "");
    if (kind == "csys") {
        int cid = ref_spec.contains("id") && ref_spec["id"].is_number_integer()
                      ? ref_spec["id"].get<int>()
                      : find_csys_id(target_mdl, ref_spec.value("name", ""));
        if (cid < 0) {
            out_err = "CSYS reference not found in model.";
            return PRO_TK_E_NOT_FOUND;
        }
        ProModelitemInit(target_mdl, cid, PRO_CSYS, &mi);
        return make_sel();
    }
    if (kind == "datum_plane" || kind == "datum") {
        std::string ax = ref_spec.value("axis", ref_spec.value("plane", ref_spec.value("name", "XY")));
        int sid = ref_spec.contains("id") && ref_spec["id"].is_number_integer()
                      ? ref_spec["id"].get<int>()
                      : find_datum_plane_sid(target_mdl, ax);
        if (sid < 0) {
            out_err = "Datum plane reference not found: " + ax;
            return PRO_TK_E_NOT_FOUND;
        }
        ProModelitemInit(target_mdl, sid, PRO_SURFACE, &mi);
        if (out_side == PRO_DATUM_SIDE_NONE)
            out_side = PRO_DATUM_SIDE_YELLOW;
        return make_sel();
    }
    if (kind == "axis") {
        int aid = ref_spec.contains("id") && ref_spec["id"].is_number_integer()
                      ? ref_spec["id"].get<int>()
                      : -1;
        if (aid < 0) {
            AxisFinder af;
            af.want_upper = to_upper_ascii(ref_spec.value("name", ""));
            ProSolidFeatVisit(static_cast<ProSolid>(target_mdl), find_axis_feat_cb, nullptr, &af);
            aid = af.geom_id;
        }
        if (aid < 0) {
            out_err = "Axis reference not found in model.";
            return PRO_TK_E_NOT_FOUND;
        }
        ProModelitemInit(target_mdl, aid, PRO_AXIS, &mi);
        return make_sel();
    }
    if (kind == "surface" && ref_spec.contains("id") && ref_spec["id"].is_number_integer()) {
        ProModelitemInit(target_mdl, ref_spec["id"].get<int>(), PRO_SURFACE, &mi);
        if (out_side == PRO_DATUM_SIDE_NONE)
            out_side = PRO_DATUM_SIDE_YELLOW;
        return make_sel();
    }

    // Selector v2 object ({select: "face"|"datum", where: {...}})
    if (ref_spec.contains("select")) {
        std::string sk = ref_spec.value("select", "face");
        if (sk == "datum") {
            const J &w = ref_spec.contains("where") ? ref_spec["where"] : J::object();
            std::string ax = w.value("axis", w.value("name", "z"));
            int sid = find_datum_plane_sid(target_mdl, ax);
            if (sid < 0) {
                out_err = "Selector v2 datum plane not found: " + ax;
                return PRO_TK_E_NOT_FOUND;
            }
            ProModelitemInit(target_mdl, sid, PRO_SURFACE, &mi);
            if (out_side == PRO_DATUM_SIDE_NONE)
                out_side = PRO_DATUM_SIDE_YELLOW;
            return make_sel();
        }
        try {
            J resolved;
            try {
                resolved = resolve_selector_v2_public(session, target_mdl, ref_spec, "face");
            } catch (const std::exception &) {
                if (!ref_spec.contains("expected_count")) {
                    J relaxed = ref_spec;
                    relaxed["cardinality"] = "many";
                    J cand = resolve_selector_v2_public(session, target_mdl, relaxed, "face");
                    // Accept Creo's 2x 180-deg split half-cylinder/cone surfaces automatically
                    if (cand.is_array() && !cand.empty() && cand[0].contains("id")) {
                        ProSurface srf = nullptr;
                        ProGeomitemdata *gd = nullptr;
                        bool is_cyl = false;
                        if (ProSurfaceInit(static_cast<ProSolid>(target_mdl),
                                           cand[0]["id"].get<int>(), &srf) == PRO_TK_NO_ERROR &&
                            srf && ProSurfaceDataGet(srf, &gd) == PRO_TK_NO_ERROR && gd) {
                            is_cyl = (gd->data.p_surface_data &&
                                      (gd->data.p_surface_data->type == PRO_SRF_CYL ||
                                       gd->data.p_surface_data->type == PRO_SRF_CONE));
                            ProGeomitemdataFree(&gd);
                        }
                        if (is_cyl)
                            resolved = std::move(cand);
                        else
                            throw;
                    } else {
                        throw;
                    }
                } else {
                    throw;
                }
            }
            if (!resolved.is_array() || resolved.empty() || !resolved[0].contains("id")) {
                out_err = "Selector v2 returned no matching geometry in assembly constraint.";
                return PRO_TK_E_NOT_FOUND;
            }
            ProModelitemInit(target_mdl, resolved[0]["id"].get<int>(), PRO_SURFACE, &mi);
            if (out_side == PRO_DATUM_SIDE_NONE)
                out_side = PRO_DATUM_SIDE_YELLOW;
            return make_sel();
        } catch (const std::exception &ex) {
            out_err = ex.what();
            return PRO_TK_E_NOT_FOUND;
        }
    }

    out_err = "Unsupported constraint reference format.";
    return PRO_TK_BAD_INPUTS;
}

// Resolve `asm_comp` (instance alias, model name, or explicit int path array) to target ProMdl & path.
bool resolve_asm_component_target(ProSolid root_asm, const J &cdef,
                                  const std::map<std::string, std::vector<int>> &alias_paths,
                                  ProMdl &out_mdl, std::vector<int> &out_path,
                                  std::string &out_err) {
    out_mdl = root_asm;
    out_path.clear();
    if (!cdef.contains("asm_comp") || cdef["asm_comp"].is_null())
        return true;
    const J &ac = cdef["asm_comp"];
    if (ac.is_array()) {
        for (const auto &v : ac) {
            if (v.is_number_integer())
                out_path.push_back(v.get<int>());
        }
    } else if (ac.is_string()) {
        std::string key = to_upper_ascii(ac.get<std::string>());
        if (key.empty() || key == "ROOT" || key == "SELF")
            return true;
        auto it = alias_paths.find(key);
        if (it == alias_paths.end())
            it = alias_paths.find(strip_model_ext(key));
        if (it == alias_paths.end()) {
            out_err = "Assembly reference component not found: " + ac.get<std::string>();
            return false;
        }
        out_path = it->second;
    }
    if (out_path.empty())
        return true;

    ProIdTable id_tab = {};
    int depth = static_cast<int>(std::min<size_t>(out_path.size(), PRO_MAX_ASSEM_LEVEL));
    for (int i = 0; i < depth; ++i)
        id_tab[i] = out_path[static_cast<size_t>(i)];
    ProAsmcomppath cpath = {};
    if (ProAsmcomppathInit(root_asm, id_tab, depth, &cpath) != PRO_TK_NO_ERROR ||
        ProAsmcomppathMdlGet(&cpath, &out_mdl) != PRO_TK_NO_ERROR || !out_mdl) {
        out_err = "Failed to resolve nested ProAsmcomppath to component model.";
        return false;
    }
    return true;
}

std::vector<AllowlistRule> parse_allowlist(const J &req) {
    std::vector<AllowlistRule> rules;
    if (!req.contains("interference_allowlist") || !req["interference_allowlist"].is_array())
        return rules;
    for (const auto &item : req["interference_allowlist"]) {
        if (!item.is_object() || !item.contains("pair") || !item["pair"].is_array() ||
            item["pair"].size() != 2)
            continue;
        AllowlistRule r;
        r.a_upper = strip_model_ext(item["pair"][0].get<std::string>());
        r.b_upper = strip_model_ext(item["pair"][1].get<std::string>());
        if (item.contains("max_volume_mm3") && item["max_volume_mm3"].is_number())
            r.max_vol_mm3 = item["max_volume_mm3"].get<double>();
        r.reason = item.value("reason", "intentional_fit");
        rules.push_back(std::move(r));
    }
    return rules;
}

const AllowlistRule *match_allowlist(const std::vector<AllowlistRule> &rules,
                                     const std::string &m1, const std::string &inst1,
                                     const std::string &m2, const std::string &inst2,
                                     double vol_mm3) {
    std::string u_m1 = strip_model_ext(m1), u_i1 = strip_model_ext(inst1);
    std::string u_m2 = strip_model_ext(m2), u_i2 = strip_model_ext(inst2);
    auto match_one = [](const std::string &want, const std::string &m, const std::string &inst) {
        return want == "*" || want == m || want == inst;
    };
    for (const auto &r : rules) {
        bool fwd = match_one(r.a_upper, u_m1, u_i1) && match_one(r.b_upper, u_m2, u_i2);
        bool rev = match_one(r.a_upper, u_m2, u_i2) && match_one(r.b_upper, u_m1, u_i1);
        if ((fwd || rev) && vol_mm3 <= r.max_vol_mm3 + 1e-6)
            return &r;
    }
    return nullptr;
}

void compute_assembly_interference_exact(
    ProMdl asm_mdl, double mm_scale, const std::vector<LeafInstance> &leaves,
    std::vector<ExactInterfPair> &out_pairs,
    std::set<std::pair<size_t, size_t>> *out_interf_leaf_pairs, bool include_touching) {
    out_pairs.clear();
    if (!asm_mdl || leaves.size() < 2)
        return;

    // Skip pure reference AAX skeleton parts so non-solid skeletons never pollute interference checks.
    std::vector<bool> skip_leaf(leaves.size(), false);
    for (size_t i = 0; i < leaves.size(); ++i) {
        if (!leaves[i].mdl) {
            skip_leaf[i] = true;
            continue;
        }
        ProBoolean is_skel = PRO_B_FALSE;
        if (ProMdlIsSkeleton(leaves[i].mdl, &is_skel) == PRO_TK_NO_ERROR &&
            is_skel == PRO_B_TRUE) {
            skip_leaf[i] = true;
        }
    }

    auto aabb_pair_dist = [](const LeafInstance &a, const LeafInstance &b) -> double {
        if (!a.bbox_valid || !b.bbox_valid)
            return 0.0; // Conservative: always test if solid outline unavailable
        double d2 = 0.0;
        for (int k = 0; k < 3; ++k) {
            double gap = 0.0;
            if (a.world_bbox_max[k] < b.world_bbox_min[k])
                gap = b.world_bbox_min[k] - a.world_bbox_max[k];
            else if (b.world_bbox_max[k] < a.world_bbox_min[k])
                gap = a.world_bbox_min[k] - b.world_bbox_max[k];
            d2 += gap * gap;
        }
        return std::sqrt(d2);
    };

    // Broad-phase AABB overlap filter (0.10 mm tolerance catches all touching/penetrating pairs,
    // scaling effortlessly to 300+ part assemblies without ProFitGlobalinterferenceCompute crosstalk!).
    std::vector<std::pair<size_t, size_t>> cand_pairs;
    for (size_t i = 0; i < leaves.size(); ++i) {
        if (skip_leaf[i])
            continue;
        for (size_t j = i + 1; j < leaves.size(); ++j) {
            if (skip_leaf[j])
                continue;
            if (aabb_pair_dist(leaves[i], leaves[j]) <= 0.1)
                cand_pairs.push_back({i, j});
        }
    }
    if (cand_pairs.empty())
        return;

    std::vector<ProSelection> leaf_sels(leaves.size(), nullptr);
    auto ensure_leaf_sel = [&](size_t idx) -> ProSelection {
        if (leaf_sels[idx])
            return leaf_sels[idx];
        ProIdTable id_tab = {};
        int depth = static_cast<int>(
            std::min<size_t>(leaves[idx].comp_id_path.size(), PRO_MAX_ASSEM_LEVEL));
        for (int k = 0; k < depth; ++k)
            id_tab[k] = leaves[idx].comp_id_path[static_cast<size_t>(k)];
        ProAsmcomppath cpath = {};
        ProModelitem lmi = {};
        if (ProAsmcomppathInit(static_cast<ProSolid>(asm_mdl), id_tab, depth, &cpath) ==
                PRO_TK_NO_ERROR &&
            ProMdlToModelitem(leaves[idx].mdl, &lmi) == PRO_TK_NO_ERROR) {
            ProSelectionAlloc(&cpath, &lmi, &leaf_sels[idx]);
        }
        return leaf_sels[idx];
    };

    const double vol_scale = mm_scale * mm_scale * mm_scale;
    for (const auto &pr : cand_pairs) {
        const size_t i = pr.first;
        const size_t j = pr.second;
        ProSelection s1 = ensure_leaf_sel(i);
        ProSelection s2 = ensure_leaf_sel(j);
        if (!s1 || !s2)
            continue;
        // Defensive owner check: both selections are strictly bound to asm_mdl.
        if (!verify_interference_sel_owner(s1, asm_mdl) ||
            !verify_interference_sel_owner(s2, asm_mdl))
            continue;

        ProInterferenceData idata = nullptr;
        ProError icerr = ProFitInterferenceCompute(s1, s2, PRO_B_FALSE, PRO_B_FALSE, &idata);
        if (icerr == PRO_TK_NO_ERROR) {
            if (!idata)
                continue; // Confirmed zero interference
            double vol_native = 0.0;
            ProError verr = ProFitInterferencevolumeCompute(idata, &vol_native);
            ProInterferenceDataFree(idata);
            if (verr == PRO_TK_NO_ERROR && std::isfinite(vol_native)) {
                double vol_mm3 = std::max(0.0, vol_native * vol_scale);
                if (vol_mm3 > 1e-5) {
                    if (out_interf_leaf_pairs)
                        out_interf_leaf_pairs->insert({i, j});
                    out_pairs.push_back(ExactInterfPair{
                        i, j, leaves[i].model_name, leaves[i].instance_name,
                        leaves[i].comp_id_path, leaves[j].model_name, leaves[j].instance_name,
                        leaves[j].comp_id_path, vol_mm3, 0, 0});
                } else if (include_touching) {
                    out_pairs.push_back(ExactInterfPair{
                        i, j, leaves[i].model_name, leaves[i].instance_name,
                        leaves[i].comp_id_path, leaves[j].model_name, leaves[j].instance_name,
                        leaves[j].comp_id_path, 0.0, 2, 0});
                }
            } else {
                if (out_interf_leaf_pairs)
                    out_interf_leaf_pairs->insert({i, j});
                out_pairs.push_back(ExactInterfPair{
                    i, j, leaves[i].model_name, leaves[i].instance_name, leaves[i].comp_id_path,
                    leaves[j].model_name, leaves[j].instance_name, leaves[j].comp_id_path, 0.0, 1,
                    static_cast<int>(verr)});
            }
        } else if (icerr == PRO_TK_INCOMPLETE || icerr == PRO_TK_NOT_VALID) {
            if (idata)
                ProInterferenceDataFree(idata);
            if (out_interf_leaf_pairs)
                out_interf_leaf_pairs->insert({i, j});
            out_pairs.push_back(ExactInterfPair{
                i, j, leaves[i].model_name, leaves[i].instance_name, leaves[i].comp_id_path,
                leaves[j].model_name, leaves[j].instance_name, leaves[j].comp_id_path, 0.0, 1,
                static_cast<int>(icerr)});
        } else {
            if (idata)
                ProInterferenceDataFree(idata);
        }
    }

    for (auto &s : leaf_sels)
        if (s)
            ProSelectionFree(&s);
}

void compute_assembly_interference_exact_for_asm(ProMdl asm_mdl, double mm_scale,
                                                 std::vector<ExactInterfPair> &out_pairs,
                                                 bool include_touching) {
    out_pairs.clear();
    if (!asm_mdl)
        return;
    std::vector<LeafInstance> leaves;
    WalkCtx wctx;
    wctx.root_asm = static_cast<ProSolid>(asm_mdl);
    wctx.root_mm_scale = mm_scale;
    wctx.leaves = &leaves;
    wctx.collect_geom = true;
    walk_assembly_recursive(wctx, asm_mdl, "");
    if (leaves.size() < 2)
        return;
    ScopedAsmFitWindow fit_win;
    fit_win.ensure(asm_mdl);
    compute_assembly_interference_exact(asm_mdl, mm_scale, leaves, out_pairs, nullptr,
                                        include_touching);
}

void evaluate_interference_and_clearance(ProMdl asm_mdl, double mm_scale,
                                         const std::vector<LeafInstance> &leaves,
                                         const std::vector<AllowlistRule> &allow_rules,
                                         bool check_interf, bool compute_clr,
                                         J &out_interference, J &out_clearances,
                                         double &out_min_clearance_mm,
                                         double clearance_max_dist_mm) {
    out_interference = {{"verdict", "PASS"},
                        {"total_pairs", 0},
                        {"failed_pairs", 0},
                        {"allowed_pairs", 0},
                        {"items", J::array()}};
    out_clearances = J::array();
    out_min_clearance_mm = -1.0;
    if (leaves.size() < 2)
        return;

    std::set<std::pair<size_t, size_t>> interfering_leaf_pairs;
    int total_failed_pairs = 0;
    int total_allowed_pairs = 0;

    // Ensure assembly has a lightweight bare window display context (zero MainTreeTabLay UAF!)
    ScopedAsmFitWindow fit_win;
    if (check_interf) {
        fit_win.ensure(asm_mdl);
    }

    if (check_interf) {
        // Use exact per-pair ProAsmcomppath(owner = asm_mdl) ProFitInterferenceCompute:
        // 100% immune to Creo 12.4 ProFitGlobalinterferenceCompute cross-assembly active-window crosstalk!
        std::vector<ExactInterfPair> exact_pairs;
        compute_assembly_interference_exact(asm_mdl, mm_scale, leaves, exact_pairs,
                                            &interfering_leaf_pairs, false);
        J items = J::array();
        for (const auto &ep : exact_pairs) {
            if (ep.status_kind == 1) {
                total_failed_pairs++;
                items.push_back({
                    {"part_1", ep.part_1},
                    {"instance_1", ep.instance_1},
                    {"comp_path_1", ep.path_1},
                    {"part_2", ep.part_2},
                    {"instance_2", ep.instance_2},
                    {"comp_path_2", ep.path_2},
                    {"volume_mm3", -1.0},
                    {"status", "ERROR"},
                    {"volume_error_code", ep.volume_error_code},
                });
                continue;
            }
            const AllowlistRule *hit = match_allowlist(allow_rules, ep.part_1, ep.instance_1,
                                                       ep.part_2, ep.instance_2, ep.volume_mm3);
            std::string st_str = hit ? "PASS_WITH_INTENT" : "FAIL";
            if (hit)
                total_allowed_pairs++;
            else
                total_failed_pairs++;

            J ij = {
                {"part_1", ep.part_1},
                {"instance_1", ep.instance_1},
                {"comp_path_1", ep.path_1},
                {"part_2", ep.part_2},
                {"instance_2", ep.instance_2},
                {"comp_path_2", ep.path_2},
                {"volume_mm3", std::round(ep.volume_mm3 * 10000.0) / 10000.0},
                {"status", st_str},
            };
            if (hit)
                ij["allowlist_reason"] = hit->reason;
            items.push_back(std::move(ij));
        }

        std::string verdict = total_failed_pairs > 0 ? "FAIL"
                              : total_allowed_pairs > 0 ? "PASS_WITH_INTENT"
                                                        : "PASS";
        out_interference = {
            {"verdict", verdict},
            {"total_pairs", items.size()},
            {"failed_pairs", total_failed_pairs},
            {"allowed_pairs", total_allowed_pairs},
            {"items", std::move(items)},
        };
    }

    if (compute_clr) {
        // Broad-phase AABB distance filter: zero hard-cap missed detections on 300+ part assemblies!
        auto aabb_pair_dist = [](const LeafInstance &a, const LeafInstance &b) -> double {
            if (!a.bbox_valid || !b.bbox_valid)
                return 0.0;
            double d2 = 0.0;
            for (int k = 0; k < 3; ++k) {
                double gap = 0.0;
                if (a.world_bbox_max[k] < b.world_bbox_min[k])
                    gap = b.world_bbox_min[k] - a.world_bbox_max[k];
                else if (b.world_bbox_max[k] < a.world_bbox_min[k])
                    gap = a.world_bbox_min[k] - b.world_bbox_max[k];
                d2 += gap * gap;
            }
            return std::sqrt(d2);
        };

        struct PairCand {
            size_t i;
            size_t j;
            double aabb_dist;
        };
        std::vector<PairCand> near_pairs;
        std::vector<PairCand> far_pairs;
        const double max_d = (clearance_max_dist_mm > 0.0) ? clearance_max_dist_mm : 10.0;
        for (size_t i = 0; i < leaves.size(); ++i) {
            for (size_t j = i + 1; j < leaves.size(); ++j) {
                if (interfering_leaf_pairs.count({i, j}))
                    continue;
                double d = aabb_pair_dist(leaves[i], leaves[j]);
                if (d <= max_d)
                    near_pairs.push_back({i, j, d});
                else if (near_pairs.empty())
                    far_pairs.push_back({i, j, d});
            }
        }
        // If no pairs are within max_d, still evaluate the 16 closest pairs globally so min_clearance_mm is accurate
        if (near_pairs.empty() && !far_pairs.empty()) {
            size_t keep = std::min<size_t>(16, far_pairs.size());
            std::partial_sort(far_pairs.begin(), far_pairs.begin() + static_cast<ptrdiff_t>(keep),
                              far_pairs.end(), [](const PairCand &a, const PairCand &b) {
                                  return a.aabb_dist < b.aabb_dist;
                              });
            near_pairs.assign(far_pairs.begin(), far_pairs.begin() + static_cast<ptrdiff_t>(keep));
        } else {
            std::sort(near_pairs.begin(), near_pairs.end(),
                      [](const PairCand &a, const PairCand &b) { return a.aabb_dist < b.aabb_dist; });
        }

        // Only allocate ProSelection handles for leaves actually participating in candidate pairs
        std::vector<ProSelection> leaf_sels(leaves.size(), nullptr);
        auto ensure_leaf_sel = [&](size_t idx) -> ProSelection {
            if (leaf_sels[idx])
                return leaf_sels[idx];
            ProIdTable id_tab = {};
            int depth = static_cast<int>(
                std::min<size_t>(leaves[idx].comp_id_path.size(), PRO_MAX_ASSEM_LEVEL));
            for (int k = 0; k < depth; ++k)
                id_tab[k] = leaves[idx].comp_id_path[static_cast<size_t>(k)];
            ProAsmcomppath cpath = {};
            ProModelitem lmi = {};
            if (ProAsmcomppathInit(static_cast<ProSolid>(asm_mdl), id_tab, depth, &cpath) ==
                    PRO_TK_NO_ERROR &&
                ProMdlToModelitem(leaves[idx].mdl, &lmi) == PRO_TK_NO_ERROR) {
                ProSelectionAlloc(&cpath, &lmi, &leaf_sels[idx]);
            }
            return leaf_sels[idx];
        };

        struct ClrEntry {
            double d_mm;
            J json;
        };
        std::vector<ClrEntry> clr_entries;
        clr_entries.reserve(near_pairs.size());
        double min_clr = 1e18;
        bool has_clr = false;

        for (const auto &pc : near_pairs) {
            ProSelection s1 = ensure_leaf_sel(pc.i);
            ProSelection s2 = ensure_leaf_sel(pc.j);
            if (!s1 || !s2)
                continue;
            double dist = 0.0, proj = 0.0;
            ProBoolean is_int = PRO_B_FALSE;
            Pro3dPnt pnts[2] = {};
            ProError cerr = ProFitClearanceCompute(
                s1, PRO_FIT_INCLUDE_NONE, s2, PRO_FIT_INCLUDE_NONE, PRO_FIT_WHOLE_SURFACE, nullptr,
                PRO_B_FALSE, &dist, &proj, &is_int, pnts);
            if (cerr == PRO_TK_NO_ERROR && std::isfinite(dist)) {
                double d_mm = dist * mm_scale;
                if (d_mm < min_clr) {
                    min_clr = d_mm;
                    has_clr = true;
                }
                // Secondary safety net: if exact surface clearance detects penetration that global pass skipped,
                // compute exact interference volume and NEVER silently pass a penetrated pair as PASS!
                if (check_interf && is_int == PRO_B_TRUE &&
                    !interfering_leaf_pairs.count({pc.i, pc.j})) {
                    ProInterferenceData idata = nullptr;
                    ProError icerr =
                        ProFitInterferenceCompute(s1, s2, PRO_B_FALSE, PRO_B_FALSE, &idata);
                    double vol_mm3 = 0.0;
                    bool got_exact_vol = false;
                    if (icerr == PRO_TK_NO_ERROR && idata) {
                        double vol_native = 0.0;
                        ProError verr = ProFitInterferencevolumeCompute(idata, &vol_native);
                        ProInterferenceDataFree(idata);
                        if (verr == PRO_TK_NO_ERROR && std::isfinite(vol_native)) {
                            vol_mm3 = vol_native * mm_scale * mm_scale * mm_scale;
                            got_exact_vol = (vol_mm3 > 1e-5);
                        }
                    }
                    interfering_leaf_pairs.insert({pc.i, pc.j});
                    const auto &l1 = leaves[pc.i];
                    const auto &l2 = leaves[pc.j];
                    const AllowlistRule *hit =
                        got_exact_vol ? match_allowlist(allow_rules, l1.model_name, l1.instance_name,
                                                        l2.model_name, l2.instance_name, vol_mm3)
                                      : nullptr;
                    std::string st_str = hit ? "PASS_WITH_INTENT" : "FAIL";
                    if (hit)
                        total_allowed_pairs++;
                    else
                        total_failed_pairs++;
                    J ij = {
                        {"part_1", l1.model_name},
                        {"instance_1", l1.instance_name},
                        {"comp_path_1", l1.comp_id_path},
                        {"part_2", l2.model_name},
                        {"instance_2", l2.instance_name},
                        {"comp_path_2", l2.comp_id_path},
                        {"volume_mm3",
                         got_exact_vol ? (std::round(vol_mm3 * 10000.0) / 10000.0) : -1.0},
                        {"status", st_str},
                        {"detected_by", got_exact_vol ? "clearance_exact_volume"
                                                      : "clearance_penetration_fallback"},
                    };
                    if (!got_exact_vol)
                        ij["note"] =
                            "ProFitClearanceCompute detected solid penetration (is_interference=true, icerr=" +
                            std::to_string(static_cast<int>(icerr)) + ").";
                    if (hit)
                        ij["allowlist_reason"] = hit->reason;
                    out_interference["items"].push_back(std::move(ij));
                    out_interference["total_pairs"] = out_interference["items"].size();
                    out_interference["failed_pairs"] = total_failed_pairs;
                    out_interference["allowed_pairs"] = total_allowed_pairs;
                    out_interference["verdict"] = total_failed_pairs > 0 ? "FAIL"
                                                  : total_allowed_pairs > 0 ? "PASS_WITH_INTENT"
                                                                            : "PASS";
                }
                clr_entries.push_back({d_mm, J{
                    {"part_1", leaves[pc.i].model_name},
                    {"instance_1", leaves[pc.i].instance_name},
                    {"part_2", leaves[pc.j].model_name},
                    {"instance_2", leaves[pc.j].instance_name},
                    {"clearance_mm", std::round(d_mm * 10000.0) / 10000.0},
                    {"is_interference", is_int == PRO_B_TRUE},
                    {"point_1",
                     {std::round(pnts[0][0] * mm_scale * 1e4) / 1e4,
                      std::round(pnts[0][1] * mm_scale * 1e4) / 1e4,
                      std::round(pnts[0][2] * mm_scale * 1e4) / 1e4}},
                    {"point_2",
                     {std::round(pnts[1][0] * mm_scale * 1e4) / 1e4,
                      std::round(pnts[1][1] * mm_scale * 1e4) / 1e4,
                      std::round(pnts[1][2] * mm_scale * 1e4) / 1e4}},
                }});
            }
        }
        std::sort(clr_entries.begin(), clr_entries.end(),
                  [](const ClrEntry &a, const ClrEntry &b) { return a.d_mm < b.d_mm; });
        for (auto &ce : clr_entries)
            out_clearances.push_back(std::move(ce.json));
        if (has_clr)
            out_min_clearance_mm = min_clr;
        for (auto &s : leaf_sels)
            if (s)
                ProSelectionFree(&s);
    }
}

} // namespace asm_detail

// ============================================================================
// Command: v2_assemble
// ============================================================================
J handle_v2_assemble(JobContext &ctx, const J &req) {
    using namespace asm_detail;
    namespace fs = std::filesystem;
    const std::string target = req.value("target", "");
    const bool create_mode = req.value("create", false);
    const bool overwrite = req.value("overwrite", false);
    const bool do_save = req.value("save", true);
    const bool do_verify_reload = req.value("verify_reload", true);
    const bool check_interf = req.value("check_interference", true);
    const bool compute_clr = req.value("compute_clearance", true);
    const J actions = req.contains("actions") && req["actions"].is_array() ? req["actions"]
                                                                           : J::array();

    if (target.empty())
        return ctx.err("VALIDATION_ERROR", "target is required for v2_assemble");

    std::wstring raw_path, mname;
    ProMdlType mt = PRO_MDL_ASSEMBLY;
    DaemonSessionState::parse_target_spec(target, raw_path, mname, mt);
    if (mname.empty() || mname.size() >= PRO_MDLNAME_SIZE)
        return ctx.err("VALIDATION_ERROR", "Invalid assembly name (Creo 31-char limit): " + utf8(mname));

    fs::path target_p(raw_path);
    fs::path out_dir;
    fs::path req_work_dir;
    if (req.contains("work_dir") && req["work_dir"].is_string() &&
        !req["work_dir"].get<std::string>().empty()) {
        req_work_dir = fs::path(wide(req["work_dir"].get<std::string>()));
        target_p = target_p.is_absolute() ? target_p : (req_work_dir / target_p);
        out_dir = target_p.parent_path();
    } else {
        out_dir = target_p.has_parent_path() ? target_p.parent_path() : fs::current_path();
    }
    std::error_code ec;
    fs::create_directories(out_dir, ec);
    out_dir = fs::absolute(out_dir, ec);
    if (!req_work_dir.empty())
        req_work_dir = fs::absolute(req_work_dir, ec);

    ctx.set_stage("asm_open_or_create");
    ProMdlName mn = {};
    wcscpy_s(mn, PRO_MDLNAME_SIZE, mname.c_str());
    ProMdl asm_mdl = nullptr;
    bool in_session =
        (ProMdlnameInit(mn, PRO_MDLFILE_ASSEMBLY, &asm_mdl) == PRO_TK_NO_ERROR && asm_mdl);
    bool created_fresh = false;

    if (create_mode) {
        if (in_session) {
            if (!overwrite) {
                return ctx.err("VALIDATION_ERROR",
                               "Assembly '" + utf8(mname) +
                                   "' already exists in Creo session (create=true refuses overwrite).",
                               "asm_preflight");
            }
            ctx.session.forget_loaded(asm_mdl);
            int wid = -1;
            if (ProMdlWindowGet(asm_mdl, &wid) == PRO_TK_NO_ERROR && wid >= 0)
                asm_detail::safe_delete_window(wid);
            ProMdlErase(asm_mdl);
            asm_mdl = nullptr;
        }
        std::wstring disk_ex =
            DaemonSessionState::resolve_disk_file((out_dir / (mname + L".asm")).wstring());
        if (!disk_ex.empty() && !overwrite) {
            return ctx.err("VALIDATION_ERROR",
                           "Target assembly already exists on disk: " + utf8(disk_ex) +
                               " (create=true refuses overwrite).",
                           "asm_preflight");
        }
        std::wstring tmpl = asm_template_path(req);
        if (tmpl.empty())
            return ctx.err("VALIDATION_ERROR",
                           "Creo mmns_asm_design template not found (set CREO_ROOT or template_path).");

        std::wstring tmpl_stem = fs::path(tmpl).stem().wstring();
        ProMdlName tmn = {};
        wcscpy_s(tmn, PRO_MDLNAME_SIZE, tmpl_stem.c_str());
        ProMdl tmpl_mdl = nullptr;
        bool tmpl_already =
            (ProMdlnameInit(tmn, PRO_MDLFILE_ASSEMBLY, &tmpl_mdl) == PRO_TK_NO_ERROR && tmpl_mdl);
        if (!tmpl_already) {
            ProPath tp = {};
            wcscpy_s(tp, PRO_PATH_SIZE, tmpl.c_str());
            ProError lerr = ProMdlFiletypeLoad(tp, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &tmpl_mdl);
            if (lerr != PRO_TK_NO_ERROR || !tmpl_mdl)
                return ctx.err("REGEN_FAILED", "Failed to load assembly template", "asm_create",
                               static_cast<int>(lerr));
        }
        ProError cerr = ProMdlnameCopy(tmpl_mdl, mn, &asm_mdl);
        if (!tmpl_already && tmpl_mdl)
            ProMdlErase(tmpl_mdl);
        if (cerr != PRO_TK_NO_ERROR || !asm_mdl)
            return ctx.err("REGEN_FAILED", "ProMdlnameCopy from assembly template failed",
                           "asm_create", static_cast<int>(cerr));
        created_fresh = true;
        // Lock newly created assembly to unified 0.001mm absolute accuracy (template defaults to 0.01mm)
        const double init_acc = req.value("accuracy_mm", 0.001);
        if (std::isfinite(init_acc) && init_acc > 0.0)
            apply_absolute_accuracy_mm(ctx.session, asm_mdl, init_acc);
    } else if (!in_session) {
        ScopedWorkDir wd_load(out_dir.wstring());
        bool loaded_by_daemon = false;
        std::string lmsg;
        ProError lerr = ctx.session.resolve_or_load_model(utf8(target_p.wstring()), asm_mdl,
                                                          loaded_by_daemon, lmsg);
        if (lerr != PRO_TK_NO_ERROR || !asm_mdl)
            return ctx.err("VALIDATION_ERROR", lmsg, "asm_load", static_cast<int>(lerr));
    }
    if (!created_fresh && req.contains("accuracy_mm") && req["accuracy_mm"].is_number()) {
        const double want_acc = req["accuracy_mm"].get<double>();
        if (std::isfinite(want_acc) && want_acc > 0.0)
            apply_absolute_accuracy_mm(ctx.session, asm_mdl, want_acc);
    }

    std::vector<int> added_comp_ids;
    auto abort_cleanup = [&]() {
        if (!asm_mdl)
            return;
        if (created_fresh) {
            ctx.session.forget_loaded(asm_mdl);
            ProMdlErase(asm_mdl);
            asm_mdl = nullptr;
        } else if (!added_comp_ids.empty()) {
            // Roll back components added during this failed edit-existing transaction
            int *del_arr = nullptr;
            ProFeatureDeleteOptions *dopts = nullptr;
            if (ProArrayAlloc(static_cast<int>(added_comp_ids.size()), sizeof(int), 1,
                              reinterpret_cast<ProArray *>(&del_arr)) == PRO_TK_NO_ERROR &&
                ProArrayAlloc(1, sizeof(ProFeatureDeleteOptions), 1,
                              reinterpret_cast<ProArray *>(&dopts)) == PRO_TK_NO_ERROR) {
                for (size_t k = 0; k < added_comp_ids.size(); ++k)
                    del_arr[k] = added_comp_ids[k];
                dopts[0] = PRO_FEAT_DELETE_CLIP;
                ProFeatureWithoptionsDelete(static_cast<ProSolid>(asm_mdl), del_arr, dopts,
                                            PRO_REGEN_NO_FLAGS);
            }
            if (del_arr)
                ProArrayFree(reinterpret_cast<ProArray *>(&del_arr));
            if (dopts)
                ProArrayFree(reinterpret_cast<ProArray *>(&dopts));
            added_comp_ids.clear();
        }
    };

    const double mm_scale = get_asm_mm_scale(ctx.session, asm_mdl);
    const ProSolid asm_solid = static_cast<ProSolid>(asm_mdl);

    // Incremental alias -> comp_id_path index (O(N) total instead of O(N^2) full-tree outline rescans!)
    std::map<std::string, std::vector<int>> live_alias_paths;
    {
        WalkCtx w{asm_solid, mm_scale, {}, nullptr, nullptr, nullptr, &live_alias_paths, "", false};
        walk_assembly_recursive(w, asm_mdl, "");
    }
    auto register_placed_aliases = [&](int comp_id, ProMdl child_mdl,
                                       const std::string &inst_name) {
        std::vector<int> cpath = {comp_id};
        ProMdlName cmn = {};
        std::string child_mname;
        if (ProMdlMdlnameGet(child_mdl, cmn) == PRO_TK_NO_ERROR)
            child_mname = utf8(cmn);
        live_alias_paths[to_upper_ascii(inst_name)] = cpath;
        if (!child_mname.empty())
            live_alias_paths.emplace(to_upper_ascii(child_mname), cpath);
        ProMdlType ctype = PRO_MDL_PART;
        if (ProMdlTypeGet(child_mdl, &ctype) == PRO_TK_NO_ERROR && ctype == PRO_MDL_ASSEMBLY) {
            WalkCtx w{asm_solid, mm_scale, cpath, nullptr, nullptr, nullptr, &live_alias_paths,
                      "", false};
            walk_assembly_recursive(w, child_mdl, inst_name + "/");
        }
    };
    auto remove_comp_aliases = [&](int comp_id) {
        for (auto it = live_alias_paths.begin(); it != live_alias_paths.end();) {
            if (!it->second.empty() && it->second[0] == comp_id)
                it = live_alias_paths.erase(it);
            else
                ++it;
        }
    };

    std::vector<std::string> placed_names;
    std::vector<std::string> removed_names;
    J asm_warnings = J::array();
    J snapshots_json = J::array();
    bool has_snapshots = false;

    for (size_t ai = 0; ai < actions.size(); ++ai) {
        const J &act = actions[ai];
        const std::string kind = act.value("action", "place");
        ctx.set_stage("asm_" + kind, static_cast<int>(ai));

        if (kind == "snapshot") {
            J snames = J::array();
            std::string serr;
            if (!execute_snapshot_action(asm_mdl, act, mm_scale, live_alias_paths, snames, serr)) {
                abort_cleanup();
                return ctx.err("REGEN_FAILED", serr, "asm_snapshot", nullptr, static_cast<int>(ai));
            }
            snapshots_json = std::move(snames);
            has_snapshots = true;
            continue;
        }

        if (kind == "remove") {
            std::string inst = act.value("instance_name", act.value("component", ""));
            int comp_id = act.value("comp_id", -1);
            if (comp_id < 0 && !inst.empty()) {
                auto it = live_alias_paths.find(to_upper_ascii(inst));
                if (it != live_alias_paths.end() && it->second.size() == 1)
                    comp_id = it->second[0];
            }
            if (comp_id < 0) {
                abort_cleanup();
                return ctx.err("VALIDATION_ERROR",
                               "Component to remove not found: " + inst, "asm_remove", nullptr,
                               static_cast<int>(ai));
            }
            int *ids = nullptr;
            ProArrayAlloc(1, sizeof(int), 1, reinterpret_cast<ProArray *>(&ids));
            ids[0] = comp_id;
            ProFeatureDeleteOptions *dopts = nullptr;
            ProArrayAlloc(1, sizeof(ProFeatureDeleteOptions), 1,
                          reinterpret_cast<ProArray *>(&dopts));
            dopts[0] = PRO_FEAT_DELETE_CLIP;
            ProError derr = ProFeatureWithoptionsDelete(asm_solid, ids, dopts, PRO_REGEN_NO_FLAGS);
            ProArrayFree(reinterpret_cast<ProArray *>(&dopts));
            ProArrayFree(reinterpret_cast<ProArray *>(&ids));
            if (derr != PRO_TK_NO_ERROR) {
                abort_cleanup();
                return ctx.err("REGEN_FAILED", "Failed to remove assembly component", "asm_remove",
                               static_cast<int>(derr), static_cast<int>(ai));
            }
            remove_comp_aliases(comp_id);
            removed_names.push_back(inst.empty() ? std::to_string(comp_id) : inst);
            continue;
        }

        if (kind == "place") {
            std::string comp_spec = act.value("component", "");
            if (comp_spec.empty()) {
                abort_cleanup();
                return ctx.err("VALIDATION_ERROR", "component is required for action='place'",
                               "asm_place", nullptr, static_cast<int>(ai));
            }
            // True-name shared ProMdl resolution (ZERO renaming! Identical parts reuse 1 ProMdl!)
            // If `comp_spec` is a relative path and was evicted by LRU(8), fall back to out_dir / work_dir.
            ProMdl child_mdl = nullptr;
            bool child_loaded = false;
            std::string cerr_msg;
            fs::path comp_p(wide(comp_spec));
            ProError lerr = PRO_TK_E_NOT_FOUND;
            if (comp_p.is_absolute() && comp_p.has_parent_path()) {
                ScopedWorkDir wd_abs(comp_p.parent_path().wstring());
                lerr = ctx.session.resolve_or_load_model(comp_spec, child_mdl, child_loaded,
                                                         cerr_msg);
            } else {
                lerr = ctx.session.resolve_or_load_model(comp_spec, child_mdl, child_loaded,
                                                         cerr_msg);
            }
            if ((lerr != PRO_TK_NO_ERROR || !child_mdl) && !comp_p.is_absolute()) {
                std::wstring comp_w = wide(comp_spec);
                std::vector<fs::path> search_dirs;
                if (!out_dir.empty())
                    search_dirs.push_back(out_dir);
                if (!req_work_dir.empty() && req_work_dir != out_dir)
                    search_dirs.push_back(req_work_dir);

                std::wstring resolved_abs;
                fs::path matched_dir;
                for (const auto &sdir : search_dirs) {
                    std::wstring cand = DaemonSessionState::resolve_disk_file((sdir / comp_w).wstring());
                    if (cand.empty() && fs::path(comp_w).extension().empty()) {
                        cand = DaemonSessionState::resolve_disk_file((sdir / (comp_w + L".prt")).wstring());
                        if (cand.empty())
                            cand = DaemonSessionState::resolve_disk_file((sdir / (comp_w + L".asm")).wstring());
                    }
                    if (!cand.empty()) {
                        resolved_abs = cand;
                        matched_dir = fs::path(cand).parent_path();
                        break;
                    }
                }
                if (!resolved_abs.empty()) {
                    ScopedWorkDir wd_child(matched_dir.wstring());
                    lerr = ctx.session.resolve_or_load_model(utf8(resolved_abs), child_mdl,
                                                             child_loaded, cerr_msg);
                }
            }
            if (lerr != PRO_TK_NO_ERROR || !child_mdl) {
                abort_cleanup();
                return ctx.err("VALIDATION_ERROR", cerr_msg, "asm_place_load",
                               static_cast<int>(lerr), static_cast<int>(ai), comp_spec, nullptr, "",
                               J{{"component", comp_spec}});
            }

            // Reject Creo AAX skeleton models on ordinary 'place' with an actionable diagnostic.
            ProBoolean child_is_skel = PRO_B_FALSE;
            if (ProMdlIsSkeleton(child_mdl, &child_is_skel) == PRO_TK_NO_ERROR &&
                child_is_skel == PRO_B_TRUE) {
                ProMdlName smn = {};
                std::string skel_nm = comp_spec;
                if (ProMdlMdlnameGet(child_mdl, smn) == PRO_TK_NO_ERROR && smn[0])
                    skel_nm = utf8(smn);
                abort_cleanup();
                return ctx.err(
                    "VALIDATION_ERROR",
                    "Component '" + skel_nm +
                        "' is a Creo AAX skeleton model and cannot be placed via ordinary 'place'; "
                        "use action='create_skeleton' on the target assembly or mount a regular part.",
                    "asm_place", nullptr, static_cast<int>(ai), skel_nm, nullptr,
                    "Use action='create_skeleton' on the target assembly to attach an AAX skeleton, "
                    "or pass a regular .prt/.asm to action='place'.",
                    J{{"component", skel_nm}, {"is_skeleton", true}});
            }

            ProMatrix init_pos = {};
            set_identity_matrix(init_pos);
            bool has_transform = act.contains("transform") && act["transform"].is_object();
            if (has_transform)
                build_transform_matrix(act["transform"], mm_scale, init_pos);

            ProAsmcomp comp = {};
            ProError aerr = ProAsmcompAssemble(static_cast<ProAssembly>(asm_mdl),
                                               static_cast<ProSolid>(child_mdl), init_pos, &comp);
            if (aerr != PRO_TK_NO_ERROR) {
                ProMdlName cmn = {};
                std::string comp_nm = comp_spec;
                if (ProMdlMdlnameGet(child_mdl, cmn) == PRO_TK_NO_ERROR && cmn[0])
                    comp_nm = utf8(cmn);
                abort_cleanup();
                return ctx.err("REGEN_FAILED",
                               "ProAsmcompAssemble failed for component '" + comp_nm + "' (" +
                                   std::to_string(static_cast<int>(aerr)) + ")",
                               "asm_place", static_cast<int>(aerr), static_cast<int>(ai), comp_nm,
                               nullptr, "", J{{"component", comp_nm}});
            }
            added_comp_ids.push_back(comp.id);

            // Optional logical instance alias on the assembly feature (NEVER renames child ProMdl!)
            std::string inst_name = act.value("instance_name", "");
            if (!inst_name.empty()) {
                std::wstring wn = wide(inst_name);
                if (wn.size() >= PRO_NAME_SIZE)
                    wn = wn.substr(0, PRO_NAME_SIZE - 1);
                ProName pn = {};
                wcscpy_s(pn, PRO_NAME_SIZE, wn.c_str());
                ProModelitemNameSet(&comp, pn);
            } else {
                ProMdlName cmn = {};
                ProMdlMdlnameGet(child_mdl, cmn);
                inst_name = utf8(cmn) + "#" + std::to_string(comp.id);
            }

            // Apply placement constraints OR Phase 3 Kinematic Joint (Pin/Slider/Cylinder/Ball/Planar)
            J joint_spec;
            if (act.contains("joint") && act["joint"].is_object()) {
                joint_spec = act["joint"];
            } else if (act.contains("constraints") && act["constraints"].is_array() &&
                       !act["constraints"].empty() && act["constraints"][0].is_object()) {
                std::string t0 = to_upper_ascii(act["constraints"][0].value("type", ""));
                if (t0 == "PIN" || t0 == "SLIDER" || t0 == "CYLINDER" || t0 == "CYLINDRICAL" ||
                    t0 == "BALL" || t0 == "PLANAR")
                    joint_spec = act["constraints"][0];
            }

            if (joint_spec.is_object() && !joint_spec.empty()) {
                std::string j_err_msg;
                ProError jerr = apply_kinematic_joint(ctx.session, asm_solid, child_mdl, comp,
                                                      joint_spec, mm_scale, live_alias_paths,
                                                      j_err_msg);
                if (jerr != PRO_TK_NO_ERROR) {
                    abort_cleanup();
                    return ctx.err("REGEN_FAILED", j_err_msg, "asm_joint_set",
                                   static_cast<int>(jerr), static_cast<int>(ai));
                }
                register_placed_aliases(comp.id, child_mdl, inst_name);
                placed_names.push_back(inst_name);
                continue;
            }

            J c_arr = (act.contains("constraints") && act["constraints"].is_array())
                          ? act["constraints"]
                          : J::array();
            if (c_arr.empty()) {
                if (has_transform)
                    c_arr.push_back({{"type", "fix"}});
                else
                    c_arr.push_back({{"type", "default"}});
            }

            const auto &alias_paths = live_alias_paths;
            ProAsmcompconstraint *clist = nullptr;
            ProArrayAlloc(0, sizeof(ProAsmcompconstraint), 1, reinterpret_cast<ProArray *>(&clist));
            std::string c_err_msg;
            ProError c_err = PRO_TK_NO_ERROR;

            for (const auto &cdef : c_arr) {
                std::string ctype_str = to_upper_ascii(cdef.value("type", "default"));
                ProAsmcompconstraint hc = nullptr;
                ProAsmcompconstraintAlloc(&hc);
                if (ctype_str == "DEFAULT") {
                    ProAsmcompconstraintTypeSet(hc, PRO_ASM_DEF_PLACEMENT);
                } else if (ctype_str == "FIX" || ctype_str == "FIXED") {
                    ProAsmcompconstraintTypeSet(hc, PRO_ASM_FIX);
                } else if (ctype_str == "CSYS") {
                    ProAsmcompconstraintTypeSet(hc, PRO_ASM_CSYS);
                    ProMdl asm_target_mdl = asm_mdl;
                    std::vector<int> asm_path;
                    if (!resolve_asm_component_target(asm_solid, cdef, alias_paths, asm_target_mdl,
                                                      asm_path, c_err_msg)) {
                        ProAsmcompconstraintFree(hc);
                        c_err = PRO_TK_E_NOT_FOUND;
                        break;
                    }
                    J aref = cdef.contains("asm_ref") ? cdef["asm_ref"] : J{{"kind", "csys"}};
                    J cref = cdef.contains("comp_ref") ? cdef["comp_ref"] : J{{"kind", "csys"}};
                    ProSelection asel = nullptr, csel = nullptr;
                    ProDatumside aside = PRO_DATUM_SIDE_NONE, cside = PRO_DATUM_SIDE_NONE;
                    c_err = resolve_constraint_selection(ctx.session, asm_solid, asm_target_mdl,
                                                         asm_path, aref, asel, aside, c_err_msg);
                    if (c_err == PRO_TK_NO_ERROR) {
                        std::vector<int> comp_path = {comp.id};
                        c_err = resolve_constraint_selection(ctx.session, asm_solid, child_mdl,
                                                             comp_path, cref, csel, cside,
                                                             c_err_msg);
                    }
                    if (c_err != PRO_TK_NO_ERROR) {
                        if (asel) ProSelectionFree(&asel);
                        if (csel) ProSelectionFree(&csel);
                        ProAsmcompconstraintFree(hc);
                        break;
                    }
                    ProAsmcompconstraintAsmreferenceSet(hc, asel, PRO_DATUM_SIDE_NONE);
                    ProAsmcompconstraintCompreferenceSet(hc, csel, PRO_DATUM_SIDE_NONE);
                    ProSelectionFree(&asel);
                    ProSelectionFree(&csel);
                } else if (ctype_str == "MATE" || ctype_str == "MATE_OFFSET" ||
                           ctype_str == "ALIGN" || ctype_str == "ALIGN_OFFSET" ||
                           ctype_str == "COAXIAL" || ctype_str == "INSERT") {
                    bool is_mate = (ctype_str == "MATE" || ctype_str == "MATE_OFFSET");
                    bool is_insert = (ctype_str == "INSERT" || ctype_str == "COAXIAL");
                    double off_mm = cdef.value("offset_mm", cdef.value("offset", 0.0));
                    bool has_off = (std::fabs(off_mm) > 1e-6) ||
                                   ctype_str == "MATE_OFFSET" || ctype_str == "ALIGN_OFFSET";

                    ProMdl asm_target_mdl = asm_mdl;
                    std::vector<int> asm_path;
                    if (!resolve_asm_component_target(asm_solid, cdef, alias_paths, asm_target_mdl,
                                                      asm_path, c_err_msg)) {
                        ProAsmcompconstraintFree(hc);
                        c_err = PRO_TK_E_NOT_FOUND;
                        break;
                    }
                    if (!cdef.contains("asm_ref") || !cdef.contains("comp_ref")) {
                        c_err_msg = "mate/align constraint requires both asm_ref and comp_ref.";
                        ProAsmcompconstraintFree(hc);
                        c_err = PRO_TK_BAD_INPUTS;
                        break;
                    }
                    ProSelection asel = nullptr, csel = nullptr;
                    ProDatumside aside = PRO_DATUM_SIDE_NONE, cside = PRO_DATUM_SIDE_NONE;
                    c_err = resolve_constraint_selection(ctx.session, asm_solid, asm_target_mdl,
                                                         asm_path, cdef["asm_ref"], asel, aside,
                                                         c_err_msg);
                    if (c_err == PRO_TK_NO_ERROR) {
                        std::vector<int> comp_path = {comp.id};
                        c_err = resolve_constraint_selection(ctx.session, asm_solid, child_mdl,
                                                             comp_path, cdef["comp_ref"], csel,
                                                             cside, c_err_msg);
                    }
                    if (c_err != PRO_TK_NO_ERROR) {
                        if (asel) ProSelectionFree(&asel);
                        if (csel) ProSelectionFree(&csel);
                        ProAsmcompconstraintFree(hc);
                        break;
                    }
                    // Allow explicit top-level asm_side / comp_side overrides ("yellow"|"red"|"none")
                    auto parse_side_override = [&](const char *k, ProDatumside &s) {
                        if (cdef.contains(k) && cdef[k].is_string()) {
                            std::string sv = to_upper_ascii(cdef[k].get<std::string>());
                            if (sv == "YELLOW")
                                s = PRO_DATUM_SIDE_YELLOW;
                            else if (sv == "RED")
                                s = PRO_DATUM_SIDE_RED;
                            else if (sv == "NONE")
                                s = PRO_DATUM_SIDE_NONE;
                        }
                    };
                    parse_side_override("asm_side", aside);
                    parse_side_override("comp_side", cside);

                    ProAsmcompConstrType pt =
                        is_mate ? (has_off ? PRO_ASM_MATE_OFF : PRO_ASM_MATE)
                                : (has_off ? PRO_ASM_ALIGN_OFF : PRO_ASM_ALIGN);
                    if (is_insert) {
                        ProModelitem ami = {}, cmi = {};
                        ProSelectionModelitemGet(asel, &ami);
                        ProSelectionModelitemGet(csel, &cmi);
                        if (ami.type == PRO_SURFACE && cmi.type == PRO_SURFACE)
                            pt = PRO_ASM_INSERT;
                        else
                            pt = PRO_ASM_ALIGN;
                    }
                    ProAsmcompconstraintTypeSet(hc, pt);
                    ProAsmcompconstraintAsmreferenceSet(hc, asel, aside);
                    ProAsmcompconstraintCompreferenceSet(hc, csel, cside);
                    if (has_off)
                        ProAsmcompconstraintOffsetSet(hc, off_mm / mm_scale);
                    ProSelectionFree(&asel);
                    ProSelectionFree(&csel);
                } else {
                    c_err_msg = "Unsupported assembly constraint type: " + ctype_str;
                    ProAsmcompconstraintFree(hc);
                    c_err = PRO_TK_BAD_INPUTS;
                    break;
                }
                ProArrayObjectAdd(reinterpret_cast<ProArray *>(&clist), PRO_VALUE_UNUSED, 1, &hc);
            }

            if (c_err != PRO_TK_NO_ERROR) {
                ProAsmcompconstraintArrayFree(clist);
                abort_cleanup();
                return ctx.err("VALIDATION_ERROR", c_err_msg, "asm_constraint_resolve",
                               static_cast<int>(c_err), static_cast<int>(ai));
            }
            ProError serr = ProAsmcompConstraintsSet(nullptr, &comp, clist);
            ProAsmcompconstraintArrayFree(clist);
            if (serr != PRO_TK_NO_ERROR) {
                abort_cleanup();
                return ctx.err("REGEN_FAILED",
                               "ProAsmcompConstraintsSet failed (" +
                                   std::to_string(static_cast<int>(serr)) + ")",
                               "asm_constraint_set", static_cast<int>(serr), static_cast<int>(ai));
            }
            ProAsmcompRegenerate(&comp, PRO_B_FALSE);
            ProBoolean is_placed = PRO_B_TRUE;
            ProBoolean is_under = PRO_B_FALSE;
            ProAsmcompIsPlaced(&comp, &is_placed);
            ProAsmcompIsUnderconstrained(&comp, &is_under);
            if (is_placed != PRO_B_TRUE) {
                asm_warnings.push_back(
                    "Component '" + inst_name +
                    "' constraints did not achieve placed state (check mate/align orientation parity).");
            } else if (is_under == PRO_B_TRUE) {
                asm_warnings.push_back("Component '" + inst_name + "' is underconstrained.");
            }
            register_placed_aliases(comp.id, child_mdl, inst_name);
            placed_names.push_back(inst_name);
            continue;
        }

        abort_cleanup();
        return ctx.err("VALIDATION_ERROR", "Unsupported v2_assemble action: " + kind, "asm_action",
                       nullptr, static_cast<int>(ai));
    }

    // Regenerate assembly after all placements
    ctx.set_stage("asm_regenerate");
    ProError rerr = ProSolidRegenerate(asm_solid, PRO_REGEN_NO_FLAGS);
    if (rerr != PRO_TK_NO_ERROR) {
        abort_cleanup();
        return ctx.err("REGEN_FAILED",
                       "Assembly regeneration failed (" + std::to_string(static_cast<int>(rerr)) +
                           ")",
                       "asm_regenerate", static_cast<int>(rerr));
    }

    // Optional top-level apply_snapshot / save_snapshot shortcuts
    if (req.contains("apply_snapshot") && req["apply_snapshot"].is_string() &&
        !req["apply_snapshot"].get<std::string>().empty()) {
        J snames;
        std::string serr;
        if (!execute_snapshot_action(asm_mdl,
                                     {{"op", "apply"}, {"name", req["apply_snapshot"]}},
                                     mm_scale, live_alias_paths, snames, serr)) {
            abort_cleanup();
            return ctx.err("REGEN_FAILED", serr, "asm_apply_snapshot");
        }
        ProSolidRegenerate(asm_solid, PRO_REGEN_NO_FLAGS);
        snapshots_json = std::move(snames);
        has_snapshots = true;
    }
    if (req.contains("save_snapshot") && req["save_snapshot"].is_string() &&
        !req["save_snapshot"].get<std::string>().empty()) {
        J snames;
        std::string serr;
        if (!execute_snapshot_action(asm_mdl,
                                     {{"op", "create"}, {"name", req["save_snapshot"]}},
                                     mm_scale, live_alias_paths, snames, serr)) {
            abort_cleanup();
            return ctx.err("REGEN_FAILED", serr, "asm_save_snapshot");
        }
        snapshots_json = std::move(snames);
        has_snapshots = true;
    }

    // Optional Phase 3 Discrete Kinematic Envelope Sweep
    J sweep_report = nullptr;
    bool has_sweep = false;
    J seq_report = nullptr;
    bool has_seq = false;
    const std::vector<AllowlistRule> allow_rules = parse_allowlist(req);
    if (req.contains("kinematic_sweep") && req["kinematic_sweep"].is_object()) {
        ctx.set_stage("asm_kinematic_sweep");
        J snap_created = J::array();
        std::string serr;
        if (!execute_kinematic_sweep(ctx.session, asm_mdl, mm_scale, req["kinematic_sweep"],
                                     allow_rules, live_alias_paths, sweep_report, snap_created,
                                     serr)) {
            abort_cleanup();
            return ctx.err("REGEN_FAILED", serr, "asm_kinematic_sweep");
        }
        has_sweep = true;
        if (!snap_created.empty()) {
            for (const auto &sn : snap_created)
                snapshots_json.push_back(sn);
            has_snapshots = true;
        }
    }
    if (req.contains("transform_sequence") && req["transform_sequence"].is_object()) {
        ctx.set_stage("asm_transform_sequence");
        std::string serr;
        if (!execute_transform_sequence(ctx.session, asm_mdl, mm_scale, req["transform_sequence"],
                                        allow_rules, live_alias_paths, seq_report, serr)) {
            abort_cleanup();
            return ctx.err("REGEN_FAILED", serr, "asm_transform_sequence");
        }
        has_seq = true;
    }

    // Save + Reload verification (uses ScopedWorkDir for assembly sub-component resolution)
    FastSummaryResult pre_s = compute_fast_summary(asm_mdl, &ctx.session, false, false);
    FastSummaryResult final_s = pre_s;
    bool saved_reloaded = false;
    bool fp_matched = true;
    std::wstring saved_disk;

    if (do_save) {
        ctx.set_stage("asm_save");
        ScopedWorkDir wd_save(out_dir.wstring());
        ProPath dest = {};
        wcscpy_s(dest, PRO_PATH_SIZE, out_dir.wstring().c_str());
        ProError serr = ProMdlnameBackup(asm_mdl, dest);
        if (serr != PRO_TK_NO_ERROR) {
            abort_cleanup();
            return ctx.err("REGEN_FAILED",
                           "Assembly ProMdlnameBackup failed (" +
                               std::to_string(static_cast<int>(serr)) + ")",
                           "asm_save", static_cast<int>(serr));
        }
        saved_disk = DaemonSessionState::resolve_disk_file((out_dir / (mname + L".asm")).wstring());
        if (do_verify_reload && !saved_disk.empty()) {
            ctx.set_stage("asm_reload_verify");
            ctx.session.forget_loaded(asm_mdl);
            int wid = -1;
            if (ProMdlWindowGet(asm_mdl, &wid) == PRO_TK_NO_ERROR && wid >= 0)
                asm_detail::safe_delete_window(wid);
            ProMdlErase(asm_mdl);
            asm_mdl = nullptr;

            ProPath rp = {};
            wcscpy_s(rp, PRO_PATH_SIZE, saved_disk.c_str());
            ProError lerr = ProMdlFiletypeLoad(rp, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &asm_mdl);
            if (lerr != PRO_TK_NO_ERROR || !asm_mdl) {
                return ctx.err("REGEN_FAILED", "Assembly reload verification failed",
                               "asm_reload_load", static_cast<int>(lerr));
            }
            ProError rr = ProSolidRegenerate(static_cast<ProSolid>(asm_mdl), PRO_REGEN_NO_FLAGS);
            if (rr != PRO_TK_NO_ERROR) {
                return ctx.err("REGEN_FAILED", "Assembly regenerate after reload failed",
                               "asm_reload_regen", static_cast<int>(rr));
            }
            final_s = compute_fast_summary(asm_mdl, &ctx.session);
            fp_matched = pre_s.fingerprint_matches(final_s);
            if (!fp_matched) {
                return ctx.err("ASSERTION_FAILED",
                               "Assembly geometry fingerprint drifted after save/reload.",
                               "asm_reload_compare");
            }
            saved_reloaded = true;
        }
    } else {
        final_s = compute_fast_summary(asm_mdl, &ctx.session);
    }

    if (asm_mdl && !ctx.session.is_daemon_loaded(asm_mdl)) {
        ctx.session.loaded_lru.push_back(DaemonLoadedEntry{
            asm_mdl, DaemonSessionState::to_upper(mname), PRO_MDL_ASSEMBLY,
            saved_disk.empty() ? raw_path : saved_disk, ++ctx.session.access_seq});
        ctx.session.enforce_lru_cap(asm_mdl);
    }

    // Recursive multi-level walk for BOM, shared counts, and world transforms
    ctx.set_stage("asm_walk_bom");
    std::vector<LeafInstance> leaves;
    std::map<std::string, int> bom_counts;
    std::map<std::string, std::string> bom_types;
    std::map<std::string, std::vector<int>> alias_paths;
    WalkCtx wctx{static_cast<ProSolid>(asm_mdl), mm_scale, {}, &leaves, &bom_counts, &bom_types,
                 &alias_paths};
    walk_assembly_recursive(wctx, asm_mdl, "");

    // Map comp_id_path -> leaf index for quick interference attribution
    std::map<std::vector<int>, size_t> path_to_leaf;
    J components_json = J::array();
    for (size_t i = 0; i < leaves.size(); ++i) {
        const auto &lf = leaves[i];
        path_to_leaf[lf.comp_id_path] = i;
        J trf_arr = J::array();
        for (int r = 0; r < 4; ++r) {
            double c0 = lf.world_trf[r][0], c1 = lf.world_trf[r][1], c2 = lf.world_trf[r][2],
                   c3 = lf.world_trf[r][3];
            if (r == 3) {
                c0 *= mm_scale;
                c1 *= mm_scale;
                c2 *= mm_scale;
            }
            trf_arr.push_back({std::round(c0 * 1e6) / 1e6, std::round(c1 * 1e6) / 1e6,
                               std::round(c2 * 1e6) / 1e6, std::round(c3 * 1e6) / 1e6});
        }
        J cj = {
            {"instance_name", lf.instance_name},
            {"model_name", lf.model_name},
            {"model_type", lf.model_type},
            {"comp_id_path", lf.comp_id_path},
            {"depth", lf.comp_id_path.size()},
            {"shared_instance_count", bom_counts[lf.model_name]},
            {"transform_4x4", std::move(trf_arr)},
        };
        if (lf.bbox_valid) {
            cj["world_bbox_mm"] = {
                {"min",
                 {std::round(lf.world_bbox_min[0] * 1e4) / 1e4,
                  std::round(lf.world_bbox_min[1] * 1e4) / 1e4,
                  std::round(lf.world_bbox_min[2] * 1e4) / 1e4}},
                {"max",
                 {std::round(lf.world_bbox_max[0] * 1e4) / 1e4,
                  std::round(lf.world_bbox_max[1] * 1e4) / 1e4,
                  std::round(lf.world_bbox_max[2] * 1e4) / 1e4}},
            };
        }
        components_json.push_back(std::move(cj));
    }

    J bom_json = J::array();
    for (const auto &[m_nm, qty] : bom_counts) {
        bom_json.push_back({{"model_name", m_nm}, {"type", bom_types[m_nm]}, {"qty", qty}});
    }

    // Three-tier interference engine (FAIL / PASS_WITH_INTENT / PASS) + minimum clearance matrix
    J interference_json;
    J clearances_json;
    double min_clr_unused = -1.0;
    const double clr_max_dist = req.value("clearance_max_dist_mm", 10.0);
    if (check_interf || compute_clr)
        ctx.set_stage("asm_interference_clearance");
    evaluate_interference_and_clearance(asm_mdl, mm_scale, leaves, allow_rules, check_interf,
                                        compute_clr, interference_json, clearances_json,
                                        min_clr_unused, clr_max_dist);

    std::string asm_ref = saved_disk.empty() ? final_s.origin_path : utf8(saved_disk);
    J resp = {
        {"model",
         {{"name", final_s.model_name},
          {"type", "assembly"},
          {"path", asm_ref},
          {"state_hash", final_s.state_hash}}},
        {"state_hash", final_s.state_hash},
        {"summary", final_s.to_summary_json()},
        {"fingerprint", final_s.to_fingerprint_json()},
        {"changes", {{"placed", placed_names}, {"removed", removed_names}}},
        {"components", std::move(components_json)},
        {"bom_summary", std::move(bom_json)},
        {"interference", std::move(interference_json)},
        {"clearances", std::move(clearances_json)},
        {"warnings", std::move(asm_warnings)},
        {"verified", {{"saved_reloaded", saved_reloaded}, {"fingerprint_matched", fp_matched}}},
    };
    if (has_sweep)
        resp["kinematic_sweep"] = std::move(sweep_report);
    if (has_seq)
        resp["transform_sequence"] = std::move(seq_report);
    if (has_snapshots)
        resp["snapshots"] = std::move(snapshots_json);
    return ctx.ok(std::move(resp));
}

// ============================================================================
// Phase 3 Large-Assembly Simplified Representations (v2_simprep)
// ============================================================================
namespace {

bool wildcard_match_upper(const std::string &pattern_up, const std::string &text_up) {
    size_t p = 0, t = 0, star_p = std::string::npos, star_t = 0;
    while (t < text_up.size()) {
        if (p < pattern_up.size() && (pattern_up[p] == '?' || pattern_up[p] == text_up[t])) {
            ++p;
            ++t;
        } else if (p < pattern_up.size() && pattern_up[p] == '*') {
            star_p = p++;
            star_t = t;
        } else if (star_p != std::string::npos) {
            p = star_p + 1;
            t = ++star_t;
        } else {
            return false;
        }
    }
    while (p < pattern_up.size() && pattern_up[p] == '*')
        ++p;
    return p == pattern_up.size();
}

std::string simprep_type_str(ProSimprepType t) {
    switch (t) {
    case PRO_SIMPREP_MASTER_REP:
        return "master";
    case PRO_SIMPREP_USER_DEFINED:
        return "user_defined";
    case PRO_SIMPREP_GRAPH_REP:
        return "graphics";
    case PRO_SIMPREP_GEOM_REP:
        return "geometry";
    case PRO_SIMPREP_SYMB_REP:
        return "symbolic";
    case PRO_SIMPREP_DEFENV_REP:
        return "envelope";
    case PRO_SIMPREP_LIGHT_GRAPH_REP:
        return "light_graphics";
    case PRO_SIMPREP_AUTO_REP:
        return "automatic";
    default:
        return "other";
    }
}

ProSimprepActionType parse_simprep_action(const std::string &rep_str) {
    std::string u = asm_detail::to_upper_ascii(rep_str);
    if (u == "EXCLUDE" || u == "EXCLUDED")
        return PRO_SIMPREP_EXCLUDE;
    if (u == "GRAPHICS" || u == "GRAPH")
        return PRO_SIMPREP_GRAPHICS;
    if (u == "LIGHT_GRAPHICS" || u == "LIGHT_GRAPH" || u == "LWG")
        return PRO_SIMPREP_LIGHT_GRAPH;
    if (u == "GEOMETRY" || u == "GEOM")
        return PRO_SIMPREP_GEOM;
    if (u == "SYMBOLIC" || u == "SYMB")
        return PRO_SIMPREP_SYMB;
    if (u == "AUTO" || u == "AUTOMATIC")
        return PRO_SIMPREP_AUTO;
    return PRO_SIMPREP_INCLUDE; // master / include
}

std::string get_simprep_name_utf8(ProSimprep *rep) {
    if (!rep)
        return "";
    ProName nm = {};
    if (ProModelitemNameGet(rep, nm) == PRO_TK_NO_ERROR && nm[0])
        return utf8(nm);
    ProSimprepdata *pdata = nullptr;
    if (ProSimprepdataGet(rep, &pdata) == PRO_TK_NO_ERROR && pdata) {
        ProName dn = {};
        if (ProSimprepdataNameGet(pdata, dn) == PRO_TK_NO_ERROR && dn[0]) {
            std::string s = utf8(dn);
            ProSimprepdataFree(&pdata);
            return s;
        }
        ProSimprepdataFree(&pdata);
    }
    ProSimprepType st = PRO_SIMPREP_USER_DEFINED;
    if (ProSimprepTypeGet(rep, &st) == PRO_TK_NO_ERROR && st == PRO_SIMPREP_MASTER_REP)
        return "Master Rep";
    return "";
}

J list_assembly_simpreps(ProSolid asm_solid, std::string &out_active_name) {
    out_active_name = "Master Rep";
    ProSimprep active_rep = {};
    if (ProSimprepActiveGet(asm_solid, &active_rep) == PRO_TK_NO_ERROR) {
        std::string an = get_simprep_name_utf8(&active_rep);
        if (!an.empty())
            out_active_name = an;
    }

    J reps = J::array();
    reps.push_back({{"name", "Master Rep"}, {"type", "master"}, {"is_default", true}});

    struct VisitCtx {
        J *arr;
        std::set<std::string> seen;
    } vctx{&reps, {"MASTER REP"}};

    auto cb = [](ProGeomitem *item, ProError st, ProAppData d) -> ProError {
        if (st != PRO_TK_NO_ERROR || !item)
            return PRO_TK_NO_ERROR;
        auto *vc = static_cast<VisitCtx *>(d);
        ProSimprep *sr = static_cast<ProSimprep *>(item);
        std::string nm = get_simprep_name_utf8(sr);
        if (nm.empty())
            return PRO_TK_NO_ERROR;
        std::string up = asm_detail::to_upper_ascii(nm);
        if (!vc->seen.insert(up).second)
            return PRO_TK_NO_ERROR;
        ProSimprepType rtype = PRO_SIMPREP_USER_DEFINED;
        ProSimprepTypeGet(sr, &rtype);
        ProBoolean is_def = PRO_B_FALSE;
        ProSimprepIsDefault(sr, &is_def);
        vc->arr->push_back({
            {"name", nm},
            {"type", simprep_type_str(rtype)},
            {"is_default", is_def == PRO_B_TRUE},
        });
        return PRO_TK_NO_ERROR;
    };
    ProSolidSimprepVisit(asm_solid, nullptr, cb, &vctx);
    return reps;
}

struct CompNodeInfo {
    std::string qual_name;
    std::string inst_name;
    std::string model_name;
    std::vector<int> path;
};

void collect_all_comp_nodes(ProMdl cur_asm, std::vector<int> &cur_path, const std::string &prefix,
                            std::vector<CompNodeInfo> &out) {
    struct Ctx {
        std::vector<int> *cur;
        std::string prefix;
        std::vector<CompNodeInfo> *out;
    } ctx{&cur_path, prefix, &out};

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
        auto *c = static_cast<Ctx *>(d);
        if (c->cur->size() >= PRO_MAX_ASSEM_LEVEL)
            return PRO_TK_NO_ERROR;
        c->cur->push_back(f->id);

        ProMdlName cmn = {};
        std::string mname;
        if (ProMdlMdlnameGet(child, cmn) == PRO_TK_NO_ERROR)
            mname = utf8(cmn);
        ProName fn = {};
        std::string iname;
        if (ProModelitemNameGet(f, fn) == PRO_TK_NO_ERROR && fn[0])
            iname = utf8(fn);
        if (iname.empty())
            iname = mname + "#" + std::to_string(f->id);
        std::string qname = c->prefix + iname;

        c->out->push_back(CompNodeInfo{qname, iname, mname, *c->cur});

        ProMdlType ctype = PRO_MDL_PART;
        if (ProMdlTypeGet(child, &ctype) == PRO_TK_NO_ERROR && ctype == PRO_MDL_ASSEMBLY)
            collect_all_comp_nodes(child, *c->cur, qname + "/", *c->out);

        c->cur->pop_back();
        return PRO_TK_NO_ERROR;
    };
    ProSolidFeatVisit(static_cast<ProSolid>(cur_asm), cb, nullptr, &ctx);
}

ProError resolve_model_for_asm_tools(DaemonSessionState &session, const std::string &target,
                                     const std::string &work_dir, ProMdl &out_mdl,
                                     std::string &out_err) {
    bool loaded = false;
    ProError err = session.resolve_or_load_model(target, out_mdl, loaded, out_err);
    if (err == PRO_TK_NO_ERROR && out_mdl)
        return PRO_TK_NO_ERROR;
    if (!work_dir.empty()) {
        std::filesystem::path wp(wide(work_dir));
        std::filesystem::path tp(wide(target));
        if (!tp.is_absolute()) {
            std::wstring cand = DaemonSessionState::resolve_disk_file((wp / tp).wstring());
            if (cand.empty() && !tp.has_extension()) {
                cand = DaemonSessionState::resolve_disk_file((wp / (tp.wstring() + L".asm")).wstring());
                if (cand.empty())
                    cand = DaemonSessionState::resolve_disk_file(
                        (wp / (tp.wstring() + L".prt")).wstring());
            }
            if (!cand.empty()) {
                ScopedWorkDir wd(std::filesystem::path(cand).parent_path().wstring());
                return session.resolve_or_load_model(utf8(cand), out_mdl, loaded, out_err);
            }
        }
    }
    return err;
}

} // namespace

J handle_v2_simprep(JobContext &ctx, const J &req) {
    using namespace asm_detail;
    namespace fs = std::filesystem;
    ctx.set_stage("simprep_load");
    const std::string target = req.value("target", req.value("assembly", ""));
    const std::string work_dir = req.value("work_dir", "");
    const std::string action = to_upper_ascii(req.value("action", "list"));
    const std::string rep_name = req.value("name", "");
    const bool do_save = req.value("save", action == "CREATE" || action == "DELETE");

    if (target.empty())
        return ctx.err("VALIDATION_ERROR", "target (or assembly) is required for v2_simprep");

    ProMdl asm_mdl = nullptr;
    std::string lmsg;
    ProError lerr = resolve_model_for_asm_tools(ctx.session, target, work_dir, asm_mdl, lmsg);
    if (lerr != PRO_TK_NO_ERROR || !asm_mdl)
        return ctx.err("VALIDATION_ERROR", lmsg, "simprep_load", static_cast<int>(lerr));

    ProMdlType mt = PRO_MDL_PART;
    ProMdlTypeGet(asm_mdl, &mt);
    if (mt != PRO_MDL_ASSEMBLY)
        return ctx.err("VALIDATION_ERROR", "v2_simprep operates on assembly (.asm) models only.");

    ProSolid asm_solid = static_cast<ProSolid>(asm_mdl);
    int items_configured = 0;

    if (action == "CREATE") {
        if (rep_name.empty())
            return ctx.err("VALIDATION_ERROR", "name is required for v2_simprep action='create'");
        std::wstring wn = wide(rep_name);
        if (wn.size() >= PRO_NAME_SIZE)
            wn = wn.substr(0, PRO_NAME_SIZE - 1);
        ProName pn = {};
        wcscpy_s(pn, PRO_NAME_SIZE, wn.c_str());

        // Replace existing rep with the same name for idempotency
        ProSimprep existing = {};
        if (ProSimprepInit(pn, PRO_VALUE_UNUSED, asm_solid, &existing) == PRO_TK_NO_ERROR) {
            ProSimprep master_sr = {};
            if (ProSimprepInit(const_cast<wchar_t *>(L"Master Rep"), PRO_VALUE_UNUSED, asm_solid,
                               &master_sr) == PRO_TK_NO_ERROR)
                ProSimprepActivate(asm_solid, &master_sr);
            ProSimprepDelete(&existing);
        }

        const std::string def_rule = to_upper_ascii(req.value("default_rule", "include"));
        const ProSimprepActionType def_act =
            (def_rule == "EXCLUDE") ? PRO_SIMPREP_EXCLUDE : PRO_SIMPREP_INCLUDE;

        ProSimprepdata *sdata = nullptr;
        ProError aerr = ProSimprepdataAlloc(pn, PRO_B_FALSE, def_act, &sdata);
        if (aerr != PRO_TK_NO_ERROR || !sdata)
            return ctx.err("REGEN_FAILED", "ProSimprepdataAlloc failed", "simprep_create",
                           static_cast<int>(aerr));

        // Gather rule table from `rules` plus convenience arrays (`exclude_parts`, `graphics_parts`, etc.)
        std::vector<std::pair<std::string, ProSimprepActionType>> rep_rules;
        if (req.contains("rules") && req["rules"].is_array()) {
            for (const auto &r : req["rules"]) {
                if (r.is_object() && r.contains("match") && r["match"].is_string()) {
                    rep_rules.push_back({to_upper_ascii(r["match"].get<std::string>()),
                                         parse_simprep_action(r.value("rep", "exclude"))});
                }
            }
        }
        const std::pair<const char *, ProSimprepActionType> buckets[] = {
            {"exclude_parts", PRO_SIMPREP_EXCLUDE},
            {"graphics_parts", PRO_SIMPREP_GRAPHICS},
            {"light_graphics_parts", PRO_SIMPREP_LIGHT_GRAPH},
            {"geometry_parts", PRO_SIMPREP_GEOM},
            {"master_parts", PRO_SIMPREP_INCLUDE},
        };
        for (const auto &bk : buckets) {
            if (req.contains(bk.first) && req[bk.first].is_array()) {
                for (const auto &v : req[bk.first]) {
                    if (v.is_string() && !v.get<std::string>().empty())
                        rep_rules.push_back({to_upper_ascii(v.get<std::string>()), bk.second});
                }
            }
        }

        std::vector<CompNodeInfo> nodes;
        std::vector<int> cur_p;
        collect_all_comp_nodes(asm_mdl, cur_p, "", nodes);

        for (const auto &nd : nodes) {
            std::string q_up = to_upper_ascii(nd.qual_name);
            std::string i_up = to_upper_ascii(nd.inst_name);
            std::string m_up = to_upper_ascii(nd.model_name);
            bool matched = false;
            ProSimprepActionType chosen = PRO_SIMPREP_NONE;
            for (const auto &rl : rep_rules) {
                if (wildcard_match_upper(rl.first, q_up) || wildcard_match_upper(rl.first, i_up) ||
                    wildcard_match_upper(rl.first, m_up)) {
                    matched = true;
                    chosen = rl.second;
                }
            }
            if (!matched)
                continue;
            ProSimprepAction sact = {};
            if (ProSimprepActionInit(chosen, nullptr, &sact) != PRO_TK_NO_ERROR)
                continue;
            ProIdTable id_tab = {};
            int depth = static_cast<int>(std::min<size_t>(nd.path.size(), PRO_MAX_ASSEM_LEVEL));
            for (int k = 0; k < depth; ++k)
                id_tab[k] = nd.path[static_cast<size_t>(k)];
            ProSimprepitem item = {};
            if (ProSimprepdataitemInit(id_tab, depth, PRO_VALUE_UNUSED, &sact, &item) ==
                PRO_TK_NO_ERROR) {
                if (ProSimprepdataitemAdd(sdata, &item) == PRO_TK_NO_ERROR)
                    items_configured++;
            }
        }

        ctx.set_stage("simprep_create");
        ProSimprep new_rep = {};
        ProError cerr = ProSimprepCreate(asm_solid, sdata, &new_rep);
        ProSimprepdataFree(&sdata);
        if (cerr != PRO_TK_NO_ERROR) {
            return ctx.err("REGEN_FAILED",
                           "ProSimprepCreate failed for '" + rep_name + "' (ProError=" +
                               std::to_string(static_cast<int>(cerr)) + ").",
                           "simprep_create", static_cast<int>(cerr));
        }
        if (req.value("activate", false)) {
            ProSimprepActivate(asm_solid, &new_rep);
            ProSolidDisplay(asm_solid);
        }
    } else if (action == "ACTIVATE") {
        if (rep_name.empty())
            return ctx.err("VALIDATION_ERROR", "name is required for v2_simprep action='activate'");
        ProSimprep rep = {};
        ProError ierr = PRO_TK_E_NOT_FOUND;
        std::string r_up = to_upper_ascii(rep_name);
        if (r_up == "MASTER" || r_up == "MASTER REP" || r_up == "MASTER_REP") {
            ierr = ProSimprepInit(const_cast<wchar_t *>(L"Master Rep"), PRO_VALUE_UNUSED, asm_solid,
                                  &rep);
            if (ierr != PRO_TK_NO_ERROR)
                ierr = ProSimprepInit(nullptr, -1, asm_solid, &rep);
        } else {
            ProName pn = {};
            wcscpy_s(pn, PRO_NAME_SIZE, wide(rep_name).c_str());
            ierr = ProSimprepInit(pn, PRO_VALUE_UNUSED, asm_solid, &rep);
        }
        if (ierr != PRO_TK_NO_ERROR)
            return ctx.err("VALIDATION_ERROR", "Simplified rep not found: " + rep_name,
                           "simprep_activate", static_cast<int>(ierr));
        ProError aerr = ProSimprepActivate(asm_solid, &rep);
        if (aerr != PRO_TK_NO_ERROR)
            return ctx.err("REGEN_FAILED",
                           "ProSimprepActivate failed for '" + rep_name + "' (ProError=" +
                               std::to_string(static_cast<int>(aerr)) + ").",
                           "simprep_activate", static_cast<int>(aerr));
        ProSolidDisplay(asm_solid);
    } else if (action == "DELETE") {
        if (rep_name.empty())
            return ctx.err("VALIDATION_ERROR", "name is required for v2_simprep action='delete'");
        ProName pn = {};
        wcscpy_s(pn, PRO_NAME_SIZE, wide(rep_name).c_str());
        ProSimprep rep = {};
        ProError ierr = ProSimprepInit(pn, PRO_VALUE_UNUSED, asm_solid, &rep);
        if (ierr != PRO_TK_NO_ERROR)
            return ctx.err("VALIDATION_ERROR", "Simplified rep not found: " + rep_name,
                           "simprep_delete", static_cast<int>(ierr));
        ProError derr = ProSimprepDelete(&rep);
        if (derr != PRO_TK_NO_ERROR)
            return ctx.err("REGEN_FAILED", "ProSimprepDelete failed", "simprep_delete",
                           static_cast<int>(derr));
    } else if (action != "LIST") {
        return ctx.err("VALIDATION_ERROR", "Unsupported v2_simprep action: " + action);
    }

    if (do_save && (action == "CREATE" || action == "DELETE")) {
        fs::path out_dir;
        if (!work_dir.empty()) {
            out_dir = fs::path(wide(work_dir));
        } else {
            ProPath orig = {};
            if (ProMdlOriginGet(asm_mdl, orig) == PRO_TK_NO_ERROR && orig[0])
                out_dir = fs::path(orig).parent_path();
        }
        if (!out_dir.empty()) {
            ScopedWorkDir wd(out_dir.wstring());
            ProPath dest = {};
            wcscpy_s(dest, PRO_PATH_SIZE, out_dir.wstring().c_str());
            ProMdlnameBackup(asm_mdl, dest);
        }
    }

    std::string active_name;
    J reps = list_assembly_simpreps(asm_solid, active_name);
    FastSummaryResult fsum = compute_fast_summary(asm_mdl, &ctx.session, false, false);

    J out = {
        {"target", fsum.model_name},
        {"action", req.value("action", "list")},
        {"active_rep", active_name},
        {"representations", std::move(reps)},
        {"state_hash", fsum.state_hash},
    };
    if (action == "CREATE") {
        out["created_name"] = rep_name;
        out["items_configured"] = items_configured;
    }
    return ctx.ok(std::move(out));
}

// ============================================================================
// Phase 3 Family Table Engine (v2_famtable: list / add_instance / remove_instance / retrieve)
// ============================================================================
namespace {

std::string fam_item_type_str(ProFamtabType t) {
    switch (t) {
    case PRO_FAM_DIMENSION:
        return "dimension";
    case PRO_FAM_USER_PARAM:
        return "user_param";
    case PRO_FAM_FEATURE:
        return "feature";
    case PRO_FAM_ASMCOMP:
        return "asmcomp";
    case PRO_FAM_SYSTEM_PARAM:
        return "system_param";
    default:
        return "other";
    }
}

J paramvalue_to_json(const ProParamvalue &pv) {
    switch (pv.type) {
    case PRO_PARAM_DOUBLE:
        return std::round(pv.value.d_val * 10000.0) / 10000.0;
    case PRO_PARAM_INTEGER:
        return pv.value.i_val;
    case PRO_PARAM_BOOLEAN:
        return pv.value.l_val != 0;
    case PRO_PARAM_STRING:
        return utf8(pv.value.s_val);
    default:
        return nullptr;
    }
}

bool json_to_paramvalue(const J &val, ProFamtabType col_type, double mm_scale,
                        ProParamvalue &out_pv) {
    if (val.is_boolean()) {
        short b = val.get<bool>() ? 1 : 0;
        return ProParamvalueSet(&out_pv, &b, PRO_PARAM_BOOLEAN) == PRO_TK_NO_ERROR;
    }
    if (val.is_number_integer() && col_type != PRO_FAM_DIMENSION) {
        int iv = val.get<int>();
        return ProParamvalueSet(&out_pv, &iv, PRO_PARAM_INTEGER) == PRO_TK_NO_ERROR;
    }
    if (val.is_number()) {
        double dv = val.get<double>();
        if (col_type == PRO_FAM_DIMENSION && mm_scale > 0.0)
            dv /= mm_scale;
        return ProParamvalueSet(&out_pv, &dv, PRO_PARAM_DOUBLE) == PRO_TK_NO_ERROR;
    }
    if (val.is_string()) {
        std::wstring ws = wide(val.get<std::string>());
        if (ws.size() >= PRO_LINE_SIZE)
            ws = ws.substr(0, PRO_LINE_SIZE - 1);
        ProLine pl = {};
        wcscpy_s(pl, PRO_LINE_SIZE, ws.c_str());
        return ProParamvalueSet(&out_pv, pl, PRO_PARAM_STRING) == PRO_TK_NO_ERROR;
    }
    return false;
}

bool find_solid_dim_by_symbol(ProSolid solid, const std::string &want_up, ProDimension &out_dim) {
    struct DimCtx {
        std::string want_up;
        bool found = false;
        ProDimension dim = {};
    } dctx{want_up, false, {}};

    auto cb = [](ProDimension *dim, ProError st, ProAppData d) -> ProError {
        if (st != PRO_TK_NO_ERROR || !dim)
            return PRO_TK_NO_ERROR;
        auto *c = static_cast<DimCtx *>(d);
        ProName sym = {};
        if (ProDimensionSymbolGet(dim, sym) == PRO_TK_NO_ERROR && sym[0]) {
            if (asm_detail::to_upper_ascii(utf8(sym)) == c->want_up) {
                c->dim = *dim;
                c->found = true;
                return PRO_TK_USER_ABORT;
            }
        }
        std::string fallback = "D" + std::to_string(dim->id);
        if (fallback == c->want_up) {
            c->dim = *dim;
            c->found = true;
            return PRO_TK_USER_ABORT;
        }
        return PRO_TK_NO_ERROR;
    };
    ProSolidDimensionVisit(solid, PRO_B_FALSE, cb, nullptr, &dctx);
    if (dctx.found)
        out_dim = dctx.dim;
    return dctx.found;
}

void collect_famtable_state(ProFamtable *famtab, double mm_scale,
                            std::vector<ProFamtableItem> &out_items, J &out_cols_json,
                            J &out_insts_json) {
    out_items.clear();
    out_cols_json = J::array();
    out_insts_json = J::array();

    if (ProFamtableCheck(famtab) != PRO_TK_NO_ERROR)
        return;

    auto item_cb = [](ProFamtableItem *it, ProError st, ProAppData d) -> ProError {
        if (st == PRO_TK_NO_ERROR && it)
            static_cast<std::vector<ProFamtableItem> *>(d)->push_back(*it);
        return PRO_TK_NO_ERROR;
    };
    ProFamtableItemVisit(famtab, item_cb, nullptr, &out_items);

    for (const auto &it : out_items) {
        out_cols_json.push_back({{"name", utf8(it.string)}, {"type", fam_item_type_str(it.type)}});
    }

    struct InstCtx {
        const std::vector<ProFamtableItem> *items;
        double mm_scale;
        J *out_arr;
    } ictx{&out_items, mm_scale, &out_insts_json};

    auto inst_cb = [](ProFaminstance *inst, ProError st, ProAppData d) -> ProError {
        if (st != PRO_TK_NO_ERROR || !inst)
            return PRO_TK_NO_ERROR;
        auto *c = static_cast<InstCtx *>(d);
        J vals = J::object();
        for (const auto &it : *c->items) {
            ProFamtableItem item_copy = it;
            ProParamvalue pv = {};
            if (ProFaminstanceValueGet(inst, &item_copy, &pv) == PRO_TK_NO_ERROR) {
                J jv = paramvalue_to_json(pv);
                if (it.type == PRO_FAM_DIMENSION && jv.is_number() && c->mm_scale > 0.0)
                    jv = std::round(jv.get<double>() * c->mm_scale * 10000.0) / 10000.0;
                vals[utf8(it.string)] = std::move(jv);
            }
        }
        ProFaminstanceVerifyStatus vst = PRO_INST_NOT_VERIFIED;
        ProFaminstanceIsVerified(inst, &vst);
        std::string vstr = (vst == PRO_INST_SUCCESS_VERIFIED)  ? "verified"
                           : (vst == PRO_INST_FAILED_VERIFIED) ? "failed"
                                                               : "not_verified";
        c->out_arr->push_back({
            {"name", utf8(inst->name)},
            {"values", std::move(vals)},
            {"verified_status", vstr},
        });
        return PRO_TK_NO_ERROR;
    };
    ProFamtableInstanceVisit(famtab, inst_cb, nullptr, &ictx);
}

} // namespace

J handle_v2_famtable(JobContext &ctx, const J &req) {
    using namespace asm_detail;
    namespace fs = std::filesystem;
    ctx.set_stage("famtable_load");
    const std::string target = req.value("target", "");
    const std::string work_dir = req.value("work_dir", "");
    const std::string action = to_upper_ascii(req.value("action", "list"));
    const std::string inst_name = req.value("instance_name", "");
    const bool do_save = req.value("save", action == "ADD_INSTANCE" || action == "REMOVE_INSTANCE");

    if (target.empty())
        return ctx.err("VALIDATION_ERROR", "target is required for v2_famtable");

    ProMdl gen_mdl = nullptr;
    std::string lmsg;
    ProError lerr = resolve_model_for_asm_tools(ctx.session, target, work_dir, gen_mdl, lmsg);
    if (lerr != PRO_TK_NO_ERROR || !gen_mdl)
        return ctx.err("VALIDATION_ERROR", lmsg, "famtable_load", static_cast<int>(lerr));

    const double mm_scale = get_asm_mm_scale(ctx.session, gen_mdl);
    ProFamtable famtab = {};
    ProError ferr = ProFamtableInit(gen_mdl, &famtab);
    if (ferr != PRO_TK_NO_ERROR)
        return ctx.err("VALIDATION_ERROR",
                       "ProFamtableInit failed (ProError=" +
                           std::to_string(static_cast<int>(ferr)) + ").",
                       "famtable_init", static_cast<int>(ferr));

    std::vector<ProFamtableItem> cols_raw;
    J cols_json, insts_json;
    collect_famtable_state(&famtab, mm_scale, cols_raw, cols_json, insts_json);

    J retrieved_json = nullptr;
    std::string saved_inst_path;

    if (action == "ADD_INSTANCE") {
        ctx.set_stage("famtable_add_instance");
        if (inst_name.empty() || inst_name.size() >= PRO_NAME_SIZE)
            return ctx.err("VALIDATION_ERROR",
                           "instance_name is required (<=31 chars) for add_instance.");

        // Build lookup map of existing columns
        std::map<std::string, ProFamtableItem> col_map;
        for (const auto &c : cols_raw)
            col_map[to_upper_ascii(utf8(c.string))] = c;

        // Ensure every requested value key exists as a column in the family table
        if (req.contains("values") && req["values"].is_object()) {
            ProModelitem owner_mi = {};
            ProMdlToModelitem(gen_mdl, &owner_mi);
            for (auto it = req["values"].begin(); it != req["values"].end(); ++it) {
                std::string k_up = to_upper_ascii(it.key());
                if (col_map.find(k_up) != col_map.end())
                    continue;

                ProFamtableItem new_col = {};
                bool resolved_col = false;

                // 1) Try matching a driving dimension symbol (e.g. "d1" or custom dim name)
                ProDimension dim = {};
                if (find_solid_dim_by_symbol(static_cast<ProSolid>(gen_mdl), k_up, dim)) {
                    if (ProModelitemToFamtableItem(&dim, &new_col) == PRO_TK_NO_ERROR)
                        resolved_col = true;
                }

                // 2) Otherwise resolve or auto-create a user parameter on the generic model
                if (!resolved_col) {
                    ProName pn = {};
                    wcscpy_s(pn, PRO_NAME_SIZE, wide(k_up).c_str());
                    ProParameter param = {};
                    if (ProParameterInit(&owner_mi, pn, &param) != PRO_TK_NO_ERROR) {
                        ProParamvalue init_pv = {};
                        if (json_to_paramvalue(it.value(), PRO_FAM_USER_PARAM, mm_scale, init_pv))
                            ProParameterWithUnitsCreate(&owner_mi, pn, &init_pv, nullptr, &param);
                    }
                    if (ProParameterInit(&owner_mi, pn, &param) == PRO_TK_NO_ERROR &&
                        ProParameterToFamtableItem(&param, &new_col) == PRO_TK_NO_ERROR) {
                        resolved_col = true;
                    }
                }

                if (!resolved_col) {
                    return ctx.err("VALIDATION_ERROR",
                                   "Cannot resolve or create family table column '" + it.key() +
                                       "'.",
                                   "famtable_add_col");
                }
                ProError aerr = ProFamtableItemAdd(&famtab, &new_col);
                if (aerr != PRO_TK_NO_ERROR && aerr != PRO_TK_NO_CHANGE) {
                    return ctx.err("REGEN_FAILED",
                                   "ProFamtableItemAdd failed for column '" + it.key() +
                                       "' (ProError=" + std::to_string(static_cast<int>(aerr)) +
                                       ").",
                                   "famtable_add_col", static_cast<int>(aerr));
                }
                col_map[k_up] = new_col;
                col_map[to_upper_ascii(utf8(new_col.string))] = new_col;
            }
        }

        ProName in_w = {};
        wcscpy_s(in_w, PRO_NAME_SIZE, wide(inst_name).c_str());
        ProFaminstance inst = {};
        ProError ierr = ProFaminstanceInit(in_w, &famtab, &inst);
        if (ierr != PRO_TK_NO_ERROR)
            return ctx.err("VALIDATION_ERROR", "ProFaminstanceInit failed for " + inst_name,
                           "famtable_add_instance", static_cast<int>(ierr));

        ProError add_err = ProFaminstanceAdd(&inst);
        if (add_err != PRO_TK_NO_ERROR && add_err != PRO_TK_E_FOUND) {
            return ctx.err("REGEN_FAILED",
                           "ProFaminstanceAdd failed for '" + inst_name + "' (ProError=" +
                               std::to_string(static_cast<int>(add_err)) + ").",
                           "famtable_add_instance", static_cast<int>(add_err));
        }

        if (req.contains("values") && req["values"].is_object()) {
            for (auto it = req["values"].begin(); it != req["values"].end(); ++it) {
                std::string k_up = to_upper_ascii(it.key());
                auto cit = col_map.find(k_up);
                if (cit == col_map.end())
                    continue;
                ProFamtableItem col = cit->second;
                ProParamvalue pv = {};
                if (!json_to_paramvalue(it.value(), col.type, mm_scale, pv)) {
                    return ctx.err("VALIDATION_ERROR",
                                   "Invalid value type for family table column '" + it.key() + "'.");
                }
                ProError verr = ProFaminstanceValueSet(&inst, &col, &pv);
                if (verr != PRO_TK_NO_ERROR) {
                    return ctx.err("REGEN_FAILED",
                                   "ProFaminstanceValueSet failed for '" + inst_name + "." +
                                       it.key() + "' (ProError=" +
                                       std::to_string(static_cast<int>(verr)) + ").",
                                   "famtable_set_val", static_cast<int>(verr));
                }
            }
        }
        ProSolidRegenerate(static_cast<ProSolid>(gen_mdl), PRO_REGEN_NO_FLAGS);
    } else if (action == "REMOVE_INSTANCE") {
        if (inst_name.empty())
            return ctx.err("VALIDATION_ERROR", "instance_name is required for remove_instance.");
        ProName in_w = {};
        wcscpy_s(in_w, PRO_NAME_SIZE, wide(inst_name).c_str());
        ProFaminstance inst = {};
        ProFaminstanceInit(in_w, &famtab, &inst);
        ProError rerr = ProFaminstanceRemove(&inst);
        if (rerr != PRO_TK_NO_ERROR && rerr != PRO_TK_E_NOT_FOUND)
            return ctx.err("REGEN_FAILED", "ProFaminstanceRemove failed", "famtable_remove",
                           static_cast<int>(rerr));
    } else if (action == "RETRIEVE") {
        ctx.set_stage("famtable_retrieve");
        if (inst_name.empty())
            return ctx.err("VALIDATION_ERROR", "instance_name is required for retrieve.");
        ProName in_w = {};
        wcscpy_s(in_w, PRO_NAME_SIZE, wide(inst_name).c_str());
        ProFaminstance inst = {};
        ProFaminstanceInit(in_w, &famtab, &inst);

        ProMdl inst_mdl = nullptr;
        ProError rerr = ProFaminstanceMdlGet(&inst, &inst_mdl);
        if (rerr != PRO_TK_NO_ERROR || !inst_mdl)
            rerr = ProFaminstanceRetrieve(&inst, &inst_mdl);
        if (rerr != PRO_TK_NO_ERROR || !inst_mdl) {
            return ctx.err("REGEN_FAILED",
                           "ProFaminstanceRetrieve failed for '" + inst_name + "' (ProError=" +
                               std::to_string(static_cast<int>(rerr)) + ").",
                           "famtable_retrieve", static_cast<int>(rerr));
        }
        ProSolidRegenerate(static_cast<ProSolid>(inst_mdl), PRO_REGEN_NO_FLAGS);
        FastSummaryResult isum = compute_fast_summary(inst_mdl, &ctx.session, false, false);

        if (req.value("save_instance", false)) {
            fs::path out_dir;
            std::string od = req.value("output_dir", work_dir);
            if (!od.empty()) {
                out_dir = fs::path(wide(od));
            } else {
                ProPath orig = {};
                if (ProMdlOriginGet(gen_mdl, orig) == PRO_TK_NO_ERROR && orig[0])
                    out_dir = fs::path(orig).parent_path();
            }
            if (!out_dir.empty()) {
                std::error_code ec;
                fs::create_directories(out_dir, ec);
                ScopedWorkDir wd(out_dir.wstring());
                ProPath dest = {};
                wcscpy_s(dest, PRO_PATH_SIZE, out_dir.wstring().c_str());
                if (ProMdlnameBackup(inst_mdl, dest) == PRO_TK_NO_ERROR) {
                    ProMdlType imt = PRO_MDL_PART;
                    ProMdlTypeGet(inst_mdl, &imt);
                    std::wstring ext = (imt == PRO_MDL_ASSEMBLY) ? L".asm" : L".prt";
                    std::wstring disk = DaemonSessionState::resolve_disk_file(
                        (out_dir / (wide(isum.model_name) + ext)).wstring());
                    saved_inst_path = utf8(disk);
                }
            }
        }
        retrieved_json = {
            {"name", isum.model_name},
            {"type", isum.model_type},
            {"summary", isum.to_summary_json()},
            {"state_hash", isum.state_hash},
        };
    } else if (action != "LIST") {
        return ctx.err("VALIDATION_ERROR", "Unsupported v2_famtable action: " + action);
    }

    if (do_save && (action == "ADD_INSTANCE" || action == "REMOVE_INSTANCE")) {
        fs::path out_dir;
        if (!work_dir.empty()) {
            out_dir = fs::path(wide(work_dir));
        } else {
            ProPath orig = {};
            if (ProMdlOriginGet(gen_mdl, orig) == PRO_TK_NO_ERROR && orig[0])
                out_dir = fs::path(orig).parent_path();
        }
        if (!out_dir.empty()) {
            ScopedWorkDir wd(out_dir.wstring());
            ProPath dest = {};
            wcscpy_s(dest, PRO_PATH_SIZE, out_dir.wstring().c_str());
            ProMdlnameBackup(gen_mdl, dest);
        }
    }

    collect_famtable_state(&famtab, mm_scale, cols_raw, cols_json, insts_json);
    FastSummaryResult fsum = compute_fast_summary(gen_mdl, &ctx.session, false, false);

    J out = {
        {"target", fsum.model_name},
        {"action", req.value("action", "list")},
        {"columns", std::move(cols_json)},
        {"instances", std::move(insts_json)},
        {"state_hash", fsum.state_hash},
    };
    if (!retrieved_json.is_null())
        out["retrieved_model"] = std::move(retrieved_json);
    if (!saved_inst_path.empty())
        out["saved_path"] = saved_inst_path;
    return ctx.ok(std::move(out));
}

} // namespace creov2
