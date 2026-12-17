#include "pch.h"
#include "generic_api.h"
#include "generic_internal.h"
#include "inspection_units.h"
#include "assembly_units.h"
#include "surface_measure.h"
#include "quilt_query.h"
#include <ProContour.h>
#include <ProDirection.h>
#include <ProDtmCsys.h>
#include <ProDtmPnt.h>
#include <ProEdge.h>
#include <ProFlatsrf.h>
#include <ProMove.h>
#include <ProRound.h>
#include <ProThicken.h>
#include <ProSolidify.h>
#include <ProBooleanBodies.h>
#include <ProRib.h>
#include <ProCsys.h>
#include <ProPoint.h>
#include <ProSurface.h>

#include <cmath>
#include <set>
#include <vector>

#include "quilt_gauge_guard.h"

void generic_csys(const J &op) {
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_CSYS);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op["label"]).c_str());
    ProSelection s = resolve(op.value("reference", J{{"kind", "default_csys"}}));
    ref(node(node(root, PRO_E_CSYS_ORIGIN_CONSTRS), PRO_E_CSYS_ORIGIN_CONSTR),
        PRO_E_CSYS_ORIGIN_CONSTR_REF, s);
    ProSelectionFree(&s);
    integer(root, PRO_E_CSYS_OFFSET_TYPE, PRO_CSYS_OFFSET_CARTESIAN);
    integer(root, PRO_E_CSYS_ORIENT_BY_METHOD, PRO_CSYS_ORIENT_BY_SEL_CSYS_AXES);
    ProElement moves = node(root, PRO_E_CSYS_ORIENTMOVES);
    for (int step = 0; step < 6; step++) {
        int i = (step + 3) % 6;
        ProElement move = node(moves, PRO_E_CSYS_ORIENTMOVE);
        integer(move, PRO_E_CSYS_ORIENTMOVE_MOVE_TYPE, i);
        real(move, PRO_E_CSYS_ORIENTMOVE_MOVE_VAL, op[i < 3 ? "translation" : "rotation"][i % 3]);
    }
    ProFeature f = create(root);
    ProElementFree(&root);
    remember(op, f);
    J ids = J::array();
    CK(ProFeatureGeomitemVisit(&f, PRO_CSYS, collect_geom_ids, nullptr, &ids));
    if (ids.size() != 1)
        throw std::runtime_error("Coordinate system geometry missing");
    ProCsys cs;
    CK(ProCsysInit((ProSolid)board, ids[0]["id"], &cs));
    ProGeomitemdata *data = nullptr;
    CK(ProCsysDataGet(cs, &data));
    auto c = data->data.p_csys_data;
    stage_operation_result({{"op", "datum_csys"},
                            {"origin", xyz(c->origin)},
                            {"x_axis", xyz(c->x_vector)},
                            {"y_axis", xyz(c->y_vector)},
                            {"z_axis", xyz(c->z_vector)}});
    ProGeomitemdataFree(&data);
}
void generic_points(const J &op) {
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_DATUM_POINT);
    integer(root, PRO_E_DPOINT_TYPE, PRO_DPOINT_TYPE_OFFSET_CSYS);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op["label"]).c_str());
    integer(root, PRO_E_DPOINT_OFST_CSYS_TYPE, PRO_DTMPNT_OFFCSYS_CARTESIAN);
    integer(root, PRO_E_DPOINT_OFST_CSYS_WITH_DIMS, PRO_B_TRUE);
    ProSelection s = resolve(op.value("reference", J{{"kind", "default_csys"}}));
    ref(root, PRO_E_DPOINT_OFST_CSYS_REF, s);
    ProSelectionFree(&s);
    ProElement points = node(root, PRO_E_DPOINT_OFST_CSYS_PNTS_ARRAY);
    for (auto point : op["points"]) {
        ProElement p = node(points, PRO_E_DPOINT_OFST_CSYS_PNT);
        text(p, PRO_E_DPOINT_OFST_CSYS_PNT_NAME, wide(point["name"]).c_str());
        real(p, PRO_E_DPOINT_OFST_CSYS_DIR1_VAL, point["position"][0]);
        real(p, PRO_E_DPOINT_OFST_CSYS_DIR2_VAL, point["position"][1]);
        real(p, PRO_E_DPOINT_OFST_CSYS_DIR3_VAL, point["position"][2]);
    }
    ProFeature f = create(root);
    ProElementFree(&root);
    remember(op, f);
}
static int verified_feature_quilt(ProFeature &f) {
    J ids = J::array();
    if (ProFeatureGeomitemVisit(&f, PRO_QUILT, collect_geom_ids, nullptr, &ids) !=
            PRO_TK_NO_ERROR ||
        ids.size() != 1 || !ids[0]["id"].is_number_integer())
        return -1;
    int id = ids[0]["id"].get<int>();
    ProQuilt quilt = nullptr;
    if (id < 0 || ProQuiltInit((ProSolid)board, id, &quilt) != PRO_TK_NO_ERROR || !quilt)
        return -1;
    return id;
}
static ProSelection solidify_quilt_selection(const J &reference) {
    if (reference.at("kind") != "quilt_feature")
        return resolve(reference);
    std::string label = reference.at("label").get<std::string>();
    const J *entry = alias_entry(label);
    if (!entry)
        return resolve(reference);
    std::string result_op = entry->value("op", std::string());
    if (result_op != "quilt_merge" && result_op != "mirror" && result_op != "surface_trim" &&
        result_op != "surface_offset")
        return resolve(reference);

    auto units = inspect_length_units(board);
    auto scale = length_scale_to_mm(board, units);
    auto verified_selection = [&](int id) {
        ProQuilt quilt = nullptr;
        if (id < 0 || ProQuiltInit((ProSolid)board, id, &quilt) != PRO_TK_NO_ERROR || !quilt)
            throw std::runtime_error("Solidify result label '" + label + "' recorded quilt id " +
                                     std::to_string(id) +
                                     ", but that quilt is not usable in the current model" +
                                     quilt_candidates_hint((ProSolid)board, units, scale));
        return selection(id, PRO_QUILT);
    };

    // Merge and trim remember the quilt actually measured by their native
    // implementation. Never replace that relation with a feature reverse visit:
    // a merge result can still belong to the original target feature.
    const char *id_key = result_op == "surface_trim" ? "result_quilt_id" : "quilt_id";
    auto recorded = entry->find(id_key);
    if (recorded != entry->end() && recorded->is_number_integer())
        return verified_selection(recorded->get<int>());

    // A mirror created earlier in this same atomic plan has not passed through
    // Python closeout yet. Use the kernel's exact feature/quilt membership and
    // accept it only when it names one quilt; bbox and recency play no part.
    if (result_op == "mirror" && entry->at("feature_id").is_number_integer()) {
        int feature_id = entry->at("feature_id").get<int>();
        J collected = collect_model_quilts((ProSolid)board, units, scale);
        std::set<int> matches;
        for (const auto &record : collected["records"]) {
            if (!record["quilt_id"].is_number_integer() || !record["feature_ids"].is_array())
                continue;
            for (const auto &owner : record["feature_ids"])
                if (owner.is_number_integer() && owner.get<int>() == feature_id) {
                    matches.insert(record["quilt_id"].get<int>());
                    break;
                }
        }
        if (matches.size() == 1)
            return verified_selection(*matches.begin());
    }
    throw std::runtime_error("Solidify result label '" + label + "' (" + result_op +
                             ") does not identify exactly one usable result quilt; use the "
                             "operation receipt's quilt_id as {kind:\"quilt\",id:N}" +
                             quilt_candidates_hint((ProSolid)board, units, scale));
}
void generic_fill(const J &op) {
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_DATUM_SURF);
    integer(root, PRO_E_FEATURE_FORM, PRO_FLAT);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op["label"]).c_str());
    ProSelection s = selection(feature_id(op["sketch"]), PRO_FEATURE);
    ref(node(root, PRO_E_STD_SECTION), PRO_E_SEC_USE_SKETCH, s);
    ProSelectionFree(&s);
    ProFeature f = create(root);
    ProElementFree(&root);
    J details = {{"feature_id", (int)f.id}};
    int quilt_id = verified_feature_quilt(f);
    if (quilt_id >= 0) {
        details["quilt_id"] = quilt_id;
        remember(op, f, {{"quilt_id", quilt_id}});
    } else {
        // Zero/ambiguous/unreadable geometry stays unidentified; never borrow a
        // nearby quilt merely to fill the receipt.
        remember(op, f);
    }
    stage_operation_result(details);
}
void generic_surface_solid(const J &op) {
    const std::string op_kind = op.value("op", std::string("thicken"));
    const bool thin = (op_kind == "thicken" || op_kind == "surface_thicken");
    const bool cut = op.value("mode", std::string("add")) == "cut";
    J ref_spec = op.at("reference");
    if (ref_spec.is_string())
        ref_spec = J{{"kind", "quilt_feature"}, {"label", ref_spec.get<std::string>()}};
    // S06: a quilt becomes a solid only when it is closed. ProQuiltVolumeEval
    // answers for a closed quilt and returns PRO_TK_INVALID_TYPE for an open
    // one, so the closure is measured, not assumed, and an open quilt is
    // refused with that code instead of a bare feature failure.
    ProSelection s =
        solidify_quilt_selection(ref_spec);
    int target_quilt_id = -1;
    J closure = J(nullptr);
    if (!thin && !cut) {
        ProModelitem item;
        CK(ProSelectionModelitemGet(s, &item));
        target_quilt_id = item.id;
        ProQuilt target_quilt = nullptr;
        if (ProQuiltInit((ProSolid)board, target_quilt_id, &target_quilt))
            throw std::runtime_error("solidify could not open the referenced quilt (id " +
                                     std::to_string(target_quilt_id) + ")");
        MeasurementOutcome closed = quilt_closed_native(target_quilt);
        closure = {{"available", closed.available},
                   {"query_code", (int)closed.query_code},
                   {"reason", closed.reason ? J(closed.reason) : J(nullptr)}};
        if (quilt_closed_is_open(closed))
            throw std::runtime_error(
                "solidify requires a closed quilt; the referenced quilt is open "
                "(ProQuiltVolumeEval=" +
                std::to_string((int)closed.query_code) +
                (closed.reason ? std::string(", ") + closed.reason : std::string()) + ")");
    } else {
        ProModelitem item = {};
        if (ProSelectionModelitemGet(s, &item) == PRO_TK_NO_ERROR)
            target_quilt_id = item.id;
    }
    // The volume is the solid's own measure, so it is read after the feature
    // exists. A model without a solid yet has no mass property, and that is
    // reported as unknown instead of zero.
    bool volume_before_known = true;
    double volume_before = 0.0;
    try {
        volume_before = volume();
    } catch (...) {
        volume_before_known = false;
    }
    const std::string side_raw = op.value("side", std::string("positive"));
    const std::string side = (side_raw == "both")    ? "symmetric"
                             : (side_raw == "side1") ? "positive"
                             : (side_raw == "side2") ? "negative"
                                                     : side_raw;
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, cut ? PRO_FEAT_CUT : PRO_FEAT_PROTRUSION);
    integer(root, PRO_E_FEATURE_FORM, PRO_USE_SURFS);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op["label"]).c_str());
    if (thin)
        integer(root, PRO_E_FEAT_FORM_ALWAYS_THIN, PRO_THIN);
    ref(root, thin ? PRO_E_STD_USEQLT_QLT : PRO_E_PATCH_QUILT, s);
    ProSelectionFree(&s);
    double thick_val = 0.0;
    if (thin) {
        if (op.contains("thickness_mm") && op["thickness_mm"].is_number())
            thick_val = op["thickness_mm"].get<double>();
        else if (op.contains("thickness") && op["thickness"].is_number())
            thick_val = op["thickness"].get<double>();
        else if (op.contains("distance_mm") && op["distance_mm"].is_number())
            thick_val = op["distance_mm"].get<double>();
        else if (op.contains("distance") && op["distance"].is_number())
            thick_val = op["distance"].get<double>();
        if (!(thick_val > 0.0) || !std::isfinite(thick_val)) {
            ProElementFree(&root);
            throw std::runtime_error(op_kind + " requires a positive thickness_mm / thickness");
        }
        auto units = inspect_length_units(board);
        auto unit_scale = length_scale_to_mm(board, units);
        const double thick_native =
            (unit_scale.known && unit_scale.scale > 0.0) ? (thick_val / unit_scale.scale) : thick_val;
        real(root, PRO_E_THICKNESS, thick_native);
        integer(root, PRO_E_STD_USEQLT_SIDE,
                side == "symmetric"  ? PRO_THICKEN_BOTH_SIDES
                : side == "positive" ? PRO_THICKEN_SIDE_ONE
                                     : PRO_THICKEN_SIDE_TWO);
        integer(root, PRO_E_SRF_OFFS_METHOD, PRO_OFFS_METH_NORMTOSURF);
    } else
        integer(root, PRO_E_PATCH_MATERIAL_SIDE,
                side == "positive" ? PRO_SOLIDIFY_SIDE_ONE : PRO_SOLIDIFY_SIDE_TWO);
    body_options(root, op);
    ProFeature f = create(root);
    ProElementFree(&root);
    J extra = {{"target_quilt_id", target_quilt_id >= 0 ? J(target_quilt_id) : J(nullptr)},
               {"closure", closure},
               {"side", side},
               {"volume_before_mm3", volume_before_known ? J(volume_before) : J(nullptr)}};
    if (thin)
        extra["thickness_mm"] = thick_val;
    if (!cut) {
        double volume_after = volume();
        extra["volume_after_mm3"] = volume_after;
    }
    // The operation result is what a client reads, so the measured numbers are
    // staged there as well; remember() only feeds the alias table.
    stage_operation_result(extra);
    remember(op, f, extra);
}

// Phase 2/3 True Surface Offset Quilt Kernel:
// Produces a new independent PRO_QUILT offset along the surface normal with zero
// solid volume increase (solid thicken lives in surface_thicken / thicken).
// Route 1: Planar quilt -> ProMove.h (PRO_FEAT_SRF_MDL + PRO_SURF_TRANS_TYPE_MOVE + KEEP_ORIGINAL).
// Route 3: Single planar solid face -> offset_plane + external contour sketch + surface_fill.
// Route 2: Curved quilt / freeform solid surface (and fallback) -> curvature_uv_range +
//          ProSurfaceXyzdataEval(P + sign * d * unit_N) + curve_from_points + surface_loft.
namespace {

struct OffsetSurfaceEntry {
    ProSurface handle = nullptr;
    int id = -1;
    bool planar = false;
    V plane_origin{0.0, 0.0, 0.0};
    V plane_normal{0.0, 0.0, 1.0};
};

struct OffsetSurfaceVisitCtx {
    std::vector<OffsetSurfaceEntry> entries;
    bool all_planar = true;
};

static ProError offset_quilt_srf_cb(ProSurface srf, ProError status, ProAppData data) {
    if (status || !srf)
        return PRO_TK_NO_ERROR;
    auto *ctx = static_cast<OffsetSurfaceVisitCtx *>(data);
    OffsetSurfaceEntry e;
    e.handle = srf;
    ProSurfaceIdGet(srf, &e.id);
    ProGeomitemdata *gd = nullptr;
    if (ProSurfaceDataGet(srf, &gd) == PRO_TK_NO_ERROR && gd && gd->data.p_surface_data) {
        if (gd->data.p_surface_data->type == PRO_SRF_PLANE) {
            e.planar = true;
            const auto &pl = gd->data.p_surface_data->srf_shape.plane;
            e.plane_origin = {pl.origin[0], pl.origin[1], pl.origin[2]};
            e.plane_normal = normalized({pl.e3[0], pl.e3[1], pl.e3[2]});
        } else {
            ctx->all_planar = false;
        }
    } else {
        ctx->all_planar = false;
    }
    if (gd)
        ProGeomitemdataFree(&gd);
    ctx->entries.push_back(e);
    return PRO_TK_NO_ERROR;
}

static bool extract_planar_face_outer_loop_3d(ProSurface srf, std::vector<V> &loop_pts,
                                              bool &is_full_circle, V &circle_center,
                                              double &circle_radius) {
    is_full_circle = false;
    loop_pts.clear();
    struct LoopCtx {
        ProSurface srf = nullptr;
        std::vector<ProEdge> edges;
        bool found = false;
    } lctx;
    lctx.srf = srf;
    ProSurfaceContourVisit(
        srf,
        [](ProContour cntr, ProError st, ProAppData d) -> ProError {
            auto *lc = static_cast<LoopCtx *>(d);
            if (st || lc->found)
                return PRO_TK_NO_ERROR;
            ProContourTraversal trav = PRO_CONTOUR_TRAV_INTERNAL;
            if (ProContourTraversalGet(cntr, &trav) != PRO_TK_NO_ERROR ||
                trav != PRO_CONTOUR_TRAV_EXTERNAL)
                return PRO_TK_NO_ERROR;
            lc->found = true;
            ProContourEdgeVisit(
                lc->srf, cntr,
                [](ProEdge edge, ProError est, ProAppData d2) -> ProError {
                    if (!est && edge)
                        static_cast<LoopCtx *>(d2)->edges.push_back(edge);
                    return PRO_TK_NO_ERROR;
                },
                nullptr, d);
            return PRO_TK_USER_ABORT;
        },
        nullptr, &lctx);
    if (!lctx.found || lctx.edges.empty())
        return false;

    // Fast exact check: single full circle or 2 coaxial 180-deg arcs forming a circle
    if (lctx.edges.size() == 1 || lctx.edges.size() == 2) {
        bool all_same_circle = true;
        V ref_c{0.0, 0.0, 0.0};
        double ref_r = -1.0;
        for (ProEdge edge : lctx.edges) {
            ProGeomitemdata *gd = nullptr;
            if (ProEdgeDataGet(edge, &gd) != PRO_TK_NO_ERROR || !gd || !gd->data.p_curve_data) {
                all_same_circle = false;
                if (gd)
                    ProGeomitemdataFree(&gd);
                break;
            }
            ProEnttype ct = PRO_ENT_NONE;
            ProVector v1 = {}, v2 = {}, orig = {};
            double st_a = 0.0, en_a = 0.0, rad = 0.0;
            bool ok_arc = (ProCurvedataTypeGet(gd->data.p_curve_data, &ct) == PRO_TK_NO_ERROR &&
                           ct == PRO_ENT_ARC &&
                           ProArcdataGet(gd->data.p_curve_data, v1, v2, orig, &st_a, &en_a, &rad) ==
                               PRO_TK_NO_ERROR &&
                           rad > 1e-6);
            ProGeomitemdataFree(&gd);
            if (!ok_arc) {
                all_same_circle = false;
                break;
            }
            V c{orig[0], orig[1], orig[2]};
            if (ref_r < 0.0) {
                ref_c = c;
                ref_r = rad;
            } else {
                V dc = add(c, scale(ref_c, -1.0));
                if (std::fabs(rad - ref_r) > 1e-3 || std::sqrt(dot(dc, dc)) > 1e-3) {
                    all_same_circle = false;
                    break;
                }
            }
        }
        if (all_same_circle && ref_r > 1e-6) {
            is_full_circle = true;
            circle_center = ref_c;
            circle_radius = ref_r;
            return true;
        }
    }

    // General outer loop: sample each edge and chain segments head-to-tail
    std::vector<std::vector<V>> segs;
    segs.reserve(lctx.edges.size());
    for (ProEdge edge : lctx.edges) {
        ProEnttype et = PRO_ENT_NONE;
        ProEdgeTypeGet(edge, &et);
        const int steps = (et == PRO_ENT_LINE) ? 1 : 16;
        std::vector<V> pts;
        pts.reserve(static_cast<size_t>(steps) + 1);
        for (int k = 0; k <= steps; ++k) {
            double t = static_cast<double>(k) / static_cast<double>(steps);
            ProVector p = {}, d1 = {}, d2 = {}, dir = {};
            if (ProEdgeXyzdataEval(edge, t, p, d1, d2, dir) != PRO_TK_NO_ERROR)
                return false;
            pts.push_back({p[0], p[1], p[2]});
        }
        segs.push_back(std::move(pts));
    }
    if (segs.empty())
        return false;

    auto dist3 = [](const V &a, const V &b) {
        V d = add(a, scale(b, -1.0));
        return std::sqrt(dot(d, d));
    };

    std::vector<bool> used(segs.size(), false);
    std::vector<V> chain = segs[0];
    used[0] = true;
    for (size_t iter = 1; iter < segs.size(); ++iter) {
        const V &tail = chain.back();
        size_t best_idx = segs.size();
        bool best_rev = false;
        double best_d = 1e30;
        for (size_t j = 0; j < segs.size(); ++j) {
            if (used[j])
                continue;
            double df = dist3(tail, segs[j].front());
            double dr = dist3(tail, segs[j].back());
            if (df < best_d) {
                best_d = df;
                best_idx = j;
                best_rev = false;
            }
            if (dr < best_d) {
                best_d = dr;
                best_idx = j;
                best_rev = true;
            }
        }
        if (best_idx >= segs.size())
            break;
        used[best_idx] = true;
        auto seg = segs[best_idx];
        if (best_rev)
            std::reverse(seg.begin(), seg.end());
        for (size_t k = 1; k < seg.size(); ++k)
            chain.push_back(seg[k]);
    }
    if (chain.size() >= 2 && dist3(chain.front(), chain.back()) < 1e-4)
        chain.pop_back();
    if (chain.size() < 3)
        return false;
    loop_pts = std::move(chain);
    return true;
}

static bool build_offset_quilt_via_uv_loft(const std::string &base_label, ProSurface target_srf,
                                           bool is_planar, double dist_native, double sign,
                                           double scale_to_mm, int u_samples, int v_samples,
                                           int &out_feature_id, int &out_quilt_id,
                                           std::string &out_err) {
    CurvatureUvRange uv_rng = curvature_uv_range(target_srf);
    if (!uv_rng.available) {
        out_err = uv_rng.reason ? uv_rng.reason : "surface_uv_range_unavailable";
        return false;
    }
    const int nu = std::max(2, std::min(21, u_samples > 0 ? u_samples : (is_planar ? 3 : 9)));
    const int nv = std::max(2, std::min(15, v_samples > 0 ? v_samples : (is_planar ? 2 : 5)));

    J section_refs = J::array();
    std::vector<int> helper_feat_ids;
    for (int iv = 0; iv < nv; ++iv) {
        const double tv = static_cast<double>(iv) / static_cast<double>(nv - 1);
        const double v = uv_rng.v_min + (uv_rng.v_max - uv_rng.v_min) * tv;
        J pts_mm = J::array();
        for (int iu = 0; iu < nu; ++iu) {
            const double tu = static_cast<double>(iu) / static_cast<double>(nu - 1);
            const double u = uv_rng.u_min + (uv_rng.u_max - uv_rng.u_min) * tu;
            ProUvParam uv = {u, v};
            ProVector p = {}, d1[2] = {}, d2[3] = {}, n = {};
            if (ProSurfaceXyzdataEval(target_srf, uv, p, d1, d2, n) != PRO_TK_NO_ERROR) {
                out_err = "ProSurfaceXyzdataEval failed during surface_offset UV sampling";
                for (int fid : helper_feat_ids)
                    delete_feature_quiet(fid);
                return false;
            }
            const double nlen = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
            if (nlen <= 1e-12 || !std::isfinite(nlen)) {
                out_err = "Degenerate surface normal during surface_offset UV sampling";
                for (int fid : helper_feat_ids)
                    delete_feature_quiet(fid);
                return false;
            }
            const double qx = (p[0] + sign * dist_native * (n[0] / nlen)) * scale_to_mm;
            const double qy = (p[1] + sign * dist_native * (n[1] / nlen)) * scale_to_mm;
            const double qz = (p[2] + sign * dist_native * (n[2] / nlen)) * scale_to_mm;
            pts_mm.push_back(J::array({qx, qy, qz}));
        }
        J crv_op = {{"op", "curve_from_points"},
                    {"label", base_label + "_oc" + std::to_string(iv + 1)},
                    {"points", std::move(pts_mm)},
                    {"closed", false}};
        staged_operation_result = J::object();
        has_staged_operation_result = false;
        generic_curve_from_points(crv_op);
        if (!staged_operation_result.contains("curve_id") ||
            !staged_operation_result["curve_id"].is_number_integer()) {
            out_err = "curve_from_points produced no curve_id during surface_offset";
            for (int fid : helper_feat_ids)
                delete_feature_quiet(fid);
            return false;
        }
        if (staged_operation_result.contains("feature_id") &&
            staged_operation_result["feature_id"].is_number_integer())
            helper_feat_ids.push_back(staged_operation_result["feature_id"].get<int>());
        section_refs.push_back(
            J{{"kind", "curve"}, {"id", staged_operation_result["curve_id"].get<int>()}});
    }

    J loft_op = {{"op", "surface_loft"},
                 {"label", base_label},
                 {"sections", std::move(section_refs)},
                 {"interpolation", nv == 2 ? "straight" : "smooth"}};
    staged_operation_result = J::object();
    has_staged_operation_result = false;
    generic_surface_loft(loft_op);
    if (!staged_operation_result.contains("quilt_id") ||
        !staged_operation_result["quilt_id"].is_number_integer() ||
        !staged_operation_result.contains("feature_id") ||
        !staged_operation_result["feature_id"].is_number_integer()) {
        out_err = "surface_loft did not produce a valid quilt_id during surface_offset";
        return false;
    }
    out_feature_id = staged_operation_result["feature_id"].get<int>();
    out_quilt_id = staged_operation_result["quilt_id"].get<int>();
    return true;
}

} // namespace

void generic_surface_offset(const J &op) {
    const std::string label = op.at("label").get<std::string>();
    double dist_mm = 0.0;
    if (op.contains("distance_mm") && op["distance_mm"].is_number())
        dist_mm = op["distance_mm"].get<double>();
    else if (op.contains("distance") && op["distance"].is_number())
        dist_mm = op["distance"].get<double>();
    else if (op.contains("offset_mm") && op["offset_mm"].is_number())
        dist_mm = op["offset_mm"].get<double>();
    else if (op.contains("offset") && op["offset"].is_number())
        dist_mm = op["offset"].get<double>();
    if (!(dist_mm > 0.0) || !std::isfinite(dist_mm))
        throw std::runtime_error("surface_offset requires a positive distance_mm / distance");

    const std::string side_raw = op.value("side", std::string("positive"));
    const bool negative = (side_raw == "negative" || side_raw == "side2");
    const std::string side = negative ? "negative" : "positive";
    const double sign = negative ? -1.0 : 1.0;

    J ref_spec = op.at("reference");
    if (ref_spec.is_string())
        ref_spec = J{{"kind", "quilt_feature"}, {"label", ref_spec.get<std::string>()}};
    ProSelection s = (ref_spec.is_object() && ref_spec.value("kind", "") == "quilt_feature")
                         ? solidify_quilt_selection(ref_spec)
                         : resolve(ref_spec);
    ProModelitem item = {};
    CK(ProSelectionModelitemGet(s, &item));
    ProSelectionFree(&s);

    const auto units = inspect_length_units(board);
    const auto unit_scale = length_scale_to_mm(board, units);
    const double scale_to_mm = (unit_scale.known && unit_scale.scale > 0.0) ? unit_scale.scale : 1.0;
    const double dist_native = dist_mm / scale_to_mm;

    double volume_before = 0.0;
    bool volume_before_known = true;
    try {
        volume_before = volume();
    } catch (...) {
        volume_before_known = false;
    }

    OffsetSurfaceVisitCtx visit_ctx;
    int target_quilt_id = -1;
    MeasurementOutcome source_area;
    if (item.type == PRO_QUILT) {
        target_quilt_id = item.id;
        ProQuilt q = nullptr;
        CK(ProQuiltInit((ProSolid)board, target_quilt_id, &q));
        source_area = quilt_area_native(q);
        ProQuiltSurfaceVisit(q, offset_quilt_srf_cb, nullptr, &visit_ctx);
    } else if (item.type == PRO_SURFACE) {
        ProSurface srf = nullptr;
        CK(ProSurfaceInit((ProSolid)board, item.id, &srf));
        source_area = surface_area_native(srf);
        offset_quilt_srf_cb(srf, PRO_TK_NO_ERROR, &visit_ctx);
    } else {
        throw std::runtime_error(
            "surface_offset reference must resolve to a PRO_QUILT or PRO_SURFACE (got type " +
            std::to_string((int)item.type) + ")");
    }
    if (visit_ctx.entries.empty())
        throw std::runtime_error("surface_offset target contains no readable surfaces");

    int created_feat_id = -1;
    int created_quilt_id = -1;
    std::string impl_route;

    // Route 1: Planar quilt -> ProMove.h copy-translate along face normal (preserves exact contour & holes)
    if (item.type == PRO_QUILT && visit_ctx.all_planar && visit_ctx.entries[0].id >= 0) {
        ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
        try {
            integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_SRF_MDL);
            integer(root, PRO_E_SRF_TRANS_TYPE, PRO_SURF_TRANS_TYPE_MOVE);
            text(root, PRO_E_STD_FEATURE_NAME, wide(label).c_str());
            set_refs(node(root, PRO_E_SRF_TR_SURF_SELECTION),
                     J::array({J{{"kind", "quilt"}, {"id", target_quilt_id}}}));
            integer(root, PRO_E_MOVE_WITH_COPY, PRO_MOVE_KEEP_ORIGINAL);
            ProElement trf_arr = node(root, PRO_E_MOVE_GEOM_TRF_ARR);
            ProElement trf = node(trf_arr, PRO_E_MOVE_GEOM_TRF);
            integer(trf, PRO_E_SRF_TR_MOVE_TYPE, PRO_MOVE_TYPE_TRANS);
            ProElement dir_comp = node(trf, PRO_E_DIRECTION_COMPOUND);
            ProSelection dir_sel = selection(visit_ctx.entries[0].id, PRO_SURFACE);
            ref(dir_comp, PRO_E_DIRECTION_REFERENCE, dir_sel);
            ProSelectionFree(&dir_sel);
            integer(dir_comp, PRO_E_DIRECTION_FLIP,
                    negative ? PRO_DIRECTION_FLIP_AGAINST : PRO_DIRECTION_FLIP_ALONG);
            real(trf, PRO_E_SRF_TR_VAL_ELEM, dist_native);
            ProFeature mf = create(root);
            ProElementFree(&root);
            root = nullptr;
            int qid = verified_feature_quilt(mf);
            if (qid >= 0 && feature_is_healthy_active(&mf)) {
                created_feat_id = mf.id;
                created_quilt_id = qid;
                impl_route = "pro_move_planar_quilt";
            } else if (mf.id > 0) {
                delete_feature_quiet(mf.id);
            }
        } catch (...) {
            if (root)
                ProElementFree(&root);
        }
    }

    // Route 3: Single planar solid surface -> offset_plane + external contour sketch + surface_fill
    if (created_quilt_id < 0 && item.type == PRO_SURFACE && visit_ctx.entries.size() == 1 &&
        visit_ctx.entries[0].planar) {
        const auto &pe = visit_ctx.entries[0];
        std::vector<V> loop_3d;
        bool is_circle = false;
        V c_center{0.0, 0.0, 0.0};
        double c_rad = 0.0;
        if (extract_planar_face_outer_loop_3d(pe.handle, loop_3d, is_circle, c_center, c_rad)) {
            int pln_fid = -1, sk_fid = -1;
            try {
                ProFeature pln_f =
                    offset_plane(J{{"kind", "surface"}, {"id", pe.id}}, sign * dist_native,
                                 wide(label + "_offpln"));
                pln_fid = pln_f.id;
                planes.clear();
                CK(ProFeatureGeomitemVisit(&pln_f, PRO_SURFACE, geom_cb, nullptr, nullptr));
                if (planes.size() == 1) {
                    const int off_sid = planes[0].id;
                    const V off_n = normalized(
                        {planes[0].n[0], planes[0].n[1], planes[0].n[2]});
                    const V off_o = {planes[0].o[0], planes[0].o[1], planes[0].o[2]};
                    V pref = (std::fabs(off_n[0]) < 0.9) ? V{1.0, 0.0, 0.0} : V{0.0, 1.0, 0.0};
                    V u_ax = normalized(add(pref, scale(off_n, -dot(pref, off_n))));
                    V v_ax = normalized(cross(off_n, u_ax));
                    auto to_uv_mm = [&](const V &p3) -> J {
                        V p_off = add(p3, scale(pe.plane_normal, sign * dist_native));
                        V d = add(p_off, scale(off_o, -1.0));
                        return J::array({dot(d, u_ax) * scale_to_mm, dot(d, v_ax) * scale_to_mm});
                    };
                    J entities = J::array();
                    if (is_circle) {
                        entities.push_back({{"type", "circle"},
                                            {"name", "c_off"},
                                            {"center", to_uv_mm(c_center)},
                                            {"radius", c_rad * scale_to_mm}});
                    } else {
                        J pts_2d = J::array();
                        for (const V &p3 : loop_3d)
                            pts_2d.push_back(to_uv_mm(p3));
                        entities.push_back({{"type", "polyline"},
                                            {"name", "poly_off"},
                                            {"points", std::move(pts_2d)},
                                            {"closed", true}});
                    }
                    const std::string sk_lbl = label + "_offsk";
                    J sk_op = {{"op", "sketch"},
                               {"label", sk_lbl},
                               {"plane",
                                {{"reference", {{"kind", "surface"}, {"id", off_sid}}},
                                 {"origin", xyz(scale(off_o, scale_to_mm).data())},
                                 {"u_axis", xyz(u_ax.data())},
                                 {"v_axis", xyz(v_ax.data())}}},
                               {"dimensioning", "coordinates"},
                               {"geometry_tolerance_mm", 0.01},
                               {"entities", std::move(entities)},
                               {"constraints", J::array()},
                               {"dimensions", J::array()}};
                    J sk_res = sketch(sk_op);
                    sk_fid = sk_res.value("feature_id", -1);
                    J fill_op = {{"op", "surface_fill"}, {"label", label}, {"sketch", sk_lbl}};
                    staged_operation_result = J::object();
                    has_staged_operation_result = false;
                    generic_fill(fill_op);
                    if (staged_operation_result.contains("quilt_id") &&
                        staged_operation_result["quilt_id"].is_number_integer()) {
                        created_feat_id = staged_operation_result.value("feature_id", -1);
                        created_quilt_id = staged_operation_result["quilt_id"].get<int>();
                        impl_route = "planar_offset_fill_quilt";
                    }
                }
            } catch (...) {
                if (sk_fid > 0)
                    delete_feature_quiet(sk_fid);
                if (pln_fid > 0)
                    delete_feature_quiet(pln_fid);
            }
        }
    }

    // Route 2: General curved/freeform quilt or surface (or fallback) via UV normal-offset + loft
    if (created_quilt_id < 0) {
        const int u_samples = op.value("u_samples", 0);
        const int v_samples = op.value("v_samples", 0);
        std::vector<int> patch_quilts;
        std::vector<int> patch_feats;
        std::string last_err;
        for (size_t idx = 0; idx < visit_ctx.entries.size(); ++idx) {
            const auto &ent = visit_ctx.entries[idx];
            const std::string sub_lbl = (visit_ctx.entries.size() == 1)
                                            ? label
                                            : (label + "_p" + std::to_string(idx + 1));
            int pfid = -1, pqid = -1;
            if (!build_offset_quilt_via_uv_loft(sub_lbl, ent.handle, ent.planar, dist_native, sign,
                                                scale_to_mm, u_samples, v_samples, pfid, pqid,
                                                last_err)) {
                throw std::runtime_error("surface_offset UV-loft failed on surface " +
                                         std::to_string(ent.id) + ": " + last_err);
            }
            patch_feats.push_back(pfid);
            patch_quilts.push_back(pqid);
        }
        created_feat_id = patch_feats.back();
        created_quilt_id = patch_quilts.front();
        impl_route = "uv_normal_offset_loft_quilt";
        if (patch_quilts.size() > 1) {
            int acc_q = patch_quilts[0];
            for (size_t i = 1; i < patch_quilts.size(); ++i) {
                J m_op = {{"op", "quilt_merge"},
                          {"label", i + 1 == patch_quilts.size()
                                        ? label
                                        : (label + "_m" + std::to_string(i))},
                          {"target", {{"kind", "quilt"}, {"id", acc_q}}},
                          {"tool", {{"kind", "quilt"}, {"id", patch_quilts[i]}}}};
                try {
                    staged_operation_result = J::object();
                    has_staged_operation_result = false;
                    generic_quilt_merge(m_op);
                    if (staged_operation_result.contains("quilt_id") &&
                        staged_operation_result["quilt_id"].is_number_integer()) {
                        acc_q = staged_operation_result["quilt_id"].get<int>();
                        if (staged_operation_result.contains("feature_id") &&
                            staged_operation_result["feature_id"].is_number_integer())
                            created_feat_id = staged_operation_result["feature_id"].get<int>();
                    }
                } catch (...) {
                    break;
                }
            }
            created_quilt_id = acc_q;
            impl_route = "uv_normal_offset_loft_merged_quilt";
        }
    }

    if (created_quilt_id < 0 || created_feat_id <= 0)
        throw std::runtime_error("surface_offset failed to create an independent offset quilt");

    double volume_after = 0.0;
    bool volume_after_known = true;
    try {
        volume_after = volume();
    } catch (...) {
        volume_after_known = false;
    }
    const double vol_delta =
        (volume_before_known && volume_after_known) ? (volume_after - volume_before) : 0.0;
    if (volume_before_known && volume_after_known && std::fabs(vol_delta) > 1e-3) {
        throw std::runtime_error(
            "surface_offset unexpectedly altered solid volume by " + std::to_string(vol_delta) +
            " mm3; use surface_thicken for solid thickening");
    }

    MeasurementOutcome result_area;
    ProQuilt res_q = nullptr;
    if (ProQuiltInit((ProSolid)board, created_quilt_id, &res_q) == PRO_TK_NO_ERROR && res_q)
        result_area = quilt_area_native(res_q);

    ProFeature res_feat = {};
    CK(ProFeatureInit((ProSolid)board, created_feat_id, &res_feat));

    J extra = {{"feature_id", created_feat_id},
               {"quilt_id", created_quilt_id},
               {"target_id", item.id},
               {"target_type", item.type == PRO_QUILT ? "quilt" : "surface"},
               {"target_quilt_id", target_quilt_id >= 0 ? J(target_quilt_id) : J(nullptr)},
               {"implementation", impl_route},
               {"offset_distance_mm", dist_mm},
               {"direction", side},
               {"offset_method", "normal_to_surface"},
               {"source_area_mm2",
                source_area.available ? J(source_area.value * scale_to_mm * scale_to_mm) : J(nullptr)},
               {"result_area_mm2",
                result_area.available ? J(result_area.value * scale_to_mm * scale_to_mm) : J(nullptr)},
               {"volume_before_mm3", volume_before_known ? J(volume_before) : J(nullptr)},
               {"volume_after_mm3", volume_after_known ? J(volume_after) : J(nullptr)},
               {"solid_volume_delta_mm3",
                (volume_before_known && volume_after_known) ? J(vol_delta) : J(nullptr)}};
    stage_operation_result(extra);
    remember(op, res_feat, extra);
}
static void require_boolean_body(int id) {
    ProSolidBody *list = nullptr;
    int n = 0;
    CK(ProSolidBodiesCollect((ProSolid)board, &list));
    CK(ProArraySizeGet((ProArray)list, &n));
    bool found = false;
    ProSolidBodyState found_state = PRO_BODY_STATE_NONE;
    for (int i = 0; i < n; i++) {
        if (list[i].id == id && list[i].owner == board && list[i].type == PRO_BODY) {
            found = true;
            CK(ProSolidBodyStateGet(&list[i], &found_state));
            break;
        }
    }
    if (list)
        ProArrayFree((ProArray *)&list);
    if (!found)
        throw std::runtime_error("BOOLEAN_BODY_NOT_FOUND: boolean_bodies references a body id (" +
                                 std::to_string(id) +
                                 ") that this part does not contain; inspect bodies[].id");
    if (found_state != PRO_BODY_STATE_ACTIVE)
        throw std::runtime_error(
            "BOOLEAN_BODY_INACTIVE: boolean_bodies references a body id (" + std::to_string(id) +
            ") without active material (state=" + std::to_string((int)found_state) + ")");
}

static int active_solid_body_count() {
    ProSolidBody *list = nullptr;
    int n = 0;
    CK(ProSolidBodiesCollect((ProSolid)board, &list));
    CK(ProArraySizeGet((ProArray)list, &n));
    int active = 0;
    for (int i = 0; i < n; i++) {
        ProSolidBodyState state = PRO_BODY_STATE_NONE;
        if (list[i].owner == board && list[i].type == PRO_BODY &&
            ProSolidBodyStateGet(&list[i], &state) == PRO_TK_NO_ERROR &&
            state == PRO_BODY_STATE_ACTIVE)
            active++;
    }
    if (list)
        ProArrayFree((ProArray *)&list);
    return active;
}

void generic_boolean(const J &op) {
    std::string method = op["method"];
    const int bodies_before = active_solid_body_count();
    double volume_before = 0.0;
    bool volume_before_known = true;
    try {
        volume_before = volume();
    } catch (...) {
        volume_before_known = false;
    }
    auto validate_bodies = [&](const J &bodies) {
        for (const auto &body_ref : bodies) {
            if (!body_ref.is_object() || body_ref.value("kind", "") != "body" ||
                !body_ref.contains("id") || !body_ref["id"].is_number_integer())
                throw std::runtime_error("Explicit body IDs are required for boolean_bodies");
            require_boolean_body(body_ref["id"].get<int>());
        }
    };
    validate_bodies(op["targets"]);
    validate_bodies(op["tools"]);

    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_BOOLEANBODIES);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op["label"]).c_str());
    integer(root, PRO_E_BOOLEAN_TYPE,
            method == "union"       ? PRO_MERGE_BOOL_TYPE
            : method == "intersect" ? PRO_INTERSECT_BOOL_TYPE
                                    : PRO_SUBTRACT_BOOL_TYPE);
    auto set_bodies = [&](int elem_id, const J &bodies) {
        if (bodies.size() == 1) {
            ProSelection s = selection(bodies[0]["id"].get<int>(), PRO_BODY);
            ref(root, elem_id, s);
            ProSelectionFree(&s);
        } else {
            ProElement elem = node(root, elem_id);
            ProReference *values = nullptr;
            CK(ProArrayAlloc((int)bodies.size(), sizeof(ProReference), 1, (ProArray *)&values));
            for (size_t i = 0; i < bodies.size(); i++) {
                ProSelection s = selection(bodies[i]["id"].get<int>(), PRO_BODY);
                CK(ProSelectionToReference(s, &values[i]));
                ProSelectionFree(&s);
            }
            CK(ProElementReferencesSet(elem, values));
            ProArrayFree((ProArray *)&values);
        }
    };
    set_bodies(PRO_E_TARGET_BODY, op["targets"]);
    set_bodies(PRO_E_TOOL_BODIES, op["tools"]);
    if (method == "subtract")
        integer(root, PRO_E_KEEP_TOOLS,
                op.value("keep_tools", false) ? PRO_KEEP_TOOL_YES : PRO_KEEP_TOOL_NO);
    ProFeature f = create(root);
    ProElementFree(&root);
    const int bodies_after = active_solid_body_count();
    double volume_after = 0.0;
    bool volume_after_known = true;
    try {
        volume_after = volume();
    } catch (...) {
        volume_after_known = false;
    }
    J extra = {{"method", method},
               {"bodies_before", bodies_before},
               {"bodies_after", bodies_after},
               {"volume_before_mm3", volume_before_known ? J(volume_before) : J(nullptr)},
               {"volume_after_mm3", volume_after_known ? J(volume_after) : J(nullptr)}};
    stage_operation_result(extra);
    remember(op, f, extra);
}
static J rib_element_errors_snapshot() {
    J sample = J::array();
    for (const auto &entry : feature_error_entries)
        sample.push_back(
            {{"element", entry.element}, {"type", entry.type}, {"error", entry.error}});
    return {{"total", feature_error_total},
            {"truncated", feature_error_total > (int)feature_error_entries.size()},
            {"sample", sample}};
}
void generic_rib(const J &op) {
    const std::string side = op["side"];
    const bool flip = op.value("flip", false);
    const int side_opt = side == "symmetric"  ? PRO_RIB_SYMMETRIC
                         : side == "positive" ? PRO_RIB_SIDE_ONE
                                              : PRO_RIB_SIDE_TWO;
    const int matrlside = flip ? PRO_RIB_SEC_SIDE_TWO : PRO_RIB_SEC_SIDE_ONE;
    J rib_diag = {{"failed_stage", nullptr},
                  {"sketch_id", nullptr},
                  {"target_body_id", nullptr},
                  {"thickness_mm", op["thickness"]},
                  {"side", side},
                  {"side_opts_value", side_opt},
                  {"flip", flip},
                  {"matrlside_value", matrlside},
                  {"create_code", nullptr},
                  {"create_element_errors", nullptr},
                  {"feature_id", nullptr},
                  {"extract_code", nullptr},
                  {"matrlside_set_code", nullptr},
                  {"redefine_code", nullptr},
                  {"redefine_element_errors", nullptr},
                  {"status_code", nullptr},
                  {"feature_status", nullptr},
                  {"geometry_visit_code", nullptr},
                  {"geometry_item_count", nullptr},
                  {"geometry_items_sample", J::array()}};

    J state = inspection();
    if (!state["has_solid"].get<bool>()) {
        rib_diag["failed_stage"] = "precheck_no_solid";
        stage_operation_result({{"rib_diagnostics", rib_diag}});
        throw std::runtime_error(
            "Rib requires an existing solid body and an intersecting open profile");
    }
    int sketch_id = feature_id(op["sketch"]);
    rib_diag["sketch_id"] = sketch_id;
    for (const auto &meta : aliases) {
        if (meta.value("feature_id", -1) != sketch_id || !meta.contains("geometry"))
            continue;
        for (const auto &entity : meta["geometry"]) {
            if (entity.value("construction", false) || entity.value("type", "") == "centerline")
                continue;
            std::string kind = entity.value("type", "");
            if (kind == "circle" || kind == "ellipse" || kind == "rectangle" ||
                ((kind == "polyline" || kind == "spline") && entity.value("closed", false))) {
                rib_diag["failed_stage"] = "precheck_closed_profile";
                stage_operation_result({{"rib_diagnostics", rib_diag}});
                throw std::runtime_error(
                    "Rib requires an open profile; closed sketch contours are not accepted");
            }
        }
    }
    ProSolidBody default_body = {};
    if (ProSolidDefaultBodyGet((ProSolid)board, &default_body) == PRO_TK_NO_ERROR)
        rib_diag["target_body_id"] = default_body.id;

    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_RIB);
    integer(root, PRO_E_FEATURE_FORM, PRO_EXTRUDE);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op["label"]).c_str());
    body_options(root, op);
    ProElement section = node(root, PRO_E_RIB_SECTION_COMP);
    ProSelection s = selection(sketch_id, PRO_FEATURE);
    ref(node(section, PRO_E_STD_SECTION), PRO_E_SEC_USE_SKETCH, s);
    ProSelectionFree(&s);
    // ProRib.h: material side is ignored until the standard section is fully
    // defined. Apply the requested side to the extracted native section below.
    real(root, PRO_E_RIB_THICKNESS, op["thickness"]);
    integer(root, PRO_E_RIB_SIDE_OPTS, side_opt);

    ProModelitem mi = {};
    CK(ProMdlToModelitem(board, &mi));
    ProSelection model_sel = nullptr;
    CK(ProSelectionAlloc(nullptr, &mi, &model_sel));
    ProFeatureCreateOptions *cr_opts = nullptr;
    CK(ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, (ProArray *)&cr_opts));
    cr_opts[0] = PRO_FEAT_CR_INCOMPLETE_FEAT;
    ProFeature f = {};
    ProErrorlist create_es = {};
    ProError create_err =
        ProFeatureWithoptionsCreate(model_sel, root, cr_opts, PRO_REGEN_NO_FLAGS, &f, &create_es);
    errors(create_es);
    ProArrayFree((ProArray *)&cr_opts);
    ProSelectionFree(&model_sel);
    ProElementFree(&root);

    const int create_err_total = feature_error_total;
    rib_diag["create_code"] = (int)create_err;
    rib_diag["create_element_errors"] = rib_element_errors_snapshot();
    rib_diag["feature_id"] = f.id > 0 ? J(f.id) : J(nullptr);
    log("ProFeatureWithoptionsCreate=%d\n", (int)create_err);
    if (create_err != PRO_TK_NO_ERROR) {
        rib_diag["failed_stage"] = "rib_create";
        stage_operation_result(
            {{"feature_id", f.id > 0 ? J(f.id) : J(nullptr)}, {"rib_diagnostics", rib_diag}});
        last_feature_error_report =
            feature_error_report("ProFeatureWithoptionsCreate", create_err, "rib_create");
        log("RIB_DIAG stage=rib_create feature_id=%d create_code=%d create_errs=%d\n", f.id,
            (int)create_err, create_err_total);
        check(create_err, "ProFeatureWithoptionsCreate");
    }
    log("created_feature_id=%d\n", f.id);

    ProElement extracted = nullptr;
    ProError extract_err =
        ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &extracted);
    rib_diag["extract_code"] = (int)extract_err;
    log("ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &extracted)=%d\n",
        (int)extract_err);
    if (extract_err != PRO_TK_NO_ERROR) {
        rib_diag["failed_stage"] = "rib_extract_tree";
        stage_operation_result({{"feature_id", f.id}, {"rib_diagnostics", rib_diag}});
        last_feature_error_report =
            feature_error_report("ProFeatureElemtreeExtract", extract_err, "rib_extract_tree");
        log("RIB_DIAG stage=rib_extract_tree feature_id=%d create_code=%d extract_code=%d\n", f.id,
            (int)create_err, (int)extract_err);
        check(extract_err, "ProFeatureElemtreeExtract");
    }

    ProElement matrl_elem = get(extracted, {PRO_E_RIB_SECTION_COMP, PRO_E_STD_MATRLSIDE});
    ProError matrl_err = ProElementIntegerSet(matrl_elem, matrlside);
    rib_diag["matrlside_set_code"] = (int)matrl_err;
    log("ProElementIntegerSet(PRO_E_STD_MATRLSIDE, %d)=%d\n", matrlside, (int)matrl_err);
    if (matrl_err != PRO_TK_NO_ERROR) {
        ProFeatureElemtreeFree(&f, extracted);
        rib_diag["failed_stage"] = "rib_set_matrlside";
        stage_operation_result({{"feature_id", f.id}, {"rib_diagnostics", rib_diag}});
        last_feature_error_report =
            feature_error_report("ProElementIntegerSet", matrl_err, "rib_set_matrlside");
        log("RIB_DIAG stage=rib_set_matrlside feature_id=%d create_code=%d extract_code=%d "
            "matrlside_set_code=%d\n",
            f.id, (int)create_err, (int)extract_err, (int)matrl_err);
        check(matrl_err, "ProElementIntegerSet");
    }

    ProFeatureCreateOptions *rd_opts = nullptr;
    CK(ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, (ProArray *)&rd_opts));
    rd_opts[0] = PRO_FEAT_CR_NO_OPTS;
    ProErrorlist redefine_es = {};
    ProError redefine_err = ProFeatureWithoptionsRedefine(nullptr, &f, extracted, rd_opts,
                                                          PRO_REGEN_NO_FLAGS, &redefine_es);
    errors(redefine_es);
    ProArrayFree((ProArray *)&rd_opts);
    CK(ProFeatureElemtreeFree(&f, extracted));

    const int redefine_err_total = feature_error_total;
    rib_diag["redefine_code"] = (int)redefine_err;
    rib_diag["redefine_element_errors"] = rib_element_errors_snapshot();
    log("CompleteFeature=%d\n", (int)redefine_err);
    if (redefine_err != PRO_TK_NO_ERROR) {
        rib_diag["failed_stage"] = "rib_redefine";
        stage_operation_result({{"feature_id", f.id}, {"rib_diagnostics", rib_diag}});
        last_feature_error_report =
            feature_error_report("ProFeatureWithoptionsRedefine", redefine_err, "rib_redefine");
        log("RIB_DIAG stage=rib_redefine feature_id=%d create_code=%d extract_code=%d "
            "matrlside_set_code=%d redefine_code=%d redefine_errs=%d\n",
            f.id, (int)create_err, (int)extract_err, (int)matrl_err, (int)redefine_err,
            redefine_err_total);
        check(redefine_err, "CompleteFeature");
    }

    ProFeatStatus status = PRO_FEAT_INVALID;
    ProError status_err = ProFeatureStatusGet(&f, &status);
    rib_diag["status_code"] = (int)status_err;
    if (status_err == PRO_TK_NO_ERROR)
        rib_diag["feature_status"] = (int)status;

    J geometry = J::array();
    ProError geom_visit_err =
        ProFeatureGeomitemVisit(&f, PRO_TYPE_UNUSED, collect_geom_ids, nullptr, &geometry);
    rib_diag["geometry_visit_code"] = (int)geom_visit_err;
    rib_diag["geometry_item_count"] = (int)geometry.size();
    J geom_sample = J::array();
    for (size_t i = 0; i < geometry.size() && i < 20; ++i)
        geom_sample.push_back(geometry[i]);
    rib_diag["geometry_items_sample"] = geom_sample;

    log("RIB_DIAG feature_id=%d create_code=%d extract_code=%d matrlside_set_code=%d "
        "redefine_code=%d status_code=%d feature_status=%d geom_items=%d geom_visit_code=%d "
        "create_errs=%d redefine_errs=%d\n",
        f.id, (int)create_err, (int)extract_err, (int)matrl_err, (int)redefine_err, (int)status_err,
        (int)status, (int)geometry.size(), (int)geom_visit_err, create_err_total,
        redefine_err_total);

    if (status_err != PRO_TK_NO_ERROR) {
        rib_diag["failed_stage"] = "rib_status_query";
        stage_operation_result({{"feature_id", f.id}, {"rib_diagnostics", rib_diag}});
        last_feature_error_report =
            feature_error_report("ProFeatureStatusGet", status_err, "rib_status_query");
        check(status_err, "ProFeatureStatusGet");
    }
    if (status != PRO_FEAT_ACTIVE) {
        rib_diag["failed_stage"] = "rib_regeneration";
        stage_operation_result({{"feature_id", f.id}, {"rib_diagnostics", rib_diag}});
        last_feature_error_report =
            feature_error_report("ProFeatureStatusGet", (ProError)status, "rib_regeneration");
        throw std::runtime_error(
            "Rib regeneration failed on the requested material side (feature_id=" +
            std::to_string(f.id) + ", feature_status=" + std::to_string((int)status) +
            ", geometry_items=" + std::to_string((int)geometry.size()) +
            ", create_code=" + std::to_string((int)create_err) +
            ", redefine_code=" + std::to_string((int)redefine_err) +
            "); check profile/body intersection, both-end solid bounding, flip and thickness side");
    }
    stage_operation_result({{"feature_id", f.id}, {"rib_diagnostics", rib_diag}});
    remember(op, f);
}

// Phase 2/3 Trajectory Rib Kernel (traj_rib):
// Builds open-line / polyline / cross-grid plastic ribs with built-in draft
// (PRO_E_EXT_COMP_DRFT_ANG) and optional automatic top_round_mm & root_round_mm
// via native PRO_FEAT_ROUND features.
void generic_traj_rib(const J &op) {
    const std::string label = op.at("label").get<std::string>();
    J state = inspection(false);
    if (!state.value("has_solid", false))
        throw std::runtime_error("traj_rib requires an existing solid body");

    double thickness_mm = 1.2;
    if (op.contains("thickness_mm") && op["thickness_mm"].is_number())
        thickness_mm = op["thickness_mm"].get<double>();
    else if (op.contains("thickness") && op["thickness"].is_number())
        thickness_mm = op["thickness"].get<double>();
    if (!(thickness_mm > 0.0) || !std::isfinite(thickness_mm))
        throw std::runtime_error("traj_rib requires a positive thickness_mm / thickness");

    bool has_height = false;
    double height_mm = 0.0;
    if (op.contains("height_mm") && op["height_mm"].is_number() &&
        op["height_mm"].get<double>() > 0.0) {
        has_height = true;
        height_mm = op["height_mm"].get<double>();
    } else if (op.contains("height") && op["height"].is_number() &&
               op["height"].get<double>() > 0.0) {
        has_height = true;
        height_mm = op["height"].get<double>();
    }
    double draft_deg = 0.0;
    if (op.contains("draft_deg") && op["draft_deg"].is_number())
        draft_deg = op["draft_deg"].get<double>();
    else if (op.contains("draft_angle") && op["draft_angle"].is_number())
        draft_deg = op["draft_angle"].get<double>();
    const double top_round_mm =
        (op.contains("top_round_mm") && op["top_round_mm"].is_number())
            ? op["top_round_mm"].get<double>()
            : 0.0;
    const double root_round_mm =
        (op.contains("root_round_mm") && op["root_round_mm"].is_number())
            ? op["root_round_mm"].get<double>()
            : 0.0;
    const std::string direction = op.value("direction", std::string("positive"));

    // Extract 2D trajectory segments and sketch plane spec
    std::vector<std::array<double, 4>> segs;
    J plane_spec = op.contains("plane") && !op["plane"].is_null() ? op["plane"] : J("XY");
    double offset_mm = op.value("offset_mm", op.value("offset", 0.0));

    auto push_seg = [&](double x1, double y1, double x2, double y2) {
        if (std::hypot(x2 - x1, y2 - y1) > 1e-4)
            segs.push_back({x1, y1, x2, y2});
    };
    auto parse_entities = [&](const J &ents) {
        if (!ents.is_array())
            return;
        for (const auto &e : ents) {
            if (!e.is_object() || e.value("construction", false))
                continue;
            const std::string et = e.value("type", std::string());
            if (et == "line" && e.contains("start") && e.contains("end") &&
                e["start"].is_array() && e["end"].is_array() && e["start"].size() >= 2 &&
                e["end"].size() >= 2) {
                push_seg(e["start"][0].get<double>(), e["start"][1].get<double>(),
                         e["end"][0].get<double>(), e["end"][1].get<double>());
            } else if (et == "polyline" && e.contains("points") && e["points"].is_array() &&
                       e["points"].size() >= 2) {
                const auto &pts = e["points"];
                for (size_t i = 0; i + 1 < pts.size(); ++i) {
                    push_seg(pts[i][0].get<double>(), pts[i][1].get<double>(),
                             pts[i + 1][0].get<double>(), pts[i + 1][1].get<double>());
                }
                if (e.value("closed", false) && pts.size() >= 3) {
                    push_seg(pts.back()[0].get<double>(), pts.back()[1].get<double>(),
                             pts.front()[0].get<double>(), pts.front()[1].get<double>());
                }
            }
        }
    };

    if (op.contains("lines") && op["lines"].is_array()) {
        for (const auto &ln : op["lines"]) {
            if (ln.is_array() && ln.size() >= 2 && ln[0].is_array() && ln[1].is_array()) {
                for (size_t i = 0; i + 1 < ln.size(); ++i)
                    push_seg(ln[i][0].get<double>(), ln[i][1].get<double>(),
                             ln[i + 1][0].get<double>(), ln[i + 1][1].get<double>());
            } else if (ln.is_object() && ln.contains("start") && ln.contains("end")) {
                push_seg(ln["start"][0].get<double>(), ln["start"][1].get<double>(),
                         ln["end"][0].get<double>(), ln["end"][1].get<double>());
            }
        }
    }
    if (segs.empty() && op.contains("entities"))
        parse_entities(op["entities"]);

    if (segs.empty() && op.contains("sketch") && !op["sketch"].is_null()) {
        int sk_fid = feature_id(op["sketch"]);
        const J *meta = nullptr;
        if (op["sketch"].is_string())
            meta = alias_entry(op["sketch"].get<std::string>());
        if (!meta) {
            for (auto it = aliases.begin(); it != aliases.end(); ++it) {
                if (it.value().is_object() && it.value().value("feature_id", -1) == sk_fid) {
                    meta = &it.value();
                    break;
                }
            }
        }
        if (meta) {
            if (meta->contains("surface_id") && (*meta)["surface_id"].is_number_integer() &&
                meta->contains("origin") && meta->contains("u_axis") && meta->contains("v_axis")) {
                plane_spec = J{{"reference", {{"kind", "surface"}, {"id", (*meta)["surface_id"]}}},
                               {"origin", (*meta)["origin"]},
                               {"u_axis", (*meta)["u_axis"]},
                               {"v_axis", (*meta)["v_axis"]}};
                offset_mm = 0.0;
            }
            if (meta->contains("geometry"))
                parse_entities((*meta)["geometry"]);
        }
        // Fallback: read native 2D line/polyline entities directly from sketch feature section
        if (segs.empty()) {
            ProFeature sk_feat = {};
            CK(ProFeatureInit((ProSolid)board, sk_fid, &sk_feat));
            ProSection saved = nullptr;
            if (ProFeatureSectionCopy(&sk_feat, 0, &saved) == PRO_TK_NO_ERROR && saved) {
                ProIntlist eids = nullptr;
                int ecount = 0;
                if (ProSectionEntityIdsGet(saved, &eids, &ecount) == PRO_TK_NO_ERROR && eids) {
                    for (int i = 0; i < ecount; ++i) {
                        ProBoolean is_c = PRO_B_FALSE, is_p = PRO_B_FALSE;
                        if (!ProSectionEntityIsConstruction(saved, eids[i], &is_c) && is_c)
                            continue;
                        if (!ProSectionEntityIsProjection(saved, eids[i], &is_p) && is_p)
                            continue;
                        Pro2dEntdef *def = nullptr;
                        if (ProSectionEntityGet(saved, eids[i], &def) != PRO_TK_NO_ERROR || !def)
                            continue;
                        if (def->type == PRO_2D_LINE) {
                            auto *l = (Pro2dLinedef *)def;
                            push_seg(l->end1[0], l->end1[1], l->end2[0], l->end2[1]);
                        } else if (def->type == PRO_2D_POLYLINE) {
                            auto *pl = (Pro2dPolylinedef *)def;
                            for (unsigned int k = 0; k + 1 < pl->n_points; ++k)
                                push_seg(pl->point_arr[k][0], pl->point_arr[k][1],
                                         pl->point_arr[k + 1][0], pl->point_arr[k + 1][1]);
                        }
                    }
                    ProArrayFree((ProArray *)&eids);
                }
                ProSectionFree(&saved);
            }
        }
    }

    if (segs.empty())
        throw std::runtime_error(
            "traj_rib requires open trajectory segments via 'lines', 'entities', or 'sketch'");

    const double hw = thickness_mm * 0.5;
    auto shared_endpoint = [&](size_t self_idx, double px, double py) -> bool {
        for (size_t j = 0; j < segs.size(); ++j) {
            if (j == self_idx)
                continue;
            if (std::hypot(segs[j][0] - px, segs[j][1] - py) < 1e-2 ||
                std::hypot(segs[j][2] - px, segs[j][3] - py) < 1e-2)
                return true;
        }
        return false;
    };

    std::vector<int> rib_feat_ids;
    std::set<int> rib_srf_ids;
    ProFeature first_rib_feat = {};
    V rib_plane_normal{0.0, 0.0, 1.0};
    bool has_plane_normal = false;

    for (size_t i = 0; i < segs.size(); ++i) {
        const double x1 = segs[i][0], y1 = segs[i][1], x2 = segs[i][2], y2 = segs[i][3];
        const double dx = x2 - x1, dy = y2 - y1;
        const double len = std::hypot(dx, dy);
        if (len <= 1e-4)
            continue;
        const double tx = dx / len, ty = dy / len;
        const double nx = -ty, ny = tx;
        const double ext_a = shared_endpoint(i, x1, y1) ? hw : 0.0;
        const double ext_b = shared_endpoint(i, x2, y2) ? hw : 0.0;
        const double ax = x1 - tx * ext_a, ay = y1 - ty * ext_a;
        const double bx = x2 + tx * ext_b, by = y2 + ty * ext_b;

        const std::string sk_lbl = label + "_rsk_" + std::to_string(i + 1);
        const std::string ex_lbl =
            (segs.size() == 1) ? label : (label + "_seg_" + std::to_string(i + 1));

        J poly_pts = J::array({J::array({ax - nx * hw, ay - ny * hw}),
                               J::array({bx - nx * hw, by - ny * hw}),
                               J::array({bx + nx * hw, by + ny * hw}),
                               J::array({ax + nx * hw, ay + ny * hw})});
        J sk_op = {{"op", "sketch"},
                   {"label", sk_lbl},
                   {"plane", plane_spec},
                   {"offset", offset_mm},
                   {"dimensioning", "coordinates"},
                   {"geometry_tolerance_mm", 0.01},
                   {"entities",
                    J::array({J{{"type", "polyline"},
                                {"name", "rib_strip"},
                                {"points", std::move(poly_pts)},
                                {"closed", true}}})},
                   {"constraints", J::array()},
                   {"dimensions", J::array()}};
        J sk_res = sketch(sk_op);
        if (!has_plane_normal && sk_res.contains("normal") && sk_res["normal"].is_array() &&
            sk_res["normal"].size() == 3) {
            rib_plane_normal = normalized({sk_res["normal"][0].get<double>(),
                                           sk_res["normal"][1].get<double>(),
                                           sk_res["normal"][2].get<double>()});
            has_plane_normal = true;
        }

        J ext_op = {{"op", "extrude"},
                    {"label", ex_lbl},
                    {"sketch", sk_lbl},
                    {"mode", "add"},
                    {"direction", direction},
                    {"depth_type", has_height ? "blind" : "to_next"}};
        if (has_height)
            ext_op["depth"] = height_mm;
        if (std::fabs(draft_deg) > 1e-6)
            ext_op["draft_angle"] = draft_deg;
        if (op.contains("body_id") && !op["body_id"].is_null())
            ext_op["body_id"] = op["body_id"];

        extrude_or_revolve(ext_op, false);
        int efid = feature_id(ex_lbl);
        rib_feat_ids.push_back(efid);
        ProFeature ef = {};
        CK(ProFeatureInit((ProSolid)board, efid, &ef));
        if (rib_feat_ids.size() == 1)
            first_rib_feat = ef;
        J srfs = J::array();
        ProFeatureGeomitemVisit(&ef, PRO_SURFACE, collect_geom_ids, nullptr, &srfs);
        for (const auto &sr : srfs) {
            if (sr.is_object() && sr.contains("id") && sr["id"].is_number_integer())
                rib_srf_ids.insert(sr["id"].get<int>());
        }
    }

    if (rib_feat_ids.empty())
        throw std::runtime_error("traj_rib produced no rib geometry");

    CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));

    // Identify rib root intersection edges and rib top edges for optional rounds
    std::set<int> root_edge_ids;
    std::set<int> top_edge_ids;
    if (root_round_mm > 1e-4 || top_round_mm > 1e-4) {
        auto surf_normal_dot_grow = [&](ProSurface srf, double &abs_dot) -> bool {
            ProGeomitemdata *gd = nullptr;
            if (ProSurfaceDataGet(srf, &gd) == PRO_TK_NO_ERROR && gd && gd->data.p_surface_data) {
                bool ok = false;
                if (gd->data.p_surface_data->type == PRO_SRF_PLANE) {
                    const auto &pl = gd->data.p_surface_data->srf_shape.plane;
                    V n = normalized({pl.e3[0], pl.e3[1], pl.e3[2]});
                    abs_dot = std::fabs(dot(n, rib_plane_normal));
                    ok = true;
                }
                ProGeomitemdataFree(&gd);
                return ok;
            }
            if (gd)
                ProGeomitemdataFree(&gd);
            return false;
        };

        struct EdgeCollectCtx {
            ProSurface cur_srf = nullptr;
            const std::set<int> *rib_srfs = nullptr;
            std::set<int> *seen = nullptr;
            std::set<int> *root_edges = nullptr;
            std::set<int> *top_edges = nullptr;
            V grow_n{0.0, 0.0, 1.0};
        };
        std::set<int> seen_edges;
        EdgeCollectCtx ectx{nullptr, &rib_srf_ids, &seen_edges, &root_edge_ids, &top_edge_ids,
                            rib_plane_normal};
        for (int sid : rib_srf_ids) {
            ProSurface srf = nullptr;
            if (ProSurfaceInit((ProSolid)board, sid, &srf) != PRO_TK_NO_ERROR || !srf)
                continue;
            ectx.cur_srf = srf;
            ProSurfaceContourVisit(
                srf,
                [](ProContour cntr, ProError st, ProAppData d) -> ProError {
                    if (st)
                        return PRO_TK_NO_ERROR;
                    auto *c0 = static_cast<EdgeCollectCtx *>(d);
                    ProContourEdgeVisit(
                        c0->cur_srf, cntr,
                        [](ProEdge edge, ProError est, ProAppData d2) -> ProError {
                            if (est || !edge)
                                return PRO_TK_NO_ERROR;
                            auto *c = static_cast<EdgeCollectCtx *>(d2);
                            int eid = -1;
                            if (ProEdgeIdGet(edge, &eid) != PRO_TK_NO_ERROR ||
                                !c->seen->insert(eid).second)
                                return PRO_TK_NO_ERROR;
                            ProEdge n1 = nullptr, n2 = nullptr;
                            ProSurface s1 = nullptr, s2 = nullptr;
                            if (ProEdgeNeighborsGet(edge, &n1, &n2, &s1, &s2) != PRO_TK_NO_ERROR ||
                                !s1 || !s2)
                                return PRO_TK_NO_ERROR;
                            int id1 = -1, id2 = -1;
                            ProSurfaceIdGet(s1, &id1);
                            ProSurfaceIdGet(s2, &id2);
                            const bool in1 = c->rib_srfs->count(id1) > 0;
                            const bool in2 = c->rib_srfs->count(id2) > 0;
                            if (in1 != in2) {
                                c->root_edges->insert(eid);
                            } else if (in1 && in2) {
                                auto is_cap_face = [&](ProSurface sf) -> int {
                                    ProGeomitemdata *gd = nullptr;
                                    int res = 0; // 1 = top/cap, -1 = side, 0 = unknown
                                    if (ProSurfaceDataGet(sf, &gd) == PRO_TK_NO_ERROR && gd &&
                                        gd->data.p_surface_data &&
                                        gd->data.p_surface_data->type == PRO_SRF_PLANE) {
                                        const auto &pl = gd->data.p_surface_data->srf_shape.plane;
                                        V n = normalized({pl.e3[0], pl.e3[1], pl.e3[2]});
                                        double ad = std::fabs(dot(n, c->grow_n));
                                        res = (ad > 0.94) ? 1 : (ad < 0.65 ? -1 : 0);
                                    }
                                    if (gd)
                                        ProGeomitemdataFree(&gd);
                                    return res;
                                };
                                int f1 = is_cap_face(s1);
                                int f2 = is_cap_face(s2);
                                if ((f1 == 1 && f2 == -1) || (f1 == -1 && f2 == 1))
                                    c->top_edges->insert(eid);
                            }
                            return PRO_TK_NO_ERROR;
                        },
                        nullptr, d);
                    return PRO_TK_NO_ERROR;
                },
                nullptr, &ectx);
        }
        (void)surf_normal_dot_grow;
    }

    int root_round_fid = -1;
    int top_round_fid = -1;
    auto apply_rib_round = [&](const std::string &rlabel, const std::set<int> &eids, double r_mm,
                               int &out_fid) {
        if (eids.empty() || !(r_mm > 1e-4))
            return;
        J refs = J::array();
        for (int eid : eids)
            refs.push_back(J{{"edge", {{"kind", "edge"}, {"id", eid}}}});
        J rnd_op = {{"op", "round"},
                    {"label", rlabel},
                    {"size", r_mm},
                    {"references", std::move(refs)},
                    {"on_reference_failure", "skip_failed"}};
        try {
            generic_round(rnd_op, false);
            out_fid = feature_id(rlabel);
        } catch (...) {
            out_fid = -1;
        }
    };

    if (root_round_mm > 1e-4)
        apply_rib_round(label + "_root_rnd", root_edge_ids, root_round_mm, root_round_fid);
    if (top_round_mm > 1e-4)
        apply_rib_round(label + "_top_rnd", top_edge_ids, top_round_mm, top_round_fid);

    J extra = {{"feature_id", first_rib_feat.id},
               {"feature_ids", rib_feat_ids},
               {"segment_count", (int)rib_feat_ids.size()},
               {"thickness_mm", thickness_mm},
               {"height_mm", has_height ? J(height_mm) : J(nullptr)},
               {"depth_type", has_height ? "blind" : "to_next"},
               {"draft_angle_deg", draft_deg},
               {"root_round_mm", root_round_mm},
               {"top_round_mm", top_round_mm},
               {"root_round_feature_id", root_round_fid > 0 ? J(root_round_fid) : J(nullptr)},
               {"top_round_feature_id", top_round_fid > 0 ? J(top_round_fid) : J(nullptr)}};
    stage_operation_result(extra);
    remember(op, first_rib_feat, extra);
}
