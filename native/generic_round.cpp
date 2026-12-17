// generic_round.cpp - DEV-004 P3: one domain of the generic job.
// The split of generic.cpp; shared symbols live in generic_internal.h.
#include "pch.h"
#include "generic_api.h"
#include "shell_selectors.h"
#include "generic_internal.h"
#include "round_preview.h"
#include <ProCrvcollection.h>
#include <ProDtmPnt.h>

static ProError count_tree_elements(ProElement tree, int target_id, int *count) {
    struct CountState {
        int id;
        int total;
    } state = {target_id, 0};
    ProError code = ProElemtreeElementVisit(
        tree, nullptr, nullptr,
        [](ProElement, ProElement elem, ProElempath, ProAppData data) -> ProError {
            auto *counter = (CountState *)data;
            ProElemId id = (ProElemId)0;
            if (!ProElementIdGet(elem, &id) && (int)id == counter->id)
                counter->total++;
            return PRO_TK_NO_ERROR;
        },
        &state);
    *count = state.total;
    return code;
}
J reference_application_block(int requested, const J &applied, const char *source, ProError code) {
    return {{"requested_set_count", requested},
            {"applied_set_count", applied},
            {"source", source},
            {"query_code", (int)code}};
}
// A zero count against a nonempty request is treated as unproven instead of
// claiming "applied 0": a silently failing visitor must read as unknown.
J round_reference_application(ProFeature &f, int requested) {
    ProElement tree = nullptr;
    ProError code = ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &tree);
    if (code)
        return reference_application_block(requested, nullptr, "unknown", code);
    int applied = 0;
    code = count_tree_elements(tree, PRO_E_RNDCH_SET, &applied);
    ProFeatureElemtreeFree(&f, tree);
    if (code || (applied == 0 && requested > 0))
        return reference_application_block(requested, nullptr, "unknown", code);
    return reference_application_block(requested, applied, "feature_tree", code);
}
// BUG-161: one complete circular hole can supply two 180-degree edges with
// different ids. Each id resolves on its own, so neither the selector match nor
// BUG-155's id/type check can see that both name one circle; the feature then
// fails with a bare regeneration status and no ProFeatureErrorlist detail.
static void reject_duplicate_round_circles(const J &op, bool chamfer) {
    round_preview::reject_duplicate_round_circles(op, chamfer);
}
void delete_feature_quiet(int feat_id) {
    if (feat_id <= 0)
        return;
    log("BUG220_TRACE delete start id=%d\n", feat_id);
    int *list = nullptr;
    ProFeatureDeleteOptions *options = nullptr;
    if (ProArrayAlloc(1, sizeof(int), 1, (ProArray *)&list) == PRO_TK_NO_ERROR) {
        list[0] = feat_id;
        if (ProArrayAlloc(1, sizeof(ProFeatureDeleteOptions), 1, (ProArray *)&options) ==
            PRO_TK_NO_ERROR) {
            options[0] = PRO_FEAT_DELETE_NO_OPTS;
            ProError deleted =
                ProFeatureWithoptionsDelete((ProSolid)board, list, options, PRO_REGEN_NO_FLAGS);
            log("BUG220_TRACE delete code=%d id=%d\n", (int)deleted, feat_id);
            ProArrayFree((ProArray *)&options);
        }
        ProArrayFree((ProArray *)&list);
    }
    ProError regenerated = ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS);
    log("BUG220_TRACE regen code=%d\n", (int)regenerated);
}

bool feature_is_healthy_active(ProFeature *f) {
    if (!f || f->id <= 0)
        return false;
    ProFeatStatus st = PRO_FEAT_INVALID;
    ProBoolean inc = PRO_B_FALSE;
    if (ProFeatureStatusGet(f, &st) != PRO_TK_NO_ERROR || st != PRO_FEAT_ACTIVE)
        return false;
    if (ProFeatureIsIncomplete(f, &inc) != PRO_TK_NO_ERROR || inc == PRO_B_TRUE)
        return false;
    return true;
}

// FEAT-079 / BUG-231: when a multi-reference round/chamfer fails, isolate which
// individual reference(s) cannot regenerate while emitting substage heartbeats
// and reusing pre-resolved concrete ids (no repeated full-model inspections).
template <typename TreeBuilder>
static J probe_round_references(const J &refs, const J &orig_refs, TreeBuilder &&build_tree) {
    const size_t total = refs.size();
    const size_t limit = std::min<size_t>(total, 20);
    J failed_indices = J::array();
    int first_failed = -1;
    ProModelitem mi = {};
    if (ProMdlToModelitem(board, &mi) != PRO_TK_NO_ERROR)
        return {{"probed_count", 0},
                {"total_references", (int)total},
                {"failed_indices", failed_indices}};
    for (size_t i = 0; i < limit; ++i) {
        generic_substage("round_probe_" + std::to_string(i + 1) + "_of_" + std::to_string(limit));
        bool ok = false;
        ProElement probe_root = nullptr;
        ProFeature probe_feat = {};
        try {
            probe_root = build_tree("probe_rnd_" + std::to_string(i), J::array({refs[i]}));
            ProSelection sel = nullptr;
            ProFeatureCreateOptions *opts = nullptr;
            if (ProSelectionAlloc(nullptr, &mi, &sel) == PRO_TK_NO_ERROR &&
                ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, (ProArray *)&opts) ==
                    PRO_TK_NO_ERROR) {
                opts[0] = PRO_FEAT_CR_NO_OPTS;
                ProErrorlist es = {};
                ProError err = ProFeatureWithoptionsCreate(sel, probe_root, opts,
                                                           PRO_REGEN_NO_FLAGS, &probe_feat, &es);
                if (err == PRO_TK_NO_ERROR && probe_feat.id > 0) {
                    ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS);
                    ok = feature_is_healthy_active(&probe_feat);
                }
                ProArrayFree((ProArray *)&opts);
            }
            if (sel)
                ProSelectionFree(&sel);
        } catch (...) {
            ok = false;
        }
        if (probe_root)
            ProElementFree(&probe_root);
        if (probe_feat.id > 0)
            delete_feature_quiet(probe_feat.id);
        if (!ok) {
            failed_indices.push_back((int)i);
            if (first_failed < 0)
                first_failed = (int)i;
        }
    }
    J report = {{"probed_count", (int)limit},
                {"total_references", (int)total},
                {"truncated", total > limit},
                {"failed_indices", failed_indices}};
    if (first_failed >= 0) {
        report["failed_reference_index"] = first_failed;
        report["failed_reference"] = orig_refs[(size_t)first_failed];
    }
    return report;
}

static const char *round_surface_type_name(ProSrftype t) {
    switch (t) {
    case PRO_SRF_PLANE:
        return "plane";
    case PRO_SRF_CYL:
        return "cylinder";
    case PRO_SRF_CONE:
        return "cone";
    case PRO_SRF_TORUS:
        return "torus";
    case PRO_SRF_B_SPL:
        return "b_spline";
    case PRO_SRF_SPL:
        return "spline";
    case PRO_SRF_FIL:
        return "fillet";
    case PRO_SRF_RUL:
        return "ruled";
    case PRO_SRF_REV:
        return "revolved";
    case PRO_SRF_TABCYL:
        return "tabulated_cylinder";
    default:
        return "non_analytic";
    }
}

static const char *round_feat_status_name(ProFeatStatus st) {
    switch (st) {
    case PRO_FEAT_ACTIVE:
        return "active";
    case PRO_FEAT_SUPPRESSED:
        return "suppressed";
    case PRO_FEAT_UNREGENERATED:
        return "unregenerated";
    case PRO_FEAT_INVALID:
        return "invalid";
    default:
        return "other";
    }
}

static bool eval_surface_normal_at_point(ProSurface srf, const double pt[3], double out_n[3]) {
    ProUvParam uv = {0.0, 0.0};
    if (ProSurfaceParamEval((ProSolid)board, srf, const_cast<double *>(pt), uv) != PRO_TK_NO_ERROR)
        return false;
    ProVector xyz = {}, d1[2] = {}, d2[3] = {}, n = {};
    if (ProSurfaceXyzdataEval(srf, uv, xyz, d1, d2, n) != PRO_TK_NO_ERROR)
        return false;
    const double len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    if (len <= 1e-12)
        return false;
    out_n[0] = n[0] / len;
    out_n[1] = n[1] / len;
    out_n[2] = n[2] / len;
    return true;
}

// BUG-180: collect geometric diagnostics for referenced round/chamfer edges so
// single-edge and multi-edge failures expose adjacent surface types, dihedral
// angle, and vertex sliver/tangent neighbors instead of a bare regen status.
J diagnose_round_edges(const J &refs, double mm_scale) {
    struct EdgeSample {
        int id = -1;
        double len_mm = 0.0;
        double p0[3] = {};
        double p1[3] = {};
        double t0[3] = {};
        double t1[3] = {};
        bool has_ends = false;
    };
    std::vector<EdgeSample> all_edges;
    std::set<int> seen_edge_ids;
    struct CollectCtx {
        double scale;
        std::vector<EdgeSample> *edges;
        std::set<int> *seen;
        ProSurface current_srf = nullptr;
    } collect_ctx = {mm_scale, &all_edges, &seen_edge_ids, nullptr};
    ProSolidSurfaceVisit((ProSolid)board,
                         [](ProSurface srf, ProError, ProAppData data) -> ProError {
                             auto *ctx = (CollectCtx *)data;
                             ctx->current_srf = srf;
                             ProSurfaceContourVisit(
                                 srf,
                                 [](ProContour cntr, ProError, ProAppData d2) -> ProError {
                                     auto *ctx2 = (CollectCtx *)d2;
                                     ProContourEdgeVisit(
                                         ctx2->current_srf, cntr,
                                         [](ProEdge edge, ProError, ProAppData d3) -> ProError {
                                             auto *ctx = (CollectCtx *)d3;
                                             int eid = -1;
                                             if (ProEdgeIdGet(edge, &eid) != PRO_TK_NO_ERROR ||
                                                 !ctx->seen->insert(eid).second)
                                                 return PRO_TK_NO_ERROR;
                                             EdgeSample s;
                                             s.id = eid;
                                             double len = 0.0;
                                             if (ProEdgeLengthEval(edge, &len) == PRO_TK_NO_ERROR)
                                                 s.len_mm = len * ctx->scale;
                                             ProVector d1 = {}, d2v = {}, dir = {};
                                             if (ProEdgeXyzdataEval(edge, 0.0, s.p0, d1, d2v,
                                                                    s.t0) == PRO_TK_NO_ERROR &&
                                                 ProEdgeXyzdataEval(edge, 1.0, s.p1, d1, d2v,
                                                                    s.t1) == PRO_TK_NO_ERROR)
                                                 s.has_ends = true;
                                             ctx->edges->push_back(s);
                                             return PRO_TK_NO_ERROR;
                                         },
                                         nullptr, d2);
                                     return PRO_TK_NO_ERROR;
                                 },
                                 nullptr, data);
                             return PRO_TK_NO_ERROR;
                         },
                         nullptr, &collect_ctx);

    const double pi = 3.14159265358979323846;
    const double vtx_tol_native = mm_scale > 0.0 ? 0.05 / mm_scale : 0.05;
    auto vertex_info = [&](int self_id, const double pt[3], const double self_tan[3]) -> J {
        int adj_count = 0;
        double min_len = -1.0;
        J tangent_ids = J::array();
        const double st_len = std::sqrt(self_tan[0] * self_tan[0] + self_tan[1] * self_tan[1] +
                                        self_tan[2] * self_tan[2]);
        for (const auto &e : all_edges) {
            if (e.id == self_id || !e.has_ends)
                continue;
            const double d0 = std::sqrt((e.p0[0] - pt[0]) * (e.p0[0] - pt[0]) +
                                        (e.p0[1] - pt[1]) * (e.p0[1] - pt[1]) +
                                        (e.p0[2] - pt[2]) * (e.p0[2] - pt[2]));
            const double d1 = std::sqrt((e.p1[0] - pt[0]) * (e.p1[0] - pt[0]) +
                                        (e.p1[1] - pt[1]) * (e.p1[1] - pt[1]) +
                                        (e.p1[2] - pt[2]) * (e.p1[2] - pt[2]));
            if (d0 > vtx_tol_native && d1 > vtx_tol_native)
                continue;
            adj_count++;
            if (min_len < 0.0 || e.len_mm < min_len)
                min_len = e.len_mm;
            const double *other_tan = (d0 <= d1) ? e.t0 : e.t1;
            const double ot_len =
                std::sqrt(other_tan[0] * other_tan[0] + other_tan[1] * other_tan[1] +
                          other_tan[2] * other_tan[2]);
            if (st_len > 1e-12 && ot_len > 1e-12) {
                double cos_a = std::fabs((self_tan[0] * other_tan[0] + self_tan[1] * other_tan[1] +
                                          self_tan[2] * other_tan[2]) /
                                         (st_len * ot_len));
                cos_a = std::min(1.0, std::max(0.0, cos_a));
                if (std::acos(cos_a) * 180.0 / pi <= 1.0 && tangent_ids.size() < 8)
                    tangent_ids.push_back(e.id);
            }
        }
        return {{"adjacent_edge_count", adj_count},
                {"min_adjacent_edge_mm", min_len >= 0.0 ? J(min_len) : J(nullptr)},
                {"tangent_adjacent_edge_ids", tangent_ids}};
    };

    J diagnostics = J::array();
    const size_t limit = std::min<size_t>(refs.size(), 10);
    for (size_t i = 0; i < limit; ++i) {
        if (!refs[i].is_object() || !refs[i].contains("edge"))
            continue;
        try {
            ProSelection sel = resolve(refs[i].at("edge"));
            ProModelitem mi = {};
            ProError ic = ProSelectionModelitemGet(sel, &mi);
            ProSelectionFree(&sel);
            if (ic != PRO_TK_NO_ERROR || mi.type != PRO_EDGE)
                continue;
            ProEdge edge = nullptr;
            if (ProEdgeInit((ProSolid)board, mi.id, &edge) != PRO_TK_NO_ERROR)
                continue;
            J entry = {{"reference_index", (int)i}, {"edge_id", mi.id}};
            double len = 0.0;
            if (ProEdgeLengthEval(edge, &len) == PRO_TK_NO_ERROR)
                entry["length_mm"] = len * mm_scale;
            ProVector p0 = {}, p1 = {}, pm = {}, d1 = {}, d2 = {}, t0 = {}, t1 = {}, tm = {};
            const bool has_mid = ProEdgeXyzdataEval(edge, 0.5, pm, d1, d2, tm) == PRO_TK_NO_ERROR;
            if (ProEdgeXyzdataEval(edge, 0.0, p0, d1, d2, t0) == PRO_TK_NO_ERROR)
                entry["start_vertex"] = vertex_info(mi.id, p0, t0);
            if (ProEdgeXyzdataEval(edge, 1.0, p1, d1, d2, t1) == PRO_TK_NO_ERROR)
                entry["end_vertex"] = vertex_info(mi.id, p1, t1);
            ProEdge n1 = nullptr, n2 = nullptr;
            ProSurface s1 = nullptr, s2 = nullptr;
            if (ProEdgeNeighborsGet(edge, &n1, &n2, &s1, &s2) == PRO_TK_NO_ERROR) {
                J adj_surfs = J::array();
                double normals[2][3] = {};
                int normal_count = 0;
                ProSurface pair_s[2] = {s1, s2};
                for (int k = 0; k < 2; ++k) {
                    if (!pair_s[k])
                        continue;
                    int sid = -1;
                    ProSurfaceIdGet(pair_s[k], &sid);
                    ProSrftype stype = PRO_SRF_NONE;
                    ProSurfaceTypeGet(pair_s[k], &stype);
                    J srec = {{"id", sid},
                              {"type", (int)stype},
                              {"type_name", round_surface_type_name(stype)}};
                    double area = 0.0;
                    if (ProSurfaceAreaEval(pair_s[k], &area) == PRO_TK_NO_ERROR && area >= 0.0) {
                        const double area_mm2 = area * mm_scale * mm_scale;
                        srec["area_mm2"] = area_mm2;
                        if (len > 0.0 && mm_scale > 0.0) {
                            const double edge_len_mm = len * mm_scale;
                            if (edge_len_mm > 1e-6)
                                srec["approx_width_mm"] = area_mm2 / edge_len_mm;
                        }
                    }
                    if (has_mid &&
                        eval_surface_normal_at_point(pair_s[k], pm, normals[normal_count])) {
                        srec["normal_at_midpoint"] =
                            J::array({normals[normal_count][0], normals[normal_count][1],
                                      normals[normal_count][2]});
                        normal_count++;
                    }
                    adj_surfs.push_back(std::move(srec));
                }
                entry["adjacent_surfaces"] = std::move(adj_surfs);
                if (normal_count == 2) {
                    double dot_n = normals[0][0] * normals[1][0] + normals[0][1] * normals[1][1] +
                                   normals[0][2] * normals[1][2];
                    dot_n = std::max(-1.0, std::min(1.0, dot_n));
                    entry["dihedral_angle_deg"] = std::acos(std::fabs(dot_n)) * 180.0 / pi;
                }
            }
            diagnostics.push_back(std::move(entry));
        } catch (...) {
        }
    }
    return diagnostics;
}

// BUG-268: a constant-radius round whose requested size consumes the whole
// local width (two selected edges about 2*size apart) is geometrically a full
// round, not a fillet. Detect that pair so the failure names the real cause
// instead of bouncing between reference_mode suggestions.
struct DegenerateRoundPair {
    int a = -1;
    int b = -1;
    double distance_mm = 0.0;
};

static bool edge_ref_id(const J &ref, int &id) {
    if (!ref.is_object() || !ref.contains("edge"))
        return false;
    const J &edge = ref.at("edge");
    if (!edge.is_object() || !edge.contains("id") || !edge["id"].is_number_integer())
        return false;
    id = edge["id"].get<int>();
    return id >= 0;
}

static bool sample_edge_points(int edge_id, double mm_scale,
                               std::vector<std::array<double, 3>> &out) {
    ProEdge edge = nullptr;
    if (ProEdgeInit((ProSolid)board, edge_id, &edge) != PRO_TK_NO_ERROR || !edge)
        return false;
    for (int step = 0; step <= 8; ++step) {
        ProVector p = {}, d1 = {}, d2 = {}, dir = {};
        if (ProEdgeXyzdataEval(edge, step / 8.0, p, d1, d2, dir) != PRO_TK_NO_ERROR)
            return false;
        out.push_back({p[0] * mm_scale, p[1] * mm_scale, p[2] * mm_scale});
    }
    return true;
}

static bool find_degenerate_full_round_pair(const J &refs, double size_mm, double mm_scale,
                                            DegenerateRoundPair &pair) {
    if (!(size_mm > 0.0))
        return false;
    std::vector<int> ids;
    for (const auto &ref : refs) {
        int id = -1;
        if (edge_ref_id(ref, id))
            ids.push_back(id);
    }
    if (ids.size() < 2)
        return false;
    std::vector<std::vector<std::array<double, 3>>> samples(ids.size());
    for (size_t i = 0; i < ids.size(); ++i)
        sample_edge_points(ids[i], mm_scale, samples[i]);
    // Constant-radius edges are parallel curves; a pair whose minimum sampled
    // separation is 2*size within a construction tolerance is the full-round
    // condition. Keep the smallest relative miss so the receipt names one pair.
    const double target = 2.0 * size_mm;
    const double tol = std::max(0.05, 0.02 * target);
    bool found = false;
    double best_miss = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < ids.size(); ++i) {
        if (samples[i].empty())
            continue;
        for (size_t j = i + 1; j < ids.size(); ++j) {
            if (samples[j].empty())
                continue;
            double min_distance = std::numeric_limits<double>::infinity();
            for (const auto &pa : samples[i]) {
                for (const auto &pb : samples[j]) {
                    const double dx = pa[0] - pb[0], dy = pa[1] - pb[1], dz = pa[2] - pb[2];
                    min_distance = std::min(min_distance, std::sqrt(dx * dx + dy * dy + dz * dz));
                }
            }
            if (!std::isfinite(min_distance) || min_distance <= 1e-6)
                continue;
            const double miss = std::fabs(min_distance - target);
            if (miss <= tol && miss < best_miss) {
                best_miss = miss;
                pair = {ids[i], ids[j], min_distance};
                found = true;
            }
        }
    }
    return found;
}

static std::string degenerate_full_round_guidance(double size_mm, const DegenerateRoundPair &pair) {
    char buf[640];
    std::snprintf(
        buf, sizeof(buf),
        "edges %d and %d are %.4g mm apart, which is 2*requested size (%.4g mm): the radius "
        "consumes the full local width, so this is a degenerate full round, not a smaller "
        "fillet. Re-submit with surface_type='full_round' and "
        "references=[{\"edges\":[{\"kind\":\"edge\",\"id\":%d},{\"kind\":\"edge\",\"id\":%d}]}], "
        "or choose a radius below half the edge separation",
        pair.a, pair.b, pair.distance_mm, size_mm, pair.a, pair.b);
    return buf;
}

// BUG-179: measure actual created surface count, total area, and chamfered edge
// length directly from the created feature's owned surfaces.
static J collect_created_surface_metrics(ProFeature &f, double mm_scale, bool is_chamfer) {
    J out = J::object();
    if (f.id <= 0 || mm_scale <= 0.0)
        return out;
    J srf_ids = J::array();
    if (ProFeatureGeomitemVisit(&f, PRO_SURFACE, collect_geom_ids, nullptr, &srf_ids) !=
        PRO_TK_NO_ERROR)
        return out;
    int count = 0;
    double total_area_mm2 = 0.0;
    double total_chamfer_len_mm = 0.0;
    for (const auto &id_val : srf_ids) {
        int sid = -1;
        if (id_val.is_number_integer())
            sid = id_val.get<int>();
        else if (id_val.is_object() && id_val.contains("id") && id_val["id"].is_number_integer())
            sid = id_val["id"].get<int>();
        else
            continue;
        ProSurface srf = nullptr;
        if (ProSurfaceInit((ProSolid)board, sid, &srf) != PRO_TK_NO_ERROR)
            continue;
        count++;
        double area = 0.0;
        if (ProSurfaceAreaEval(srf, &area) == PRO_TK_NO_ERROR && area >= 0.0)
            total_area_mm2 += area * mm_scale * mm_scale;
        if (is_chamfer) {
            struct MaxEdgeCtx {
                ProSurface srf = nullptr;
                double max_len = 0.0;
            } mctx = {srf, 0.0};
            ProSurfaceContourVisit(
                srf,
                [](ProContour cntr, ProError, ProAppData d) -> ProError {
                    auto *c0 = (MaxEdgeCtx *)d;
                    ProContourEdgeVisit(
                        c0->srf, cntr,
                        [](ProEdge edge, ProError, ProAppData d2) -> ProError {
                            auto *c = (MaxEdgeCtx *)d2;
                            double len = 0.0;
                            if (ProEdgeLengthEval(edge, &len) == PRO_TK_NO_ERROR &&
                                len > c->max_len)
                                c->max_len = len;
                            return PRO_TK_NO_ERROR;
                        },
                        nullptr, d);
                    return PRO_TK_NO_ERROR;
                },
                nullptr, &mctx);
            total_chamfer_len_mm += mctx.max_len * mm_scale;
        }
    }
    out["created_surface_count"] = count;
    out["created_surface_area_mm2"] = total_area_mm2;
    if (is_chamfer)
        out["chamfered_edge_length_mm"] = total_chamfer_len_mm;
    return out;
}

// FEAT-081: geometry-level G2 curvature verification across shared boundary
// edges between newly created G2 round surfaces and adjacent support surfaces.
static bool eval_normal_curvature_along_dir(ProSurface srf, const double pt[3],
                                            const double tangent_edge[3], double mm_scale,
                                            const double *ref_normal, double *out_normal,
                                            double *out_kappa_inv_mm) {
    ProUvParam uv = {0.0, 0.0};
    if (ProSurfaceParamEval((ProSolid)board, srf, const_cast<double *>(pt), uv) != PRO_TK_NO_ERROR)
        return false;
    ProVector xyz = {}, d1[2] = {}, d2[3] = {}, n = {};
    if (ProSurfaceXyzdataEval(srf, uv, xyz, d1, d2, n) != PRO_TK_NO_ERROR)
        return false;
    const double nlen = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    if (nlen <= 1e-12)
        return false;
    double un[3] = {n[0] / nlen, n[1] / nlen, n[2] / nlen};
    if (ref_normal) {
        double dn = un[0] * ref_normal[0] + un[1] * ref_normal[1] + un[2] * ref_normal[2];
        if (dn < 0.0) {
            un[0] = -un[0];
            un[1] = -un[1];
            un[2] = -un[2];
        }
    }
    out_normal[0] = un[0];
    out_normal[1] = un[1];
    out_normal[2] = un[2];

    // Cross-boundary tangent direction d = normalize(un x tangent_edge).
    double cross[3] = {un[1] * tangent_edge[2] - un[2] * tangent_edge[1],
                       un[2] * tangent_edge[0] - un[0] * tangent_edge[2],
                       un[0] * tangent_edge[1] - un[1] * tangent_edge[0]};
    const double clen = std::sqrt(cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]);
    if (clen <= 1e-12)
        return false;
    cross[0] /= clen;
    cross[1] /= clen;
    cross[2] /= clen;

    const auto dot3 = [](const double a[3], const double b[3]) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    };
    const double E = dot3(d1[0], d1[0]);
    const double F = dot3(d1[0], d1[1]);
    const double G = dot3(d1[1], d1[1]);
    const double det = E * G - F * F;
    if (std::fabs(det) <= 1e-18)
        return false;
    const double rhs_u = dot3(cross, d1[0]);
    const double rhs_v = dot3(cross, d1[1]);
    const double a = (G * rhs_u - F * rhs_v) / det;
    const double b = (E * rhs_v - F * rhs_u) / det;
    const double first_form = E * a * a + 2.0 * F * a * b + G * b * b;
    if (first_form <= 1e-18)
        return false;
    // ProSurfaceXyzdataEval deriv2[3]: [0]=r_uu, [1]=r_vv, [2]=r_uv
    const double L = dot3(d2[0], un);
    const double N = dot3(d2[1], un);
    const double M = dot3(d2[2], un);
    const double second_form = L * a * a + 2.0 * M * a * b + N * b * b;
    const double kappa_native = second_form / first_form;
    *out_kappa_inv_mm = kappa_native / mm_scale;
    return std::isfinite(*out_kappa_inv_mm);
}

static J measure_g2_round_verification(ProFeature &f, double mm_scale) {
    J out = {{"requested_curvature_continuous", true},
             {"native_conic_type", nullptr},
             {"native_conic_value", nullptr},
             {"sampled_edges", 0},
             {"sampled_points", 0},
             {"max_tangent_angle_deg", nullptr},
             {"max_curvature_gap_inv_mm", nullptr},
             {"tolerance_inv_mm", 0.002},
             {"verdict", "unsupported"},
             {"reason", nullptr}};
    // Read back native conic type & value from feature tree.
    ProElement tree = nullptr;
    if (ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &tree) ==
        PRO_TK_NO_ERROR) {
        struct ConicRead {
            bool has_type = false;
            int type_val = 0;
            bool has_val = false;
            double conic_val = 0.0;
        } cread;
        ProElemtreeElementVisit(
            tree, nullptr, nullptr,
            [](ProElement, ProElement elem, ProElempath, ProAppData data) -> ProError {
                auto *c = (ConicRead *)data;
                ProElemId id = (ProElemId)0;
                if (ProElementIdGet(elem, &id) != PRO_TK_NO_ERROR)
                    return PRO_TK_NO_ERROR;
                if ((int)id == PRO_E_RNDCH_CONIC_TYPE && !c->has_type) {
                    if (ProElementIntegerGet(elem, nullptr, &c->type_val) == PRO_TK_NO_ERROR)
                        c->has_type = true;
                } else if ((int)id == PRO_E_RNDCH_CONIC_VALUE && !c->has_val) {
                    if (ProElementDoubleGet(elem, nullptr, &c->conic_val) == PRO_TK_NO_ERROR)
                        c->has_val = true;
                }
                return PRO_TK_NO_ERROR;
            },
            &cread);
        ProFeatureElemtreeFree(&f, tree);
        if (cread.has_type)
            out["native_conic_type"] = cread.type_val;
        if (cread.has_val)
            out["native_conic_value"] = cread.conic_val;
    }

    if (mm_scale <= 0.0) {
        out["reason"] = "unknown_length_unit_scale";
        return out;
    }
    J srf_ids_json = J::array();
    if (ProFeatureGeomitemVisit(&f, PRO_SURFACE, collect_geom_ids, nullptr, &srf_ids_json) !=
            PRO_TK_NO_ERROR ||
        srf_ids_json.empty()) {
        out["reason"] = "no_round_surfaces_found";
        return out;
    }
    std::set<int> round_srf_ids;
    for (const auto &v : srf_ids_json) {
        if (v.is_number_integer())
            round_srf_ids.insert(v.get<int>());
        else if (v.is_object() && v.contains("id") && v["id"].is_number_integer())
            round_srf_ids.insert(v["id"].get<int>());
    }

    const double pi = 3.14159265358979323846;
    struct G2Ctx {
        const std::set<int> *round_ids;
        double mm_scale;
        double pi;
        std::set<int> seen_edges;
        int sampled_edges = 0;
        int sampled_points = 0;
        double max_tan_deg = 0.0;
        double max_curv_gap = 0.0;
        ProSurface current_srf = nullptr;
    } g2ctx = {&round_srf_ids, mm_scale, pi, {}, 0, 0, 0.0, 0.0, nullptr};

    for (int sid : round_srf_ids) {
        ProSurface rsrf = nullptr;
        if (ProSurfaceInit((ProSolid)board, sid, &rsrf) != PRO_TK_NO_ERROR)
            continue;
        g2ctx.current_srf = rsrf;
        ProSurfaceContourVisit(
            rsrf,
            [](ProContour cntr, ProError, ProAppData d) -> ProError {
                auto *c0 = (G2Ctx *)d;
                ProContourEdgeVisit(
                    c0->current_srf, cntr,
                    [](ProEdge edge, ProError, ProAppData d2) -> ProError {
                        auto *c = (G2Ctx *)d2;
                        int eid = -1;
                        if (ProEdgeIdGet(edge, &eid) != PRO_TK_NO_ERROR ||
                            !c->seen_edges.insert(eid).second)
                            return PRO_TK_NO_ERROR;
                        ProEdge n1 = nullptr, n2 = nullptr;
                        ProSurface s1 = nullptr, s2 = nullptr;
                        if (ProEdgeNeighborsGet(edge, &n1, &n2, &s1, &s2) != PRO_TK_NO_ERROR ||
                            !s1 || !s2)
                            return PRO_TK_NO_ERROR;
                        int id1 = -1, id2 = -1;
                        ProSurfaceIdGet(s1, &id1);
                        ProSurfaceIdGet(s2, &id2);
                        const bool in1 = c->round_ids->count(id1) > 0;
                        const bool in2 = c->round_ids->count(id2) > 0;
                        if (in1 == in2)
                            return PRO_TK_NO_ERROR;
                        ProSurface rnd_s = in1 ? s1 : s2;
                        ProSurface adj_s = in1 ? s2 : s1;
                        int pts_on_edge = 0;
                        const double ts[3] = {0.25, 0.5, 0.75};
                        for (double t : ts) {
                            ProVector pt = {}, d1 = {}, d2v = {}, dir = {};
                            if (ProEdgeXyzdataEval(edge, t, pt, d1, d2v, dir) != PRO_TK_NO_ERROR)
                                continue;
                            double n_rnd[3] = {}, n_adj[3] = {};
                            double k_rnd = 0.0, k_adj = 0.0;
                            if (!eval_normal_curvature_along_dir(rnd_s, pt, dir, c->mm_scale,
                                                                 nullptr, n_rnd, &k_rnd))
                                continue;
                            if (!eval_normal_curvature_along_dir(adj_s, pt, dir, c->mm_scale, n_rnd,
                                                                 n_adj, &k_adj))
                                continue;
                            double cos_a = std::max(-1.0, std::min(1.0, n_rnd[0] * n_adj[0] +
                                                                            n_rnd[1] * n_adj[1] +
                                                                            n_rnd[2] * n_adj[2]));
                            double angle_deg = std::acos(cos_a) * 180.0 / c->pi;
                            // Skip sharp end-cap boundary edges (> 5 deg); only measure
                            // tangent seam edges where the G2 round blends into support faces.
                            if (angle_deg > 5.0)
                                continue;
                            double gap = std::fabs(k_rnd - k_adj);
                            if (angle_deg > c->max_tan_deg)
                                c->max_tan_deg = angle_deg;
                            if (gap > c->max_curv_gap)
                                c->max_curv_gap = gap;
                            pts_on_edge++;
                            c->sampled_points++;
                        }
                        if (pts_on_edge > 0)
                            c->sampled_edges++;
                        return PRO_TK_NO_ERROR;
                    },
                    nullptr, d);
                return PRO_TK_NO_ERROR;
            },
            nullptr, &g2ctx);
    }

    out["sampled_edges"] = g2ctx.sampled_edges;
    out["sampled_points"] = g2ctx.sampled_points;
    if (g2ctx.sampled_points == 0) {
        out["verdict"] = "unsupported";
        out["reason"] = "no_tangent_seam_samples_evaluated";
        return out;
    }
    out["max_tangent_angle_deg"] = g2ctx.max_tan_deg;
    out["max_curvature_gap_inv_mm"] = g2ctx.max_curv_gap;
    const double tol = 0.002;
    if (g2ctx.max_curv_gap <= tol && g2ctx.max_tan_deg <= 0.5) {
        out["verdict"] = "pass";
        out["reason"] = "seam_curvature_gap_within_tolerance";
    } else {
        out["verdict"] = "fail";
        out["reason"] = "seam_curvature_gap_exceeds_tolerance";
    }
    return out;
}

J generic_round(const J &op, bool chamfer) {
    // BUG-231: pre-resolve all geometry_selector references ONCE against a
    // single cached inspection(false) snapshot so an N-reference round does not
    // run 6*N full-model inspections across duplicate-circle check, tree build,
    // edge diagnostics, and failure probing.
    auto ref_uses_selector = [](const J &r) {
        return r.is_object() &&
               (r.value("kind", "") == "geometry_selector" || r.value("kind", "") == "edge_filter");
    };
    bool has_selector = false;
    for (const auto &refs : op.at("references")) {
        if (refs.contains("edge") && ref_uses_selector(refs.at("edge")))
            has_selector = true;
        if (refs.contains("edges") && refs.at("edges").is_array()) {
            // BUG-267: edge-pair full round carries two unwrapped edge refs.
            for (const auto &er : refs.at("edges"))
                if (ref_uses_selector(er))
                    has_selector = true;
        }
        if (refs.contains("surfaces") && refs.at("surfaces").is_array()) {
            for (const auto &sr : refs.at("surfaces"))
                if (ref_uses_selector(sr))
                    has_selector = true;
        }
    }
    J resolved_refs = J::array();
    J edge_filter_receipts = J::array();
    {
        ScopedSelectorInspectionCache sel_cache;
        if (has_selector)
            sel_cache.prime();
        const MillimeterScale filter_scale =
            length_scale_to_mm((ProMdl)board, inspect_length_units(board));
        const double filter_mm_scale = filter_scale.known ? filter_scale.scale : 1.0;
        auto resolve_to_concrete = [](const J &r, const char *fallback_kind) -> J {
            if (!r.is_object() || r.value("kind", "") != "geometry_selector")
                return r;
            ProSelection s = resolve(r);
            ProModelitem mi = {};
            ProError code = ProSelectionModelitemGet(s, &mi);
            ProSelectionFree(&s);
            if (code == PRO_TK_NO_ERROR) {
                if (mi.type == PRO_EDGE)
                    return {{"kind", "edge"}, {"id", mi.id}};
                if (mi.type == PRO_SURFACE)
                    return {{"kind", "surface"}, {"id", mi.id}};
            }
            return {{"kind", fallback_kind}, {"id", mi.id}};
        };
        for (const auto &refs : op.at("references")) {
            if (refs.contains("edge") && refs.at("edge").is_object() &&
                refs.at("edge").value("kind", "") == "edge_filter") {
                const J &state = sel_cache.owned;
                J filter_diag;
                // BUG-263: stage the matched-edge diagnostics even when the filter
                // refuses (zero matches or a count mismatch), so the receipt the
                // caller receives carries the per-edge evidence instead of losing it.
                std::vector<int> matched_ids;
                try {
                    matched_ids = expand_edge_filter_ids(refs.at("edge"), state, filter_mm_scale,
                                                         filter_diag);
                } catch (const std::exception &) {
                    if (filter_diag.is_object())
                        edge_filter_receipts.push_back(filter_diag);
                    stage_operation_result({{"edge_filter_matches", edge_filter_receipts}});
                    throw;
                }
                edge_filter_receipts.push_back(filter_diag);
                for (int eid : matched_ids) {
                    resolved_refs.push_back(J{{"edge", J{{"kind", "edge"}, {"id", eid}}}});
                }
                continue;
            }
            J item = refs;
            if (item.contains("edge"))
                item["edge"] = resolve_to_concrete(item.at("edge"), "edge");
            if (item.contains("edges") && item.at("edges").is_array()) {
                J resolved_edges = J::array();
                for (const auto &er : item.at("edges"))
                    resolved_edges.push_back(resolve_to_concrete(er, "edge"));
                item["edges"] = resolved_edges;
            }
            if (item.contains("surfaces") && item.at("surfaces").is_array() &&
                (item.at("surfaces").size() == 2 || item.at("surfaces").size() == 3)) {
                J resolved_surfaces = J::array();
                for (const auto &sr : item.at("surfaces"))
                    resolved_surfaces.push_back(resolve_to_concrete(sr, "surface"));
                item["surfaces"] = resolved_surfaces;
            }
            resolved_refs.push_back(std::move(item));
        }
        sel_cache.clear();
    }
    if (!edge_filter_receipts.empty())
        stage_operation_result({{"edge_filter_matches", edge_filter_receipts}});
    J resolved_op = op;
    resolved_op["references"] = resolved_refs;
    // FEAT-142: read-only preview mode (dry_run=true).
    if (op.value("dry_run", false)) {
        const MillimeterScale preview_scale =
            length_scale_to_mm((ProMdl)board, inspect_length_units(board));
        const double preview_mm_scale = preview_scale.known ? preview_scale.scale : 1.0;
        const double req_size = (op.contains("size") && op["size"].is_number())
                                    ? op["size"].get<double>()
                                    : ((op.contains("distance_1") && op["distance_1"].is_number())
                                           ? op["distance_1"].get<double>()
                                           : 0.0);
        J edge_diags = diagnose_round_edges(resolved_refs, preview_mm_scale);
        J preview = {{"dry_run", true},
                     {"resolved_count", (int)resolved_refs.size()},
                     {"resolved_references", resolved_refs},
                     {"edge_diagnostics", edge_diags},
                     {"duplicate_circle_pairs",
                      round_preview::detect_duplicate_circle_pairs(resolved_refs, preview_scale,
                                                                   preview_mm_scale)},
                     {"radius_feasibility_warnings",
                      round_preview::collect_feasibility_warnings(edge_diags, req_size)}};
        if (req_size > 0.0)
            preview["size"] = req_size;
        if (!edge_filter_receipts.empty())
            preview["edge_filter_matches"] = edge_filter_receipts;
        DegenerateRoundPair deg;
        if (!chamfer && req_size > 0.0 &&
            find_degenerate_full_round_pair(resolved_refs, req_size, preview_mm_scale, deg)) {
            preview["degenerate_full_round"] = {
                {"edge_id_1", deg.a},
                {"edge_id_2", deg.b},
                {"edge_distance_mm", deg.distance_mm},
                {"requested_size_mm", req_size},
                {"guidance", degenerate_full_round_guidance(req_size, deg)}};
        }
        return preview;
    }
    // BUG-267: a full round is a single set (edge pair or surface triplet); the
    // radius is implicit and reference_mode does not apply. Refuse malformed
    // or multi-set requests before any feature tree is built.
    const std::string surface_type =
        !chamfer ? op.value("surface_type", std::string("circular")) : std::string("circular");
    const bool full_round = surface_type == "full_round";
    if (full_round) {
        if (resolved_refs.size() != 1) {
            throw std::runtime_error(
                "round surface_type='full_round' takes exactly one reference set; use a single "
                "{'edges':[edge1,edge2]} pair or {'surfaces':[s1,s2,replace_surface]} triplet");
        }
        const J &set = resolved_refs[0];
        const bool has_edges =
            set.contains("edges") && set.at("edges").is_array() && set.at("edges").size() == 2;
        const bool has_three_surfaces = set.contains("surfaces") && set.at("surfaces").is_array() &&
                                        set.at("surfaces").size() == 3;
        if (!has_edges && !has_three_surfaces) {
            throw std::runtime_error(
                "round surface_type='full_round' requires either 2 edges "
                "({'edges':[edge1,edge2]}) or 3 surfaces "
                "({'surfaces':[surface1,surface2,replace_surface]}); a circular/2-face set only "
                "describes a constant-radius round");
        }
        if (has_edges) {
            int first_id = -1, second_id = -1;
            const J &e0 = set.at("edges")[0], &e1 = set.at("edges")[1];
            if (e0.is_object() && e0.value("kind", "") == "edge" && e0.contains("id") &&
                e0["id"].is_number_integer())
                first_id = e0["id"].get<int>();
            if (e1.is_object() && e1.value("kind", "") == "edge" && e1.contains("id") &&
                e1["id"].is_number_integer())
                second_id = e1["id"].get<int>();
            if (first_id >= 0 && first_id == second_id) {
                throw std::runtime_error(
                    "round surface_type='full_round' edge pair names the same edge twice (id " +
                    std::to_string(first_id) + "); name the two opposite edges");
            }
        }
    }
    reject_duplicate_round_circles(resolved_op, chamfer);
    const bool angle_chamfer = chamfer && op.contains("angle_deg");
    const bool two_distance_chamfer = chamfer && op.contains("distance_1");
    const bool curvature_continuous = !chamfer && op.value("curvature_continuous", false);
    const bool variable_round = !chamfer && !full_round && op.contains("variable_radii") &&
                                op["variable_radii"].is_array() && !op["variable_radii"].empty();
    const bool propagate_chain = chamfer && op.value("propagate", "single") == "chain";
    const std::string reference_mode =
        !chamfer ? op.value("reference_mode", std::string("single_feature"))
                 : std::string("single_feature");
    // FEAT-130: skip_failed keeps individually viable references instead of rolling the
    // whole op back when one reference fails; fail_all (default) preserves old behavior.
    const std::string on_ref_fail = op.value("on_reference_failure", std::string("fail_all"));
    if (on_ref_fail != "fail_all" && on_ref_fail != "skip_failed") {
        throw std::runtime_error("round/chamfer on_reference_failure must be 'fail_all' or "
                                 "'skip_failed' (got '" +
                                 on_ref_fail + "')");
    }
    const bool skip_failed = on_ref_fail == "skip_failed";
    const bool multi_ref = resolved_refs.size() > 1;
    const MillimeterScale rnd_scale =
        length_scale_to_mm((ProMdl)board, inspect_length_units(board));
    const double mm_scale = rnd_scale.known ? rnd_scale.scale : 1.0;

    // Phase 2/3 Variable-Radius Round: create ratio datum points along each target edge
    // using ProDtmPnt.h (PRO_DPOINT_TYPE_GENERAL + PRO_DTMPNT_CONSTR_TYPE_ON + RATIO).
    struct VarRadiusPt {
        double t = 0.0;
        double radius_mm = 0.0;
        int point_id = -1;
    };
    std::map<int, std::vector<VarRadiusPt>> var_pts_by_edge;
    std::vector<int> created_var_pt_fids;
    auto cleanup_var_pts = [&]() {
        for (auto it = created_var_pt_fids.rbegin(); it != created_var_pt_fids.rend(); ++it)
            delete_feature_quiet(*it);
        created_var_pt_fids.clear();
    };
    auto set_point_collection_single = [&](ProElement elem, int point_id) {
        ProCollection coll = nullptr;
        ProCrvcollinstr instr = nullptr;
        ProSelection psel = selection(point_id, PRO_POINT);
        ProReference pref = nullptr;
        CK(ProCrvcollectionAlloc(&coll));
        CK(ProCrvcollinstrAlloc(PRO_CURVCOLL_ADD_POINT_INSTR, &instr));
        CK(ProSelectionToReference(psel, &pref));
        CK(ProCrvcollinstrReferenceAdd(instr, pref));
        CK(ProCrvcollectionInstructionAdd(coll, instr));
        CK(ProElementCollectionSet(elem, coll));
        ProCrvcollinstrFree(instr);
        ProSelectionFree(&psel);
        ProCollectionFree(&coll);
    };
    if (variable_round) {
        std::vector<std::pair<double, double>> var_specs;
        for (const auto &vr : op["variable_radii"]) {
            if (!vr.is_object())
                throw std::runtime_error(
                    "round variable_radii items must be {t, radius_mm} objects");
            double t = vr.contains("t") && vr["t"].is_number() ? vr["t"].get<double>() : -1.0;
            double r_mm = 0.0;
            if (vr.contains("radius_mm") && vr["radius_mm"].is_number())
                r_mm = vr["radius_mm"].get<double>();
            else if (vr.contains("radius") && vr["radius"].is_number())
                r_mm = vr["radius"].get<double>();
            else if (vr.contains("r") && vr["r"].is_number())
                r_mm = vr["r"].get<double>();
            if (!(t >= 0.0 && t <= 1.0) || !(r_mm > 0.0) || !std::isfinite(t) ||
                !std::isfinite(r_mm))
                throw std::runtime_error(
                    "round variable_radii requires t in [0, 1] and positive radius_mm");
            var_specs.push_back({t, r_mm});
        }
        if (var_specs.size() < 2)
            throw std::runtime_error("round variable_radii requires at least 2 {t, radius_mm} entries");
        std::sort(var_specs.begin(), var_specs.end(),
                  [](const auto &a, const auto &b) { return a.first < b.first; });

        auto create_ratio_point_on_edge = [&](int edge_id, double t_val,
                                              const std::string &pt_name) -> int {
            auto try_ratio = [&](double ratio) -> int {
                ProElement proot = node(nullptr, PRO_E_FEATURE_TREE);
                integer(proot, PRO_E_FEATURE_TYPE, PRO_FEAT_DATUM_POINT);
                integer(proot, PRO_E_DPOINT_TYPE, PRO_DPOINT_TYPE_GENERAL);
                text(proot, PRO_E_STD_FEATURE_NAME, wide(pt_name).c_str());
                ProElement pts_arr = node(proot, PRO_E_DPOINT_POINTS_ARRAY);
                ProElement pt_el = node(pts_arr, PRO_E_DPOINT_POINT);
                text(pt_el, PRO_E_DPOINT_POINT_NAME, wide(pt_name).c_str());
                ProElement pla_arr = node(pt_el, PRO_E_DPOINT_PLA_CONSTRAINTS);
                ProElement pla = node(pla_arr, PRO_E_DPOINT_PLA_CONSTRAINT);
                ProSelection esel1 = selection(edge_id, PRO_EDGE);
                ref(pla, PRO_E_DPOINT_PLA_CONSTR_REF, esel1);
                ProSelectionFree(&esel1);
                integer(pla, PRO_E_DPOINT_PLA_CONSTR_TYPE, PRO_DTMPNT_CONSTR_TYPE_ON);
                ProElement dim_arr = node(pt_el, PRO_E_DPOINT_DIM_CONSTRAINTS);
                ProElement dim = node(dim_arr, PRO_E_DPOINT_DIM_CONSTRAINT);
                ProSelection esel2 = selection(edge_id, PRO_EDGE);
                ref(dim, PRO_E_DPOINT_DIM_CONSTR_REF, esel2);
                ProSelectionFree(&esel2);
                integer(dim, PRO_E_DPOINT_DIM_CONSTR_TYPE, PRO_DTMPNT_CONSTR_TYPE_RATIO);
                real(dim, PRO_E_DPOINT_DIM_CONSTR_VAL, ratio);
                ProFeature pf = {};
                try {
                    pf = create(proot);
                } catch (...) {
                    ProElementFree(&proot);
                    return -1;
                }
                ProElementFree(&proot);
                J gids = J::array();
                if (ProFeatureGeomitemVisit(&pf, PRO_POINT, collect_geom_ids, nullptr, &gids) !=
                        PRO_TK_NO_ERROR ||
                    gids.empty()) {
                    delete_feature_quiet(pf.id);
                    return -1;
                }
                created_var_pt_fids.push_back(pf.id);
                return gids[0]["id"].get<int>();
            };
            int pid = try_ratio(t_val);
            if (pid < 0 && t_val <= 0.001)
                pid = try_ratio(0.001);
            else if (pid < 0 && t_val >= 0.999)
                pid = try_ratio(0.999);
            if (pid < 0)
                throw std::runtime_error(
                    "round variable_radii failed to create ratio datum point on edge " +
                    std::to_string(edge_id) + " at t=" + std::to_string(t_val));
            return pid;
        };

        try {
            const std::string base_lbl = op.value("label", std::string("vrnd"));
            int p_seq = 0;
            for (const auto &rr : resolved_refs) {
                int eid = -1;
                if (!edge_ref_id(rr, eid))
                    throw std::runtime_error(
                        "round variable_radii requires explicit edge references");
                if (var_pts_by_edge.count(eid))
                    continue;
                std::vector<VarRadiusPt> pts;
                for (const auto &sp : var_specs) {
                    std::string pname =
                        base_lbl + "_vp" + std::to_string(++p_seq);
                    if (pname.size() > 28)
                        pname = "vrp_" + std::to_string(eid) + "_" + std::to_string(p_seq);
                    int pid = create_ratio_point_on_edge(eid, sp.first, pname);
                    pts.push_back({sp.first, sp.second, pid});
                }
                var_pts_by_edge[eid] = std::move(pts);
            }
        } catch (...) {
            cleanup_var_pts();
            throw;
        }
    }

    auto build_round_tree = [&](const std::string &feat_name, const J &refs_array) -> ProElement {
        ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
        integer(root, PRO_E_FEATURE_TYPE, chamfer ? PRO_FEAT_CHAMFER : PRO_FEAT_ROUND);
        text(root, PRO_E_STD_FEATURE_NAME, wide(feat_name).c_str());
        ProElement sets = node(root, PRO_E_RNDCH_SETS);
        for (const auto &refs : refs_array) {
            ProElement set = node(sets, PRO_E_RNDCH_SET);
            if (chamfer) {
                int dimensional_schema = PRO_CHM_D_X_D;
                if (angle_chamfer)
                    dimensional_schema = PRO_CHM_ANG_X_D;
                else if (two_distance_chamfer)
                    dimensional_schema = PRO_CHM_D1_X_D2;
                integer(set, PRO_E_RNDCH_DIMENSIONAL_SCHEMA, dimensional_schema);
                integer(set, PRO_E_RNDCH_CHAMFER_SHAPE, PRO_CHM_TANGENT_LEGS);
            } else if (full_round) {
                // BUG-267: ProRound.h still requires the conic/spine compounds for a full round.
                integer(set, PRO_E_RNDCH_SHAPE_OPTIONS, PRO_ROUND_TYPE_FULL);
                integer(node(set, PRO_E_RNDCH_COMPOUND_CONIC), PRO_E_RNDCH_CONIC_TYPE,
                        PRO_ROUND_CONIC_DISABLE);
                integer(node(set, PRO_E_RNDCH_COMPOUND_SPINE), PRO_E_RNDCH_BALL_SPINE,
                        PRO_ROUND_ROLLING_BALL);
            } else if (variable_round) {
                integer(set, PRO_E_RNDCH_SHAPE_OPTIONS, PRO_ROUND_TYPE_VARIABLE);
                integer(node(set, PRO_E_RNDCH_COMPOUND_CONIC), PRO_E_RNDCH_CONIC_TYPE,
                        curvature_continuous ? PRO_ROUND_CURV_CONTINUOUS : PRO_ROUND_CONIC_DISABLE);
                integer(node(set, PRO_E_RNDCH_COMPOUND_SPINE), PRO_E_RNDCH_BALL_SPINE,
                        PRO_ROUND_ROLLING_BALL);
            } else {
                integer(set, PRO_E_RNDCH_SHAPE_OPTIONS, PRO_ROUND_TYPE_CONSTANT);
                integer(node(set, PRO_E_RNDCH_COMPOUND_CONIC), PRO_E_RNDCH_CONIC_TYPE,
                        curvature_continuous ? PRO_ROUND_CURV_CONTINUOUS : PRO_ROUND_CONIC_DISABLE);
                integer(node(set, PRO_E_RNDCH_COMPOUND_SPINE), PRO_E_RNDCH_BALL_SPINE,
                        PRO_ROUND_ROLLING_BALL);
            }
            ProElement r = node(set, PRO_E_RNDCH_REFERENCES);
            if (full_round) {
                if (refs.contains("edges")) {
                    integer(r, PRO_E_RNDCH_REFERENCE_TYPE, PRO_ROUND_REF_EDGE_EDGE);
                    ProSelection a = resolve(refs["edges"][0]), b = resolve(refs["edges"][1]);
                    ref(r, PRO_E_RNDCH_REFERENCE_EDGE1, a);
                    ref(r, PRO_E_RNDCH_REFERENCE_EDGE2, b);
                    ProSelectionFree(&a);
                    ProSelectionFree(&b);
                } else {
                    integer(r, PRO_E_RNDCH_REFERENCE_TYPE, PRO_ROUND_REF_SURF_SURF);
                    ProSelection a = resolve(refs["surfaces"][0]), b = resolve(refs["surfaces"][1]),
                                 c = resolve(refs["surfaces"][2]);
                    ref(r, PRO_E_RNDCH_REFERENCE_SURFACE1, a);
                    ref(r, PRO_E_RNDCH_REFERENCE_SURFACE2, b);
                    ref(r, PRO_E_RNDCH_REPLACE_SURFACE, c);
                    ProSelectionFree(&a);
                    ProSelectionFree(&b);
                    ProSelectionFree(&c);
                }
            } else if (refs.contains("surfaces")) {
                integer(r, PRO_E_RNDCH_REFERENCE_TYPE, PRO_ROUND_REF_SURF_SURF);
                ProSelection a = resolve(refs["surfaces"][0]), b = resolve(refs["surfaces"][1]);
                ref(r, PRO_E_RNDCH_REFERENCE_SURFACE1, a);
                ref(r, PRO_E_RNDCH_REFERENCE_SURFACE2, b);
                ProSelectionFree(&a);
                ProSelectionFree(&b);
            } else {
                integer(r, PRO_E_RNDCH_REFERENCE_TYPE, PRO_ROUND_REF_EDGE);
                curve_collection_with_propagation(node(r, PRO_E_STD_CURVE_COLLECTION_APPL),
                                                  J::array({refs.at("edge")}), propagate_chain);
            }
            if (!full_round && (angle_chamfer || two_distance_chamfer)) {
                ProSelection face =
                    resolve(op.at(angle_chamfer ? "angle_reference" : "reference_surface"));
                ref(r, PRO_E_RNDCH_REFERENCE_SURFACE, face);
                ProSelectionFree(&face);
            }
            if (variable_round) {
                int eid = -1;
                edge_ref_id(refs, eid);
                const auto &pts = var_pts_by_edge.at(eid);
                ProElement radii_arr = node(set, PRO_E_RNDCH_RADII);
                for (const auto &vp : pts) {
                    ProElement rad_el = node(radii_arr, PRO_E_RNDCH_RADIUS);
                    set_point_collection_single(node(rad_el, PRO_E_STD_POINT_COLLECTION_APPL),
                                                vp.point_id);
                    ProElement leg = node(rad_el, PRO_E_RNDCH_LEG1);
                    integer(leg, PRO_E_RNDCH_LEG_TYPE, PRO_ROUND_RADIUS_TYPE_VALUE);
                    real(leg, PRO_E_RNDCH_LEG_VALUE, vp.radius_mm / mm_scale);
                }
            } else if (!full_round) {
                ProElement radius = node(node(set, PRO_E_RNDCH_RADII), PRO_E_RNDCH_RADIUS),
                           leg = node(radius, PRO_E_RNDCH_LEG1);
                integer(leg, PRO_E_RNDCH_LEG_TYPE, PRO_ROUND_RADIUS_TYPE_VALUE);
                if (two_distance_chamfer)
                    real(leg, PRO_E_RNDCH_LEG_VALUE, op.at("distance_1"));
                else
                    real(leg, PRO_E_RNDCH_LEG_VALUE, op.at("size"));
                if (angle_chamfer || two_distance_chamfer) {
                    ProElement second_leg = node(radius, PRO_E_RNDCH_LEG2);
                    integer(second_leg, PRO_E_RNDCH_LEG_TYPE, PRO_ROUND_RADIUS_TYPE_VALUE);
                    real(second_leg, PRO_E_RNDCH_LEG_VALUE,
                         op.at(angle_chamfer ? "angle_deg" : "distance_2"));
                }
            }
        }
        integer(root, PRO_E_RNDCH_ATTACH_TYPE, PRO_ROUND_ATTACHED);
        node(root, PRO_E_RNDCH_TRANSITIONS);
        return root;
    };
    if (!chamfer && reference_mode == "sequential" && multi_ref) {
        const std::string base_label = op.at("label").get<std::string>();
        const double seq_req_size =
            op.contains("size") && op["size"].is_number() ? op["size"].get<double>() : 0.0;
        // BUG-268: detect 2*size full-round pairs before sequential rounds consume edges.
        DegenerateRoundPair pre_degenerate;
        const bool pre_degenerate_full_round =
            find_degenerate_full_round_pair(resolved_refs, seq_req_size, mm_scale, pre_degenerate);
        J seq_ids = J::array();
        J per_ref = J::array();
        J failed_per_ref = J::array();
        ProFeature first_feat = {};
        int total_created_surfaces = 0;
        double total_created_area_mm2 = 0.0;
        for (size_t i = 0; i < resolved_refs.size(); ++i) {
            generic_substage("round_sequential_" + std::to_string(i + 1) + "_of_" +
                             std::to_string(resolved_refs.size()));
            const std::string feat_name =
                i == 0 ? base_label : base_label + "_" + std::to_string(i + 1);
            ProElement seq_root = build_round_tree(feat_name, J::array({resolved_refs[i]}));
            ProFeature sf = {};
            bool sf_ok = false;
            std::string sf_err;
            try {
                sf = create(seq_root);
                sf_ok = true;
            } catch (const std::exception &ex) {
                sf_err = ex.what();
            } catch (ProError code) {
                sf_err =
                    "ProFeatureWithoptionsCreate failed with code " + std::to_string((int)code);
            }
            ProElementFree(&seq_root);
            bool sf_healthy = sf_ok && feature_is_healthy_active(&sf);
            if (!sf_healthy && sf_ok) {
                ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS);
                sf_healthy = feature_is_healthy_active(&sf);
            }
            if (!sf_healthy) {
                J diag = {{"reference_mode", "sequential"},
                          {"on_reference_failure", on_ref_fail},
                          {"failed_reference_index", (int)i},
                          {"failed_reference", resolved_refs[i]},
                          {"per_reference_results", per_ref}};
                if (sf.id > 0) {
                    ProFeatStatus st = PRO_FEAT_INVALID;
                    if (ProFeatureStatusGet(&sf, &st) == PRO_TK_NO_ERROR) {
                        diag["feature_status"] = (int)st;
                        diag["feature_status_name"] = round_feat_status_name(st);
                    }
                    delete_feature_quiet(sf.id);
                }
                J edge_diags = diagnose_round_edges(J::array({resolved_refs[i]}), mm_scale);
                if (!edge_diags.empty())
                    diag["edge_diagnostics"] = std::move(edge_diags);
                // BUG-268: report pre-loop 2*size full-round conflict before probing.
                std::string degenerate_guidance;
                if (pre_degenerate_full_round) {
                    degenerate_guidance =
                        degenerate_full_round_guidance(seq_req_size, pre_degenerate);
                    diag["failure_class"] = "degenerate_full_round";
                    diag["guidance"] = degenerate_guidance;
                    diag["degenerate_full_round"] = {
                        {"edge_id_1", pre_degenerate.a},
                        {"edge_id_2", pre_degenerate.b},
                        {"edge_distance_mm", pre_degenerate.distance_mm},
                        {"requested_size_mm", seq_req_size}};
                }
                std::string base =
                    sf_err.empty() ? "round sequential reference failed regeneration" : sf_err;
                std::string msg = base + " at sequential reference_index=" + std::to_string(i) +
                                  " of " + std::to_string(resolved_refs.size());
                if (pre_degenerate_full_round)
                    msg += ", failure_class=degenerate_full_round; " + degenerate_guidance;
                if (skip_failed) {
                    // FEAT-130: record the failure and continue with the next reference
                    // instead of rolling back the features already created.
                    J failure = {{"index", (int)i},
                                 {"reference", resolved_refs[i]},
                                 {"status", "failed"},
                                 {"error", msg}};
                    if (diag.contains("feature_status_name"))
                        failure["feature_status_name"] = diag["feature_status_name"];
                    if (diag.contains("edge_diagnostics"))
                        failure["edge_diagnostics"] = diag["edge_diagnostics"];
                    failed_per_ref.push_back(std::move(failure));
                    continue;
                }
                // BUG-264: probe every not-yet-attempted reference (the failed one
                // included) so the refusal names each edge that fails individually and
                // proves the remaining ones succeed without them. Sequential features
                // are per-edge, so per_ref entries already succeeded individually.
                if (!pre_degenerate_full_round) {
                    try {
                        J rest = J::array();
                        for (size_t k = i; k < resolved_refs.size(); ++k)
                            rest.push_back(resolved_refs[k]);
                        J probe = probe_round_references(rest, rest, build_round_tree);
                        diag["reference_probe"] = probe;
                        std::vector<int> removable = {(int)i};
                        if (probe.contains("failed_indices") &&
                            probe.at("failed_indices").is_array()) {
                            for (const auto &fi : probe.at("failed_indices")) {
                                const int abs_idx = fi.get<int>() + (int)i;
                                if (abs_idx != (int)i)
                                    removable.push_back(abs_idx);
                            }
                        }
                        auto int_list = [](const J &arr) {
                            std::string s;
                            for (const auto &v : arr) {
                                if (!s.empty())
                                    s += ",";
                                s += std::to_string(v.get<int>());
                            }
                            return s.empty() ? std::string("(none)") : s;
                        };
                        if (removable.size() > 1) {
                            diag["removable_reference_indices"] = J(removable);
                            J removable_ids = J::array();
                            for (int idx : removable) {
                                const J &rr = resolved_refs[(size_t)idx];
                                if (rr.contains("edge") && rr.at("edge").is_object() &&
                                    rr.at("edge").contains("id"))
                                    removable_ids.push_back(rr.at("edge").at("id"));
                            }
                            msg += "; individual probes: " +
                                   std::to_string(resolved_refs.size() - removable.size()) +
                                   " of " + std::to_string(resolved_refs.size()) +
                                   " references succeed; failing edge ids " +
                                   int_list(removable_ids) + " (indices " + int_list(J(removable)) +
                                   ") — remove those references, or rerun with "
                                   "on_reference_failure='skip_failed' to keep the surviving edges";
                        } else {
                            msg +=
                                "; individual probes confirm this is the only failing reference — "
                                "rerun with on_reference_failure='skip_failed' to keep the other " +
                                std::to_string(resolved_refs.size() - 1) + " edges";
                        }
                    } catch (...) {
                    }
                }
                stage_operation_result({{"round_failure", diag},
                                        {"failed_reference_index", (int)i},
                                        {"failed_reference", resolved_refs[i]}});
                if (variable_round)
                    cleanup_var_pts();
                throw std::runtime_error(msg);
            }
            if (seq_ids.empty())
                first_feat = sf;
            seq_ids.push_back(sf.id);
            J metrics = collect_created_surface_metrics(sf, mm_scale, false);
            total_created_surfaces += metrics.value("created_surface_count", 0);
            if (metrics.contains("created_surface_area_mm2") &&
                metrics["created_surface_area_mm2"].is_number())
                total_created_area_mm2 += metrics["created_surface_area_mm2"].get<double>();
            per_ref.push_back(
                {{"index", (int)i},
                 {"feature_id", sf.id},
                 {"feature_name", feat_name},
                 {"status", "succeeded"},
                 {"created_surface_count", metrics.value("created_surface_count", 0)}});
        }
        if (skip_failed && !failed_per_ref.empty() && seq_ids.empty()) {
            // FEAT-130: nothing survived the skip_failed pass — fail the op with the
            // full per-reference evidence instead of silently returning an empty set.
            J diag = {{"reference_mode", "sequential"},
                      {"on_reference_failure", on_ref_fail},
                      {"failed_references", failed_per_ref},
                      {"per_reference_results", per_ref}};
            stage_operation_result({{"round_failure", diag}});
            if (variable_round)
                cleanup_var_pts();
            throw std::runtime_error(
                "round sequential references all failed (" + std::to_string(failed_per_ref.size()) +
                "/" + std::to_string(resolved_refs.size()) +
                "); see operations[...].round_failure.failed_references for per-edge evidence");
        }
        remember(op, first_feat, {{"sequential_feature_ids", seq_ids}});
        J details = {{"size", op.contains("size") ? op.at("size") : J(nullptr)},
                     {"reference_mode", "sequential"},
                     {"sequential_feature_ids", seq_ids},
                     {"per_reference_results", per_ref},
                     {"created_surface_count", total_created_surfaces},
                     {"created_surface_area_mm2", total_created_area_mm2}};
        if (variable_round) {
            details["round_shape"] = "variable";
            details["variable_radii"] = op["variable_radii"];
        }
        if (skip_failed && !failed_per_ref.empty()) {
            details["on_reference_failure"] = "skip_failed";
            details["degraded"] = true;
            details["skipped_reference_count"] = (int)failed_per_ref.size();
            details["failed_references"] = failed_per_ref;
            stage_operation_result({{"round_degradation",
                                     {{"reference_mode", "sequential"},
                                      {"on_reference_failure", "skip_failed"},
                                      {"created_reference_count", (int)seq_ids.size()},
                                      {"skipped_reference_count", (int)failed_per_ref.size()},
                                      {"failed_references", failed_per_ref}}}});
        }
        if (curvature_continuous)
            details["curvature_continuous"] = true;
        return details;
    }
    ProElement root = build_round_tree(op.at("label").get<std::string>(), resolved_refs);
    ProFeature f = {};
    bool created_ok = false;
    std::string create_err;
    try {
        f = create(root);
        created_ok = true;
    } catch (const std::exception &ex) {
        create_err = ex.what();
    } catch (ProError code) {
        create_err = "ProFeatureWithoptionsCreate failed with code " + std::to_string((int)code);
    }
    ProElementFree(&root);
    bool healthy = created_ok && feature_is_healthy_active(&f);
    if (!healthy && created_ok) {
        ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS);
        healthy = feature_is_healthy_active(&f);
    }
    if (!healthy && skip_failed && multi_ref) {
        // FEAT-130: the combined single-feature set failed with on_reference_failure=
        // 'skip_failed' — salvage by rebuilding the set edge-by-edge and keeping every
        // reference that regenerates on its own.
        if (f.id > 0)
            delete_feature_quiet(f.id);
        f = {};
        const std::string base_label = op.at("label").get<std::string>();
        J salvage_ids = J::array();
        J salvage_failed = J::array();
        ProFeature salvage_first = {};
        int salvage_surfaces = 0;
        double salvage_area = 0.0;
        for (size_t i = 0; i < resolved_refs.size(); ++i) {
            generic_substage("round_salvage_" + std::to_string(i + 1) + "_of_" +
                             std::to_string(resolved_refs.size()));
            const std::string feat_name =
                i == 0 ? base_label : base_label + "_" + std::to_string(i + 1);
            ProElement s_root = build_round_tree(feat_name, J::array({resolved_refs[i]}));
            ProFeature rf = {};
            bool rf_ok = false;
            std::string rf_err;
            try {
                rf = create(s_root);
                rf_ok = true;
            } catch (const std::exception &ex) {
                rf_err = ex.what();
            } catch (ProError code) {
                rf_err =
                    "ProFeatureWithoptionsCreate failed with code " + std::to_string((int)code);
            }
            ProElementFree(&s_root);
            bool rf_healthy = rf_ok && feature_is_healthy_active(&rf);
            if (!rf_healthy && rf_ok) {
                ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS);
                rf_healthy = feature_is_healthy_active(&rf);
            }
            if (rf_healthy) {
                if (salvage_ids.empty())
                    salvage_first = rf;
                salvage_ids.push_back(rf.id);
                J metrics = collect_created_surface_metrics(rf, mm_scale, false);
                salvage_surfaces += metrics.value("created_surface_count", 0);
                if (metrics.contains("created_surface_area_mm2") &&
                    metrics["created_surface_area_mm2"].is_number())
                    salvage_area += metrics["created_surface_area_mm2"].get<double>();
            } else {
                if (rf.id > 0)
                    delete_feature_quiet(rf.id);
                J failure = {
                    {"index", (int)i},
                    {"reference", resolved_refs[i]},
                    {"status", "failed"},
                    {"error", rf_err.empty() ? "round reference failed regeneration" : rf_err}};
                try {
                    J ed = diagnose_round_edges(J::array({resolved_refs[i]}), mm_scale);
                    if (!ed.empty())
                        failure["edge_diagnostics"] = std::move(ed);
                } catch (...) {
                }
                salvage_failed.push_back(std::move(failure));
            }
        }
        if (!salvage_ids.empty()) {
            remember(op, salvage_first, {{"sequential_feature_ids", salvage_ids}});
            J details = {{"size", op.contains("size") ? op.at("size") : J(nullptr)},
                         {"reference_mode", "single_feature"},
                         {"on_reference_failure", "skip_failed"},
                         {"degraded", true},
                         {"degraded_to_per_edge", true},
                         {"sequential_feature_ids", salvage_ids},
                         {"skipped_reference_count", (int)salvage_failed.size()},
                         {"failed_references", salvage_failed},
                         {"created_surface_count", salvage_surfaces},
                         {"created_surface_area_mm2", salvage_area}};
            if (curvature_continuous)
                details["curvature_continuous"] = true;
            stage_operation_result({{"round_degradation",
                                     {{"reference_mode", "single_feature"},
                                      {"on_reference_failure", "skip_failed"},
                                      {"degraded_to_per_edge", true},
                                      {"created_reference_count", (int)salvage_ids.size()},
                                      {"skipped_reference_count", (int)salvage_failed.size()},
                                      {"failed_references", salvage_failed}}}});
            return details;
        }
        // Nothing survived: fall through to the full failure classification below with
        // the original combined-feature error context.
    }
    if (!healthy) {
        J diag = J::object();
        if (f.id > 0) {
            ProFeatStatus st = PRO_FEAT_INVALID;
            ProBoolean inc = PRO_B_FALSE;
            if (ProFeatureStatusGet(&f, &st) == PRO_TK_NO_ERROR) {
                diag["feature_status"] = (int)st;
                diag["feature_status_name"] = round_feat_status_name(st);
            }
            if (ProFeatureIsIncomplete(&f, &inc) == PRO_TK_NO_ERROR)
                diag["feature_incomplete"] = (inc == PRO_B_TRUE);
            delete_feature_quiet(f.id);
        }
        J edge_diags = diagnose_round_edges(resolved_refs, mm_scale);
        if (!edge_diags.empty()) {
            diag["edge_diagnostics"] = edge_diags;
            double req_size = 0.0;
            if (op.contains("size") && op["size"].is_number())
                req_size = op["size"].get<double>();
            else if (op.contains("distance_1") && op["distance_1"].is_number())
                req_size = op["distance_1"].get<double>();
            std::string failure_class = "kernel_rejected";
            std::string guidance;
            J adj_surf_ids = J::array();
            for (const auto &ed : edge_diags) {
                if (ed.contains("adjacent_surfaces") && ed["adjacent_surfaces"].is_array()) {
                    for (const auto &sf : ed["adjacent_surfaces"])
                        if (sf.is_object() && sf.contains("id") && sf["id"].is_number_integer())
                            adj_surf_ids.push_back(sf["id"].get<int>());
                }
                if (ed.contains("dihedral_angle_deg") && ed["dihedral_angle_deg"].is_number()) {
                    double dih = ed["dihedral_angle_deg"].get<double>();
                    if (dih < 1.0 || dih > 179.0) {
                        failure_class = "tangent_intersection";
                        guidance =
                            "Adjacent faces meet tangentially (dihedral_deg ~ 0 or 180), so a "
                            "constant-radius solid round is geometrically not applicable here; "
                            "use surface_trim + surface_round + solidify, a sweep, or bake the "
                            "blend into the driving sketch.";
                        break;
                    }
                }
                double min_adj = -1.0;
                for (const char *vk : {"start_vertex", "end_vertex"}) {
                    if (ed.contains(vk) && ed[vk].is_object() &&
                        ed[vk].contains("min_adjacent_edge_mm") &&
                        ed[vk]["min_adjacent_edge_mm"].is_number()) {
                        double v = ed[vk]["min_adjacent_edge_mm"].get<double>();
                        if (min_adj < 0.0 || v < min_adj)
                            min_adj = v;
                    }
                }
                if (req_size > 0.0 && min_adj > 0.0 && req_size >= min_adj) {
                    failure_class = "radius_too_large";
                    char buf[256];
                    std::snprintf(
                        buf, sizeof(buf),
                        "Requested size (%.4g mm) meets or exceeds min_adjacent_edge_mm (%.4g mm); "
                        "reduce size below %.4g mm or split high-risk edges into separate ops.",
                        req_size, min_adj, min_adj);
                    guidance = buf;
                }
                // BUG-271: check adjacent surface effective width for closed circular edges.
                round_preview::classify_surface_width_oversize(ed, req_size, failure_class,
                                                               guidance);
            }
            diag["failure_class"] = failure_class;
            if (!guidance.empty())
                diag["guidance"] = guidance;
            if (!adj_surf_ids.empty())
                diag["adjacent_surface_ids"] = adj_surf_ids;
        }
        // BUG-268: override the generic classification when the requested size
        // consumes the full width between two selected edges. That is a
        // geometric full round; telling the caller to shrink the radius or
        // switch reference_mode sends them in circles.
        DegenerateRoundPair degenerate;
        double degenerate_size = 0.0;
        if (op.contains("size") && op["size"].is_number())
            degenerate_size = op["size"].get<double>();
        else if (op.contains("distance_1") && op["distance_1"].is_number())
            degenerate_size = op["distance_1"].get<double>();
        const bool degenerate_full_round =
            !chamfer &&
            find_degenerate_full_round_pair(resolved_refs, degenerate_size, mm_scale, degenerate);
        if (degenerate_full_round) {
            const std::string degenerate_guidance =
                degenerate_full_round_guidance(degenerate_size, degenerate);
            diag["failure_class"] = "degenerate_full_round";
            diag["guidance"] = degenerate_guidance;
            diag["degenerate_full_round"] = {{"edge_id_1", degenerate.a},
                                             {"edge_id_2", degenerate.b},
                                             {"edge_distance_mm", degenerate.distance_mm},
                                             {"requested_size_mm", degenerate_size}};
        }
        if (multi_ref) {
            J probe = probe_round_references(resolved_refs, op.at("references"), build_round_tree);
            diag.update(probe);
            J staged = {{"round_failure", diag}};
            std::string suffix;
            if (probe.contains("failed_reference_index")) {
                staged["failed_reference_index"] = probe["failed_reference_index"];
                staged["failed_reference"] = probe["failed_reference"];
                suffix = "; isolated failed_reference_index=" +
                         std::to_string(probe["failed_reference_index"].get<int>()) +
                         ", failed_indices=" + probe["failed_indices"].dump();
            } else if (degenerate_full_round) {
                suffix = "; all " + std::to_string(probe["probed_count"].get<int>()) +
                         " references succeeded individually";
            } else {
                suffix = "; all " + std::to_string(probe["probed_count"].get<int>()) +
                         " references succeeded individually (interaction conflict between sets" +
                         (chamfer ? ")" : "; retry with reference_mode='sequential')");
            }
            if (degenerate_full_round && diag.contains("guidance") && diag["guidance"].is_string())
                suffix += "; " + diag["guidance"].get<std::string>();
            stage_operation_result(staged);
            std::string base =
                create_err.empty()
                    ? std::string(chamfer ? "chamfer" : "round") +
                          " feature failed regeneration across multiple reference sets"
                    : create_err;
            if (variable_round)
                cleanup_var_pts();
            throw std::runtime_error(base + suffix);
        }
        // BUG-271: single-reference failure records failed_reference_index=0 & native_error_code.
        stage_operation_result(
            round_preview::build_single_ref_staged_failure(diag, resolved_refs, create_err));
        std::string base = create_err.empty() ? std::string(chamfer ? "chamfer" : "round") +
                                                    " feature failed regeneration"
                                              : create_err;
        if (diag.contains("edge_diagnostics") && !diag["edge_diagnostics"].empty()) {
            const J &e0 = diag["edge_diagnostics"][0];
            base += " (failed_reference_index=0, edge " + std::to_string(e0.value("edge_id", -1)) +
                    ", length_mm=" + std::to_string(e0.value("length_mm", 0.0));
            if (e0.contains("dihedral_angle_deg"))
                base += ", dihedral_deg=" + std::to_string(e0["dihedral_angle_deg"].get<double>());
            if (diag.contains("failure_class") && diag["failure_class"].is_string())
                base += ", failure_class=" + diag["failure_class"].get<std::string>();
            base += "; see operations[" + std::to_string(operation_position) +
                    "].round_failure.edge_diagnostics in native_result.json)";
            if (diag.contains("guidance") && diag["guidance"].is_string())
                base += " " + diag["guidance"].get<std::string>();
        }
        if (variable_round)
            cleanup_var_pts();
        throw std::runtime_error(base);
    }
    remember(op, f);
    J details = J::object();
    // Feedback 2026-12-03 Item 5: explicitly record whether the edges were solved
    // together as one continuous set (with automatic corner transitions) or as a
    // single discrete edge.
    details["solving_mode"] = multi_ref ? "single_set_chain" : "single_edge";
    details["reference_count"] = (int)resolved_refs.size();
    if (variable_round) {
        details["round_shape"] = "variable";
        details["variable_radii"] = op["variable_radii"];
        details["variable_point_feature_ids"] = created_var_pt_fids;
    }
    if (two_distance_chamfer) {
        details["chamfer_type"] = "d1_d2";
        details["distance_1"] = op.at("distance_1");
        details["distance_2"] = op.at("distance_2");
    } else {
        // BUG-267: a full round has no radius element; the optional size is an
        // echo only (and may be absent from plan operations).
        if (op.contains("size") && op["size"].is_number())
            details["size"] = op["size"];
        if (full_round) {
            details["surface_type"] = "full_round";
            details["round_kind"] = "full";
        }
        if (angle_chamfer) {
            details["chamfer_type"] = "distance_angle";
            details["angle_deg"] = op.at("angle_deg");
        } else if (chamfer) {
            details["chamfer_type"] = "equal_distance";
        }
    }
    if (chamfer && op.contains("propagate"))
        details["propagate"] = op["propagate"];
    if (!chamfer && curvature_continuous) {
        details["curvature_continuous"] = true;
        details["g2_verification"] = measure_g2_round_verification(f, mm_scale);
    }
    details.update(collect_created_surface_metrics(f, mm_scale, chamfer));
    details["reference_application"] = round_reference_application(f, (int)op["references"].size());
    return details;
}
J generic_shell(const J &op) {
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_SHELL);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op.at("label")).c_str());
    ProElement b = node(root, PRO_E_BODY);
    integer(b, PRO_E_BODY_USE, PRO_BODY_USE_SELECTED);
    int resolved_body_id = 0;
    ProSelection body = nullptr;
    if (op.contains("body_id") && !op["body_id"].is_null()) {
        resolved_body_id = op["body_id"].get<int>();
        require_scopable_body(resolved_body_id);
        body = selection(resolved_body_id, PRO_BODY);
    } else {
        ProSolidBody def_body;
        CK(ProSolidDefaultBodyGet((ProSolid)board, &def_body));
        resolved_body_id = def_body.id;
        body = selection(resolved_body_id, PRO_BODY);
    }
    ref(b, PRO_E_BODY_SELECT, body);
    ProSelectionFree(&body);
    real(root, PRO_E_SHELL_THICK, op.at("thickness"));
    integer(root, PRO_E_SHELL_FLIP,
            op.value("outward", false) ? PRO_SHELL_OUTSIDE : PRO_SHELL_INSIDE);
    J expanded_remove = J::array();
    J resolved_remove_ids = J::array();
    std::set<int> remove_id_set;
    if (op.contains("remove_surfaces") && op["remove_surfaces"].is_array() &&
        !op["remove_surfaces"].empty()) {
        expand_shell_remove_surfaces(op["remove_surfaces"], resolved_body_id, expanded_remove,
                                     resolved_remove_ids);
        set_refs(node(root, PRO_E_SHELL_SRF), expanded_remove);
        for (const auto &rid : resolved_remove_ids)
            if (rid.is_number_integer())
                remove_id_set.insert(rid.get<int>());
    }
    // Phase 2/3 Local Variable-Thickness Shell (ProShell.h: PRO_E_ST_SHELL_LOCL_LIST)
    J spec_applied = J::array();
    if (op.contains("spec_thicknesses") && op["spec_thicknesses"].is_array() &&
        !op["spec_thicknesses"].empty()) {
        ProElement locl_list = node(root, PRO_E_ST_SHELL_LOCL_LIST);
        for (const auto &entry : op["spec_thicknesses"]) {
            if (!entry.is_object()) {
                ProElementFree(&root);
                throw std::runtime_error(
                    "shell spec_thicknesses entries must be {face, thickness_mm} objects");
            }
            const J *face_ref = nullptr;
            if (entry.contains("face") && !entry["face"].is_null())
                face_ref = &entry["face"];
            else if (entry.contains("surface") && !entry["surface"].is_null())
                face_ref = &entry["surface"];
            else if (entry.contains("reference") && !entry["reference"].is_null())
                face_ref = &entry["reference"];
            double local_t = 0.0;
            if (entry.contains("thickness_mm") && entry["thickness_mm"].is_number())
                local_t = entry["thickness_mm"].get<double>();
            else if (entry.contains("thickness") && entry["thickness"].is_number())
                local_t = entry["thickness"].get<double>();
            if (!face_ref || !(local_t > 0.0) || !std::isfinite(local_t)) {
                ProElementFree(&root);
                throw std::runtime_error(
                    "shell spec_thicknesses requires valid face reference and positive thickness_mm");
            }
            ProSelection fsel = nullptr;
            try {
                fsel = resolve(*face_ref);
            } catch (...) {
                ProElementFree(&root);
                throw;
            }
            ProModelitem mi = {};
            ProError ic = ProSelectionModelitemGet(fsel, &mi);
            if (ic != PRO_TK_NO_ERROR || mi.type != PRO_SURFACE) {
                ProSelectionFree(&fsel);
                ProElementFree(&root);
                throw std::runtime_error(
                    "shell spec_thicknesses face must resolve to a single PRO_SURFACE");
            }
            if (remove_id_set.count(mi.id) > 0) {
                ProSelectionFree(&fsel);
                ProElementFree(&root);
                throw std::runtime_error(
                    "shell spec_thicknesses face id=" + std::to_string(mi.id) +
                    " conflicts with remove_surfaces (ProShell.h Note-6 forbids overlap)");
            }
            ProElement cmpd = node(locl_list, PRO_E_ST_SHELL_LOCL_CMPD);
            ref(cmpd, PRO_E_ST_SHELL_SPEC_SRF, fsel);
            real(cmpd, PRO_E_ST_SHELL_SPEC_THCK, local_t);
            ProSelectionFree(&fsel);
            spec_applied.push_back({{"surface_id", mi.id}, {"thickness_mm", local_t}});
        }
    }
    ProFeature f = create(root);
    CK(ProElementFree(&root));
    remember(op, f);
    J out = {{"body_id", resolved_body_id}};
    if (!resolved_remove_ids.empty())
        out["resolved_remove_surface_ids"] = resolved_remove_ids;
    if (!spec_applied.empty())
        out["spec_thicknesses"] = std::move(spec_applied);
    return out;
}
ProElement tree_from_json(const J &spec, ProElement parent, int depth) {
    if (depth > 40)
        throw std::runtime_error("Element tree is too deep");
    ProElement e = node(parent, constant(spec.at("id")));
    if (spec.contains("integer"))
        CK(ProElementIntegerSet(e, constant(spec["integer"])));
    if (spec.contains("double")) {
        CK(ProElementDecimalsSet(e, 8));
        CK(ProElementDoubleSet(e, spec["double"]));
    }
    if (spec.contains("string"))
        CK(ProElementWstringSet(e, const_cast<wchar_t *>(wide(spec["string"]).c_str())));
    if (spec.contains("reference")) {
        ProSelection s = resolve(spec["reference"]);
        ProReference r;
        CK(ProSelectionToReference(s, &r));
        CK(ProElementReferenceSet(e, r));
        ProSelectionFree(&s);
    }
    if (spec.contains("references"))
        set_refs(e, spec["references"]);
    if (spec.contains("curve_collection"))
        curve_collection(e, spec["curve_collection"]);
    for (auto child : spec.value("children", J::array()))
        tree_from_json(child, e, depth + 1);
    return e;
}
void parameters(const J &op) {
    ProModelitem owner;
    CK(ProMdlToModelitem(board, &owner));
    for (auto it = op["values"].begin(); it != op["values"].end(); ++it) {
        ProName name;
        wcscpy_s(name, wide(it.key()).c_str());
        ProParamvalue v = {};
        J value = it.value();
        if (value.is_boolean()) {
            v.type = PRO_PARAM_BOOLEAN;
            v.value.l_val = value.get<bool>() ? 1 : 0;
        } else if (value.is_number_integer()) {
            v.type = PRO_PARAM_INTEGER;
            v.value.i_val = value.get<int>();
        } else if (value.is_number()) {
            v.type = PRO_PARAM_DOUBLE;
            v.value.d_val = value.get<double>();
        } else {
            v.type = PRO_PARAM_STRING;
            wcscpy_s(v.value.s_val, wide(value).c_str());
        }
        ProParameter param;
        ProError e = ProParameterInit(&owner, name, &param);
        if (e == PRO_TK_E_NOT_FOUND)
            CK(ProParameterWithUnitsCreate(&owner, name, &v, nullptr, &param));
        else {
            check(e, "FindParameter");
            CK(ProParameterValueWithUnitsSet(&param, &v, nullptr));
        }
    }
}
// BUG-130 Task 1: the old STL path dereferenced the whole-part tessellation
// array without checking the returned pointer/counts and left no stage boundary
// after ProArraySizeGet. Every stage below is flushed by log(); the last line
// before an access violation now identifies the surface/facet/IO/free step.
static ProError free_stl_tessellation(ProSurfaceTessellationData **surfaces) {
    if (!surfaces || !*surfaces) {
        log("STL_TESS_FREE_SKIP ptr=null\n");
        return PRO_TK_NO_ERROR;
    }
    log("STL_TESS_FREE_BEGIN ptr=%p\n", static_cast<void *>(*surfaces));
    ProError code = ProPartTessellationFree(surfaces);
    log("STL_TESS_FREE_END code=%d ptr=%p\n", static_cast<int>(code),
        static_cast<void *>(*surfaces));
    return code;
}
struct StlTessellationGuard {
    ProSurfaceTessellationData **surfaces;
    ~StlTessellationGuard() {
        if (surfaces && *surfaces)
            free_stl_tessellation(surfaces);
    }
};
// BUG-130 diagnostic-only legacy path. It is never used as a fallback: the
// access violation it reproduces must stay observable, so it runs only when
// CREO_MCP_STL_LEGACY_TESSELLATE=1 is set explicitly for a controlled probe.
static void write_stl_tessellated(const std::wstring &file) {
    log("STL_LEGACY_TESSELLATE_BEGIN file=%s\n", utf8(file).c_str());
    ProSurfaceTessellationData *surfaces = nullptr;
    log("STL_TESS_BEGIN\n");
    ProError tess_code = ProPartTessellate((ProPart)board, 0.05, 0.1, PRO_B_FALSE, &surfaces);
    log("STL_TESS_END code=%d ptr=%p\n", static_cast<int>(tess_code),
        static_cast<void *>(surfaces));
    if (tess_code != PRO_TK_NO_ERROR)
        throw std::runtime_error("ProPartTessellate failed with code " +
                                 std::to_string(static_cast<int>(tess_code)));
    StlTessellationGuard guard{&surfaces};
    if (!surfaces)
        throw std::runtime_error("ProPartTessellate returned a null surface array");
    int n = 0;
    ProError size_code = ProArraySizeGet((ProArray)surfaces, &n);
    log("STL_OUTER_ARRAY_COUNT code=%d n=%d\n", static_cast<int>(size_code), n);
    if (size_code != PRO_TK_NO_ERROR)
        throw std::runtime_error("ProArraySizeGet failed with code " +
                                 std::to_string(static_cast<int>(size_code)));
    if (n <= 0)
        throw std::runtime_error("ProPartTessellate returned no surfaces");
    std::ofstream out(file);
    log("STL_OUTPUT_OPEN file=%s ok=%d\n", utf8(file).c_str(), out ? 1 : 0);
    if (!out)
        throw std::runtime_error("Cannot open STL output");
    out.precision(12);
    out << "solid creo_native\n";
    log("STL_OUTPUT_HEADER\n");
    int count = 0;
    for (int i = 0; i < n; i++) {
        auto s = surfaces[i];
        log("STL_SURFACE_BEGIN index=%d n_vertices=%d vertices_null=%d n_facets=%d "
            "facets_null=%d\n",
            i, s.n_vertices, s.vertices ? 0 : 1, s.n_facets, s.facets ? 0 : 1);
        int surface_id = -1;
        ProError id_code = ProSurfaceIdGet(s.surface, &surface_id);
        log("STL_SURFACE_ID index=%d surface_id=%d code=%d\n", i, surface_id,
            static_cast<int>(id_code));
        if (s.n_vertices < 0 || s.n_facets < 0 || (s.n_vertices > 0 && !s.vertices) ||
            (s.n_facets > 0 && !s.facets))
            throw std::runtime_error("Invalid tessellation surface array at index " +
                                     std::to_string(i));
        for (int j = 0; j < s.n_facets; j++) {
            auto indices = s.facets[j];
            if (indices[0] < 0 || indices[1] < 0 || indices[2] < 0 || indices[0] >= s.n_vertices ||
                indices[1] >= s.n_vertices || indices[2] >= s.n_vertices) {
                log("STL_BAD_INDEX index=%d surface_id=%d facet=%d indices=%d,%d,%d "
                    "n_vertices=%d\n",
                    i, surface_id, j, indices[0], indices[1], indices[2], s.n_vertices);
                throw std::runtime_error("Tessellation facet index out of range");
            }
            V a = {s.vertices[indices[0]][0], s.vertices[indices[0]][1], s.vertices[indices[0]][2]},
              b = {s.vertices[indices[1]][0], s.vertices[indices[1]][1], s.vertices[indices[1]][2]},
              c = {s.vertices[indices[2]][0], s.vertices[indices[2]][1], s.vertices[indices[2]][2]};
            if (!std::isfinite(a[0]) || !std::isfinite(a[1]) || !std::isfinite(a[2]) ||
                !std::isfinite(b[0]) || !std::isfinite(b[1]) || !std::isfinite(b[2]) ||
                !std::isfinite(c[0]) || !std::isfinite(c[1]) || !std::isfinite(c[2])) {
                log("STL_NONFINITE_VERTEX index=%d surface_id=%d facet=%d\n", i, surface_id, j);
                throw std::runtime_error("Tessellation vertex is not finite");
            }
            V normal = normalized(cross(add(b, scale(a, -1)), add(c, scale(a, -1))));
            if (!std::isfinite(normal[0]) || !std::isfinite(normal[1]) || !std::isfinite(normal[2]))
                log("STL_NONFINITE_NORMAL index=%d surface_id=%d facet=%d\n", i, surface_id, j);
            out << "facet normal " << normal[0] << ' ' << normal[1] << ' ' << normal[2]
                << "\n outer loop\n";
            for (auto v : {a, b, c})
                out << " vertex " << v[0] << ' ' << v[1] << ' ' << v[2] << '\n';
            out << " endloop\nendfacet\n";
            count++;
            if (count % 4096 == 0)
                log("STL_FACET_BATCH facets=%d index=%d surface_id=%d\n", count, i, surface_id);
        }
        log("STL_SURFACE_END index=%d surface_id=%d facets=%d\n", i, surface_id, s.n_facets);
    }
    out << "endsolid creo_native\n";
    out.flush();
    log("STL_FILE_FLUSH ok=%d facets=%d\n", out ? 1 : 0, count);
    if (!out)
        throw std::runtime_error("STL write/flush failed");
    out.close();
    log("STL_FILE_CLOSE ok=%d\n", out ? 1 : 0);
    if (!out)
        throw std::runtime_error("STL close failed");
    if (!count)
        throw std::runtime_error("No solid facets to export");
    log("STL_EXPORT_END facets=%d\n", count);
    // Preserve the historical free-failure behavior while still logging both
    // sides of the call; the guard must not free a second time.
    guard.surfaces = nullptr;
    CK(free_stl_tessellation(&surfaces));
}

static J stl_export_report_json(const StlExportReport &report) {
    J result = J::object();
    result["method"] = report.method;
    result["requested"] = {{"chord_height_mm", report.requested_chord_height_mm},
                           {"angle_control", report.requested_angle_control}};
    result["length_scale_to_mm"] = report.length_scale_to_mm;
    result["passed"] = {{"chord_height_native", report.passed_chord_height_native},
                        {"angle_control", report.passed_angle_control},
                        {"step_size_native", report.passed_step_size_native},
                        {"config_flags", report.config_flags}};
    result["codes"] = {{"parameter_alloc", static_cast<int>(report.parameter_alloc_code)},
                       {"api", static_cast<int>(report.api_code)},
                       {"parameter_free", static_cast<int>(report.parameter_free_code)},
                       {"directory_save", static_cast<int>(report.directory_save_code)},
                       {"directory_change", static_cast<int>(report.directory_change_code)},
                       {"directory_restore", static_cast<int>(report.directory_restore_code)}};
    result["staging_file_written"] = report.staging_file_written;
    result["published"] = report.published;
    result["success"] = report.success;
    if (!report.error.empty())
        result["error"] = report.error;
    if (!report.file_error.empty())
        result["file_error"] = report.file_error;
    result["file"] = {{"facet_count", report.file.facet_count},
                      {"bytes", report.file.bytes},
                      {"min", report.file.min},
                      {"max", report.file.max}};
    return result;
}

static J stl_per_surface_report_json(const StlPerSurfaceReport &report) {
    J result = J::object();
    result["method"] = report.method;
    result["requested"] = {{"chord_height_mm", report.requested_chord_height_mm},
                           {"angle_control", report.requested_angle_control}};
    result["length_scale_to_mm"] = report.length_scale_to_mm;
    result["passed"] = {{"chord_height_native", report.passed_chord_height_native},
                        {"angle_control", report.passed_angle_control}};
    result["surface_count"] = report.surface_count;
    result["facet_count"] = report.facet_count;
    result["zero_area_facets"] = report.zero_area_facets;
    result["normal_surfaces"] = report.normal_surfaces;
    result["normal_flipped_facets"] = report.normal_flipped_facets;
    result["stitched_triangles"] = report.stitched_triangles;
    result["inverted_stitch_facets"] = report.inverted_stitch_facets;
    result["winding_flipped_facets"] = report.winding_flipped_facets;
    result["winding_conflicts"] = report.winding_conflicts;
    result["signed_volume_mm3"] = report.signed_volume_mm3;
    result["global_flipped"] = report.global_flipped;
    result["deviation_requested"] = report.deviation_requested;
    result["deviation_samples"] = report.deviation_samples;
    result["deviation_failed"] = report.deviation_failed;
    result["deviation_max_mm"] = report.deviation_max_mm;
    result["deviation_mean_mm"] = report.deviation_mean_mm;
    result["deviation_p99_mm"] = report.deviation_p99_mm;
    result["deviation_vertex_samples"] = report.deviation_vertex_samples;
    result["deviation_vertex_max_mm"] = report.deviation_vertex_max_mm;
    result["deviation_worst_surface_id"] = report.deviation_worst_surface_id;
    result["deviation_worst_point"] = {report.deviation_worst_point[0],
                                       report.deviation_worst_point[1],
                                       report.deviation_worst_point[2]};
    // Parameter-space refinement of surfaces the SDK tessellated coarser than
    // the requested chord height (see native/stl_export.h).
    result["refine"] = {{"enabled", report.refine_enabled},
                        {"target_native", report.refine_target_native},
                        {"surfaces", report.refined_surfaces},
                        {"input_facets", report.refine_input_facets},
                        {"output_facets", report.refine_output_facets},
                        {"created_vertices", report.refine_created_vertices},
                        {"pinned_triangles", report.refine_pinned_triangles},
                        {"rejected_edges", report.refine_rejected_edges},
                        {"skipped_uv_surfaces", report.refine_skipped_uv},
                        {"skipped_uv_query", report.refine_skipped_uv_query},
                        {"skipped_uv_mismatch", report.refine_skipped_uv_mismatch},
                        {"skipped_normals", report.refine_skipped_normals},
                        {"uv_max_mismatch", report.refine_uv_max_mismatch},
                        {"max_estimated_sag", report.refine_max_estimated_sag},
                        {"limited_surfaces", report.refine_limited_surfaces},
                        {"zero_area_facets", report.refine_zero_area_facets},
                        {"max_level", report.refine_max_level},
                        {"stop_reason", report.refine_stop_reason},
                        {"remaining_candidates", report.refine_remaining_candidates}};
    J surface_facets = J::array();
    for (const auto &entry : report.surface_facets)
        surface_facets.push_back({{"surface_id", entry.first}, {"facets", entry.second}});
    result["surface_facets"] = surface_facets;
    J refine_shares = J::array();
    for (const auto &entry : report.refine_shares)
        refine_shares.push_back({{"surface_id", static_cast<int>(entry[0])},
                                 {"area_weight", entry[1]},
                                 {"vertices_spent", static_cast<std::uint64_t>(entry[2])},
                                 {"vertices_drawn", static_cast<std::uint64_t>(entry[3])}});
    result["refine_shares"] = refine_shares;
    result["failed_surface_id"] = report.failed_surface_id;
    result["failed_facet_index"] = report.failed_facet_index;
    if (!report.failed_indices.empty())
        result["failed_indices"] = report.failed_indices;
    if (!report.failed_stage.empty())
        result["failed_stage"] = report.failed_stage;
    result["failed_code"] = static_cast<int>(report.failed_code);
    result["staging_file_written"] = report.staging_file_written;
    result["published"] = report.published;
    result["success"] = report.success;
    if (!report.error.empty())
        result["error"] = report.error;
    if (!report.file_error.empty())
        result["file_error"] = report.file_error;
    result["file"] = {{"facet_count", report.file.facet_count},
                      {"bytes", report.file.bytes},
                      {"min", report.file.min},
                      {"max", report.file.max}};
    return result;
}

// BUG-130: official file export or the bounded per-surface candidate. Creo
// writes the official file itself; the per-surface path only borrows one
// surface at a time and streams its facets, so the worker never walks the
// nested ProSurfaceTessellationData array that crashed the old path.
J write_stl(ProMdl model, const std::wstring &destination, const StlExportOptions &options) {
    const char *legacy_probe = std::getenv("CREO_MCP_STL_LEGACY_TESSELLATE");
    if (legacy_probe && *legacy_probe == '1') {
        log("STL_LEGACY_PROBE=1\n");
        write_stl_tessellated(destination);
        return {{"method", "ProPartTessellate legacy diagnostic"}, {"success", true}};
    }
    const InspectionLengthUnits units = inspect_length_units(model);
    const MillimeterScale scale = length_scale_to_mm(model, units);
    log("STL_EXPORT_PARAMS requested_chord_mm=%g requested_angle=%g scale_known=%d scale=%g\n",
        options.chord_height_mm, options.angle_control, scale.known ? 1 : 0, scale.scale);
    const std::wstring staging_name =
        L"stl_" + std::to_wstring(generated_identity_index()) + L".stl";
    StlExportOptions effective = options;
    effective.progress = [](const char *name) { generic_substage(name); };
    // Diagnostic quality override for deviation studies; the public export
    // operation still requests the fixed default.
    const char *chord_probe = std::getenv("CREO_MCP_STL_CHORD_MM");
    if (chord_probe && *chord_probe) {
        const double value = std::strtod(chord_probe, nullptr);
        if (std::isfinite(value) && value > 0.0) {
            effective.chord_height_mm = value;
            log("STL_EXPORT_CHORD_OVERRIDE=%g\n", value);
        }
    }
    const char *angle_probe = std::getenv("CREO_MCP_STL_ANGLE");
    if (angle_probe && *angle_probe) {
        const double value = std::strtod(angle_probe, nullptr);
        if (std::isfinite(value) && value >= 0.0 && value <= 1.0) {
            effective.angle_control = value;
            log("STL_EXPORT_ANGLE_OVERRIDE=%g\n", value);
        }
    }
    // Diagnostic gate for the parameter-space refinement; the public export
    // still uses the built-in defaults.
    const char *refine_min_probe = std::getenv("CREO_MCP_STL_REFINE_MIN");
    if (refine_min_probe && *refine_min_probe) {
        const double value = std::strtod(refine_min_probe, nullptr);
        if (std::isfinite(value) && value >= 0.0) {
            effective.refine_min_facets = static_cast<std::uint64_t>(value);
            log("STL_EXPORT_REFINE_MIN_OVERRIDE=%g\n", value);
        }
    }
    const char *refine_max_probe = std::getenv("CREO_MCP_STL_REFINE_MAX");
    if (refine_max_probe && *refine_max_probe) {
        const double value = std::strtod(refine_max_probe, nullptr);
        if (std::isfinite(value) && value >= 1.0) {
            effective.refine_max_output_facets = static_cast<std::uint64_t>(value);
            log("STL_EXPORT_REFINE_MAX_OVERRIDE=%g\n", value);
        }
    }
    const char *refine_rounds_probe = std::getenv("CREO_MCP_STL_REFINE_ROUNDS");
    if (refine_rounds_probe && *refine_rounds_probe) {
        const double value = std::strtod(refine_rounds_probe, nullptr);
        if (std::isfinite(value) && value >= 0.0 && value <= 16.0) {
            effective.refine_max_rounds = static_cast<int>(value);
            log("STL_EXPORT_REFINE_ROUNDS_OVERRIDE=%g\n", value);
        }
    }
    const char *refine_vertices_probe = std::getenv("CREO_MCP_STL_REFINE_VERTICES");
    if (refine_vertices_probe && *refine_vertices_probe) {
        const double value = std::strtod(refine_vertices_probe, nullptr);
        if (std::isfinite(value) && value >= 0.0) {
            effective.refine_max_new_vertices = static_cast<std::uint64_t>(value);
            log("STL_EXPORT_REFINE_VERTICES_OVERRIDE=%g\n", value);
        }
    }
    const char *trace_probe = std::getenv("CREO_MCP_STL_TRACE");
    if (trace_probe && *trace_probe == '1')
        stl_surface_detail::trace_hook = [](const char *text) { log("STL_TRACE %s\n", text); };
    const char *official_probe = std::getenv("CREO_MCP_STL_OFFICIAL_FILE");
    if (official_probe && *official_probe == '1')
        effective.method = StlExportMethod::official_file;
    J result;
    std::string failure;
    if (effective.method == StlExportMethod::per_surface) {
        log("STL_EXPORT_METHOD=per_surface\n");
        const StlPerSurfaceReport report =
            write_stl_per_surface(model, std::filesystem::path(destination),
                                  std::filesystem::path(generic_job + L"\\staging"), staging_name,
                                  effective, scale.known ? scale.scale : 0.0);
        result = stl_per_surface_report_json(report);
        if (!report.success) {
            failure = "STL export failed";
            if (!report.error.empty())
                failure += ": " + report.error;
            else if (!report.file_error.empty())
                failure += " during file validation: " + report.file_error;
            else
                failure += " at " + report.failed_stage + " (code " +
                           std::to_string(static_cast<int>(report.failed_code)) + ")";
        } else {
            log("STL_EXPORT_END facets=%llu bytes=%llu surfaces=%llu\n",
                static_cast<unsigned long long>(report.file.facet_count),
                static_cast<unsigned long long>(report.file.bytes),
                static_cast<unsigned long long>(report.surface_count));
        }
    } else {
        log("STL_EXPORT_METHOD=official_file\n");
        const StlExportReport report =
            write_stl_file(model, std::filesystem::path(destination),
                           std::filesystem::path(generic_job + L"\\staging"), staging_name,
                           effective, scale.known ? scale.scale : 0.0);
        result = stl_export_report_json(report);
        if (!report.success) {
            failure = "STL export failed";
            if (!report.error.empty())
                failure += ": " + report.error;
            else if (!report.file_error.empty())
                failure += " during file validation: " + report.file_error;
            else
                failure += " with code " + std::to_string(static_cast<int>(report.api_code));
        } else {
            log("STL_EXPORT_END facets=%llu bytes=%llu\n",
                static_cast<unsigned long long>(report.file.facet_count),
                static_cast<unsigned long long>(report.file.bytes));
        }
    }
    result["length_unit"] = length_unit_json(units, scale);
    log("STL_EXPORT_REPORT=%s\n", result.dump().c_str());
    if (!failure.empty()) {
        stage_operation_result({{"stl_export", result}});
        throw std::runtime_error(failure);
    }
    return result;
}
