// semantic_geom_resolver.cpp - Geometric semantic resolver for ProGeomitem entities.
#include "pch.h"
#include "semantic_geom_resolver.h"
#include "generic_api.h"
#include <ProCurve.h>
#include <ProEdge.h>
#include <limits>
#include <set>

namespace creo_mcp::semantic {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr size_t kMaxCandidateDiagnostics = 8;

struct BBox {
    V lo = {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
            std::numeric_limits<double>::infinity()};
    V hi = {-std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(),
            -std::numeric_limits<double>::infinity()};
    bool valid = false;

    void include(const V &p) {
        for (int i = 0; i < 3; ++i) {
            if (p[i] < lo[i])
                lo[i] = p[i];
            if (p[i] > hi[i])
                hi[i] = p[i];
        }
        valid = true;
    }
};

bool parse_vec3(const J &node, V &out) {
    if (!node.is_array() || node.size() != 3)
        return false;
    for (int i = 0; i < 3; ++i) {
        if (!node[i].is_number())
            return false;
        double v = node[i].get<double>();
        if (!std::isfinite(v))
            return false;
        out[i] = v;
    }
    return true;
}

bool normalize_vec3(const V &in, V &out) {
    const double n = std::sqrt(in[0] * in[0] + in[1] * in[1] + in[2] * in[2]);
    if (!std::isfinite(n) || n < 1e-12)
        return false;
    out = {in[0] / n, in[1] / n, in[2] / n};
    return true;
}

double dot3(const V &a, const V &b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

bool parse_bbox(const J &node, BBox &out) {
    if (!node.is_object() || !node.contains("min") || !node.contains("max"))
        return false;
    V lo{}, hi{};
    if (!parse_vec3(node["min"], lo) || !parse_vec3(node["max"], hi))
        return false;
    for (int i = 0; i < 3; ++i) {
        if (lo[i] > hi[i])
            return false;
    }
    out.lo = lo;
    out.hi = hi;
    out.valid = true;
    return true;
}

bool bbox_satisfies(const BBox &actual, const BBox &expected, const std::string &mode, double tol) {
    if (!actual.valid || !expected.valid)
        return false;
    if (mode == "match") {
        for (int i = 0; i < 3; ++i) {
            if (std::fabs(actual.lo[i] - expected.lo[i]) > tol ||
                std::fabs(actual.hi[i] - expected.hi[i]) > tol)
                return false;
        }
        return true;
    }
    // Default "contains": actual entity bbox lies inside expected bbox expanded by tol.
    for (int i = 0; i < 3; ++i) {
        if (actual.lo[i] < expected.lo[i] - tol || actual.hi[i] > expected.hi[i] + tol)
            return false;
    }
    return true;
}

bool normal_matches(const V &actual_unit, const V &expected_unit, bool undirected, double cos_min) {
    const double d = dot3(actual_unit, expected_unit);
    return undirected ? (std::fabs(d) >= cos_min) : (d >= cos_min);
}

// Multiset comparison of adjacent normals (mirrors durable_reference._normals_equal):
// preserves duplicate normals so split faces cannot collapse into one.
bool adjacent_normals_match(const std::vector<V> &actual, const std::vector<V> &expected,
                            bool undirected, double cos_min) {
    if (actual.size() != expected.size())
        return false;
    std::vector<bool> used(actual.size(), false);
    for (const V &exp_n : expected) {
        bool found = false;
        for (size_t i = 0; i < actual.size(); ++i) {
            if (!used[i] && normal_matches(actual[i], exp_n, undirected, cos_min)) {
                used[i] = true;
                found = true;
                break;
            }
        }
        if (!found)
            return false;
    }
    return true;
}

bool parse_adjacent_normals(const J &selector, std::vector<V> &out, std::string &err) {
    if (!selector.contains("adjacent_normals"))
        return true;
    const J &arr = selector["adjacent_normals"];
    if (!arr.is_array() || arr.empty()) {
        err = "semantic_ref.adjacent_normals must be a non-empty array of [nx,ny,nz] vectors";
        return false;
    }
    for (size_t i = 0; i < arr.size(); ++i) {
        V raw{}, unit{};
        if (!parse_vec3(arr[i], raw) || !normalize_vec3(raw, unit)) {
            err = "semantic_ref.adjacent_normals[" + std::to_string(i) +
                  "] must be a non-zero 3D vector";
            return false;
        }
        out.push_back(unit);
    }
    return true;
}

bool parse_length_bounds(const J &selector, bool &has_length, double &min_len, double &max_len,
                         std::string &err) {
    has_length = false;
    if (selector.contains("length_mm")) {
        if (!selector["length_mm"].is_number()) {
            err = "semantic_ref.length_mm must be a finite positive number";
            return false;
        }
        const double target_len = selector["length_mm"].get<double>();
        const double tol =
            selector.value("length_tolerance_mm", selector.value("tolerance_mm", 0.05));
        if (!std::isfinite(target_len) || target_len <= 0 || !std::isfinite(tol) || tol < 0) {
            err = "semantic_ref.length_mm must be > 0 with nonnegative length_tolerance_mm";
            return false;
        }
        min_len = std::max(0.0, target_len - tol);
        max_len = target_len + tol;
        has_length = true;
    }
    if (selector.contains("length_range_mm")) {
        const J &rng = selector["length_range_mm"];
        if (!rng.is_array() || rng.size() != 2 || !rng[0].is_number() || !rng[1].is_number()) {
            err = "semantic_ref.length_range_mm must be [min_mm, max_mm]";
            return false;
        }
        const double lo = rng[0].get<double>();
        const double hi = rng[1].get<double>();
        if (!std::isfinite(lo) || !std::isfinite(hi) || lo < 0 || lo > hi) {
            err = "semantic_ref.length_range_mm requires 0 <= min_mm <= max_mm";
            return false;
        }
        if (has_length) {
            min_len = std::max(min_len, lo);
            max_len = std::min(max_len, hi);
        } else {
            min_len = lo;
            max_len = hi;
            has_length = true;
        }
    }
    return true;
}

struct CurveCollectCtx {
    std::set<int> ids;
};

ProError collect_curve_geom_cb(ProGeomitem *item, ProError status, ProAppData data) {
    if (status != PRO_TK_NO_ERROR || !item || !data)
        return PRO_TK_NO_ERROR;
    auto *ctx = static_cast<CurveCollectCtx *>(data);
    ctx->ids.insert(item->id);
    return PRO_TK_NO_ERROR;
}

ProError collect_feat_curves_cb(ProFeature *feat, ProError status, ProAppData data) {
    if (status != PRO_TK_NO_ERROR || !feat || !data)
        return PRO_TK_NO_ERROR;
    ProFeatureGeomitemVisit(feat, PRO_CURVE, collect_curve_geom_cb, nullptr, data);
    return PRO_TK_NO_ERROR;
}

bool eval_curve_geometry(ProSolid solid, int curve_id, double mm_scale, BBox &bbox_mm,
                         double &length_mm) {
    ProCurve curve = nullptr;
    if (ProCurveInit(solid, curve_id, &curve) != PRO_TK_NO_ERROR || !curve)
        return false;
    double raw_len = 0.0;
    if (ProCurveLengthEval(curve, &raw_len) != PRO_TK_NO_ERROR || !std::isfinite(raw_len) ||
        raw_len <= 0.0)
        return false;
    length_mm = raw_len * mm_scale;
    BBox box;
    constexpr int kSamples = 9;
    for (int i = 0; i < kSamples; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(kSamples - 1);
        ProVector pt = {}, deriv1 = {}, deriv2 = {};
        if (ProCurveXyzdataEval(curve, t, pt, deriv1, deriv2) == PRO_TK_NO_ERROR) {
            box.include({pt[0] * mm_scale, pt[1] * mm_scale, pt[2] * mm_scale});
        }
    }
    bbox_mm = box;
    return box.valid;
}

} // namespace

SemanticResolveOutcome resolve_semantic_geomitem(const J &selector, const J &inspection_state,
                                                 ProSolid solid, double mm_scale) {
    SemanticResolveOutcome out;
    if (!selector.is_object() || !selector.contains("target") || !selector["target"].is_string()) {
        out.error = "semantic_ref requires target ('surface' | 'edge' | 'curve')";
        out.diagnostic = {{"status", "UNRESOLVED"}, {"reason", out.error}};
        return out;
    }
    out.target = selector["target"].get<std::string>();
    if (out.target != "surface" && out.target != "edge" && out.target != "curve") {
        out.error = "semantic_ref.target must be 'surface', 'edge', or 'curve'";
        out.diagnostic = {{"status", "UNRESOLVED"}, {"reason", out.error}};
        return out;
    }

    const double tol_mm = selector.value("tolerance_mm", 0.05);
    const double normal_tol_deg = selector.value("normal_tolerance_deg", 1.0);
    const std::string normal_mode = selector.value("normal_mode", "directed");
    const bool undirected_normal = (normal_mode == "undirected");
    const double cos_min = std::cos(normal_tol_deg * kPi / 180.0);
    const std::string bbox_mode = selector.value("bbox_mode", "contains");

    bool has_bbox = false;
    BBox expected_bbox;
    if (selector.contains("bbox_mm")) {
        if (!parse_bbox(selector["bbox_mm"], expected_bbox)) {
            out.error = "semantic_ref.bbox_mm requires {min:[x,y,z], max:[x,y,z]} with min <= max";
            out.diagnostic = {{"status", "UNRESOLVED"}, {"reason", out.error}};
            return out;
        }
        has_bbox = true;
    }

    bool has_normal = false;
    V expected_normal{};
    if (selector.contains("normal")) {
        V raw{};
        if (!parse_vec3(selector["normal"], raw) || !normalize_vec3(raw, expected_normal)) {
            out.error = "semantic_ref.normal must be a non-zero [nx,ny,nz] vector";
            out.diagnostic = {{"status", "UNRESOLVED"}, {"reason", out.error}};
            return out;
        }
        has_normal = true;
    }

    std::vector<V> expected_adj_normals;
    std::string parse_err;
    if (!parse_adjacent_normals(selector, expected_adj_normals, parse_err)) {
        out.error = parse_err;
        out.diagnostic = {{"status", "UNRESOLVED"}, {"reason", out.error}};
        return out;
    }

    bool has_length = false;
    double min_len = 0.0, max_len = 0.0;
    if (!parse_length_bounds(selector, has_length, min_len, max_len, parse_err)) {
        out.error = parse_err;
        out.diagnostic = {{"status", "UNRESOLVED"}, {"reason", out.error}};
        return out;
    }

    bool has_area = false;
    double min_area = 0.0, max_area = 0.0;
    if (selector.contains("area_range_mm2")) {
        const J &rng = selector["area_range_mm2"];
        if (!rng.is_array() || rng.size() != 2 || !rng[0].is_number() || !rng[1].is_number() ||
            rng[0].get<double>() < 0.0 || rng[0].get<double>() > rng[1].get<double>()) {
            out.error =
                "semantic_ref.area_range_mm2 requires [min_mm2, max_mm2] with 0 <= min <= max";
            out.diagnostic = {{"status", "UNRESOLVED"}, {"reason", out.error}};
            return out;
        }
        min_area = rng[0].get<double>();
        max_area = rng[1].get<double>();
        has_area = true;
    }

    if (!has_bbox && !has_normal && expected_adj_normals.empty() && !has_length && !has_area) {
        out.error = "semantic_ref requires at least one geometric constraint (bbox_mm, normal, "
                    "adjacent_normals, length_mm/length_range_mm, or area_range_mm2)";
        out.diagnostic = {{"status", "UNRESOLVED"}, {"reason", out.error}};
        return out;
    }

    // Build surface normal map for adjacent-normal verification (both surface and edge targets).
    std::map<int, V> surface_normals;
    if (inspection_state.contains("surfaces") && inspection_state["surfaces"].is_array()) {
        for (const auto &s : inspection_state["surfaces"]) {
            if (!s.contains("id") || !s["id"].is_number_integer() || !s.contains("normal"))
                continue;
            V raw{}, unit{};
            if (parse_vec3(s["normal"], raw) && normalize_vec3(raw, unit))
                surface_normals[s["id"].get<int>()] = unit;
        }
    }

    // Build surface adjacency map from edges[].adjacent_surfaces.
    std::map<int, std::set<int>> surface_adj_ids;
    if (inspection_state.contains("edges") && inspection_state["edges"].is_array()) {
        for (const auto &e : inspection_state["edges"]) {
            if (!e.contains("adjacent_surfaces") || !e["adjacent_surfaces"].is_array())
                continue;
            std::vector<int> sids;
            for (const auto &sid : e["adjacent_surfaces"])
                if (sid.is_number_integer())
                    sids.push_back(sid.get<int>());
            for (size_t i = 0; i < sids.size(); ++i)
                for (size_t j = 0; j < sids.size(); ++j)
                    if (sids[i] != sids[j])
                        surface_adj_ids[sids[i]].insert(sids[j]);
        }
    }

    std::vector<int> matched_ids;
    J candidate_diags = J::array();

    if (out.target == "surface") {
        out.geom_type = PRO_SURFACE;
        const J &surfaces =
            inspection_state.contains("surfaces") && inspection_state["surfaces"].is_array()
                ? inspection_state["surfaces"]
                : J::array();
        for (const auto &s : surfaces) {
            if (!s.contains("id") || !s["id"].is_number_integer())
                continue;
            const int id = s["id"].get<int>();
            J reasons = J::array();

            if (has_bbox) {
                BBox actual_box;
                if (s.contains("bbox") && s["bbox"].is_array() && s["bbox"].size() == 2) {
                    V lo{}, hi{};
                    if (parse_vec3(s["bbox"][0], lo) && parse_vec3(s["bbox"][1], hi)) {
                        actual_box.include({lo[0] * mm_scale, lo[1] * mm_scale, lo[2] * mm_scale});
                        actual_box.include({hi[0] * mm_scale, hi[1] * mm_scale, hi[2] * mm_scale});
                    }
                }
                if (!bbox_satisfies(actual_box, expected_bbox, bbox_mode, tol_mm))
                    reasons.push_back("bbox_mismatch");
            }
            if (has_normal) {
                auto it = surface_normals.find(id);
                if (it == surface_normals.end() ||
                    !normal_matches(it->second, expected_normal, undirected_normal, cos_min))
                    reasons.push_back("normal_mismatch");
            }
            if (has_area) {
                const double area = s.value("area_mm2", -1.0);
                if (!std::isfinite(area) || area < min_area - 1e-6 || area > max_area + 1e-6)
                    reasons.push_back("area_mismatch");
            }
            if (!expected_adj_normals.empty()) {
                std::vector<V> actual_adj;
                auto it = surface_adj_ids.find(id);
                if (it != surface_adj_ids.end()) {
                    for (int neighbor_id : it->second) {
                        auto nit = surface_normals.find(neighbor_id);
                        if (nit != surface_normals.end())
                            actual_adj.push_back(nit->second);
                    }
                }
                if (!adjacent_normals_match(actual_adj, expected_adj_normals, undirected_normal,
                                            cos_min))
                    reasons.push_back("adjacent_normals_mismatch");
            }

            if (reasons.empty()) {
                matched_ids.push_back(id);
                if (candidate_diags.size() < kMaxCandidateDiagnostics)
                    candidate_diags.push_back(
                        {{"id", id}, {"matched", true}, {"reasons", J::array()}});
            } else if (candidate_diags.size() < kMaxCandidateDiagnostics && reasons.size() <= 1) {
                candidate_diags.push_back({{"id", id}, {"matched", false}, {"reasons", reasons}});
            }
        }
    } else if (out.target == "edge") {
        out.geom_type = PRO_EDGE;
        const J &edges = inspection_state.contains("edges") && inspection_state["edges"].is_array()
                             ? inspection_state["edges"]
                             : J::array();
        for (const auto &e : edges) {
            if (!e.contains("id") || !e["id"].is_number_integer())
                continue;
            const int id = e["id"].get<int>();
            J reasons = J::array();

            if (has_bbox) {
                BBox actual_box;
                for (const char *pt_key : {"start", "end", "mid"}) {
                    if (e.contains(pt_key)) {
                        V pt{};
                        if (parse_vec3(e[pt_key], pt))
                            actual_box.include(
                                {pt[0] * mm_scale, pt[1] * mm_scale, pt[2] * mm_scale});
                    }
                }
                if (!bbox_satisfies(actual_box, expected_bbox, bbox_mode, tol_mm))
                    reasons.push_back("bbox_mismatch");
            }
            if (has_length) {
                double edge_len = e.value("length_mm", -1.0);
                if (edge_len <= 0.0 && solid != nullptr) {
                    ProEdge pe = nullptr;
                    double raw_len = 0.0;
                    if (ProEdgeInit(solid, id, &pe) == PRO_TK_NO_ERROR &&
                        ProEdgeLengthEval(pe, &raw_len) == PRO_TK_NO_ERROR &&
                        std::isfinite(raw_len) && raw_len > 0.0) {
                        edge_len = raw_len * mm_scale;
                    }
                }
                if (!std::isfinite(edge_len) || edge_len < min_len || edge_len > max_len)
                    reasons.push_back("length_mismatch");
            }
            if (!expected_adj_normals.empty()) {
                std::vector<V> actual_adj;
                if (e.contains("adjacent_surfaces") && e["adjacent_surfaces"].is_array()) {
                    for (const auto &sid : e["adjacent_surfaces"]) {
                        if (sid.is_number_integer()) {
                            auto nit = surface_normals.find(sid.get<int>());
                            if (nit != surface_normals.end())
                                actual_adj.push_back(nit->second);
                        }
                    }
                }
                if (!adjacent_normals_match(actual_adj, expected_adj_normals, undirected_normal,
                                            cos_min))
                    reasons.push_back("adjacent_normals_mismatch");
            }
            if (has_normal) {
                // For edges, optional "normal" acts as undirected tangent direction for straight
                // edges.
                V start{}, end{};
                if (e.contains("start") && e.contains("end") && parse_vec3(e["start"], start) &&
                    parse_vec3(e["end"], end)) {
                    V dir = {end[0] - start[0], end[1] - start[1], end[2] - start[2]};
                    V unit{};
                    if (!normalize_vec3(dir, unit) ||
                        !normal_matches(unit, expected_normal, true, cos_min))
                        reasons.push_back("direction_mismatch");
                } else {
                    reasons.push_back("direction_unavailable");
                }
            }

            if (reasons.empty()) {
                matched_ids.push_back(id);
                if (candidate_diags.size() < kMaxCandidateDiagnostics)
                    candidate_diags.push_back(
                        {{"id", id}, {"matched", true}, {"reasons", J::array()}});
            } else if (candidate_diags.size() < kMaxCandidateDiagnostics && reasons.size() <= 1) {
                candidate_diags.push_back({{"id", id}, {"matched", false}, {"reasons", reasons}});
            }
        }
    } else {
        // target == "curve"
        out.geom_type = PRO_CURVE;
        CurveCollectCtx ctx;
        if (solid != nullptr)
            ProSolidFeatVisit(solid, collect_feat_curves_cb, nullptr, &ctx);
        for (int cid : ctx.ids) {
            BBox actual_box;
            double curve_len = 0.0;
            if (!eval_curve_geometry(solid, cid, mm_scale, actual_box, curve_len))
                continue;
            J reasons = J::array();
            if (has_bbox && !bbox_satisfies(actual_box, expected_bbox, bbox_mode, tol_mm))
                reasons.push_back("bbox_mismatch");
            if (has_length && (curve_len < min_len || curve_len > max_len))
                reasons.push_back("length_mismatch");
            if (reasons.empty()) {
                matched_ids.push_back(cid);
                if (candidate_diags.size() < kMaxCandidateDiagnostics)
                    candidate_diags.push_back({{"id", cid},
                                               {"matched", true},
                                               {"length_mm", curve_len},
                                               {"reasons", J::array()}});
            } else if (candidate_diags.size() < kMaxCandidateDiagnostics && reasons.size() <= 1) {
                candidate_diags.push_back({{"id", cid},
                                           {"matched", false},
                                           {"length_mm", curve_len},
                                           {"reasons", reasons}});
            }
        }
    }

    if (matched_ids.size() == 1) {
        out.status = "RESOLVED";
        out.matched_id = matched_ids[0];
        out.diagnostic = {{"status", "RESOLVED"},
                          {"target", out.target},
                          {"matched_id", out.matched_id},
                          {"match_count", 1},
                          {"candidates", candidate_diags}};
        return out;
    }

    if (matched_ids.size() > 1) {
        out.status = "AMBIGUOUS";
        out.error = "semantic_ref (" + out.target + ") is AMBIGUOUS: matched " +
                    std::to_string(matched_ids.size()) +
                    " ProGeomitem candidates; add tighter bbox_mm, normal, adjacent_normals, or "
                    "length_mm constraints (never picks first candidate by index)";
        out.diagnostic = {{"status", "AMBIGUOUS"},
                          {"target", out.target},
                          {"match_count", matched_ids.size()},
                          {"matched_ids", matched_ids},
                          {"candidates", candidate_diags}};
        return out;
    }

    out.status = "UNRESOLVED";
    out.error = "semantic_ref (" + out.target +
                ") is UNRESOLVED: no ProGeomitem satisfied all geometric constraints";
    out.diagnostic = {{"status", "UNRESOLVED"},
                      {"target", out.target},
                      {"match_count", 0},
                      {"candidates", candidate_diags}};
    return out;
}

} // namespace creo_mcp::semantic
