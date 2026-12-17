// v2_exec.cpp - Fast write transaction executor (v2_exec_plan):
// Reuses battle-tested Pro/TOOLKIT feature kernels via execute_operation(),
// bridges Selector v2 against in-memory ModelTopologyCache, enforces create anti-overwrite
// and template cleanup, and verifies save+reload via lightweight geometry fingerprint (<2s).
#include "pch.h"
#include "v2_context.h"
#include "generic_internal.h"
#include "operation_guard.h"
#include "preview.h"
#include <ProDimension.h>
#include <ProFlexMirror.h>
#include <ProFlxmdlOpts.h>
#include <ProIntfimport.h>
#include <ProRemoveBody.h>
#include <ProReplace.h>
#include <ProSplitBody.h>

#include <cmath>
#include <filesystem>

namespace creov2 {

namespace {

DaemonSessionState *g_active_v2_session = nullptr;

// Helper to detect external import format from extension or explicit format string.
ProIntfImportType parse_intf_import_type(const std::string &path_str, const std::string &fmt) {
    std::string f = fmt;
    std::transform(f.begin(), f.end(), f.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (f.empty()) {
        std::filesystem::path p(wide(path_str));
        std::string ext = utf8(p.extension().wstring());
        std::transform(ext.begin(), ext.end(), ext.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (ext == ".stp" || ext == ".step")
            f = "step";
        else if (ext == ".igs" || ext == ".iges")
            f = "iges";
        else if (ext == ".x_t" || ext == ".x_b" || ext == ".xmt_txt" || ext == ".xmt_bin")
            f = "parasolid";
        else if (ext == ".stl")
            f = "stl";
        else if (ext == ".3mf")
            f = "3mf";
    }
    if (f == "step" || f == "stp")
        return PRO_INTF_IMPORT_STEP;
    if (f == "iges" || f == "igs")
        return PRO_INTF_IMPORT_IGES;
    if (f == "parasolid" || f == "x_t" || f == "x_b")
        return PRO_INTF_IMPORT_PARASOLID;
    if (f == "stl")
        return PRO_INTF_IMPORT_STL;
    if (f == "3mf")
        return PRO_INTF_IMPORT_3MF;
    return PRO_INTF_IMPORT_NONE;
}

struct SelectorFailure : public std::runtime_error {
    std::string code; // SELECTOR_AMBIGUOUS | SELECTOR_NOT_FOUND
    J candidates;
    std::string fix_hint;

    SelectorFailure(std::string c, std::string msg, J cand, std::string hint)
        : std::runtime_error(std::move(msg)),
          code(std::move(c)),
          candidates(std::move(cand)),
          fix_hint(std::move(hint)) {
    }
};

struct ScopedLegacyReset {
    ScopedLegacyReset() {
        board_log = nullptr;
        reset_generic_job_state();
    }
    ~ScopedLegacyReset() {
        board_log = nullptr;
        reset_generic_job_state();
    }
};

// Map user-friendly datum plane names ("TOP", "FRONT", "RIGHT", "XY", "XZ", "YZ")
// to canonical native sketch plane string ("XY", "XZ", "YZ") under Z-up CAD convention:
//   XY / TOP   -> "XY" (normal +Z)
//   XZ / FRONT -> "XZ" (normal -Y)
//   YZ / RIGHT -> "YZ" (normal +X)
std::string canonical_plane_str(const std::string &raw) {
    std::string up = raw;
    std::transform(up.begin(), up.end(), up.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    if (up == "XY" || up == "TOP")
        return "XY";
    if (up == "XZ" || up == "FRONT")
        return "XZ";
    if (up == "YZ" || up == "RIGHT")
        return "YZ";
    return up;
}

// Return canonical pull axis datum reference from a pull_dir 3-vector or plane name.
J pull_dir_to_datum_ref(const J &op) {
    if (op.contains("neutral_plane") && op["neutral_plane"].is_object())
        return op["neutral_plane"];
    if (op.contains("pull_dir") && op["pull_dir"].is_array() && op["pull_dir"].size() == 3) {
        double vx = std::fabs(op["pull_dir"][0].get<double>());
        double vy = std::fabs(op["pull_dir"][1].get<double>());
        double vz = std::fabs(op["pull_dir"][2].get<double>());
        std::string axis = "z";
        if (vx >= vy && vx >= vz)
            axis = "x";
        else if (vy >= vx && vy >= vz)
            axis = "y";
        return J{{"kind", "datum_plane"}, {"axis", axis}};
    }
    if (op.contains("plane") && op["plane"].is_string()) {
        std::string p = canonical_plane_str(op["plane"].get<std::string>());
        std::string axis = (p == "YZ") ? "x" : (p == "XZ") ? "y" : "z";
        return J{{"kind", "datum_plane"}, {"axis", axis}};
    }
    return J{{"kind", "datum_plane"}, {"axis", "z"}};
}

// Resolve a Selector v2 object (or bare {id, at_revision}) against current `board`
// using the fast in-memory ModelTopologyCache. Returns native ref dicts [{kind, id}, ...].
J resolve_selector_v2(DaemonSessionState &session, ProMdl mdl, const J &sel,
                      const std::string &default_select = "face") {
    if (!sel.is_object())
        throw std::runtime_error("Selector must be a JSON object");

    // Pass through already-native ref {kind: "surface"|"edge"|"datum_plane", ...}
    if (sel.contains("kind") && !sel.contains("select"))
        return J::array({sel});

    // Bare ID fast-path {id: N, at_revision: R}
    if (sel.contains("id") && sel["id"].is_number_integer() && !sel.contains("select")) {
        std::string kind = (default_select == "edge") ? "edge" : "surface";
        return J::array({J{{"kind", kind}, {"id", sel["id"].get<int>()}}});
    }

    const std::string select_kind = sel.value("select", default_select);
    const J where = sel.contains("where") && sel["where"].is_object() ? sel["where"] : J::object();
    const std::string cardinality = sel.value("cardinality", "one");
    const int expected_count = sel.contains("expected_count") && sel["expected_count"].is_number_integer()
                                   ? sel["expected_count"].get<int>()
                                   : -1;

    // Resolve optional feature filter (@label -> feature_id via aliases, case-insensitive)
    int filter_feat_id = -1;
    std::string filter_feat_name;
    if (where.contains("feature") && where["feature"].is_string()) {
        std::string fref = where["feature"].get<std::string>();
        if (!fref.empty() && fref[0] == '@')
            fref = fref.substr(1);
        std::string fref_up = fref;
        std::transform(fref_up.begin(), fref_up.end(), fref_up.begin(),
                       [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
        const J *ae = alias_entry(fref);
        if (!ae && aliases.is_object()) {
            for (auto it = aliases.begin(); it != aliases.end(); ++it) {
                std::string k_up = it.key();
                std::transform(k_up.begin(), k_up.end(), k_up.begin(),
                               [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
                if (k_up == fref_up && it.value().is_object() &&
                    it.value().contains("feature_id")) {
                    ae = &it.value();
                    break;
                }
            }
        }
        if (ae && ae->contains("feature_id") && ae->at("feature_id").is_number_integer()) {
            filter_feat_id = ae->at("feature_id").get<int>();
        } else {
            filter_feat_name = fref_up;
        }
    }

    const std::string role = where.value("role", "");
    const std::string curve_type = where.value("curve_type", "");
    const double tol_mm = where.value("tol_mm", 0.05);
    const double tol_deg = where.value("tol_deg", 2.0);
    const double cos_tol = std::cos(tol_deg * 3.14159265358979323846 / 180.0);

    bool has_normal = where.contains("normal") && where["normal"].is_array() && where["normal"].size() == 3;
    double wn[3] = {0, 0, 0};
    if (has_normal) {
        for (int k = 0; k < 3; ++k) wn[k] = where["normal"][k].get<double>();
        double nl = std::sqrt(wn[0] * wn[0] + wn[1] * wn[1] + wn[2] * wn[2]);
        if (nl > 1e-9)
            for (int k = 0; k < 3; ++k) wn[k] /= nl;
    }

    bool has_point = where.contains("point") && where["point"].is_array() && where["point"].size() == 3;
    double wp[3] = {0, 0, 0};
    if (has_point) {
        for (int k = 0; k < 3; ++k) wp[k] = where["point"][k].get<double>();
    }

    bool has_bbox = where.contains("bbox") && where["bbox"].is_object() &&
                    where["bbox"].contains("min") && where["bbox"].contains("max");
    double bmin[3] = {}, bmax[3] = {};
    if (has_bbox) {
        for (int k = 0; k < 3; ++k) {
            bmin[k] = where["bbox"]["min"][k].get<double>() - tol_mm;
            bmax[k] = where["bbox"]["max"][k].get<double>() + tol_mm;
        }
    }

    bool has_radius = where.contains("radius_mm") && where["radius_mm"].is_number();
    double want_radius = has_radius ? where["radius_mm"].get<double>() : 0.0;

    // Parse area_mm2 (range [lo, hi] or scalar) for face selector
    bool has_area = false;
    double area_lo = 0.0, area_hi = 0.0;
    if (where.contains("area_mm2")) {
        const double area_tol = std::max(tol_mm, 0.05);
        if (where["area_mm2"].is_array() && where["area_mm2"].size() == 2) {
            has_area = true;
            area_lo = where["area_mm2"][0].get<double>() - area_tol;
            area_hi = where["area_mm2"][1].get<double>() + area_tol;
        } else if (where["area_mm2"].is_number()) {
            has_area = true;
            double v = where["area_mm2"].get<double>();
            area_lo = v - area_tol;
            area_hi = v + area_tol;
        }
    }

    // Parse length_mm (range [lo, hi] or scalar) for edge selector
    bool has_length = false;
    double len_lo = 0.0, len_hi = 0.0;
    if (where.contains("length_mm")) {
        if (where["length_mm"].is_array() && where["length_mm"].size() == 2) {
            has_length = true;
            len_lo = where["length_mm"][0].get<double>() - tol_mm;
            len_hi = where["length_mm"][1].get<double>() + tol_mm;
        } else if (where["length_mm"].is_number()) {
            has_length = true;
            double v = where["length_mm"].get<double>();
            len_lo = v - tol_mm;
            len_hi = v + tol_mm;
        }
    }

    // Parse adjacent_normals ([[nx,ny,nz], ...] or single [nx,ny,nz]) for edge selector
    std::vector<std::array<double, 3>> req_adj_normals;
    if (where.contains("adjacent_normals") && where["adjacent_normals"].is_array() &&
        !where["adjacent_normals"].empty()) {
        const J &an = where["adjacent_normals"];
        auto push_norm = [&](const J &v) {
            if (v.is_array() && v.size() == 3 && v[0].is_number() && v[1].is_number() &&
                v[2].is_number()) {
                std::array<double, 3> n = {v[0].get<double>(), v[1].get<double>(),
                                           v[2].get<double>()};
                double nl = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
                if (nl > 1e-9) {
                    n[0] /= nl;
                    n[1] /= nl;
                    n[2] /= nl;
                    req_adj_normals.push_back(n);
                }
            }
        };
        if (an[0].is_number())
            push_norm(an);
        else {
            for (const auto &item : an)
                push_norm(item);
        }
    }

    // Build / hit in-memory topology cache using 2-RPC model signature (prevents stale cache on dim/state edits!)
    const bool need_tess =
        (role == "inner" || role == "outer" || !filter_feat_name.empty() || has_point);
    const bool need_edges = (select_kind == "edge");
    const bool need_area = has_area;
    std::string light_key;
    uint64_t sig = compute_fast_model_sig(mdl);
    if (need_tess) {
        light_key = compute_fast_summary(mdl, &session).state_hash;
    } else {
        light_key = "sig_" + std::to_string(sig);
    }
    bool cache_hit = false;
    auto topo = get_or_build_topology(session, mdl, light_key, cache_hit, need_tess, need_edges,
                                      sig, nullptr, need_area);

    // Detect extrusion/pull axis for role=top|bottom|side (works on both XY->Z and XZ->Y sketches!)
    // Default model convention: if global_bbox spans Z, Z is up; if sketch was on XZ, check which axis matches.
    auto bbox_overlap = [&](const Aabb3 &b) {
        if (!has_bbox)
            return true;
        for (int k = 0; k < 3; ++k) {
            if (b.hi[k] < bmin[k] || b.lo[k] > bmax[k])
                return false;
        }
        return true;
    };

    // Build unified feature-ID filter set (handles both @alias feature_id and historical feature_name)
    const bool has_feat_filter = (filter_feat_id >= 0 || !filter_feat_name.empty());
    std::unordered_set<int> matched_feat_ids;
    if (filter_feat_id >= 0) {
        matched_feat_ids.insert(filter_feat_id);
    } else if (!filter_feat_name.empty()) {
        for (const auto &sf : topo->surfaces) {
            std::string up_fn = sf.feature_name;
            std::transform(up_fn.begin(), up_fn.end(), up_fn.begin(),
                           [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
            if (up_fn == filter_feat_name && sf.feature_id >= 0)
                matched_feat_ids.insert(sf.feature_id);
        }
    }

    auto surface_matches_feat = [&](const TopoSurface &sf) -> bool {
        if (!has_feat_filter)
            return true;
        if (!matched_feat_ids.empty())
            return matched_feat_ids.count(sf.feature_id) > 0;
        if (!filter_feat_name.empty()) {
            std::string up_fn = sf.feature_name;
            std::transform(up_fn.begin(), up_fn.end(), up_fn.begin(),
                           [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
            return up_fn == filter_feat_name;
        }
        return false;
    };

    auto edge_matches_feat = [&](const TopoEdge &te) -> bool {
        if (!has_feat_filter)
            return true;
        if (matched_feat_ids.empty())
            return false;
        return matched_feat_ids.count(te.feature_id) > 0 ||
               matched_feat_ids.count(te.adj_feat_ids[0]) > 0 ||
               matched_feat_ids.count(te.adj_feat_ids[1]) > 0;
    };

    // Determine primary height axis (default Z; fall back to Y if no Z-normal planar faces exist)
    int up_axis = 2;
    {
        bool feat_has_z = false, feat_has_y = false;
        bool model_has_z = false;
        for (const auto &sf : topo->surfaces) {
            if (sf.has_normal && std::fabs(sf.normal[2]) > 0.90)
                model_has_z = true;
            if (has_feat_filter && surface_matches_feat(sf) && sf.has_normal) {
                if (std::fabs(sf.normal[2]) > 0.70)
                    feat_has_z = true;
                if (std::fabs(sf.normal[1]) > 0.90)
                    feat_has_y = true;
            }
        }
        if (has_feat_filter && !feat_has_z && feat_has_y)
            up_axis = 1;
        else if (!model_has_z)
            up_axis = 1;
    }

    // Compute local reference bbox: when filtering by feature, anchor role=top|bottom to that
    // feature's own geometry bounds rather than the whole-part global bbox!
    Aabb3 ref_bbox;
    if (has_feat_filter) {
        for (const auto &sf : topo->surfaces) {
            if (surface_matches_feat(sf) && sf.bbox.valid()) {
                ref_bbox.expand(sf.bbox.lo[0], sf.bbox.lo[1], sf.bbox.lo[2]);
                ref_bbox.expand(sf.bbox.hi[0], sf.bbox.hi[1], sf.bbox.hi[2]);
            }
        }
        if (!ref_bbox.valid() && select_kind == "edge") {
            for (const auto &te : topo->edges) {
                if (edge_matches_feat(te) && te.bbox.valid()) {
                    ref_bbox.expand(te.bbox.lo[0], te.bbox.lo[1], te.bbox.lo[2]);
                    ref_bbox.expand(te.bbox.hi[0], te.bbox.hi[1], te.bbox.hi[2]);
                }
            }
        }
    }
    if (!ref_bbox.valid())
        ref_bbox = topo->global_bbox;

    const double role_pos_tol = std::max(tol_mm, 0.15);

    // Pre-classify local top/bottom/side faces relative to ref_bbox & up_axis (supports sloped tops!)
    bool has_flat_top = false;
    bool has_flat_bottom = false;
    if (ref_bbox.valid()) {
        for (const auto &sf : topo->surfaces) {
            if (has_feat_filter && !surface_matches_feat(sf))
                continue;
            if (sf.has_normal) {
                if (sf.normal[up_axis] > 0.95 &&
                    std::fabs(sf.bbox.hi[up_axis] - ref_bbox.hi[up_axis]) <= role_pos_tol)
                    has_flat_top = true;
                if (sf.normal[up_axis] < -0.95 &&
                    std::fabs(sf.bbox.lo[up_axis] - ref_bbox.lo[up_axis]) <= role_pos_tol)
                    has_flat_bottom = true;
            }
        }
    }

    auto is_local_top_face = [&](const TopoSurface &sf) -> bool {
        if (!ref_bbox.valid() || !sf.bbox.valid())
            return false;
        const double hi_gap = std::fabs(sf.bbox.hi[up_axis] - ref_bbox.hi[up_axis]);
        if (sf.has_normal) {
            if (has_flat_top)
                return sf.normal[up_axis] > 0.95 && hi_gap <= role_pos_tol;
            return sf.normal[up_axis] > 0.50 && hi_gap <= std::max(role_pos_tol, 0.25);
        }
        // Non-planar cap at the top of the feature (e.g. domed/lofted top)
        return !has_flat_top && hi_gap <= role_pos_tol &&
               (sf.bbox.hi[up_axis] - sf.bbox.lo[up_axis]) <
                   0.5 * std::max(1e-3, ref_bbox.hi[up_axis] - ref_bbox.lo[up_axis]);
    };

    auto is_local_bottom_face = [&](const TopoSurface &sf) -> bool {
        if (!ref_bbox.valid() || !sf.bbox.valid())
            return false;
        const double lo_gap = std::fabs(sf.bbox.lo[up_axis] - ref_bbox.lo[up_axis]);
        if (sf.has_normal) {
            if (has_flat_bottom)
                return sf.normal[up_axis] < -0.95 && lo_gap <= role_pos_tol;
            return sf.normal[up_axis] < -0.50 && lo_gap <= std::max(role_pos_tol, 0.25);
        }
        return !has_flat_bottom && lo_gap <= role_pos_tol &&
               (sf.bbox.hi[up_axis] - sf.bbox.lo[up_axis]) <
                   0.5 * std::max(1e-3, ref_bbox.hi[up_axis] - ref_bbox.lo[up_axis]);
    };

    auto is_local_side_face = [&](const TopoSurface &sf) -> bool {
        if (sf.has_axis && (sf.type == "cylinder" || sf.type == "cone"))
            return true;
        if (sf.has_normal && std::fabs(sf.normal[up_axis]) < 0.45)
            return true;
        return sf.role == "side";
    };

    if (select_kind == "face") {
        struct ScoredFace {
            const TopoSurface *sf;
            double score;
        };
        std::vector<ScoredFace> matches;
        std::vector<ScoredFace> near_misses;

        for (const auto &sf : topo->surfaces) {
            bool ok = true;
            double penalty = 0.0;

            if (!surface_matches_feat(sf)) {
                ok = false;
                penalty += 100.0;
            }
            if (!role.empty()) {
                bool role_ok = false;
                if (role == "inner") {
                    role_ok = sf.is_inner || sf.role == "inner";
                } else if (role == "outer") {
                    role_ok = !sf.is_inner && sf.role != "inner";
                } else if (role == "top") {
                    role_ok = is_local_top_face(sf) || (!has_feat_filter && sf.role == "top");
                } else if (role == "bottom") {
                    role_ok = is_local_bottom_face(sf) || (!has_feat_filter && sf.role == "bottom");
                } else if (role == "side") {
                    role_ok = is_local_side_face(sf);
                } else {
                    role_ok = (sf.role == role);
                }
                if (!role_ok) {
                    ok = false;
                    penalty += 5.0;
                }
            }
            if (has_normal) {
                if (!sf.has_normal) {
                    ok = false;
                    penalty += 10.0;
                } else {
                    double d = sf.normal[0] * wn[0] + sf.normal[1] * wn[1] + sf.normal[2] * wn[2];
                    if (d < cos_tol) {
                        ok = false;
                        penalty += (1.0 - d) * 10.0;
                    }
                }
            }
            if (has_point) {
                double d = topo->point_to_surface_dist(sf.id, wp, &sf);
                penalty += d;
                if (d > std::max(tol_mm, 0.5))
                    ok = false;
            }
            if (!bbox_overlap(sf.bbox))
                ok = false;
            if (has_radius && std::fabs(sf.radius_mm - want_radius) > tol_mm)
                ok = false;
            if (has_area && (sf.area_mm2 < area_lo || sf.area_mm2 > area_hi)) {
                ok = false;
                double a_mid = 0.5 * (area_lo + area_hi);
                penalty += std::fabs(sf.area_mm2 - a_mid) * 0.01;
            }

            if (ok)
                matches.push_back({&sf, penalty});
            else
                near_misses.push_back({&sf, penalty + 1.0});
        }

        auto face_cand = [](const TopoSurface &sf) -> J {
            J c = {{"id", sf.id},
                   {"feature", sf.feature_name},
                   {"feature_id", sf.feature_id},
                   {"role", sf.role},
                   {"area_mm2", std::round(sf.area_mm2 * 100.0) / 100.0},
                   {"point", {sf.bbox.center(0), sf.bbox.center(1), sf.bbox.center(2)}}};
            if (sf.has_normal)
                c["normal"] = {sf.normal[0], sf.normal[1], sf.normal[2]};
            return c;
        };

        if (matches.empty()) {
            std::sort(near_misses.begin(), near_misses.end(),
                      [](const ScoredFace &a, const ScoredFace &b) { return a.score < b.score; });
            J cands = J::array();
            for (size_t i = 0; i < near_misses.size() && i < 3; ++i)
                cands.push_back(face_cand(*near_misses[i].sf));
            throw SelectorFailure("SELECTOR_NOT_FOUND",
                                  "No face matched Selector v2 criteria.", std::move(cands),
                                  "Relax tol_mm/tol_deg or inspect available faces via creo_inspect(level='topology').");
        }
        if ((cardinality == "one" && matches.size() > 1) ||
            (expected_count >= 0 && static_cast<int>(matches.size()) != expected_count)) {
            J cands = J::array();
            for (size_t i = 0; i < matches.size() && i < 5; ++i)
                cands.push_back(face_cand(*matches[i].sf));
            throw SelectorFailure(
                "SELECTOR_AMBIGUOUS",
                "Selector matched " + std::to_string(matches.size()) +
                    " faces, violating cardinality/expected_count constraint.",
                std::move(cands),
                "Add point, bbox, normal, or change cardinality to 'many' to disambiguate.");
        }
        J out = J::array();
        for (const auto &m : matches)
            out.push_back({{"kind", "surface"}, {"id", m.sf->id}});
        return out;
    }

    if (select_kind == "edge") {
        struct ScoredEdge {
            const TopoEdge *te;
            double score;
        };
        std::vector<ScoredEdge> matches;
        std::vector<ScoredEdge> near_misses;

        std::unordered_set<int> top_surf_ids;
        std::unordered_set<int> bottom_surf_ids;
        std::unordered_set<int> side_surf_ids;
        for (const auto &sf : topo->surfaces) {
            if (has_feat_filter && !surface_matches_feat(sf))
                continue;
            if (is_local_top_face(sf))
                top_surf_ids.insert(sf.id);
            if (is_local_bottom_face(sf))
                bottom_surf_ids.insert(sf.id);
            if (is_local_side_face(sf))
                side_surf_ids.insert(sf.id);
        }

        const double ref_hi = ref_bbox.hi[up_axis];
        const double ref_lo = ref_bbox.lo[up_axis];
        const double ref_span = std::max(0.0, ref_hi - ref_lo);
        const double z_tol = role_pos_tol;

        for (const auto &te : topo->edges) {
            bool ok = true;
            double penalty = 0.0;

            if (!edge_matches_feat(te)) {
                ok = false;
                penalty += 100.0;
            }
            if (!curve_type.empty()) {
                if (curve_type == "circle") {
                    if (te.curve_type != "circle" && te.curve_type != "arc")
                        ok = false;
                } else if (te.curve_type != curve_type) {
                    ok = false;
                }
            }
            if (!role.empty() && ref_bbox.valid()) {
                const bool adj_top = top_surf_ids.count(te.adj_surf_ids[0]) > 0 ||
                                     top_surf_ids.count(te.adj_surf_ids[1]) > 0;
                const bool adj_bottom = bottom_surf_ids.count(te.adj_surf_ids[0]) > 0 ||
                                        bottom_surf_ids.count(te.adj_surf_ids[1]) > 0;
                const bool both_side = side_surf_ids.count(te.adj_surf_ids[0]) > 0 &&
                                       side_surf_ids.count(te.adj_surf_ids[1]) > 0;
                if (role == "top") {
                    const bool coord_top = te.bbox.valid() &&
                                           std::fabs(te.bbox.lo[up_axis] - ref_hi) <= z_tol &&
                                           std::fabs(te.bbox.hi[up_axis] - ref_hi) <= z_tol;
                    // Adjacent to a local top face (including sloped tops or drafted cones)
                    const bool topo_top = adj_top &&
                                          (!has_flat_top ||
                                           (te.bbox.valid() &&
                                            te.bbox.hi[up_axis] >= ref_hi - std::max(z_tol, 0.25))) &&
                                          (!te.bbox.valid() || ref_span < 0.2 ||
                                           te.bbox.hi[up_axis] > ref_lo + 0.35 * ref_span);
                    if (!coord_top && !topo_top) {
                        ok = false;
                        if (te.bbox.valid())
                            penalty += std::fabs(te.bbox.hi[up_axis] - ref_hi);
                    }
                } else if (role == "bottom") {
                    const bool coord_bot = te.bbox.valid() &&
                                           std::fabs(te.bbox.lo[up_axis] - ref_lo) <= z_tol &&
                                           std::fabs(te.bbox.hi[up_axis] - ref_lo) <= z_tol;
                    const bool topo_bot = adj_bottom &&
                                          (!has_flat_bottom ||
                                           (te.bbox.valid() &&
                                            te.bbox.lo[up_axis] <= ref_lo + std::max(z_tol, 0.25))) &&
                                          (!te.bbox.valid() || ref_span < 0.2 ||
                                           te.bbox.lo[up_axis] < ref_hi - 0.35 * ref_span);
                    if (!coord_bot && !topo_bot) {
                        ok = false;
                        if (te.bbox.valid())
                            penalty += std::fabs(te.bbox.lo[up_axis] - ref_lo);
                    }
                } else if (role == "side") {
                    // Vertical/side edges span along up_axis or join two side faces
                    if (!both_side && (!te.bbox.valid() ||
                                       (te.bbox.hi[up_axis] - te.bbox.lo[up_axis]) < 0.2)) {
                        ok = false;
                        penalty += 5.0;
                    }
                }
            }
            if (has_point) {
                double d = std::sqrt(te.bbox.dist_sq_to_point(wp[0], wp[1], wp[2]));
                penalty += d;
                if (d > std::max(tol_mm, 0.5))
                    ok = false;
            }
            if (!bbox_overlap(te.bbox))
                ok = false;
            if (has_radius && std::fabs(te.radius_mm - want_radius) > tol_mm)
                ok = false;
            if (has_length && (te.length_mm < len_lo || te.length_mm > len_hi)) {
                ok = false;
                double l_mid = 0.5 * (len_lo + len_hi);
                penalty += std::fabs(te.length_mm - l_mid);
            }
            if (!req_adj_normals.empty()) {
                auto dot_adj = [&](int slot, const std::array<double, 3> &rn) -> double {
                    if (slot < 0 || slot > 1 || !te.adj_has_normal[slot])
                        return -2.0;
                    return te.adj_normals[slot][0] * rn[0] + te.adj_normals[slot][1] * rn[1] +
                           te.adj_normals[slot][2] * rn[2];
                };
                if (req_adj_normals.size() == 1) {
                    double d0 = dot_adj(0, req_adj_normals[0]);
                    double d1 = dot_adj(1, req_adj_normals[0]);
                    double best_d = std::max(d0, d1);
                    if (best_d < cos_tol) {
                        ok = false;
                        penalty += (1.0 - std::max(-1.0, best_d)) * 10.0;
                    }
                } else if (req_adj_normals.size() == 2) {
                    double d00 = dot_adj(0, req_adj_normals[0]);
                    double d11 = dot_adj(1, req_adj_normals[1]);
                    double d01 = dot_adj(0, req_adj_normals[1]);
                    double d10 = dot_adj(1, req_adj_normals[0]);
                    bool match_direct = (d00 >= cos_tol && d11 >= cos_tol);
                    bool match_swap = (d01 >= cos_tol && d10 >= cos_tol);
                    if (!match_direct && !match_swap) {
                        ok = false;
                        double p1 = (1.0 - std::max(-1.0, d00)) + (1.0 - std::max(-1.0, d11));
                        double p2 = (1.0 - std::max(-1.0, d01)) + (1.0 - std::max(-1.0, d10));
                        penalty += std::min(p1, p2) * 10.0;
                    }
                } else {
                    // A manifold edge has at most 2 adjacent faces
                    ok = false;
                    penalty += 20.0;
                }
            }

            if (ok)
                matches.push_back({&te, penalty});
            else
                near_misses.push_back({&te, penalty + 1.0});
        }

        auto edge_cand = [](const TopoEdge &te) -> J {
            J adj = J::array();
            for (int k = 0; k < 2; ++k) {
                if (te.adj_has_normal[k]) {
                    adj.push_back({std::round(te.adj_normals[k][0] * 1000.0) / 1000.0,
                                   std::round(te.adj_normals[k][1] * 1000.0) / 1000.0,
                                   std::round(te.adj_normals[k][2] * 1000.0) / 1000.0});
                }
            }
            J c = {{"id", te.id},
                   {"curve_type", te.curve_type},
                   {"length_mm", std::round(te.length_mm * 100.0) / 100.0},
                   {"point", {te.midpoint[0], te.midpoint[1], te.midpoint[2]}},
                   {"feature_id", te.feature_id},
                   {"adj_feat_ids", {te.adj_feat_ids[0], te.adj_feat_ids[1]}}};
            if (!adj.empty())
                c["adjacent_normals"] = std::move(adj);
            return c;
        };

        if (matches.empty()) {
            std::sort(near_misses.begin(), near_misses.end(),
                      [](const ScoredEdge &a, const ScoredEdge &b) { return a.score < b.score; });
            J cands = J::array();
            for (size_t i = 0; i < near_misses.size() && i < 3; ++i)
                cands.push_back(edge_cand(*near_misses[i].te));
            throw SelectorFailure("SELECTOR_NOT_FOUND",
                                  "No edge matched Selector v2 criteria.", std::move(cands),
                                  "Adjust role/point/bbox or inspect edges with creo_inspect(level='topology').");
        }
        if ((cardinality == "one" && matches.size() > 1) ||
            (expected_count >= 0 && static_cast<int>(matches.size()) != expected_count)) {
            J cands = J::array();
            for (size_t i = 0; i < matches.size() && i < 5; ++i)
                cands.push_back(edge_cand(*matches[i].te));
            throw SelectorFailure(
                "SELECTOR_AMBIGUOUS",
                "Selector matched " + std::to_string(matches.size()) +
                    " edges, violating cardinality/expected_count constraint.",
                std::move(cands),
                "Add point/bbox to disambiguate or set cardinality='many'.");
        }
        J out = J::array();
        for (const auto &m : matches)
            out.push_back({{"kind", "edge"}, {"id", m.te->id}});
        return out;
    }

    if (select_kind == "datum") {
        if (where.contains("name") && where["name"].is_string()) {
            std::string dname = where["name"].get<std::string>();
            std::string up = canonical_plane_str(dname);
            if (up == "XY")
                return J::array({J{{"kind", "datum_plane"}, {"axis", "z"}}});
            if (up == "XZ")
                return J::array({J{{"kind", "datum_plane"}, {"axis", "y"}}});
            if (up == "YZ")
                return J::array({J{{"kind", "datum_plane"}, {"axis", "x"}}});
            // Look up custom datum plane feature by name on mdl
            struct DatumFind {
                std::string want;
                int sid = -1;
            } df;
            df.want = dname;
            if (!df.want.empty() && df.want[0] == '@')
                df.want = df.want.substr(1);
            std::transform(df.want.begin(), df.want.end(), df.want.begin(),
                           [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
            auto dcb = [](ProFeature *f, ProError st, ProAppData d) -> ProError {
                if (st != PRO_TK_NO_ERROR)
                    return PRO_TK_NO_ERROR;
                auto *p = static_cast<DatumFind *>(d);
                ProName pn = {};
                if (ProModelitemNameGet(f, pn) == PRO_TK_NO_ERROR) {
                    std::string s = utf8(pn);
                    std::transform(s.begin(), s.end(), s.begin(),
                                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
                    if (s == p->want) {
                        auto gcb = [](ProGeomitem *gi, ProError gst, ProAppData gd) -> ProError {
                            if (gst == PRO_TK_NO_ERROR && gi->type == PRO_SURFACE) {
                                *static_cast<int *>(gd) = gi->id;
                                return PRO_TK_USER_ABORT;
                            }
                            return PRO_TK_NO_ERROR;
                        };
                        ProFeatureGeomitemVisit(f, PRO_SURFACE, gcb, nullptr, &p->sid);
                        if (p->sid >= 0)
                            return PRO_TK_USER_ABORT;
                    }
                }
                return PRO_TK_NO_ERROR;
            };
            ProSolidFeatVisit(static_cast<ProSolid>(mdl), dcb, nullptr, &df);
            if (df.sid >= 0)
                return J::array({J{{"kind", "surface"}, {"id", df.sid}}});
            throw SelectorFailure("SELECTOR_NOT_FOUND",
                                  "Datum plane not found: " + dname, J::array(),
                                  "Use XY/XZ/YZ/TOP/FRONT/RIGHT or an existing datum_plane label.");
        }
        std::string axis = where.value("axis", "z");
        return J::array({J{{"kind", "datum_plane"}, {"axis", axis}}});
    }

    throw std::runtime_error("Unsupported Selector v2 select kind: " + select_kind);
}

// Normalize a CompiledOp ({op, label, params:{...}}) or flat op dict into a flat dict.
J flatten_op(const J &raw_op, int op_index) {
    J flat = raw_op;
    if (flat.contains("params") && flat["params"].is_object()) {
        J params = flat["params"];
        flat.erase("params");
        for (auto it = params.begin(); it != params.end(); ++it) {
            if (!flat.contains(it.key()) || flat[it.key()].is_null())
                flat[it.key()] = it.value();
        }
    }
    if (!flat.contains("label") || flat["label"].is_null() ||
        (flat["label"].is_string() && flat["label"].get<std::string>().empty())) {
        flat["label"] = flat.value("op", "feat") + "_" + std::to_string(op_index + 1);
    }
    return flat;
}

void extract_profile_center(const J &prof, double &cx, double &cy) {
    cx = 0.0;
    cy = 0.0;
    if (prof.contains("center") && prof["center"].is_array() && prof["center"].size() == 2) {
        cx = prof["center"][0].get<double>();
        cy = prof["center"][1].get<double>();
        return;
    }
    if (prof.contains("cx") && prof["cx"].is_number())
        cx = prof["cx"].get<double>();
    else if (prof.contains("x") && prof["x"].is_number())
        cx = prof["x"].get<double>();
    if (prof.contains("cy") && prof["cy"].is_number())
        cy = prof["cy"].get<double>();
    else if (prof.contains("y") && prof["y"].is_number())
        cy = prof["y"].get<double>();
}

// Build a native sketch op from compact profile spec ({type: rect|circle|polygon, ...}).
J build_sketch_from_profile(const std::string &sk_label, const std::string &plane_str,
                            const J &profile, double offset_mm = 0.0,
                            double geom_tol_mm = 0.001) {
    J entities = J::array();
    std::string ptype = profile.value("type", "rect");
    if (profile.contains("entities") && profile["entities"].is_array()) {
        entities = profile["entities"];
    } else if (ptype == "rect" || ptype == "rectangle") {
        double w = profile.value("w", profile.value("width", 20.0));
        double h = profile.value("h", profile.value("height", 20.0));
        double cx = 0.0, cy = 0.0;
        extract_profile_center(profile, cx, cy);
        entities.push_back({
            {"type", "rectangle"},
            {"name", "rect_1"},
            {"min", {cx - w / 2.0, cy - h / 2.0}},
            {"max", {cx + w / 2.0, cy + h / 2.0}},
        });
    } else if (ptype == "circle") {
        double r = profile.contains("diameter_mm")
                       ? profile["diameter_mm"].get<double>() / 2.0
                       : profile.value("r", profile.value("radius", 5.0));
        double cx = 0.0, cy = 0.0;
        extract_profile_center(profile, cx, cy);
        entities.push_back({{"type", "circle"}, {"name", "circ_1"}, {"center", {cx, cy}}, {"radius", r}});
    } else if (ptype == "ring") {
        double r_out = profile.value("outer_r", profile.value("outer_diameter_mm", 8.0) * 0.5);
        double r_in = profile.value("inner_r", profile.value("inner_diameter_mm", 4.0) * 0.5);
        double cx = 0.0, cy = 0.0;
        extract_profile_center(profile, cx, cy);
        entities.push_back({{"type", "circle"}, {"name", "circ_outer"}, {"center", {cx, cy}}, {"radius", r_out}});
        if (r_in > 1e-4 && r_in < r_out)
            entities.push_back({{"type", "circle"}, {"name", "circ_inner"}, {"center", {cx, cy}}, {"radius", r_in}});
    } else if ((ptype == "polygon" || ptype == "polyline") && profile.contains("points")) {
        entities.push_back({{"type", "polyline"},
                            {"name", "poly_1"},
                            {"points", profile["points"]},
                            {"closed", true}});
    } else if (ptype == "text") {
        J te = {{"type", "text"},
                {"name", "text_1"},
                {"text", profile.value("text", profile.value("string", std::string()))},
                {"height_mm", profile.value("height_mm", profile.value("height", 5.0))},
                {"angle_deg", profile.value("angle_deg", profile.value("angle", 0.0))}};
        if (profile.contains("origin"))
            te["origin"] = profile["origin"];
        else if (profile.contains("position"))
            te["origin"] = profile["position"];
        else {
            double cx = 0.0, cy = 0.0;
            extract_profile_center(profile, cx, cy);
            te["origin"] = J::array({cx, cy});
        }
        if (profile.contains("font"))
            te["font"] = profile["font"];
        else if (profile.contains("font_name"))
            te["font"] = profile["font_name"];
        entities.push_back(std::move(te));
    } else {
        throw std::runtime_error("Unsupported inline profile type: " + ptype);
    }
    double tol = geom_tol_mm;
    if (profile.contains("geometry_tolerance_mm") && profile["geometry_tolerance_mm"].is_number())
        tol = profile["geometry_tolerance_mm"].get<double>();
    J sk = {
        {"op", "sketch"},
        {"label", sk_label},
        {"plane", plane_str},
        {"offset", offset_mm},
        {"dimensioning", "coordinates"},
        {"geometry_tolerance_mm", tol},
        {"entities", std::move(entities)},
        {"constraints", J::array()},
        {"dimensions", J::array()},
    };
    return sk;
}

// Cache principal datum plane surface IDs (axis 0=X, 1=Y, 2=Z) per model to avoid repeated walks.
std::array<int, 3> get_principal_datum_sids(DaemonSessionState &session, ProMdl mdl) {
    auto it = session.principal_planes_cache.find(mdl);
    if (it != session.principal_planes_cache.end())
        return it->second;

    struct PrincipalPlanes {
        ProMdl mdl = nullptr;
        std::array<int, 3> sid = {-1, -1, -1};
    } pp;
    pp.mdl = mdl;
    auto visit_dtm_cb = [](ProFeature *f, ProError st, ProAppData d) -> ProError {
        if (st != PRO_TK_NO_ERROR)
            return PRO_TK_NO_ERROR;
        auto *p = static_cast<PrincipalPlanes *>(d);
        ProFeattype ft = PRO_FEAT_FIRST_FEAT;
        ProFeatStatus fs = PRO_FEAT_INVALID;
        if (ProFeatureTypeGet(f, &ft) != PRO_TK_NO_ERROR || ft != PRO_FEAT_DATUM ||
            ProFeatureStatusGet(f, &fs) != PRO_TK_NO_ERROR || fs != PRO_FEAT_ACTIVE)
            return PRO_TK_NO_ERROR;
        int sid = -1;
        auto gcb = [](ProGeomitem *gi, ProError gst, ProAppData gd) -> ProError {
            if (gst == PRO_TK_NO_ERROR && gi->type == PRO_SURFACE) {
                *static_cast<int *>(gd) = gi->id;
                return PRO_TK_USER_ABORT;
            }
            return PRO_TK_NO_ERROR;
        };
        ProFeatureGeomitemVisit(f, PRO_SURFACE, gcb, nullptr, &sid);
        if (sid < 0)
            return PRO_TK_NO_ERROR;
        ProSurface s = nullptr;
        if (ProSurfaceInit(static_cast<ProSolid>(p->mdl), sid, &s) == PRO_TK_NO_ERROR && s) {
            ProGeomitemdata *gd = nullptr;
            if (ProSurfaceDataGet(s, &gd) == PRO_TK_NO_ERROR && gd && gd->data.p_surface_data &&
                gd->data.p_surface_data->type == PRO_SRF_PLANE) {
                const auto &pl = gd->data.p_surface_data->srf_shape.plane;
                if (std::fabs(pl.e3[0]) > 0.999 && p->sid[0] < 0)
                    p->sid[0] = sid;
                else if (std::fabs(pl.e3[1]) > 0.999 && p->sid[1] < 0)
                    p->sid[1] = sid;
                else if (std::fabs(pl.e3[2]) > 0.999 && p->sid[2] < 0)
                    p->sid[2] = sid;
            }
            if (gd)
                ProGeomitemdataFree(&gd);
        }
        return (p->sid[0] >= 0 && p->sid[1] >= 0 && p->sid[2] >= 0) ? PRO_TK_USER_ABORT
                                                                     : PRO_TK_NO_ERROR;
    };
    ProSolidFeatVisit(static_cast<ProSolid>(mdl), visit_dtm_cb, nullptr, &pp);
    if (pp.sid[0] >= 0 && pp.sid[1] >= 0 && pp.sid[2] >= 0)
        session.principal_planes_cache[mdl] = pp.sid;
    return pp.sid;
}

// Fast 1-feature inline extrude for rect/circle/polygon on principal XY/XZ/YZ datum planes.
// Skips legacy 65x polyline sketch diagnostics while using identical verified Pro/TOOLKIT trees.
bool try_fast_inline_extrude(DaemonSessionState &session, const J &op, bool is_cut,
                             const std::string &label) {
    if (op.value("mode", "add") == "surface")
        return false;
    if (op.contains("sketch") || !op.contains("profile") || !op["profile"].is_object())
        return false;
    double off = op.value("offset_mm", op.value("offset", 0.0));
    if (std::fabs(off) > 1e-6)
        return false;
    if (op.contains("plane") && !op["plane"].is_string())
        return false;
    std::string raw_plane = op.value("plane", "XY");
    std::string plane_s = canonical_plane_str(raw_plane);
    if (plane_s != "XY" && plane_s != "XZ" && plane_s != "YZ")
        return false;

    const J &prof = op["profile"];
    std::string ptype = prof.value("type", "rect");
    if (ptype != "rect" && ptype != "rectangle" && ptype != "circle" && ptype != "polygon" &&
        ptype != "polyline")
        return false;

    std::array<int, 3> dtm = get_principal_datum_sids(session, board);
    int sk_sid = (plane_s == "XY") ? dtm[2] : (plane_s == "XZ") ? dtm[1] : dtm[0];
    int up_sid = (plane_s == "XY") ? dtm[1] : dtm[2];
    int h_sid = (plane_s == "YZ") ? dtm[1] : dtm[0];
    if (sk_sid < 0 || up_sid < 0 || h_sid < 0)
        return false;

    double depth_mm = op.value("depth_mm", op.value("depth", 10.0));
    std::string depth_type = op.value("depth_type", "blind");
    std::string dir_str = op.value("direction", "positive");

    // Never silently drop advanced extrude parameters: bail out to full extrude_or_revolve kernel!
    if (depth_type != "blind" && depth_type != "symmetric" && depth_type != "through_all")
        return false;
    if (op.contains("to_surface_ref") || op.contains("depth2") || op.contains("depth2_mm") ||
        op.contains("depth2_type") || op.contains("depth2_surface_ref") ||
        op.contains("scope") || op.contains("mirror_plane"))
        return false;
    double draft_val = op.value("draft_angle", op.value("draft_deg", 0.0));
    if (std::fabs(draft_val) > 1e-6)
        return false;
    if (op.value("thin", false) || op.contains("thin_thickness") || op.contains("thin_thickness_mm"))
        return false;

    ProSelection sk_sel = selection(sk_sid, PRO_SURFACE);
    ProSelection up_sel = selection(up_sid, PRO_SURFACE);
    ProSelection h_sel = selection(h_sid, PRO_SURFACE);

    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, is_cut ? PRO_FEAT_CUT : PRO_FEAT_PROTRUSION);
    integer(root, PRO_E_FEATURE_FORM, PRO_EXTRUDE);
    integer(root, PRO_E_EXT_SURF_CUT_SOLID_TYPE, PRO_EXT_FEAT_TYPE_SOLID);
    integer(root, PRO_E_REMOVE_MATERIAL,
            is_cut ? PRO_EXT_MATERIAL_REMOVE : PRO_EXT_MATERIAL_ADD);
    text(root, PRO_E_STD_FEATURE_NAME, wide(label).c_str());

    ProElement sec = node(root, PRO_E_STD_SECTION);
    ProElement setup = node(sec, PRO_E_STD_SEC_SETUP_PLANE);
    ref(setup, PRO_E_STD_SEC_PLANE, sk_sel);
    integer(setup, PRO_E_STD_SEC_PLANE_VIEW_DIR,
            dir_str == "negative" ? PRO_SEC_VIEW_DIR_SIDE_TWO : PRO_SEC_VIEW_DIR_SIDE_ONE);
    integer(setup, PRO_E_STD_SEC_PLANE_ORIENT_DIR, PRO_SEC_ORIENT_DIR_UP);
    ref(setup, PRO_E_STD_SEC_PLANE_ORIENT_REF, up_sel);

    ProElement depth = node(root, PRO_E_STD_EXT_DEPTH);
    ProElement from = node(depth, PRO_E_EXT_DEPTH_FROM);
    ProElement to = node(depth, PRO_E_EXT_DEPTH_TO);
    if (depth_type == "symmetric") {
        integer(from, PRO_E_EXT_DEPTH_FROM_TYPE, PRO_EXT_DEPTH_FROM_BLIND);
        real(from, PRO_E_EXT_DEPTH_FROM_VALUE, depth_mm * 0.5);
        integer(to, PRO_E_EXT_DEPTH_TO_TYPE, PRO_EXT_DEPTH_TO_BLIND);
        real(to, PRO_E_EXT_DEPTH_TO_VALUE, depth_mm * 0.5);
    } else if (depth_type == "through_all") {
        integer(from, PRO_E_EXT_DEPTH_FROM_TYPE, PRO_EXT_DEPTH_FROM_NONE);
        integer(to, PRO_E_EXT_DEPTH_TO_TYPE, PRO_EXT_DEPTH_TO_ALL);
    } else {
        integer(from, PRO_E_EXT_DEPTH_FROM_TYPE, PRO_EXT_DEPTH_FROM_NONE);
        integer(to, PRO_E_EXT_DEPTH_TO_TYPE, PRO_EXT_DEPTH_TO_BLIND);
        real(to, PRO_E_EXT_DEPTH_TO_VALUE, depth_mm);
    }

    bool used_default_body = false;
    if (!is_cut) {
        ProSolidBody def_b = {};
        if (!op.value("new_body", false) &&
            ProSolidDefaultBodyGet(static_cast<ProSolid>(board), &def_b) == PRO_TK_NO_ERROR &&
            def_b.id > 0) {
            ProElement be = node(root, PRO_E_BODY);
            integer(be, PRO_E_BODY_USE, PRO_BODY_USE_SELECTED);
            ProSelection bsel = selection(def_b.id, PRO_BODY);
            ref(be, PRO_E_BODY_SELECT, bsel);
            ProSelectionFree(&bsel);
            used_default_body = true;
        } else {
            integer(node(root, PRO_E_BODY), PRO_E_BODY_USE, PRO_BODY_USE_NEW);
        }
    }

    ProFeature f = create(root, PRO_FEAT_CR_INCOMPLETE_FEAT);
    ProElementFree(&root);

    CK(ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &root));
    ProElement sketch_elem = get(root, {PRO_E_STD_SECTION, PRO_E_SKETCHER});
    ProSection section = nullptr;
    CK(ProElementSpecialvalueGet(sketch_elem, nullptr, reinterpret_cast<ProAppData *>(&section)));

    int ref_id = 0;
    ProSectionEntityFromProjection(section, up_sel, &ref_id);
    ProSectionEntityFromProjection(section, h_sel, &ref_id);

    ProMatrix loc = {};
    CK(ProSectionLocationGet(section, loc));

    auto project_2d = [&](double u, double v, double out_uv[2]) {
        double p3[3] = {0, 0, 0};
        if (plane_s == "XY") {
            p3[0] = u;
            p3[1] = v;
        } else if (plane_s == "XZ") {
            p3[0] = u;
            p3[2] = v;
        } else {
            p3[1] = u;
            p3[2] = v;
        }
        double d[3] = {p3[0] - loc[3][0], p3[1] - loc[3][1], p3[2] - loc[3][2]};
        out_uv[0] = d[0] * loc[0][0] + d[1] * loc[0][1] + d[2] * loc[0][2];
        out_uv[1] = d[0] * loc[1][0] + d[1] * loc[1][1] + d[2] * loc[1][2];
    };

    CK(ProSectionIntentManagerModeSet(section, PRO_B_FALSE));
    Pro2dCoordSysdef cs = {};
    cs.type = PRO_2D_COORD_SYS;
    int csid = 0;
    ProSectionEntityAdd(section, reinterpret_cast<Pro2dEntdef *>(&cs), &csid);

    double eps = 0.05;
    if (ptype == "rect" || ptype == "rectangle") {
        double w = prof.value("w", prof.value("width", 20.0));
        double h = prof.value("h", prof.value("height", 20.0));
        double cx = 0.0, cy = 0.0;
        extract_profile_center(prof, cx, cy);
        eps = std::min(0.1, std::min(w, h) * 0.01);
        double corners[4][2] = {{cx - w * 0.5, cy - h * 0.5},
                                {cx + w * 0.5, cy - h * 0.5},
                                {cx + w * 0.5, cy + h * 0.5},
                                {cx - w * 0.5, cy + h * 0.5}};
        double uv[4][2];
        for (int i = 0; i < 4; ++i)
            project_2d(corners[i][0], corners[i][1], uv[i]);
        for (int i = 0; i < 4; ++i) {
            Pro2dLinedef l = {};
            l.type = PRO_2D_LINE;
            memcpy(l.end1, uv[i], sizeof(l.end1));
            memcpy(l.end2, uv[(i + 1) % 4], sizeof(l.end2));
            int eid = 0;
            CK(ProSectionEntityAdd(section, reinterpret_cast<Pro2dEntdef *>(&l), &eid));
        }
    } else if (ptype == "circle") {
        double r = prof.contains("diameter_mm") ? prof["diameter_mm"].get<double>() * 0.5
                                                : prof.value("r", prof.value("radius", 5.0));
        double cx = 0.0, cy = 0.0;
        extract_profile_center(prof, cx, cy);
        eps = std::min(0.1, r * 0.02);
        Pro2dCircledef c = {};
        c.type = PRO_2D_CIRCLE;
        project_2d(cx, cy, c.center);
        c.radius = r;
        int eid = 0;
        CK(ProSectionEntityAdd(section, reinterpret_cast<Pro2dEntdef *>(&c), &eid));
    } else {
        const J &pts = prof.at("points");
        std::vector<std::array<double, 2>> uvs(pts.size());
        for (size_t i = 0; i < pts.size(); ++i)
            project_2d(pts[i][0].get<double>(), pts[i][1].get<double>(), uvs[i].data());
        for (size_t i = 0; i < uvs.size(); ++i) {
            Pro2dLinedef l = {};
            l.type = PRO_2D_LINE;
            memcpy(l.end1, uvs[i].data(), sizeof(l.end1));
            memcpy(l.end2, uvs[(i + 1) % uvs.size()].data(), sizeof(l.end2));
            int eid = 0;
            CK(ProSectionEntityAdd(section, reinterpret_cast<Pro2dEntdef *>(&l), &eid));
        }
    }

    ProSectionEpsilonSet(section, eps);
    ProWSecerror se = nullptr;
    CK(ProSecerrorAlloc(&se));
    ProError ad_err = ProSectionAutodim(section, &se);
    if (ad_err != PRO_TK_NO_ERROR) {
        ProSectionSolve(section, &se);
        ad_err = ProSectionAutodim(section, &se);
    }
    if (ad_err != PRO_TK_NO_ERROR) {
        ProSecerrorFree(&se);
        ProFeatureElemtreeFree(&f, root);
        ProSelectionFree(&sk_sel);
        ProSelectionFree(&up_sel);
        ProSelectionFree(&h_sel);
        check(ad_err, "fast_extrude_autodim");
    }
    CK(ProSectionRegenerate(section, &se));
    ProSecerrorFree(&se);

    CK(ProElementSpecialvalueSet(sketch_elem, reinterpret_cast<ProAppData>(section)));
    ProFeatureCreateOptions *opts = nullptr;
    CK(ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, reinterpret_cast<ProArray *>(&opts)));
    opts[0] = PRO_FEAT_CR_DEFINE_MISS_ELEMS;
    ProErrorlist es = {};
    ProError rd_err =
        ProFeatureWithoptionsRedefine(nullptr, &f, root, opts, PRO_REGEN_NO_FLAGS, &es);
    errors(es);
    ProArrayFree(reinterpret_cast<ProArray *>(&opts));
    ProFeatureElemtreeFree(&f, root);
    ProSelectionFree(&sk_sel);
    ProSelectionFree(&up_sel);
    ProSelectionFree(&h_sel);
    check(rd_err, "fast_extrude_complete");

    if (!is_cut && !used_default_body && active_body_count() == 1)
        remove_empty_body();
    aliases[label] = {{"feature_id", f.id}, {"type", is_cut ? "cut" : "protrusion"}};
    return true;
}

// Fast constant-radius round: packs all selected edges into 1 PRO_E_RNDCH_SET without post-round surface metric walks.
bool try_fast_round(const J &op, const std::string &label, const J &edge_refs, double radius_mm) {
    if (edge_refs.empty())
        return false;
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_ROUND);
    text(root, PRO_E_STD_FEATURE_NAME, wide(label).c_str());
    ProElement sets = node(root, PRO_E_RNDCH_SETS);
    ProElement set = node(sets, PRO_E_RNDCH_SET);
    integer(set, PRO_E_RNDCH_SHAPE_OPTIONS, PRO_ROUND_TYPE_CONSTANT);
    integer(node(set, PRO_E_RNDCH_COMPOUND_CONIC), PRO_E_RNDCH_CONIC_TYPE,
            PRO_ROUND_CONIC_DISABLE);
    integer(node(set, PRO_E_RNDCH_COMPOUND_SPINE), PRO_E_RNDCH_BALL_SPINE, PRO_ROUND_ROLLING_BALL);

    ProElement r = node(set, PRO_E_RNDCH_REFERENCES);
    integer(r, PRO_E_RNDCH_REFERENCE_TYPE, PRO_ROUND_REF_EDGE);
    curve_collection_with_propagation(node(r, PRO_E_STD_CURVE_COLLECTION_APPL), edge_refs,
                                      op.value("propagate", false));

    ProElement rad = node(node(set, PRO_E_RNDCH_RADII), PRO_E_RNDCH_RADIUS);
    ProElement leg = node(rad, PRO_E_RNDCH_LEG1);
    integer(leg, PRO_E_RNDCH_LEG_TYPE, PRO_ROUND_RADIUS_TYPE_VALUE);
    real(leg, PRO_E_RNDCH_LEG_VALUE, radius_mm);

    integer(root, PRO_E_RNDCH_ATTACH_TYPE, PRO_ROUND_ATTACHED);
    node(root, PRO_E_RNDCH_TRANSITIONS);

    ProFeature f = create(root);
    ProElementFree(&root);
    aliases[label] = {{"feature_id", f.id}, {"type", "round"}};
    return true;
}

// Fast draft without post-create element-tree re-extraction diagnostics or legacy refresh_planes().
bool try_fast_draft(DaemonSessionState &session, const J &op, const std::string &label,
                    const J &surf_refs, const J &neutral_ref, double angle_deg) {
    if (surf_refs.empty())
        return false;
    // Bail out to full generic_draft whenever split/two-side draft parameters are present.
    if (op.contains("split_by") || op.contains("angle2_deg") || op.contains("angle2") ||
        op.contains("split_plane") || op.contains("split_surface") || op.contains("split_geom") ||
        op.contains("split_sketch") || op.contains("dependent") || op.contains("neutral_plane2"))
        return false;
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_DRAFT);
    text(root, PRO_E_STD_FEATURE_NAME, wide(label).c_str());
    integer(root, PRO_E_DRAFT_TWEAK_OR_INTERSEC, PRO_DRAFT_UI_INTERSECT);
    integer(root, PRO_E_DRAFT_EXTEND, PRO_DRAFT_UI_NO_EXTEND);
    integer(root, PRO_E_DRAFT_SPLIT, PRO_DRAFT_UI_SPLIT_NONE);
    integer(root, PRO_E_DRAFT_CONSTANT_OR_VARIABLE, PRO_DRAFT_UI_CONSTANT);
    integer(root, PRO_E_DRAFT_INCLUDE_TANGENT,
            op.value("include_tangent", false) ? PRO_DRAFT_UI_INC_TANG : PRO_DRAFT_UI_NOT_INC_TANG);

    surface_collection(node(root, PRO_E_STD_SURF_COLLECTION_APPL), surf_refs);

    ProSelection neutral = nullptr;
    if (neutral_ref.is_object() && neutral_ref.value("kind", "") == "datum_plane" &&
        neutral_ref.contains("axis") && neutral_ref["axis"].is_string()) {
        std::string ax = neutral_ref["axis"].get<std::string>();
        int idx = (ax == "x" || ax == "X") ? 0 : (ax == "y" || ax == "Y") ? 1 : 2;
        std::array<int, 3> dtm = get_principal_datum_sids(session, board);
        if (dtm[static_cast<size_t>(idx)] >= 0)
            neutral = selection(dtm[static_cast<size_t>(idx)], PRO_SURFACE);
    } else if (neutral_ref.is_object() && neutral_ref.value("kind", "") == "surface" &&
               neutral_ref.contains("id") && neutral_ref["id"].is_number_integer()) {
        neutral = selection(neutral_ref["id"].get<int>(), PRO_SURFACE);
    }
    if (!neutral)
        neutral = resolve(neutral_ref);
    ProElement direction = node(root, PRO_E_DIRECTION_COMPOUND);
    ref(direction, PRO_E_DIRECTION_REFERENCE, neutral);
    integer(direction, PRO_E_DIRECTION_FLIP,
            op.value("flip", false) ? PRO_DIRECTION_FLIP_AGAINST : PRO_DIRECTION_FLIP_ALONG);

    ProElement side = node(root, PRO_E_DRAFT_SIDE_1);
    integer(side, PRO_E_DRAFT_NEUTRAL_OBJECT_TYPE_1, PRO_DRAFT_UI_PLANE);
    ref(side, PRO_E_DRAFT_NEUTRAL_PLANE_1, neutral);
    ProSelectionFree(&neutral);
    integer(side, PRO_E_DRAFT_DEPENDENT_1, PRO_DRAFT_UI_INDEPENDENT);
    real(side, PRO_E_DRAFT_ANGLE_1, angle_deg);

    ProFeature f = create(root);
    ProElementFree(&root);
    aliases[label] = {{"feature_id", f.id}, {"type", "draft"}};
    return true;
}

// Resolve a feature handle on active `board` by label/alias/name (strips optional leading '@').
bool find_feature_by_label(const std::string &raw_name, ProFeature &out_feat) {
    std::string nm = raw_name;
    if (!nm.empty() && nm[0] == '@')
        nm = nm.substr(1);
    if (nm.empty())
        return false;
    if (aliases.contains(nm) && aliases[nm].is_object() &&
        aliases[nm].contains("feature_id") && aliases[nm]["feature_id"].is_number_integer()) {
        int fid = aliases[nm]["feature_id"].get<int>();
        if (ProFeatureInit(static_cast<ProSolid>(board), fid, &out_feat) == PRO_TK_NO_ERROR)
            return true;
    }
    struct FeatNameFind {
        std::string want_up;
        ProFeature found = {};
        bool ok = false;
    } fnf;
    fnf.want_up = nm;
    std::transform(fnf.want_up.begin(), fnf.want_up.end(), fnf.want_up.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    auto cb = [](ProFeature *f, ProError st, ProAppData d) -> ProError {
        if (st != PRO_TK_NO_ERROR)
            return PRO_TK_NO_ERROR;
        auto *p = static_cast<FeatNameFind *>(d);
        ProName pn = {};
        if (ProModelitemNameGet(f, pn) == PRO_TK_NO_ERROR) {
            std::string s = utf8(pn);
            std::transform(s.begin(), s.end(), s.begin(),
                           [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
            if (s == p->want_up) {
                p->found = *f;
                p->ok = true;
                return PRO_TK_USER_ABORT;
            }
        }
        return PRO_TK_NO_ERROR;
    };
    ProSolidFeatVisit(static_cast<ProSolid>(board), cb, nullptr, &fnf);
    if (fnf.ok) {
        out_feat = fnf.found;
        return true;
    }
    return false;
}

// Execute PRO_FEAT_REPLACE_SURF (ProReplace.h:14-48) on active `board`.
void execute_replace_surface(DaemonSessionState &session, const J &op, const std::string &label) {
    const J *tgt_spec = nullptr;
    for (const char *k : {"target_face", "replaced_face", "face", "replaced_surface"}) {
        if (op.contains(k) && !op[k].is_null()) {
            tgt_spec = &op[k];
            break;
        }
    }
    const J *rep_spec = nullptr;
    for (const char *k :
         {"replacement", "replacement_surface", "replacement_quilt", "quilt", "with"}) {
        if (op.contains(k) && !op[k].is_null()) {
            rep_spec = &op[k];
            break;
        }
    }
    if (!tgt_spec || !rep_spec)
        throw std::runtime_error(
            "replace_surface requires both 'target_face' and 'replacement' references.");

    // 1. Resolve replaced solid surface (PRO_SURFACE)
    int tgt_sid = -1;
    if (tgt_spec->is_number_integer()) {
        tgt_sid = tgt_spec->get<int>();
    } else if (tgt_spec->is_object() && tgt_spec->value("kind", "") == "surface" &&
               tgt_spec->contains("id")) {
        tgt_sid = (*tgt_spec)["id"].get<int>();
    } else if (tgt_spec->is_object()) {
        J resolved = resolve_selector_v2(session, board, *tgt_spec, "face");
        if (resolved.empty() || !resolved[0].contains("id"))
            throw std::runtime_error("replace_surface: target_face selector matched no surface.");
        tgt_sid = resolved[0]["id"].get<int>();
    }
    if (tgt_sid <= 0)
        throw std::runtime_error("replace_surface: invalid target_face surface id.");

    // 2. Resolve replacement quilt (PRO_QUILT) or surface (PRO_SURFACE)
    int rep_id = -1;
    ProType rep_type = PRO_SURFACE;

    auto extract_geom_from_feature = [&](ProFeature &feat, bool prefer_quilt) -> bool {
        auto gcb = [](ProGeomitem *gi, ProError gst, ProAppData d) -> ProError {
            if (gst == PRO_TK_NO_ERROR) {
                *static_cast<int *>(d) = gi->id;
                return PRO_TK_USER_ABORT;
            }
            return PRO_TK_NO_ERROR;
        };
        if (prefer_quilt) {
            int qid = -1;
            ProFeatureGeomitemVisit(&feat, PRO_QUILT, gcb, nullptr, &qid);
            if (qid > 0) {
                rep_id = qid;
                rep_type = PRO_QUILT;
                return true;
            }
        }
        int sid = -1;
        ProFeatureGeomitemVisit(&feat, PRO_SURFACE, gcb, nullptr, &sid);
        if (sid > 0) {
            rep_id = sid;
            rep_type = PRO_SURFACE;
            return true;
        }
        if (!prefer_quilt) {
            int qid = -1;
            ProFeatureGeomitemVisit(&feat, PRO_QUILT, gcb, nullptr, &qid);
            if (qid > 0) {
                rep_id = qid;
                rep_type = PRO_QUILT;
                return true;
            }
        }
        return false;
    };

    if (rep_spec->is_string()) {
        ProFeature rf = {};
        if (!find_feature_by_label(rep_spec->get<std::string>(), rf) ||
            !extract_geom_from_feature(rf, true)) {
            throw std::runtime_error("replace_surface: replacement feature/quilt not found: " +
                                     rep_spec->get<std::string>());
        }
    } else if (rep_spec->is_number_integer()) {
        rep_id = rep_spec->get<int>();
        rep_type = PRO_SURFACE;
    } else if (rep_spec->is_object()) {
        std::string rk = rep_spec->value("kind", "");
        if (rk == "quilt" && rep_spec->contains("id")) {
            rep_id = (*rep_spec)["id"].get<int>();
            rep_type = PRO_QUILT;
        } else if (rk == "surface" && rep_spec->contains("id")) {
            rep_id = (*rep_spec)["id"].get<int>();
            rep_type = PRO_SURFACE;
        } else if (rep_spec->contains("feature") && (*rep_spec)["feature"].is_string() &&
                   !rep_spec->contains("select")) {
            ProFeature rf = {};
            if (!find_feature_by_label((*rep_spec)["feature"].get<std::string>(), rf) ||
                !extract_geom_from_feature(rf, true)) {
                throw std::runtime_error(
                    "replace_surface: replacement feature has no quilt or surface.");
            }
        } else if (rep_spec->contains("select")) {
            // Check if selector targets a quilt/datum feature exclusively
            bool handled_feat = false;
            if (rep_spec->contains("where") && (*rep_spec)["where"].is_object()) {
                const J &w = (*rep_spec)["where"];
                if (w.size() == 1 && w.contains("feature") && w["feature"].is_string()) {
                    ProFeature rf = {};
                    if (find_feature_by_label(w["feature"].get<std::string>(), rf) &&
                        extract_geom_from_feature(rf, true)) {
                        handled_feat = true;
                    }
                }
            }
            if (!handled_feat) {
                J resolved = resolve_selector_v2(session, board, *rep_spec, "face");
                if (resolved.empty() || !resolved[0].contains("id"))
                    throw std::runtime_error(
                        "replace_surface: replacement selector matched no surface.");
                rep_id = resolved[0]["id"].get<int>();
                rep_type = PRO_SURFACE;
            }
        }
    }

    if (rep_id <= 0)
        throw std::runtime_error("replace_surface: failed to resolve replacement quilt/surface.");

    ProSelection tgt_sel = selection(tgt_sid, PRO_SURFACE);
    ProSelection rep_sel = selection(rep_id, rep_type);
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_REPLACE_SURF);
    ref(root, PRO_E_STD_REPLACED_SURF, tgt_sel);
    ref(root, PRO_E_STD_REPLACEMENT_SURF, rep_sel);
    if (rep_type == PRO_QUILT && op.value("keep_quilt", true)) {
        integer(root, PRO_E_STD_KEEP_QUILT, 1);
    }
    ProSelectionFree(&tgt_sel);
    ProSelectionFree(&rep_sel);

    ProFeature f = create(root);
    ProElementFree(&root);

    std::wstring wn = wide(label);
    if (wn.size() >= PRO_NAME_SIZE)
        wn = wn.substr(0, PRO_NAME_SIZE - 1);
    ProName pn = {};
    wcscpy_s(pn, PRO_NAME_SIZE, wn.c_str());
    ProModelitemNameSet(&f, pn);

    aliases[label] = {
        {"feature_id", f.id},
        {"type", "replace_surface"},
        {"replaced_surface_id", tgt_sid},
        {"replacement_id", rep_id},
        {"replacement_type", rep_type == PRO_QUILT ? "quilt" : "surface"},
    };
}

// Resolve a datum plane / quilt / surface reference used by split_body & mirror_feature.
bool resolve_plane_or_quilt_ref(DaemonSessionState &session, const J &spec, int &out_id,
                                ProType &out_type, bool prefer_quilt = true) {
    auto extract_from_feat = [&](ProFeature &feat) -> bool {
        auto gcb = [](ProGeomitem *gi, ProError gst, ProAppData d) -> ProError {
            if (gst == PRO_TK_NO_ERROR) {
                *static_cast<int *>(d) = gi->id;
                return PRO_TK_USER_ABORT;
            }
            return PRO_TK_NO_ERROR;
        };
        if (prefer_quilt) {
            int qid = -1;
            ProFeatureGeomitemVisit(&feat, PRO_QUILT, gcb, nullptr, &qid);
            if (qid > 0) {
                out_id = qid;
                out_type = PRO_QUILT;
                return true;
            }
        }
        int sid = -1;
        ProFeatureGeomitemVisit(&feat, PRO_SURFACE, gcb, nullptr, &sid);
        if (sid > 0) {
            out_id = sid;
            out_type = PRO_SURFACE;
            return true;
        }
        if (!prefer_quilt) {
            int qid = -1;
            ProFeatureGeomitemVisit(&feat, PRO_QUILT, gcb, nullptr, &qid);
            if (qid > 0) {
                out_id = qid;
                out_type = PRO_QUILT;
                return true;
            }
        }
        return false;
    };

    if (spec.is_number_integer()) {
        out_id = spec.get<int>();
        out_type = PRO_SURFACE;
        return out_id > 0;
    }
    if (spec.is_string()) {
        std::string s = spec.get<std::string>();
        std::string up = s;
        std::transform(up.begin(), up.end(), up.begin(),
                       [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
        // Check canonical Z-up principal shorthands first (XY/TOP=+Z, XZ/FRONT=-Y, YZ/RIGHT=+X)
        if (up == "XY" || up == "XZ" || up == "YZ" || up == "TOP" || up == "FRONT" ||
            up == "RIGHT") {
            std::string cp = canonical_plane_str(up);
            std::array<int, 3> dtm = get_principal_datum_sids(session, board);
            int idx = (cp == "YZ") ? 0 : (cp == "XZ") ? 1 : 2;
            if (dtm[static_cast<size_t>(idx)] >= 0) {
                out_id = dtm[static_cast<size_t>(idx)];
                out_type = PRO_SURFACE;
                return true;
            }
        }
        // Try feature name lookup (matches custom @datum_plane / @quilt labels)
        ProFeature f = {};
        if (find_feature_by_label(s, f) && extract_from_feat(f))
            return true;
        return false;
    }
    if (spec.is_object()) {
        std::string kind = spec.value("kind", "");
        if (kind == "quilt" && spec.contains("id") && spec["id"].is_number_integer()) {
            out_id = spec["id"].get<int>();
            out_type = PRO_QUILT;
            return out_id > 0;
        }
        if (kind == "surface" && spec.contains("id") && spec["id"].is_number_integer()) {
            out_id = spec["id"].get<int>();
            out_type = PRO_SURFACE;
            return out_id > 0;
        }
        if (kind == "datum_plane" && spec.contains("axis") && spec["axis"].is_string()) {
            std::string ax = spec["axis"].get<std::string>();
            int idx = (ax == "x" || ax == "X") ? 0 : (ax == "y" || ax == "Y") ? 1 : 2;
            std::array<int, 3> dtm = get_principal_datum_sids(session, board);
            if (dtm[static_cast<size_t>(idx)] >= 0) {
                out_id = dtm[static_cast<size_t>(idx)];
                out_type = PRO_SURFACE;
                return true;
            }
        }
        if (spec.contains("feature") && spec["feature"].is_string() && !spec.contains("select")) {
            ProFeature f = {};
            if (find_feature_by_label(spec["feature"].get<std::string>(), f) &&
                extract_from_feat(f))
                return true;
        }
        if (spec.contains("select")) {
            J resolved = resolve_selector_v2(session, board, spec, "face");
            if (!resolved.empty()) {
                return resolve_plane_or_quilt_ref(session, resolved[0], out_id, out_type,
                                                  prefer_quilt);
            }
        }
        // Generic native ref fallback
        ProSelection sel = resolve(spec);
        if (sel) {
            ProModelitem mi = {};
            bool ok = (ProSelectionModelitemGet(sel, &mi) == PRO_TK_NO_ERROR && mi.id > 0);
            ProSelectionFree(&sel);
            if (ok) {
                out_id = mi.id;
                out_type = mi.type;
                return true;
            }
        }
    }
    return false;
}

// Execute native PRO_FEAT_SPLIT_BODY (ProSplitBody.h) on active `board`.
void execute_split_body(DaemonSessionState &session, const J &op, const std::string &label) {
    const J *tool_spec = nullptr;
    for (const char *k : {"splitting_object", "split_plane", "plane", "surface", "quilt",
                          "target_plane", "tool"}) {
        if (op.contains(k) && !op[k].is_null()) {
            tool_spec = &op[k];
            break;
        }
    }
    if (!tool_spec)
        throw std::runtime_error(
            "split_body requires 'splitting_object' (or 'split_plane'/'plane'/'surface'/'quilt').");

    int tool_id = -1;
    ProType tool_type = PRO_SURFACE;
    if (!resolve_plane_or_quilt_ref(session, *tool_spec, tool_id, tool_type, true) || tool_id <= 0)
        throw std::runtime_error("split_body: failed to resolve splitting_object reference.");

    int target_body_id = -1;
    if (op.contains("body_id") && op["body_id"].is_number_integer()) {
        target_body_id = op["body_id"].get<int>();
    } else {
        ProSolidBody def_b = {};
        if (ProSolidDefaultBodyGet(static_cast<ProSolid>(board), &def_b) == PRO_TK_NO_ERROR &&
            def_b.id > 0) {
            target_body_id = def_b.id;
        } else {
            ProSolidBody *bodies = nullptr;
            if (ProSolidBodiesCollect(static_cast<ProSolid>(board), &bodies) == PRO_TK_NO_ERROR &&
                bodies) {
                int nb = 0;
                ProArraySizeGet(reinterpret_cast<ProArray>(bodies), &nb);
                for (int i = 0; i < nb; ++i) {
                    ProSolidBodyState st = PRO_BODY_STATE_NONE;
                    if (ProSolidBodyStateGet(&bodies[i], &st) == PRO_TK_NO_ERROR &&
                        st == PRO_BODY_STATE_ACTIVE) {
                        target_body_id = bodies[i].id;
                        break;
                    }
                }
                ProArrayFree(reinterpret_cast<ProArray *>(&bodies));
            }
        }
    }
    if (target_body_id <= 0)
        throw std::runtime_error("split_body: no active solid body found to split.");

    ProSelection body_sel = selection(target_body_id, PRO_BODY);
    ProSelection tool_sel = selection(tool_id, tool_type);

    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_SPLIT_BODY);
    text(root, PRO_E_STD_FEATURE_NAME, wide(label).c_str());
    integer(root, PRO_E_SPLIT_BY_OPTION, PRO_SPLIT_BY_SPLITTING_OBJ);
    integer(root, PRO_E_SPLIT_BODY_TYPE, PRO_SPLIT_BODY);
    ProElement sb = node(root, PRO_E_SPLIT_BODY);
    ref(sb, PRO_E_SPLIT_TARGET_BODY, body_sel);
    ref(sb, PRO_E_SPLIT_BODY_REF, tool_sel);
    int slice_opt = PRO_E_SPLIT_BODY_SLICE_FIRST_OPT;
    if (op.contains("slice_side") && op["slice_side"].is_number_integer() &&
        op["slice_side"].get<int>() == 2) {
        slice_opt = PRO_E_SPLIT_BODY_SLICE_SECOND_OPT;
    } else if (op.contains("slice_side") && op["slice_side"].is_string() &&
               (op["slice_side"].get<std::string>() == "second" ||
                op["slice_side"].get<std::string>() == "side2")) {
        slice_opt = PRO_E_SPLIT_BODY_SLICE_SECOND_OPT;
    }
    integer(sb, PRO_E_SPLIT_BODY_SLICE_OPT, slice_opt);
    integer(sb, PRO_E_SPLIT_TOOL_EXTEND_OPT,
            op.value("extend_tool", true) ? PRO_E_SPLIT_TOOL_EXTEND_OPT_YES
                                          : PRO_E_SPLIT_TOOL_EXTEND_OPT_NO);

    ProSelectionFree(&body_sel);
    ProSelectionFree(&tool_sel);

    ProFeature f = create(root);
    ProElementFree(&root);

    std::vector<int> active_ids;
    ProSolidBody *bodies = nullptr;
    if (ProSolidBodiesCollect(static_cast<ProSolid>(board), &bodies) == PRO_TK_NO_ERROR && bodies) {
        int nb = 0;
        ProArraySizeGet(reinterpret_cast<ProArray>(bodies), &nb);
        for (int i = 0; i < nb; ++i) {
            ProSolidBodyState st = PRO_BODY_STATE_NONE;
            if (ProSolidBodyStateGet(&bodies[i], &st) == PRO_TK_NO_ERROR &&
                st == PRO_BODY_STATE_ACTIVE)
                active_ids.push_back(bodies[i].id);
        }
        ProArrayFree(reinterpret_cast<ProArray *>(&bodies));
    }

    aliases[label] = {
        {"feature_id", f.id},
        {"type", "split_body"},
        {"target_body_id", target_body_id},
        {"active_body_ids", active_ids},
    };
}

// Execute native PRO_FEAT_REMOVEBODY (ProRemoveBody.h) on active `board`.
void execute_remove_body(DaemonSessionState &, const J &op, const std::string &label) {
    std::vector<int> all_active;
    ProSolidBody *bodies = nullptr;
    if (ProSolidBodiesCollect(static_cast<ProSolid>(board), &bodies) == PRO_TK_NO_ERROR && bodies) {
        int nb = 0;
        ProArraySizeGet(reinterpret_cast<ProArray>(bodies), &nb);
        for (int i = 0; i < nb; ++i) {
            ProSolidBodyState st = PRO_BODY_STATE_NONE;
            if (ProSolidBodyStateGet(&bodies[i], &st) == PRO_TK_NO_ERROR &&
                st == PRO_BODY_STATE_ACTIVE)
                all_active.push_back(bodies[i].id);
        }
        ProArrayFree(reinterpret_cast<ProArray *>(&bodies));
    }
    if (all_active.empty())
        throw std::runtime_error("remove_body: model has no active bodies.");

    std::vector<int> to_remove;
    if (op.contains("body_id") && op["body_id"].is_number_integer()) {
        to_remove.push_back(op["body_id"].get<int>());
    } else if (op.contains("body_ids") && op["body_ids"].is_array()) {
        for (const auto &v : op["body_ids"]) {
            if (v.is_number_integer())
                to_remove.push_back(v.get<int>());
        }
    } else if (op.contains("body_index") && op["body_index"].is_number_integer()) {
        int idx = op["body_index"].get<int>();
        if (idx < 0 || static_cast<size_t>(idx) >= all_active.size())
            throw std::runtime_error("remove_body: body_index out of range.");
        to_remove.push_back(all_active[static_cast<size_t>(idx)]);
    } else if (op.contains("keep_body_id") && op["keep_body_id"].is_number_integer()) {
        int keep = op["keep_body_id"].get<int>();
        for (int bid : all_active) {
            if (bid != keep)
                to_remove.push_back(bid);
        }
    } else {
        throw std::runtime_error(
            "remove_body requires 'body_id', 'body_ids', 'body_index', or 'keep_body_id'.");
    }

    if (to_remove.empty())
        throw std::runtime_error("remove_body: no target body resolved for removal.");

    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_REMOVEBODY);
    text(root, PRO_E_STD_FEATURE_NAME, wide(label).c_str());

    ProElement bsel_elem = node(root, PRO_E_BODY_SELECT);
    ProReference *refs = nullptr;
    CK(ProArrayAlloc(0, sizeof(ProReference), 1, reinterpret_cast<ProArray *>(&refs)));
    for (int bid : to_remove) {
        ProSelection sel = selection(bid, PRO_BODY);
        ProReference r = nullptr;
        ProError rerr = ProSelectionToReference(sel, &r);
        ProSelectionFree(&sel);
        if (rerr != PRO_TK_NO_ERROR || !r) {
            ProArrayFree(reinterpret_cast<ProArray *>(&refs));
            ProElementFree(&root);
            throw std::runtime_error("remove_body: failed to build body reference for id=" +
                                     std::to_string(bid));
        }
        ProArrayObjectAdd(reinterpret_cast<ProArray *>(&refs), PRO_VALUE_UNUSED, 1, &r);
    }
    ProError set_err = ProElementReferencesSet(bsel_elem, refs);
    ProArrayFree(reinterpret_cast<ProArray *>(&refs));
    if (set_err != PRO_TK_NO_ERROR) {
        ProElementFree(&root);
        check(set_err, "remove_body_refs");
    }

    ProFeature f = create(root);
    ProElementFree(&root);
    aliases[label] = {
        {"feature_id", f.id},
        {"type", "remove_body"},
        {"removed_body_ids", to_remove},
    };
}

// Execute FMX ProFlexMirror for solid feature surfaces (when mirror target is a solid feature).
void execute_flex_mirror_feature(DaemonSessionState &session, const J &op,
                                 const std::string &label, const std::vector<int> &surf_ids,
                                 int plane_sid) {
    if (surf_ids.empty())
        throw std::runtime_error("mirror_feature: target feature owns no surfaces to mirror.");

    J surf_refs = J::array();
    for (int sid : surf_ids)
        surf_refs.push_back({{"kind", "surface"}, {"id", sid}});

    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_GROUP_HEAD);
    text(root, PRO_E_STD_FEATURE_NAME, wide(label).c_str());

    ProElement refs_node = node(root, PRO_E_MGF_REFS);
    surface_collection(node(refs_node, PRO_E_STD_SURF_COLLECTION_APPL), surf_refs);
    ProSelection pl_sel = selection(plane_sid, PRO_SURFACE);
    ref(refs_node, PRO_E_MGF_MIRROR_PLANE, pl_sel);
    ProSelectionFree(&pl_sel);

    ProElement opts = node(root, PRO_E_FLEX_OPTS_CMPND);
    integer(opts, PRO_E_FLEX_ATTACH_GEOM,
            op.value("attach", true) ? PRO_FLEXMODEL_OPT_YES : PRO_FLEXMODEL_OPT_NO);
    integer(opts, PRO_E_FLEX_CR_RND_GEOM, PRO_FLEXMODEL_OPT_YES);
    integer(opts, PRO_E_FLEX_KEEP_ORIG_GEOM,
            op.value("keep_original", true) ? PRO_FLEXMODEL_OPT_YES : PRO_FLEXMODEL_OPT_NO);
    integer(opts, PRO_E_FLEX_PROPAGATE_TANGENCY, PRO_FLEXMODEL_OPT_YES);

    ProModelitem mdl_item = {};
    CK(ProMdlToModelitem(board, &mdl_item));
    ProSelection mdl_sel = nullptr;
    CK(ProSelectionAlloc(nullptr, &mdl_item, &mdl_sel));
    ProFeatureCreateOptions *copts = nullptr;
    CK(ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, reinterpret_cast<ProArray *>(&copts)));
    copts[0] = PRO_FEAT_CR_NO_OPTS;
    ProFeature f = {};
    ProErrorlist es = {};
    ProError err = ProFeatureWithoptionsCreate(mdl_sel, root, copts, PRO_REGEN_NO_FLAGS, &f, &es);
    ProArrayFree(reinterpret_cast<ProArray *>(&copts));
    ProSelectionFree(&mdl_sel);
    ProElementFree(&root);
    if (err == PRO_TK_NO_LICENSE) {
        throw std::runtime_error(
            "CAPABILITY_UNAVAILABLE: Flexible Modeling (FMX) license is required for solid "
            "feature mirror_feature (PRO_TK_NO_LICENSE=-40). Use whole-part mirror or symmetric "
            "modeling instead.");
    }
    errors(es);
    check(err, "flex_mirror_feature");
    aliases[label] = {
        {"feature_id", f.id},
        {"type", "mirror_feature"},
        {"implementation", "flex_mirror"},
        {"mirrored_surfaces", static_cast<int>(surf_ids.size())},
    };
    (void)session;
}

// Execute modify_dim: in-place parametric dimension modification + regeneration verification.
void execute_modify_dim(DaemonSessionState &, const J &op, const std::string &label) {
    J items = J::array();
    if (op.contains("values") && op["values"].is_array() && !op["values"].empty()) {
        items = op["values"];
    } else {
        items.push_back(op);
    }

    struct DimRec {
        ProDimension dim = {};
        std::string sym_up;
        double old_val = 0.0;
    };

    auto collect_dims_for_feature = [](ProFeature &feat) {
        std::vector<DimRec> out;
        auto cb = [](ProDimension *d, ProError st, ProAppData data) -> ProError {
            if (st != PRO_TK_NO_ERROR)
                return PRO_TK_NO_ERROR;
            auto *vec = static_cast<std::vector<DimRec> *>(data);
            DimRec r;
            r.dim = *d;
            ProName sn = {};
            if (ProDimensionSymbolGet(d, sn) == PRO_TK_NO_ERROR) {
                r.sym_up = utf8(sn);
                std::transform(r.sym_up.begin(), r.sym_up.end(), r.sym_up.begin(),
                               [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
            }
            ProDimensionValueGet(d, &r.old_val);
            vec->push_back(std::move(r));
            return PRO_TK_NO_ERROR;
        };
        ProFeatureDimensionVisit(&feat, cb, nullptr, &out);
        return out;
    };

    auto collect_all_model_dims = []() {
        std::vector<DimRec> out;
        auto cb = [](ProDimension *d, ProError st, ProAppData data) -> ProError {
            if (st != PRO_TK_NO_ERROR)
                return PRO_TK_NO_ERROR;
            auto *vec = static_cast<std::vector<DimRec> *>(data);
            DimRec r;
            r.dim = *d;
            ProName sn = {};
            if (ProDimensionSymbolGet(d, sn) == PRO_TK_NO_ERROR) {
                r.sym_up = utf8(sn);
                std::transform(r.sym_up.begin(), r.sym_up.end(), r.sym_up.begin(),
                               [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
            }
            ProDimensionValueGet(d, &r.old_val);
            vec->push_back(std::move(r));
            return PRO_TK_NO_ERROR;
        };
        ProSolidDimensionVisit(static_cast<ProSolid>(board), PRO_B_FALSE, cb, nullptr, &out);
        return out;
    };

    std::vector<DimRec> cached_all_dims;
    bool loaded_all_dims = false;
    J modified_list = J::array();

    for (const auto &it : items) {
        if (!it.is_object())
            throw std::runtime_error("modify_dim item must be an object.");

        ProDimension target_dim = {};
        bool found = false;
        double old_val = 0.0;
        std::string matched_sym;

        int explicit_id = -1;
        if (it.contains("id") && it["id"].is_number_integer())
            explicit_id = it["id"].get<int>();
        else if (it.contains("dim_id") && it["dim_id"].is_number_integer())
            explicit_id = it["dim_id"].get<int>();

        std::string want_sym;
        if (it.contains("symbol") && it["symbol"].is_string()) {
            want_sym = it["symbol"].get<std::string>();
            std::transform(want_sym.begin(), want_sym.end(), want_sym.begin(),
                           [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
        }

        if (explicit_id > 0) {
            if (ProModelitemInit(board, explicit_id, PRO_DIMENSION, &target_dim) != PRO_TK_NO_ERROR)
                throw std::runtime_error("modify_dim: dimension id not found: " +
                                         std::to_string(explicit_id));
            CK(ProDimensionValueGet(&target_dim, &old_val));
            ProName sn = {};
            if (ProDimensionSymbolGet(&target_dim, sn) == PRO_TK_NO_ERROR)
                matched_sym = utf8(sn);
            found = true;
        } else if (it.contains("feature") && it["feature"].is_string() &&
                   !it["feature"].get<std::string>().empty()) {
            ProFeature feat = {};
            std::string fname = it["feature"].get<std::string>();
            if (!find_feature_by_label(fname, feat))
                throw std::runtime_error("modify_dim: feature not found: " + fname);
            auto fdims = collect_dims_for_feature(feat);
            if (fdims.empty())
                throw std::runtime_error("modify_dim: feature has no editable dimensions: " +
                                         fname);
            if (!want_sym.empty()) {
                for (const auto &dr : fdims) {
                    if (dr.sym_up == want_sym) {
                        target_dim = dr.dim;
                        old_val = dr.old_val;
                        matched_sym = dr.sym_up;
                        found = true;
                        break;
                    }
                }
            } else {
                int idx = it.value("dim_index", 0);
                if (idx < 0 || static_cast<size_t>(idx) >= fdims.size())
                    throw std::runtime_error("modify_dim: dim_index out of range for feature " +
                                             fname);
                target_dim = fdims[static_cast<size_t>(idx)].dim;
                old_val = fdims[static_cast<size_t>(idx)].old_val;
                matched_sym = fdims[static_cast<size_t>(idx)].sym_up;
                found = true;
            }
        } else if (!want_sym.empty()) {
            if (!loaded_all_dims) {
                cached_all_dims = collect_all_model_dims();
                loaded_all_dims = true;
            }
            for (const auto &dr : cached_all_dims) {
                if (dr.sym_up == want_sym) {
                    target_dim = dr.dim;
                    old_val = dr.old_val;
                    matched_sym = dr.sym_up;
                    found = true;
                    break;
                }
            }
        } else {
            throw std::runtime_error(
                "modify_dim requires 'id'/'dim_id', 'symbol', or 'feature' to identify target dimension.");
        }

        if (!found)
            throw std::runtime_error("modify_dim: target dimension not found (symbol=" + want_sym +
                                     ").");

        double new_val = old_val;
        bool has_abs = false;
        for (const char *vk : {"value", "value_mm", "new_value"}) {
            if (it.contains(vk) && it[vk].is_number()) {
                new_val = it[vk].get<double>();
                has_abs = true;
                break;
            }
        }
        if (!has_abs) {
            bool has_delta = false;
            for (const char *dk : {"delta_mm", "delta"}) {
                if (it.contains(dk) && it[dk].is_number()) {
                    new_val = old_val + it[dk].get<double>();
                    has_delta = true;
                    break;
                }
            }
            if (!has_delta)
                throw std::runtime_error(
                    "modify_dim requires 'value'/'value_mm'/'new_value' or 'delta'/'delta_mm'.");
        }
        if (!std::isfinite(new_val))
            throw std::runtime_error("modify_dim: computed dimension value is non-finite.");

        CK(ProDimensionValueSet(&target_dim, new_val));
        modified_list.push_back({{"id", target_dim.id},
                                 {"symbol", matched_sym},
                                 {"old_value", old_val},
                                 {"new_value", new_val}});
    }

    ProError rerr = ProSolidRegenerate(static_cast<ProSolid>(board), PRO_REGEN_NO_FLAGS);
    if (rerr != PRO_TK_NO_ERROR)
        check(rerr, "modify_dim_regenerate");
    aliases[label] = {
        {"type", "modify_dim"},
        {"modified_dims", std::move(modified_list)},
    };
}

// Execute one v2 op against active `board`, adapting compact v2 DSL & Selector v2 to native ops.
void execute_v2_op(DaemonSessionState &session, const J &raw_op, int op_index,
                   std::vector<std::string> &created_labels) {
    J op = flatten_op(raw_op, op_index);
    std::string kind = op.at("op").get<std::string>();
    std::string label = op.at("label").get<std::string>();

    // Built-in v2 native ops not in legacy generic_dispatch
    if (kind == "set_accuracy") {
        double acc = op.value("accuracy_mm", op.value("accuracy", 0.001));
        CK(apply_absolute_accuracy_mm(session, board, acc));
        created_labels.push_back(label);
        return;
    }
    if (kind == "replace_surface") {
        execute_replace_surface(session, op, label);
        created_labels.push_back(label);
        session.invalidate_topo_cache(board);
        return;
    }
    if (kind == "split_body") {
        execute_split_body(session, op, label);
        created_labels.push_back(label);
        session.invalidate_topo_cache(board);
        return;
    }
    if (kind == "remove_body") {
        execute_remove_body(session, op, label);
        created_labels.push_back(label);
        session.invalidate_topo_cache(board);
        return;
    }
    if (kind == "modify_dim") {
        execute_modify_dim(session, op, label);
        created_labels.push_back(label);
        session.invalidate_topo_cache(board);
        return;
    }
    if (kind == "import_geometry") {
        throw std::runtime_error(
            "import_geometry must be the first operation of a create=true plan (or invoke v2_import directly).");
    }

    // Normalize revolve / revolve_cut
    if (kind == "revolve" || kind == "revolve_cut") {
        bool is_cut = (kind == "revolve_cut") || (op.value("mode", "add") == "cut");
        if (!op.contains("sketch") && op.contains("profile") && op["profile"].is_object()) {
            double off = op.value("offset_mm", op.value("offset", 0.0));
            std::string sk_label = label + "_sk";
            std::string plane_s = "XY";
            bool use_plane_ref = false;
            J plane_ref_val;
            if (op.contains("plane") && op["plane"].is_string()) {
                std::string raw_plane = op["plane"].get<std::string>();
                std::string up = raw_plane;
                std::transform(up.begin(), up.end(), up.begin(),
                               [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
                if (up == "XY" || up == "XZ" || up == "YZ" || up == "TOP" || up == "FRONT" ||
                    up == "RIGHT") {
                    plane_s = canonical_plane_str(raw_plane);
                } else {
                    int psid = -1;
                    ProType pt = PRO_SURFACE;
                    if (resolve_plane_or_quilt_ref(session, op["plane"], psid, pt, false) &&
                        psid > 0) {
                        use_plane_ref = true;
                        plane_ref_val = J{{"kind", "surface"}, {"id", psid}};
                    } else {
                        plane_s = canonical_plane_str(raw_plane);
                    }
                }
            }
            double sk_tol = op.value("geometry_tolerance_mm", 0.001);
            J sk_op = build_sketch_from_profile(sk_label, plane_s, op["profile"], off, sk_tol);
            if (use_plane_ref) {
                sk_op.erase("plane");
                sk_op["plane_ref"] = plane_ref_val;
            } else if (op.contains("plane") && op["plane"].is_object()) {
                J pref = resolve_selector_v2(session, board, op["plane"], "face");
                if (!pref.empty()) {
                    sk_op.erase("plane");
                    sk_op["plane_ref"] = pref[0];
                }
            }
            operation_position = op_index;
            execute_operation(sk_op);
            op["sketch"] = sk_label;
        }
        if (op.contains("angle_deg") && !op.contains("angle"))
            op["angle"] = op["angle_deg"];
        if (op.contains("axis")) {
            if (op["axis"].is_object() && !op["axis"].contains("kind") &&
                op["axis"].contains("start") && op["axis"].contains("end")) {
                op["axis"] = J{{"kind", "sketch_points"},
                               {"start_mm", op["axis"]["start"]},
                               {"end_mm", op["axis"]["end"]}};
            } else if (op["axis"].is_string()) {
                std::string ax = op["axis"].get<std::string>();
                std::string ax_l = ax;
                std::transform(ax_l.begin(), ax_l.end(), ax_l.begin(),
                               [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                if (ax_l == "x" || ax_l == "u") {
                    op["axis"] = J{{"kind", "sketch_points"},
                                   {"start_mm", {0.0, 0.0}},
                                   {"end_mm", {10.0, 0.0}}};
                } else if (ax_l == "y" || ax_l == "z" || ax_l == "v") {
                    op["axis"] = J{{"kind", "sketch_points"},
                                   {"start_mm", {0.0, 0.0}},
                                   {"end_mm", {0.0, 10.0}}};
                } else {
                    op["axis"] = J{{"kind", "datum_axis_feature"}, {"label", ax}};
                }
            }
        }
        op["op"] = "revolve";
        op["mode"] = is_cut ? "cut" : op.value("mode", "add");
        operation_position = op_index;
        execute_operation(op);
        created_labels.push_back(label);
        session.invalidate_topo_cache(board);
        return;
    }

    // Normalize blend -> native loft
    if (kind == "blend") {
        op["op"] = "loft";
        if (!op.contains("sections") && op.contains("profiles"))
            op["sections"] = op["profiles"];
        operation_position = op_index;
        execute_operation(op);
        created_labels.push_back(label);
        session.invalidate_topo_cache(board);
        return;
    }

    // Normalize pattern -> axis_pattern | curve_pattern | dimension_pattern | linear_pattern
    if (kind == "pattern") {
        std::string ptype = op.value("pattern_type", op.value("type", ""));
        std::transform(ptype.begin(), ptype.end(), ptype.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (ptype.empty()) {
            if (op.contains("axis") || op.contains("increment_deg") || op.contains("angle_deg"))
                ptype = "axis";
            else if (op.contains("curve"))
                ptype = "curve";
            else if (op.contains("dimension_id"))
                ptype = "dimension";
            else
                ptype = "linear";
        }
        auto ensure_leader = [&]() {
            if (!op.contains("leader")) {
                if (op.contains("feature"))
                    op["leader"] = op["feature"];
                else if (op.contains("target"))
                    op["leader"] = op["target"];
            }
        };
        if (ptype == "axis" || ptype == "circular") {
            ensure_leader();
            if (!op.contains("increment_deg")) {
                if (op.contains("angle_deg"))
                    op["increment_deg"] = op["angle_deg"];
                else if (op.contains("spacing_deg"))
                    op["increment_deg"] = op["spacing_deg"];
                else if (op.contains("angle"))
                    op["increment_deg"] = op["angle"];
                else if (op.contains("count") && op["count"].is_number_integer() &&
                         op["count"].get<int>() > 0)
                    op["increment_deg"] = 360.0 / op["count"].get<int>();
            }
            if (op.contains("axis") && op["axis"].is_string()) {
                std::string ax = op["axis"].get<std::string>();
                if (!ax.empty() && ax[0] == '@')
                    ax = ax.substr(1);
                op["axis"] = J{{"kind", "datum_axis_feature"}, {"label", ax}};
            }
            op["op"] = "axis_pattern";
        } else if (ptype == "curve") {
            ensure_leader();
            if (!op.contains("spacing") && op.contains("spacing_mm"))
                op["spacing"] = op["spacing_mm"];
            op["op"] = "curve_pattern";
        } else if (ptype == "dimension") {
            if (!op.contains("feature")) {
                if (op.contains("leader"))
                    op["feature"] = op["leader"];
                else if (op.contains("target"))
                    op["feature"] = op["target"];
            }
            if (!op.contains("increment")) {
                if (op.contains("spacing_mm"))
                    op["increment"] = op["spacing_mm"];
                else if (op.contains("spacing"))
                    op["increment"] = op["spacing"];
            }
            op["op"] = "dimension_pattern";
        } else {
            ensure_leader();
            if (!op.contains("spacing") && op.contains("spacing_mm"))
                op["spacing"] = op["spacing_mm"];
            if (!op.contains("direction") && op.contains("dir"))
                op["direction"] = op["dir"];
            op["op"] = "linear_pattern";
        }
        operation_position = op_index;
        execute_operation(op);
        created_labels.push_back(label);
        session.invalidate_topo_cache(board);
        return;
    }

    // Normalize mirror_feature -> mirror (whole part / quilts / curves) or FMX flex_mirror (solid feature)
    if (kind == "mirror_feature") {
        const J *plane_spec = nullptr;
        if (op.contains("plane") && !op["plane"].is_null())
            plane_spec = &op["plane"];
        else if (op.contains("mirror_plane") && !op["mirror_plane"].is_null())
            plane_spec = &op["mirror_plane"];
        if (!plane_spec)
            throw std::runtime_error("mirror_feature requires 'plane' (or 'mirror_plane').");
        int plane_sid = -1;
        ProType plane_type = PRO_SURFACE;
        if (!resolve_plane_or_quilt_ref(session, *plane_spec, plane_sid, plane_type, false) ||
            plane_sid <= 0)
            throw std::runtime_error("mirror_feature: failed to resolve mirror plane.");

        bool whole_part = op.value("whole_part", false);
        std::vector<std::string> feat_labels;
        if (op.contains("feature") && op["feature"].is_string())
            feat_labels.push_back(op["feature"].get<std::string>());
        else if (op.contains("target") && op["target"].is_string())
            feat_labels.push_back(op["target"].get<std::string>());
        else if (op.contains("features") && op["features"].is_array()) {
            for (const auto &fl : op["features"])
                if (fl.is_string())
                    feat_labels.push_back(fl.get<std::string>());
        }

        if (whole_part || (feat_labels.empty() && !op.contains("references"))) {
            op["op"] = "mirror";
            op["plane"] = J{{"kind", "surface"}, {"id", plane_sid}};
            op["references"] = J::array({J{{"kind", "part"}}});
            operation_position = op_index;
            execute_operation(op);
            created_labels.push_back(label);
            session.invalidate_topo_cache(board);
            return;
        }

        if (!feat_labels.empty()) {
            // Inspect whether target features own quilts/curves (standard mirror) or solid surfaces (FMX flex mirror)
            J quilt_or_curve_refs = J::array();
            std::vector<int> solid_surf_ids;
            for (const auto &fl : feat_labels) {
                ProFeature tf = {};
                if (!find_feature_by_label(fl, tf))
                    throw std::runtime_error("mirror_feature: feature not found: " + fl);
                J owned_q = J::array();
                ProFeatureGeomitemVisit(&tf, PRO_QUILT, collect_geom_ids, nullptr, &owned_q);
                if (!owned_q.empty()) {
                    for (const auto &q : owned_q)
                        quilt_or_curve_refs.push_back({{"kind", "quilt"}, {"id", q.at("id")}});
                    continue;
                }
                J owned_c = J::array();
                ProFeatureGeomitemVisit(&tf, PRO_CURVE, collect_geom_ids, nullptr, &owned_c);
                if (!owned_c.empty()) {
                    for (const auto &c : owned_c)
                        quilt_or_curve_refs.push_back({{"kind", "curve"}, {"id", c.at("id")}});
                    continue;
                }
                J owned_s = J::array();
                ProFeatureGeomitemVisit(&tf, PRO_SURFACE, collect_geom_ids, nullptr, &owned_s);
                for (const auto &s : owned_s) {
                    if (s.contains("id") && s["id"].is_number_integer())
                        solid_surf_ids.push_back(s["id"].get<int>());
                }
            }
            if (!quilt_or_curve_refs.empty() && solid_surf_ids.empty()) {
                op["op"] = "mirror";
                op["plane"] = J{{"kind", "surface"}, {"id", plane_sid}};
                op["references"] = std::move(quilt_or_curve_refs);
                operation_position = op_index;
                execute_operation(op);
                created_labels.push_back(label);
                session.invalidate_topo_cache(board);
                return;
            }
            execute_flex_mirror_feature(session, op, label, solid_surf_ids, plane_sid);
            created_labels.push_back(label);
            session.invalidate_topo_cache(board);
            return;
        }

        // Explicit references array passed
        op["op"] = "mirror";
        op["plane"] = J{{"kind", "surface"}, {"id", plane_sid}};
        operation_position = op_index;
        execute_operation(op);
        created_labels.push_back(label);
        session.invalidate_topo_cache(board);
        return;
    }

    // Normalize datum_point -> datum_points
    if (kind == "datum_point") {
        op["op"] = "datum_points";
        if (!op.contains("points") || !op["points"].is_array()) {
            J pos;
            if (op.contains("position"))
                pos = op["position"];
            else if (op.contains("point"))
                pos = op["point"];
            else if (op.contains("coords_mm"))
                pos = op["coords_mm"];
            else
                throw std::runtime_error(
                    "datum_point requires 'point'/'position'/'coords_mm' or 'points' array.");
            std::string pname = op.value("name", label);
            op["points"] = J::array({J{{"name", pname}, {"position", pos}}});
        } else {
            int idx = 0;
            for (auto &pt : op["points"]) {
                if (pt.is_array() && pt.size() == 3) {
                    pt = J{{"name", label + "_" + std::to_string(idx + 1)}, {"position", pt}};
                } else if (pt.is_object()) {
                    if (!pt.contains("name") || !pt["name"].is_string() ||
                        pt["name"].get<std::string>().empty())
                        pt["name"] = label + "_" + std::to_string(idx + 1);
                    if (!pt.contains("position")) {
                        if (pt.contains("point"))
                            pt["position"] = pt["point"];
                        else if (pt.contains("coords_mm"))
                            pt["position"] = pt["coords_mm"];
                    }
                }
                ++idx;
            }
        }
        operation_position = op_index;
        execute_operation(op);
        created_labels.push_back(label);
        session.invalidate_topo_cache(board);
        return;
    }

    // Normalize datum_axis: support origin+direction, point1+point2 / points, plane1+plane2 / planes,
    // or references (resolving shorthand plane names and Selector v2 objects safely without crashing).
    if (kind == "datum_axis") {
        auto normalize_axis_ref = [&](const J &item) -> J {
            if (item.is_string()) {
                int sid = -1;
                ProType pt = PRO_SURFACE;
                if (resolve_plane_or_quilt_ref(session, item, sid, pt, false) && sid > 0)
                    return J{{"kind", "surface"}, {"id", sid}};
                std::string s = item.get<std::string>();
                if (!s.empty() && s[0] == '@')
                    s = s.substr(1);
                return J{{"kind", "datum_feature"}, {"label", s}};
            }
            if (item.is_object() && item.contains("select")) {
                std::string def_sel = item.value("select", "face");
                J resolved = resolve_selector_v2(session, board, item, def_sel);
                if (!resolved.empty())
                    return resolved[0];
            }
            return item;
        };

        auto is_vec3 = [](const J &v) -> bool {
            return v.is_array() && v.size() == 3 && v[0].is_number() && v[1].is_number() &&
                   v[2].is_number() && std::isfinite(v[0].get<double>()) &&
                   std::isfinite(v[1].get<double>()) && std::isfinite(v[2].get<double>());
        };

        auto create_two_point_refs = [&](const std::array<double, 3> &p1,
                                         const std::array<double, 3> &p2) -> J {
            double dx = p2[0] - p1[0], dy = p2[1] - p1[1], dz = p2[2] - p1[2];
            if (std::sqrt(dx * dx + dy * dy + dz * dz) < 1e-6)
                throw std::runtime_error(
                    "datum_axis two-point construction requires distinct points (>= 1e-6 mm apart).");
            std::string pt_feat_label = label + "_pts";
            J pts_op = {
                {"op", "datum_points"},
                {"label", pt_feat_label},
                {"points",
                 J::array({J{{"name", label + "_p1"}, {"position", {p1[0], p1[1], p1[2]}}},
                           J{{"name", label + "_p2"}, {"position", {p2[0], p2[1], p2[2]}}}})},
            };
            operation_position = op_index;
            execute_operation(pts_op);
            ProFeature pt_feat = feature(pt_feat_label);
            J pt_ids = J::array();
            CK(ProFeatureGeomitemVisit(&pt_feat, PRO_POINT, collect_geom_ids, nullptr, &pt_ids));
            if (pt_ids.size() < 2)
                throw std::runtime_error(
                    "datum_axis helper datum_points did not produce 2 point geomitems.");
            return J::array({J{{"kind", "point"}, {"id", pt_ids[0]["id"].get<int>()}},
                             J{{"kind", "point"}, {"id", pt_ids[1]["id"].get<int>()}}});
        };

        bool has_refs = op.contains("references") && op["references"].is_array() &&
                        !op["references"].empty();
        if (!has_refs) {
            if (op.contains("origin") && op.contains("direction")) {
                if (!is_vec3(op["origin"]) || !is_vec3(op["direction"]))
                    throw std::runtime_error(
                        "datum_axis origin and direction must be finite 3D [x,y,z] vectors.");
                std::array<double, 3> o = {op["origin"][0].get<double>(),
                                           op["origin"][1].get<double>(),
                                           op["origin"][2].get<double>()};
                std::array<double, 3> d = {op["direction"][0].get<double>(),
                                           op["direction"][1].get<double>(),
                                           op["direction"][2].get<double>()};
                double dlen = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
                if (dlen < 1e-9)
                    throw std::runtime_error("datum_axis direction must be a non-zero vector.");
                double span = std::max(1.0, op.value("length_mm", op.value("span_mm", 20.0)));
                std::array<double, 3> p2 = {o[0] + d[0] / dlen * span, o[1] + d[1] / dlen * span,
                                            o[2] + d[2] / dlen * span};
                op["references"] = create_two_point_refs(o, p2);
            } else if (op.contains("point1") && op.contains("point2") && is_vec3(op["point1"]) &&
                       is_vec3(op["point2"])) {
                std::array<double, 3> p1 = {op["point1"][0].get<double>(),
                                            op["point1"][1].get<double>(),
                                            op["point1"][2].get<double>()};
                std::array<double, 3> p2 = {op["point2"][0].get<double>(),
                                            op["point2"][1].get<double>(),
                                            op["point2"][2].get<double>()};
                op["references"] = create_two_point_refs(p1, p2);
            } else if (op.contains("points") && op["points"].is_array() &&
                       op["points"].size() == 2 && is_vec3(op["points"][0]) &&
                       is_vec3(op["points"][1])) {
                std::array<double, 3> p1 = {op["points"][0][0].get<double>(),
                                            op["points"][0][1].get<double>(),
                                            op["points"][0][2].get<double>()};
                std::array<double, 3> p2 = {op["points"][1][0].get<double>(),
                                            op["points"][1][1].get<double>(),
                                            op["points"][1][2].get<double>()};
                op["references"] = create_two_point_refs(p1, p2);
            } else if (op.contains("plane1") && op.contains("plane2")) {
                op["references"] = J::array(
                    {normalize_axis_ref(op["plane1"]), normalize_axis_ref(op["plane2"])});
            } else if (op.contains("planes") && op["planes"].is_array() &&
                       op["planes"].size() == 2) {
                op["references"] = J::array(
                    {normalize_axis_ref(op["planes"][0]), normalize_axis_ref(op["planes"][1])});
            } else {
                throw std::runtime_error(
                    "datum_axis requires 'references' (non-empty array), 'origin'+'direction', "
                    "'point1'+'point2'/'points', or 'plane1'+'plane2'/'planes'.");
            }
        } else {
            J norm_refs = J::array();
            for (const auto &r : op["references"])
                norm_refs.push_back(normalize_axis_ref(r));
            op["references"] = std::move(norm_refs);
        }
        operation_position = op_index;
        execute_operation(op);
        created_labels.push_back(label);
        session.invalidate_topo_cache(board);
        return;
    }

    // Normalize set_parameter -> set_parameters
    if (kind == "set_parameter") {
        op["op"] = "set_parameters";
        if (!op.contains("values") || !op["values"].is_object()) {
            if (!op.contains("name") || !op["name"].is_string() || !op.contains("value"))
                throw std::runtime_error(
                    "set_parameter requires 'name' and 'value' (or 'values' object).");
            J vals = J::object();
            vals[op["name"].get<std::string>()] = op["value"];
            op["values"] = std::move(vals);
        }
        operation_position = op_index;
        execute_operation(op);
        created_labels.push_back(label);
        session.invalidate_topo_cache(board);
        return;
    }

    // Normalize suppress / resume / delete_feature -> feature_state
    if (kind == "suppress" || kind == "resume" || kind == "delete_feature") {
        op["op"] = "feature_state";
        op["action"] = (kind == "delete_feature") ? "delete" : kind;
        if (!op.contains("targets") || !op["targets"].is_array()) {
            J tgts = J::array();
            if (op.contains("target") && !op["target"].is_null())
                tgts.push_back(op["target"]);
            else if (op.contains("feature") && !op["feature"].is_null())
                tgts.push_back(op["feature"]);
            else
                throw std::runtime_error(kind + " requires 'target', 'feature', or 'targets'.");
            op["targets"] = std::move(tgts);
        }
        if (!op.contains("include_dependencies"))
            op["include_dependencies"] = true;
        operation_position = op_index;
        execute_operation(op);
        created_labels.push_back(label);
        session.invalidate_topo_cache(board);
        return;
    }

    // Normalize extrude / extrude_cut (use 1-feature fast path when inline rect/circle/polygon)
    if (kind == "extrude" || kind == "extrude_cut") {
        bool is_cut = (kind == "extrude_cut") || (op.value("mode", "add") == "cut");
        if (op.contains("plane") && op["plane"].is_string() &&
            try_fast_inline_extrude(session, op, is_cut, label)) {
            created_labels.push_back(label);
            session.invalidate_topo_cache(board);
            return;
        }
        if (!op.contains("plane") && try_fast_inline_extrude(session, op, is_cut, label)) {
            created_labels.push_back(label);
            session.invalidate_topo_cache(board);
            return;
        }
        if (!op.contains("sketch") && op.contains("profile") && op["profile"].is_object()) {
            double off = op.value("offset_mm", op.value("offset", 0.0));
            std::string sk_label = label + "_sk";
            std::string plane_s = "XY";
            bool use_plane_ref = false;
            J plane_ref_val;
            if (op.contains("plane") && op["plane"].is_string()) {
                std::string raw_plane = op["plane"].get<std::string>();
                std::string up = raw_plane;
                std::transform(up.begin(), up.end(), up.begin(),
                               [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
                if (up == "XY" || up == "XZ" || up == "YZ" || up == "TOP" || up == "FRONT" ||
                    up == "RIGHT") {
                    plane_s = canonical_plane_str(raw_plane);
                } else {
                    int psid = -1;
                    ProType pt = PRO_SURFACE;
                    if (resolve_plane_or_quilt_ref(session, op["plane"], psid, pt, false) &&
                        psid > 0) {
                        use_plane_ref = true;
                        plane_ref_val = J{{"kind", "surface"}, {"id", psid}};
                    } else {
                        plane_s = canonical_plane_str(raw_plane);
                    }
                }
            }
            double sk_tol = op.value("geometry_tolerance_mm", 0.001);
            J sk_op = build_sketch_from_profile(sk_label, plane_s, op["profile"], off, sk_tol);
            if (use_plane_ref) {
                sk_op.erase("plane");
                sk_op["plane_ref"] = plane_ref_val;
            } else if (op.contains("plane") && op["plane"].is_object()) {
                J pref = resolve_selector_v2(session, board, op["plane"], "face");
                if (!pref.empty()) {
                    sk_op.erase("plane");
                    sk_op["plane_ref"] = pref[0];
                }
            }
            operation_position = op_index;
            execute_operation(sk_op);
            op["sketch"] = sk_label;
        }
        op["op"] = "extrude";
        op["mode"] = is_cut ? "cut" : op.value("mode", "add");
        if (op.contains("depth_mm") && !op.contains("depth"))
            op["depth"] = op["depth_mm"];
        if (op.contains("depth2_mm") && !op.contains("depth2"))
            op["depth2"] = op["depth2_mm"];
        if (op.contains("draft_deg") && !op.contains("draft_angle"))
            op["draft_angle"] = op["draft_deg"];
        if (op.contains("thin_thickness_mm") && !op.contains("thin_thickness"))
            op["thin_thickness"] = op["thin_thickness_mm"];
        if (op.contains("to_surface_ref") && op["to_surface_ref"].is_object() &&
            op["to_surface_ref"].contains("select")) {
            J resolved = resolve_selector_v2(session, board, op["to_surface_ref"], "face");
            if (!resolved.empty())
                op["to_surface_ref"] = resolved[0];
        }
        if (op.contains("depth2_surface_ref") && op["depth2_surface_ref"].is_object() &&
            op["depth2_surface_ref"].contains("select")) {
            J resolved = resolve_selector_v2(session, board, op["depth2_surface_ref"], "face");
            if (!resolved.empty())
                op["depth2_surface_ref"] = resolved[0];
        }
        operation_position = op_index;
        execute_operation(op);
        created_labels.push_back(label);
        session.invalidate_topo_cache(board);
        return;
    }

    // Normalize draft (fast direct Pro/TOOLKIT path for constant draft; split/two-side goes to generic_draft)
    if (kind == "draft") {
        double angle_deg = op.value("angle_deg", op.value("angle", 1.5));
        J surf_refs;
        if (op.contains("surfaces")) {
            surf_refs = op["surfaces"];
        } else {
            J sel = op.contains("selector") ? op["selector"]
                    : op.contains("faces")  ? op["faces"]
                                            : J();
            if (sel.is_array()) {
                surf_refs = J::array();
                for (const auto &item : sel) {
                    J r = resolve_selector_v2(session, board, item, "face");
                    for (auto &x : r) surf_refs.push_back(std::move(x));
                }
            } else if (sel.is_object()) {
                surf_refs = resolve_selector_v2(session, board, sel, "face");
            }
        }
        J neutral_ref;
        if (op.contains("neutral_plane")) {
            if (op["neutral_plane"].is_string() ||
                (op["neutral_plane"].is_object() && op["neutral_plane"].contains("select"))) {
                int np_id = -1;
                ProType np_t = PRO_SURFACE;
                if (resolve_plane_or_quilt_ref(session, op["neutral_plane"], np_id, np_t, false) &&
                    np_id > 0) {
                    neutral_ref = J{{"kind", np_t == PRO_QUILT ? "quilt" : "surface"}, {"id", np_id}};
                } else {
                    neutral_ref = op["neutral_plane"];
                }
            } else {
                neutral_ref = op["neutral_plane"];
            }
        } else if (op.contains("hinge_face") && op["hinge_face"].is_object()) {
            J hr = resolve_selector_v2(session, board, op["hinge_face"], "face");
            neutral_ref = hr.empty() ? pull_dir_to_datum_ref(op) : hr[0];
        } else {
            neutral_ref = pull_dir_to_datum_ref(op);
        }
        // Resolve split_plane / split_surface / split_geom / neutral_plane2 if supplied
        for (const char *sk : {"split_plane", "split_surface", "split_geom", "neutral_plane2"}) {
            if (op.contains(sk) && !op[sk].is_null() &&
                (op[sk].is_string() || (op[sk].is_object() && op[sk].contains("select")))) {
                int rid = -1;
                ProType rt = PRO_SURFACE;
                if (resolve_plane_or_quilt_ref(session, op[sk], rid, rt, true) && rid > 0) {
                    op[sk] = J{{"kind", rt == PRO_QUILT ? "quilt" : "surface"}, {"id", rid}};
                }
            }
        }
        if (try_fast_draft(session, op, label, surf_refs, neutral_ref, angle_deg)) {
            created_labels.push_back(label);
            session.invalidate_topo_cache(board);
            return;
        }
        op["angle"] = angle_deg;
        op["surfaces"] = std::move(surf_refs);
        op["neutral_plane"] = std::move(neutral_ref);
        operation_position = op_index;
        execute_operation(op);
        created_labels.push_back(label);
        session.invalidate_topo_cache(board);
        return;
    }

    // Normalize round / fillet / chamfer (fast direct path for standard constant round; variable_radii goes to generic_round)
    if (kind == "round" || kind == "fillet" || kind == "chamfer") {
        bool is_chamfer = (kind == "chamfer");
        op["op"] = is_chamfer ? "chamfer" : "round";
        const bool has_var_radii = !is_chamfer && op.contains("variable_radii") &&
                                   op["variable_radii"].is_array() && !op["variable_radii"].empty();
        double size_val = op.value("size", op.value("radius_mm",
                                                    op.value("radius", op.value("distance_mm", 0.0))));
        if (!op.contains("size") && size_val > 0.0)
            op["size"] = size_val;

        J edge_refs = J::array();
        if (!op.contains("references")) {
            J sel = op.contains("selector") ? op["selector"]
                    : op.contains("edges")  ? op["edges"]
                                            : J();
            if (sel.is_array()) {
                for (const auto &item : sel) {
                    J r = resolve_selector_v2(session, board, item, "edge");
                    for (auto &e : r) edge_refs.push_back(std::move(e));
                }
            } else if (sel.is_object()) {
                edge_refs = resolve_selector_v2(session, board, sel, "edge");
            }
            // Deduplicate edges lying on the same circle (Creo splits full circles into 2x 180-deg arcs;
            // keep the smallest edge_id per unique circle so round/chamfer never fails duplicate-circle check).
            bool deduped_circle = false;
            if (edge_refs.size() > 1) {
                struct CircleKey {
                    int kept_idx = -1;
                    int kept_id = 0;
                    double cx = 0.0, cy = 0.0, cz = 0.0, r = 0.0;
                };
                std::vector<CircleKey> seen_circles;
                std::vector<uint8_t> keep(edge_refs.size(), 1);
                std::unordered_set<int> seen_ids;
                const double tol = 1e-3;
                for (size_t ei = 0; ei < edge_refs.size(); ++ei) {
                    const J &er = edge_refs[ei];
                    if (!er.is_object() || er.value("kind", "") != "edge" || !er.contains("id") ||
                        !er["id"].is_number_integer())
                        continue;
                    int eid = er["id"].get<int>();
                    if (!seen_ids.insert(eid).second) {
                        keep[ei] = 0;
                        continue;
                    }
                    ProEdge pe = nullptr;
                    ProGeomitemdata *gd = nullptr;
                    if (ProEdgeInit(static_cast<ProSolid>(board), eid, &pe) != PRO_TK_NO_ERROR ||
                        !pe || ProEdgeDataGet(pe, &gd) != PRO_TK_NO_ERROR || !gd)
                        continue;
                    ProCurvedata *cd = gd->data.p_curve_data;
                    ProEnttype ct = PRO_ENT_NONE;
                    ProVector v1 = {}, v2 = {}, orig = {};
                    double st = 0.0, en = 0.0, rad = 0.0;
                    bool is_arc =
                        (cd && ProCurvedataTypeGet(cd, &ct) == PRO_TK_NO_ERROR &&
                         ct == PRO_ENT_ARC &&
                         ProArcdataGet(cd, v1, v2, orig, &st, &en, &rad) == PRO_TK_NO_ERROR);
                    ProGeomitemdataFree(&gd);
                    if (!is_arc)
                        continue;
                    bool matched = false;
                    for (auto &ck : seen_circles) {
                        if (std::fabs(ck.r - rad) <= tol && std::fabs(ck.cx - orig[0]) <= tol &&
                            std::fabs(ck.cy - orig[1]) <= tol &&
                            std::fabs(ck.cz - orig[2]) <= tol) {
                            matched = true;
                            deduped_circle = true;
                            if (eid < ck.kept_id) {
                                keep[static_cast<size_t>(ck.kept_idx)] = 0;
                                ck.kept_idx = static_cast<int>(ei);
                                ck.kept_id = eid;
                            } else {
                                keep[ei] = 0;
                            }
                            break;
                        }
                    }
                    if (!matched) {
                        seen_circles.push_back(
                            {static_cast<int>(ei), eid, orig[0], orig[1], orig[2], rad});
                    }
                }
                J filtered = J::array();
                for (size_t ei = 0; ei < edge_refs.size(); ++ei) {
                    if (keep[ei])
                        filtered.push_back(std::move(edge_refs[ei]));
                }
                edge_refs = std::move(filtered);
            }
            if (is_chamfer && deduped_circle && !op.contains("propagate")) {
                op["propagate"] = "chain";
            }
            if (!is_chamfer && !has_var_radii && size_val > 0.0 &&
                !op.value("curvature_continuous", false) &&
                op.value("round_kind", "constant") == "constant" && !edge_refs.empty()) {
                if (try_fast_round(op, label, edge_refs, size_val)) {
                    created_labels.push_back(label);
                    session.invalidate_topo_cache(board);
                    return;
                }
            }
            J refs_out = J::array();
            for (auto &e : edge_refs) refs_out.push_back({{"edge", std::move(e)}});
            op["references"] = std::move(refs_out);
        }
        operation_position = op_index;
        execute_operation(op);
        created_labels.push_back(label);
        session.invalidate_topo_cache(board);
        return;
    }

    // Normalize shell (fast direct Pro/TOOLKIT path for single-body uniform shell; spec_thicknesses goes to generic_shell)
    if (kind == "shell") {
        double thick = op.value("thickness", op.value("thickness_mm", 1.4));
        J rem = J::array();
        if (op.contains("remove_surfaces")) {
            rem = op["remove_surfaces"];
        } else if (op.contains("open_faces") && op["open_faces"].is_array()) {
            for (const auto &item : op["open_faces"]) {
                J r = resolve_selector_v2(session, board, item, "face");
                for (auto &s : r) rem.push_back(std::move(s));
            }
        } else if (op.contains("open_faces") && op["open_faces"].is_object()) {
            rem = resolve_selector_v2(session, board, op["open_faces"], "face");
        } else if (op.contains("selector") && op["selector"].is_object()) {
            rem = resolve_selector_v2(session, board, op["selector"], "face");
        }
        const bool has_spec_thk = op.contains("spec_thicknesses") &&
                                  op["spec_thicknesses"].is_array() &&
                                  !op["spec_thicknesses"].empty();
        if (has_spec_thk) {
            J expanded_specs = J::array();
            for (const auto &entry : op["spec_thicknesses"]) {
                if (!entry.is_object())
                    continue;
                double lt = entry.value("thickness_mm", entry.value("thickness", 0.0));
                const J *fspec = nullptr;
                if (entry.contains("face") && !entry["face"].is_null())
                    fspec = &entry["face"];
                else if (entry.contains("surface") && !entry["surface"].is_null())
                    fspec = &entry["surface"];
                else if (entry.contains("reference") && !entry["reference"].is_null())
                    fspec = &entry["reference"];
                if (!fspec)
                    continue;
                if (fspec->is_object() && fspec->contains("select")) {
                    J resolved = resolve_selector_v2(session, board, *fspec, "face");
                    for (const auto &rf : resolved)
                        expanded_specs.push_back({{"face", rf}, {"thickness_mm", lt}});
                } else {
                    expanded_specs.push_back({{"face", *fspec}, {"thickness_mm", lt}});
                }
            }
            op["spec_thicknesses"] = std::move(expanded_specs);
        }
        if (!op.contains("body_id") && !has_spec_thk) {
            ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
            integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_SHELL);
            text(root, PRO_E_STD_FEATURE_NAME, wide(label).c_str());
            ProElement b = node(root, PRO_E_BODY);
            integer(b, PRO_E_BODY_USE, PRO_BODY_USE_SELECTED);
            ProSolidBody def_b = {};
            CK(ProSolidDefaultBodyGet(static_cast<ProSolid>(board), &def_b));
            ProSelection bsel = selection(def_b.id, PRO_BODY);
            ref(b, PRO_E_BODY_SELECT, bsel);
            ProSelectionFree(&bsel);
            real(root, PRO_E_SHELL_THICK, thick);
            integer(root, PRO_E_SHELL_FLIP,
                    op.value("outward", false) ? PRO_SHELL_OUTSIDE : PRO_SHELL_INSIDE);
            if (!rem.empty())
                set_refs(node(root, PRO_E_SHELL_SRF), rem);
            ProFeature f = create(root);
            ProElementFree(&root);
            aliases[label] = {{"feature_id", f.id}, {"type", "shell"}};
            created_labels.push_back(label);
            session.invalidate_topo_cache(board);
            return;
        }
        op["thickness"] = thick;
        op["remove_surfaces"] = std::move(rem);
        operation_position = op_index;
        execute_operation(op);
        created_labels.push_back(label);
        session.invalidate_topo_cache(board);
        return;
    }

    // Normalize sketch plane shorthand, text rigid solve & sensible arc/spline tolerance default
    if (kind == "sketch") {
        if (op.contains("plane") && op["plane"].is_string()) {
            op["plane"] = canonical_plane_str(op["plane"].get<std::string>());
        }
        bool has_text_ent = false;
        if (op.contains("entities") && op["entities"].is_array()) {
            for (const auto &ent : op["entities"]) {
                if (ent.is_object() && ent.value("type", "") == "text") {
                    has_text_ent = true;
                    break;
                }
            }
        }
        if (has_text_ent || !op.contains("dimensioning")) {
            op["dimensioning"] = "coordinates";
        }
        if (!op.contains("constraints"))
            op["constraints"] = J::array();
        if (!op.contains("dimensions"))
            op["dimensions"] = J::array();
        if (!has_text_ent && !op.contains("geometry_tolerance_mm") && op.contains("entities") &&
            op["entities"].is_array()) {
            for (const auto &ent : op["entities"]) {
                if (ent.is_object()) {
                    std::string et = ent.value("type", "");
                    if (et == "arc" || et == "spline" || et == "bspline") {
                        op["geometry_tolerance_mm"] = 0.001;
                        break;
                    }
                }
            }
        }
    }

    // Phase 2/3 Advanced Surface & Plastic Ops Normalization
    auto resolve_quilt_or_face_ref = [](DaemonSessionState &sess, J &ref_val) {
        if (ref_val.is_string()) {
            std::string nm = ref_val.get<std::string>();
            if (!nm.empty() && nm[0] == '@')
                nm = nm.substr(1);
            if (const J *ae = alias_entry(nm)) {
                if (ae->contains("quilt_id") && (*ae)["quilt_id"].is_number_integer()) {
                    ref_val = J{{"kind", "quilt"}, {"id", (*ae)["quilt_id"].get<int>()}};
                    return;
                }
            }
            ref_val = J{{"kind", "quilt_feature"}, {"label", nm}};
        } else if (ref_val.is_object() && ref_val.contains("select")) {
            J resolved = resolve_selector_v2(sess, board, ref_val, "face");
            if (!resolved.empty())
                ref_val = resolved[0];
        }
    };

    if (kind == "surface_offset") {
        if (op.contains("reference") && !op["reference"].is_null())
            resolve_quilt_or_face_ref(session, op["reference"]);
        else if (op.contains("face") && !op["face"].is_null()) {
            op["reference"] = op["face"];
            resolve_quilt_or_face_ref(session, op["reference"]);
        } else if (op.contains("quilt") && !op["quilt"].is_null()) {
            op["reference"] = op["quilt"];
            resolve_quilt_or_face_ref(session, op["reference"]);
        }
        if (op.contains("distance_mm") && !op.contains("distance"))
            op["distance"] = op["distance_mm"];
        if (!op.contains("side"))
            op["side"] = "positive";
    } else if (kind == "surface_thicken" || kind == "thicken" || kind == "solidify") {
        if (op.contains("reference") && !op["reference"].is_null())
            resolve_quilt_or_face_ref(session, op["reference"]);
        else if (op.contains("quilt") && !op["quilt"].is_null()) {
            op["reference"] = op["quilt"];
            resolve_quilt_or_face_ref(session, op["reference"]);
        }
        if (op.contains("thickness_mm") && !op.contains("thickness"))
            op["thickness"] = op["thickness_mm"];
        if (!op.contains("side"))
            op["side"] = "positive";
    } else if (kind == "surface_loft" || kind == "boundary_blend") {
        auto resolve_loft_slots = [](DaemonSessionState &sess, J &target_op, const char *field) {
            if (!target_op.contains(field) || !target_op[field].is_array())
                return;
            for (auto &slot : target_op[field]) {
                if (slot.is_object() && slot.contains("select")) {
                    J resolved = resolve_selector_v2(sess, board, slot, "edge");
                    if (!resolved.empty())
                        slot = resolved[0];
                } else if (slot.is_string()) {
                    std::string s = slot.get<std::string>();
                    if (!s.empty() && s[0] == '@')
                        slot = s.substr(1);
                }
            }
        };
        resolve_loft_slots(session, op, "sections");
        resolve_loft_slots(session, op, "guides");
    } else if (kind == "traj_rib") {
        if (op.contains("plane") && op["plane"].is_string()) {
            op["plane"] = canonical_plane_str(op["plane"].get<std::string>());
        } else if (op.contains("plane") && op["plane"].is_object() && op["plane"].contains("select")) {
            J resolved = resolve_selector_v2(session, board, op["plane"], "face");
            if (!resolved.empty())
                op["plane"] = J{{"reference", resolved[0]}};
        }
        if (op.contains("sketch") && op["sketch"].is_string()) {
            std::string sk = op["sketch"].get<std::string>();
            if (!sk.empty() && sk[0] == '@')
                op["sketch"] = sk.substr(1);
        }
    } else if (kind == "var_section_sweep" || kind == "helical_sweep") {
        if (op.contains("trajectory") && op["trajectory"].is_string()) {
            std::string tr = op["trajectory"].get<std::string>();
            if (!tr.empty() && tr[0] == '@')
                op["trajectory"] = tr.substr(1);
        }
    }

    // Pass through to verified native operation dispatcher
    operation_position = op_index;
    execute_operation(op);
    created_labels.push_back(label);
    session.invalidate_topo_cache(board);
}

std::wstring default_model_template(const J &req, ProMdlType mdl_type) {
    std::string explicit_p;
    if (req.contains("template_path") && req["template_path"].is_string())
        explicit_p = req["template_path"].get<std::string>();
    if (mdl_type == PRO_MDL_ASSEMBLY) {
        return resolve_creo_template_path(
            {L"mmns_asm_design_abs.asm", L"mmns_asm_design.asm"}, explicit_p);
    }
    return resolve_creo_template_path(
        {L"mmns_part_solid_abs.prt", L"mmns_part_solid.prt"}, explicit_p);
}

std::unordered_set<int> snapshot_feature_ids(ProMdl mdl) {
    std::unordered_set<int> ids;
    if (!mdl)
        return ids;
    int *fids = nullptr;
    ProFeatStatus *fsts = nullptr;
    int nf = 0;
    ProArrayAlloc(0, sizeof(int), 1, reinterpret_cast<ProArray *>(&fids));
    ProArrayAlloc(0, sizeof(ProFeatStatus), 1, reinterpret_cast<ProArray *>(&fsts));
    if (ProSolidFeatstatusGet(static_cast<ProSolid>(mdl), &fids, &fsts, &nf) == PRO_TK_NO_ERROR &&
        fids) {
        for (int i = 0; i < nf; ++i)
            ids.insert(fids[i]);
    }
    if (fids)
        ProArrayFree(reinterpret_cast<ProArray *>(&fids));
    if (fsts)
        ProArrayFree(reinterpret_cast<ProArray *>(&fsts));
    return ids;
}

std::string feat_type_to_name(ProFeattype ft) {
    switch (ft) {
    case PRO_FEAT_ROUND:
        return "ROUND";
    case PRO_FEAT_CHAMFER:
        return "CHAMFER";
    case PRO_FEAT_SHELL:
        return "SHELL";
    case PRO_FEAT_DRAFT:
        return "DRAFT";
    case PRO_FEAT_PROTRUSION:
        return "PROTRUSION";
    case PRO_FEAT_CUT:
        return "CUT";
    case PRO_FEAT_HOLE:
        return "HOLE";
    case PRO_FEAT_RIB:
        return "RIB";
    case PRO_FEAT_CURVE:
        return "SKETCH_CURVE";
    case PRO_FEAT_DATUM:
        return "DATUM_PLANE";
    case PRO_FEAT_DATUM_AXIS:
        return "DATUM_AXIS";
    case PRO_FEAT_DATUM_POINT:
        return "DATUM_POINT";
    case PRO_FEAT_DATUM_SURF:
        return "DATUM_SURF";
    case PRO_FEAT_DATUM_QUILT:
        return "DATUM_QUILT";
    case PRO_FEAT_SRF_MDL:
        return "SRF_MDL";
    case PRO_FEAT_BOOLEANBODIES:
        return "BOOLEAN_BODIES";
    case PRO_FEAT_SPLIT_BODY:
        return "SPLIT_BODY";
    default:
        return "FEAT_" + std::to_string(static_cast<int>(ft));
    }
}

std::string classify_exec_error(const std::string &err_code, const std::string &op_kind,
                                const std::string &msg, int tk_code) {
    if (err_code == "SELECTOR_AMBIGUOUS" || err_code == "SELECTOR_NOT_FOUND")
        return "MISSING_REFERENCE";
    std::string low = msg;
    std::transform(low.begin(), low.end(), low.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (tk_code == PRO_TK_E_NOT_FOUND || low.find("not found") != std::string::npos ||
        low.find("missing") != std::string::npos || low.find("selector") != std::string::npos ||
        low.find("failed_reference") != std::string::npos) {
        return "MISSING_REFERENCE";
    }
    if (op_kind == "round" || op_kind == "fillet" || op_kind == "chamfer" ||
        low.find("radius_too_large") != std::string::npos ||
        low.find("round") != std::string::npos || low.find("chamfer") != std::string::npos) {
        return "ROUND_TOO_LARGE";
    }
    if (op_kind == "shell" || low.find("shell") != std::string::npos) {
        return "SHELL_SELF_INTERSECT";
    }
    if (op_kind == "sketch" || low.find("open_ends") != std::string::npos ||
        low.find("section") != std::string::npos || low.find("sketch") != std::string::npos ||
        low.find("contour") != std::string::npos || low.find("autodim") != std::string::npos) {
        return "SKETCH_OPEN_LOOP";
    }
    if (op_kind == "draft" || low.find("draft") != std::string::npos) {
        return "DRAFT_FAILED";
    }
    return "GEOM_REGEN_FAILED";
}

// Capture surgical regeneration diagnostics BEFORE rollback_on_failure() erases the model/features.
J capture_surgical_failure_details(ProMdl mdl, int op_index, const std::string &op_kind,
                                   const std::string &op_label, const std::string &msg, int tk_code,
                                   const std::unordered_set<int> &pre_feat_ids,
                                   const std::string &error_category) {
    J details = {
        {"failed_op_index", op_index},
        {"failed_op_kind", op_kind},
        {"failed_op_label", op_label},
        {"error_category", error_category},
        {"tk_code", tk_code},
        {"failed_feature_id", nullptr},
        {"failed_feature_name", nullptr},
        {"failed_feature_type", nullptr},
        {"parent_ids", J::array()},
        {"child_ids", J::array()},
    };
    if (mdl) {
        int *fids = nullptr;
        ProFeatStatus *fsts = nullptr;
        int nf = 0;
        ProArrayAlloc(0, sizeof(int), 1, reinterpret_cast<ProArray *>(&fids));
        ProArrayAlloc(0, sizeof(ProFeatStatus), 1, reinterpret_cast<ProArray *>(&fsts));
        int failed_fid = -1;
        int fallback_fid = -1;
        if (ProSolidFeatstatusGet(static_cast<ProSolid>(mdl), &fids, &fsts, &nf) ==
                PRO_TK_NO_ERROR &&
            fids && fsts) {
            for (int i = 0; i < nf; ++i) {
                const bool is_new = (pre_feat_ids.find(fids[i]) == pre_feat_ids.end());
                bool is_bad = (fsts[i] == PRO_FEAT_UNREGENERATED || fsts[i] == PRO_FEAT_INVALID);
                if (!is_bad && is_new) {
                    ProFeature pf = {};
                    ProBoolean inc = PRO_B_FALSE;
                    if (ProFeatureInit(static_cast<ProSolid>(mdl), fids[i], &pf) ==
                            PRO_TK_NO_ERROR &&
                        ProFeatureIsIncomplete(&pf, &inc) == PRO_TK_NO_ERROR && inc == PRO_B_TRUE) {
                        is_bad = true;
                    }
                }
                if (is_bad) {
                    if (is_new) {
                        failed_fid = fids[i];
                        break;
                    }
                    if (fallback_fid < 0)
                        fallback_fid = fids[i];
                }
            }
            if (failed_fid < 0)
                failed_fid = fallback_fid;
        }
        if (fids)
            ProArrayFree(reinterpret_cast<ProArray *>(&fids));
        if (fsts)
            ProArrayFree(reinterpret_cast<ProArray *>(&fsts));

        if (failed_fid > 0) {
            details["failed_feature_id"] = failed_fid;
            ProFeature ff = {};
            if (ProFeatureInit(static_cast<ProSolid>(mdl), failed_fid, &ff) == PRO_TK_NO_ERROR) {
                ProName fn = {};
                if (ProModelitemNameGet(&ff, fn) == PRO_TK_NO_ERROR && fn[0])
                    details["failed_feature_name"] = utf8(fn);
                ProFeattype ft = PRO_FEAT_FIRST_FEAT;
                if (ProFeatureTypeGet(&ff, &ft) == PRO_TK_NO_ERROR)
                    details["failed_feature_type"] = feat_type_to_name(ft);
                int *parents = nullptr;
                int np = 0;
                if (ProFeatureParentsGet(&ff, &parents, &np) == PRO_TK_NO_ERROR && parents) {
                    J pids = J::array();
                    for (int i = 0; i < np && i < 64; ++i)
                        pids.push_back(parents[i]);
                    details["parent_ids"] = std::move(pids);
                    ProArrayFree(reinterpret_cast<ProArray *>(&parents));
                }
                int *children = nullptr;
                int nc = 0;
                if (ProFeatureChildrenGet(&ff, &children, &nc) == PRO_TK_NO_ERROR && children) {
                    J cids = J::array();
                    for (int i = 0; i < nc && i < 64; ++i)
                        cids.push_back(children[i]);
                    details["child_ids"] = std::move(cids);
                    ProArrayFree(reinterpret_cast<ProArray *>(&children));
                }
            }
        }
    }
    if (!last_feature_error_report.is_null())
        details["feature_errors"] = last_feature_error_report;
    if (has_staged_operation_result && staged_operation_result.is_object()) {
        for (const char *dk :
             {"round_failure", "draft_failure", "native_section", "rib_diagnostics",
              "failed_loft_input", "failed_boundary_condition", "sketch_origin_diagnostics"}) {
            if (staged_operation_result.contains(dk))
                details[dk] = staged_operation_result[dk];
        }
    }
    (void)msg;
    return details;
}

} // namespace

J handle_v2_exec_plan(JobContext &ctx, const J &req) {
    namespace fs = std::filesystem;
    ScopedActiveV2Session active_sess_guard(&ctx.session);
    const std::string target = req.value("target", "");
    const bool create_mode = req.value("create", false);
    const std::string model_type_str = req.value("model_type", "part");
    const bool do_save = req.value("save", true);
    bool do_verify_reload = req.value("verify_reload", true);
    std::string verify_mode = req.value("verify_mode", "");
    std::transform(verify_mode.begin(), verify_mode.end(), verify_mode.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (verify_mode == "memory_fast" || verify_mode == "fast") {
        do_verify_reload = false;
        verify_mode = "memory_fast";
    } else if (verify_mode == "reload") {
        do_verify_reload = true;
    } else if (verify_mode.empty()) {
        verify_mode = do_verify_reload ? "reload" : "memory_fast";
    } else {
        return ctx.err("VALIDATION_ERROR",
                       "Invalid verify_mode '" + verify_mode +
                           "'. Allowed: reload, memory_fast.",
                       "preflight_params");
    }
    const J ops = req.contains("ops") && req["ops"].is_array() ? req["ops"] : J::array();

    if (target.empty())
        return ctx.err("VALIDATION_ERROR", "target is required for v2_exec_plan");
    if (ops.empty())
        return ctx.err("VALIDATION_ERROR", "ops must be a non-empty array for v2_exec_plan");

    // Pre-flight guard: reject if Creo is paused in Sketcher mode
    ctx.set_stage("preflight_guard");
    try {
        creo_mcp::guard::check_sketcher_not_active(false);
    } catch (const creo_mcp::guard::GuardFailure &gf) {
        return ctx.err("TOOLKIT_BUSY", gf.what(), "preflight_guard");
    }

    std::wstring raw_path, mname;
    ProMdlType mdl_type = PRO_MDL_PART;
    DaemonSessionState::parse_target_spec(target, raw_path, mname, mdl_type);
    if (model_type_str == "assembly")
        mdl_type = PRO_MDL_ASSEMBLY;

    fs::path target_p(raw_path);
    fs::path out_dir;
    if (req.contains("work_dir") && req["work_dir"].is_string() &&
        !req["work_dir"].get<std::string>().empty()) {
        fs::path wd(wide(req["work_dir"].get<std::string>()));
        target_p = target_p.is_absolute() ? target_p : (wd / target_p);
        out_dir = target_p.parent_path();
    } else {
        out_dir = target_p.has_parent_path() ? target_p.parent_path() : fs::current_path();
    }
    std::error_code ec;
    fs::create_directories(out_dir, ec);
    out_dir = fs::absolute(out_dir, ec);

    const auto t_base0 = std::chrono::steady_clock::now();
    ScopedLegacyReset legacy_guard;
    model_name = mname;
    folder = out_dir.wstring();

    ProMdlName mn = {};
    if (mname.size() >= PRO_MDLNAME_SIZE)
        return ctx.err("VALIDATION_ERROR", "Model name exceeds Creo 31-char limit: " + utf8(mname));
    wcscpy_s(mn, PRO_MDLNAME_SIZE, mname.c_str());
    ProMdlfileType ftype = (mdl_type == PRO_MDL_ASSEMBLY) ? PRO_MDLFILE_ASSEMBLY : PRO_MDLFILE_PART;

    ProMdl existing_in_session = nullptr;
    bool in_session =
        (ProMdlnameInit(mn, ftype, &existing_in_session) == PRO_TK_NO_ERROR && existing_in_session);

    bool created_fresh_model = false;
    size_t start_op_index = 0;
    std::vector<std::string> created_labels;
    if (create_mode) {
        // Anti-overwrite guard: refuse if model already exists in Creo session OR on disk
        if (in_session) {
            return ctx.err("VALIDATION_ERROR",
                           "Model '" + utf8(mname) +
                               "' already exists in the Creo session (create=true refuses overwrite).",
                           "preflight_create", nullptr, -1, "", nullptr,
                           "Use create=false with expected_revision, choose a new name, or erase the session model first.");
        }
        std::wstring disk_existing = DaemonSessionState::resolve_disk_file(
            (out_dir / (mname + (mdl_type == PRO_MDL_ASSEMBLY ? L".asm" : L".prt"))).wstring());
        if (!disk_existing.empty()) {
            return ctx.err("VALIDATION_ERROR",
                           "Target file already exists on disk: " + utf8(disk_existing) +
                               " (create=true refuses silent overwrite).",
                           "preflight_create", nullptr, -1, "", nullptr,
                           "Choose a different filename or set create=false with expected_revision.");
        }

        // Special fast path: if first op is import_geometry, create the new model directly via ProIntfimport
        J first_flat = flatten_op(ops[0], 0);
        if (first_flat.value("op", "") == "import_geometry") {
            std::string src_path = first_flat.value("file", first_flat.value("path",
                                                    first_flat.value("source_path", "")));
            std::string fmt = first_flat.value("format", "");
            if (src_path.empty())
                return ctx.err("VALIDATION_ERROR",
                               "import_geometry requires 'file'/'path'/'source_path'.",
                               "import_geometry", nullptr, 0, first_flat.value("label", "import_geometry"));
            std::wstring src_w = wide(src_path);
            if (!fs::is_regular_file(src_w, ec))
                return ctx.err("VALIDATION_ERROR",
                               "import_geometry source file does not exist: " + src_path,
                               "import_geometry", nullptr, 0, first_flat.value("label", "import_geometry"));
            ProIntfImportType itype = parse_intf_import_type(src_path, fmt);
            if (itype == PRO_INTF_IMPORT_NONE)
                return ctx.err("VALIDATION_ERROR",
                               "Unsupported import_geometry format for file: " + src_path,
                               "import_geometry", nullptr, 0, first_flat.value("label", "import_geometry"));
            ProPath imp_p = {};
            if (src_w.size() >= PRO_PATH_SIZE)
                return ctx.err("VALIDATION_ERROR", "import_geometry path exceeds PRO_PATH_SIZE.",
                               "import_geometry", nullptr, 0);
            wcscpy_s(imp_p, PRO_PATH_SIZE, src_w.c_str());
            ProMdlType imp_create_type = (mdl_type == PRO_MDL_ASSEMBLY) ? PRO_MDL_ASSEMBLY : PRO_MDL_PART;
            ProError ierr = ProIntfimportModelWithOptionsMdlnameCreate(
                imp_p, nullptr, itype, imp_create_type, PRO_IMPORTREP_MASTER, mn, nullptr, nullptr,
                &board);
            if (ierr != PRO_TK_NO_ERROR || !board) {
                return ctx.err("REGEN_FAILED",
                               "ProIntfimportModelWithOptionsMdlnameCreate failed (code=" +
                                   std::to_string(static_cast<int>(ierr)) + ")",
                               "import_geometry", static_cast<int>(ierr), 0,
                               first_flat.value("label", "import_geometry"));
            }
            created_fresh_model = true;
            start_op_index = 1;
            created_labels.push_back(first_flat.value("label", "import_geometry"));
        } else {
            std::wstring tmpl = default_model_template(req, mdl_type);
            if (tmpl.empty()) {
                return ctx.err("VALIDATION_ERROR",
                               mdl_type == PRO_MDL_ASSEMBLY
                                   ? "Creo mmns_asm_design template not found (set CREO_ROOT or template_path)."
                                   : "Creo mmns_part_solid template not found (set CREO_ROOT or template_path).",
                               "preflight_create");
            }
            template_file = tmpl;

            // Dynamically extract template model name from path stem
            std::wstring tmpl_stem = fs::path(tmpl).stem().wstring();
            ProMdlName tmpl_mn = {};
            wcscpy_s(tmpl_mn, PRO_MDLNAME_SIZE, tmpl_stem.c_str());
            ProMdl tmpl_mdl = nullptr;
            bool tmpl_already =
                (ProMdlnameInit(tmpl_mn, ftype, &tmpl_mdl) == PRO_TK_NO_ERROR && tmpl_mdl);

            if (!tmpl_already) {
                ProPath tp = {};
                wcscpy_s(tp, PRO_PATH_SIZE, tmpl.c_str());
                ProError lerr = ProMdlFiletypeLoad(tp, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &tmpl_mdl);
                if (lerr != PRO_TK_NO_ERROR || !tmpl_mdl)
                    return ctx.err("REGEN_FAILED", "Failed to load model template: " + utf8(tmpl),
                                   "preflight_create", static_cast<int>(lerr));
            }
            ProError cerr = ProMdlnameCopy(tmpl_mdl, mn, &board);
            // Immediately erase template if loaded by this tx (fixes legacy template memory leak!)
            if (!tmpl_already && tmpl_mdl)
                ProMdlErase(tmpl_mdl);
            if (cerr != PRO_TK_NO_ERROR || !board)
                return ctx.err("REGEN_FAILED", "ProMdlnameCopy from template failed", "preflight_create",
                               static_cast<int>(cerr));
            created_fresh_model = true;
        }
    } else {
        if (in_session) {
            board = existing_in_session;
        } else {
            bool loaded_by_daemon = false;
            std::string errmsg;
            ProError lerr = ctx.session.resolve_or_load_model(
                utf8(target_p.wstring()), board, loaded_by_daemon, errmsg);
            if (lerr != PRO_TK_NO_ERROR || !board)
                return ctx.err("VALIDATION_ERROR", errmsg, "load_existing",
                               static_cast<int>(lerr));
        }
    }

    // Snapshot pre-transaction feature IDs & origin path for atomic rollback on create=false failure
    std::unordered_set<int> pre_feat_ids;
    std::wstring pre_origin_path;
    bool mutated_existing_state = false;
    if (!created_fresh_model && board) {
        pre_feat_ids = snapshot_feature_ids(board);
        ProPath orig_p = {};
        if (ProMdlOriginGet(board, orig_p) == PRO_TK_NO_ERROR && orig_p[0])
            pre_origin_path = orig_p;
        else
            pre_origin_path = DaemonSessionState::resolve_disk_file(target_p.wstring());
    }

    auto rollback_on_failure = [&]() {
        if (!board)
            return;
        ctx.session.invalidate_topo_cache(board);
        if (created_fresh_model) {
            ctx.session.forget_loaded(board);
            int wid = -1;
            if (ProMdlWindowGet(board, &wid) == PRO_TK_NO_ERROR && wid >= 0)
                ProWindowDelete(wid);
            ProMdlErase(board);
            board = nullptr;
            return;
        }
        // Edit-existing rollback: delete features added during this transaction
        bool need_reload = mutated_existing_state;
        int *fids = nullptr;
        ProFeatStatus *fsts = nullptr;
        int nf = 0;
        ProArrayAlloc(0, sizeof(int), 1, reinterpret_cast<ProArray *>(&fids));
        ProArrayAlloc(0, sizeof(ProFeatStatus), 1, reinterpret_cast<ProArray *>(&fsts));
        std::vector<int> added_fids;
        if (ProSolidFeatstatusGet(static_cast<ProSolid>(board), &fids, &fsts, &nf) ==
                PRO_TK_NO_ERROR &&
            fids) {
            for (int i = 0; i < nf; ++i) {
                if (pre_feat_ids.find(fids[i]) == pre_feat_ids.end())
                    added_fids.push_back(fids[i]);
            }
        }
        if (fids)
            ProArrayFree(reinterpret_cast<ProArray *>(&fids));
        if (fsts)
            ProArrayFree(reinterpret_cast<ProArray *>(&fsts));

        if (!added_fids.empty() && !need_reload) {
            int *del_arr = nullptr;
            ProFeatureDeleteOptions *dopts = nullptr;
            if (ProArrayAlloc(static_cast<int>(added_fids.size()), sizeof(int), 1,
                              reinterpret_cast<ProArray *>(&del_arr)) == PRO_TK_NO_ERROR &&
                ProArrayAlloc(1, sizeof(ProFeatureDeleteOptions), 1,
                              reinterpret_cast<ProArray *>(&dopts)) == PRO_TK_NO_ERROR) {
                for (size_t k = 0; k < added_fids.size(); ++k)
                    del_arr[k] = added_fids[k];
                dopts[0] = PRO_FEAT_DELETE_CLIP;
                ProError derr = ProFeatureWithoptionsDelete(
                    static_cast<ProSolid>(board), del_arr, dopts, PRO_REGEN_NO_FLAGS);
                if (derr != PRO_TK_NO_ERROR)
                    need_reload = true;
            } else {
                need_reload = true;
            }
            if (del_arr)
                ProArrayFree(reinterpret_cast<ProArray *>(&del_arr));
            if (dopts)
                ProArrayFree(reinterpret_cast<ProArray *>(&dopts));
        }

        // If in-place edits happened or feature delete failed, reload clean on-disk file if present
        std::error_code rec;
        if (need_reload && !pre_origin_path.empty() && fs::is_regular_file(pre_origin_path, rec)) {
            ProMdl dirty = board;
            ctx.session.forget_loaded(dirty);
            int wid = -1;
            if (ProMdlWindowGet(dirty, &wid) == PRO_TK_NO_ERROR && wid >= 0)
                ProWindowDelete(wid);
            if (ProMdlErase(dirty) == PRO_TK_NO_ERROR) {
                ProPath rp = {};
                if (pre_origin_path.size() < PRO_PATH_SIZE) {
                    wcscpy_s(rp, PRO_PATH_SIZE, pre_origin_path.c_str());
                    ProMdl reloaded = nullptr;
                    if (ProMdlFiletypeLoad(rp, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &reloaded) ==
                            PRO_TK_NO_ERROR &&
                        reloaded) {
                        board = reloaded;
                    }
                }
            }
        }
    };

    const long long baseline_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                      std::chrono::steady_clock::now() - t_base0)
                                      .count();

    // Execute ops sequentially using verified native feature kernels
    const auto t_exec0 = std::chrono::steady_clock::now();
    J produced_models = J::array();
    J deferred_derived_ops = J::array();
    J per_op_ms = J::array();
    int current_op_index = -1;
    std::string current_op_label;
    std::string current_op_kind;
    try {
        if (req.contains("accuracy_mm") && req["accuracy_mm"].is_number()) {
            mutated_existing_state = true;
            CK(apply_absolute_accuracy_mm(ctx.session, board, req["accuracy_mm"].get<double>()));
        }
        for (size_t i = start_op_index; i < ops.size(); ++i) {
            const auto top0 = std::chrono::steady_clock::now();
            current_op_index = static_cast<int>(i);
            std::string op_kind = ops[i].value("op", "");
            current_op_kind = op_kind;
            current_op_label = ops[i].value("label", op_kind);
            if (op_kind == "mirror_part" || op_kind == "split_bodies") {
                deferred_derived_ops.push_back(flatten_op(ops[i], current_op_index));
                continue;
            }
            if (op_kind == "modify_dim" || op_kind == "set_dimensions" ||
                op_kind == "set_sketch_dimensions" || op_kind == "set_parameter" ||
                op_kind == "set_parameters" || op_kind == "suppress" || op_kind == "resume" ||
                op_kind == "delete_feature" || op_kind == "feature_state" ||
                op_kind == "set_accuracy" || op_kind == "update_sketch_geometry") {
                mutated_existing_state = true;
            }
            ctx.set_stage("exec_" + (op_kind.empty() ? "op" : op_kind), current_op_index);
            execute_v2_op(ctx.session, ops[i], current_op_index, created_labels);
            per_op_ms.push_back(
                {{"op", op_kind},
                 {"label", current_op_label},
                 {"ms", std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::steady_clock::now() - top0)
                            .count()}});
        }
    } catch (const SelectorFailure &sf) {
        std::string err_cat = classify_exec_error(sf.code, current_op_kind, sf.what(), 0);
        J surgical = capture_surgical_failure_details(board, current_op_index, current_op_kind,
                                                      current_op_label, sf.what(), 0, pre_feat_ids,
                                                      err_cat);
        rollback_on_failure();
        return ctx.err(sf.code, sf.what(), "native_exec", nullptr, current_op_index,
                       current_op_label, sf.candidates, sf.fix_hint, std::move(surgical), err_cat);
    } catch (const std::exception &ex) {
        std::string msg = ex.what();
        if (!last_feature_errors.empty())
            msg += " [" + last_feature_errors + "]";
        std::string code = (msg.rfind("CAPABILITY_UNAVAILABLE", 0) == 0)
                               ? "CAPABILITY_UNAVAILABLE"
                               : "REGEN_FAILED";
        std::string err_cat = classify_exec_error(code, current_op_kind, msg, 0);
        J surgical = capture_surgical_failure_details(board, current_op_index, current_op_kind,
                                                      current_op_label, msg, 0, pre_feat_ids,
                                                      err_cat);
        rollback_on_failure();
        return ctx.err(code, msg, "native_exec", nullptr, current_op_index,
                       current_op_label, nullptr, "", std::move(surgical), err_cat);
    } catch (ProError perr) {
        std::string msg = last_toolkit_error.empty()
                              ? ("Creo Toolkit error during feature execution (" +
                                 std::to_string(static_cast<int>(perr)) + ")")
                              : ("Creo Toolkit error in " + last_toolkit_error + " (" +
                                 std::to_string(static_cast<int>(perr)) + ")");
        if (!last_feature_errors.empty())
            msg += " [" + last_feature_errors + "]";
        std::string err_cat =
            classify_exec_error("REGEN_FAILED", current_op_kind, msg, static_cast<int>(perr));
        J surgical = capture_surgical_failure_details(
            board, current_op_index, current_op_kind, current_op_label, msg,
            static_cast<int>(perr), pre_feat_ids, err_cat);
        rollback_on_failure();
        return ctx.err("REGEN_FAILED", msg, "native_exec", static_cast<int>(perr), current_op_index,
                       current_op_label, nullptr, "", std::move(surgical), err_cat);
    }

    const long long exec_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now() - t_exec0)
                                  .count();

    // Lightweight pre-save fingerprint & health check (replaces 3~4x legacy full inspections!)
    ctx.set_stage("fingerprint_pre_save");
    const bool will_reload = do_save && do_verify_reload;
    FastSummaryResult pre_save =
        compute_fast_summary(board, &ctx.session, !will_reload, !will_reload);
    if (pre_save.features_failed > 0 || pre_save.features_incomplete > 0) {
        std::string msg = "Model contains " + std::to_string(pre_save.features_failed) +
                          " failed and " + std::to_string(pre_save.features_incomplete) +
                          " incomplete features after regeneration.";
        std::string err_cat = classify_exec_error("REGEN_FAILED", current_op_kind, msg, 0);
        J surgical = capture_surgical_failure_details(board, current_op_index, current_op_kind,
                                                      current_op_label, msg, 0, pre_feat_ids,
                                                      err_cat);
        rollback_on_failure();
        return ctx.err("REGEN_FAILED", msg, "verify_health", nullptr, current_op_index,
                       current_op_label, nullptr, "", std::move(surgical), err_cat);
    }

    // Optional lightweight assertions check (min_volume_mm3, max_volume_mm3, expect_solid, etc.)
    bool assertions_passed = true;
    if (req.contains("assertions") && req["assertions"].is_object()) {
        const J &asrt = req["assertions"];
        if (asrt.value("expect_solid", false) && !pre_save.solid)
            assertions_passed = false;
        if (asrt.contains("min_volume_mm3") && asrt["min_volume_mm3"].is_number() &&
            pre_save.volume_mm3 < asrt["min_volume_mm3"].get<double>())
            assertions_passed = false;
        if (asrt.contains("max_volume_mm3") && asrt["max_volume_mm3"].is_number() &&
            pre_save.volume_mm3 > asrt["max_volume_mm3"].get<double>())
            assertions_passed = false;
        if (!assertions_passed) {
            rollback_on_failure();
            return ctx.err("ASSERTION_FAILED", "Post-execution geometry assertions failed.",
                           "verify_assertions");
        }
    }

    // Save + Erase + Reload + Lightweight Fingerprint Match
    long long save_ms = 0;
    long long reload_verify_ms = 0;
    bool saved_reloaded = false;
    bool fp_matched = true;
    std::wstring saved_disk_path;
    FastSummaryResult final_summary = pre_save;

    if (do_save) {
        const auto t_save0 = std::chrono::steady_clock::now();
        ctx.set_stage("save_backup");
        ScopedWorkDir wd_save(out_dir.wstring());
        ProPath dest = {};
        wcscpy_s(dest, PRO_PATH_SIZE, out_dir.wstring().c_str());
        ProError serr = ProMdlnameBackup(board, dest);
        if (serr != PRO_TK_NO_ERROR) {
            return ctx.err("REGEN_FAILED",
                           "ProMdlnameBackup failed (code=" +
                               std::to_string(static_cast<int>(serr)) + ")",
                           "save_backup", static_cast<int>(serr));
        }
        std::wstring base_file =
            (out_dir / (mname + (mdl_type == PRO_MDL_ASSEMBLY ? L".asm" : L".prt"))).wstring();
        saved_disk_path = DaemonSessionState::resolve_disk_file(base_file);
        save_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                      std::chrono::steady_clock::now() - t_save0)
                      .count();

        if (do_verify_reload && !saved_disk_path.empty()) {
            const auto t_rel0 = std::chrono::steady_clock::now();
            ctx.set_stage("reload_verify");
            ctx.session.forget_loaded(board);
            int open_win = -1;
            if (ProMdlWindowGet(board, &open_win) == PRO_TK_NO_ERROR && open_win >= 0)
                ProWindowDelete(open_win);
            ProError eerr = ProMdlErase(board);
            board = nullptr;
            if (eerr != PRO_TK_NO_ERROR) {
                return ctx.err("REGEN_FAILED",
                               "ProMdlErase before reload verification failed (code=" +
                                   std::to_string(static_cast<int>(eerr)) + ")",
                               "reload_erase", static_cast<int>(eerr));
            }
            ScopedWorkDir wd_reload;
            if (mdl_type == PRO_MDL_ASSEMBLY)
                wd_reload.change_to(out_dir.wstring());
            ProPath rpath = {};
            wcscpy_s(rpath, PRO_PATH_SIZE, saved_disk_path.c_str());
            ProError lerr = ProMdlFiletypeLoad(rpath, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &board);
            if (lerr != PRO_TK_NO_ERROR || !board) {
                return ctx.err("REGEN_FAILED",
                               "ProMdlFiletypeLoad during reload verification failed (code=" +
                                   std::to_string(static_cast<int>(lerr)) + ")",
                               "reload_load", static_cast<int>(lerr));
            }
            ProError rerr = ProSolidRegenerate(static_cast<ProSolid>(board), PRO_REGEN_NO_FLAGS);
            if (rerr != PRO_TK_NO_ERROR) {
                return ctx.err("REGEN_FAILED",
                               "ProSolidRegenerate after reload failed (code=" +
                                   std::to_string(static_cast<int>(rerr)) + ")",
                               "reload_regen", static_cast<int>(rerr));
            }
            final_summary = compute_fast_summary(board, &ctx.session);
            fp_matched = pre_save.fingerprint_matches(final_summary);
            if (!fp_matched) {
                return ctx.err("ASSERTION_FAILED",
                               "Lightweight geometry fingerprint drifted after save/reload.",
                               "reload_compare");
            }
            saved_reloaded = true;
            reload_verify_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::steady_clock::now() - t_rel0)
                                   .count();
        }
    }

    // Track newly created/reloaded model in daemon LRU (if not already tracked)
    if (board && !ctx.session.is_daemon_loaded(board)) {
        ctx.session.loaded_lru.push_back(DaemonLoadedEntry{
            board, DaemonSessionState::to_upper(mname), mdl_type,
            saved_disk_path.empty() ? raw_path : saved_disk_path, ++ctx.session.access_seq});
        ctx.session.enforce_lru_cap(board);
    }

    // Optional inline quick preview raster if requested (with instant-view config guard)
    std::string preview_out;
    long long preview_ms = 0;
    if (board && req.contains("render_preview_path") && req["render_preview_path"].is_string() &&
        !req["render_preview_path"].get<std::string>().empty()) {
        const auto t_p0 = std::chrono::steady_clock::now();
        ProName k1 = L"MAX_ANIMATION_TIME", k2 = L"MIN_ANIMATION_STEPS";
        ProPath v1_old = {}, v2_old = {}, zero_v = L"0.0", one_v = L"1";
        bool has1 = (ProConfigoptionGet(k1, v1_old) == PRO_TK_NO_ERROR);
        bool has2 = (ProConfigoptionGet(k2, v2_old) == PRO_TK_NO_ERROR);
        if (has1) ProConfigoptSet(k1, zero_v);
        if (has2) ProConfigoptSet(k2, one_v);

        std::wstring ppath = wide(req["render_preview_path"].get<std::string>());
        PreviewStepOutcome pout =
            capture_preview(board, ppath, true, 6.4, 4.8, PRORASTERTYPE_JPEG);
        if (preview_written(pout))
            preview_out = utf8(ppath);

        if (has1) ProConfigoptSet(k1, v1_old);
        if (has2) ProConfigoptSet(k2, v2_old);
        preview_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                         std::chrono::steady_clock::now() - t_p0)
                         .count();
    }

    // Execute any deferred derived-model ops (mirror_part / split_bodies) after main part is saved & verified
    for (const auto &dop : deferred_derived_ops) {
        std::string dkind = dop.value("op", "");
        J sub_req = dop;
        if (!sub_req.contains("target") || sub_req["target"].get<std::string>().empty()) {
            sub_req["target"] = saved_disk_path.empty() ? utf8(mname) : utf8(saved_disk_path);
        }
        if (!sub_req.contains("output_dir") && dkind == "split_bodies")
            sub_req["output_dir"] = utf8(out_dir.wstring());
        if (!sub_req.contains("save"))
            sub_req["save"] = do_save;
        if (!sub_req.contains("verify_reload"))
            sub_req["verify_reload"] = do_verify_reload;
        if (!sub_req.contains("verify_mode"))
            sub_req["verify_mode"] = verify_mode;
        J sub_resp = (dkind == "mirror_part") ? handle_v2_mirror_part(ctx, sub_req)
                                              : handle_v2_split_bodies(ctx, sub_req);
        if (!sub_resp.value("ok", false))
            return sub_resp;
        if (sub_resp.contains("data") && sub_resp["data"].contains("produced_models") &&
            sub_resp["data"]["produced_models"].is_array()) {
            for (const auto &pm : sub_resp["data"]["produced_models"])
                produced_models.push_back(pm);
        }
    }

    J data = {
        {"model",
         {{"name", final_summary.model_name},
          {"type", final_summary.model_type},
          {"path", saved_disk_path.empty() ? final_summary.origin_path : utf8(saved_disk_path)},
          {"state_hash", final_summary.state_hash}}},
        {"state_hash", final_summary.state_hash},
        {"summary", final_summary.to_summary_json()},
        {"fingerprint", final_summary.to_fingerprint_json()},
        {"changes", {{"created", created_labels}, {"modified", J::array()}, {"deleted", J::array()}}},
        {"verified",
         {{"verify_mode", verify_mode},
          {"saved_reloaded", saved_reloaded},
          {"fingerprint_matched", fp_matched},
          {"assertions_passed", assertions_passed}}},
        {"produced_models", std::move(produced_models)},
        {"timings_ms",
         {{"baseline", baseline_ms},
          {"exec", exec_ms},
          {"per_op", std::move(per_op_ms)},
          {"save", save_ms},
          {"reload_verify", reload_verify_ms},
          {"preview", preview_ms}}},
    };
    if (!preview_out.empty())
        data["preview_path"] = preview_out;
    return ctx.ok(std::move(data));
}

// ============================================================================
// Command: v2_batch_exec (single-IPC sequential batch model construction)
// ============================================================================
J handle_v2_batch_exec(JobContext &ctx, const J &req) {
    const auto t_batch0 = std::chrono::steady_clock::now();
    if (!req.contains("items") || !req["items"].is_array() || req["items"].empty()) {
        return ctx.err("VALIDATION_ERROR",
                       "items must be a non-empty array for v2_batch_exec.", "batch_exec_preflight");
    }
    const J &items = req["items"];
    const bool stop_on_error = req.value("stop_on_error", false);
    const std::string default_work_dir =
        req.value("work_dir", req.value("default_work_dir", std::string()));
    const std::string default_verify_mode =
        req.value("verify_mode", req.value("default_verify_mode", std::string("memory_fast")));
    const bool default_save = req.value("save", true);
    const std::string default_tmpl = req.value("template_path", std::string());
    const bool has_default_overwrite = req.contains("overwrite") && req["overwrite"].is_boolean();
    const bool default_overwrite = has_default_overwrite ? req["overwrite"].get<bool>() : false;

    J results = J::array();
    int succeeded = 0;
    int failed = 0;
    bool stopped_early = false;

    for (size_t idx = 0; idx < items.size(); ++idx) {
        const auto t_item0 = std::chrono::steady_clock::now();
        ctx.set_stage("batch_exec_" + std::to_string(idx), static_cast<int>(idx));
        const J &raw_item = items[idx];
        if (!raw_item.is_object()) {
            ++failed;
            results.push_back({
                {"index", static_cast<int>(idx)},
                {"target", ""},
                {"cmd", "v2_exec_plan"},
                {"ok", false},
                {"elapsed_ms", 0},
                {"error", {{"code", "VALIDATION_ERROR"}, {"message", "Batch item must be an object."}}},
            });
            if (stop_on_error) {
                stopped_early = (idx + 1 < items.size());
                break;
            }
            continue;
        }

        J sub_req = raw_item;
        if (!default_work_dir.empty() &&
            (!sub_req.contains("work_dir") || !sub_req["work_dir"].is_string() ||
             sub_req["work_dir"].get<std::string>().empty())) {
            sub_req["work_dir"] = default_work_dir;
        }
        if (!sub_req.contains("save"))
            sub_req["save"] = default_save;
        if (!sub_req.contains("verify_mode") && !sub_req.contains("verify_reload")) {
            sub_req["verify_mode"] = default_verify_mode;
            sub_req["verify_reload"] = (default_verify_mode == "reload");
        } else if (sub_req.contains("verify_mode") && !sub_req.contains("verify_reload")) {
            std::string vm = sub_req["verify_mode"].is_string()
                                 ? sub_req["verify_mode"].get<std::string>()
                                 : std::string("memory_fast");
            std::transform(vm.begin(), vm.end(), vm.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            sub_req["verify_reload"] = (vm == "reload");
        }
        if (!default_tmpl.empty() && !sub_req.contains("template_path"))
            sub_req["template_path"] = default_tmpl;
        if (has_default_overwrite && !sub_req.contains("overwrite"))
            sub_req["overwrite"] = default_overwrite;

        // Detect specialized single-op dispatch (mirror_part / split_bodies / import) seamlessly
        std::string item_cmd = sub_req.value("cmd", std::string());
        if (item_cmd.empty() && sub_req.contains("ops") && sub_req["ops"].is_array() &&
            sub_req["ops"].size() == 1 && sub_req["ops"][0].is_object()) {
            const J &op0 = sub_req["ops"][0];
            std::string op_kind = op0.value("op", std::string());
            if (op_kind == "mirror_part" || op_kind == "split_bodies") {
                J merged = op0;
                if (op0.contains("params") && op0["params"].is_object()) {
                    for (auto it = op0["params"].begin(); it != op0["params"].end(); ++it)
                        merged[it.key()] = it.value();
                }
                if (!merged.contains("target") && sub_req.contains("target"))
                    merged["target"] = sub_req["target"];
                if (!merged.contains("work_dir") && sub_req.contains("work_dir"))
                    merged["work_dir"] = sub_req["work_dir"];
                if (!merged.contains("save"))
                    merged["save"] = sub_req["save"];
                if (!merged.contains("verify_reload"))
                    merged["verify_reload"] = sub_req.value("verify_reload", false);
                if (!merged.contains("overwrite") && sub_req.contains("overwrite"))
                    merged["overwrite"] = sub_req["overwrite"];
                sub_req = std::move(merged);
                item_cmd = (op_kind == "mirror_part") ? "v2_mirror_part" : "v2_split_bodies";
            }
        }
        if (item_cmd.empty())
            item_cmd = "v2_exec_plan";

        J item_resp;
        try {
            if (item_cmd == "v2_mirror_part")
                item_resp = handle_v2_mirror_part(ctx, sub_req);
            else if (item_cmd == "v2_split_bodies")
                item_resp = handle_v2_split_bodies(ctx, sub_req);
            else if (item_cmd == "v2_import")
                item_resp = handle_v2_import(ctx, sub_req);
            else
                item_resp = handle_v2_exec_plan(ctx, sub_req);
        } catch (const std::exception &ex) {
            item_resp = ctx.err("EXEC_EXCEPTION", ex.what(), "batch_exec_item");
        } catch (...) {
            item_resp = ctx.err("EXEC_EXCEPTION", "Unknown exception in v2_batch_exec item.",
                                "batch_exec_item");
        }

        const long long item_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                      std::chrono::steady_clock::now() - t_item0)
                                      .count();
        const bool item_ok = item_resp.value("ok", false);
        J entry = {
            {"index", static_cast<int>(idx)},
            {"target", raw_item.value("target", sub_req.value("target", std::string()))},
            {"cmd", item_cmd},
            {"ok", item_ok},
            {"elapsed_ms", item_ms},
        };
        if (item_ok) {
            ++succeeded;
            entry["data"] = item_resp.contains("data") ? item_resp["data"] : J::object();
        } else {
            ++failed;
            entry["error"] = item_resp.contains("error")
                                 ? item_resp["error"]
                                 : J{{"code", "UNKNOWN"}, {"message", "Batch item failed."}};
        }
        results.push_back(std::move(entry));
        if (!item_ok && stop_on_error) {
            stopped_early = (idx + 1 < items.size());
            break;
        }
    }

    const long long total_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::steady_clock::now() - t_batch0)
                                   .count();
    return ctx.ok({
        {"total", static_cast<int>(items.size())},
        {"succeeded", succeeded},
        {"failed", failed},
        {"stopped_early", stopped_early},
        {"verify_mode", default_verify_mode},
        {"elapsed_ms", total_ms},
        {"results", std::move(results)},
    });
}

ProError apply_absolute_accuracy_mm(DaemonSessionState &session, ProMdl mdl, double accuracy_mm) {
    if (!mdl || accuracy_mm <= 0.0)
        return PRO_TK_BAD_INPUTS;
    double s = 1.0;
    auto it = session.mm_scale_cache.find(mdl);
    if (it != session.mm_scale_cache.end() && it->second > 0.0) {
        s = it->second;
    } else {
        InspectionLengthUnits lu = inspect_length_units(mdl);
        if (lu.length.name == L"cm")
            s = 10.0;
        else if (lu.length.name == L"m")
            s = 1000.0;
        else if (lu.length.name == L"in" || lu.length.name == L"inch")
            s = 25.4;
        else if (lu.length.name == L"ft")
            s = 304.8;
        session.mm_scale_cache[mdl] = s;
    }
    const double acc_native = accuracy_mm / s;
    ProError err = ProSolidAccuracySet(static_cast<ProSolid>(mdl), PRO_ACCURACY_ABSOLUTE, acc_native);
    if (err != PRO_TK_NO_ERROR)
        return err;
    err = ProSolidRegenerate(static_cast<ProSolid>(mdl), PRO_REGEN_NO_FLAGS);
    session.invalidate_topo_cache(mdl);
    return err;
}

J resolve_selector_v2_public(DaemonSessionState &session, ProMdl mdl, const J &sel,
                             const std::string &default_select) {
    return resolve_selector_v2(session, mdl, sel, default_select);
}

void set_active_v2_session(DaemonSessionState *session) {
    g_active_v2_session = session;
}

DaemonSessionState *get_active_v2_session() {
    return g_active_v2_session;
}

ProSelection resolve_selector_v2_to_selection(const J &sel, const std::string &default_select) {
    if (!g_active_v2_session || !board)
        throw std::runtime_error(
            "Selector v2 cannot be resolved outside an active v2 execution session.");
    J resolved = resolve_selector_v2(*g_active_v2_session, board, sel, default_select);
    if (resolved.empty() || !resolved[0].is_object())
        throw std::runtime_error("Selector v2 matched no geometry reference.");
    const J &first = resolved[0];
    std::string k = first.value("kind", "");
    if (k == "surface" && first.contains("id") && first["id"].is_number_integer())
        return selection(first["id"].get<int>(), PRO_SURFACE);
    if (k == "edge" && first.contains("id") && first["id"].is_number_integer())
        return selection(first["id"].get<int>(), PRO_EDGE);
    if (k == "datum_plane" && first.contains("axis") && first["axis"].is_string()) {
        std::string ax = first["axis"].get<std::string>();
        int idx = (ax == "x" || ax == "X") ? 0 : (ax == "y" || ax == "Y") ? 1 : 2;
        std::array<int, 3> dtm = get_principal_datum_sids(*g_active_v2_session, board);
        if (dtm[static_cast<size_t>(idx)] >= 0)
            return selection(dtm[static_cast<size_t>(idx)], PRO_SURFACE);
    }
    return resolve(first);
}

} // namespace creov2
