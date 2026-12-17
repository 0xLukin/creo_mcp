#pragma once

// FEAT-142 & BUG-271: read-only round/chamfer dry_run preview and single-reference
// failure diagnostics helpers, kept in a dedicated header so generic_round.cpp
// stays within the 2000-line native layout gate.

#include "generic_internal.h"

#include <ProEdge.h>
#include <ProGeomitemdata.h>
#include <ProSolid.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace round_preview {

inline J detect_duplicate_circle_pairs(const J &resolved_refs, const MillimeterScale &scale,
                                       double mm_scale) {
    struct SeenCircle {
        int id;
        V center;
        double radius;
    };
    J dup_pairs = J::array();
    std::vector<SeenCircle> seen_circles;
    const double ctol = scale.known ? 0.01 / scale.scale : 0.01;
    for (const auto &ref : resolved_refs) {
        if (!ref.is_object() || !ref.contains("edge"))
            continue;
        const J &er = ref.at("edge");
        if (!er.is_object() || er.value("kind", "") != "edge" || !er.contains("id") ||
            !er["id"].is_number_integer())
            continue;
        const int eid = er["id"].get<int>();
        ProEdge edge = nullptr;
        if (ProEdgeInit((ProSolid)board, eid, &edge) != PRO_TK_NO_ERROR)
            continue;
        ProGeomitemdata *data = nullptr;
        if (ProEdgeDataGet(edge, &data) != PRO_TK_NO_ERROR || !data)
            continue;
        ProCurvedata *curve = data->data.p_curve_data;
        ProEnttype ctype = PRO_ENT_NONE;
        ProVector v1, v2, origin;
        double s0 = 0, s1 = 0, rad = 0;
        const bool circular =
            curve && ProCurvedataTypeGet(curve, &ctype) == PRO_TK_NO_ERROR &&
            ctype == PRO_ENT_ARC &&
            ProArcdataGet(curve, v1, v2, origin, &s0, &s1, &rad) == PRO_TK_NO_ERROR;
        ProGeomitemdataFree(&data);
        if (!circular)
            continue;
        V ctr = {origin[0], origin[1], origin[2]};
        bool matched_seen = false;
        for (const auto &sc : seen_circles) {
            if (std::fabs(sc.radius - rad) <= ctol && std::fabs(sc.center[0] - ctr[0]) <= ctol &&
                std::fabs(sc.center[1] - ctr[1]) <= ctol &&
                std::fabs(sc.center[2] - ctr[2]) <= ctol) {
                dup_pairs.push_back({{"edge_id_1", sc.id},
                                     {"edge_id_2", eid},
                                     {"radius_mm", rad * mm_scale},
                                     {"keep_id", std::min(sc.id, eid)}});
                matched_seen = true;
                break;
            }
        }
        if (!matched_seen)
            seen_circles.push_back({eid, ctr, rad});
    }
    return dup_pairs;
}

inline J collect_feasibility_warnings(const J &edge_diags, double req_size) {
    J warnings = J::array();
    for (const auto &ed : edge_diags) {
        const int eid = ed.value("edge_id", -1);
        if (ed.contains("dihedral_angle_deg") && ed["dihedral_angle_deg"].is_number()) {
            double dih = ed["dihedral_angle_deg"].get<double>();
            if (dih < 1.0 || dih > 179.0) {
                warnings.push_back(
                    {{"edge_id", eid},
                     {"kind", "tangent_intersection"},
                     {"dihedral_angle_deg", dih},
                     {"message",
                      "Adjacent faces meet tangentially; constant-radius solid round is not "
                      "applicable"}});
            }
        }
        if (req_size <= 0.0)
            continue;
        double min_adj = -1.0;
        for (const char *vk : {"start_vertex", "end_vertex"}) {
            if (ed.contains(vk) && ed[vk].is_object() && ed[vk].contains("min_adjacent_edge_mm") &&
                ed[vk]["min_adjacent_edge_mm"].is_number()) {
                double v = ed[vk]["min_adjacent_edge_mm"].get<double>();
                if (min_adj < 0.0 || v < min_adj)
                    min_adj = v;
            }
        }
        if (min_adj > 0.0 && req_size >= min_adj) {
            warnings.push_back({{"edge_id", eid},
                                {"kind", "radius_exceeds_adjacent_edge"},
                                {"requested_size_mm", req_size},
                                {"min_adjacent_edge_mm", min_adj}});
        }
        if (ed.contains("adjacent_surfaces") && ed["adjacent_surfaces"].is_array()) {
            for (const auto &sf : ed["adjacent_surfaces"]) {
                if (sf.is_object() && sf.contains("approx_width_mm") &&
                    sf["approx_width_mm"].is_number()) {
                    double w = sf["approx_width_mm"].get<double>();
                    if (w > 0.0 && req_size > w * 1.05) {
                        warnings.push_back({{"edge_id", eid},
                                            {"surface_id", sf.value("id", -1)},
                                            {"kind", "radius_exceeds_adjacent_surface_width"},
                                            {"requested_size_mm", req_size},
                                            {"approx_surface_width_mm", w}});
                    }
                }
            }
        }
    }
    return warnings;
}

inline void classify_surface_width_oversize(const J &ed, double req_size,
                                            std::string &failure_class, std::string &guidance) {
    if (failure_class != "kernel_rejected" || req_size <= 0.0 ||
        !ed.contains("adjacent_surfaces") || !ed["adjacent_surfaces"].is_array())
        return;
    double min_width = -1.0;
    int narrow_sid = -1;
    for (const auto &sf : ed["adjacent_surfaces"]) {
        if (sf.is_object() && sf.contains("approx_width_mm") && sf["approx_width_mm"].is_number()) {
            double w = sf["approx_width_mm"].get<double>();
            if (w > 0.0 && (min_width < 0.0 || w < min_width)) {
                min_width = w;
                narrow_sid = sf.value("id", -1);
            }
        }
    }
    if (min_width > 0.0 && req_size > min_width * 1.05) {
        failure_class = "radius_too_large";
        char buf[320];
        std::snprintf(buf, sizeof(buf),
                      "Requested size (%.4g mm) exceeds adjacent surface #%d effective width "
                      "(~%.4g mm, area/edge_length); reduce size below ~%.4g mm or model the "
                      "transition via surface blend / sketch profile.",
                      req_size, narrow_sid, min_width, min_width);
        guidance = buf;
    }
}

inline J build_single_ref_staged_failure(J &diag, const J &resolved_refs,
                                         const std::string &create_err) {
    if (!resolved_refs.empty()) {
        diag["failed_reference_index"] = 0;
        diag["failed_reference"] = resolved_refs[0];
    }
    const std::string tag = "failed with code ";
    size_t pos = create_err.find(tag);
    if (pos != std::string::npos) {
        try {
            diag["native_error_code"] = std::stoi(create_err.substr(pos + tag.size()));
        } catch (...) {
        }
    }
    J staged = {{"round_failure", diag}};
    if (!resolved_refs.empty()) {
        staged["failed_reference_index"] = 0;
        staged["failed_reference"] = resolved_refs[0];
    }
    return staged;
}

inline void reject_duplicate_round_circles(const J &op, bool chamfer) {
    struct CircleRef {
        int id;
        V center;
        double radius;
    };
    const MillimeterScale scale = length_scale_to_mm((ProMdl)board, inspect_length_units(board));
    const double tolerance = scale.known ? 1e-6 / scale.scale : 1e-6;
    std::vector<CircleRef> circles;
    for (const auto &refs : op["references"]) {
        if (!refs.is_object() || !refs.contains("edge"))
            continue;
        ProSelection s = resolve(refs.at("edge"));
        ProModelitem item;
        const ProError item_code = ProSelectionModelitemGet(s, &item);
        ProSelectionFree(&s);
        if (item_code != PRO_TK_NO_ERROR || item.type != PRO_EDGE)
            continue;
        ProEdge edge;
        if (ProEdgeInit((ProSolid)board, item.id, &edge) != PRO_TK_NO_ERROR)
            continue;
        ProGeomitemdata *data = nullptr;
        if (ProEdgeDataGet(edge, &data) != PRO_TK_NO_ERROR || !data)
            continue;
        ProCurvedata *curve = data->data.p_curve_data;
        ProEnttype curve_type = PRO_ENT_NONE;
        ProVector v1, v2, origin;
        double start = 0, end = 0, radius = 0;
        const bool circular =
            curve && ProCurvedataTypeGet(curve, &curve_type) == PRO_TK_NO_ERROR &&
            curve_type == PRO_ENT_ARC &&
            ProArcdataGet(curve, v1, v2, origin, &start, &end, &radius) == PRO_TK_NO_ERROR;
        ProGeomitemdataFree(&data);
        if (!circular)
            continue;
        const V center = {origin[0], origin[1], origin[2]};
        for (const auto &seen : circles) {
            if (std::fabs(seen.radius - radius) > tolerance ||
                std::fabs(seen.center[0] - center[0]) > tolerance ||
                std::fabs(seen.center[1] - center[1]) > tolerance ||
                std::fabs(seen.center[2] - center[2]) > tolerance)
                continue;
            const double report_scale = scale.known ? scale.scale : 1.0;
            const char *unit = scale.known ? " mm" : " (model units)";
            throw std::runtime_error(
                std::string(chamfer ? "chamfer" : "round") + " references edges " +
                std::to_string(seen.id) + " and " + std::to_string(item.id) +
                " that lie on one circle (centre " + std::to_string(center[0] * report_scale) +
                ", " + std::to_string(center[1] * report_scale) + ", " +
                std::to_string(center[2] * report_scale) + unit + ", radius " +
                std::to_string(radius * report_scale) + unit + "); keep the smallest id (" +
                std::to_string(std::min(seen.id, item.id)) +
                ") and remove the duplicate reference; if selecting via edge_filter, set "
                "merge_same_circle=true (or curve_type='circle') to keep one arc per circle "
                "automatically");
        }
        circles.push_back({item.id, center, radius});
    }
}

} // namespace round_preview
