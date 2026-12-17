#pragma once

#include "generic_api.h"

#include <algorithm>
#include <cstdio>
#include <string>

// ProFeatureWithoptionsCreate reports an invalid section only as a bare code;
// Toolkit validation stays authoritative. Report the native section counts
// when they are available and say plainly when they do not identify the cause
// instead of naming one (R3 §4.2, BUG-274).
inline std::string build_section_create_failure(const J &op, bool revolve, ProError error,
                                                const J &section) {
    const bool is_thin = op.contains("thin") && !op["thin"].is_null();
    std::string m =
        revolve ? (is_thin ? "Thin revolve" : "Revolve") : (is_thin ? "Thin extrude" : "Extrude");
    m += " feature creation failed (ProFeatureWithoptionsCreate=" + std::to_string(error) + ")";
    if (revolve && is_thin) {
        const double thick = op["thin"].is_number() ? op["thin"].get<double>() : 0.0;
        const std::string side = op.value("thin_side", std::string("both"));
        const double offset_req = side == "both" ? thick * 0.5 : thick;
        m += ". Thin revolve supports both single continuous open chains and closed profiles "
             "(thin=" +
             std::to_string(thick) + " mm, thin_side='" + side +
             "'). When Creo rejects a thin revolve with -1, check whether offsetting by " +
             std::to_string(offset_req) +
             " mm collapses any small-radius arc (radius <= offset) to a zero-radius / "
             "self-intersecting corner, or whether the offset wall crosses the revolve axis. Try "
             "switching thin_side ('side_one'/'side_two'/'both'), increasing arc radii, or "
             "adding a sketch {\"type\":\"offset\",\"name\":\"wall\",\"distance\":" +
             std::to_string(thick) +
             ",\"side\":\"right\",\"cap_ends\":true} entity (which automatically collapses "
             "R<=offset concave fillets into sharp corners and closes the wall contour for "
             "solid revolve).";
        // BUG-274: inspect stored sketch arcs to name concrete arcs with radius <= offset_req.
        if (thick > 0.0 && op.contains("sketch") && op["sketch"].is_string()) {
            const J *sk_meta = alias_entry(op["sketch"].get<std::string>());
            if (sk_meta && sk_meta->contains("geometry") && sk_meta->at("geometry").is_array()) {
                std::string tight_arcs;
                int tight_count = 0;
                for (const J &e : sk_meta->at("geometry")) {
                    if (e.is_object() && e.value("type", "") == "arc" && e.contains("radius") &&
                        e["radius"].is_number()) {
                        double r = e["radius"].get<double>();
                        if (r <= offset_req + 1e-6) {
                            if (tight_count > 0)
                                tight_arcs += ", ";
                            if (tight_count < 6) {
                                char buf[96];
                                snprintf(buf, sizeof(buf), "%s(R=%.4g)",
                                         e.value("name", std::string("arc")).c_str(), r);
                                tight_arcs += buf;
                            }
                            tight_count++;
                        }
                    }
                }
                if (tight_count > 0) {
                    m += " Detected " + std::to_string(tight_count) +
                         " arc(s) with radius <= offset (" + tight_arcs +
                         "), which can collapse when offset toward their concave side.";
                }
            }
        }
    } else if (revolve) {
        m += ". The closed profile must lie entirely on one side of the revolve axis and must "
             "not cross it; entities may touch the axis. The sketch must contain a centerline, "
             "or an explicit axis must be supplied, and the profile must be closed.";
    } else {
        m += ". Toolkit rejected the referenced sketch section; the return code alone does not "
             "identify whether closure, a geometric condition or the feature tree caused it.";
    }
    if (section.value("available", false)) {
        m += " Detected native section: " + std::to_string(section["closed_contours"].get<int>()) +
             " closed contour(s), " + std::to_string(section["contours"].get<int>()) +
             " contour(s), " + std::to_string(section["entities"].get<int>()) + " entity(ies), " +
             std::to_string(section["open_ends"].get<int>()) + " open end(s).";
        if (section["open_ends"].get<int>() > 0) {
            int open_contours =
                section["contours"].get<int>() - section["closed_contours"].get<int>();
            if (!revolve && op.value("mode", std::string("add")) == "surface") {
                if (open_contours > 1)
                    m += " The section contains multiple open contours. Try one sketch and "
                         "surface extrude per open contour.";
                else
                    m += " The section contains open ends; check the curve geometry and "
                         "surface extrusion settings.";
            } else if (is_thin) {
                if (open_contours > 1)
                    m += std::string(revolve ? " Thin revolve" : " Thin extrude") +
                         " with open contours requires a single continuous open chain per sketch "
                         "(detected " +
                         std::to_string(open_contours) +
                         " open contours). Split each disconnected chain into its own sketch and "
                         "thin feature.";
                else
                    m += std::string(revolve ? " Thin revolve" : " Thin extrude") +
                         " with an open contour failed; check curve geometry (especially arc "
                         "radii <= wall offset), thickness, and thin_side settings.";
            } else {
                m += " The section carries open ends, so it is not a closed profile.";
            }
            if (section.contains("max_endpoint_gap_mm")) {
                char gap_text[64];
                snprintf(gap_text, sizeof(gap_text), "%.9g",
                         section["max_endpoint_gap_mm"].get<double>());
                m += " Max open endpoint gap " + std::string(gap_text) +
                     " mm (diagnostic sampling, not a kernel welding tolerance).";
            }
            if (section.contains("open_end_samples") && section["open_end_samples"].is_array() &&
                !section["open_end_samples"].empty()) {
                m += " Nearest open ends:";
                size_t shown = std::min<size_t>(section["open_end_samples"].size(), 5);
                for (size_t i = 0; i < shown; i++) {
                    const J &sample = section["open_end_samples"][i];
                    char item_buf[192];
                    double px = sample["point"][0].get<double>();
                    double py = sample["point"][1].get<double>();
                    double gap = sample.value("nearest_gap_mm", 0.0);
                    int eid = sample.value("entity", -1);
                    if (sample.contains("nearest_entity") &&
                        sample["nearest_entity"].is_number_integer()) {
                        snprintf(item_buf, sizeof(item_buf),
                                 " ent_%d@(%.6g,%.6g)->ent_%d (%.9g mm)", eid, px, py,
                                 sample["nearest_entity"].get<int>(), gap);
                    } else {
                        snprintf(item_buf, sizeof(item_buf), " ent_%d@(%.6g,%.6g) (%.9g mm)", eid,
                                 px, py, gap);
                    }
                    if (i > 0)
                        m += ";";
                    m += item_buf;
                }
                m += ".";
            }
        } else if (section.contains("max_cluster_spread_mm") &&
                   section["max_cluster_spread_mm"].is_number() &&
                   section["max_cluster_spread_mm"].get<double>() > 0.0) {
            char spread_text[64];
            snprintf(spread_text, sizeof(spread_text), "%.9g",
                     section["max_cluster_spread_mm"].get<double>());
            m += std::string(" The section has no open ends, but its endpoint clusters spread up "
                             "to ") +
                 spread_text +
                 " mm at the diagnostic clustering tolerance: endpoints joined only by that "
                 "tolerance are not necessarily welded by the kernel, so a closed-looking count "
                 "can still be rejected. Snap the near-tolerance endpoints (see the sketch "
                 "profile's weldability block) and retry.";
        } else
            m += " These counts do not identify the cause; the cause is not determined.";
    } else
        m += " Native section counts are unavailable (code " +
             std::to_string(section.value("query_code", 0)) + "); the cause is not determined.";
    if (op["sketch"].is_string())
        m += " Sketch: '" + op["sketch"].get<std::string>() + "'.";
    if (!last_feature_errors.empty())
        m += " Element errors: " + last_feature_errors + ".";
    return m;
}
