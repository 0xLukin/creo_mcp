#pragma once

#include "generic_api.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

// FEAT-145: expand geometric surface selectors in shell.remove_surfaces
// (e.g. {kind:"cylinder", radius_mm:113.85, axis:[0,1,0]} or
// {kind:"surface_filter", ...}) into all matching solid face IDs on the target
// body so split half-cylinders in Creo are captured automatically.
inline void expand_shell_remove_surfaces(const J &remove_surfaces, int resolved_body_id,
                                         J &expanded_remove, J &resolved_remove_ids) {
    J cached_surfaces = nullptr;
    auto load_surfaces = [&]() -> const J & {
        if (cached_surfaces.is_null()) {
            J st = inspection(false);
            cached_surfaces = st.value("surfaces", J::array());
        }
        return cached_surfaces;
    };
    std::set<int> seen_ids;
    for (const auto &entry : remove_surfaces) {
        const std::string kind = entry.is_object() ? entry.value("kind", "") : "";
        if (kind == "cylinder" || kind == "surface_filter") {
            const std::string want_type =
                kind == "cylinder" ? std::string("cylinder") : entry.value("type", std::string(""));
            const bool has_radius = entry.contains("radius_mm") && entry["radius_mm"].is_number();
            const double want_radius = has_radius ? entry["radius_mm"].get<double>() : 0.0;
            const double radius_tol = entry.value("radius_tolerance_mm", 0.05);
            const bool has_axis =
                entry.contains("axis") && entry["axis"].is_array() && entry["axis"].size() == 3;
            V want_axis = has_axis ? normalized(vec(entry["axis"])) : V{0.0, 0.0, 1.0};
            const bool has_normal = entry.contains("normal") && entry["normal"].is_array() &&
                                    entry["normal"].size() == 3;
            V want_normal = has_normal ? normalized(vec(entry["normal"])) : V{0.0, 0.0, 1.0};
            const double angle_tol_deg = entry.value("axis_tolerance_deg", 1.0);
            const double min_cos = cos(angle_tol_deg * 3.14159265358979323846 / 180.0);
            const bool has_origin = entry.contains("origin_mm") && entry["origin_mm"].is_array() &&
                                    entry["origin_mm"].size() == 3;
            V want_origin = has_origin ? vec(entry["origin_mm"]) : V{0.0, 0.0, 0.0};
            const double origin_tol = entry.value("origin_tolerance_mm", 0.1);
            std::vector<int> matched;
            for (const auto &s : load_surfaces()) {
                if (!s.contains("id") || !s["id"].is_number_integer())
                    continue;
                if (s.contains("body_id") && s["body_id"].is_number_integer() &&
                    s["body_id"].get<int>() != resolved_body_id)
                    continue;
                const int stype = s.value("type", -1);
                if (want_type == "cylinder" && stype != (int)PRO_SRF_CYL)
                    continue;
                if (want_type == "plane" && stype != (int)PRO_SRF_PLANE)
                    continue;
                if (has_radius) {
                    if (!s.contains("radius") || !s["radius"].is_number())
                        continue;
                    if (fabs(s["radius"].get<double>() - want_radius) > radius_tol)
                        continue;
                }
                if (has_axis) {
                    if (!s.contains("axis") || !s["axis"].is_array() || s["axis"].size() != 3)
                        continue;
                    V sa = normalized(vec(s["axis"]));
                    if (fabs(dot(sa, want_axis)) < min_cos)
                        continue;
                }
                if (has_normal) {
                    if (!s.contains("normal") || !s["normal"].is_array() || s["normal"].size() != 3)
                        continue;
                    V sn = normalized(vec(s["normal"]));
                    if (fabs(dot(sn, want_normal)) < min_cos)
                        continue;
                }
                if (has_origin) {
                    if (!s.contains("origin") || !s["origin"].is_array() || s["origin"].size() != 3)
                        continue;
                    V so = vec(s["origin"]);
                    V diff = {so[0] - want_origin[0], so[1] - want_origin[1],
                              so[2] - want_origin[2]};
                    double dist = 0.0;
                    if (stype == (int)PRO_SRF_CYL && s.contains("axis")) {
                        V sa = normalized(vec(s["axis"]));
                        double proj = dot(diff, sa);
                        V perp = {diff[0] - proj * sa[0], diff[1] - proj * sa[1],
                                  diff[2] - proj * sa[2]};
                        dist = sqrt(dot(perp, perp));
                    } else if (stype == (int)PRO_SRF_PLANE && s.contains("normal")) {
                        V sn = normalized(vec(s["normal"]));
                        dist = fabs(dot(diff, sn));
                    } else {
                        dist = sqrt(dot(diff, diff));
                    }
                    if (dist > origin_tol)
                        continue;
                }
                matched.push_back(s["id"].get<int>());
            }
            if (matched.empty()) {
                throw std::runtime_error(
                    "Shell remove_surfaces selector matched 0 faces on body_id=" +
                    std::to_string(resolved_body_id) + ": " + entry.dump());
            }
            std::sort(matched.begin(), matched.end());
            for (int sid : matched) {
                if (seen_ids.insert(sid).second) {
                    expanded_remove.push_back({{"kind", "surface"}, {"id", sid}});
                    resolved_remove_ids.push_back(sid);
                }
            }
        } else {
            if (kind == "surface" && entry.contains("id") && entry["id"].is_number_integer()) {
                int sid = entry["id"].get<int>();
                if (seen_ids.insert(sid).second)
                    resolved_remove_ids.push_back(sid);
            }
            expanded_remove.push_back(entry);
        }
    }
}
