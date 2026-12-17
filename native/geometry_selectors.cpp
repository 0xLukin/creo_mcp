#include "pch.h"
#include "generic_api.h"
#include "inspection_units.h"
#include "assembly_units.h"
// DEV-089 T1: geometric anchor selectors resolved against the current model.
//
// Included by generic.cpp after inspection() and the vector helpers, so this
// translation unit owns the whole matching rule for {kind:'geometry_selector'}.
// The request shape is frozen by creo_v2.geometry_selectors; this file is
// the second line of defence and never guesses a candidate.
//
// Coordinates in the inspection record are model length units, so every
// comparison converts model -> millimetres with the executor's own measured
// scale. An unknown scale refuses the selector instead of assuming millimetres
// (BUG-080).

// GeometrySelectorOutcome is declared in generic_api.h (shared with generic.cpp).

static double selector_component_error(const V &actual, const V &expected) {
    return std::max(std::max(fabs(actual[0] - expected[0]), fabs(actual[1] - expected[1])),
                    fabs(actual[2] - expected[2]));
}

static double selector_axis_distance(const V &point, const V &origin, const V &axis) {
    V offset = {point[0] - origin[0], point[1] - origin[1], point[2] - origin[2]};
    double along = dot(offset, axis);
    V perpendicular = {offset[0] - axis[0] * along, offset[1] - axis[1] * along,
                       offset[2] - axis[2] * along};
    return sqrt(dot(perpendicular, perpendicular));
}

static double selector_segment_distance(const V &point, const V &first, const V &second) {
    V direction = {second[0] - first[0], second[1] - first[1], second[2] - first[2]};
    double length_squared = dot(direction, direction);
    if (length_squared < 1e-18)
        return selector_component_error(point, first);
    V offset = {point[0] - first[0], point[1] - first[1], point[2] - first[2]};
    double t = dot(offset, direction) / length_squared;
    t = std::max(0.0, std::min(1.0, t));
    V nearest = {first[0] + direction[0] * t, first[1] + direction[1] * t,
                 first[2] + direction[2] * t};
    return sqrt(dot(V{point[0] - nearest[0], point[1] - nearest[1], point[2] - nearest[2]},
                    V{point[0] - nearest[0], point[1] - nearest[1], point[2] - nearest[2]}));
}

// BUG-216: curve edges (e.g. spline edges) carry sampled polylines in
// state["edge_near_polylines"][id] (or edge["curve_points"] in unit fixtures).
static const J *selector_edge_polyline(const J &state, const J &edge) {
    if (edge.contains("curve_points") && edge["curve_points"].is_array() &&
        edge["curve_points"].size() >= 2) {
        return &edge["curve_points"];
    }
    if (edge.contains("id") && edge["id"].is_number_integer() &&
        state.contains("edge_near_polylines") && state["edge_near_polylines"].is_object()) {
        const std::string key = std::to_string(edge["id"].get<int>());
        const auto &polylines = state["edge_near_polylines"];
        if (polylines.contains(key) && polylines[key].is_array() && polylines[key].size() >= 2)
            return &polylines[key];
    }
    return nullptr;
}

static double selector_polyline_distance(const V &point, const J &points, double mm_scale) {
    double best = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i + 1 < points.size(); i++) {
        const V first = scale(vec(points[i]), mm_scale);
        const V second = scale(vec(points[i + 1]), mm_scale);
        const double dist = selector_segment_distance(point, first, second);
        if (std::isfinite(dist) && dist < best)
            best = dist;
    }
    return best;
}

static std::string selector_id_list(const std::vector<int> &ids) {
    std::string text;
    for (int id : ids)
        text += (text.empty() ? "" : ", ") + std::to_string(id);
    return text;
}

std::string selector_surface_type_name(int type) {
    if (type == PRO_SRF_PLANE)
        return "plane";
    if (type == PRO_SRF_CYL)
        return "cylinder";
    return "type " + std::to_string(type);
}

static std::string selector_surface_list(const std::vector<int> &ids,
                                         const std::vector<int> &types) {
    std::string text;
    for (size_t index = 0; index < ids.size(); index++)
        text += (text.empty() ? "" : ", ") + std::to_string(ids[index]) + " (" +
                selector_surface_type_name(types[index]) + ")";
    return text;
}

static double selector_vector_norm(const V &value) {
    return sqrt(dot(value, value));
}

static V selector_cross(const V &first, const V &second) {
    return {first[1] * second[2] - first[2] * second[1],
            first[2] * second[0] - first[0] * second[2],
            first[0] * second[1] - first[1] * second[0]};
}

static std::string selector_edge_error(const std::string &form, const std::vector<int> &matches,
                                       int candidates, double tolerance, bool same_circle = false) {
    if (matches.empty()) {
        std::string text = "geometry_selector edge " + form + " matched none of the " +
                           std::to_string(candidates) +
                           " eligible model edges (tolerance_mm=" + std::to_string(tolerance) + ")";
        if (form == "point_mm") {
            text += "; a single point matches a finite straight edge or a circular arc edge "
                    "(not the circle's centre point) - name a circular edge with "
                    "center_mm+radius_mm (+full_circle:true) instead of its centre point";
        } else if (form == "circular") {
            text += "; re-read creo_inspect_model edges[].arc origin/radius and pass current "
                    "model coordinates";
        } else {
            text += "; re-read creo_inspect_model edges[].start/end and pass current "
                    "coordinates, or use {kind:'edge',id:N}";
        }
        return text;
    }
    if (same_circle) {
        // FEAT-068 A0 / 0.27.0 feedback / BUG-176: one physical rim is reported as several
        // arcs of the same circle. Every one of them passes the centre + radius
        // filter by construction, so "use a smaller tolerance_mm" can never pick
        // one; the caller can pass full_circle:true (for round/chamfer propagation),
        // narrow by point_mm on the span, or select by edge id.
        return "geometry_selector edge " + form + " matched " + std::to_string(matches.size()) +
               " arcs of one circle (ids " + selector_id_list(matches) +
               "); the rim is reported as several arcs with the same centre and radius, so a "
               "smaller tolerance_mm cannot separate them - set full_circle:true to pick one "
               "deterministic arc of the circle, add point_mm on the span you want, "
               "or select one arc with {kind:'edge',id:N}";
    }
    return "geometry_selector edge " + form + " matched " + std::to_string(matches.size()) +
           " edges (ids " + selector_id_list(matches) +
           "); use a smaller tolerance_mm or an anchor that belongs to exactly one edge";
}

// DEV-098: zero-match edge selectors report the closest eligible edges so the
// caller can re-read the measurements instead of retrying the same anchor. This
// is diagnostic only - the matcher never selects one of these edges.
static bool selector_edge_on_face(const J &selector, const J &edge) {
    if (!selector.contains("on_face"))
        return true;
    if (!edge.contains("adjacent_surfaces") || !edge.at("adjacent_surfaces").is_array())
        return false;
    const auto &faces = edge.at("adjacent_surfaces");
    return std::find(faces.begin(), faces.end(), selector.at("on_face").at("id")) != faces.end();
}

// FEAT-097: an edge adjacent to both named faces is their shared edge
// (intersection line). A face is reported in an edge's adjacent_surfaces exactly
// when the edge lies on that face's boundary.
static bool selector_edge_on_faces(const J &selector, const J &edge) {
    if (!edge.contains("adjacent_surfaces") || !edge.at("adjacent_surfaces").is_array())
        return false;
    const J &wanted = selector.at("on_faces");
    const int id0 = wanted.at(0).at("id").get<int>();
    const int id1 = wanted.at(1).at("id").get<int>();
    bool has0 = false, has1 = false;
    for (const auto &face : edge.at("adjacent_surfaces")) {
        const int fid = face.get<int>();
        if (fid == id0)
            has0 = true;
        if (fid == id1)
            has1 = true;
    }
    return has0 && has1;
}

// FEAT-097: measured length of a straight or circular edge in millimetres, used
// by the on_faces length_range_mm filter and refusal diagnostics. Returns -1
// when the edge carries no measured length (for example a spline edge).
static double selector_edge_length(const J &edge, double mm_scale) {
    if (edge.contains("start") && edge.contains("end")) {
        V a = scale(vec(edge["start"]), mm_scale);
        V b = scale(vec(edge["end"]), mm_scale);
        V d = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
        return sqrt(dot(d, d));
    }
    if (edge.contains("arc")) {
        const J &arc = edge.at("arc");
        const double radius = arc.at("radius").get<double>() * mm_scale;
        const double start = arc.at("start_angle").get<double>();
        const double finish = arc.at("end_angle").get<double>();
        return radius * fabs(finish - start);
    }
    if (edge.contains("length_mm") && edge.at("length_mm").is_number()) {
        const double len = edge.at("length_mm").get<double>();
        if (std::isfinite(len) && len >= 0.0)
            return len;
    }
    return -1.0;
}

static J selector_nearest_edges(const J &selector, const J &state, double mm_scale,
                                const std::string &form) {
    const double pi = 3.14159265358979323846;
    struct Row {
        double error;
        int id;
        J record;
    };
    std::vector<Row> rows;
    if (form == "circular") {
        const V center = vec(selector["center_mm"]);
        const double radius = selector["radius_mm"].get<double>();
        const bool filter_axis = selector.contains("axis");
        const V requested = filter_axis ? normalized(vec(selector["axis"])) : V{0, 0, 0};
        for (const auto &edge : state.value("edges", J::array())) {
            if (!selector_edge_on_face(selector, edge))
                continue;
            if (!edge.contains("arc"))
                continue;
            const J &arc = edge["arc"];
            const V arc_center = scale(vec(arc["origin"]), mm_scale);
            const double arc_radius = arc["radius"].get<double>() * mm_scale;
            const double radius_error = fabs(arc_radius - radius);
            const double center_error = selector_component_error(arc_center, center);
            J record = {{"id", edge["id"]},
                        {"center_mm", J::array({arc_center[0], arc_center[1], arc_center[2]})},
                        {"radius_mm", arc_radius},
                        {"radius_error_mm", radius_error},
                        {"center_error_mm", center_error}};
            double error = std::max(radius_error, center_error);
            if (filter_axis) {
                V arc_axis = selector_cross(vec(arc["v1"]), vec(arc["v2"]));
                const double axis_length = selector_vector_norm(arc_axis);
                if (axis_length > 1e-9) {
                    arc_axis = scale(arc_axis, 1.0 / axis_length);
                    const double cosine =
                        std::max(-1.0, std::min(1.0, fabs(dot(arc_axis, requested))));
                    const double axis_error = std::acos(cosine) * 180.0 / pi;
                    record["axis_error_deg"] = axis_error;
                }
            }
            record["error_mm"] = error;
            rows.push_back({error, edge["id"].get<int>(), record});
        }
    } else {
        const bool endpoints_form = form == "endpoints";
        const V wanted[2] = {vec(selector.contains("endpoints_mm")
                                     ? selector.at("endpoints_mm").at(0)
                                     : selector.at("point_mm")),
                             endpoints_form ? vec(selector.at("endpoints_mm").at(1)) : V{0, 0, 0}};
        const bool filter_point = selector.contains("point_mm");
        const V point = filter_point ? vec(selector["point_mm"]) : V{0, 0, 0};
        for (const auto &edge : state.value("edges", J::array())) {
            if (!selector_edge_on_face(selector, edge))
                continue;
            const J *polyline = nullptr;
            if ((!edge.contains("start") || !edge.contains("end")) &&
                (endpoints_form || !(polyline = selector_edge_polyline(state, edge)))) {
                continue;
            }
            if (polyline != nullptr) {
                const V first = scale(vec(polyline->front()), mm_scale);
                const V second = scale(vec(polyline->back()), mm_scale);
                const double point_error = selector_polyline_distance(point, *polyline, mm_scale);
                J record = {
                    {"id", edge["id"]},
                    {"endpoints_mm", J::array({J::array({first[0], first[1], first[2]}),
                                               J::array({second[0], second[1], second[2]})})},
                    {"point_error_mm", point_error},
                    {"error_mm", point_error}};
                rows.push_back({point_error, edge["id"].get<int>(), record});
                continue;
            }
            const V first = scale(vec(edge["start"]), mm_scale);
            const V second = scale(vec(edge["end"]), mm_scale);
            double endpoint_error = 0;
            J record = {{"id", edge["id"]},
                        {"endpoints_mm", J::array({J::array({first[0], first[1], first[2]}),
                                                   J::array({second[0], second[1], second[2]})})}};
            if (endpoints_form) {
                const double direct[2] = {selector_component_error(first, wanted[0]),
                                          selector_component_error(second, wanted[1])};
                const double reverse[2] = {selector_component_error(second, wanted[0]),
                                           selector_component_error(first, wanted[1])};
                const bool use_reverse =
                    std::max(reverse[0], reverse[1]) < std::max(direct[0], direct[1]);
                record["endpoint_errors_mm"] = J::array(
                    {use_reverse ? reverse[0] : direct[0], use_reverse ? reverse[1] : direct[1]});
                endpoint_error =
                    use_reverse ? std::max(reverse[0], reverse[1]) : std::max(direct[0], direct[1]);
            }
            double error = endpoint_error;
            if (filter_point) {
                const double point_error = selector_segment_distance(point, first, second);
                record["point_error_mm"] = point_error;
                error = std::max(error, point_error);
            }
            record["error_mm"] = error;
            rows.push_back({error, edge["id"].get<int>(), record});
        }
    }
    std::sort(rows.begin(), rows.end(), [](const Row &a, const Row &b) {
        if (a.error != b.error)
            return a.error < b.error;
        return a.id < b.id;
    });
    if (rows.size() > 5)
        rows.resize(5);
    J nearest = J::array();
    for (auto &row : rows) {
        row.record["suggested_reference"] = {{"kind", "edge"}, {"id", row.id}};
        nearest.push_back(std::move(row.record));
    }
    return nearest;
}

// DEV-098: zero-match surface selectors report the closest nameable faces the
// same way edges do. Only planar and cylindrical faces are listed: they are the
// only types a surface selector can name, and a wrong-type candidate is already
// reported in type_rejected_ids. Diagnostic only - never selected.
static J selector_nearest_surfaces(const J &selector, const J &state, double mm_scale) {
    const double pi = 3.14159265358979323846;
    struct Row {
        double error;
        int id;
        J record;
    };
    std::vector<Row> rows;
    const bool filter_axis = selector.contains("axis");
    const V requested = filter_axis ? normalized(vec(selector["axis"])) : V{0, 0, 0};
    const bool filter_radius = selector.contains("radius_mm");
    const double radius = filter_radius ? selector["radius_mm"].get<double>() : 0.0;
    const bool filter_center = selector.contains("center_mm");
    const V center = filter_center ? vec(selector["center_mm"]) : V{0, 0, 0};
    // radius_mm/center_mm only describe cylinders; a plane that carries the
    // requested direction is a wrong-type candidate reported elsewhere.
    const bool cylinder_only = filter_radius || filter_center;
    for (const auto &surface : state.value("surfaces", J::array())) {
        const int type = surface.value("type", -1);
        const bool plane = type == PRO_SRF_PLANE;
        const bool cylinder = type == PRO_SRF_CYL;
        if (!plane && !cylinder)
            continue;
        if (cylinder_only && !cylinder)
            continue;
        V axis = {0, 0, 0};
        bool has_axis = false;
        if (plane && surface.contains("normal")) {
            axis = normalized(vec(surface["normal"]));
            has_axis = true;
        }
        if (cylinder && surface.contains("axis")) {
            axis = normalized(vec(surface["axis"]));
            has_axis = true;
        }
        if (filter_axis && !has_axis)
            continue;
        const V origin =
            surface.contains("origin") ? scale(vec(surface["origin"]), mm_scale) : V{0, 0, 0};
        J record = {{"id", surface["id"]},
                    {"type", plane ? "plane" : "cylinder"},
                    {"coordinate_space", "model"},
                    {"suggested_reference", {{"kind", "surface"}, {"id", surface["id"]}}}};
        if (surface.contains("origin"))
            record["origin_mm"] = J::array({origin[0], origin[1], origin[2]});
        double error = 0;
        if (filter_axis) {
            const double cosine = std::max(-1.0, std::min(1.0, fabs(dot(axis, requested))));
            record["axis_error_deg"] = std::acos(cosine) * 180.0 / pi;
        }
        record[plane ? "normal" : "axis"] = J::array({axis[0], axis[1], axis[2]});
        if (cylinder && surface.contains("radius")) {
            const double measured = surface["radius"].get<double>() * mm_scale;
            record["radius_mm"] = measured;
            if (filter_radius) {
                const double radius_error = fabs(measured - radius);
                record["radius_error_mm"] = radius_error;
                error = std::max(error, radius_error);
            }
        }
        if (filter_center) {
            const double distance = selector_axis_distance(center, origin, axis);
            record["center_axis_distance_mm"] = distance;
            error = std::max(error, distance);
        }
        if (selector.contains("points_mm")) {
            double worst = 0;
            bool measurable = true;
            for (const auto &item : selector["points_mm"]) {
                const V point = vec(item);
                double offset = 0;
                if (plane && has_axis)
                    offset = fabs(dot(
                        V{point[0] - origin[0], point[1] - origin[1], point[2] - origin[2]}, axis));
                else if (cylinder && has_axis && surface.contains("radius"))
                    offset = fabs(selector_axis_distance(point, origin, axis) -
                                  surface["radius"].get<double>() * mm_scale);
                else {
                    measurable = false;
                    break;
                }
                worst = std::max(worst, offset);
            }
            if (!measurable)
                continue;
            record["points_offset_mm"] = worst;
            error = std::max(error, worst);
        }
        record["error_mm"] = error;
        rows.push_back({error, surface["id"].get<int>(), record});
    }
    std::sort(rows.begin(), rows.end(), [](const Row &a, const Row &b) {
        if (a.error != b.error)
            return a.error < b.error;
        return a.id < b.id;
    });
    if (rows.size() > 5)
        rows.resize(5);
    J nearest = J::array();
    for (auto &row : rows)
        nearest.push_back(std::move(row.record));
    return nearest;
}

// Distance to the finite measured arc, including a possible closest endpoint.
static double selector_arc_distance(const J &arc, const V &point, double mm_scale) {
    const V center = scale(vec(arc.at("origin")), mm_scale);
    const V x = normalized(vec(arc.at("v1"))), y = normalized(vec(arc.at("v2")));
    if (selector_vector_norm(selector_cross(x, y)) <= 1e-9)
        return std::numeric_limits<double>::infinity();
    const V delta = {point[0] - center[0], point[1] - center[1], point[2] - center[2]};
    const double radius = arc.at("radius").get<double>() * mm_scale;
    const double start = arc.at("start_angle").get<double>();
    const double finish = arc.at("end_angle").get<double>();
    constexpr double full = 6.28318530717958647692;
    const double angle = std::atan2(dot(delta, y), dot(delta, x));
    double span = finish - start;
    if (span < 0)
        span += full;
    double offset = std::fmod(angle - start, full);
    if (offset < 0)
        offset += full;
    auto distance = [&](double at) {
        V difference{};
        for (int axis = 0; axis < 3; ++axis)
            difference[axis] =
                delta[axis] - radius * (x[axis] * std::cos(at) + y[axis] * std::sin(at));
        return selector_vector_norm(difference);
    };
    return offset <= span ? distance(angle) : std::min(distance(start), distance(finish));
}

// BUG-176: test whether a 3D point lies on a measured circular arc within tolerance.
static bool selector_point_on_arc(const J &arc, const V &point, double mm_scale, double tolerance,
                                  V *out_center = nullptr, double *out_radius = nullptr,
                                  V *out_normal = nullptr, double *out_error = nullptr) {
    V arc_center = scale(vec(arc["origin"]), mm_scale);
    const double arc_radius = arc["radius"].get<double>() * mm_scale;
    V arc_v1 = normalized(vec(arc["v1"]));
    V arc_v2 = normalized(vec(arc["v2"]));
    V normal = selector_cross(arc_v1, arc_v2);
    const double normal_length = selector_vector_norm(normal);
    if (normal_length <= 1e-9)
        return false;
    normal = scale(normal, 1.0 / normal_length);
    V radial = {point[0] - arc_center[0], point[1] - arc_center[1], point[2] - arc_center[2]};
    const double plane_err = fabs(dot(radial, normal));
    if (plane_err > tolerance)
        return false;
    const double rad_err = fabs(selector_vector_norm(radial) - arc_radius);
    if (rad_err > tolerance)
        return false;
    const double two_pi = 2.0 * 3.14159265358979323846;
    const double start_angle = arc["start_angle"].get<double>();
    const double raw_span = arc["end_angle"].get<double>() - start_angle;
    if (raw_span < two_pi - 1e-6) {
        double span = raw_span;
        if (span < 0)
            span += two_pi;
        double offset = std::atan2(dot(radial, arc_v2), dot(radial, arc_v1)) - start_angle;
        offset = std::fmod(offset, two_pi);
        if (offset < 0)
            offset += two_pi;
        const double angular_tolerance = tolerance / std::max(arc_radius, 1e-9) + 1e-6;
        if (offset > span + angular_tolerance && (two_pi - offset) > angular_tolerance)
            return false;
    }
    if (out_center)
        *out_center = arc_center;
    if (out_radius)
        *out_radius = arc_radius;
    if (out_normal)
        *out_normal = normal;
    if (out_error)
        *out_error = std::max(plane_err, rad_err);
    return true;
}

static GeometrySelectorOutcome match_geometry_edge_selector(const J &selector, const J &state,
                                                            double mm_scale, double tolerance) {
    GeometrySelectorOutcome outcome;
    // BUG-155: resolve() picks PRO_EDGE/PRO_SURFACE from this field. The surface
    // matcher always set it; the edge matcher did not, so a matched edge id was
    // initialised as a surface and failed with PRO_TK_NOT_EXIST (-23).
    outcome.target = "edge";
    const bool circular = selector.contains("center_mm") || selector.contains("radius_mm");
    const bool nearest = selector.value("ambiguity", "") == "nearest";
    std::string form = circular                            ? "circular"
                       : selector.contains("endpoints_mm") ? "endpoints"
                                                           : "point_mm";
    std::vector<int> matches;
    J matched = J::array();
    int candidates = 0;
    // Every matched arc keeps its measured circle: the refusal text has to tell
    // "one rim split into arcs" apart from "the tolerance let two circles in".
    std::vector<V> matched_centers;
    std::vector<double> matched_radii;
    std::vector<V> matched_normals;
    bool all_matches_are_arcs = true;
    if (selector.contains("on_faces")) {
        const J &faces = selector.at("on_faces");
        const int face_id0 = faces.at(0).at("id").get<int>();
        const int face_id1 = faces.at(1).at("id").get<int>();
        const bool filter_length = selector.contains("length_range_mm");
        double length_min = 0.0, length_max = 0.0;
        if (filter_length) {
            length_min = selector.at("length_range_mm").at(0).get<double>();
            length_max = selector.at("length_range_mm").at(1).get<double>();
        }
        const int expected = selector.value("expected_count", 1);
        for (const auto &edge : state.value("edges", J::array())) {
            if (!selector_edge_on_faces(selector, edge))
                continue;
            candidates++;
            const double length = selector_edge_length(edge, mm_scale);
            if (filter_length && (length < 0.0 || length < length_min || length > length_max))
                continue;
            const int edge_id = edge.value("id", -1);
            matches.push_back(edge_id);
            J record = {{"id", edge_id}};
            if (length >= 0.0)
                record["length_mm"] = length;
            if (edge.contains("adjacent_surfaces"))
                record["adjacent_surfaces"] = edge.at("adjacent_surfaces");
            matched.push_back(std::move(record));
        }
        if ((int)matches.size() == 1 && expected == 1) {
            outcome.matched = true;
            outcome.id = matches[0];
            outcome.diagnostic = {{"target", "edge"},
                                  {"form", "on_faces"},
                                  {"matched_geometry_id", matches[0]},
                                  {"candidate_count", candidates},
                                  {"tolerance_mm", tolerance},
                                  {"on_faces", faces}};
            return outcome;
        }
        outcome.diagnostic = {{"target", "edge"},
                              {"form", "on_faces"},
                              {"coordinate_space", "model"},
                              {"tolerance_mm", tolerance},
                              {"candidate_count", candidates},
                              {"on_faces", faces},
                              {"expected_count", expected},
                              {"matched_ids", J(matches)},
                              {"matched", matched}};
        if (matches.empty()) {
            outcome.error = "geometry_selector edge on_faces matched none of the " +
                            std::to_string(candidates) + " edges adjacent to both surfaces " +
                            std::to_string(face_id0) + " and " + std::to_string(face_id1) +
                            "; re-read creo_inspect_model edges[].adjacent_surfaces for the "
                            "current model";
        } else {
            // FEAT-097: matches.size()==expected_count is not "more or fewer";
            // it means the declaration was right but one reference still
            // resolves exactly one edge, so the caller must pick each edge.
            const bool count_as_declared = (int)matches.size() == expected;
            outcome.error =
                "geometry_selector edge on_faces matched " + std::to_string(matches.size()) +
                " edges (ids " + selector_id_list(matches) + ") between surfaces " +
                std::to_string(face_id0) + " and " + std::to_string(face_id1) + ", " +
                (count_as_declared
                     ? "exactly the declared expected_count=" + std::to_string(expected) +
                           "; one edge reference resolves one edge, so list one "
                           "{kind:'edge',id:N} reference per edge or narrow length_range_mm"
                     : "but expected_count=" + std::to_string(expected) +
                           "; the two faces share more (or fewer) edges than expected, so the "
                           "edge is ambiguous - narrow length_range_mm or select one edge with "
                           "{kind:'edge',id:N}");
        }
        return outcome;
    }
    if (circular) {
        V center = vec(selector["center_mm"]);
        const double radius = selector["radius_mm"].get<double>();
        const bool filter_axis = selector.contains("axis");
        const double axis_tolerance = selector.value("axis_tolerance_deg", 0.5);
        const double cosine_limit = std::cos(axis_tolerance * 3.14159265358979323846 / 180.0);
        const V requested = filter_axis ? normalized(vec(selector["axis"])) : V{0, 0, 0};
        for (const auto &edge : state.value("edges", J::array())) {
            if (!selector_edge_on_face(selector, edge))
                continue;
            if (!edge.contains("arc"))
                continue; // only measured circular edges are eligible
            candidates++;
            const J &arc = edge["arc"];
            V arc_center = scale(vec(arc["origin"]), mm_scale);
            const double arc_radius = arc["radius"].get<double>() * mm_scale;
            if (fabs(arc_radius - radius) > tolerance)
                continue;
            if (selector_component_error(arc_center, center) > tolerance)
                continue;
            V arc_axis = selector_cross(vec(arc["v1"]), vec(arc["v2"]));
            const double axis_length = selector_vector_norm(arc_axis);
            if (axis_length > 1e-9)
                arc_axis = scale(arc_axis, 1.0 / axis_length);
            if (filter_axis) {
                if (axis_length <= 1e-9)
                    continue; // no measured plane normal, so no axis filter can pass
                if (fabs(dot(arc_axis, requested)) < cosine_limit)
                    continue;
            }
            if (selector.contains("point_mm")) {
                // FEAT-068 A0 / BUG-176: a full rim is often split into two arcs with the
                // same centre and radius. The point selects the piece whose measured
                // angular span contains it; it must lie on the circle.
                V point = vec(selector["point_mm"]);
                if (!selector_point_on_arc(arc, point, mm_scale, tolerance))
                    continue;
            }
            const double pi = 3.14159265358979323846;
            const double start_angle = arc.value("start_angle", 0.0);
            const double end_angle = arc.value("end_angle", 0.0);
            const double sweep_rad = fabs(end_angle - start_angle);
            const double sweep_deg = sweep_rad * 180.0 / pi;
            const double length_mm = arc_radius * sweep_rad;
            const bool is_closed = sweep_deg >= 359.0;
            matches.push_back(edge["id"].get<int>());
            matched_centers.push_back(arc_center);
            matched_radii.push_back(arc_radius);
            matched_normals.push_back(arc_axis);
            matched.push_back({{"id", edge["id"]},
                               {"radius_mm", arc_radius},
                               {"center_error_mm", selector_component_error(arc_center, center)},
                               {"length_mm", length_mm},
                               {"sweep_deg", sweep_deg},
                               {"is_closed", is_closed}});
        }
    } else {
        V expected[2] = {vec(selector.contains("endpoints_mm") ? selector.at("endpoints_mm").at(0)
                                                               : selector.at("point_mm")),
                         V{0, 0, 0}};
        if (selector.contains("endpoints_mm"))
            expected[1] = vec(selector.at("endpoints_mm").at(1));
        for (const auto &edge : state.value("edges", J::array())) {
            if (!selector_edge_on_face(selector, edge))
                continue;
            if (edge.contains("start") && edge.contains("end")) {
                candidates++;
                V first = scale(vec(edge["start"]), mm_scale);
                V second = scale(vec(edge["end"]), mm_scale);
                double error = 0;
                if (selector.contains("endpoints_mm")) {
                    // Undirected: a straight edge has no meaningful start.
                    double forward = std::max(selector_component_error(first, expected[0]),
                                              selector_component_error(second, expected[1]));
                    double reverse = std::max(selector_component_error(second, expected[0]),
                                              selector_component_error(first, expected[1]));
                    error = std::min(forward, reverse);
                    if (error > tolerance)
                        continue;
                    if (selector.contains("point_mm")) {
                        V point = vec(selector["point_mm"]);
                        if (selector_segment_distance(point, first, second) > tolerance)
                            continue;
                    }
                } else {
                    // FEAT-068 A0: one point on one finite straight edge. The
                    // distance is measured to the segment, never to its infinite
                    // line, so a point beyond an endpoint cannot match.
                    error = selector_segment_distance(expected[0], first, second);
                    if (error > tolerance)
                        continue;
                }
                matches.push_back(edge["id"].get<int>());
                all_matches_are_arcs = false;
                matched.push_back({{"id", edge["id"]}, {"anchor_error_mm", error}});
            } else if (!selector.contains("endpoints_mm") && edge.contains("arc")) {
                // BUG-176: single point_mm also matches circular arc edges when the
                // point lies on the arc curve itself (not at the circle centre).
                candidates++;
                V arc_center = {0, 0, 0};
                double arc_radius = 0.0;
                V arc_normal = {0, 0, 0};
                double error = 0.0;
                if (nearest) {
                    error = selector_arc_distance(edge["arc"], expected[0], mm_scale);
                    if (!std::isfinite(error) || error > tolerance)
                        continue;
                } else if (!selector_point_on_arc(edge["arc"], expected[0], mm_scale, tolerance,
                                                  &arc_center, &arc_radius, &arc_normal, &error)) {
                    continue;
                }
                matches.push_back(edge["id"].get<int>());
                matched_centers.push_back(arc_center);
                matched_radii.push_back(arc_radius);
                matched_normals.push_back(arc_normal);
                matched.push_back(
                    {{"id", edge["id"]}, {"anchor_error_mm", error}, {"radius_mm", arc_radius}});
            } else if (!selector.contains("endpoints_mm")) {
                if (const J *polyline = selector_edge_polyline(state, edge)) {
                    // BUG-216: single point_mm also matches spline/curve edges using
                    // their sampled curve polyline.
                    candidates++;
                    const double error =
                        selector_polyline_distance(expected[0], *polyline, mm_scale);
                    if (!std::isfinite(error) || error > tolerance)
                        continue;
                    matches.push_back(edge["id"].get<int>());
                    all_matches_are_arcs = false;
                    matched.push_back({{"id", edge["id"]}, {"anchor_error_mm", error}});
                }
            }
        }
    }
    // Only arcs sitting on one and the same circle prove that a tighter
    // tolerance cannot separate them: they pass the centre + radius filter by
    // construction. Two distinct circles that both fit inside the tolerance are
    // still separable, so they keep the generic advice.
    const double same_circle_epsilon = 1e-6;
    auto arcs_share_one_circle = [&]() -> bool {
        if (matched_centers.size() < 2)
            return false;
        for (size_t i = 1; i < matched_centers.size(); ++i) {
            if (fabs(matched_radii[i] - matched_radii[0]) > same_circle_epsilon ||
                selector_component_error(matched_centers[i], matched_centers[0]) >
                    same_circle_epsilon)
                return false;
            if (i < matched_normals.size() && selector_vector_norm(matched_normals[i]) > 1e-9 &&
                selector_vector_norm(matched_normals[0]) > 1e-9 &&
                fabs(dot(matched_normals[i], matched_normals[0])) < 1.0 - 1e-6)
                return false;
        }
        return true;
    };
    const bool matched_arcs_same_circle = arcs_share_one_circle();
    // BUG-245: Creo splits a circular hole rim into two semicircular arcs plus a
    // vertical cylinder seam edge meeting at the seam vertex (cx, y, cz - r).
    // When point_mm lands on that seam vertex, filter out the internal cylinder
    // seam edge (two coaxial half-cylinders of the exact same circle, parallel to
    // the circle normal) so the rim resolves to the circle cleanly.
    std::vector<int> filtered_seam_edge_ids;
    if (!circular && !nearest && selector.contains("point_mm") &&
        !selector.contains("endpoints_mm") && !all_matches_are_arcs && matched_arcs_same_circle &&
        selector_vector_norm(matched_normals[0]) > 1e-9) {
        const V circle_center = matched_centers[0];
        const double circle_radius = matched_radii[0];
        const V circle_normal = normalized(matched_normals[0]);
        const J empty_array = J::array();
        const J &surfaces_arr = (state.contains("surfaces") && state["surfaces"].is_array())
                                    ? state["surfaces"]
                                    : empty_array;
        const J &edges_arr =
            (state.contains("edges") && state["edges"].is_array()) ? state["edges"] : empty_array;
        auto find_surface = [&](int sid) -> const J * {
            for (const auto &s : surfaces_arr)
                if (s.value("id", -1) == sid)
                    return &s;
            return nullptr;
        };
        auto find_edge = [&](int eid) -> const J * {
            for (const auto &e : edges_arr)
                if (e.value("id", -1) == eid)
                    return &e;
            return nullptr;
        };
        auto is_matching_cylinder = [&](const J *surf) -> bool {
            if (!surf || surf->value("type", -1) != PRO_SRF_CYL || !surf->contains("axis") ||
                !surf->contains("origin") || !surf->contains("radius"))
                return false;
            const double sr = (*surf)["radius"].get<double>() * mm_scale;
            if (fabs(sr - circle_radius) > 1e-4)
                return false;
            const V s_axis = normalized(vec((*surf)["axis"]));
            if (fabs(dot(s_axis, circle_normal)) < 1.0 - 1e-4)
                return false;
            const V s_orig = scale(vec((*surf)["origin"]), mm_scale);
            return selector_axis_distance(circle_center, s_orig, s_axis) <= 1e-4;
        };
        std::vector<int> arc_ids;
        std::vector<int> seam_ids;
        bool all_non_arcs_are_seams = true;
        for (const auto &cand : matched) {
            const int cid = cand.at("id").get<int>();
            if (cand.contains("radius_mm")) {
                arc_ids.push_back(cid);
                continue;
            }
            const J *edge = find_edge(cid);
            bool is_seam = false;
            if (edge && edge->contains("start") && edge->contains("end") &&
                edge->contains("adjacent_surfaces") && (*edge)["adjacent_surfaces"].is_array() &&
                (*edge)["adjacent_surfaces"].size() == 2 &&
                (*edge)["adjacent_surfaces"][0].is_number_integer() &&
                (*edge)["adjacent_surfaces"][1].is_number_integer()) {
                const int s1_id = (*edge)["adjacent_surfaces"][0].get<int>();
                const int s2_id = (*edge)["adjacent_surfaces"][1].get<int>();
                const V p0 = scale(vec((*edge)["start"]), mm_scale);
                const V p1 = scale(vec((*edge)["end"]), mm_scale);
                const V seg = {p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
                const double seg_len = selector_vector_norm(seg);
                if (s1_id != s2_id && seg_len > 1e-9 &&
                    fabs(dot(scale(seg, 1.0 / seg_len), circle_normal)) >= 1.0 - 1e-4 &&
                    is_matching_cylinder(find_surface(s1_id)) &&
                    is_matching_cylinder(find_surface(s2_id))) {
                    is_seam = true;
                }
            }
            if (is_seam) {
                seam_ids.push_back(cid);
            } else {
                all_non_arcs_are_seams = false;
                break;
            }
        }
        if (all_non_arcs_are_seams && !seam_ids.empty() && arc_ids.size() >= 2) {
            filtered_seam_edge_ids = seam_ids;
            matches = arc_ids;
            std::vector<J> kept;
            for (const auto &cand : matched)
                if (cand.contains("radius_mm"))
                    kept.push_back(cand);
            matched = std::move(kept);
            all_matches_are_arcs = true;
        }
    }
    bool same_circle = !nearest && all_matches_are_arcs && matched_arcs_same_circle &&
                       matched_centers.size() == matches.size();
    // BUG-176: deterministically pick the smallest arc id of one physical circle
    // when either (a) full_circle:true is requested on a circular edge selector, or
    // (b) point_mm lands on the shared seam/extremum between complementary arcs of
    // the same circle.
    const bool full_circle_opt_in = circular && selector.value("full_circle", false);
    const bool seam_point_hit = selector.contains("point_mm");
    const bool resolved_same_circle =
        matches.size() > 1 && same_circle && (full_circle_opt_in || seam_point_hit);
    double total_sweep_deg = 0.0;
    double total_length_mm = 0.0;
    if (circular && (matches.size() == 1 || same_circle)) {
        for (const auto &candidate : matched) {
            total_sweep_deg += candidate.value("sweep_deg", 0.0);
            total_length_mm += candidate.value("length_mm", 0.0);
        }
    }
    const bool circle_is_full =
        circular && (matches.size() == 1 || same_circle) && total_sweep_deg >= 359.0;
    // BUG-232: full_circle:true must reject trimmed/partial arcs whose total
    // angular sweep does not close a 360 deg circle instead of silently
    // returning a partial edge. FEAT-132: circle_policy="largest_arc" is the
    // explicit opt-in that instead takes the longest remaining arc; that is
    // the documented way to round a rim whose circle is interrupted by a
    // neighbouring feature. No policy still means "refuse".
    if (full_circle_opt_in && (matches.size() == 1 || same_circle) && !circle_is_full) {
        const std::string circle_policy = selector.value("circle_policy", std::string("strict"));
        if (circle_policy == "largest_arc") {
            int best_id = -1;
            double best_sweep = -1.0;
            double best_length = 0.0;
            for (const auto &cand : matched) {
                const int cid = cand.value("id", -1);
                const double sweep = cand.value("sweep_deg", 0.0);
                if (cid < 0 || !std::isfinite(sweep))
                    continue;
                if (sweep > best_sweep + 1e-12 ||
                    (std::fabs(sweep - best_sweep) <= 1e-12 && best_id >= 0 && cid < best_id)) {
                    best_id = cid;
                    best_sweep = sweep;
                    best_length = cand.value("length_mm", 0.0);
                }
            }
            if (best_id >= 0) {
                outcome.matched = true;
                outcome.id = best_id;
                outcome.diagnostic = {{"target", "edge"},
                                      {"form", form},
                                      {"coordinate_space", "model"},
                                      {"tolerance_mm", tolerance},
                                      {"candidate_count", candidates},
                                      {"matched_geometry_id", best_id},
                                      {"matched_ids", J(matches)},
                                      {"circle_policy", "largest_arc"},
                                      {"selected_sweep_deg", best_sweep},
                                      {"selected_length_mm", best_length},
                                      {"total_sweep_deg", total_sweep_deg},
                                      {"total_length_mm", total_length_mm},
                                      {"is_full_circle", false},
                                      {"partial_circle", "interrupted"}};
                if (selector.contains("on_face"))
                    outcome.diagnostic["on_face"] = selector.at("on_face");
                return outcome;
            }
        }
        const double expected_circ =
            2.0 * 3.14159265358979323846 * selector["radius_mm"].get<double>();
        J arc_endpoints = J::array();
        std::string endpoints_hint;
        for (const auto &cand : matched) {
            const int cid = cand.at("id").get<int>();
            ProEdge edge_h = nullptr;
            ProVector p0 = {}, p1 = {}, d1 = {}, d2 = {}, dir = {};
            if (ProEdgeInit((ProSolid)board, cid, &edge_h) != PRO_TK_NO_ERROR ||
                ProEdgeXyzdataEval(edge_h, 0.0, p0, d1, d2, dir) != PRO_TK_NO_ERROR ||
                ProEdgeXyzdataEval(edge_h, 1.0, p1, d1, d2, dir) != PRO_TK_NO_ERROR)
                continue;
            const V s_mm = {p0[0] * mm_scale, p0[1] * mm_scale, p0[2] * mm_scale};
            const V e_mm = {p1[0] * mm_scale, p1[1] * mm_scale, p1[2] * mm_scale};
            arc_endpoints.push_back({{"id", cid},
                                     {"sweep_deg", cand.value("sweep_deg", 0.0)},
                                     {"start_mm", J::array({s_mm[0], s_mm[1], s_mm[2]})},
                                     {"end_mm", J::array({e_mm[0], e_mm[1], e_mm[2]})}});
            if (endpoints_hint.size() < 240) {
                char ebuf[160];
                snprintf(ebuf, sizeof(ebuf), "%s#%d [%.3f,%.3f,%.3f]->[%.3f,%.3f,%.3f]",
                         endpoints_hint.empty() ? "" : "; ", cid, s_mm[0], s_mm[1], s_mm[2],
                         e_mm[0], e_mm[1], e_mm[2]);
                endpoints_hint += ebuf;
            }
        }
        outcome.matched = false;
        outcome.diagnostic = {{"target", "edge"},
                              {"form", form},
                              {"coordinate_space", "model"},
                              {"tolerance_mm", tolerance},
                              {"candidate_count", candidates},
                              {"matched_ids", J(matches)},
                              {"matched", matched},
                              {"full_circle", true},
                              {"is_full_circle", false},
                              {"total_sweep_deg", total_sweep_deg},
                              {"total_length_mm", total_length_mm},
                              {"expected_full_circumference_mm", expected_circ},
                              {"partial_arc_endpoints_mm", arc_endpoints}};
        char buf[640];
        snprintf(buf, sizeof(buf),
                 "geometry_selector edge circular with full_circle=true found only partial "
                 "arc(s) (ids %s, total_sweep_deg=%.2f, total_length_mm=%.3f vs full "
                 "circumference %.3f mm%s%s); the circle is trimmed or interrupted by adjacent "
                 "geometry. Omit full_circle (or set full_circle=false) or pass "
                 "{kind:'edge',id:%d} directly if you want the partial arc",
                 selector_id_list(matches).c_str(), total_sweep_deg, total_length_mm, expected_circ,
                 endpoints_hint.empty() ? "" : "; arc endpoints_mm: ", endpoints_hint.c_str(),
                 *std::min_element(matches.begin(), matches.end()));
        outcome.error = buf;
        return outcome;
    }
    int nearest_id = -1;
    double nearest_error = std::numeric_limits<double>::infinity();
    double second_error = nearest_error;
    if (nearest && matches.size() > 1) {
        for (const auto &candidate : matched) {
            const double error = candidate.at("anchor_error_mm").get<double>();
            if (error < nearest_error) {
                second_error = nearest_error;
                nearest_error = error;
                nearest_id = candidate.at("id").get<int>();
            } else {
                second_error = std::min(second_error, error);
            }
        }
    }
    const bool resolved_nearest = nearest_id >= 0 && second_error - nearest_error > 1e-6;
    if (matches.size() == 1 || resolved_same_circle || resolved_nearest) {
        const int chosen =
            resolved_nearest ? nearest_id : *std::min_element(matches.begin(), matches.end());
        outcome.matched = true;
        outcome.id = chosen;
        outcome.diagnostic = {{"target", "edge"},
                              {"form", form},
                              {"matched_geometry_id", chosen},
                              {"candidate_count", candidates},
                              {"tolerance_mm", tolerance}};
        if (selector.contains("on_face"))
            outcome.diagnostic["on_face"] = selector.at("on_face");
        if (circular) {
            for (const auto &candidate : matched) {
                if (candidate.value("id", -1) == chosen) {
                    outcome.diagnostic["length_mm"] = candidate.value("length_mm", 0.0);
                    outcome.diagnostic["sweep_deg"] = candidate.value("sweep_deg", 0.0);
                    outcome.diagnostic["is_closed"] = candidate.value("is_closed", false);
                    break;
                }
            }
            outcome.diagnostic["is_full_circle"] = circle_is_full;
            if (matches.size() > 1 && same_circle) {
                outcome.diagnostic["total_sweep_deg"] = total_sweep_deg;
                outcome.diagnostic["total_length_mm"] = total_length_mm;
            }
        }
        if (resolved_nearest) {
            outcome.diagnostic["matched_ids"] = J(matches);
            outcome.diagnostic["ambiguity_resolution"] = "nearest";
            outcome.diagnostic["distance_mm"] = nearest_error;
            outcome.diagnostic["next_distance_mm"] = second_error;
        }
        if (resolved_same_circle) {
            outcome.diagnostic["matched_ids"] = J(matches);
            outcome.diagnostic["same_circle"] = true;
            if (full_circle_opt_in)
                outcome.diagnostic["full_circle"] = true;
            if (seam_point_hit)
                outcome.diagnostic["seam_point_resolved"] = true;
            if (!filtered_seam_edge_ids.empty())
                outcome.diagnostic["filtered_seam_edge_ids"] = J(filtered_seam_edge_ids);
        }
        return outcome;
    }
    outcome.diagnostic = {{"target", "edge"},
                          {"form", form},
                          {"coordinate_space", "model"},
                          {"tolerance_mm", tolerance},
                          {"candidate_count", candidates},
                          {"matched_ids", J(matches)}};
    outcome.error = selector_edge_error(form, matches, candidates, tolerance, same_circle);
    if (matches.empty() && selector.contains("point_mm")) {
        const V qpt = vec(selector.at("point_mm"));
        struct NearCand {
            int id;
            double dist_mm;
            std::string type;
        };
        std::vector<NearCand> near_list;
        for (const auto &edge : state.value("edges", J::array())) {
            const int eid = edge.value("id", -1);
            if (eid < 0)
                continue;
            double best = std::numeric_limits<double>::infinity();
            if (edge.contains("start") && edge.contains("end")) {
                const V a = scale(vec(edge["start"]), mm_scale);
                const V b = scale(vec(edge["end"]), mm_scale);
                const double da =
                    selector_vector_norm({qpt[0] - a[0], qpt[1] - a[1], qpt[2] - a[2]});
                const double db =
                    selector_vector_norm({qpt[0] - b[0], qpt[1] - b[1], qpt[2] - b[2]});
                best = std::min(best, std::min(da, db));
                const V ab = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
                const double ab2 = dot(ab, ab);
                if (ab2 > 1e-18) {
                    const double t = std::clamp(
                        dot({qpt[0] - a[0], qpt[1] - a[1], qpt[2] - a[2]}, ab) / ab2, 0.0, 1.0);
                    const V proj = {a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2]};
                    best = std::min(best, selector_vector_norm({qpt[0] - proj[0], qpt[1] - proj[1],
                                                                qpt[2] - proj[2]}));
                }
            }
            if (edge.contains("center") && edge.contains("radius") && edge.contains("normal")) {
                const V c = scale(vec(edge["center"]), mm_scale);
                const double r = edge["radius"].get<double>() * mm_scale;
                const V n = normalized(vec(edge["normal"]));
                const V d = {qpt[0] - c[0], qpt[1] - c[1], qpt[2] - c[2]};
                const double axial = dot(d, n);
                const V rad = {d[0] - axial * n[0], d[1] - axial * n[1], d[2] - axial * n[2]};
                const double r_dist = fabs(selector_vector_norm(rad) - r);
                best = std::min(best, std::sqrt(axial * axial + r_dist * r_dist));
            }
            if (std::isfinite(best))
                near_list.push_back({eid, best, edge.value("type_name", std::string("edge"))});
        }
        std::sort(near_list.begin(), near_list.end(),
                  [](const NearCand &x, const NearCand &y) { return x.dist_mm < y.dist_mm; });
        if (!near_list.empty()) {
            const size_t keep = std::min<size_t>(near_list.size(), 3);
            J top = J::array();
            std::string hint = "; nearest edge(s): ";
            for (size_t k = 0; k < keep; ++k) {
                top.push_back({{"id", near_list[k].id},
                               {"distance_mm", near_list[k].dist_mm},
                               {"type", near_list[k].type}});
                char hbuf[96];
                snprintf(hbuf, sizeof(hbuf), "%s#%d (%.3f mm, %s)", k == 0 ? "" : ", ",
                         near_list[k].id, near_list[k].dist_mm, near_list[k].type.c_str());
                hint += hbuf;
            }
            outcome.diagnostic["nearest_distance_mm"] = near_list[0].dist_mm;
            outcome.diagnostic["nearest_candidates"] = top;
            outcome.error += hint + "; widen tolerance_mm or pass {kind:'edge',id:" +
                             std::to_string(near_list[0].id) + "}";
        }
    } else if (matches.empty() && selector.contains("endpoints_mm") &&
               selector["endpoints_mm"].is_array() && selector["endpoints_mm"].size() == 2) {
        const V p0 = vec(selector["endpoints_mm"][0]);
        const V p1 = vec(selector["endpoints_mm"][1]);
        struct EndCand {
            int id;
            double dist_mm;
            double length_mm;
            std::string type;
            V a;
            V b;
        };
        std::vector<EndCand> near_list;
        for (const auto &edge : state.value("edges", J::array())) {
            const int eid = edge.value("id", -1);
            if (eid < 0 || !edge.contains("start") || !edge.contains("end"))
                continue;
            const V a = scale(vec(edge["start"]), mm_scale);
            const V b = scale(vec(edge["end"]), mm_scale);
            const double d_fwd = selector_vector_norm({a[0] - p0[0], a[1] - p0[1], a[2] - p0[2]}) +
                                 selector_vector_norm({b[0] - p1[0], b[1] - p1[1], b[2] - p1[2]});
            const double d_rev = selector_vector_norm({a[0] - p1[0], a[1] - p1[1], a[2] - p1[2]}) +
                                 selector_vector_norm({b[0] - p0[0], b[1] - p0[1], b[2] - p0[2]});
            const double dist = std::min(d_fwd, d_rev);
            const double len = edge.contains("length_mm") && edge["length_mm"].is_number()
                                   ? edge["length_mm"].get<double>()
                                   : selector_vector_norm({b[0] - a[0], b[1] - a[1], b[2] - a[2]});
            if (std::isfinite(dist))
                near_list.push_back(
                    {eid, dist, len, edge.value("type_name", std::string("edge")), a, b});
        }
        std::sort(near_list.begin(), near_list.end(),
                  [](const EndCand &x, const EndCand &y) { return x.dist_mm < y.dist_mm; });
        if (!near_list.empty()) {
            const size_t keep = std::min<size_t>(near_list.size(), 3);
            J top = J::array();
            std::string hint = "; nearest edge(s): ";
            for (size_t k = 0; k < keep; ++k) {
                const auto &c = near_list[k];
                top.push_back(
                    {{"edge_id", c.id},
                     {"id", c.id},
                     {"endpoints_mm", {{c.a[0], c.a[1], c.a[2]}, {c.b[0], c.b[1], c.b[2]}}},
                     {"length_mm", c.length_mm},
                     {"curve_type", c.type},
                     {"endpoint_distance_mm", c.dist_mm}});
                char hbuf[160];
                snprintf(hbuf, sizeof(hbuf),
                         "%s#%d (dist=%.3f mm, len=%.3f mm, %s, [%.2f,%.2f,%.2f]-[%.2f,%.2f,%.2f])",
                         k == 0 ? "" : ", ", c.id, c.dist_mm, c.length_mm, c.type.c_str(), c.a[0],
                         c.a[1], c.a[2], c.b[0], c.b[1], c.b[2]);
                hint += hbuf;
            }
            outcome.diagnostic["nearest_distance_mm"] = near_list[0].dist_mm;
            outcome.diagnostic["nearest_candidates"] = top;
            outcome.error += hint;
        }
    }
    if (matches.size() > 1 && !same_circle) {
        std::string adj_hint;
        int first_surface_id = -1;
        for (int match_id : matches) {
            for (const auto &edge : state.value("edges", J::array())) {
                if (edge.value("id", -1) != match_id)
                    continue;
                if (edge.contains("adjacent_surfaces") && edge["adjacent_surfaces"].is_array()) {
                    if (!adj_hint.empty())
                        adj_hint += "; ";
                    adj_hint += "edge " + std::to_string(match_id) +
                                " adjacent_surfaces=" + edge["adjacent_surfaces"].dump();
                    if (first_surface_id < 0 && !edge["adjacent_surfaces"].empty() &&
                        edge["adjacent_surfaces"][0].is_number_integer())
                        first_surface_id = edge["adjacent_surfaces"][0].get<int>();
                }
                break;
            }
        }
        if (!adj_hint.empty()) {
            outcome.error += "; " + adj_hint;
            if (first_surface_id >= 0)
                outcome.error += "; disambiguate with on_face:{kind:'surface',id:" +
                                 std::to_string(first_surface_id) + "} or ambiguity:'nearest'";
        }
        if (matched_arcs_same_circle) {
            outcome.error += "; for a full circular hole/boss edge, use "
                             "{kind:'geometry_selector',target:'edge',center_mm:[x,y,z],"
                             "radius_mm:R,axis:[ax,ay,az],tolerance_mm:...,full_circle:true}";
        }
    }
    if (selector.contains("on_face")) {
        outcome.diagnostic["on_face"] = selector.at("on_face");
        outcome.error += "; restricted to edges adjacent to current surface " +
                         std::to_string(selector.at("on_face").at("id").get<int>());
    }
    if (nearest && matches.size() > 1) {
        outcome.diagnostic["ambiguity_resolution"] = "tied";
        outcome.diagnostic["distance_mm"] = nearest_error;
        outcome.diagnostic["next_distance_mm"] = second_error;
        outcome.error +=
            "; closest edges tie within 1e-6 mm - constrain on_face or use a current edge id";
    }
    if (matches.empty()) {
        outcome.diagnostic["nearest_edges"] =
            selector_nearest_edges(selector, state, mm_scale, form);
        outcome.error +=
            "; nearest eligible edges are listed in geometry_selector_diagnostic.nearest_edges "
            "(diagnostic only, never selected automatically)";
    }
    return outcome;
}

static GeometrySelectorOutcome match_geometry_surface_selector(const J &selector, const J &state,
                                                               double mm_scale, double tolerance) {
    GeometrySelectorOutcome outcome;
    outcome.target = "surface";
    const double axis_tolerance = selector.value("axis_tolerance_deg", 0.5);
    const double cosine_limit = std::cos(axis_tolerance * 3.14159265358979323846 / 180.0);
    std::vector<int> matches;
    std::vector<int> match_types;
    // BUG-132: candidates that matched the measured direction (or a points_mm
    // anchor) but cannot be the requested type. They are reported separately so
    // "wrong type" is not confused with "nothing matched".
    std::vector<int> rejected;
    std::vector<int> rejected_types;
    int eligible = 0;
    for (const auto &surface : state.value("surfaces", J::array())) {
        int type = surface.value("type", -1);
        const bool plane = type == PRO_SRF_PLANE;
        const bool cylinder = type == PRO_SRF_CYL;
        if (plane || cylinder)
            eligible++;
        V axis = {0, 0, 0};
        bool has_axis = false;
        if (plane && surface.contains("normal")) {
            axis = normalized(vec(surface["normal"]));
            has_axis = true;
        }
        if (cylinder && surface.contains("axis")) {
            axis = normalized(vec(surface["axis"]));
            has_axis = true;
        }
        // Normal/axis direction is compared sign-insensitively: the same planar
        // face reports opposite normals depending on which body is queried.
        if (selector.contains("axis")) {
            if (!has_axis)
                continue;
            V requested = normalized(vec(selector["axis"]));
            if (fabs(dot(axis, requested)) < cosine_limit)
                continue;
        }
        if (!plane && !cylinder) {
            // Only planar and cylindrical faces can be named. A points_mm anchor
            // inside this face's box is still evidence that the selector aimed at
            // it, so report the real type instead of "nothing matched".
            if (!selector.contains("points_mm"))
                continue;
            bool near_anchor = false;
            if (surface.contains("bbox") && surface["bbox"].is_array() &&
                surface["bbox"].size() == 2) {
                V low = scale(vec(surface["bbox"][0]), mm_scale);
                V high = scale(vec(surface["bbox"][1]), mm_scale);
                for (const auto &item : selector["points_mm"]) {
                    V point = vec(item);
                    bool inside_box = true;
                    for (int axis_index = 0; axis_index < 3; axis_index++)
                        if (point[axis_index] < low[axis_index] - tolerance ||
                            point[axis_index] > high[axis_index] + tolerance) {
                            inside_box = false;
                            break;
                        }
                    if (inside_box) {
                        near_anchor = true;
                        break;
                    }
                }
            }
            if (near_anchor) {
                rejected.push_back(surface["id"].get<int>());
                rejected_types.push_back(type);
            }
            continue;
        }
        if ((selector.contains("radius_mm") || selector.contains("center_mm")) && !cylinder) {
            // radius_mm/center_mm are cylinder filters. A plane that already
            // passed the direction filter is the classic wrong-type candidate.
            rejected.push_back(surface["id"].get<int>());
            rejected_types.push_back(type);
            continue;
        }
        if (selector.contains("radius_mm")) {
            if (!surface.contains("radius"))
                continue;
            if (fabs(surface["radius"].get<double>() * mm_scale -
                     selector["radius_mm"].get<double>()) > tolerance)
                continue;
        }
        V origin =
            surface.contains("origin") ? scale(vec(surface["origin"]), mm_scale) : V{0, 0, 0};
        if (selector.contains("center_mm")) {
            // The cylinder's parameter origin is not unique along its axis, so
            // only the perpendicular distance to the axis line is meaningful.
            if (!has_axis)
                continue;
            if (selector_axis_distance(vec(selector["center_mm"]), origin, axis) > tolerance)
                continue;
        }
        if (selector.contains("points_mm")) {
            bool all_on_surface = true;
            for (const auto &item : selector["points_mm"]) {
                V point = vec(item);
                double offset = 0;
                if (plane) {
                    offset = fabs(dot(
                        V{point[0] - origin[0], point[1] - origin[1], point[2] - origin[2]}, axis));
                } else if (has_axis && surface.contains("radius")) {
                    offset = fabs(selector_axis_distance(point, origin, axis) -
                                  surface["radius"].get<double>() * mm_scale);
                } else {
                    all_on_surface = false;
                    break;
                }
                if (offset > tolerance) {
                    all_on_surface = false;
                    break;
                }
                // A coaxial cylinder is often reported as several pieces (and a
                // large plane can also be split); the infinite-surface offset is
                // identical for all of them. Require the point to be inside the
                // reported piece's own bounding box so one anchor names one piece.
                if (surface.contains("bbox") && surface["bbox"].is_array() &&
                    surface["bbox"].size() == 2) {
                    V low = scale(vec(surface["bbox"][0]), mm_scale);
                    V high = scale(vec(surface["bbox"][1]), mm_scale);
                    for (int axis = 0; axis < 3; axis++)
                        if (point[axis] < low[axis] - tolerance ||
                            point[axis] > high[axis] + tolerance) {
                            all_on_surface = false;
                            break;
                        }
                }
                if (!all_on_surface)
                    break;
            }
            if (!all_on_surface)
                continue;
        }
        matches.push_back(surface["id"].get<int>());
        match_types.push_back(type);
    }
    const bool coaxial_any = selector.value("coaxial", std::string()) == "any";
    if (matches.size() > 1 && coaxial_any) {
        // BUG-132: a full cylinder is often reported as two coaxial half faces.
        // insert/concentric only needs the axis, so every matched cylinder piece
        // is geometrically equivalent. This stays opt-in (the default still needs
        // one exact face) and the smallest id keeps the choice deterministic and
        // visible in the diagnostic.
        bool all_cylinders = true;
        for (int type : match_types)
            all_cylinders = all_cylinders && type == PRO_SRF_CYL;
        if (all_cylinders) {
            int chosen = matches[0];
            for (int id : matches)
                chosen = std::min(chosen, id);
            outcome.matched = true;
            outcome.id = chosen;
            outcome.diagnostic = {{"target", "surface"},
                                  {"matched_geometry_id", chosen},
                                  {"candidate_count", eligible},
                                  {"tolerance_mm", tolerance},
                                  {"coaxial_any", true},
                                  {"matched_ids", J(matches)},
                                  {"matched_types", J(match_types)}};
            return outcome;
        }
    }
    if (matches.size() == 1) {
        outcome.matched = true;
        outcome.id = matches[0];
        outcome.diagnostic = {{"target", "surface"},
                              {"matched_geometry_id", matches[0]},
                              {"candidate_count", eligible},
                              {"tolerance_mm", tolerance}};
        return outcome;
    }
    outcome.diagnostic = {{"target", "surface"},
                          {"coordinate_space", "model"},
                          {"tolerance_mm", tolerance},
                          {"candidate_count", eligible},
                          {"matched_ids", J(matches)},
                          {"matched_types", J(match_types)},
                          {"type_rejected_ids", J(rejected)},
                          {"type_rejected_types", J(rejected_types)}};
    if (matches.empty())
        outcome.diagnostic["nearest_surfaces"] =
            selector_nearest_surfaces(selector, state, mm_scale);
    if (!matches.empty()) {
        outcome.error =
            "geometry_selector surface filters matched " + std::to_string(matches.size()) +
            " faces (ids " + selector_surface_list(matches, match_types) +
            "); a full cylinder is often reported as several coaxial pieces, so "
            "center_mm/radius_mm/axis alone cannot name one. Add points_mm that lies inside "
            "exactly one piece's bbox, use {kind:'surface',id:N}, or (insert/concentric only) "
            "set coaxial:'any'. radius_mm filters a cylinder's radius; it is not a surface-type "
            "filter.";
        return outcome;
    }
    if (!rejected.empty()) {
        outcome.error =
            "geometry_selector surface filters matched no usable face, but " +
            std::to_string(rejected.size()) +
            " candidate(s) had the requested direction or anchor and the wrong type (ids " +
            selector_surface_list(rejected, rejected_types) +
            "); radius_mm/center_mm require a cylinder and radius_mm is not a type filter. A "
            "points_mm anchor that lies on a cylinder's planar end face resolves to that plane; "
            "move it onto the cylindrical wall, pass {kind:'surface',id:N}, or (insert/concentric "
            "only) set coaxial:'any'. The closest nameable faces are listed in "
            "geometry_selector_diagnostic.nearest_surfaces (diagnostic only, never selected "
            "automatically).";
        return outcome;
    }
    outcome.error =
        "geometry_selector surface filters matched none of the " + std::to_string(eligible) +
        " planar/cylindrical model faces (tolerance_mm=" + std::to_string(tolerance) +
        ", axis_tolerance_deg=" + std::to_string(axis_tolerance) +
        "); re-read creo_inspect_model surfaces[] and pass current normal/origin/radius, or use "
        "{kind:'surface',id:N}. radius_mm filters a cylinder's radius; it is not a surface-type "
        "filter. The closest nameable faces are listed in "
        "geometry_selector_diagnostic.nearest_surfaces (diagnostic only, never selected "
        "automatically).";
    if (outcome.diagnostic.contains("nearest_surfaces") &&
        outcome.diagnostic["nearest_surfaces"].is_array() &&
        !outcome.diagnostic["nearest_surfaces"].empty()) {
        const J &top = outcome.diagnostic["nearest_surfaces"][0];
        outcome.error +=
            " Closest candidate: {kind:'surface',id:" + std::to_string(top["id"].get<int>()) +
            "} (" + top.value("type", "surface") +
            ", error_mm=" + std::to_string(top.value("error_mm", 0.0)) + ").";
    }
    return outcome;
}

// DEV-089 T1 assembly occurrences: a selector written in root-assembly
// coordinates is mapped into the component's own model frame with the inverse of
// the occurrence placement. ProMatrix rows are the local axes expressed in the
// parent frame and row 3 is the origin, so:
//   p_local = (p_assembly - origin) . row[axis]     for each axis row
// A direction only rotates. Nothing here assumes an identity placement.
static J occurrence_point_to_model(const J &item, const ProMatrix &position) {
    const double offset[3] = {item.at(0).get<double>() - position[3][0],
                              item.at(1).get<double>() - position[3][1],
                              item.at(2).get<double>() - position[3][2]};
    J result = J::array();
    for (int row = 0; row < 3; row++)
        result.push_back(offset[0] * position[row][0] + offset[1] * position[row][1] +
                         offset[2] * position[row][2]);
    return result;
}

static J occurrence_vector_to_model(const J &item, const ProMatrix &position) {
    const double vector[3] = {item.at(0).get<double>(), item.at(1).get<double>(),
                              item.at(2).get<double>()};
    double local[3] = {0, 0, 0};
    for (int row = 0; row < 3; row++)
        local[row] = vector[0] * position[row][0] + vector[1] * position[row][1] +
                     vector[2] * position[row][2];
    const double length =
        std::sqrt(local[0] * local[0] + local[1] * local[1] + local[2] * local[2]);
    if (length <= 1e-12)
        throw std::runtime_error(
            "geometry_selector axis became degenerate while mapping assembly coordinates into "
            "the component frame; check the occurrence placement");
    J result = J::array();
    for (double value : local)
        result.push_back(value / length);
    return result;
}

J selector_to_component_model(const J &selector, const ProMatrix &position) {
    J mapped = selector;
    for (const char *key : {"endpoints_mm", "points_mm"}) {
        if (!selector.contains(key))
            continue;
        J points = J::array();
        for (const auto &item : selector[key])
            points.push_back(occurrence_point_to_model(item, position));
        mapped[key] = points;
    }
    for (const char *key : {"point_mm", "center_mm"})
        if (selector.contains(key))
            mapped[key] = occurrence_point_to_model(selector[key], position);
    if (selector.contains("axis"))
        mapped["axis"] = occurrence_vector_to_model(selector["axis"], position);
    mapped["coordinate_space"] = "model";
    return mapped;
}

J model_point_to_assembly(const J &item, const ProMatrix &position) {
    const double local[3] = {item.at(0).get<double>(), item.at(1).get<double>(),
                             item.at(2).get<double>()};
    J result = J::array();
    for (int col = 0; col < 3; col++)
        result.push_back(position[3][col] + local[0] * position[0][col] +
                         local[1] * position[1][col] + local[2] * position[2][col]);
    return result;
}

J model_vector_to_assembly(const J &item, const ProMatrix &position) {
    const double local[3] = {item.at(0).get<double>(), item.at(1).get<double>(),
                             item.at(2).get<double>()};
    double world[3] = {0, 0, 0};
    for (int col = 0; col < 3; col++)
        world[col] =
            local[0] * position[0][col] + local[1] * position[1][col] + local[2] * position[2][col];
    const double length =
        std::sqrt(world[0] * world[0] + world[1] * world[1] + world[2] * world[2]);
    if (length <= 1e-12)
        return J::array({world[0], world[1], world[2]});
    return J::array({world[0] / length, world[1] / length, world[2] / length});
}

GeometrySelectorOutcome match_geometry_selector(const J &selector, const J &state,
                                                double mm_scale) {
    const std::string target = selector.at("target").get<std::string>();
    const double tolerance = selector.at("tolerance_mm").get<double>();
    if (target == "edge")
        return match_geometry_edge_selector(selector, state, mm_scale, tolerance);
    if (target == "surface")
        return match_geometry_surface_selector(selector, state, mm_scale, tolerance);
    GeometrySelectorOutcome outcome;
    outcome.error = "geometry_selector target must be 'edge' or 'surface', not '" + target + "'";
    return outcome;
}

// FEAT-125 (MCP-4): expand a batch geometric edge_filter into matching edge IDs.
std::vector<int> expand_edge_filter_ids(const J &filter, const J &state, double mm_scale,
                                        J &diag_out) {
    const double tol_mm = filter.value("tolerance_mm", 0.05);
    const std::string curve_type = filter.value("curve_type", "any");
    // FEAT-141: deduplicate split arcs lying on the same circle (keeping the
    // smallest edge ID per circle). Defaults to true when curve_type=='circle',
    // and can be explicitly enabled for 'arc'/'any' or disabled with false.
    const bool merge_same_circle =
        (filter.contains("merge_same_circle") && filter.at("merge_same_circle").is_boolean())
            ? filter.at("merge_same_circle").get<bool>()
            : (curve_type == "circle");
    std::vector<double> wanted_radii;
    for (const char *rkey : {"circle_radius_mm", "radius_mm"}) {
        if (!filter.contains(rkey) || filter.at(rkey).is_null())
            continue;
        if (filter.at(rkey).is_array()) {
            for (const auto &v : filter.at(rkey))
                if (v.is_number())
                    wanted_radii.push_back(v.get<double>());
        } else if (filter.at(rkey).is_number()) {
            wanted_radii.push_back(filter.at(rkey).get<double>());
        }
    }
    const bool has_radii = !wanted_radii.empty();
    const bool has_rad_range =
        filter.contains("radius_range_mm") && filter.at("radius_range_mm").is_array();
    const bool has_len_range =
        filter.contains("length_range_mm") && filter.at("length_range_mm").is_array();
    const bool has_x = filter.contains("x_range_mm") && filter.at("x_range_mm").is_array();
    const bool has_y = filter.contains("y_range_mm") && filter.at("y_range_mm").is_array();
    const bool has_z = filter.contains("z_range_mm") && filter.at("z_range_mm").is_array();
    const bool has_adj =
        filter.contains("adjacent_surface_ids") && filter.at("adjacent_surface_ids").is_array();

    // BUG-263: expected_count_mode decides how expected_count compares to the matched
    // set — exact (default, refuse a mismatch), at_least (refuse only when fewer), or
    // closest (rank by distance to near_point_mm and keep the expected_count nearest).
    const std::string count_mode = filter.value("expected_count_mode", std::string("exact"));
    if (count_mode != "exact" && count_mode != "at_least" && count_mode != "closest") {
        throw std::runtime_error(
            "edge_filter expected_count_mode must be 'exact', 'at_least', or 'closest' (got '" +
            count_mode + "')");
    }
    const bool has_near = filter.contains("near_point_mm") &&
                          filter.at("near_point_mm").is_array() &&
                          filter.at("near_point_mm").size() == 3;
    if (count_mode == "closest" && !has_near) {
        throw std::runtime_error(
            "edge_filter expected_count_mode='closest' requires near_point_mm:[x,y,z] to rank "
            "matched edges by distance");
    }
    if (has_near && count_mode != "closest") {
        throw std::runtime_error(
            "edge_filter near_point_mm is only meaningful with expected_count_mode='closest'");
    }
    if (count_mode == "closest" &&
        (!filter.contains("expected_count") || filter.at("expected_count").is_null())) {
        throw std::runtime_error(
            "edge_filter expected_count_mode='closest' requires expected_count (how many "
            "nearest edges to keep)");
    }
    V near_point{};
    if (has_near)
        near_point = vec(filter.at("near_point_mm"));

    // BUG-263: per-match summaries (id/curve_type/length_mm/endpoints_mm/distance_mm)
    // surfaced in the receipt and in count-mismatch refusals so callers can rewrite a
    // rejected filter as explicit edge id references without another inspection round.
    struct MatchRow {
        int id;
        std::string curve_type;
        double length_mm;
        double distance_mm;
        J endpoints_mm;
    };
    std::vector<MatchRow> rows;

    auto point_to_segment_mm = [&](const V &p0, const V &p1) {
        V d = {p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
        const double dd = dot(d, d);
        double t = 0.0;
        if (dd > 1e-12) {
            V w = {near_point[0] - p0[0], near_point[1] - p0[1], near_point[2] - p0[2]};
            t = dot(w, d) / dd;
            t = std::max(0.0, std::min(1.0, t));
        }
        V proj = {p0[0] + t * d[0], p0[1] + t * d[1], p0[2] + t * d[2]};
        V diff = {near_point[0] - proj[0], near_point[1] - proj[1], near_point[2] - proj[2]};
        return selector_vector_norm(diff);
    };

    std::vector<int> matches;
    int scanned = 0;

    auto point_in_ranges = [&](const V &p, double t) -> bool {
        if (has_x && (p[0] < filter["x_range_mm"][0].get<double>() - t ||
                      p[0] > filter["x_range_mm"][1].get<double>() + t))
            return false;
        if (has_y && (p[1] < filter["y_range_mm"][0].get<double>() - t ||
                      p[1] > filter["y_range_mm"][1].get<double>() + t))
            return false;
        if (has_z && (p[2] < filter["z_range_mm"][0].get<double>() - t ||
                      p[2] > filter["z_range_mm"][1].get<double>() + t))
            return false;
        return true;
    };

    std::set<int> allowed_feature_edges;
    const bool has_feature_filter = filter.contains("feature") && !filter.at("feature").is_null();
    if (has_feature_filter) {
        ProFeature feat = feature(filter.at("feature"));
        J feat_edges = J::array();
        ProFeatureGeomitemVisit(&feat, PRO_EDGE, collect_geom_ids, nullptr, &feat_edges);
        for (const auto &item : feat_edges) {
            if (item.contains("id") && item["id"].is_number_integer())
                allowed_feature_edges.insert(item["id"].get<int>());
        }
    }

    const J empty_edges = J::array();
    const J &edges =
        (state.contains("edges") && state.at("edges").is_array()) ? state.at("edges") : empty_edges;

    for (const auto &edge : edges) {
        scanned++;
        if (has_feature_filter) {
            if (!edge.contains("id") || !edge.at("id").is_number_integer() ||
                allowed_feature_edges.find(edge.at("id").get<int>()) == allowed_feature_edges.end())
                continue;
        }
        if (filter.contains("on_face") && !selector_edge_on_face(filter, edge))
            continue;
        if (has_adj) {
            bool adj_ok = false;
            if (edge.contains("adjacent_surfaces") && edge.at("adjacent_surfaces").is_array()) {
                for (const auto &want : filter.at("adjacent_surface_ids")) {
                    const int wid = want.get<int>();
                    for (const auto &got : edge.at("adjacent_surfaces")) {
                        if (got.is_number_integer() && got.get<int>() == wid) {
                            adj_ok = true;
                            break;
                        }
                    }
                    if (adj_ok)
                        break;
                }
            }
            if (!adj_ok)
                continue;
        }
        const bool is_arc = edge.contains("arc") && edge.at("arc").is_object();
        const bool has_start_end = edge.contains("start") && edge.contains("end") &&
                                   edge.at("start").is_array() && edge.at("end").is_array();
        const bool is_line = !is_arc && has_start_end;
        if (curve_type == "arc" || curve_type == "circle") {
            if (!is_arc)
                continue;
        } else if (curve_type == "line") {
            if (!is_line)
                continue;
        }
        if (has_radii || has_rad_range) {
            if (!is_arc)
                continue;
            const double r = edge.at("arc").at("radius").get<double>() * mm_scale;
            if (has_radii) {
                bool r_ok = false;
                for (double want_r : wanted_radii) {
                    if (std::fabs(r - want_r) <= tol_mm) {
                        r_ok = true;
                        break;
                    }
                }
                if (!r_ok)
                    continue;
            }
            if (has_rad_range) {
                const double rmin = filter["radius_range_mm"][0].get<double>() - tol_mm;
                const double rmax = filter["radius_range_mm"][1].get<double>() + tol_mm;
                if (r < rmin || r > rmax)
                    continue;
            }
        }
        if (has_len_range) {
            const double len = selector_edge_length(edge, mm_scale);
            const double lmin = filter["length_range_mm"][0].get<double>() - tol_mm;
            const double lmax = filter["length_range_mm"][1].get<double>() + tol_mm;
            if (len < 0.0 || len < lmin || len > lmax)
                continue;
        }
        if (has_x || has_y || has_z) {
            bool box_ok = false;
            if (has_start_end) {
                const V p0 = scale(vec(edge["start"]), mm_scale);
                const V p1 = scale(vec(edge["end"]), mm_scale);
                box_ok = point_in_ranges(p0, tol_mm) && point_in_ranges(p1, tol_mm);
            } else if (is_arc) {
                const V c = scale(vec(edge["arc"]["origin"]), mm_scale);
                box_ok = point_in_ranges(c, tol_mm);
            }
            if (!box_ok)
                continue;
        }
        const int eid = edge.value("id", -1);
        if (eid >= 0) {
            matches.push_back(eid);
            MatchRow row;
            row.id = eid;
            row.curve_type = is_arc ? "arc" : (is_line ? "line" : "other");
            row.length_mm = selector_edge_length(edge, mm_scale);
            row.distance_mm = std::numeric_limits<double>::infinity();
            J endpoints = J::array();
            if (is_line && has_start_end) {
                const V p0 = scale(vec(edge["start"]), mm_scale);
                const V p1 = scale(vec(edge["end"]), mm_scale);
                endpoints.push_back(J::array({p0[0], p0[1], p0[2]}));
                endpoints.push_back(J::array({p1[0], p1[1], p1[2]}));
            } else if (is_arc) {
                const J &arc = edge.at("arc");
                const V c = scale(vec(arc.at("origin")), mm_scale);
                const V x = normalized(vec(arc.at("v1")));
                const V y = normalized(vec(arc.at("v2")));
                const double r = arc.at("radius").get<double>() * mm_scale;
                const double a0 = arc.at("start_angle").get<double>();
                const double a1 = arc.at("end_angle").get<double>();
                auto arc_pt = [&](double a) {
                    return J::array({c[0] + r * (x[0] * std::cos(a) + y[0] * std::sin(a)),
                                     c[1] + r * (x[1] * std::cos(a) + y[1] * std::sin(a)),
                                     c[2] + r * (x[2] * std::cos(a) + y[2] * std::sin(a))});
                };
                endpoints.push_back(arc_pt(a0));
                endpoints.push_back(arc_pt(a1));
            }
            row.endpoints_mm = endpoints;
            if (has_near) {
                if (is_line && has_start_end) {
                    const V p0 = scale(vec(edge["start"]), mm_scale);
                    const V p1 = scale(vec(edge["end"]), mm_scale);
                    row.distance_mm = point_to_segment_mm(p0, p1);
                } else if (is_arc) {
                    row.distance_mm = selector_arc_distance(edge.at("arc"), near_point, mm_scale);
                }
            }
            rows.push_back(std::move(row));
        }
    }

    // FEAT-141: Deduplicate complementary split arcs of the same circle when
    // merge_same_circle is active (default when curve_type=='circle', or explicit
    // merge_same_circle=true for any curve_type), deterministically keeping the
    // smallest edge ID per circle.
    std::vector<int> dropped_same_circle_ids;
    if (merge_same_circle && matches.size() > 1) {
        std::vector<int> sorted_matches = matches;
        std::sort(sorted_matches.begin(), sorted_matches.end());
        std::vector<int> deduped;
        std::vector<V> seen_centers;
        std::vector<double> seen_radii;
        for (int eid : sorted_matches) {
            const J *found = nullptr;
            for (const auto &edge : edges) {
                if (edge.value("id", -1) == eid) {
                    found = &edge;
                    break;
                }
            }
            if (!found || !found->contains("arc")) {
                deduped.push_back(eid);
                continue;
            }
            const V c = scale(vec((*found)["arc"]["origin"]), mm_scale);
            const double r = (*found)["arc"]["radius"].get<double>() * mm_scale;
            bool dup = false;
            for (size_t i = 0; i < seen_centers.size(); ++i) {
                if (std::fabs(r - seen_radii[i]) <= tol_mm &&
                    selector_component_error(c, seen_centers[i]) <= tol_mm) {
                    dup = true;
                    break;
                }
            }
            if (!dup) {
                seen_centers.push_back(c);
                seen_radii.push_back(r);
                deduped.push_back(eid);
            } else {
                dropped_same_circle_ids.push_back(eid);
            }
        }
        matches = std::move(deduped);
        // Keep the BUG-263 summaries aligned with the deduplicated id list.
        std::vector<MatchRow> kept;
        kept.reserve(rows.size());
        for (int eid : matches) {
            for (MatchRow &row : rows) {
                if (eid == row.id) {
                    kept.push_back(std::move(row));
                    break;
                }
            }
        }
        rows = std::move(kept);
    }

    auto summaries_json = [&](size_t cap) {
        J arr = J::array();
        for (size_t i = 0; i < rows.size() && i < cap; ++i) {
            J record = {{"id", rows[i].id}, {"curve_type", rows[i].curve_type}};
            if (rows[i].length_mm >= 0.0)
                record["length_mm"] = rows[i].length_mm;
            if (rows[i].endpoints_mm.size() == 2)
                record["endpoints_mm"] = rows[i].endpoints_mm;
            if (has_near && std::isfinite(rows[i].distance_mm))
                record["distance_mm"] = rows[i].distance_mm;
            arr.push_back(std::move(record));
        }
        return arr;
    };

    auto disambiguation_hint = [&]() -> std::string {
        if (rows.empty())
            return "";
        double min_len = 1e30, max_len = -1.0;
        double min_xyz[3] = {1e30, 1e30, 1e30};
        double max_xyz[3] = {-1e30, -1e30, -1e30};
        bool have_xyz = false;
        std::map<std::string, int> type_counts;
        for (const auto &r : rows) {
            type_counts[r.curve_type]++;
            if (r.length_mm >= 0.0) {
                min_len = std::min(min_len, r.length_mm);
                max_len = std::max(max_len, r.length_mm);
            }
            if (r.endpoints_mm.is_array()) {
                for (const auto &pt : r.endpoints_mm) {
                    if (pt.is_array() && pt.size() == 3) {
                        have_xyz = true;
                        for (int a = 0; a < 3; ++a) {
                            double v = pt[a].get<double>();
                            min_xyz[a] = std::min(min_xyz[a], v);
                            max_xyz[a] = std::max(max_xyz[a], v);
                        }
                    }
                }
            }
        }
        std::string hint = "; narrow with";
        bool added = false;
        if (type_counts.size() > 1) {
            hint += " curve_type (";
            bool first_t = true;
            for (const auto &kv : type_counts) {
                if (!first_t)
                    hint += ", ";
                hint += kv.first + ":" + std::to_string(kv.second);
                first_t = false;
            }
            hint += ")";
            added = true;
        }
        if (max_len > min_len + 1e-3) {
            char buf[128];
            std::snprintf(buf, sizeof(buf), "%s length_range_mm (span %.3f..%.3f mm)",
                          added ? "," : "", min_len, max_len);
            hint += buf;
            added = true;
        }
        if (have_xyz) {
            char buf[192];
            std::snprintf(buf, sizeof(buf),
                          "%s x/y/z_range_mm (X[%.2f,%.2f] Y[%.2f,%.2f] Z[%.2f,%.2f])",
                          added ? "," : "", min_xyz[0], max_xyz[0], min_xyz[1], max_xyz[1],
                          min_xyz[2], max_xyz[2]);
            hint += buf;
            added = true;
        }
        return added ? hint : "";
    };

    diag_out = {{"kind", "edge_filter"},
                {"scanned_edges", scanned},
                {"matched_count", (int)matches.size()},
                {"matched_edge_ids", J(matches)},
                {"expected_count_mode", count_mode},
                {"merge_same_circle", merge_same_circle}};
    if (!dropped_same_circle_ids.empty())
        diag_out["dropped_same_circle_ids"] = J(dropped_same_circle_ids);
    if (!rows.empty())
        diag_out["matched_edge_summaries"] = summaries_json(200);
    if (matches.empty()) {
        throw std::runtime_error(
            "edge_filter matched 0 of " + std::to_string(scanned) +
            " edges; inspect edges[] with creo_inspect_model and widen tolerance_mm or ranges");
    }
    if (filter.contains("expected_count") && !filter.at("expected_count").is_null()) {
        const int expected = filter.at("expected_count").get<int>();
        if (count_mode == "closest") {
            if ((int)matches.size() < expected) {
                throw std::runtime_error(
                    "edge_filter matched " + std::to_string(matches.size()) + " edges (ids " +
                    selector_id_list(matches) +
                    "), but expected_count=" + std::to_string(expected) +
                    " (mode=closest) needs at least that many candidates; matched edges: " +
                    summaries_json(6).dump() +
                    "; widen the filter or tolerance_mm before using mode=closest");
            }
            std::stable_sort(rows.begin(), rows.end(), [](const MatchRow &a, const MatchRow &b) {
                if (a.distance_mm != b.distance_mm)
                    return a.distance_mm < b.distance_mm;
                return a.id < b.id;
            });
            rows.resize((size_t)expected);
            matches.clear();
            for (const MatchRow &row : rows)
                matches.push_back(row.id);
            diag_out["selected_edge_ids"] = J(matches);
            diag_out["selected_count"] = expected;
            diag_out["matched_edge_summaries"] = summaries_json(200);
        } else if (count_mode == "at_least") {
            if ((int)matches.size() < expected) {
                throw std::runtime_error(
                    "edge_filter matched " + std::to_string(matches.size()) + " edges (ids " +
                    selector_id_list(matches) +
                    "), but expected_count=" + std::to_string(expected) +
                    " (mode=at_least) requires at least that many; matched edges: " +
                    summaries_json(6).dump() + "; widen the filter ranges or tolerance_mm");
            }
        } else if ((int)matches.size() != expected) {
            throw std::runtime_error(
                "edge_filter matched " + std::to_string(matches.size()) + " edges (ids " +
                selector_id_list(matches) + "), but expected_count=" + std::to_string(expected) +
                " (mode=exact)" + disambiguation_hint() +
                "; first matches: " + summaries_json(6).dump() +
                " (full list in edge_filter_matches); or set expected_count_mode='closest' with "
                "near_point_mm to keep the " +
                std::to_string(expected) + " nearest");
        }
    }
    return matches;
}
