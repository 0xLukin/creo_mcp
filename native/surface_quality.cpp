#include "pch.h"
#include "generic_api.h"
#include "inspection_units.h"
#include "assembly_units.h"
#include "surface_measure.h"
#include "quilt_query.h"
// surface_quality.cpp — FEAT-099: two-edge seam inspection and single-face
// smoothness analysis.
//
// Reuses the Toolkit-free algorithms in surface_quality_core.h via the
// adapters in surface_quality_toolkit.h, plus curvature_uv_range() from
// surface_curvature.cpp.
//
// Contract: docs/development/G5-NATIVE-CONTRACT.md §4.4.1 (every value ships
// its unit context, a failure never fabricates zero, an unknown unit scale
// keeps mm and 1/mm values null).
//
// This file is included by generic.cpp after surface_curvature.cpp.
#include <ProEdge.h>
#include <ProSurface.h>
#include <ProUvStat.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "surface_quality_toolkit.h"

static constexpr int SURFACE_QUALITY_MIN_EDGE_SAMPLES = 5;
static constexpr int SURFACE_QUALITY_MAX_EDGE_SAMPLES = 129;
static constexpr int SURFACE_QUALITY_MIN_DENSITY = 5;
static constexpr int SURFACE_QUALITY_MAX_DENSITY = 50;

static J sq_vec3_json(const sq::Vec3 &v) {
    return J::array({v.x, v.y, v.z});
}

static int parse_nonneg_int_id(const J &ref, const char *expected_kind, const char *label) {
    if (!ref.is_object() || !ref.contains("kind") || ref.at("kind") != expected_kind)
        throw std::runtime_error(std::string(label) + " must be {kind:\"" + expected_kind +
                                 "\",id:N}");
    if (!ref.contains("id") || !ref.at("id").is_number_integer())
        throw std::runtime_error(std::string(label) + ".id must be a nonnegative 32-bit integer");
    const long long raw = ref.at("id").get<long long>();
    if (raw < 0 || raw > 2147483647LL)
        throw std::runtime_error(std::string(label) + ".id must be a nonnegative 32-bit integer");
    return (int)raw;
}

static J surface_quality_seam_block(ProSolid solid, const std::vector<int> &edge_ids,
                                    int edge_samples, double tolerance_mm, double gap_search_mm,
                                    double angle_tolerance_deg, const InspectionLengthUnits &units,
                                    const MillimeterScale &scale) {
    ProEdge edge_handles[2] = {nullptr, nullptr};
    ProSurface face_handles[2] = {nullptr, nullptr};
    int surface_ids[2] = {-1, -1};
    double edge_lengths_mm[2] = {0.0, 0.0};

    for (int i = 0; i < 2; i++) {
        ProError code = ProEdgeInit(solid, edge_ids[i], &edge_handles[i]);
        if (code || !edge_handles[i])
            throw std::runtime_error("surface_quality_inspect could not resolve edge " +
                                     std::to_string(edge_ids[i]) + " (code " +
                                     std::to_string((int)code) + ")");
        ProEdge next1 = nullptr, next2 = nullptr;
        ProSurface s1 = nullptr, s2 = nullptr;
        code = ProEdgeNeighborsGet(edge_handles[i], &next1, &next2, &s1, &s2);
        if (code)
            throw std::runtime_error("surface_quality_inspect could not read neighbors of edge " +
                                     std::to_string(edge_ids[i]) + " (code " +
                                     std::to_string((int)code) + ")");
        if (s1 && s2 && s1 != s2)
            throw std::runtime_error("surface_quality_inspect edge " + std::to_string(edge_ids[i]) +
                                     " has two adjacent faces; pass an open boundary edge");
        face_handles[i] = s1 ? s1 : s2;
        if (!face_handles[i])
            throw std::runtime_error("surface_quality_inspect edge " + std::to_string(edge_ids[i]) +
                                     " has no adjacent face");
        if (ProSurfaceIdGet(face_handles[i], &surface_ids[i]) != PRO_TK_NO_ERROR)
            surface_ids[i] = -1;
        double len_native = 0.0;
        if (scale.known && ProEdgeLengthEval(edge_handles[i], &len_native) == PRO_TK_NO_ERROR &&
            len_native > 0.0 && std::isfinite(len_native))
            edge_lengths_mm[i] = len_native * scale.scale;
    }

    if (!scale.known) {
        MeasurementOutcome out;
        out.available = false;
        out.reason = "unit_scale_unknown";
        J status = measurement_status_json(out, units, scale);
        return {{"edge_ids", J::array({edge_ids[0], edge_ids[1]})},
                {"surface_ids", J::array({surface_ids[0] >= 0 ? J(surface_ids[0]) : J(nullptr),
                                          surface_ids[1] >= 0 ? J(surface_ids[1]) : J(nullptr)})},
                {"status", status},
                {"state", nullptr},
                {"state_reason", "unit_scale_unknown"},
                {"tolerance_mm", tolerance_mm},
                {"gap_search_mm", gap_search_mm},
                {"angle_tolerance_deg", angle_tolerance_deg},
                {"samples_per_edge", edge_samples},
                {"samples_total", nullptr},
                {"evaluated_samples", nullptr},
                {"paired_samples", nullptr},
                {"angle_samples", nullptr},
                {"angle_failures", nullptr},
                {"max_gap_mm", nullptr},
                {"worst_gap_mm", nullptr},
                {"max_normal_angle_deg", nullptr},
                {"worst_angle", nullptr},
                {"coverage", J::array()},
                {"samples", J::array()}};
    }

    sq::PairOptions opts;
    opts.samples = edge_samples;
    opts.tolerance = tolerance_mm;
    opts.gap_search = gap_search_mm;
    opts.angle_tolerance_deg = angle_tolerance_deg;

    const sq::EdgeEval e_a =
        sq_tk::make_edge_eval(edge_handles[0], edge_lengths_mm[0], scale.scale);
    const sq::EdgeEval e_b =
        sq_tk::make_edge_eval(edge_handles[1], edge_lengths_mm[1], scale.scale);
    const sq::FaceEval f_a = sq_tk::make_face_eval(solid, face_handles[0], scale.scale);
    const sq::FaceEval f_b = sq_tk::make_face_eval(solid, face_handles[1], scale.scale);

    const sq::PairResult res = sq::inspect_edge_pair(e_a, f_a, e_b, f_b, opts);

    MeasurementOutcome status_out;
    status_out.available = res.gap_available || res.evaluated_samples > 0;
    status_out.reason = status_out.available ? nullptr : res.state_reason;
    J status = measurement_status_json(status_out, units, scale);
    status["gap_available"] = res.gap_available;
    status["angle_available"] = res.angle_available;
    status["angle_failure_reason"] =
        res.angle_failure_reason ? J(res.angle_failure_reason) : J(nullptr);

    J worst_gap = nullptr;
    if (res.gap_available && res.worst_gap_index >= 0) {
        const sq::PairSample &s = res.samples[res.worst_gap_index];
        const sq::Vec3 mid = (s.point_self + s.point_other) * 0.5;
        worst_gap = {{"edge_id", edge_ids[s.side]},
                     {"other_edge_id", edge_ids[1 - s.side]},
                     {"t_self", s.t_self},
                     {"t_other", s.t_other},
                     {"point_self_mm", sq_vec3_json(s.point_self)},
                     {"point_other_mm", sq_vec3_json(s.point_other)},
                     {"midpoint_mm", sq_vec3_json(mid)},
                     {"gap_mm", s.gap}};
    }

    J worst_angle = nullptr;
    if (res.angle_available && res.worst_angle_index >= 0) {
        const sq::PairSample &s = res.samples[res.worst_angle_index];
        const sq::Vec3 mid = (s.point_self + s.point_other) * 0.5;
        worst_angle = {{"edge_id", edge_ids[s.side]},
                       {"other_edge_id", edge_ids[1 - s.side]},
                       {"t_self", s.t_self},
                       {"t_other", s.t_other},
                       {"point_self_mm", sq_vec3_json(s.point_self)},
                       {"point_other_mm", sq_vec3_json(s.point_other)},
                       {"midpoint_mm", sq_vec3_json(mid)},
                       {"angle_deg", s.angle_deg}};
    }

    J coverage = J::array();
    for (int side = 0; side < 2; side++) {
        const sq::PairSide &ps = res.sides[side];
        J ranges = J::array();
        for (const auto &r : ps.ranges) {
            ranges.push_back({{"t_start", r.t_start},
                              {"t_end", r.t_end},
                              {"length_mm", r.length},
                              {"samples", r.samples}});
        }
        const double ratio =
            (ps.edge_length > 1e-12) ? std::min(1.0, ps.covered_length / ps.edge_length) : 0.0;
        coverage.push_back({{"edge_id", edge_ids[side]},
                            {"edge_length_mm", ps.edge_length},
                            {"covered_length_mm", ps.covered_length},
                            {"coverage_ratio", ps.edge_length > 1e-12 ? J(ratio) : J(nullptr)},
                            {"paired_samples", ps.paired_samples},
                            {"evaluated_samples", ps.evaluated_samples},
                            {"ranges", ranges}});
    }

    J samples = J::array();
    for (const auto &s : res.samples) {
        samples.push_back(
            {{"edge_id", edge_ids[s.side]},
             {"t_self", s.t_self},
             {"t_other", s.evaluated ? J(s.t_other) : J(nullptr)},
             {"point_self_mm", s.evaluated ? sq_vec3_json(s.point_self) : J(nullptr)},
             {"point_other_mm", s.evaluated ? sq_vec3_json(s.point_other) : J(nullptr)},
             {"paired", s.paired},
             {"gap_mm", s.paired ? J(s.gap) : J(nullptr)},
             {"angle_deg", s.angle_ok ? J(s.angle_deg) : J(nullptr)},
             {"reason", s.reason ? J(s.reason) : J(nullptr)}});
    }

    return {{"edge_ids", J::array({edge_ids[0], edge_ids[1]})},
            {"surface_ids", J::array({surface_ids[0] >= 0 ? J(surface_ids[0]) : J(nullptr),
                                      surface_ids[1] >= 0 ? J(surface_ids[1]) : J(nullptr)})},
            {"status", status},
            {"state", res.state ? J(res.state) : J(nullptr)},
            {"state_reason", res.state_reason ? J(res.state_reason) : J(nullptr)},
            {"tolerance_mm", tolerance_mm},
            {"gap_search_mm", gap_search_mm},
            {"angle_tolerance_deg", angle_tolerance_deg},
            {"samples_per_edge", res.samples_per_edge},
            {"samples_total", res.samples_total},
            {"evaluated_samples", res.evaluated_samples},
            {"paired_samples", res.paired_samples},
            {"angle_samples", res.angle_samples},
            {"angle_failures", res.angle_failures},
            {"max_gap_mm", res.gap_available ? J(res.max_gap) : J(nullptr)},
            {"worst_gap_mm", worst_gap},
            {"max_normal_angle_deg", res.angle_available ? J(res.max_angle_deg) : J(nullptr)},
            {"worst_angle", worst_angle},
            {"coverage", coverage},
            {"samples", samples}};
}

static J surface_quality_smoothness_block(ProSolid solid, const std::vector<int> &surface_ids,
                                          int density, double jump_threshold,
                                          double relative_factor,
                                          const InspectionLengthUnits &units,
                                          const MillimeterScale &scale) {
    J faces = J::array();
    bool any_available = false;
    bool all_smooth = true;
    ProError first_code = PRO_TK_NO_ERROR;
    const char *first_reason = nullptr;

    sq::SmoothOptions opts;
    opts.density = density;
    opts.jump_threshold = jump_threshold;
    opts.relative_factor = relative_factor;

    for (int sid : surface_ids) {
        ProSurface surface = nullptr;
        ProError init_code = ProSurfaceInit(solid, sid, &surface);
        if (init_code || !surface)
            throw std::runtime_error("surface_quality_inspect could not resolve surface " +
                                     std::to_string(sid) + " (code " +
                                     std::to_string((int)init_code) + ")");
        if (!scale.known) {
            MeasurementOutcome f_out;
            f_out.available = false;
            f_out.reason = "unit_scale_unknown";
            faces.push_back({{"surface_id", sid},
                             {"status", measurement_status_json(f_out, units, scale)},
                             {"smooth", nullptr},
                             {"measured_samples", nullptr},
                             {"outside_contour_count", nullptr},
                             {"failure_count", nullptr},
                             {"neighbour_pairs", nullptr},
                             {"max_abs_curvature_per_mm", nullptr},
                             {"max_jump_per_mm", nullptr},
                             {"median_jump_per_mm", nullptr},
                             {"threshold_used_per_mm", nullptr},
                             {"flagged_pairs", nullptr},
                             {"flagged_samples", nullptr},
                             {"hotspots", J::array()},
                             {"samples", J::array()}});
            all_smooth = false;
            if (!first_reason)
                first_reason = "unit_scale_unknown";
            continue;
        }

        CurvatureUvRange range = curvature_uv_range(surface);
        if (!range.available) {
            MeasurementOutcome f_out;
            f_out.available = false;
            f_out.query_code = range.query_code;
            f_out.reason = range.reason;
            if (!first_code && range.query_code)
                first_code = range.query_code;
            if (!first_reason)
                first_reason = range.reason;
            faces.push_back({{"surface_id", sid},
                             {"status", measurement_status_json(f_out, units, scale)},
                             {"smooth", nullptr},
                             {"measured_samples", 0},
                             {"outside_contour_count", 0},
                             {"failure_count", 0},
                             {"neighbour_pairs", 0},
                             {"max_abs_curvature_per_mm", nullptr},
                             {"max_jump_per_mm", nullptr},
                             {"median_jump_per_mm", nullptr},
                             {"threshold_used_per_mm", nullptr},
                             {"flagged_pairs", nullptr},
                             {"flagged_samples", nullptr},
                             {"hotspots", J::array()},
                             {"samples", J::array()}});
            all_smooth = false;
            continue;
        }

        const sq::CurvatureFace cface = sq_tk::make_curvature_face(
            solid, surface, range.u_min, range.u_max, range.v_min, range.v_max, scale.scale);
        const sq::SmoothResult res = sq::inspect_smoothness(cface, opts);

        MeasurementOutcome f_out;
        f_out.available = res.available;
        f_out.reason = res.reason;
        if (res.available)
            any_available = true;
        else if (!first_reason)
            first_reason = res.reason;
        if (!res.available || !res.smooth)
            all_smooth = false;

        J hotspots = J::array();
        for (const auto &h : res.hotspots) {
            const sq::CurvatureSample &sa = res.samples[h.a];
            const sq::CurvatureSample &sb = res.samples[h.b];
            const sq::Vec3 mid = (sa.point + sb.point) * 0.5;
            hotspots.push_back(
                {{"point_mm", sq_vec3_json(mid)},
                 {"uv", J::array({0.5 * (sa.uv[0] + sb.uv[0]), 0.5 * (sa.uv[1] + sb.uv[1])})},
                 {"jump_per_mm", h.jump},
                 {"distance_mm", h.distance},
                 {"kmax_a_per_mm", sa.kmax},
                 {"kmax_b_per_mm", sb.kmax},
                 {"kmin_a_per_mm", sa.kmin},
                 {"kmin_b_per_mm", sb.kmin}});
        }

        J samples = J::array();
        for (const auto &s : res.samples) {
            if (s.status != 1)
                continue;
            samples.push_back({{"iu", s.iu},
                               {"iv", s.iv},
                               {"uv", J::array({s.uv[0], s.uv[1]})},
                               {"point_mm", sq_vec3_json(s.point)},
                               {"kmax_per_mm", s.kmax},
                               {"kmin_per_mm", s.kmin}});
        }

        faces.push_back(
            {{"surface_id", sid},
             {"status", measurement_status_json(f_out, units, scale)},
             {"smooth", res.available ? J(res.smooth) : J(nullptr)},
             {"measured_samples", res.measured},
             {"outside_contour_count", res.outside},
             {"failure_count", res.failures},
             {"neighbour_pairs", res.neighbour_pairs},
             {"max_abs_curvature_per_mm", res.available ? J(res.max_abs_curvature) : J(nullptr)},
             {"max_jump_per_mm",
              res.available && res.neighbour_pairs > 0 ? J(res.max_jump) : J(nullptr)},
             {"median_jump_per_mm",
              res.available && res.neighbour_pairs > 0 ? J(res.median_jump) : J(nullptr)},
             {"threshold_used_per_mm", res.available ? J(res.threshold_used) : J(nullptr)},
             {"flagged_pairs", res.available ? J(res.flagged_pairs) : J(nullptr)},
             {"flagged_samples", res.available ? J(res.flagged_samples) : J(nullptr)},
             {"hotspots", hotspots},
             {"samples", samples}});
    }

    MeasurementOutcome g_out;
    g_out.available = any_available && scale.known;
    g_out.query_code = first_code;
    g_out.reason = !scale.known ? "unit_scale_unknown" : (any_available ? nullptr : first_reason);
    J status = measurement_status_json(g_out, units, scale);
    status["curvature_unit"] = "1/mm";

    return {{"status", status},
            {"density", density},
            {"curvature_unit", "1/mm"},
            {"jump_threshold_per_mm", jump_threshold},
            {"relative_factor", relative_factor},
            {"all_smooth", g_out.available ? J(all_smooth) : J(nullptr)},
            {"faces", faces}};
}

void generic_surface_quality_inspect(const J &op) {
    const bool has_edges = op.contains("edges") && !op.at("edges").is_null();
    const bool has_faces = op.contains("faces") && !op.at("faces").is_null();
    if (!has_edges && !has_faces)
        throw std::runtime_error("surface_quality_inspect requires edges and/or faces");

    std::vector<int> edge_ids;
    if (has_edges) {
        const J &edges = op.at("edges");
        if (!edges.is_array() || edges.size() != 2)
            throw std::runtime_error(
                "surface_quality_inspect edges must contain exactly 2 {kind:\"edge\",id:N} items");
        edge_ids.push_back(parse_nonneg_int_id(edges[0], "edge", "edges[0]"));
        edge_ids.push_back(parse_nonneg_int_id(edges[1], "edge", "edges[1]"));
        if (edge_ids[0] == edge_ids[1])
            throw std::runtime_error("surface_quality_inspect edges must be two distinct edges");
    }

    std::vector<int> surface_ids;
    if (has_faces) {
        const J &faces = op.at("faces");
        if (!faces.is_array() || faces.empty() || faces.size() > 8)
            throw std::runtime_error(
                "surface_quality_inspect faces must contain 1..8 {kind:\"surface\",id:N} items");
        for (size_t i = 0; i < faces.size(); i++) {
            const std::string label = "faces[" + std::to_string(i) + "]";
            const int sid = parse_nonneg_int_id(faces[i], "surface", label.c_str());
            if (std::find(surface_ids.begin(), surface_ids.end(), sid) != surface_ids.end())
                throw std::runtime_error("surface_quality_inspect faces must be distinct");
            surface_ids.push_back(sid);
        }
    }

    const int edge_samples = op.value("edge_samples", 33);
    if (edge_samples < SURFACE_QUALITY_MIN_EDGE_SAMPLES ||
        edge_samples > SURFACE_QUALITY_MAX_EDGE_SAMPLES)
        throw std::runtime_error("surface_quality_inspect edge_samples must be between 5 and 129");
    const double tolerance_mm = op.value("tolerance_mm", 0.01);
    const double gap_search_mm = op.value("gap_search_mm", 1.0);
    const double angle_tolerance_deg = op.value("angle_tolerance_deg", 0.5);
    if (!(tolerance_mm > 0.0) || !(gap_search_mm >= tolerance_mm) || !(angle_tolerance_deg >= 0.0))
        throw std::runtime_error(
            "surface_quality_inspect needs tolerance_mm > 0, gap_search_mm >= tolerance_mm, "
            "angle_tolerance_deg >= 0");

    const int smoothness_density = op.value("smoothness_density", 15);
    if (smoothness_density < SURFACE_QUALITY_MIN_DENSITY ||
        smoothness_density > SURFACE_QUALITY_MAX_DENSITY)
        throw std::runtime_error(
            "surface_quality_inspect smoothness_density must be between 5 and 50");
    const double jump_threshold = op.value("curvature_jump_threshold_per_mm", 0.005);
    const double relative_factor = op.value("curvature_relative_factor", 3.0);
    if (!(jump_threshold > 0.0) || !(relative_factor >= 1.0))
        throw std::runtime_error(
            "surface_quality_inspect needs curvature_jump_threshold_per_mm > 0 and "
            "curvature_relative_factor >= 1.0");

    auto units = inspect_length_units(board);
    auto scale = length_scale_to_mm(board, units);

    J details = {{"op", "surface_quality_inspect"},
                 {"unit_name", units.length.name[0] ? J(utf8(units.length.name)) : J(nullptr)},
                 {"length_scale_to_mm", scale.known ? J(scale.scale) : J(nullptr)}};

    if (has_edges)
        details["seam"] =
            surface_quality_seam_block((ProSolid)board, edge_ids, edge_samples, tolerance_mm,
                                       gap_search_mm, angle_tolerance_deg, units, scale);
    if (has_faces)
        details["smoothness"] =
            surface_quality_smoothness_block((ProSolid)board, surface_ids, smoothness_density,
                                             jump_threshold, relative_factor, units, scale);

    stage_operation_result(details);
}
