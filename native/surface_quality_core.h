// surface_quality_core.h — FEAT-099: Toolkit-free geometry for edge frames,
// two-edge seam inspection and face smoothness.
//
// Nothing in this header calls Creo Toolkit. Every kernel query comes in
// through the small evaluator interfaces below, so the same algorithms run
// in the executor (native/surface_quality_toolkit.h adapts ProEdge/ProSurface)
// and in the offline harness (tests/native/test_surface_quality_core.cpp
// supplies analytic plates, holed plates, strips and waved faces).
//
// Units: the caller decides. The executor adapters hand millimetres to the
// pair and smoothness routines; the inward probe is scale-free (its step is a
// fraction of the edge length) so it also works when the unit scale is
// unknown.
//
// Definitions (frozen for the receipts):
//   * edge frame: point and unit tangent of the edge at a parameter, the unit
//     normal of the named face at that point, and the unit "inward" vector -
//     tangent to the face, perpendicular to the edge, pointing from the edge
//     into the face material. The inward side is not derived from contour
//     orientation conventions: both candidates (+/- normal x tangent) are
//     stepped a short distance in UV and the face's own trimmed-contour test
//     decides which side is inside. A probe where both or neither side is
//     inside is reported as ambiguous, never guessed.
//   * seam (two edges): each edge is sampled at evenly spaced parameters and
//     every sample is projected onto the other edge (bidirectional). A sample
//     is paired when the closest point is within gap_search and the
//     connecting vector is perpendicular to the other edge there (or the two
//     points coincide within tolerance), so a sample beyond the other edge's
//     end is unpaired instead of measuring a fabricated end-to-end distance.
//     Gap and angle statistics use paired samples only; contiguous paired
//     runs are the actual coverage range.
//   * normal angle: the crease angle between the two faces at a paired
//     sample, measured as the angle between inward_a and -inward_b. It is 0
//     for a flat continuation, the fold angle for a kink and near 180 when
//     the second face folds back over the first. It does not depend on how
//     either face's normal happens to be oriented.
//   * smoothness: principal curvatures on a UV raster; every pair of
//     4-neighbour samples inside the face gives a jump
//     max(|kmax_a-kmax_b|, |kmin_a-kmin_b|). A jump is flagged when it
//     exceeds both the absolute threshold and relative_factor times the
//     median jump, so a uniformly bent face (constant curvature) is never
//     flagged and a smoothly varying one only flags its outliers.
#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <vector>

namespace sq {

static constexpr double kPi = 3.14159265358979323846;

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;
};

inline Vec3 v3(double x, double y, double z) {
    Vec3 out;
    out.x = x;
    out.y = y;
    out.z = z;
    return out;
}
inline Vec3 operator+(const Vec3 &a, const Vec3 &b) {
    return v3(a.x + b.x, a.y + b.y, a.z + b.z);
}
inline Vec3 operator-(const Vec3 &a, const Vec3 &b) {
    return v3(a.x - b.x, a.y - b.y, a.z - b.z);
}
inline Vec3 operator*(const Vec3 &a, double s) {
    return v3(a.x * s, a.y * s, a.z * s);
}
inline double dot(const Vec3 &a, const Vec3 &b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline Vec3 cross(const Vec3 &a, const Vec3 &b) {
    return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
inline double norm(const Vec3 &a) {
    return std::sqrt(dot(a, a));
}
inline bool finite3(const Vec3 &a) {
    return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z);
}
inline bool normalize(Vec3 &a) {
    const double length = norm(a);
    if (!(length > 1e-14) || !std::isfinite(length))
        return false;
    a = a * (1.0 / length);
    return true;
}
inline double angle_deg(const Vec3 &a, const Vec3 &b) {
    double c = dot(a, b);
    c = std::max(-1.0, std::min(1.0, c));
    return std::acos(c) * 180.0 / kPi;
}

// ---------------------------------------------------------------------------
// Evaluator interfaces.

// One trimmed face. `project` returns the closest UV on the underlying
// surface (not clamped to the trim); `eval` returns the point, both first
// derivatives and the unit normal at a UV; `inside` answers 1 for a UV inside
// the trimmed face, 0 for outside or on its boundary and -1 when the kernel
// cannot answer.
struct FaceEval {
    std::function<bool(const Vec3 &, double uv[2])> project;
    std::function<bool(const double uv[2], Vec3 &point, Vec3 &du, Vec3 &dv, Vec3 &normal)> eval;
    std::function<int(const double uv[2])> inside;
};

// One edge over its normalized parameter 0..1. `eval` returns the point and
// a tangent (any positive length) at t.
struct EdgeEval {
    std::function<bool(double t, Vec3 &point, Vec3 &tangent)> eval;
    double length = 0.0;
};

// ---------------------------------------------------------------------------
// Edge frame: point, normal and inward direction.

struct EdgeFrame {
    bool point_ok = false;
    bool normal_ok = false;
    bool inward_ok = false;
    const char *reason = nullptr;
    Vec3 point;
    Vec3 tangent;
    Vec3 normal;
    Vec3 inward;
    double uv[2] = {0.0, 0.0};
    double probe_step = 0.0; // caller's units
    int probe_attempts = 0;
};

// Least-squares UV step whose first-order image is the displacement `w`.
inline bool uv_step_for(const Vec3 &du, const Vec3 &dv, const Vec3 &w, double out[2]) {
    const double a = dot(du, du), b = dot(du, dv), c = dot(dv, dv);
    const double det = a * c - b * b;
    if (!(std::fabs(det) > 1e-24) || !std::isfinite(det))
        return false;
    const double r0 = dot(du, w), r1 = dot(dv, w);
    out[0] = (c * r0 - b * r1) / det;
    out[1] = (a * r1 - b * r0) / det;
    return std::isfinite(out[0]) && std::isfinite(out[1]);
}

// Frame of `face` at an edge point. `edge_length` scales the probe steps:
// 1e-3, 4e-3, 1.6e-2 and 6.4e-2 of the edge length, tried in that order until
// exactly one side reads inside.
inline EdgeFrame frame_at(const FaceEval &face, const Vec3 &point, const Vec3 &edge_tangent,
                          double edge_length) {
    EdgeFrame frame;
    frame.point = point;
    frame.point_ok = finite3(point);
    if (!frame.point_ok) {
        frame.reason = "edge_eval_failed";
        return frame;
    }
    double uv[2] = {0.0, 0.0};
    if (!face.project || !face.project(point, uv)) {
        frame.reason = "surface_projection_failed";
        return frame;
    }
    Vec3 surface_point, du, dv, normal;
    if (!face.eval || !face.eval(uv, surface_point, du, dv, normal) || !normalize(normal)) {
        frame.reason = "surface_eval_failed";
        return frame;
    }
    frame.uv[0] = uv[0];
    frame.uv[1] = uv[1];
    frame.normal = normal;
    frame.normal_ok = true;
    Vec3 tangent = edge_tangent - normal * dot(edge_tangent, normal);
    if (!normalize(tangent)) {
        frame.reason = "edge_tangent_degenerate";
        return frame;
    }
    frame.tangent = tangent;
    Vec3 side = cross(normal, tangent);
    if (!normalize(side)) {
        frame.reason = "edge_tangent_degenerate";
        return frame;
    }
    if (!face.inside) {
        frame.reason = "inside_test_unavailable";
        return frame;
    }
    const double base =
        (edge_length > 0.0 && std::isfinite(edge_length)) ? edge_length * 1e-3 : 1e-3;
    const char *last = "inward_probe_both_outside";
    for (int attempt = 0; attempt < 4; attempt++) {
        const double step = base * std::pow(4.0, attempt);
        frame.probe_attempts = attempt + 1;
        int verdict[2] = {-1, -1};
        for (int sign = 0; sign < 2; sign++) {
            const Vec3 w = side * (sign == 0 ? step : -step);
            double delta[2];
            if (!uv_step_for(du, dv, w, delta)) {
                frame.reason = "surface_derivatives_degenerate";
                return frame;
            }
            const double probe[2] = {uv[0] + delta[0], uv[1] + delta[1]};
            verdict[sign] = face.inside(probe);
        }
        if (verdict[0] < 0 || verdict[1] < 0) {
            frame.reason = "uv_inside_test_failed";
            return frame;
        }
        if (verdict[0] == 1 && verdict[1] == 0) {
            frame.inward = side;
        } else if (verdict[0] == 0 && verdict[1] == 1) {
            frame.inward = side * -1.0;
        } else {
            last = verdict[0] == 1 ? "inward_probe_both_inside" : "inward_probe_both_outside";
            continue;
        }
        frame.inward_ok = true;
        frame.probe_step = step;
        frame.reason = nullptr;
        return frame;
    }
    frame.reason = last;
    return frame;
}

inline EdgeFrame edge_frame(const EdgeEval &edge, const FaceEval &face, double t) {
    Vec3 point, tangent;
    if (!edge.eval || !edge.eval(t, point, tangent) || !finite3(point) || !finite3(tangent)) {
        EdgeFrame frame;
        frame.reason = "edge_eval_failed";
        return frame;
    }
    return frame_at(face, point, tangent, edge.length);
}

// ---------------------------------------------------------------------------
// Closest point on an edge (coarse polyline, then golden-section refinement
// on the parameter bracket around the best segment).

struct EdgePolyline {
    std::vector<double> t;
    std::vector<Vec3> p;
    bool ok = false;
};

inline EdgePolyline sample_polyline(const EdgeEval &edge, int count) {
    EdgePolyline out;
    count = std::max(count, 3);
    for (int index = 0; index < count; index++) {
        const double t = (double)index / (double)(count - 1);
        Vec3 point, tangent;
        if (!edge.eval || !edge.eval(t, point, tangent) || !finite3(point))
            return out;
        out.t.push_back(t);
        out.p.push_back(point);
    }
    out.ok = true;
    return out;
}

struct ClosestPoint {
    bool ok = false;
    double t = 0.0;
    Vec3 point;
    Vec3 tangent;
    double distance = std::numeric_limits<double>::infinity();
};

inline ClosestPoint closest_on_edge(const EdgeEval &edge, const EdgePolyline &polyline,
                                    const Vec3 &query) {
    ClosestPoint out;
    if (!polyline.ok || polyline.p.size() < 2)
        return out;
    size_t best = 0;
    double best_distance = std::numeric_limits<double>::infinity();
    for (size_t index = 0; index < polyline.p.size(); index++) {
        const double distance = norm(polyline.p[index] - query);
        if (distance < best_distance) {
            best_distance = distance;
            best = index;
        }
    }
    double low = polyline.t[best > 0 ? best - 1 : 0];
    double high = polyline.t[best + 1 < polyline.t.size() ? best + 1 : best];
    auto distance_at = [&](double t, Vec3 &point, Vec3 &tangent) -> double {
        if (!edge.eval(t, point, tangent) || !finite3(point))
            return std::numeric_limits<double>::infinity();
        return norm(point - query);
    };
    const double ratio = 0.5 * (std::sqrt(5.0) - 1.0);
    Vec3 point, tangent;
    double c = high - ratio * (high - low);
    double d = low + ratio * (high - low);
    double fc = distance_at(c, point, tangent);
    double fd = distance_at(d, point, tangent);
    for (int iteration = 0; iteration < 60 && high - low > 1e-12; iteration++) {
        if (fc < fd) {
            high = d;
            d = c;
            fd = fc;
            c = high - ratio * (high - low);
            fc = distance_at(c, point, tangent);
        } else {
            low = c;
            c = d;
            fc = fd;
            d = low + ratio * (high - low);
            fd = distance_at(d, point, tangent);
        }
    }
    // The bracket ends themselves (an edge end is a legitimate closest point).
    const double candidates[3] = {0.5 * (low + high), polyline.t[best > 0 ? best - 1 : 0],
                                  polyline.t[best + 1 < polyline.t.size() ? best + 1 : best]};
    for (double t : candidates) {
        const double distance = distance_at(t, point, tangent);
        if (distance < out.distance) {
            out.distance = distance;
            out.t = t;
            out.point = point;
            out.tangent = tangent;
            out.ok = true;
        }
    }
    const double distance = distance_at(polyline.t[best], point, tangent);
    if (distance < out.distance) {
        out.distance = distance;
        out.t = polyline.t[best];
        out.point = point;
        out.tangent = tangent;
        out.ok = true;
    }
    if (out.ok)
        normalize(out.tangent);
    return out;
}

// ---------------------------------------------------------------------------
// Two-edge seam inspection.

struct PairOptions {
    int samples = 33;        // per edge, both directions
    double tolerance = 0.01; // join tolerance
    double gap_search = 1.0; // largest distance still treated as a seam
    double angle_tolerance_deg = 0.5;
    double perpendicular_cos = 0.05; // |cos| between connector and other tangent
};

struct PairSample {
    int side = 0; // 0: sampled on edge A, projected to B; 1: the reverse
    double t_self = 0.0;
    double t_other = 0.0;
    Vec3 point_self;
    Vec3 point_other;
    bool evaluated = false;
    bool paired = false;
    double gap = 0.0;
    bool angle_ok = false;
    double angle_deg = 0.0;
    Vec3 normal_self, normal_other, inward_self, inward_other;
    const char *reason = nullptr;
};

struct CoverageRange {
    double t_start = 0.0;
    double t_end = 0.0;
    double length = 0.0;
    int samples = 0;
};

struct PairSide {
    std::vector<CoverageRange> ranges;
    double covered_length = 0.0;
    double edge_length = 0.0;
    int paired_samples = 0;
    int evaluated_samples = 0;
};

struct PairResult {
    int samples_per_edge = 0;
    int samples_total = 0;
    int evaluated_samples = 0;
    int paired_samples = 0; // valid gap samples
    int angle_samples = 0;  // valid angle samples
    int angle_failures = 0;
    const char *angle_failure_reason = nullptr;
    bool gap_available = false;
    double max_gap = 0.0;
    int worst_gap_index = -1;
    bool angle_available = false;
    double max_angle_deg = 0.0;
    int worst_angle_index = -1;
    PairSide sides[2];
    const char *state = nullptr; // joined | gap | crease | gap_and_crease | no_overlap
    const char *state_reason = nullptr;
    std::vector<PairSample> samples;
};

inline double polyline_arc_length(const EdgeEval &edge, double t0, double t1, int pieces = 32) {
    if (!(t1 > t0))
        return 0.0;
    double total = 0.0;
    Vec3 previous, tangent;
    if (!edge.eval(t0, previous, tangent))
        return 0.0;
    for (int index = 1; index <= pieces; index++) {
        Vec3 point;
        const double t = t0 + (t1 - t0) * (double)index / (double)pieces;
        if (!edge.eval(t, point, tangent))
            return total;
        total += norm(point - previous);
        previous = point;
    }
    return total;
}

inline PairResult inspect_edge_pair(const EdgeEval &edge_a, const FaceEval &face_a,
                                    const EdgeEval &edge_b, const FaceEval &face_b,
                                    const PairOptions &options) {
    PairResult result;
    const int count = std::max(options.samples, 3);
    result.samples_per_edge = count;
    const EdgeEval *edges[2] = {&edge_a, &edge_b};
    const FaceEval *faces[2] = {&face_a, &face_b};
    const int dense = std::max(4 * count, 129);
    EdgePolyline polylines[2] = {sample_polyline(edge_a, dense), sample_polyline(edge_b, dense)};
    for (int side = 0; side < 2; side++) {
        const EdgeEval &self = *edges[side];
        const EdgeEval &other = *edges[1 - side];
        result.sides[side].edge_length = self.length;
        for (int index = 0; index < count; index++) {
            PairSample sample;
            sample.side = side;
            sample.t_self = (double)index / (double)(count - 1);
            result.samples_total++;
            Vec3 tangent_self;
            if (!self.eval(sample.t_self, sample.point_self, tangent_self) ||
                !finite3(sample.point_self)) {
                sample.reason = "edge_eval_failed";
                result.samples.push_back(sample);
                continue;
            }
            const ClosestPoint closest =
                closest_on_edge(other, polylines[1 - side], sample.point_self);
            if (!closest.ok) {
                sample.reason = "closest_point_failed";
                result.samples.push_back(sample);
                continue;
            }
            sample.evaluated = true;
            result.evaluated_samples++;
            result.sides[side].evaluated_samples++;
            sample.t_other = closest.t;
            sample.point_other = closest.point;
            sample.gap = closest.distance;
            bool perpendicular = closest.distance <= options.tolerance;
            if (!perpendicular) {
                Vec3 connector = sample.point_self - closest.point;
                if (normalize(connector))
                    perpendicular =
                        std::fabs(dot(connector, closest.tangent)) <= options.perpendicular_cos;
            }
            sample.paired = perpendicular && closest.distance <= options.gap_search;
            if (!sample.paired) {
                sample.reason = closest.distance > options.gap_search ? "beyond_gap_search"
                                                                      : "beyond_other_edge_end";
                result.samples.push_back(sample);
                continue;
            }
            result.paired_samples++;
            result.sides[side].paired_samples++;
            auto eval_frame = [&](const EdgeEval &e, const FaceEval &f, double t, const Vec3 &pt,
                                  const Vec3 &tan) -> EdgeFrame {
                EdgeFrame fr = frame_at(f, pt, tan, e.length);
                if (!fr.inward_ok && (t < 1e-4 || t > 1.0 - 1e-4)) {
                    const double t_in = t < 1e-4 ? 1e-4 : 1.0 - 1e-4;
                    Vec3 pt_in, tan_in;
                    if (e.eval(t_in, pt_in, tan_in) && finite3(pt_in) && finite3(tan_in)) {
                        EdgeFrame fr_in = frame_at(f, pt_in, tan_in, e.length);
                        if (fr_in.inward_ok)
                            return fr_in;
                    }
                }
                return fr;
            };
            const EdgeFrame frame_self =
                eval_frame(self, *faces[side], sample.t_self, sample.point_self, tangent_self);
            const EdgeFrame frame_other =
                eval_frame(other, *faces[1 - side], closest.t, closest.point, closest.tangent);
            if (frame_self.normal_ok)
                sample.normal_self = frame_self.normal;
            if (frame_other.normal_ok)
                sample.normal_other = frame_other.normal;
            if (frame_self.inward_ok && frame_other.inward_ok) {
                sample.inward_self = frame_self.inward;
                sample.inward_other = frame_other.inward;
                Vec3 inward_other_perp =
                    frame_other.inward -
                    frame_self.tangent * dot(frame_other.inward, frame_self.tangent);
                if (!normalize(inward_other_perp))
                    inward_other_perp = frame_other.inward;
                sample.angle_ok = true;
                sample.angle_deg = angle_deg(frame_self.inward, inward_other_perp * -1.0);
                result.angle_samples++;
            } else {
                result.angle_failures++;
                sample.reason = frame_self.inward_ok ? frame_other.reason : frame_self.reason;
                if (!result.angle_failure_reason)
                    result.angle_failure_reason = sample.reason;
            }
            result.samples.push_back(sample);
        }
    }
    for (size_t index = 0; index < result.samples.size(); index++) {
        const PairSample &sample = result.samples[index];
        if (sample.paired && (result.worst_gap_index < 0 || sample.gap > result.max_gap)) {
            result.max_gap = sample.gap;
            result.worst_gap_index = (int)index;
        }
        if (sample.angle_ok &&
            (result.worst_angle_index < 0 || sample.angle_deg > result.max_angle_deg)) {
            result.max_angle_deg = sample.angle_deg;
            result.worst_angle_index = (int)index;
        }
    }
    result.gap_available = result.worst_gap_index >= 0;
    result.angle_available = result.worst_angle_index >= 0;
    // Coverage: contiguous runs of paired samples on each edge.
    const double spacing = 1.0 / (double)(count - 1);
    for (int side = 0; side < 2; side++) {
        PairSide &record = result.sides[side];
        int run_start = -1;
        int run_samples = 0;
        double run_t0 = 0.0, run_t1 = 0.0;
        auto close_run = [&]() {
            if (run_start < 0)
                return;
            CoverageRange range;
            range.t_start = run_t0;
            range.t_end = run_t1;
            range.samples = run_samples;
            range.length = polyline_arc_length(*edges[side], run_t0, run_t1);
            record.covered_length += range.length;
            record.ranges.push_back(range);
            run_start = -1;
            run_samples = 0;
        };
        for (const PairSample &sample : result.samples) {
            if (sample.side != side)
                continue;
            if (sample.paired) {
                if (run_start < 0) {
                    run_start = 1;
                    run_t0 = sample.t_self;
                }
                run_t1 = sample.t_self;
                run_samples++;
            } else {
                close_run();
            }
        }
        close_run();
        (void)spacing;
    }
    if (!result.gap_available) {
        result.state = "no_overlap";
        result.state_reason =
            result.evaluated_samples == 0 ? "edge_sampling_failed" : "no_paired_samples";
        return result;
    }
    const bool gap_exceeded = result.max_gap > options.tolerance;
    if (!result.angle_available) {
        result.state = gap_exceeded ? "gap" : nullptr;
        result.state_reason = "normal_angle_unavailable";
        return result;
    }
    const bool crease = result.max_angle_deg > options.angle_tolerance_deg;
    result.state =
        gap_exceeded ? (crease ? "gap_and_crease" : "gap") : (crease ? "crease" : "joined");
    return result;
}

// ---------------------------------------------------------------------------
// Face smoothness: curvature jumps on a UV raster.

struct CurvatureFace {
    double u_min = 0.0, u_max = 0.0, v_min = 0.0, v_max = 0.0;
    std::function<int(const double uv[2])> inside;
    // Point and signed principal curvatures (kmax >= kmin) at a UV.
    std::function<bool(const double uv[2], Vec3 &point, double &kmax, double &kmin)> curvature;
};

struct SmoothOptions {
    int density = 15;
    double jump_threshold = 0.005; // 1/length
    double relative_factor = 3.0;
    int hotspot_limit = 16;
};

struct CurvatureSample {
    int iu = 0, iv = 0;
    double uv[2] = {0.0, 0.0};
    int status = 0; // 1 measured, 0 outside, -1 inside test failed, -2 curvature failed
    Vec3 point;
    double kmax = 0.0, kmin = 0.0;
};

struct CurvatureJump {
    int a = -1, b = -1; // sample indices
    double jump = 0.0;
    double distance = 0.0;
};

struct SmoothResult {
    bool available = false;
    const char *reason = nullptr;
    int density = 0;
    int raster_points = 0;
    int measured = 0;
    int outside = 0;
    int failures = 0;
    int neighbour_pairs = 0;
    double max_abs_curvature = 0.0;
    double min_kmax = 0.0, max_kmax = 0.0, min_kmin = 0.0, max_kmin = 0.0;
    double max_jump = 0.0;
    double median_jump = 0.0;
    double threshold_used = 0.0;
    int flagged_pairs = 0;
    int flagged_samples = 0;
    bool smooth = false;
    std::vector<CurvatureSample> samples;
    std::vector<CurvatureJump> hotspots; // flagged, largest first, at most hotspot_limit
};

inline SmoothResult inspect_smoothness(const CurvatureFace &face, const SmoothOptions &options) {
    SmoothResult result;
    const int density = std::max(options.density, 2);
    result.density = density;
    result.raster_points = density * density;
    if (!(face.u_max > face.u_min) || !(face.v_max > face.v_min) || !face.inside ||
        !face.curvature) {
        result.reason = "surface_uv_range_unavailable";
        return result;
    }
    const double du = (face.u_max - face.u_min) / (double)density;
    const double dv = (face.v_max - face.v_min) / (double)density;
    result.samples.resize((size_t)density * (size_t)density);
    bool first = true;
    for (int iu = 0; iu < density; iu++) {
        for (int iv = 0; iv < density; iv++) {
            CurvatureSample &sample = result.samples[(size_t)iu * density + iv];
            sample.iu = iu;
            sample.iv = iv;
            sample.uv[0] = face.u_min + ((double)iu + 0.5) * du;
            sample.uv[1] = face.v_min + ((double)iv + 0.5) * dv;
            const int inside = face.inside(sample.uv);
            if (inside < 0) {
                sample.status = -1;
                result.failures++;
                continue;
            }
            if (inside == 0) {
                sample.status = 0;
                result.outside++;
                continue;
            }
            double kmax = 0.0, kmin = 0.0;
            if (!face.curvature(sample.uv, sample.point, kmax, kmin) || !std::isfinite(kmax) ||
                !std::isfinite(kmin) || !finite3(sample.point)) {
                sample.status = -2;
                result.failures++;
                continue;
            }
            if (kmax < kmin)
                std::swap(kmax, kmin);
            sample.kmax = kmax;
            sample.kmin = kmin;
            sample.status = 1;
            result.measured++;
            result.max_abs_curvature =
                std::max(result.max_abs_curvature, std::max(std::fabs(kmax), std::fabs(kmin)));
            if (first) {
                result.min_kmax = result.max_kmax = kmax;
                result.min_kmin = result.max_kmin = kmin;
                first = false;
            } else {
                result.min_kmax = std::min(result.min_kmax, kmax);
                result.max_kmax = std::max(result.max_kmax, kmax);
                result.min_kmin = std::min(result.min_kmin, kmin);
                result.max_kmin = std::max(result.max_kmin, kmin);
            }
        }
    }
    if (result.measured == 0) {
        result.reason = result.failures > 0 ? "principal_curvature_eval_failed"
                                            : "no_curvature_samples_inside_face";
        return result;
    }
    std::vector<CurvatureJump> jumps;
    for (int iu = 0; iu < density; iu++) {
        for (int iv = 0; iv < density; iv++) {
            const int a = iu * density + iv;
            if (result.samples[a].status != 1)
                continue;
            const int neighbours[2] = {iu + 1 < density ? (iu + 1) * density + iv : -1,
                                       iv + 1 < density ? iu * density + iv + 1 : -1};
            for (int b : neighbours) {
                if (b < 0 || result.samples[b].status != 1)
                    continue;
                CurvatureJump jump;
                jump.a = a;
                jump.b = b;
                jump.jump = std::max(std::fabs(result.samples[a].kmax - result.samples[b].kmax),
                                     std::fabs(result.samples[a].kmin - result.samples[b].kmin));
                jump.distance = norm(result.samples[a].point - result.samples[b].point);
                jumps.push_back(jump);
            }
        }
    }
    result.neighbour_pairs = (int)jumps.size();
    result.available = true;
    if (jumps.empty()) {
        // One isolated sample: curvature is known but no change can be read.
        result.reason = "no_neighbour_pairs";
        result.threshold_used = options.jump_threshold;
        result.smooth = true;
        return result;
    }
    std::vector<double> values;
    values.reserve(jumps.size());
    for (const auto &jump : jumps) {
        values.push_back(jump.jump);
        result.max_jump = std::max(result.max_jump, jump.jump);
    }
    std::nth_element(values.begin(), values.begin() + values.size() / 2, values.end());
    result.median_jump = values[values.size() / 2];
    result.threshold_used =
        std::max(options.jump_threshold, options.relative_factor * result.median_jump);
    std::vector<CurvatureJump> flagged;
    std::vector<char> touched(result.samples.size(), 0);
    for (const auto &jump : jumps) {
        if (jump.jump > result.threshold_used) {
            flagged.push_back(jump);
            touched[jump.a] = 1;
            touched[jump.b] = 1;
        }
    }
    result.flagged_pairs = (int)flagged.size();
    for (char mark : touched)
        result.flagged_samples += mark ? 1 : 0;
    std::sort(flagged.begin(), flagged.end(),
              [](const CurvatureJump &l, const CurvatureJump &r) { return l.jump > r.jump; });
    if ((int)flagged.size() > options.hotspot_limit)
        flagged.resize((size_t)std::max(options.hotspot_limit, 0));
    result.hotspots = flagged;
    result.smooth = result.flagged_pairs == 0;
    return result;
}

} // namespace sq
