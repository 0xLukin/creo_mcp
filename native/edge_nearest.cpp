#include "pch.h"
#include "generic_api.h"
#include "inspection_units.h"
#include "assembly_units.h"
#include "quilt_query.h"
// FEAT-096/097: exact nearest point on edges for a query point.
//
// The read-only snapshot keeps a 64-point polyline per edge (near query) and
// never connects to Creo; this operation is the explicit single-channel job
// that answers "how far exactly" on the live model. It never replaces the
// polyline: the receipt carries both numbers so the caller can see the
// polyline overestimate and the error bound it implies.
//
// Per edge: coarse samples bracket every local minimum of |C(t)-P|, each
// bracket is refined by golden-section search on the exact curve, polished by
// Newton steps on f(t) = (C-P).C' using the kernel derivatives, and compared
// with the kernel's own answer (ProEdgeParamEval). The best of both is kept;
// all distinct local minima are listed so a point with several near-equal
// candidates (two arms of one spline, two edges) is reported honestly.

#include <array>

struct EdgeNearestMinimum {
    double t = 0.0;
    double distance = 0.0;
    double point[3] = {};
    const char *method = "polyline";
};

struct EdgeNearestEdge {
    int edge_id = -1;
    int edge_type = -1;
    bool ok = false;
    const char *reason = nullptr;
    int code = 0;
    EdgeNearestMinimum best;
    double polyline_distance = std::numeric_limits<double>::infinity();
    double kernel_parameter = 0.0;
    double kernel_raw_parameter = 0.0;
    double kernel_distance = std::numeric_limits<double>::infinity();
    double kernel_point[3] = {};
    bool kernel_ok = false;
    int kernel_code = PRO_TK_NO_ERROR;
    double endpoints[2][3] = {};
    double endpoint_distance[2] = {std::numeric_limits<double>::infinity(),
                                   std::numeric_limits<double>::infinity()};
    std::vector<EdgeNearestMinimum> minima;
    int evaluations = 0;
};

static double edge_nearest_dist(const double a[3], const double b[3]) {
    const double dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

// One exact evaluation. Returns infinity when the kernel refuses the
// parameter; the counter lets the receipt state what the answer cost.
static double edge_nearest_eval(ProEdge edge, double t, const double p[3], double out[3],
                                int &evaluations) {
    ProVector pt = {}, d1 = {}, d2 = {}, dir = {};
    ++evaluations;
    if (ProEdgeXyzdataEval(edge, t, pt, d1, d2, dir) != PRO_TK_NO_ERROR)
        return std::numeric_limits<double>::infinity();
    if (out)
        std::memcpy(out, pt, sizeof pt);
    return edge_nearest_dist(pt, p);
}

// Golden-section refinement of f(t)=|C(t)-P| inside a bracket that contains
// one sampled local minimum. Derivative-free, so a spline with a stationary
// point (C'=0) cannot derail it; the Newton polish below adds the last digits.
static EdgeNearestMinimum edge_nearest_refine(ProEdge edge, double a, double b, const double p[3],
                                              int &evaluations) {
    const double golden = (std::sqrt(5.0) - 1.0) / 2.0;
    double c = b - golden * (b - a);
    double d = a + golden * (b - a);
    double fc = edge_nearest_eval(edge, c, p, nullptr, evaluations);
    double fd = edge_nearest_eval(edge, d, p, nullptr, evaluations);
    for (int it = 0; it < 64 && (b - a) > 1e-10; ++it) {
        if (fc < fd) {
            b = d;
            d = c;
            fd = fc;
            c = b - golden * (b - a);
            fc = edge_nearest_eval(edge, c, p, nullptr, evaluations);
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + golden * (b - a);
            fd = edge_nearest_eval(edge, d, p, nullptr, evaluations);
        }
    }
    EdgeNearestMinimum m;
    if (fc < fd) {
        m.t = c;
        m.distance = fc;
        edge_nearest_eval(edge, c, p, m.point, evaluations);
    } else {
        m.t = d;
        m.distance = fd;
        edge_nearest_eval(edge, d, p, m.point, evaluations);
    }
    m.method = "golden_section";
    return m;
}

// Up to three Newton steps on f(t) = (C(t)-P).C'(t) = 0 with
// f'(t) = C'.C' + (C-P).C'' taken from the kernel derivatives. Only a step
// that stays inside the bracket and lowers the distance is accepted, so the
// result is never worse than the golden-section answer.
static void edge_nearest_newton(ProEdge edge, EdgeNearestMinimum &m, double lo, double hi,
                                const double p[3], int &evaluations) {
    for (int k = 0; k < 3; ++k) {
        ProVector pt = {}, d1 = {}, d2 = {}, dir = {};
        ++evaluations;
        if (ProEdgeXyzdataEval(edge, m.t, pt, d1, d2, dir) != PRO_TK_NO_ERROR)
            return;
        const double r[3] = {pt[0] - p[0], pt[1] - p[1], pt[2] - p[2]};
        const double f1 = r[0] * d1[0] + r[1] * d1[1] + r[2] * d1[2];
        const double f2 = d1[0] * d1[0] + d1[1] * d1[1] + d1[2] * d1[2] + r[0] * d2[0] +
                          r[1] * d2[1] + r[2] * d2[2];
        if (!(f2 > 0.0) || !std::isfinite(f2) || !std::isfinite(f1))
            return;
        const double step = f1 / f2;
        if (!std::isfinite(step) || std::fabs(step) < 1e-13)
            return;
        const double t_new = m.t - step;
        if (t_new < lo || t_new > hi)
            return;
        double point_new[3] = {};
        const double d_new = edge_nearest_eval(edge, t_new, p, point_new, evaluations);
        if (!(d_new <= m.distance))
            return;
        m.t = t_new;
        m.distance = d_new;
        std::memcpy(m.point, point_new, sizeof point_new);
        m.method = "newton_polish";
    }
}

static void edge_nearest_add_minimum(std::vector<EdgeNearestMinimum> &minima,
                                     const EdgeNearestMinimum &m, int limit) {
    // The same stationary point reached from two brackets keeps the closer one.
    for (auto &existing : minima) {
        if (std::fabs(existing.t - m.t) < 1e-7) {
            if (m.distance < existing.distance)
                existing = m;
            return;
        }
    }
    minima.push_back(m);
    std::stable_sort(minima.begin(), minima.end(),
                     [](const EdgeNearestMinimum &x, const EdgeNearestMinimum &y) {
                         return x.distance < y.distance;
                     });
    if ((int)minima.size() > limit)
        minima.resize(limit);
}

// Measure one edge against the query point. `samples` is the number of
// segments; every sampled local minimum gets its own refined bracket.
static void edge_nearest_measure(ProEdge edge, const double p[3], int samples, int minima_limit,
                                 EdgeNearestEdge &out) {
    const int n = samples;
    std::vector<std::array<double, 3>> pts(n + 1);
    std::vector<double> ds(n + 1);
    int failed = 0;
    int first_code = PRO_TK_NO_ERROR;
    for (int i = 0; i <= n; ++i) {
        const double t = (double)i / n;
        ProVector d1 = {}, d2 = {}, dir = {};
        ProVector pt = {};
        ++out.evaluations;
        const ProError code = ProEdgeXyzdataEval(edge, t, pt, d1, d2, dir);
        if (code != PRO_TK_NO_ERROR) {
            ++failed;
            if (first_code == PRO_TK_NO_ERROR)
                first_code = code;
            ds[i] = std::numeric_limits<double>::infinity();
            continue;
        }
        pts[i] = {pt[0], pt[1], pt[2]};
        ds[i] = edge_nearest_dist(pt, p);
    }
    if (failed) {
        out.reason = "edge_evaluation_failed";
        out.code = first_code;
        return;
    }
    std::memcpy(out.endpoints[0], pts[0].data(), sizeof out.endpoints[0]);
    std::memcpy(out.endpoints[1], pts[n].data(), sizeof out.endpoints[1]);
    out.endpoint_distance[0] = ds[0];
    out.endpoint_distance[1] = ds[n];

    // Polyline answer: the same inscribed chord chain the snapshot stores, so
    // polyline_overestimate_mm is the snapshot's own error for this point.
    out.polyline_distance = std::numeric_limits<double>::infinity();
    for (int i = 0; i < n; ++i) {
        const double *a = pts[i].data();
        const double *b = pts[i + 1].data();
        const double ab[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
        const double ap[3] = {p[0] - a[0], p[1] - a[1], p[2] - a[2]};
        const double denom = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
        double s = denom > 0.0 ? (ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / denom : 0.0;
        if (!(s > 0.0))
            s = 0.0;
        else if (s > 1.0)
            s = 1.0;
        const double q[3] = {a[0] + s * ab[0], a[1] + s * ab[1], a[2] + s * ab[2]};
        out.polyline_distance = std::min(out.polyline_distance, edge_nearest_dist(q, p));
    }

    // Sampled local minima; consecutive samples of one flat run share a bracket.
    std::vector<std::pair<double, double>> brackets;
    for (int i = 0; i <= n;) {
        const bool local = (i == 0 || ds[i] <= ds[i - 1]) && (i == n || ds[i] <= ds[i + 1]);
        if (!local) {
            ++i;
            continue;
        }
        int j = i;
        while (j + 1 <= n && ds[j + 1] <= ds[j] && (j + 1 == n || ds[j + 1] <= ds[j + 2]))
            ++j;
        const double lo = i == 0 ? 0.0 : (double)(i - 1) / n;
        const double hi = j == n ? 1.0 : (double)(j + 1) / n;
        brackets.emplace_back(lo, hi);
        i = j + 1;
    }

    for (const auto &bracket : brackets) {
        if (bracket.second - bracket.first < 1e-12) {
            EdgeNearestMinimum m;
            m.t = bracket.first;
            m.distance = ds[(int)std::lround(bracket.first * n)];
            std::memcpy(m.point, pts[(int)std::lround(bracket.first * n)].data(), sizeof m.point);
            m.method = "endpoint";
            edge_nearest_add_minimum(out.minima, m, minima_limit);
            continue;
        }
        EdgeNearestMinimum m =
            edge_nearest_refine(edge, bracket.first, bracket.second, p, out.evaluations);
        edge_nearest_newton(edge, m, bracket.first, bracket.second, p, out.evaluations);
        edge_nearest_add_minimum(out.minima, m, minima_limit);
    }

    // The kernel's own closest-point answer, kept separately so a mismatch
    // with the refined search stays visible instead of being averaged away.
    // ProEdgeParamEval takes a non-const ProVector.
    double query[3] = {p[0], p[1], p[2]};
    out.kernel_code = ProEdgeParamEval(edge, query, &out.kernel_parameter);
    if (out.kernel_code == PRO_TK_NO_ERROR && std::isfinite(out.kernel_parameter)) {
        // For a point whose projection falls beyond an end the kernel can
        // return a parameter outside [0, 1]; the raw value is kept in the
        // receipt, the reported parameter is the clamped one actually used.
        out.kernel_raw_parameter = out.kernel_parameter;
        out.kernel_parameter = out.kernel_parameter < 0.0   ? 0.0
                               : out.kernel_parameter > 1.0 ? 1.0
                                                            : out.kernel_parameter;
        const double tk = out.kernel_parameter;
        out.kernel_distance = edge_nearest_eval(edge, tk, p, out.kernel_point, out.evaluations);
        out.kernel_ok = std::isfinite(out.kernel_distance);
        EdgeNearestMinimum k;
        k.t = tk;
        k.distance = out.kernel_distance;
        std::memcpy(k.point, out.kernel_point, sizeof k.point);
        k.method = "kernel_param_eval";
        edge_nearest_add_minimum(out.minima, k, minima_limit);
    }

    if (out.minima.empty()) {
        out.reason = "no_minimum_found";
        out.code = PRO_TK_GENERAL_ERROR;
        return;
    }
    out.best = out.minima.front();
    out.ok = true;
}

static J edge_nearest_minimum_json(const EdgeNearestMinimum &m, double scale) {
    return {{"parameter", m.t},
            {"distance_mm", m.distance * scale},
            {"point_mm", J::array({m.point[0] * scale, m.point[1] * scale, m.point[2] * scale})},
            {"method", m.method}};
}

static J edge_nearest_edge_json(const EdgeNearestEdge &e, double scale) {
    J item = {
        {"edge_id", e.edge_id},
        {"edge_type", e.edge_type},
        {"distance_mm", e.best.distance * scale},
        {"nearest_point_mm",
         J::array({e.best.point[0] * scale, e.best.point[1] * scale, e.best.point[2] * scale})},
        {"parameter", e.best.t},
        {"method", e.best.method},
        {"polyline_distance_mm", e.polyline_distance * scale},
        {"polyline_overestimate_mm", (e.polyline_distance - e.best.distance) * scale},
        {"endpoints",
         J::array({{{"parameter", 0.0},
                    {"point_mm", J::array({e.endpoints[0][0] * scale, e.endpoints[0][1] * scale,
                                           e.endpoints[0][2] * scale})},
                    {"distance_mm", e.endpoint_distance[0] * scale}},
                   {{"parameter", 1.0},
                    {"point_mm", J::array({e.endpoints[1][0] * scale, e.endpoints[1][1] * scale,
                                           e.endpoints[1][2] * scale})},
                    {"distance_mm", e.endpoint_distance[1] * scale}}})},
        {"local_minima", J::array()},
        {"kernel_param_eval",
         {{"code", e.kernel_ok ? J((int)e.kernel_code) : J(nullptr)},
          {"parameter", e.kernel_ok ? J(e.kernel_parameter) : J(nullptr)},
          {"raw_parameter", e.kernel_ok ? J(e.kernel_raw_parameter) : J(nullptr)},
          {"distance_mm", e.kernel_ok ? J(e.kernel_distance * scale) : J(nullptr)},
          {"point_mm", e.kernel_ok ? J::array({e.kernel_point[0] * scale, e.kernel_point[1] * scale,
                                               e.kernel_point[2] * scale})
                                   : J(nullptr)}}},
        {"evaluations", e.evaluations}};
    for (const auto &m : e.minima)
        item["local_minima"].push_back(edge_nearest_minimum_json(m, scale));
    return item;
}

// Every edge id of the active bodies (every contour of every surface, each
// edge once). Returns the first visit error; a model without surfaces is not
// an error and yields an empty list.
static ProError edge_nearest_collect_ids(std::vector<int> &ids) {
    struct Collect {
        std::set<int> seen;
        ProSurface current = nullptr;
        ProError code = PRO_TK_NO_ERROR;
    } ctx;
    ProSolidBody *bodies = nullptr;
    int n = 0;
    ProError code = ProSolidBodiesCollect((ProSolid)board, &bodies);
    if (code != PRO_TK_NO_ERROR)
        return code;
    code = ProArraySizeGet((ProArray)bodies, &n);
    if (code != PRO_TK_NO_ERROR) {
        ProArrayFree((ProArray *)&bodies);
        return code;
    }
    for (int i = 0; i < n; ++i) {
        ProSolidBodyState state;
        if (ProSolidBodyStateGet(&bodies[i], &state) != PRO_TK_NO_ERROR ||
            state != PRO_BODY_STATE_ACTIVE)
            continue;
        const ProError visit = ProSolidBodySurfaceVisit(
            &bodies[i],
            [](ProSurface srf, ProError status, ProAppData data) -> ProError {
                auto *c = (Collect *)data;
                if (status != PRO_TK_NO_ERROR) {
                    if (c->code == PRO_TK_NO_ERROR)
                        c->code = status;
                    return status;
                }
                c->current = srf;
                const ProError contour_code = ProSurfaceContourVisit(
                    srf,
                    [](ProContour cntr, ProError status2, ProAppData d2) -> ProError {
                        auto *c = (Collect *)d2;
                        if (status2 != PRO_TK_NO_ERROR) {
                            if (c->code == PRO_TK_NO_ERROR)
                                c->code = status2;
                            return status2;
                        }
                        const ProError edge_code = ProContourEdgeVisit(
                            c->current, cntr,
                            [](ProEdge edge, ProError status3, ProAppData d3) -> ProError {
                                auto *c = (Collect *)d3;
                                if (status3 != PRO_TK_NO_ERROR) {
                                    if (c->code == PRO_TK_NO_ERROR)
                                        c->code = status3;
                                    return status3;
                                }
                                int id = -1;
                                if (ProEdgeIdGet(edge, &id) == PRO_TK_NO_ERROR)
                                    c->seen.insert(id);
                                return PRO_TK_NO_ERROR;
                            },
                            nullptr, d2);
                        return edge_code;
                    },
                    nullptr, data);
                if (contour_code != PRO_TK_NO_ERROR && c->code == PRO_TK_NO_ERROR)
                    c->code = contour_code;
                return contour_code;
            },
            &ctx);
        if (visit != PRO_TK_NO_ERROR && ctx.code == PRO_TK_NO_ERROR)
            ctx.code = visit;
    }
    ProArrayFree((ProArray *)&bodies);
    ids.assign(ctx.seen.begin(), ctx.seen.end());
    return ctx.code;
}

J generic_edge_nearest(const J &op) {
    MeasurementOutcome outcome;
    const InspectionLengthUnits units = inspect_length_units(board);
    const MillimeterScale scale = length_scale_to_mm(board, units);
    const int samples = op.value("samples", 64);
    const int limit = op.value("limit", 8);
    const int minima_limit = op.value("local_minima_limit", 4);
    const double max_distance_mm = op.value("max_distance_mm", -1.0);

    J failed = J::array();
    J edges = J::array();
    int scanned = 0;
    int measured = 0;
    bool exhausted = false;
    double point_mm[3] = {};
    double point_native[3] = {};
    bool point_ok = op.contains("point") && op["point"].is_array() && op["point"].size() == 3;
    if (point_ok) {
        for (int k = 0; k < 3; ++k) {
            point_mm[k] = op["point"][k].get<double>();
            if (!std::isfinite(point_mm[k]))
                point_ok = false;
        }
    }

    if (!point_ok) {
        outcome.available = false;
        outcome.reason = "invalid_point";
        outcome.query_code = PRO_TK_GENERAL_ERROR;
    } else if (!scale.known) {
        // Never guess a unit: an unknown scale keeps every mm value null.
        outcome.available = false;
        outcome.reason = "unit_scale_unknown";
        outcome.query_code = scale.unit_query_code != PRO_TK_NO_ERROR ? scale.unit_query_code
                                                                      : scale.conversion_query_code;
    } else {
        for (int k = 0; k < 3; ++k)
            point_native[k] = point_mm[k] / scale.scale;
        std::vector<int> ids;
        if (op.contains("edges") && op["edges"].is_array()) {
            std::set<int> seen;
            for (const auto &ref : op["edges"]) {
                const bool shape_ok = ref.is_object() && ref.contains("id") &&
                                      ref["id"].is_number_integer() &&
                                      ref["id"].get<long long>() >= 0 && ref.contains("kind") &&
                                      ref["kind"].is_string() && ref["kind"] == "edge";
                if (!shape_ok) {
                    outcome.available = false;
                    outcome.reason = "invalid_edge_list";
                    outcome.query_code = PRO_TK_GENERAL_ERROR;
                    break;
                }
                seen.insert(ref["id"].get<int>());
            }
            ids.assign(seen.begin(), seen.end());
        } else {
            const ProError code = edge_nearest_collect_ids(ids);
            if (code != PRO_TK_NO_ERROR) {
                outcome.available = false;
                outcome.reason = "edge_enumeration_failed";
                outcome.query_code = code;
            }
        }
        if (!outcome.reason) {
            const size_t budget = 1024;
            exhausted = ids.size() > budget;
            if (exhausted)
                ids.resize(budget);
            std::vector<EdgeNearestEdge> results;
            for (int id : ids) {
                ++scanned;
                EdgeNearestEdge e;
                e.edge_id = id;
                ProEdge edge;
                const ProError init = ProEdgeInit((ProSolid)board, id, &edge);
                if (init != PRO_TK_NO_ERROR) {
                    e.reason = "edge_init_failed";
                    e.code = init;
                } else {
                    ProEnttype type;
                    if (ProEdgeTypeGet(edge, &type) == PRO_TK_NO_ERROR)
                        e.edge_type = (int)type;
                    edge_nearest_measure(edge, point_native, samples, minima_limit, e);
                }
                if (!e.ok) {
                    if (failed.size() < 32)
                        failed.push_back({{"edge_id", id}, {"reason", e.reason}, {"code", e.code}});
                    continue;
                }
                ++measured;
                results.push_back(e);
            }
            std::sort(results.begin(), results.end(),
                      [](const EdgeNearestEdge &a, const EdgeNearestEdge &b) {
                          return a.best.distance < b.best.distance;
                      });
            int emitted = 0;
            for (const auto &e : results) {
                if (emitted >= limit)
                    break;
                if (max_distance_mm >= 0.0 && e.best.distance * scale.scale > max_distance_mm)
                    continue;
                edges.push_back(edge_nearest_edge_json(e, scale.scale));
                ++emitted;
            }
            outcome.available = true;
        }
    }

    J result = {
        {"op", "edge_nearest"},
        {"status", measurement_status_json(outcome, units, scale)},
        {"query",
         {{"point_mm", point_ok ? J::array({point_mm[0], point_mm[1], point_mm[2]}) : J(nullptr)},
          {"samples", samples},
          {"limit", limit},
          {"local_minima_limit", minima_limit},
          {"max_distance_mm", max_distance_mm >= 0.0 ? J(max_distance_mm) : J(nullptr)},
          {"edge_selection",
           op.contains("edges") && op["edges"].is_array() ? J("explicit") : J("all_edges")}}},
        {"scanned_total", scanned},
        {"measured_total", measured},
        {"edge_budget_exhausted", exhausted},
        {"edges", edges},
        {"failed", failed}};
    return result;
}
