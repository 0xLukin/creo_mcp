// loft_precheck.h — FEAT-101 step 3A: the section/guide mesh precheck both loft
// routes share.
//
// A guided blend twists or fails regeneration when a guide misses a section,
// crosses it twice, or runs opposite to the other guides. The kernel reports
// the regeneration trouble, not the curve to fix, so this header decides the
// mesh from sampled geometry before a feature exists or a dialog opens and
// names the curve in 1-based request order.
//
// Pure C++: every curve arrives as a sampled polyline (points plus their
// parameters) together with one tolerance in the same length unit. Nothing
// here calls Toolkit; loft_precheck_sdk.h plugs ProCurveXyzdataEval in for both
// routes and the standalone test feeds analytic polylines.
//
// Rules, for open curves only (a closed curve is reported as closed_unchecked
// and never judged):
//   * every (guide, section) pair crosses exactly once - 0 is missed, 2 or more
//     is multi_crossing. A crossing is a polyline-segment pair within tolerance;
//     a run of hits each within 1.5 sample spacings of its predecessor is one
//     crossing (the closest member is kept), so a fine sample never splits one
//     crossing into two;
//   * per guide the crossing parameter along the sections must be monotone:
//     forward, reverse, or mixed when it is neither;
//   * guides whose direction differs from the majority are reversed and form
//     suggested_reverse. A tie counts forward as the majority, because a guide
//     drawn in section order is forward.
// missed / multi_crossing / mixed / reversed block; everything else is reported.
// A pair the caller could not sample is unverified and never counted as a
// crossing or as a miss.
#ifndef CREO_MCP_LOFT_PRECHECK_H
#define CREO_MCP_LOFT_PRECHECK_H

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace creo_mcp_loft_precheck {

//: Parameter differences below this are "the same crossing parameter" when the
//: per-guide order is decided. It is a fraction of the normalized curve
//: parameter, not a length.
constexpr double ORDER_EPSILON = 1e-6;
//: Hits closer than this many sample spacings (on both curves) are one crossing.
constexpr double MERGE_SPACINGS = 1.5;

struct Polyline {
    std::string role; // "section" or "guide"
    std::string label;
    int curve_id = 0;
    int feature_id = 0;
    //: 0-based position in the request's own section or guide list, so every
    //: number the report prints matches what the caller sent (point sections
    //: and closed profiles keep their slot).
    std::size_t request_index = 0;
    //: One parameter per point, ascending in [0,1]; uniform unless the caller
    //: sampled otherwise.
    std::vector<double> params;
    std::vector<std::array<double, 3>> points;
    //: Endpoints coincide (or the caller knows the profile is closed): pairs
    //: are reported as closed_unchecked, never judged.
    bool closed = false;
    std::string closed_reason;
    //: Non-empty when the curve could not be sampled: pairs are unverified.
    std::string unverified_reason;
    int raw_code = 0;
};

inline void set_uniform_parameters(Polyline &line) {
    line.params.clear();
    const std::size_t count = line.points.size();
    if (count == 0)
        return;
    if (count == 1) {
        line.params = {0.0};
        return;
    }
    line.params.reserve(count);
    for (std::size_t i = 0; i < count; ++i)
        line.params.push_back(static_cast<double>(i) / static_cast<double>(count - 1));
}

inline Polyline make_polyline(std::string role, std::string label, std::size_t request_index,
                              std::vector<std::array<double, 3>> points) {
    Polyline line;
    line.role = std::move(role);
    line.label = std::move(label);
    line.request_index = request_index;
    line.points = std::move(points);
    set_uniform_parameters(line);
    return line;
}

struct Crossing {
    double guide_t = 0.0;
    double section_t = 0.0;
    std::array<double, 3> guide_point{0.0, 0.0, 0.0};
    std::array<double, 3> section_point{0.0, 0.0, 0.0};
    double distance = 0.0;
    //: The polyline saw no crossing; the caller's refinement measured the gap
    //: within tolerance (a near miss that grazes the section). Counts once.
    bool grazing = false;
    std::size_t guide_segment = 0;
    std::size_t section_segment = 0;
};

struct PairMeasurement {
    std::size_t guide_index = 0;
    std::size_t section_index = 0;
    bool measured = false;
    std::vector<Crossing> hits;
    //: Sampled minimum over every segment pair, even when no hit exists.
    double min_distance = std::numeric_limits<double>::quiet_NaN();
    double min_guide_t = 0.0;
    double min_section_t = 0.0;
    std::array<double, 3> min_guide_point{0.0, 0.0, 0.0};
    std::array<double, 3> min_section_point{0.0, 0.0, 0.0};
};

inline double distance3(const std::array<double, 3> &a, const std::array<double, 3> &b) {
    const double dx = a[0] - b[0];
    const double dy = a[1] - b[1];
    const double dz = a[2] - b[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

//: Closest points of segments [p1,p2] and [q1,q2] (Ericson, Real-Time Collision
//: Detection 5.1.9). ``s`` and ``t`` are the positions on each segment.
inline double segment_segment_distance(const std::array<double, 3> &p1,
                                       const std::array<double, 3> &p2,
                                       const std::array<double, 3> &q1,
                                       const std::array<double, 3> &q2, double &s, double &t) {
    const std::array<double, 3> d1{p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]};
    const std::array<double, 3> d2{q2[0] - q1[0], q2[1] - q1[1], q2[2] - q1[2]};
    const std::array<double, 3> r{p1[0] - q1[0], p1[1] - q1[1], p1[2] - q1[2]};
    const double a = d1[0] * d1[0] + d1[1] * d1[1] + d1[2] * d1[2];
    const double e = d2[0] * d2[0] + d2[1] * d2[1] + d2[2] * d2[2];
    const double f = d2[0] * r[0] + d2[1] * r[1] + d2[2] * r[2];
    constexpr double EPS = 1e-16;
    if (a <= EPS && e <= EPS) {
        s = 0.0;
        t = 0.0;
    } else if (a <= EPS) {
        s = 0.0;
        t = std::max(0.0, std::min(1.0, f / e));
    } else {
        const double c = d1[0] * r[0] + d1[1] * r[1] + d1[2] * r[2];
        if (e <= EPS) {
            t = 0.0;
            s = std::max(0.0, std::min(1.0, -c / a));
        } else {
            const double b = d1[0] * d2[0] + d1[1] * d2[1] + d1[2] * d2[2];
            const double denom = a * e - b * b;
            s = denom > EPS ? std::max(0.0, std::min(1.0, (b * f - c * e) / denom)) : 0.0;
            t = (b * s + f) / e;
            if (t < 0.0) {
                t = 0.0;
                s = std::max(0.0, std::min(1.0, -c / a));
            } else if (t > 1.0) {
                t = 1.0;
                s = std::max(0.0, std::min(1.0, (b - c) / a));
            }
        }
    }
    std::array<double, 3> c1{p1[0] + d1[0] * s, p1[1] + d1[1] * s, p1[2] + d1[2] * s};
    std::array<double, 3> c2{q1[0] + d2[0] * t, q1[1] + d2[1] * t, q1[2] + d2[2] * t};
    return distance3(c1, c2);
}

//: Count the crossings of one guide with one section: every segment pair closer
//: than ``tolerance`` is a hit; a connected run of hits is one crossing and keeps
//: its closest member. The sampled minimum is returned even when nothing
//: crosses, for the "missed by" message.
inline PairMeasurement measure_pair(const Polyline &section, const Polyline &guide,
                                    double tolerance) {
    PairMeasurement measurement;
    measurement.guide_index = guide.request_index;
    measurement.section_index = section.request_index;
    const bool sampled = section.points.size() >= 2 && guide.points.size() >= 2 &&
                         section.params.size() == section.points.size() &&
                         guide.params.size() == guide.points.size() && !section.closed &&
                         !guide.closed && section.unverified_reason.empty() &&
                         guide.unverified_reason.empty();
    if (!sampled) {
        return measurement;
    }
    measurement.measured = true;
    struct RawHit {
        double guide_t;
        double section_t;
        double distance;
        std::size_t guide_segment;
        std::size_t section_segment;
        std::array<double, 3> guide_point;
        std::array<double, 3> section_point;
    };
    std::vector<RawHit> raw;
    double best = std::numeric_limits<double>::infinity();
    const std::size_t guide_segments = guide.points.size() - 1;
    const std::size_t section_segments = section.points.size() - 1;
    for (std::size_t g = 0; g < guide_segments; ++g) {
        for (std::size_t s = 0; s < section_segments; ++s) {
            double s_pos = 0.0;
            double t_pos = 0.0;
            const double distance =
                segment_segment_distance(guide.points[g], guide.points[g + 1], section.points[s],
                                         section.points[s + 1], s_pos, t_pos);
            const double guide_t =
                guide.params[g] + s_pos * (guide.params[g + 1] - guide.params[g]);
            const double section_t =
                section.params[s] + t_pos * (section.params[s + 1] - section.params[s]);
            if (distance < best) {
                best = distance;
                measurement.min_guide_t = guide_t;
                measurement.min_section_t = section_t;
                for (int k = 0; k < 3; ++k) {
                    measurement.min_guide_point[k] =
                        guide.points[g][k] + (guide.points[g + 1][k] - guide.points[g][k]) * s_pos;
                    measurement.min_section_point[k] =
                        section.points[s][k] +
                        (section.points[s + 1][k] - section.points[s][k]) * t_pos;
                }
            }
            if (distance <= tolerance) {
                RawHit hit;
                hit.guide_t = guide_t;
                hit.section_t = section_t;
                hit.distance = distance;
                hit.guide_segment = g;
                hit.section_segment = s;
                for (int k = 0; k < 3; ++k) {
                    hit.guide_point[k] =
                        guide.points[g][k] + (guide.points[g + 1][k] - guide.points[g][k]) * s_pos;
                    hit.section_point[k] =
                        section.points[s][k] +
                        (section.points[s + 1][k] - section.points[s][k]) * t_pos;
                }
                raw.push_back(hit);
            }
        }
    }
    measurement.min_distance = best;
    std::sort(raw.begin(), raw.end(), [](const RawHit &a, const RawHit &b) {
        if (a.guide_t != b.guide_t)
            return a.guide_t < b.guide_t;
        return a.section_t < b.section_t;
    });
    const double guide_spacing =
        (guide.params.back() - guide.params.front()) / static_cast<double>(guide_segments);
    const double merge_guide = MERGE_SPACINGS * guide_spacing;
    //: A run of hits, each within the merge window of its predecessor in guide
    //: order, is one crossing. Only the guide parameter chains the run: when a
    //: guide touches a section tangentially and runs along it, the closest
    //: section sample jumps between neighbours and would split the touch. The
    //: comparison is against the previous hit, not against the kept
    //: representative: that one drifts towards the closest sample, and with a
    //: spacing well below the tolerance (a 40 mm guide at 192 samples against
    //: 0.5 mm) the run extends past the window measured from it and would split
    //: into two crossings.
    bool in_cluster = false;
    double previous_guide_t = 0.0;
    for (const RawHit &hit : raw) {
        if (in_cluster && std::abs(hit.guide_t - previous_guide_t) <= merge_guide) {
            //: Keep the closest member so the reported parameters are the tightest.
            Crossing &kept = measurement.hits.back();
            if (hit.distance < kept.distance) {
                kept.guide_t = hit.guide_t;
                kept.section_t = hit.section_t;
                kept.distance = hit.distance;
                kept.guide_point = hit.guide_point;
                kept.section_point = hit.section_point;
                kept.guide_segment = hit.guide_segment;
                kept.section_segment = hit.section_segment;
            }
            previous_guide_t = hit.guide_t;
            continue;
        }
        previous_guide_t = hit.guide_t;
        in_cluster = true;
        Crossing crossing;
        crossing.guide_t = hit.guide_t;
        crossing.section_t = hit.section_t;
        crossing.distance = hit.distance;
        crossing.guide_point = hit.guide_point;
        crossing.section_point = hit.section_point;
        crossing.guide_segment = hit.guide_segment;
        crossing.section_segment = hit.section_segment;
        measurement.hits.push_back(crossing);
    }
    return measurement;
}

inline std::string format_fixed(double value, int digits = 2) {
    std::ostringstream out;
    if (!std::isfinite(value)) {
        out << "nan";
        return out.str();
    }
    out << std::fixed << std::setprecision(digits) << value;
    return out.str();
}

inline std::string join_numbers(const std::vector<int> &numbers, const char *separator = ", ") {
    std::string text;
    for (std::size_t i = 0; i < numbers.size(); ++i) {
        if (i)
            text += separator;
        text += std::to_string(numbers[i]);
    }
    return text;
}

inline int number_of(const Polyline &line) {
    return static_cast<int>(line.request_index) + 1;
}

enum class PairKind {
    ok,
    missed,
    multi_crossing,
    closed_unchecked,
    unverified
};

inline const char *pair_kind_name(PairKind kind) {
    switch (kind) {
    case PairKind::ok:
        return "ok";
    case PairKind::missed:
        return "missed";
    case PairKind::multi_crossing:
        return "multi_crossing";
    case PairKind::closed_unchecked:
        return "closed_unchecked";
    case PairKind::unverified:
        return "unverified";
    }
    return "unverified";
}

struct Finding {
    std::string kind; // missed | multi_crossing | mixed | reversed
    bool blocking = true;
    std::string role = "guide";
    std::size_t guide_index = 0;
    int guide_number = 0;
    std::string guide_label;
    std::size_t section_index = 0;
    int section_number = 0;
    std::string section_label;
    int curve_id = 0;
    int feature_id = 0;
    int crossings = 0;
    double min_distance = std::numeric_limits<double>::quiet_NaN();
    std::vector<double> guide_t;
    std::vector<double> section_t;
    std::string direction;
    std::vector<int> section_order;
    std::vector<int> reference_guide_numbers;
    std::string message;
};

struct OrderReport {
    std::size_t guide_index = 0;
    int guide_number = 0;
    std::string guide_label;
    int curve_id = 0;
    int feature_id = 0;
    bool available = false;
    bool consistent = false;
    std::string direction = "unknown"; // forward | reverse | mixed | unknown | single
    std::vector<double> guide_parameters;
    std::vector<int> section_numbers;
    std::vector<int> section_order;
    std::string reason;
};

struct Unchecked {
    std::string role;
    std::size_t index = 0;
    int number = 0;
    std::string label;
    int curve_id = 0;
    int feature_id = 0;
    std::string reason;
    int raw_code = 0;
};

struct Report {
    std::vector<PairMeasurement> pairs;            // guide-major: [g][s] flattened
    std::vector<std::vector<PairKind>> pair_kinds; // [guide][section]
    std::vector<OrderReport> orders;               // one per guide
    std::vector<Finding> findings;
    std::vector<std::size_t> suggested_reverse; // guide request positions
    std::vector<Unchecked> closed_unchecked;
    std::vector<Unchecked> unverified;
    std::size_t ok_pairs = 0;
    std::size_t missed_pairs = 0;
    std::size_t multi_pairs = 0;
    std::size_t unchecked_pairs = 0;
    std::size_t unverified_pairs = 0;
    bool blocking = false;
};

//: Decide the whole mesh. ``refine(guide, section, measurement)`` lets the
//: caller re-measure a zero-hit pair with a better minimiser and add one
//: grazing crossing (or tighten the sampled minimum); it may leave the
//: measurement untouched. Lengths print as ``value * display_scale`` followed
//: by ``unit``.
template <typename Refine>
Report run(const std::vector<Polyline> &sections, const std::vector<Polyline> &guides,
           double tolerance, const std::string &unit, double display_scale, Refine &&refine) {
    Report report;
    std::vector<std::vector<PairMeasurement>> measurements(
        guides.size(), std::vector<PairMeasurement>(sections.size()));
    report.pair_kinds.assign(guides.size(),
                             std::vector<PairKind>(sections.size(), PairKind::unverified));
    const std::string unit_text = unit.empty() ? std::string() : std::string(" ") + unit;
    const auto distance_text = [&](double value) {
        return std::isfinite(value) ? format_fixed(value * display_scale) + unit_text
                                    : std::string("未测得");
    };

    // 1. Every (guide, section) pair: one crossing, none, or several.
    for (std::size_t g = 0; g < guides.size(); ++g) {
        const Polyline &guide = guides[g];
        for (std::size_t s = 0; s < sections.size(); ++s) {
            const Polyline &section = sections[s];
            PairMeasurement measurement = measure_pair(section, guide, tolerance);
            refine(g, s, measurement);
            PairKind kind = PairKind::ok;
            if (section.closed || guide.closed)
                kind = PairKind::closed_unchecked;
            else if (!measurement.measured)
                kind = PairKind::unverified;
            else if (measurement.hits.empty())
                kind = PairKind::missed;
            else if (measurement.hits.size() >= 2)
                kind = PairKind::multi_crossing;
            report.pair_kinds[g][s] = kind;
            switch (kind) {
            case PairKind::ok:
                ++report.ok_pairs;
                break;
            case PairKind::missed:
                ++report.missed_pairs;
                break;
            case PairKind::multi_crossing:
                ++report.multi_pairs;
                break;
            case PairKind::closed_unchecked:
                ++report.unchecked_pairs;
                break;
            case PairKind::unverified:
                ++report.unverified_pairs;
                break;
            }
            if (kind == PairKind::missed || kind == PairKind::multi_crossing) {
                Finding finding;
                finding.kind = pair_kind_name(kind);
                finding.guide_index = guide.request_index;
                finding.guide_number = number_of(guide);
                finding.guide_label = guide.label;
                finding.section_index = section.request_index;
                finding.section_number = number_of(section);
                finding.section_label = section.label;
                finding.curve_id = guide.curve_id;
                finding.feature_id = guide.feature_id;
                finding.crossings = static_cast<int>(measurement.hits.size());
                finding.min_distance = measurement.min_distance;
                for (const Crossing &hit : measurement.hits) {
                    finding.guide_t.push_back(hit.guide_t);
                    finding.section_t.push_back(hit.section_t);
                }
                if (kind == PairKind::missed) {
                    finding.message = "第 " + std::to_string(finding.guide_number) +
                                      " 条导线漏过第 " + std::to_string(finding.section_number) +
                                      " 个截面（最近距离 " +
                                      distance_text(measurement.min_distance) + "）";
                } else {
                    std::string parameters;
                    for (std::size_t i = 0; i < measurement.hits.size(); ++i) {
                        if (i)
                            parameters += ", ";
                        parameters += format_fixed(measurement.hits[i].guide_t);
                    }
                    finding.message = "第 " + std::to_string(finding.guide_number) +
                                      " 条导线与第 " + std::to_string(finding.section_number) +
                                      " 个截面相交 " + std::to_string(measurement.hits.size()) +
                                      " 次（导线参数 t=" + parameters + "）";
                }
                report.findings.push_back(finding);
            }
            measurements[g][s] = std::move(measurement);
        }
    }
    for (std::size_t g = 0; g < guides.size(); ++g)
        for (std::size_t s = 0; s < sections.size(); ++s)
            report.pairs.push_back(measurements[g][s]);

    // 2. Per guide: the crossing parameter must run monotonically along the
    //    sections. Readable only when every pair is exactly one crossing.
    for (std::size_t g = 0; g < guides.size(); ++g) {
        const Polyline &guide = guides[g];
        OrderReport order;
        order.guide_index = guide.request_index;
        order.guide_number = number_of(guide);
        order.guide_label = guide.label;
        order.curve_id = guide.curve_id;
        order.feature_id = guide.feature_id;
        bool available = !sections.empty();
        for (std::size_t s = 0; s < sections.size(); ++s) {
            order.section_numbers.push_back(number_of(sections[s]));
            if (report.pair_kinds[g][s] == PairKind::ok) {
                order.guide_parameters.push_back(measurements[g][s].hits.front().guide_t);
            } else {
                available = false;
            }
        }
        order.available = available;
        if (!available) {
            order.reason =
                sections.empty() ? "no curve section" : "a pair is not a single crossing";
            report.orders.push_back(order);
            continue;
        }
        if (sections.size() == 1) {
            order.consistent = true;
            order.direction = "single";
            order.section_order = order.section_numbers;
            report.orders.push_back(order);
            continue;
        }
        bool nondecreasing = true;
        bool nonincreasing = true;
        for (std::size_t i = 1; i < order.guide_parameters.size(); ++i) {
            const double delta = order.guide_parameters[i] - order.guide_parameters[i - 1];
            if (delta < -ORDER_EPSILON)
                nondecreasing = false;
            if (delta > ORDER_EPSILON)
                nonincreasing = false;
        }
        std::vector<std::size_t> sorted(sections.size());
        for (std::size_t i = 0; i < sorted.size(); ++i)
            sorted[i] = i;
        std::stable_sort(sorted.begin(), sorted.end(), [&](std::size_t a, std::size_t b) {
            return order.guide_parameters[a] < order.guide_parameters[b];
        });
        for (std::size_t i : sorted)
            order.section_order.push_back(number_of(sections[i]));
        if (nondecreasing && !nonincreasing) {
            order.consistent = true;
            order.direction = "forward";
        } else if (nonincreasing && !nondecreasing) {
            order.consistent = true;
            order.direction = "reverse";
        } else if (nondecreasing && nonincreasing) {
            //: Every crossing at the same guide parameter: no direction to read.
            order.consistent = false;
            order.direction = "unknown";
            order.reason = "crossings coincide in the guide parameter";
        } else {
            order.consistent = false;
            order.direction = "mixed";
            Finding finding;
            finding.kind = "mixed";
            finding.guide_index = guide.request_index;
            finding.guide_number = order.guide_number;
            finding.guide_label = guide.label;
            finding.curve_id = guide.curve_id;
            finding.feature_id = guide.feature_id;
            finding.direction = "mixed";
            finding.section_order = order.section_order;
            finding.guide_t = order.guide_parameters;
            finding.message = "第 " + std::to_string(order.guide_number) +
                              " 条导线穿过截面的顺序为 " + join_numbers(order.section_order, ",") +
                              "，与截面顺序不一致";
            report.findings.push_back(finding);
        }
        report.orders.push_back(order);
    }

    // 3. Direction consensus among guides whose order could be read. A tie
    //    counts forward as the majority: a guide drawn in section order is
    //    forward, so the reverse one is the odd curve out.
    std::size_t forward_count = 0;
    std::size_t reverse_count = 0;
    for (const OrderReport &order : report.orders) {
        if (order.direction == "forward")
            ++forward_count;
        else if (order.direction == "reverse")
            ++reverse_count;
    }
    const std::string majority = reverse_count > forward_count ? "reverse" : "forward";
    std::vector<int> reference_numbers;
    for (const OrderReport &order : report.orders)
        if (order.direction == majority)
            reference_numbers.push_back(order.guide_number);
    for (const OrderReport &order : report.orders) {
        if ((order.direction != "forward" && order.direction != "reverse") ||
            order.direction == majority)
            continue;
        Finding finding;
        finding.kind = "reversed";
        //: FEAT-101 3B: an opposed guide is a report, never a block. Measured on
        //: the panel route with two straight guides (the same 40 x 40 mm rectangle,
        //: guide 2 stored forward and reverse): the loft face coincides to 0.0 mm
        //: on 400 UV samples and on the interior Z planes, so the kernel aligns
        //: the guides in section order by itself. The order table and
        //: suggested_reverse stay on the receipt for the record.
        finding.blocking = false;
        finding.guide_index = order.guide_index;
        finding.guide_number = order.guide_number;
        finding.guide_label = order.guide_label;
        finding.curve_id = order.curve_id;
        finding.feature_id = order.feature_id;
        finding.direction = order.direction;
        finding.reference_guide_numbers = reference_numbers;
        finding.section_order = order.section_order;
        finding.guide_t = order.guide_parameters;
        finding.message = "第 " + std::to_string(order.guide_number) + " 条导线方向（" +
                          order.direction + "）与第 " + join_numbers(reference_numbers, "、") +
                          " 条导线（" + majority + "）相反，不阻断（放样按截面顺序对齐导线）";
        report.findings.push_back(finding);
        report.suggested_reverse.push_back(order.guide_index);
    }

    // 4. Closed curves and curves that could not be sampled are reported only.
    const auto report_only = [&](const std::vector<Polyline> &curves) {
        for (const Polyline &line : curves) {
            Unchecked item;
            item.role = line.role;
            item.index = line.request_index;
            item.number = number_of(line);
            item.label = line.label;
            item.curve_id = line.curve_id;
            item.feature_id = line.feature_id;
            item.raw_code = line.raw_code;
            if (line.closed) {
                item.reason = line.closed_reason.empty() ? "closed curve" : line.closed_reason;
                report.closed_unchecked.push_back(item);
            }
            if (!line.unverified_reason.empty()) {
                item.reason = line.unverified_reason;
                report.unverified.push_back(item);
            }
        }
    };
    report_only(sections);
    report_only(guides);

    for (const Finding &finding : report.findings)
        if (finding.blocking)
            report.blocking = true;
    return report;
}

//: Overload without a refinement hook.
inline Report run(const std::vector<Polyline> &sections, const std::vector<Polyline> &guides,
                  double tolerance, const std::string &unit, double display_scale) {
    return run(sections, guides, tolerance, unit, display_scale,
               [](std::size_t, std::size_t, PairMeasurement &) {});
}

} // namespace creo_mcp_loft_precheck

#endif // CREO_MCP_LOFT_PRECHECK_H
