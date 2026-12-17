// loft_precheck_sdk.h — FEAT-101 step 3A: the Toolkit adapter of loft_precheck.h
// shared by both surface_loft routes.
//
// Both routes resolve their sections and guides before a feature exists; this
// header samples the resolved curves (ProCurveXyzdataEval) or edges
// (ProEdgeXyzdataEval) into polylines, runs the pure mesh rules, re-measures
// every zero-hit pair with the panel_fit minimiser (a guide grazing a section
// end is one crossing, not a miss) and publishes the decision as the
// operation's `precheck` block. When the mesh blocks, the caller stages the
// block and throws SURFACE_LOFT_PRECHECK_REJECTED before any dialog opens.
// Generic.cpp is the only translation unit with the Toolkit headers, so this
// header rides there, ahead of surface_loft.cpp.
#ifndef CREO_MCP_LOFT_PRECHECK_SDK_H
#define CREO_MCP_LOFT_PRECHECK_SDK_H

#include <map>

#include "loft_precheck.h"
#include "panel_fit.h"

namespace creo_mcp_loft_precheck_sdk {

using Point = std::array<double, 3>;

//: One resolved input. ``request_index`` is the 0-based position in the
//: request's own section or guide list, so a point section keeps its slot and
//: every number the report prints matches the caller's list.
struct Slot {
    std::string role;  // "section" or "guide"
    std::string label; // the request spelling, shown in the finding
    std::size_t request_index = 0;
    int feature_id = 0;
    int curve_id = 0; // PRO_CURVE geometry id; 0 for an edge
    int edge_id = 0;  // PRO_EDGE id; 0 for a curve
    //: The route already knows the profile is closed (a two-curve sketch
    //: profile): reported as closed_unchecked, never judged.
    bool closed_profile = false;
    std::string source; // sketch | curve | edge
};

struct Options {
    double tolerance_mm = creo_mcp_panel_fit::DEFAULT_TOLERANCE_MM;
    int section_samples = creo_mcp_panel_fit::COARSE_SECTION_SAMPLES;
    int guide_samples = creo_mcp_panel_fit::COARSE_GUIDE_SAMPLES;
    //: native length unit -> mm (length_scale_to_mm); 0 when the model's unit
    //: could not be queried, in which case native values are published as-is.
    double scale_to_mm = 0.0;
};

//: The handle behind a slot, resolved once per run.
struct Resolved {
    Slot slot;
    ProCurve curve = nullptr;
    ProEdge edge = nullptr;
    int init_code = 0;
    std::string init_call;
};

inline Resolved resolve(const Slot &slot, ProSolid model) {
    Resolved item;
    item.slot = slot;
    if (slot.edge_id) {
        item.init_call = "ProEdgeInit";
        item.init_code = (int)ProEdgeInit(model, slot.edge_id, &item.edge);
    } else {
        item.init_call = "ProCurveInit";
        item.init_code = (int)ProCurveInit(model, slot.curve_id, &item.curve);
    }
    return item;
}

//: One evaluation; ``code`` receives the raw ProError on failure.
inline bool evaluate(const Resolved &item, double t, Point &point, int &code) {
    ProVector xyz{};
    if (item.edge) {
        ProVector d1{}, d2{}, direction{};
        code = (int)ProEdgeXyzdataEval(item.edge, t, xyz, d1, d2, direction);
    } else {
        code = (int)ProCurveXyzdataEval(item.curve, t, xyz, nullptr, nullptr);
    }
    if (code != PRO_TK_NO_ERROR)
        return false;
    point = {xyz[0], xyz[1], xyz[2]};
    return true;
}

//: Sample a resolved slot into a polyline. A failed init or evaluation leaves
//: the polyline unsampled with the raw code, so its pairs become unverified.
//: Sampled endpoints within tolerance (or a known closed profile) mark the
//: curve closed: its pairs are reported, never judged.
inline creo_mcp_loft_precheck::Polyline sample(const Resolved &item, int samples,
                                              double tolerance_native) {
    namespace core = creo_mcp_loft_precheck;
    core::Polyline line;
    line.role = item.slot.role;
    line.label = item.slot.label;
    line.curve_id = item.slot.curve_id;
    line.feature_id = item.slot.feature_id;
    line.request_index = item.slot.request_index;
    if (item.init_code != PRO_TK_NO_ERROR) {
        line.raw_code = item.init_code;
        line.unverified_reason = item.init_call + " returned " + std::to_string(item.init_code);
        return line;
    }
    const std::string call = item.edge ? "ProEdgeXyzdataEval" : "ProCurveXyzdataEval";
    const int count = std::max(samples, 2);
    line.points.reserve((size_t)count);
    for (int step = 0; step < count; ++step) {
        const double t = (double)step / (double)(count - 1);
        Point point;
        int code = 0;
        if (!evaluate(item, t, point, code)) {
            line.points.clear();
            line.raw_code = code;
            line.unverified_reason =
                call + " returned " + std::to_string(code) + " at t=" + core::format_fixed(t, 4);
            return line;
        }
        line.points.push_back(point);
    }
    core::set_uniform_parameters(line);
    if (item.slot.closed_profile) {
        line.closed = true;
        line.closed_reason = "two-curve closed sketch profile";
    } else if (core::distance3(line.points.front(), line.points.back()) <= tolerance_native) {
        line.closed = true;
        line.closed_reason = "sampled endpoints coincide within tolerance";
    }
    return line;
}

//: Run the precheck and build the `precheck` block. ``rejection`` receives the
//: error text when the mesh blocks (empty otherwise); ``no_effect`` states what
//: the route guarantees at this point.
inline J run(const std::vector<Slot> &slots, const Options &options, ProSolid model,
             const std::string &no_effect, std::string &rejection) {
    namespace core = creo_mcp_loft_precheck;
    namespace fit = creo_mcp_panel_fit;
    const bool scale_known = options.scale_to_mm > 0.0;
    const double display_scale = scale_known ? options.scale_to_mm : 1.0;
    const std::string unit = scale_known ? "mm" : "native";
    const double tolerance_native =
        scale_known ? options.tolerance_mm / options.scale_to_mm : options.tolerance_mm;
    std::vector<Resolved> section_items, guide_items;
    for (const Slot &slot : slots)
        (slot.role == "guide" ? guide_items : section_items).push_back(resolve(slot, model));

    const auto describe_slot = [](const Slot &slot) {
        return J{{"role", slot.role},
                 {"label", slot.label},
                 {"feature_id", slot.feature_id},
                 {"curve_id", slot.curve_id ? J(slot.curve_id) : J(nullptr)},
                 {"edge_id", slot.edge_id ? J(slot.edge_id) : J(nullptr)},
                 {"source", slot.source}};
    };
    const auto numbers_json = [](const std::vector<int> &values) {
        J items = J::array();
        for (int value : values)
            items.push_back(value);
        return items;
    };
    const auto doubles_json = [](const std::vector<double> &values) {
        J items = J::array();
        for (double value : values)
            items.push_back(value);
        return items;
    };
    const auto unchecked_json = [](const std::vector<core::Unchecked> &items) {
        J array = J::array();
        for (const core::Unchecked &item : items)
            array.push_back({{"role", item.role},
                             {"index", (int)item.index},
                             {"number", item.number},
                             {"label", item.label},
                             {"curve_id", item.curve_id},
                             {"feature_id", item.feature_id},
                             {"reason", item.reason},
                             {"raw_code", item.raw_code}});
        return array;
    };
    J block = {
        {"contract", "loft-precheck-v1"},
        {"method",
         "ProCurveXyzdataEval / ProEdgeXyzdataEval polylines; every segment pair within "
         "tolerance is one crossing, adjacent hits merge; a zero-hit pair is re-measured by "
         "the panel_fit minimiser and counts once when it grazes within tolerance"},
        {"tolerance_mm", options.tolerance_mm},
        {"tolerance_native", tolerance_native},
        {"unit_scale_to_mm", scale_known ? J(options.scale_to_mm) : J(nullptr)},
        {"samples", {{"section", options.section_samples}, {"guide", options.guide_samples}}},
        {"status", "skipped"},
        {"blocking", false}};
    if (guide_items.empty()) {
        block["reason"] =
            "no guide in the request: a first-direction-only blend has no section/guide mesh";
        return block;
    }
    block["status"] = "checked";

    std::vector<core::Polyline> sections, guides;
    std::map<std::size_t, std::size_t> section_at, guide_at; // request_index -> vector index
    for (std::size_t i = 0; i < section_items.size(); ++i) {
        sections.push_back(sample(section_items[i], options.section_samples, tolerance_native));
        section_at[section_items[i].slot.request_index] = i;
    }
    for (std::size_t i = 0; i < guide_items.size(); ++i) {
        guides.push_back(sample(guide_items[i], options.guide_samples, tolerance_native));
        guide_at[guide_items[i].slot.request_index] = i;
    }

    // The refinement hook: a pair the polyline saw as a miss is re-measured on
    // the true curves. A smaller minimum tightens the "missed by" value; a
    // minimum inside tolerance becomes one grazing crossing.
    std::vector<fit::FitCurve> fit_sections, fit_guides;
    for (std::size_t i = 0; i < section_items.size(); ++i) {
        fit::FitCurve entry;
        entry.role = "section";
        entry.label = sections[i].label;
        entry.feature_id = sections[i].feature_id;
        entry.curve_id = sections[i].curve_id;
        entry.user_data = &section_items[i];
        fit_sections.push_back(entry);
    }
    for (std::size_t i = 0; i < guide_items.size(); ++i) {
        fit::FitCurve entry;
        entry.role = "guide";
        entry.label = guides[i].label;
        entry.feature_id = guides[i].feature_id;
        entry.curve_id = guides[i].curve_id;
        entry.user_data = &guide_items[i];
        fit_guides.push_back(entry);
    }
    auto eval = [](const fit::FitCurve &curve, double t, Point &point) -> bool {
        int code = 0;
        return evaluate(*static_cast<const Resolved *>(curve.user_data), t, point, code);
    };
    auto refine = [&](std::size_t g, std::size_t s, core::PairMeasurement &measurement) {
        if (!measurement.measured || !measurement.hits.empty())
            return;
        const fit::FitPair pair =
            fit::analyse_pair(fit_sections[s], fit_guides[g], s, g, eval, tolerance_native, 0, 0);
        if (!pair.measured || !(pair.min_distance < measurement.min_distance))
            return;
        measurement.min_distance = pair.min_distance;
        measurement.min_guide_t = pair.guide_t;
        measurement.min_section_t = pair.section_t;
        measurement.min_guide_point = pair.guide_point;
        measurement.min_section_point = pair.section_point;
        if (pair.min_distance <= tolerance_native) {
            core::Crossing crossing;
            crossing.guide_t = pair.guide_t;
            crossing.section_t = pair.section_t;
            crossing.guide_point = pair.guide_point;
            crossing.section_point = pair.section_point;
            crossing.distance = pair.min_distance;
            crossing.grazing = true;
            measurement.hits.push_back(crossing);
        }
    };
    const core::Report report =
        core::run(sections, guides, tolerance_native, unit, display_scale, refine);

    auto mm = [&](double native) -> J {
        return scale_known ? J(native * options.scale_to_mm) : J(nullptr);
    };
    auto point_mm = [&](const Point &point) -> J {
        if (!scale_known)
            return nullptr;
        return J::array({point[0] * options.scale_to_mm, point[1] * options.scale_to_mm,
                         point[2] * options.scale_to_mm});
    };
    J pairs = J::array();
    for (std::size_t g = 0; g < guides.size(); ++g) {
        for (std::size_t s = 0; s < sections.size(); ++s) {
            const core::PairMeasurement &pair = report.pairs[g * sections.size() + s];
            const core::PairKind kind = report.pair_kinds[g][s];
            J hits = J::array();
            for (const core::Crossing &hit : pair.hits)
                hits.push_back({{"guide_t", hit.guide_t},
                                {"section_t", hit.section_t},
                                {"distance_mm", mm(hit.distance)},
                                {"guide_point_mm", point_mm(hit.guide_point)},
                                {"section_point_mm", point_mm(hit.section_point)},
                                {"grazing", hit.grazing}});
            pairs.push_back({{"guide_index", (int)pair.guide_index},
                             {"guide_number", (int)pair.guide_index + 1},
                             {"section_index", (int)pair.section_index},
                             {"section_number", (int)pair.section_index + 1},
                             {"guide", describe_slot(guide_items[g].slot)},
                             {"section", describe_slot(section_items[s].slot)},
                             {"kind", core::pair_kind_name(kind)},
                             {"measured", pair.measured},
                             {"crossings", (int)pair.hits.size()},
                             {"min_gap_mm", pair.measured ? mm(pair.min_distance) : J(nullptr)},
                             {"min_gap_native", pair.measured ? J(pair.min_distance) : J(nullptr)},
                             {"min_guide_t", pair.measured ? J(pair.min_guide_t) : J(nullptr)},
                             {"min_section_t", pair.measured ? J(pair.min_section_t) : J(nullptr)},
                             {"hits", hits}});
        }
    }
    J orders = J::array();
    for (const core::OrderReport &order : report.orders) {
        const Resolved &item = guide_items[guide_at.at(order.guide_index)];
        orders.push_back({{"guide_index", (int)order.guide_index},
                          {"guide_number", order.guide_number},
                          {"guide", describe_slot(item.slot)},
                          {"available", order.available},
                          {"consistent", order.consistent},
                          {"direction", order.direction},
                          {"guide_parameters", doubles_json(order.guide_parameters)},
                          {"section_numbers", numbers_json(order.section_numbers)},
                          {"section_order", numbers_json(order.section_order)},
                          {"reason", order.reason.empty() ? J(nullptr) : J(order.reason)}});
    }
    J findings = J::array();
    std::string joined;
    for (const core::Finding &finding : report.findings) {
        if (!joined.empty())
            joined += "; ";
        joined += finding.message;
        findings.push_back(
            {{"kind", finding.kind},
             {"blocking", finding.blocking},
             {"role", finding.role},
             {"guide_index", (int)finding.guide_index},
             {"guide_number", finding.guide_number},
             {"guide_label", finding.guide_label},
             {"section_index", finding.section_number ? J((int)finding.section_index) : J(nullptr)},
             {"section_number", finding.section_number ? J(finding.section_number) : J(nullptr)},
             {"section_label", finding.section_label},
             {"curve_id", finding.curve_id},
             {"feature_id", finding.feature_id},
             {"crossings", finding.crossings},
             {"min_gap_mm",
              std::isfinite(finding.min_distance) ? mm(finding.min_distance) : J(nullptr)},
             {"guide_t", doubles_json(finding.guide_t)},
             {"section_t", doubles_json(finding.section_t)},
             {"direction", finding.direction},
             {"section_order", numbers_json(finding.section_order)},
             {"reference_guide_numbers", numbers_json(finding.reference_guide_numbers)},
             {"message", finding.message}});
    }
    J reverse = J::array();
    for (std::size_t index : report.suggested_reverse) {
        const Resolved &item = guide_items[guide_at.at(index)];
        reverse.push_back({{"index", (int)index},
                           {"number", (int)index + 1},
                           {"guide", describe_slot(item.slot)}});
    }
    block["summary"] = {{"sections", (int)sections.size()},
                        {"guides", (int)guides.size()},
                        {"pairs", (int)report.pairs.size()},
                        {"ok_pairs", (int)report.ok_pairs},
                        {"missed_pairs", (int)report.missed_pairs},
                        {"multi_crossing_pairs", (int)report.multi_pairs},
                        {"closed_unchecked_pairs", (int)report.unchecked_pairs},
                        {"unverified_pairs", (int)report.unverified_pairs},
                        {"findings", (int)report.findings.size()},
                        {"suggested_reverse", (int)report.suggested_reverse.size()}};
    block["pairs"] = pairs;
    block["orders"] = orders;
    block["findings"] = findings;
    block["suggested_reverse"] = reverse;
    block["closed_unchecked"] = unchecked_json(report.closed_unchecked);
    block["unverified"] = unchecked_json(report.unverified);
    block["blocking"] = report.blocking;
    if (report.blocking) {
        //: FEAT-101 3B: ``reversed`` is never part of this list - the core marks it
        //: as a report because the kernel aligns an opposed guide by itself.
        block["blocking_reason"] =
            "missed / multi_crossing / mixed findings block before the feature exists; "
            "reversed, closed_unchecked and unverified entries are reported only";
        rejection = joined +
                    "; fix the named curve (redraw the guide so it crosses every section once) "
                    "and resubmit; " +
                    no_effect;
    }
    return block;
}

} // namespace creo_mcp_loft_precheck_sdk

#endif // CREO_MCP_LOFT_PRECHECK_SDK_H
