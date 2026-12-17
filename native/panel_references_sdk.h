// panel_references_sdk.h — BUG-120/D2: the Toolkit half of panel_references.h.
//
// generic.cpp is the only compile unit that sees the Toolkit headers (worker.cpp
// includes it), so the adapter lives in a header included there instead of a new
// .cpp. It fills PanelCurveProbe with facts it reads and nothing else:
//
//   ProFeatureInit            — does this model still hold that feature id?
//   ProFeatureGeomitemVisit   — how many PRO_CURVE items does it own, and is our id
//                               one of them (the same visit blend_create.cpp uses)?
//   ProCurveInit              — the curve handle for that id
//   ProCurveTypeGet           — ProEnttype; PRO_ENT_CMP_CRV marks a composite curve
//   ProCurveLengthEval        — the length; the SDK documents it as unavailable for
//                               composite curves, which the composite check rules out
//                               first
//
// Openness is *passed in*, never assumed here. This build has no verified way to
// read whether a standalone curve is closed, and guessing "open" from a successful
// length evaluation is the assumption BUG-120 exists to avoid. A caller that has
// real proof supplies it; until then the probe says Unknown and the rules refuse
// the reference with PANEL_CURVE_OPENNESS_UNVERIFIED.
//
// Nothing here is verified on a running Creo in this change: the adapter compiles
// against the installed SDK and its reference rules are proven offline, which is a
// different claim from "the enumeration works on the target host" (D6).
#ifndef CREO_MCP_PANEL_REFERENCES_SDK_H
#define CREO_MCP_PANEL_REFERENCES_SDK_H

#include "panel_references.h"

namespace creo_mcp_panel_ref {

//: Visit context for ProFeatureGeomitemVisit. Counts every PRO_CURVE item and
//: records whether the wanted id is among them, which distinguishes "this feature
//: owns no curve at all" from "the id belongs to another owner".
struct PanelCurveVisit {
    int count = 0;
    int wanted = 0;
    bool found = false;
    std::vector<int> ids;
};

inline ProError panel_curve_visit(ProGeomitem *item, ProError status, ProAppData data) {
    if (status == PRO_TK_NO_ERROR && item && data) {
        PanelCurveVisit *visit = static_cast<PanelCurveVisit *>(data);
        ++visit->count;
        visit->ids.push_back(item->id);
        if (item->id == visit->wanted)
            visit->found = true;
    }
    return PRO_TK_NO_ERROR;
}

//: Read one curve under one feature. ``openness`` is the caller's proof, not ours.
inline PanelCurveProbe panel_probe_curve(ProSolid model, const PanelCurveRequest &want,
                                         PanelCurveOpenness openness) {
    PanelCurveProbe probe;
    probe.feature_id = want.feature_id;
    probe.curve_id = want.curve_id;
    probe.openness = openness;

    ProFeature feature;
    if (ProFeatureInit(model, want.feature_id, &feature) != PRO_TK_NO_ERROR) {
        probe.api_error = "ProFeatureInit:" + std::to_string((int)PRO_TK_E_NOT_FOUND);
        return probe;
    }
    probe.feature_found = true;

    PanelCurveVisit visit;
    visit.wanted = want.curve_id;
    ProError visited =
        ProFeatureGeomitemVisit(&feature, PRO_CURVE, panel_curve_visit, nullptr, &visit);
    if (visited != PRO_TK_NO_ERROR) {
        probe.api_error = "ProFeatureGeomitemVisit:" + std::to_string((int)visited);
        return probe;
    }
    probe.curves_in_feature = visit.count;
    // BUG-120/T2-B (live Creo 10, 2026-11-18): one sketch line answers two curve
    // items - a single-member composite (ProCurveTypeGet type 41) and the line
    // itself (type 2), with the same length. A caller that names only the feature
    // gets the unique non-composite curve; several candidates are refused as
    // ambiguous instead of being picked by id order, and the composite is never
    // silently selected as "the curve".
    int curve_id = want.curve_id;
    if (curve_id == 0) {
        int candidate = 0, candidates = 0;
        for (int each_id : visit.ids) {
            ProCurve each;
            if (ProCurveInit(model, each_id, &each) != PRO_TK_NO_ERROR)
                continue;
            ProEnttype each_type = PRO_ENT_NONE;
            if (ProCurveTypeGet(each, &each_type) != PRO_TK_NO_ERROR)
                continue;
            if (each_type == PRO_ENT_CMP_CRV)
                continue;
            candidate = each_id;
            ++candidates;
        }
        if (candidates != 1) {
            probe.api_error =
                candidates ? "PANEL_CURVE_AMBIGUOUS" : "PANEL_CURVE_NONE_NON_COMPOSITE";
            return probe;
        }
        curve_id = candidate;
        visit.found = true;
    }
    probe.curve_id = curve_id;
    probe.curve_found = visit.found;
    if (!visit.found)
        return probe;

    ProCurve curve;
    if (ProCurveInit(model, curve_id, &curve) != PRO_TK_NO_ERROR) {
        probe.api_error = "ProCurveInit:" + std::to_string((int)PRO_TK_E_NOT_FOUND);
        return probe;
    }
    ProEnttype curve_type = PRO_ENT_NONE;
    if (ProCurveTypeGet(curve, &curve_type) != PRO_TK_NO_ERROR) {
        probe.api_error = "ProCurveTypeGet";
        return probe;
    }
    probe.type_known = true;
    probe.ent_type = (int)curve_type;
    probe.composite = curve_type == PRO_ENT_CMP_CRV;

    double length = 0.0;
    if (ProCurveLengthEval(curve, &length) == PRO_TK_NO_ERROR) {
        probe.length_known = true;
        probe.length_mm = length;
    }
    return probe;
}

//: Visit context for PRO_POINT. A convergence end needs exactly one point under
//: the label; zero or several are refused instead of picked by id order.
struct PanelPointVisit {
    int count = 0;
    int id = 0;
    std::vector<int> ids;
};

inline ProError panel_point_visit(ProGeomitem *item, ProError status, ProAppData data) {
    if (status == PRO_TK_NO_ERROR && item && data) {
        PanelPointVisit *visit = static_cast<PanelPointVisit *>(data);
        ++visit->count;
        visit->ids.push_back(item->id);
        if (visit->count == 1)
            visit->id = item->id;
    }
    return PRO_TK_NO_ERROR;
}

//: Read the single datum point a point label owns. The feature type is checked
//: first so a sketch that happens to contain a point is not mistaken for the
//: datum point feature the caller named.
inline PanelCurveProbe panel_probe_point(ProSolid model, const PanelCurveRequest &want) {
    PanelCurveProbe probe;
    probe.feature_id = want.feature_id;

    ProFeature feature;
    if (ProFeatureInit(model, want.feature_id, &feature) != PRO_TK_NO_ERROR) {
        probe.api_error = "ProFeatureInit:" + std::to_string((int)PRO_TK_E_NOT_FOUND);
        return probe;
    }
    probe.feature_found = true;

    ProFeattype type = {};
    if (ProFeatureTypeGet(&feature, &type) != PRO_TK_NO_ERROR) {
        probe.api_error = "ProFeatureTypeGet";
        return probe;
    }
    if (type != PRO_FEAT_DATUM_POINT) {
        probe.api_error = "PANEL_POINT_FEATURE_TYPE";
        return probe;
    }

    PanelPointVisit visit;
    const ProError visited =
        ProFeatureGeomitemVisit(&feature, PRO_POINT, panel_point_visit, nullptr, &visit);
    if (visited != PRO_TK_NO_ERROR) {
        probe.api_error = "ProFeatureGeomitemVisit:" + std::to_string((int)visited);
        return probe;
    }
    if (visit.count != 1) {
        probe.api_error = visit.count ? "PANEL_POINT_AMBIGUOUS" : "PANEL_POINT_NONE";
        return probe;
    }
    probe.point_found = true;
    probe.point_id = visit.id;

    ProPoint point;
    if (ProPointInit(model, visit.id, &point) != PRO_TK_NO_ERROR) {
        probe.api_error = "ProPointInit:" + std::to_string((int)PRO_TK_E_NOT_FOUND);
        probe.point_found = false;
    }
    return probe;
}

//: Resolve every requested section against the live model. The table is only bound
//: when every reference validated with the openness proof the caller supplied, so a
//: partially resolved plan can never reach a selection loop.
struct PanelResolution {
    PanelReferenceTable table;
    std::vector<PanelCurveReceipt> receipts;
    bool ok = false;
    std::string code;
};

inline PanelResolution resolve_panel_sections(ProSolid model, const std::string &model_name,
                                              const std::string &model_id,
                                              const std::vector<PanelCurveRequest> &sections,
                                              PanelCurveOpenness openness) {
    PanelResolution resolution;
    const std::string section_code = check_sections(sections);
    if (!section_code.empty()) {
        resolution.code = section_code;
        return resolution;
    }
    resolution.table.model_name = model_name;
    resolution.table.model_id = model_id;
    for (const PanelCurveRequest &want : sections) {
        const PanelCurveProbe probe =
            want.point ? panel_probe_point(model, want) : panel_probe_curve(model, want, openness);
        const PanelCurveReceipt receipt = validate(want, probe);
        resolution.receipts.push_back(receipt);
        if (!receipt.ok) {
            if (resolution.code.empty())
                resolution.code = receipt.code;
            continue;
        }
        PanelCurveRef ref;
        ref.label = want.label;
        ref.owner_name = want.owner_name;
        ref.feature_id = want.feature_id;
        ref.curve_id = probe.curve_id;
        ref.curve_type = probe.ent_type;
        ref.length_mm = probe.length_mm;
        ref.point = want.point;
        ref.point_id = probe.point_id;
        resolution.table.refs.push_back(ref);
    }
    // All or nothing: a plan with one unproven section must not select the rest.
    resolution.ok = resolution.code.empty() && resolution.table.refs.size() == sections.size();
    if (!resolution.ok && resolution.code.empty())
        resolution.code = "PANEL_REFERENCE_INCOMPLETE";
    if (!resolution.ok)
        resolution.table.refs.clear();
    return resolution;
}

} // namespace creo_mcp_panel_ref

#endif // CREO_MCP_PANEL_REFERENCES_SDK_H
