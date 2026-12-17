#include "pch.h"
#include "generic_api.h"
#include "inspection_units.h"
#include "assembly_units.h"
#include "surface_measure.h"
#include "quilt_query.h"
// quilt_merge.cpp — FEAT-039/S03 join of two quilts, plus the FEAT-102 step 3b
// intersect mode that names each quilt's kept part with a reference point.
//
// Tree source: ProMerge.h §(1) "Feature element tree" of the current (array)
// surface merge, which is fully documented by the local SDK:
//
//   PRO_E_FEATURE_TREE
//    ├ PRO_E_FEATURE_TYPE      = PRO_FEAT_DATUM_QUILT
//    ├ PRO_E_SRF_MRG_QUILT_ARR (array, at least two members)
//    │   └ PRO_E_SRF_MRG_QUILT_CMPD
//    │       ├ PRO_E_SRF_MRG_QUILT_REF  (PRO_QUILT selection, mandatory)
//    │       └ PRO_E_SRF_MRG_QUILT_SIDE (ProSrfMrgQltSide, optional)
//    ├ PRO_E_SRF_MRG_TYPE      = ProSrfMrgType (default INTERSECT)
//    └ PRO_E_STD_FEATURE_NAME
//
// The first release joins exactly two quilts. ProMerge.h Note-3 documents
// INTERSECT as the default, so JOIN is written explicitly. No tolerance and no
// gap measurement are offered: an unproved tolerance would be silently
// ignored, and closure is reported only from the real volume probe.
//
// FEAT-102 step 3b (live 2026-11-30): the intersect mode keeps its schema and
// receipt shape, but this Creo cannot give it a result that can be measured and
// verified, so it refuses before creating anything. The documented INTERSECT
// tree accepts the feature and then owns four trimmed surfaces in no quilt that
// answer neither ProContourAreaEval nor tessellation; trimming each quilt in
// turn cannot replace it either, because the second cut's knife is the first
// quilt already trimmed at the cut line and the kernel refuses that knife with
// -1. The refusal carries both input areas and each point's projection instead
// of a claim about a region nobody could measure.
#include <ProMerge.h>
#include <vector>

// ProMerge.h documents two trees. The flat legacy tree
// (PRO_E_SRF_MRG_PRNT_QLT / PRO_E_SRF_MRG_ADTL_QLT) is rejected by
// ProFeatureWithoptionsCreate with -1 on this machine, so the array tree is the
// only usable form. It creates an ACTIVE feature that owns four PRO_SURFACE
// items and no quilt until the solid is regenerated, which is why the flow
// below forces a full regenerate before it looks for the result quilt.
static ProElempath quilt_merge_array_path(int element_id) {
    ProElempathItem item = {};
    item.type = PRO_ELEM_PATH_ITEM_TYPE_ID;
    item.path_item.elem_id = (ProElemId)element_id;
    ProElempath path = nullptr;
    CK(ProElempathAlloc(&path));
    CK(ProElempathDataSet(path, &item, 1));
    return path;
}

static ProElement quilt_merge_member(ProSelection quilt) {
    ProElement member = node(nullptr, PRO_E_SRF_MRG_QUILT_CMPD);
    ref(member, PRO_E_SRF_MRG_QUILT_REF, quilt);
    integer(member, PRO_E_SRF_MRG_QUILT_SIDE, PRO_SRF_MRG_QLT_SIDE_1);
    return member;
}

// The documented two-quilt JOIN (FEAT-039/S03). Returns the receipt instead of
// staging it, so the intersect mode can amend it and stage one final receipt.
static J quilt_merge_join_details(const J &op) {
    auto units = inspect_length_units(board);
    auto scale = length_scale_to_mm(board, units);

    // Two type-explicit, distinct quilts (the schema refuses anything else).
    ProSelection first = resolve_quilt_reference(op.at("target"), (ProSolid)board, units, scale);
    ProSelection second = resolve_quilt_reference(op.at("tool"), (ProSolid)board, units, scale);
    int first_id = quilt_selection_id(first);
    int second_id = quilt_selection_id(second);
    if (first_id == second_id)
        throw std::runtime_error("quilt_merge needs two distinct quilts; both references name " +
                                 std::to_string(first_id));

    // Input areas are measured before the merge consumes them. The target area
    // is kept on its own: a join may modify the target quilt in place instead
    // of creating a new quilt item (live 2026-11-08).
    MeasurementOutcome input_area;
    MeasurementOutcome target_before;
    {
        ProQuilt quilt = nullptr;
        ProQuilt other = nullptr;
        MeasurementOutcome a, b;
        if (!ProQuiltInit((ProSolid)board, first_id, &quilt))
            a = quilt_area_native(quilt);
        else
            a.reason = "target_quilt_init_failed";
        target_before = a;
        if (!ProQuiltInit((ProSolid)board, second_id, &other))
            b = quilt_area_native(other);
        else
            b.reason = "tool_quilt_init_failed";
        if (a.available && b.available) {
            input_area.available = true;
            input_area.value = a.value + b.value;
        } else {
            input_area.reason = !a.available ? a.reason : b.reason;
            input_area.query_code = !a.available ? a.query_code : b.query_code;
        }
    }

    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_DATUM_QUILT);
    integer(root, PRO_E_SRF_MRG_TYPE, PRO_SRF_MRG_JOIN);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op["label"]).c_str());
    node(root, PRO_E_SRF_MRG_QUILT_ARR);
    ProElement *members = nullptr;
    CK(ProArrayAlloc(2, sizeof(ProElement), 1, (ProArray *)&members));
    members[0] = quilt_merge_member(first);
    members[1] = quilt_merge_member(second);
    ProElempath array_path = quilt_merge_array_path(PRO_E_SRF_MRG_QUILT_ARR);
    CK(ProElementArraySet(root, array_path, members));
    CK(ProElempathFree(&array_path));
    ProArrayFree((ProArray *)&members);
    // FEAT-039 / 2026-11-10 0.19.3 feedback (B-P15): a refused join answered with
    // a bare Toolkit code, so a coplanar-adjacent failure looked identical to a
    // bad reference. Report the pair that was actually submitted, including the
    // areas already measured above, and name the JOIN contact requirement.
    ProFeature feature;
    try {
        feature = create(root);
    } catch (const std::exception &error) {
        ProElementFree(&root);
        ProSelectionFree(&first);
        ProSelectionFree(&second);
        std::string context = "quilt_merge (JOIN) was refused: " + std::string(error.what()) +
                              "; target quilt " + std::to_string(first_id) + ", tool quilt " +
                              std::to_string(second_id);
        if (target_before.available && scale.known)
            context += ", target area " +
                       std::to_string(target_before.value * scale.scale * scale.scale) + " mm2";
        if (input_area.available && scale.known)
            context += ", combined input area " +
                       std::to_string(input_area.value * scale.scale * scale.scale) + " mm2";
        context +=
            ". JOIN only accepts two quilts that really touch or overlap along a shared "
            "boundary; measure the pair with surface_group_measure before retrying, and note "
            "that a coplanar-adjacent pair can fail here even when the same merge succeeds in a "
            "clean model";
        throw std::runtime_error(context);
    }
    ProElementFree(&root);
    ProSelectionFree(&first);
    ProSelectionFree(&second);

    // A forced full regenerate does not change the outcome: the feature stays
    // ACTIVE and still owns only surface items (live 2026-11-04), so no extra
    // regenerate is issued here.

    ProFeatStatus status;
    CK(ProFeatureStatusGet(&feature, &status));

    // The merge owns the resulting quilt; zero or several is not a result we
    // can hand to thicken or report on.
    J ids = J::array();
    // A trim re-trims its target and answers -4 here (live 2026-11-04); a merge
    // owns a new quilt in this release, so a failed visit is reported instead of
    // being raised as a raw Toolkit error.
    ProError result_visit =
        ProFeatureGeomitemVisit(&feature, PRO_QUILT, collect_geom_ids, nullptr, &ids);
    // Live 2026-11-04: the join feature regenerates ACTIVE but reports no quilt
    // item, so the diagnostic has to distinguish "quilt type filter wrong" from
    // "the feature really owns nothing" - surface items are counted as well.
    J surface_ids = J::array();
    ProError surface_visit =
        ProFeatureGeomitemVisit(&feature, PRO_SURFACE, collect_geom_ids, nullptr, &surface_ids);
    int result_id = -1;
    const char *result_source = nullptr;
    if (result_visit == PRO_TK_NO_ERROR && ids.size() == 1) {
        result_id = ids[0]["id"];
        result_source = "feature_quilt_geomitem";
    } else if (!surface_ids.empty() &&
               !feature_member_surface_quilt((ProSolid)board, surface_ids, result_id)) {
        // Live 2026-11-08: an accepted merge feature owns its member surfaces
        // instead of a PRO_QUILT geomitem (-4). The result quilt is still
        // resolvable from those surfaces when the kernel keeps them in one.
        result_source = "member_surface_quilt";
    } else if (target_before.available) {
        // Otherwise the join may have merged the tool into the target quilt in
        // place: the target's measured area then grows past its own pre-merge
        // area. A silent no-op keeps the area unchanged and stays a failure.
        ProQuilt retrimmed = nullptr;
        if (!ProQuiltInit((ProSolid)board, first_id, &retrimmed)) {
            MeasurementOutcome after = quilt_area_native(retrimmed);
            if (after.available && after.value > target_before.value + 1e-6) {
                result_id = first_id;
                result_source = "retrimmed_target_quilt";
            }
        }
    }
    MeasurementOutcome area;
    MeasurementOutcome closed;
    RegionGeometry geometry;
    if (result_id < 0) {
        area.reason = result_visit != PRO_TK_NO_ERROR
                          ? "result_quilt_visit_failed"
                          : (ids.size() > 1 ? "result_quilt_ambiguous" : "result_quilt_missing");
        closed.reason = area.reason;
    } else {
        ProQuilt result = nullptr;
        if (ProQuiltInit((ProSolid)board, result_id, &result)) {
            area.reason = "result_quilt_init_failed";
            closed.reason = area.reason;
        } else {
            area = quilt_area_native(result);
            closed = quilt_closed_native(result);
            geometry = quilt_region_geometry(result);
        }
    }

    J details = area_fields_json(input_area, units, scale, "input_area_mm2", "input_area_status");
    J merged = area_fields_json(area, units, scale, "area_mm2", "area_status");
    for (auto it = merged.begin(); it != merged.end(); ++it)
        details[it.key()] = it.value();
    bool is_open = quilt_closed_is_open(closed);
    details["result_quilt_id"] = result_id < 0 ? J(nullptr) : J(result_id);
    details["result_quilt_source"] = result_source ? J(result_source) : J(nullptr);
    details["result_quilt_visit_code"] = (int)result_visit;
    details["result_region"] = "quilt";
    details["bbox_mm"] = region_bbox_json(geometry, scale);
    details["bbox_status"] = region_status_json(geometry, units, scale);
    // Branch-by-branch: a bool/nullptr ternary folds into nullptr on MSVC and
    // reports null for an open quilt (live 2026-11-04 on the quilts section).
    J closed_json = nullptr;
    if (closed.available)
        closed_json = true;
    else if (is_open)
        closed_json = false;
    details["closed"] = closed_json;
    details["closed_status"] = measurement_status_json(closed, units, scale);
    details["merge_type"] = "join";
    details["merge_tree"] = "array";
    details["feature_status"] = (int)status;
    details["feature_id"] = (int)feature.id;
    details["quilt_item_ids"] = ids;
    details["surface_item_ids"] = surface_ids;
    details["surface_visit_code"] = (int)surface_visit;
    details["inputs"] = {{"target_quilt_id", first_id}, {"tool_quilt_id", second_id}};
    // DEV-077/R04: name which inputs the merge consumed instead of leaving the
    // caller to infer it from a disappearing item. A JOIN always consumes the
    // tool; the target is consumed unless the kernel grew it in place.
    J consumed = J::array();
    consumed.push_back(second_id);
    if (result_id >= 0 && result_source && std::string(result_source) != "retrimmed_target_quilt")
        consumed.push_back(first_id);
    details["consumed_quilt_ids"] = consumed;
    details["merged_surface_ids"] = surface_ids;
    remember(op, feature, {{"quilt_id", result_id}});
    // Staged before the throws so a refused merge still ships its diagnosis
    // (the same contract as the other surface operations).
    stage_operation_result(details);

    if (status != PRO_FEAT_ACTIVE)
        throw std::runtime_error(
            "Surface merge regeneration failed; check that the two quilts share a boundary or "
            "intersect where the join expects them");
    if (result_id < 0)
        throw std::runtime_error("Surface merge produced no result quilt: the feature owns " +
                                 std::to_string((int)ids.size()) + " quilt geomitems (visit code " +
                                 std::to_string((int)result_visit) + ") and " +
                                 std::to_string((int)surface_ids.size()) +
                                 " surfaces, none of which reports an owning quilt");
    if (!area.available)
        throw std::runtime_error(std::string("Surface merge result is not measurable") +
                                 (area.reason ? ": " : "") + (area.reason ? area.reason : ""));
    return details;
}

// FEAT-102 step 3b: intersect mode refuses with the facts that blocked it.
// ProMerge.h documents the intersect merge type, and the tree would be built
// exactly as documented, but on Creo 10.0.0.0 (live 2026-11-30) an accepted
// INTERSECT merge owns four trimmed PRO_SURFACE items and no PRO_QUILT item even
// after a full regenerate, and those feature-owned surfaces answer neither
// ProContourAreaEval nor ProSurfaceAreaEval nor tessellation, so the retained
// region cannot be measured or verified - the receipt would be a claim, not an
// observation. Trimming each quilt in turn cannot replace it either: the
// second cut's knife is the first quilt already trimmed at the cut line, and
// the kernel refuses that knife with -1 (measured with
// tools/test_feat102_trim_keep_point.py, 2026-11-30). Both limits are reported
// with the measured input areas and the two point projections, and no feature
// is created, so the model is untouched and the job rolls back.
static void generic_quilt_merge_intersect(const J &op) {
    auto units = inspect_length_units(board);
    auto scale = length_scale_to_mm(board, units);
    ProSelection first = resolve_quilt_reference(op.at("target"), (ProSolid)board, units, scale);
    ProSelection second = resolve_quilt_reference(op.at("tool"), (ProSolid)board, units, scale);
    const int target_quilt_id = quilt_selection_id(first);
    const int tool_quilt_id = quilt_selection_id(second);
    ProSelectionFree(&first);
    ProSelectionFree(&second);

    MeasurementOutcome input_area;
    ProQuilt target_quilt = nullptr;
    ProQuilt tool_quilt = nullptr;
    MeasurementOutcome target_area;
    MeasurementOutcome tool_area;
    if (ProQuiltInit((ProSolid)board, target_quilt_id, &target_quilt))
        target_area.reason = "target_quilt_init_failed";
    else
        target_area = quilt_area_native(target_quilt);
    if (ProQuiltInit((ProSolid)board, tool_quilt_id, &tool_quilt))
        tool_area.reason = "tool_quilt_init_failed";
    else
        tool_area = quilt_area_native(tool_quilt);
    if (target_area.available && tool_area.available) {
        input_area.available = true;
        input_area.value = target_area.value + tool_area.value;
    } else {
        input_area.reason = !target_area.available ? target_area.reason : tool_area.reason;
        input_area.query_code =
            !target_area.available ? target_area.query_code : tool_area.query_code;
    }

    J members = J::array();
    const J *points[2] = {&op.at("target_keep_near_point"), &op.at("tool_keep_near_point")};
    const ProQuilt quilts[2] = {target_quilt, tool_quilt};
    const int quilt_ids[2] = {target_quilt_id, tool_quilt_id};
    const char *roles[2] = {"target", "tool"};
    for (int index = 0; index < 2; index++) {
        ProVector point = {(*points[index])[0].get<double>() / scale.scale,
                           (*points[index])[1].get<double>() / scale.scale,
                           (*points[index])[2].get<double>() / scale.scale};
        ProVector query = {point[0], point[1], point[2]};
        const KeepPointProjection projection =
            quilts[index] ? keep_point_project(quilts[index], (ProSolid)board, query)
                          : KeepPointProjection{};
        members.push_back(
            J{{"role", roles[index]},
              {"quilt_id", quilt_ids[index]},
              {"keep_near_point_mm", xyz_json(point, scale)},
              {"projection_mm",
               projection.available ? xyz_json(projection.point, scale) : J(nullptr)},
              {"projection_on_face", projection.on_face},
              {"area_mm2", index == 0
                               ? area_fields_json(target_area, units, scale, "value", "status")
                               : area_fields_json(tool_area, units, scale, "value", "status")}});
    }

    J details = area_fields_json(input_area, units, scale, "input_area_mm2", "input_area_status");
    details["merge_type"] = "intersect";
    details["intersect_blocked"] = true;
    details["intersect_block_reason"] = "kernel_intersect_result_unverifiable";
    details["members"] = members;
    details["inputs"] = {{"target_quilt_id", target_quilt_id}, {"tool_quilt_id", tool_quilt_id}};
    stage_operation_result(details);

    throw std::runtime_error(
        "quilt_merge mode='intersect' is not available on this Creo build: the documented "
        "INTERSECT tree builds a feature that owns trimmed surfaces but no quilt, and those "
        "surfaces answer neither ProContourAreaEval nor tessellation, so the retained region "
        "cannot be measured or verified; trimming each quilt in turn cannot replace it either, "
        "because the second cut's knife is the first quilt already trimmed at the cut line "
        "(kernel code -1). The input areas and both point projections are in the operation "
        "receipt. Use two surface_trim operations (each with its own keep_near_point), or trim "
        "the two quilts so they share a boundary and then JOIN them");
}

void generic_quilt_merge(const J &op) {
    if (op.value("mode", "join") == "intersect") {
        generic_quilt_merge_intersect(op);
        return;
    }
    quilt_merge_join_details(op);
}
