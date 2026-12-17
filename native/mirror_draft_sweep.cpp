// mirror_draft_sweep.cpp - mirror, draft and sweep.
// DEV-004 P3: one domain split out of advanced.cpp; shared symbols live in
// generic_internal.h.
#include "pch.h"
#include "generic_api.h"
#include "generic_internal.h"
#include "inspection_units.h"
#include "assembly_units.h"
#include "solid_bounds.h"
#include "axis_geometry.h"
#include "component_transform.h"
#include "assembly_pose.h"
#include "constraint_names.h"
#include "constraint_placement.h"
#include "constraint_compare.h"
#include "geometry_diagnostics.h"
#include "preview.h"
#include "appearance.h"
#include "flange_profile.h"
#include <ProCurve.h>
#include <iomanip>
#include <sstream>

// Native feature families added for version 0.21. Included after generic helpers.
J component_sources = J::object();
std::map<int, J> component_aliases_in_flight;
ProElement get_path(ProElement root, const J &ids) {
    std::vector<ProElempathItem> items;
    for (auto id : ids) {
        ProElempathItem i = {};
        i.type = PRO_ELEM_PATH_ITEM_TYPE_ID;
        i.path_item.elem_id = (ProElemId)id.get<int>();
        items.push_back(i);
    }
    ProElempath p;
    CK(ProElempathAlloc(&p));
    CK(ProElempathDataSet(p, items.data(), (int)items.size()));
    ProElement e;
    CK(ProElemtreeElementGet(root, p, &e));
    ProElempathFree(&p);
    return e;
}
static J sketch_curve_refs(const J &value) {
    if (value.is_array())
        return value;
    ProFeature f = feature(value);
    J ids = J::array();
    CK(ProFeatureGeomitemVisit(&f, PRO_CURVE, collect_geom_ids, nullptr, &ids));
    J refs = J::array();
    for (auto id : ids)
        refs.push_back({{"kind", "curve"}, {"id", id["id"]}});
    if (refs.empty())
        throw std::runtime_error("Selected sketch has no native trajectory curves");
    return refs;
}
// BUG-116 (0.19.3 feedback): a shared resolve() error named neither the
// parameter nor the value, so a draft with both surfaces[] and neutral_plane
// could only be diagnosed by replacing one reference at a time. Attribute the
// failure to the field that carried the reference.
static ProSelection resolve_field(const J &reference, const char *field) {
    try {
        return resolve(reference);
    } catch (const std::exception &error) {
        J value = reference;
        throw std::runtime_error(std::string("failed_reference field=") + field +
                                 " value=" + value.dump() + " detail=" + error.what());
    }
}
void surface_collection(ProElement element, const J &refs) {
    ProCollection coll;
    CK(ProSrfcollectionAlloc(&coll));
    for (auto item : refs) {
        ProSelection s = resolve(item);
        ProReference r;
        CK(ProSelectionToReference(s, &r));
        ProSrfcollref cr;
        CK(ProSrfcollrefAlloc(PRO_SURFCOLL_REF_SINGLE, r, &cr));
        ProSrfcollinstr instruction;
        CK(ProSrfcollinstrAlloc(PRO_SURFCOLL_SINGLE_SURF, PRO_B_TRUE, &instruction));
        CK(ProSrfcollinstrReferenceAdd(instruction, cr));
        CK(ProSrfcollectionInstructionAdd(coll, instruction));
        ProSelectionFree(&s);
    }
    CK(ProElementCollectionSet(element, coll));
    ProCollectionFree(&coll);
}
J generic_mirror(const J &op) {
    J refs = op.value("references", J::array());
    if (refs.empty())
        refs.push_back({{"kind", "part"}});
    bool whole = false;
    int feature_references = 0;
    J kinds = J::array();
    J resolved_refs = J::array();
    for (auto r : refs) {
        std::string kind = r.at("kind");
        if (kind == "part")
            whole = true;
        if (kind == "feature" || kind == "quilt_feature") {
            // Feedback 2026-12-03 S4: PRO_E_MIRROR_REF_ITEMS never accepts a raw
            // PRO_FEATURE (it hangs Creo 10's main thread), so resolve a surface/quilt
            // or curve feature to its owned PRO_QUILT / PRO_CURVE geometry items
            // before calling create().
            feature_references++;
            ProFeature target = feature(r.contains("label") ? r.at("label") : r.at("id"));
            J owned_quilts = J::array();
            ProFeatureGeomitemVisit(&target, PRO_QUILT, collect_geom_ids, nullptr, &owned_quilts);
            if (!owned_quilts.empty()) {
                for (const auto &q : owned_quilts)
                    resolved_refs.push_back({{"kind", "quilt"}, {"id", q.at("id")}});
            } else {
                J owned_curves = J::array();
                ProFeatureGeomitemVisit(&target, PRO_CURVE, collect_geom_ids, nullptr,
                                        &owned_curves);
                if (!owned_curves.empty()) {
                    for (const auto &c : owned_curves)
                        resolved_refs.push_back({{"kind", "curve"}, {"id", c.at("id")}});
                } else {
                    const std::string tail =
                        " Nothing was created or modified: no mirror feature, no geometry copy and "
                        "no revision change";
                    throw std::runtime_error(
                        "mirror could not resolve solid feature '" +
                        r.value("label", std::to_string(target.id)) +
                        "' to a mirrorable quilt or curve (ProMirror.h forbids raw PRO_FEATURE). "
                        "For a solid extrude, use mirror in the same plan as the source extrude, "
                        "set ExtrudeOp.mirror_plane, or mirror the whole part with {kind:'part'}." +
                        tail);
                }
            }
        } else {
            resolved_refs.push_back(r);
        }
        bool known = false;
        for (const auto &seen : kinds)
            if (seen == kind)
                known = true;
        if (!known)
            kinds.push_back(kind);
    }
    if (whole && resolved_refs.size() != 1)
        throw std::runtime_error("Whole-part mirror cannot be mixed with geometry selections");
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, whole ? PRO_FEAT_GEN_MERGE : PRO_FEAT_SRF_MDL);
    integer(root, PRO_E_SRF_TRANS_TYPE,
            whole ? PRO_SURF_TRANS_TYPE_PART_MIRROR : PRO_SURF_TRANS_TYPE_MIRROR);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op["label"]).c_str());
    set_refs(node(root, PRO_E_MIRROR_REF_ITEMS), resolved_refs);
    ProSelection plane = resolve(op["plane"]);
    ref(root, PRO_E_MIRROR_REF_PLANE, plane);
    ProSelectionFree(&plane);
    integer(root, PRO_E_COPY_NO_COPY,
            op.value("keep_original", true) ? PRO_MIRROR_KEEP_ORIGINAL : PRO_MIRROR_HIDE_ORIGINAL);
    ProFeature f = create(root);
    ProElementFree(&root);
    remember(op, f);
    // DEV-077/R02: publish which native path produced this feature. A feature
    // label is a PRO_FEATURE mirror item, not a geometry selection that Python
    // pretends to expand.
    return J{{"implementation", whole ? "part_mirror" : "reference_mirror"},
             {"reference_kinds", kinds},
             {"feature_reference_count", feature_references}};
}
// FEAT-051: read the created draft's own element tree. Only what the tree
// contains is reported; unreadable fields stay null with their raw query
// codes. No global taper conclusion is drawn here: the pull vector is the
// reference geometry's own direction and the flip is read as stored, so a
// multi-surface draft never pretends to have one 内收/外扩 answer.
static J draft_reference_json(ProElement element, ProError code) {
    J entry = {{"type", nullptr}, {"id", nullptr}, {"query_code", (int)code}};
    if (code != PRO_TK_NO_ERROR || !element)
        return entry;
    ProReference reference = nullptr;
    ProError local = ProElementReferenceGet(element, nullptr, &reference);
    entry["query_code"] = (int)local;
    if (local != PRO_TK_NO_ERROR || !reference)
        return entry;
    ProType type = PRO_TYPE_UNUSED;
    int id = 0;
    ProError type_code = ProReferenceTypeGet(reference, &type);
    ProError id_code = ProReferenceIdGet(reference, &id);
    entry["query_code"] = (int)(type_code ? type_code : id_code);
    if (!type_code && !id_code) {
        entry["type"] = (int)type;
        entry["id"] = id;
        entry["query_code"] = (int)PRO_TK_NO_ERROR;
    }
    return entry;
}
static J draft_pull_vector_json(ProElement element, ProError code) {
    J block = {
        {"frame", "model"}, {"vector", nullptr}, {"source", "unknown"}, {"query_code", nullptr}};
    if (code != PRO_TK_NO_ERROR || !element) {
        if (code != PRO_TK_NO_ERROR)
            block["query_code"] = (int)code;
        return block;
    }
    ProReference reference = nullptr;
    ProError local = ProElementReferenceGet(element, nullptr, &reference);
    if (local != PRO_TK_NO_ERROR || !reference) {
        block["query_code"] = (int)local;
        return block;
    }
    ProSelection selection = nullptr;
    local = ProReferenceToSelection(reference, &selection);
    if (local != PRO_TK_NO_ERROR || !selection) {
        block["query_code"] = (int)local;
        return block;
    }
    ProModelitem item = {};
    local = ProSelectionModelitemGet(selection, &item);
    ProSelectionFree(&selection);
    block["query_code"] = (int)local;
    if (local != PRO_TK_NO_ERROR)
        return block;
    if (item.type == PRO_SURFACE) {
        ProSurface surface;
        local = ProSurfaceInit((ProSolid)board, item.id, &surface);
        if (local != PRO_TK_NO_ERROR) {
            block["query_code"] = (int)local;
            return block;
        }
        ProGeomitemdata *data = nullptr;
        local = ProSurfaceDataGet(surface, &data);
        block["query_code"] = (int)local;
        if (local == PRO_TK_NO_ERROR && data && data->data.p_surface_data &&
            data->data.p_surface_data->type == PRO_SRF_PLANE) {
            block["source"] = "plane_normal";
            block["vector"] = xyz(data->data.p_surface_data->srf_shape.plane.e3);
        }
        if (data)
            ProGeomitemdataFree(&data);
        return block;
    }
    if (item.type == PRO_AXIS) {
        AxisGeometry geometry = inspect_axis_geometry((ProGeomitem *)&item);
        block["query_code"] = (int)geometry.data_code;
        if (geometry.known) {
            block["source"] = "axis_direction";
            block["vector"] = xyz(geometry.direction.data());
        }
    }
    return block;
}
// BUG-102: the direction side is a signed Toolkit enum. Both valid values are
// nonzero, so only AGAINST means the reference direction was reversed.
static J draft_geometry_json(ProFeature &f, bool requested_flip) {
    J block = {{"source", "unknown"},
               {"query_code", nullptr},
               {"neutral_plane", nullptr},
               {"pull_direction", nullptr},
               {"flip", nullptr},
               {"angle_deg", nullptr},
               {"pull_vector", nullptr},
               {"applied_pull_vector", nullptr},
               {"requested_flip", requested_flip},
               {"effective_flip", nullptr},
               {"direction_flip_code", nullptr}};
    ProElement tree = nullptr;
    ProError code = ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &tree);
    block["query_code"] = (int)code;
    if (code != PRO_TK_NO_ERROR)
        return block;
    block["source"] = "feature_tree";
    ProError path_code = PRO_TK_NO_ERROR;
    ProElement neutral =
        get_optional(tree, {PRO_E_DRAFT_SIDE_1, PRO_E_DRAFT_NEUTRAL_PLANE_1}, &path_code);
    block["neutral_plane"] = draft_reference_json(neutral, path_code);
    ProElement pull =
        get_optional(tree, {PRO_E_DIRECTION_COMPOUND, PRO_E_DIRECTION_REFERENCE}, &path_code);
    block["pull_direction"] = draft_reference_json(pull, path_code);
    block["pull_vector"] = draft_pull_vector_json(pull, path_code);
    ProElement flip =
        get_optional(tree, {PRO_E_DIRECTION_COMPOUND, PRO_E_DIRECTION_FLIP}, &path_code);
    if (path_code == PRO_TK_NO_ERROR && flip) {
        int value = 0;
        if (!ProElementIntegerGet(flip, nullptr, &value)) {
            block["direction_flip_code"] = value;
            if (value == PRO_DIRECTION_FLIP_ALONG || value == PRO_DIRECTION_FLIP_AGAINST) {
                const bool reversed = value == PRO_DIRECTION_FLIP_AGAINST;
                block["flip"] = reversed;
                block["effective_flip"] = reversed;
                const J &reference_vector = block["pull_vector"];
                // A datum axis's line endpoints do not establish Creo's signed pull direction.
                if (reference_vector["source"] == "plane_normal") {
                    const J &vector = reference_vector["vector"];
                    const double sign = reversed ? -1.0 : 1.0;
                    block["applied_pull_vector"] = {sign * vector[0].get<double>(),
                                                    sign * vector[1].get<double>(),
                                                    sign * vector[2].get<double>()};
                }
            }
        }
    }
    ProElement angle = get_optional(tree, {PRO_E_DRAFT_SIDE_1, PRO_E_DRAFT_ANGLE_1}, &path_code);
    if (path_code == PRO_TK_NO_ERROR && angle) {
        double value = 0;
        if (!ProElementDoubleGet(angle, nullptr, &value))
            block["angle_deg"] = value;
    }
    ProElement split_elem = get_optional(tree, {PRO_E_DRAFT_SPLIT}, &path_code);
    if (path_code == PRO_TK_NO_ERROR && split_elem) {
        int sv = PRO_DRAFT_UI_SPLIT_NONE;
        if (!ProElementIntegerGet(split_elem, nullptr, &sv)) {
            block["split_mode"] = (sv == PRO_DRAFT_UI_SPLIT_NEUT)    ? "neutral"
                                  : (sv == PRO_DRAFT_UI_SPLIT_SURF)  ? "surface"
                                  : (sv == PRO_DRAFT_UI_SPLIT_SCTCH) ? "sketch"
                                                                     : "none";
        }
    }
    ProElement angle2 = get_optional(tree, {PRO_E_DRAFT_SIDE_2, PRO_E_DRAFT_ANGLE_2}, &path_code);
    if (path_code == PRO_TK_NO_ERROR && angle2) {
        double value2 = 0.0;
        if (!ProElementDoubleGet(angle2, nullptr, &value2))
            block["angle2_deg"] = value2;
    }
    ProFeatureElemtreeFree(&f, tree);
    return block;
}
static J draft_reference_application(ProFeature &f, int requested) {
    ProElement tree = nullptr;
    ProError code = ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &tree);
    if (code != PRO_TK_NO_ERROR)
        return reference_application_block(requested, nullptr, "unknown", code);
    J applied = nullptr;
    const char *source = "unknown";
    ProElement appl = get_optional(tree, {PRO_E_STD_SURF_COLLECTION_APPL}, &code);
    if (code == PRO_TK_NO_ERROR && appl) {
        ProCollection collection = nullptr;
        code = ProElementCollectionGet(appl, nullptr, &collection);
        if (code == PRO_TK_NO_ERROR && collection) {
            ProSrfcollinstr *instructions = nullptr;
            code = ProSrfcollectionInstructionsGet(collection, &instructions);
            if (code == PRO_TK_NO_ERROR && instructions) {
                int count = 0;
                ProError size_code = ProArraySizeGet((ProArray)instructions, &count);
                if (size_code == PRO_TK_NO_ERROR && !(count == 0 && requested > 0)) {
                    applied = count;
                    source = "feature_tree";
                } else if (size_code != PRO_TK_NO_ERROR)
                    code = size_code;
                ProSrfcollinstrArrayFree(instructions);
            }
            ProCollectionFree(&collection);
        }
    }
    ProFeatureElemtreeFree(&f, tree);
    return reference_application_block(requested, applied, source, code);
}
J generic_draft(const J &op) {
    // Phase 2/3 Split / Two-Side Draft Support (ProDraft.h)
    const bool has_angle2 = (op.contains("angle2_deg") && op["angle2_deg"].is_number()) ||
                            (op.contains("angle2") && op["angle2"].is_number());
    const double angle1 = op.contains("angle") && op["angle"].is_number()
                              ? op["angle"].get<double>()
                              : op.at("angle_deg").get<double>();
    const double angle2 =
        (op.contains("angle2_deg") && op["angle2_deg"].is_number())
            ? op["angle2_deg"].get<double>()
            : ((op.contains("angle2") && op["angle2"].is_number()) ? op["angle2"].get<double>()
                                                                   : angle1);

    std::string split_by = op.value("split_by", std::string());
    if (split_by.empty()) {
        if (op.contains("split_surface") || op.contains("split_plane") || op.contains("split_geom"))
            split_by = "surface";
        else if (op.contains("split_sketch"))
            split_by = "sketch";
        else if (has_angle2)
            split_by = "neutral";
        else
            split_by = "none";
    }
    int split_opt = PRO_DRAFT_UI_SPLIT_NONE;
    if (split_by == "neutral" || split_by == "neutral_plane" || split_by == "hinge")
        split_opt = PRO_DRAFT_UI_SPLIT_NEUT;
    else if (split_by == "surface" || split_by == "plane" || split_by == "split_surface" ||
             split_by == "split_plane")
        split_opt = PRO_DRAFT_UI_SPLIT_SURF;
    else if (split_by == "sketch" || split_by == "split_sketch")
        split_opt = PRO_DRAFT_UI_SPLIT_SCTCH;
    else if (split_by != "none")
        throw std::runtime_error("draft split_by must be none, neutral, surface, or sketch (got '" +
                                 split_by + "')");

    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_DRAFT);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op["label"]).c_str());
    integer(root, PRO_E_DRAFT_TWEAK_OR_INTERSEC, PRO_DRAFT_UI_INTERSECT);
    integer(root, PRO_E_DRAFT_EXTEND, PRO_DRAFT_UI_NO_EXTEND);
    integer(root, PRO_E_DRAFT_SPLIT, split_opt);
    integer(root, PRO_E_DRAFT_CONSTANT_OR_VARIABLE, PRO_DRAFT_UI_CONSTANT);
    integer(root, PRO_E_DRAFT_INCLUDE_TANGENT,
            op.value("include_tangent", false) ? PRO_DRAFT_UI_INC_TANG : PRO_DRAFT_UI_NOT_INC_TANG);
    try {
        surface_collection(node(root, PRO_E_STD_SURF_COLLECTION_APPL), op["surfaces"]);
    } catch (const std::exception &error) {
        J surfaces = op["surfaces"];
        ProElementFree(&root);
        throw std::runtime_error(std::string("failed_reference field=surfaces value=") +
                                 surfaces.dump() + " detail=" + error.what());
    }
    ProElement direction = node(root, PRO_E_DIRECTION_COMPOUND);
    // pull_direction is documented as defaulting to the neutral plane; an
    // explicit null keeps that default instead of resolving a null reference.
    const bool explicit_pull = op.contains("pull_direction") && !op["pull_direction"].is_null();
    const J &pull_reference = explicit_pull ? op["pull_direction"] : op["neutral_plane"];
    ProSelection pull =
        resolve_field(pull_reference, explicit_pull ? "pull_direction" : "neutral_plane_for_pull");
    ref(direction, PRO_E_DIRECTION_REFERENCE, pull);
    ProSelectionFree(&pull);
    integer(direction, PRO_E_DIRECTION_FLIP,
            op.value("flip", false) ? PRO_DIRECTION_FLIP_AGAINST : PRO_DIRECTION_FLIP_ALONG);

    if (split_opt == PRO_DRAFT_UI_SPLIT_SURF) {
        const J *sp_ref = nullptr;
        if (op.contains("split_geom") && !op["split_geom"].is_null())
            sp_ref = &op["split_geom"];
        else if (op.contains("split_surface") && !op["split_surface"].is_null())
            sp_ref = &op["split_surface"];
        else if (op.contains("split_plane") && !op["split_plane"].is_null())
            sp_ref = &op["split_plane"];
        if (!sp_ref) {
            ProElementFree(&root);
            throw std::runtime_error(
                "draft split_by='surface' requires split_plane, split_surface, or split_geom");
        }
        ProSelection sp_sel = resolve_field(*sp_ref, "split_plane");
        ref(root, PRO_E_DRAFT_SPLIT_GEOM, sp_sel);
        ProSelectionFree(&sp_sel);
    } else if (split_opt == PRO_DRAFT_UI_SPLIT_SCTCH) {
        if (!op.contains("split_sketch") || op["split_sketch"].is_null()) {
            ProElementFree(&root);
            throw std::runtime_error("draft split_by='sketch' requires split_sketch");
        }
        ProSelection sk_sel = selection(feature_id(op["split_sketch"]), PRO_FEATURE);
        ref(node(root, PRO_E_STD_SECTION), PRO_E_SEC_USE_SKETCH, sk_sel);
        ProSelectionFree(&sk_sel);
    }

    ProElement side = node(root, PRO_E_DRAFT_SIDE_1);
    integer(side, PRO_E_DRAFT_NEUTRAL_OBJECT_TYPE_1, PRO_DRAFT_UI_PLANE);
    ProSelection neutral = resolve_field(op["neutral_plane"], "neutral_plane");
    ref(side, PRO_E_DRAFT_NEUTRAL_PLANE_1, neutral);
    ProSelectionFree(&neutral);
    integer(side, PRO_E_DRAFT_DEPENDENT_1, PRO_DRAFT_UI_INDEPENDENT);
    real(side, PRO_E_DRAFT_ANGLE_1, angle1);

    if (split_opt != PRO_DRAFT_UI_SPLIT_NONE) {
        ProElement side2 = node(root, PRO_E_DRAFT_SIDE_2);
        const bool has_np2 = op.contains("neutral_plane2") && !op["neutral_plane2"].is_null();
        if (has_np2) {
            integer(side2, PRO_E_DRAFT_NEUTRAL_OBJECT_TYPE_2, PRO_DRAFT_UI_PLANE);
            ProSelection neutral2 = resolve_field(op["neutral_plane2"], "neutral_plane2");
            ref(side2, PRO_E_DRAFT_NEUTRAL_PLANE_2, neutral2);
            ProSelectionFree(&neutral2);
        } else {
            integer(side2, PRO_E_DRAFT_NEUTRAL_OBJECT_TYPE_2, PRO_DRAFT_UI_NO_NEUT);
        }
        const std::string dep_str = op.value("dependent", std::string("independent"));
        int dep2 = PRO_DRAFT_UI_INDEPENDENT;
        if (dep_str == "dependent")
            dep2 = PRO_DRAFT_UI_DEPENDENT;
        else if (dep_str == "side1_only" || dep_str == "none")
            dep2 = PRO_DRAFT_UI_NONE;
        integer(side2, PRO_E_DRAFT_DEPENDENT_2, dep2);
        if (dep2 != PRO_DRAFT_UI_NONE)
            real(side2, PRO_E_DRAFT_ANGLE_2, angle2);
    }

    ProFeature f = {};
    try {
        f = create(root);
    } catch (...) {
        // BUG-102: a bare ProFeatureWithoptionsCreate=-1 gives the caller
        // nothing to act on. Publish the request beside the kernel's own
        // element diagnostics and let the caller see which case it is; the
        // original Toolkit error is rethrown unchanged.
        J failure = J::object();
        failure["api"] = "ProFeatureWithoptionsCreate";
        failure["requested_flip"] = op.value("flip", false);
        failure["angle_deg"] = angle1;
        if (split_opt != PRO_DRAFT_UI_SPLIT_NONE) {
            failure["split_by"] = split_by;
            failure["angle2_deg"] = angle2;
        }
        failure["surface_count"] = (int)op["surfaces"].size();
        J sample = J::array();
        for (const auto &entry : feature_error_entries)
            sample.push_back(
                {{"element", entry.element}, {"type", entry.type}, {"error", entry.error}});
        failure["element_errors"] = {{"total", feature_error_total},
                                     {"truncated", feature_error_total > (int)sample.size()},
                                     {"sample", sample}};
        failure["classification"] = sample.empty() ? "no_element_evidence" : "kernel_element_error";
        failure["note"] =
            sample.empty()
                ? "The kernel returned no element diagnostics. On a face bounded by rounds or "
                  "chamfers this usually means the requested angle cannot be built there; try a "
                  "smaller angle, remove the adjacent round/chamfer first, or re-read the surface "
                  "ids with creo_inspect_model before retrying."
                : "The kernel rejected the listed element(s); re-read the neutral/pull references "
                  "and the surface ids with creo_inspect_model before retrying.";
        stage_operation_result({{"draft_failure", failure}});
        ProElementFree(&root);
        throw;
    }
    ProElementFree(&root);
    remember(op, f);
    // FEAT-051: report the tree-proven reference application and the actual
    // draft parameters/direction evidence beside the unchanged request.
    J details = J::object();
    details["draft_geometry"] = draft_geometry_json(f, op.value("flip", false));
    details["reference_application"] = draft_reference_application(f, (int)op["surfaces"].size());
    if (split_opt != PRO_DRAFT_UI_SPLIT_NONE) {
        details["split_by"] = split_by;
        details["angle2_deg"] = angle2;
    }
    return details;
}
J generic_sweep(const J &op) {
    std::string mode = op.value("mode", "add");
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE,
            mode == "surface" ? PRO_FEAT_DATUM_SURF
            : mode == "cut"   ? PRO_FEAT_CUT
                              : PRO_FEAT_PROTRUSION);
    integer(root, PRO_E_FEATURE_FORM, PRO_SWEEP);
    integer(root, PRO_E_SWEEP_TYPE, PRO_SWEEP_TYPE_MULTI_TRAJ);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op["label"]).c_str());
    integer(root, PRO_E_EXT_SURF_CUT_SOLID_TYPE,
            mode == "surface" ? PRO_SWEEP_FEAT_TYPE_SURFACE : PRO_SWEEP_FEAT_TYPE_SOLID);
    integer(root, PRO_E_REMOVE_MATERIAL,
            mode == "cut" ? PRO_SWEEP_MATERIAL_REMOVE : PRO_SWEEP_MATERIAL_ADD);
    integer(root, PRO_E_FEAT_FORM_IS_THIN,
            op.contains("thin") ? PRO_SWEEP_FEAT_FORM_THIN : PRO_SWEEP_FEAT_FORM_NO_THIN);
    if (op.contains("thin")) {
        real(root, PRO_E_THICKNESS, op["thin"]);
        integer(root, PRO_E_STD_MATRLSIDE, PRO_SWEEP_MATERIAL_BOTH_SIDES);
    } else if (mode == "cut")
        integer(root, PRO_E_STD_MATRLSIDE, PRO_SWEEP_MATERIAL_SIDE_ONE);
    ProElement frame = node(root, PRO_E_SWEEP_FRAME_COMP),
               trajectory = node(node(frame, PRO_E_FRM_OPT_TRAJ), PRO_E_OPT_TRAJ);
    integer(trajectory, PRO_E_STD_SEC_METHOD, PRO_SEC_SELECT);
    curve_collection(node(node(trajectory, PRO_E_STD_SEC_SELECT), PRO_E_STD_CURVE_COLLECTION_APPL),
                     sketch_curve_refs(op["trajectory"]));
    ProElement setup = node(frame, PRO_E_FRAME_SETUP);
    integer(setup, PRO_E_FRM_NORMAL, PRO_FRAME_NORM_ORIGIN);
    integer(setup, PRO_E_FRM_ORIENT, PRO_FRAME_MIN);
    integer(setup, PRO_E_FRM_USER_X, PRO_FRAME_DEFAULT_START_X);
    ProElement profile = node(root, PRO_E_SWEEP_PROF_COMP);
    integer(profile, PRO_E_SWP_SEC_TYPE, PRO_SWEEP_CONST_SECTION);
    integer(node(profile, PRO_E_SWEEP_SECTION), PRO_E_STD_SEC_METHOD, PRO_SEC_SKETCH);
    if (mode == "surface")
        integer(node(root, PRO_E_SWP_ATTR), PRO_E_END_SRF_ATTR,
                op.value("capped", false) ? PRO_SWEEP_END_SRF_CAPPED : PRO_SWEEP_END_SRF_OPEN);
    else
        body_options(root, op);
    ProFeature f = create(root, PRO_FEAT_CR_INCOMPLETE_FEAT);
    ProElementFree(&root);
    CK(ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &root));
    // Creo initializes thin material side while creating an incomplete sweep.
    // Reapply the requested symmetric side when completing its profile.
    if (op.contains("thin")) {
        ProElement side = get(root, {PRO_E_STD_MATRLSIDE});
        int current = 0;
        CK(ProElementIntegerGet(side, nullptr, &current));
        log("SWEEP_THIN_INITIAL_SIDE=%d\n", current);
        CK(ProElementIntegerSet(side, PRO_SWEEP_MATERIAL_BOTH_SIDES));
        CK(ProElementDoubleSet(get(root, {PRO_E_THICKNESS}), op["thin"]));
    }
    J path = J::array({PRO_E_SWEEP_PROF_COMP, PRO_E_SWEEP_SECTION, PRO_E_SKETCHER});
    ProElement sk = get_path(root, path);
    ProSection section;
    CK(ProElementSpecialvalueGet(sk, nullptr, (ProAppData *)&section));
    J extra;
    try {
        extra = populate_profile(section, op);
    } catch (ProError code) {
        ProFeatureElemtreeFree(&f, root);
        const std::string traj = op.contains("trajectory") ? op["trajectory"].dump() : "unknown";
        const size_t prof_count =
            op.contains("profile") && op["profile"].is_array() ? op["profile"].size() : 0;
        throw std::runtime_error(
            "Sweep section solve failed on trajectory " + traj + " (profile entities=" +
            std::to_string(prof_count) + ", toolkit_code=" + std::to_string((int)code) +
            "). Verify the trajectory sketch is a continuous, non-self-intersecting chain "
            "without reversed >180 deg arcs (check arc_direction_resolved and dir=-1 vs dir=1).");
    } catch (const std::exception &exc) {
        ProFeatureElemtreeFree(&f, root);
        const std::string traj = op.contains("trajectory") ? op["trajectory"].dump() : "unknown";
        const size_t prof_count =
            op.contains("profile") && op["profile"].is_array() ? op["profile"].size() : 0;
        throw std::runtime_error(
            "Sweep section solve failed on trajectory " + traj + " (profile entities=" +
            std::to_string(prof_count) + ", cause=" + std::string(exc.what()) +
            "). Verify the trajectory sketch is a continuous, non-self-intersecting chain "
            "without reversed >180 deg arcs (check arc_direction_resolved and dir=-1 vs dir=1).");
    }
    CK(ProElementSpecialvalueSet(sk, (ProAppData)section));
    redefine(&f, root);
    CK(ProFeatureElemtreeFree(&f, root));

    // Feedback 2026-12-03 S5: report the actual Creo sweep section frame and
    // verify the solved section vertices against the requested profile when no
    // explicit dimensions/constraints override coordinates.
    J sweep_geometry = J::object();
    ProElement post_tree = nullptr;
    ProSection solved_sec = nullptr;
    bool free_solved_sec = false;
    if (ProFeatureSectionCopy(&f, 0, &solved_sec) == PRO_TK_NO_ERROR && solved_sec) {
        free_solved_sec = true;
    } else if (ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &post_tree) ==
                   PRO_TK_NO_ERROR &&
               post_tree) {
        try {
            ProElement post_sk = get_path(post_tree, path);
            if (ProElementSpecialvalueGet(post_sk, nullptr, (ProAppData *)&solved_sec) !=
                PRO_TK_NO_ERROR)
                solved_sec = nullptr;
        } catch (...) {
            solved_sec = nullptr;
        }
    }
    if (solved_sec) {
        ProMatrix sloc;
        if (ProSectionLocationGet(solved_sec, sloc) == PRO_TK_NO_ERROR) {
            sweep_geometry["section_frame"] = {
                {"u_axis", J::array({sloc[0][0], sloc[0][1], sloc[0][2]})},
                {"v_axis", J::array({sloc[1][0], sloc[1][1], sloc[1][2]})},
                {"normal", J::array({sloc[2][0], sloc[2][1], sloc[2][2]})},
                {"origin", J::array({sloc[3][0], sloc[3][1], sloc[3][2]})}};
        }
        std::vector<std::array<double, 2>> solved_pts;
        ProIntlist sids = nullptr;
        int scount = 0;
        if (ProSectionEntityIdsGet(solved_sec, &sids, &scount) == PRO_TK_NO_ERROR && sids) {
            for (int i = 0; i < scount; i++) {
                ProBoolean is_const = PRO_B_FALSE, is_proj = PRO_B_FALSE;
                if (!ProSectionEntityIsConstruction(solved_sec, sids[i], &is_const) && is_const)
                    continue;
                if (!ProSectionEntityIsProjection(solved_sec, sids[i], &is_proj) && is_proj)
                    continue;
                Pro2dEntdef *def = nullptr;
                if (ProSectionEntityGet(solved_sec, sids[i], &def) != PRO_TK_NO_ERROR || !def)
                    continue;
                if (def->type == PRO_2D_COORD_SYS || def->type == PRO_2D_POINT ||
                    def->type == PRO_2D_CENTER_LINE)
                    continue;
                ProVector p0 = {0, 0, 0}, p1 = {0, 0, 0};
                if (ProSectionEntityEval(solved_sec, sids[i], 0.0, p0, nullptr, nullptr) ==
                    PRO_TK_NO_ERROR)
                    solved_pts.push_back({p0[0], p0[1]});
                if (ProSectionEntityEval(solved_sec, sids[i], 1.0, p1, nullptr, nullptr) ==
                    PRO_TK_NO_ERROR)
                    solved_pts.push_back({p1[0], p1[1]});
            }
            ProArrayFree((ProArray *)&sids);
        }
        if (free_solved_sec)
            ProSectionFree(&solved_sec);
        if (post_tree) {
            ProFeatureElemtreeFree(&f, post_tree);
            post_tree = nullptr;
        }

        const bool has_explicit_solve = (op.contains("dimensions") && !op["dimensions"].empty()) ||
                                        (op.contains("constraints") && !op["constraints"].empty());
        std::vector<std::array<double, 2>> req_pts;
        if (op.contains("profile") && op["profile"].is_array()) {
            for (const auto &ent : op["profile"]) {
                if (!ent.is_object() || ent.value("construction", false))
                    continue;
                std::string etype = ent.value("type", "");
                if (etype == "line") {
                    req_pts.push_back(
                        {ent["start"][0].get<double>(), ent["start"][1].get<double>()});
                    req_pts.push_back({ent["end"][0].get<double>(), ent["end"][1].get<double>()});
                } else if (etype == "rectangle" || etype == "rounded_rectangle") {
                    double x0 = ent["min"][0].get<double>(), y0 = ent["min"][1].get<double>();
                    double x1 = ent["max"][0].get<double>(), y1 = ent["max"][1].get<double>();
                    if (etype == "rectangle") {
                        req_pts.push_back({x0, y0});
                        req_pts.push_back({x1, y0});
                        req_pts.push_back({x1, y1});
                        req_pts.push_back({x0, y1});
                    }
                } else if (etype == "polyline") {
                    for (const auto &pt : ent["points"])
                        req_pts.push_back({pt[0].get<double>(), pt[1].get<double>()});
                }
            }
        }
        if (!req_pts.empty() && !solved_pts.empty()) {
            double r_min_u = HUGE_VAL, r_min_v = HUGE_VAL, r_max_u = -HUGE_VAL, r_max_v = -HUGE_VAL;
            double max_dev = 0.0;
            for (const auto &rp : req_pts) {
                r_min_u = std::min(r_min_u, rp[0]);
                r_min_v = std::min(r_min_v, rp[1]);
                r_max_u = std::max(r_max_u, rp[0]);
                r_max_v = std::max(r_max_v, rp[1]);
                double best = HUGE_VAL;
                for (const auto &sp : solved_pts)
                    best = std::min(best, hypot(rp[0] - sp[0], rp[1] - sp[1]));
                max_dev = std::max(max_dev, best);
            }
            double span = std::max(r_max_u - r_min_u, r_max_v - r_min_v);
            double tol = std::max(0.5, 0.02 * span);
            sweep_geometry["max_vertex_deviation_mm"] = max_dev;
            sweep_geometry["deviation_tolerance_mm"] = tol;
            sweep_geometry["post_check_passed"] = has_explicit_solve || max_dev <= tol;
            log("SWEEP_POST_CHECK max_vertex_deviation_mm=%.6f tol_mm=%.6f explicit_solve=%d\n",
                max_dev, tol, has_explicit_solve ? 1 : 0);
            if (!has_explicit_solve && max_dev > tol) {
                throw std::runtime_error(
                    "SWEEP_PROFILE_DEVIATION: Solved sweep section deviated from requested profile "
                    "vertices by " +
                    std::to_string(max_dev) + " mm (tolerance " + std::to_string(tol) +
                    " mm). Creo's unconstrained sketcher can flip vertices in sweep sections; add "
                    "explicit dimensions/constraints or inspect sweep_geometry.section_frame.");
            }
        }
    }

    extra["section_path"] = path;
    extra["sweep_geometry"] = sweep_geometry;
    remember(op, f, extra);
    return J{{"sweep_geometry", sweep_geometry}};
}

// ============================================================================
// Phase 2/3 Advanced Sweeps: helical_sweep & var_section_sweep
// ============================================================================
namespace {

static J normalize_sweep_profile_entities(const J &raw_profile) {
    if (raw_profile.is_array()) {
        J out = J::array();
        int idx = 0;
        for (auto ent : raw_profile) {
            if (ent.is_object() && (!ent.contains("name") || !ent["name"].is_string()))
                ent["name"] = "p_" + std::to_string(++idx);
            out.push_back(std::move(ent));
        }
        return out;
    }
    if (!raw_profile.is_object())
        throw std::runtime_error("Sweep profile must be a dict or list of 2D sketch entities");
    if (raw_profile.contains("entities") && raw_profile["entities"].is_array())
        return normalize_sweep_profile_entities(raw_profile["entities"]);

    const std::string ptype = raw_profile.value("type", std::string("circle"));
    double cx = 0.0, cy = 0.0;
    if (raw_profile.contains("center") && raw_profile["center"].is_array() &&
        raw_profile["center"].size() >= 2) {
        cx = raw_profile["center"][0].get<double>();
        cy = raw_profile["center"][1].get<double>();
    } else {
        cx = raw_profile.value("cx", 0.0);
        cy = raw_profile.value("cy", 0.0);
    }
    J ents = J::array();
    if (ptype == "circle") {
        double r = raw_profile.contains("diameter_mm")
                       ? raw_profile["diameter_mm"].get<double>() * 0.5
                       : raw_profile.value("radius", raw_profile.value("r", 1.0));
        ents.push_back(
            {{"type", "circle"}, {"name", "c1"}, {"center", {cx, cy}}, {"radius", r}});
    } else if (ptype == "rect" || ptype == "rectangle") {
        double w = raw_profile.value("w", raw_profile.value("width", 2.0));
        double h = raw_profile.value("h", raw_profile.value("height", 2.0));
        ents.push_back({{"type", "rectangle"},
                        {"name", "r1"},
                        {"min", {cx - w * 0.5, cy - h * 0.5}},
                        {"max", {cx + w * 0.5, cy + h * 0.5}}});
    } else if (ptype == "polygon" || ptype == "polyline") {
        ents.push_back({{"type", "polyline"},
                        {"name", "pl1"},
                        {"points", raw_profile.at("points")},
                        {"closed", raw_profile.value("closed", true)}});
    } else if (ptype == "trapezoid") {
        double base_w = raw_profile.value("base_w", raw_profile.value("w", 2.0));
        double top_w = raw_profile.value("top_w", base_w * 0.5);
        double h = raw_profile.value("h", raw_profile.value("height", 1.5));
        ents.push_back({{"type", "polyline"},
                        {"name", "trap1"},
                        {"points",
                         J::array({{cx - base_w * 0.5, cy - h * 0.5},
                                   {cx + base_w * 0.5, cy - h * 0.5},
                                   {cx + top_w * 0.5, cy + h * 0.5},
                                   {cx - top_w * 0.5, cy + h * 0.5}})},
                        {"closed", true}});
    } else {
        throw std::runtime_error("Unsupported helical_sweep profile type: " + ptype);
    }
    return ents;
}

static void sample_2d_section_profile(const J &prof, int n_ring,
                                      std::vector<std::array<double, 2>> &pts_out,
                                      bool &closed_out) {
    pts_out.clear();
    closed_out = true;
    const double two_pi = 2.0 * std::acos(-1.0);
    if (prof.is_array()) {
        for (const auto &p : prof)
            pts_out.push_back({p[0].get<double>(), p[1].get<double>()});
        return;
    }
    if (!prof.is_object())
        throw std::runtime_error("var_section_sweep section.profile must be an object or point list");

    const std::string ptype = prof.value("type", prof.contains("points") ? "polygon" : "circle");
    double cx = 0.0, cy = 0.0;
    if (prof.contains("center") && prof["center"].is_array() && prof["center"].size() >= 2) {
        cx = prof["center"][0].get<double>();
        cy = prof["center"][1].get<double>();
    } else {
        cx = prof.value("cx", 0.0);
        cy = prof.value("cy", 0.0);
    }
    if (ptype == "circle") {
        double r = prof.contains("diameter_mm")
                       ? prof["diameter_mm"].get<double>() * 0.5
                       : prof.value("radius", prof.value("r", 5.0));
        pts_out.reserve((size_t)n_ring);
        for (int i = 0; i < n_ring; ++i) {
            double ang = two_pi * (double)i / (double)n_ring;
            pts_out.push_back({cx + r * std::cos(ang), cy + r * std::sin(ang)});
        }
    } else if (ptype == "ellipse") {
        double rx = prof.value("rx", prof.value("x_radius", 6.0));
        double ry = prof.value("ry", prof.value("y_radius", 4.0));
        pts_out.reserve((size_t)n_ring);
        for (int i = 0; i < n_ring; ++i) {
            double ang = two_pi * (double)i / (double)n_ring;
            pts_out.push_back({cx + rx * std::cos(ang), cy + ry * std::sin(ang)});
        }
    } else if (ptype == "rect" || ptype == "rectangle") {
        double hw = prof.value("w", prof.value("width", 10.0)) * 0.5;
        double hh = prof.value("h", prof.value("height", 10.0)) * 0.5;
        // Sample perimeter starting from +X axis midpoint counterclockwise for consistent seam alignment
        std::vector<std::array<double, 2>> corners = {
            {cx + hw, cy},       {cx + hw, cy + hh}, {cx - hw, cy + hh},
            {cx - hw, cy - hh},  {cx + hw, cy - hh}, {cx + hw, cy}};
        const int seg_sub = std::max(1, n_ring / 4);
        for (size_t s = 0; s + 1 < corners.size(); ++s) {
            const int steps = (s == 0 || s == 4) ? std::max(1, seg_sub / 2) : seg_sub;
            for (int k = 0; k < steps; ++k) {
                double f = (double)k / (double)steps;
                pts_out.push_back({corners[s][0] + (corners[s + 1][0] - corners[s][0]) * f,
                                   corners[s][1] + (corners[s + 1][1] - corners[s][1]) * f});
            }
        }
    } else if (ptype == "polygon" || ptype == "polyline") {
        closed_out = prof.value("closed", ptype == "polygon");
        for (const auto &p : prof.at("points"))
            pts_out.push_back({p[0].get<double>(), p[1].get<double>()});
    } else {
        throw std::runtime_error("Unsupported var_section_sweep profile type: " + ptype);
    }
    if (pts_out.size() < 2)
        throw std::runtime_error("var_section_sweep profile produced fewer than 2 points");
}

static std::vector<V> extract_vss_trajectory_mm(const J &op, double scale_to_mm) {
    std::vector<V> pts;
    const J *pts_arr = nullptr;
    if (op.contains("trajectory_points") && op["trajectory_points"].is_array())
        pts_arr = &op["trajectory_points"];
    else if (op.contains("trajectory") && op["trajectory"].is_array() &&
             !op["trajectory"].empty() && op["trajectory"][0].is_array())
        pts_arr = &op["trajectory"];
    else if (op.contains("trajectory") && op["trajectory"].is_object() &&
             op["trajectory"].contains("points") && op["trajectory"]["points"].is_array())
        pts_arr = &op["trajectory"]["points"];

    if (pts_arr) {
        for (const auto &p : *pts_arr) {
            if (!p.is_array() || p.size() != 3)
                throw std::runtime_error("var_section_sweep trajectory points must be [x,y,z]");
            pts.push_back({p[0].get<double>(), p[1].get<double>(), p[2].get<double>()});
        }
        return pts;
    }

    if (!op.contains("trajectory"))
        throw std::runtime_error("var_section_sweep requires 'trajectory' or 'trajectory_points'");

    int cid = -1;
    const J &tr = op["trajectory"];
    if (tr.is_object() && tr.value("kind", "") == "curve" && tr.contains("id")) {
        cid = tr["id"].get<int>();
    } else {
        J refs = sketch_curve_refs(tr);
        if (!refs.empty() && refs[0].contains("id"))
            cid = refs[0]["id"].get<int>();
    }
    if (cid < 0)
        throw std::runtime_error("var_section_sweep could not resolve trajectory curve");
    ProCurve crv = nullptr;
    CK(ProCurveInit((ProSolid)board, cid, &crv));
    const int n_eval = 33;
    pts.reserve((size_t)n_eval);
    for (int i = 0; i < n_eval; ++i) {
        double t = (double)i / (double)(n_eval - 1);
        ProVector p = {};
        CK(ProCurveXyzdataEval(crv, t, p, nullptr, nullptr));
        pts.push_back({p[0] * scale_to_mm, p[1] * scale_to_mm, p[2] * scale_to_mm});
    }
    return pts;
}

static int build_planar_cap_quilt(const std::string &cap_label, const V &origin_mm, const V &u_ax,
                                  const V &v_ax, const V &n_ax,
                                  const std::vector<std::array<double, 2>> &pts_2d,
                                  double scale_to_mm) {
    V p0 = origin_mm;
    V p1 = add(origin_mm, scale(u_ax, 10.0));
    V p2 = add(origin_mm, scale(v_ax, 10.0));
    std::string pt_labels[3];
    V loc[3] = {p0, p1, p2};
    for (int i = 0; i < 3; ++i) {
        pt_labels[i] = cap_label + "_pt" + std::to_string(i + 1);
        J pop = {{"op", "datum_points"},
                 {"label", pt_labels[i]},
                 {"reference", {{"kind", "default_csys"}}},
                 {"points",
                  J::array({J{{"name", "p"},
                              {"position", xyz(scale(loc[i], 1.0 / scale_to_mm).data())}}})}};
        generic_points(pop);
    }
    J pl_op = {{"op", "datum_plane"},
               {"label", cap_label + "_pln"},
               {"reference",
                {{"kind", "through_points"},
                 {"points", J::array({pt_labels[0], pt_labels[1], pt_labels[2]})}}}};
    J pl_res = through_points_plane(pl_op);
    int sid = pl_res["plane_frame"]["surface_id"].get<int>();

    J poly_pts = J::array();
    for (const auto &pt : pts_2d)
        poly_pts.push_back(J::array({pt[0], pt[1]}));
    const std::string sk_lbl = cap_label + "_sk";
    J sk_op = {{"op", "sketch"},
               {"label", sk_lbl},
               {"plane",
                {{"reference", {{"kind", "surface"}, {"id", sid}}},
                 {"origin", xyz(origin_mm.data())},
                 {"u_axis", xyz(u_ax.data())},
                 {"v_axis", xyz(v_ax.data())}}},
               {"dimensioning", "coordinates"},
               {"geometry_tolerance_mm", 0.02},
               {"entities",
                J::array({J{{"type", "polyline"},
                            {"name", "cap_loop"},
                            {"points", std::move(poly_pts)},
                            {"closed", true}}})},
               {"constraints", J::array()},
               {"dimensions", J::array()}};
    sketch(sk_op);
    staged_operation_result = J::object();
    has_staged_operation_result = false;
    generic_fill({{"op", "surface_fill"}, {"label", cap_label}, {"sketch", sk_lbl}});
    if (!staged_operation_result.contains("quilt_id") ||
        !staged_operation_result["quilt_id"].is_number_integer())
        throw std::runtime_error("Failed to build planar cap quilt for " + cap_label);
    (void)n_ax;
    return staged_operation_result["quilt_id"].get<int>();
}

} // namespace

J generic_helical_sweep(const J &op) {
    const std::string label = op.at("label").get<std::string>();
    const double radius_mm = op.contains("radius_mm") ? op["radius_mm"].get<double>()
                                                      : op.at("radius").get<double>();
    const double end_radius_mm =
        op.contains("end_radius_mm")
            ? op["end_radius_mm"].get<double>()
            : (op.contains("end_radius") ? op["end_radius"].get<double>() : radius_mm);
    const double pitch_mm =
        op.contains("pitch_mm") ? op["pitch_mm"].get<double>() : op.at("pitch").get<double>();
    if (!(radius_mm > 0.0) || !(end_radius_mm > 0.0) || !(pitch_mm > 0.0))
        throw std::runtime_error("helical_sweep requires positive radius_mm, end_radius_mm, pitch_mm");

    double turns = 0.0;
    if (op.contains("turns") && op["turns"].is_number() && op["turns"].get<double>() > 0.0)
        turns = op["turns"].get<double>();
    else if (op.contains("height_mm") && op["height_mm"].is_number() &&
             op["height_mm"].get<double>() > 0.0)
        turns = op["height_mm"].get<double>() / pitch_mm;
    else if (op.contains("height") && op["height"].is_number() && op["height"].get<double>() > 0.0)
        turns = op["height"].get<double>() / pitch_mm;
    else
        turns = 2.0;

    V origin{0.0, 0.0, 0.0};
    if (op.contains("axis_origin") && op["axis_origin"].is_array() && op["axis_origin"].size() == 3)
        origin = vec(op["axis_origin"]);
    V axis_dir{0.0, 0.0, 1.0};
    if (op.contains("axis_dir") && op["axis_dir"].is_array() && op["axis_dir"].size() == 3)
        axis_dir = normalized(vec(op["axis_dir"]));

    const std::string handedness = op.value("handedness", std::string("right"));
    const double hand = (handedness == "left") ? -1.0 : 1.0;
    const std::string mode = op.value("mode", std::string("add"));
    const int spt = std::max(12, std::min(72, op.value("samples_per_turn", 24)));
    const int n_steps = std::max(8, std::min(360, static_cast<int>(std::ceil(turns * spt))));

    V ref_up = (std::fabs(axis_dir[0]) < 0.9) ? V{1.0, 0.0, 0.0} : V{0.0, 1.0, 0.0};
    V u_ax = normalized(add(ref_up, scale(axis_dir, -dot(ref_up, axis_dir))));
    V v_ax = normalized(cross(axis_dir, u_ax));
    const double two_pi = 2.0 * std::acos(-1.0);

    J pts_mm = J::array();
    for (int i = 0; i <= n_steps; ++i) {
        const double s = static_cast<double>(i) / static_cast<double>(n_steps);
        const double theta = hand * two_pi * turns * s;
        const double r = radius_mm + (end_radius_mm - radius_mm) * s;
        const double z = pitch_mm * turns * s;
        V p = add(origin, add(scale(axis_dir, z),
                              add(scale(u_ax, r * std::cos(theta)),
                                  scale(v_ax, r * std::sin(theta)))));
        pts_mm.push_back(J::array({p[0], p[1], p[2]}));
    }

    const std::string crv_lbl = label + "_helix_crv";
    staged_operation_result = J::object();
    has_staged_operation_result = false;
    generic_curve_from_points(
        {{"op", "curve_from_points"}, {"label", crv_lbl}, {"points", std::move(pts_mm)}, {"closed", false}});
    if (!staged_operation_result.contains("curve_id") ||
        !staged_operation_result["curve_id"].is_number_integer())
        throw std::runtime_error("helical_sweep failed to generate 3D helix trajectory curve");
    const int helix_cid = staged_operation_result["curve_id"].get<int>();

    J profile_ents = normalize_sweep_profile_entities(op.at("profile"));
    J sweep_op = {{"op", "sweep"},
                  {"label", label},
                  {"mode", mode},
                  {"trajectory", J::array({J{{"kind", "curve"}, {"id", helix_cid}}})},
                  {"profile", std::move(profile_ents)},
                  {"dimensioning", "autodim"}};
    if (op.contains("new_body"))
        sweep_op["new_body"] = op["new_body"];
    if (op.contains("body_id"))
        sweep_op["body_id"] = op["body_id"];
    if (op.contains("capped"))
        sweep_op["capped"] = op["capped"];

    J sweep_res = generic_sweep(sweep_op);
    sweep_res["implementation"] = "ibl_helix_curve_plus_sweep";
    sweep_res["helix_curve_id"] = helix_cid;
    sweep_res["radius_mm"] = radius_mm;
    sweep_res["end_radius_mm"] = end_radius_mm;
    sweep_res["pitch_mm"] = pitch_mm;
    sweep_res["turns"] = turns;
    sweep_res["handedness"] = handedness;
    sweep_res["mode"] = mode;
    return sweep_res;
}

J generic_var_section_sweep(const J &op) {
    const std::string label = op.at("label").get<std::string>();
    const std::string mode = op.value("mode", std::string("surface"));
    const auto units = inspect_length_units(board);
    const auto unit_scale = length_scale_to_mm(board, units);
    const double scale_to_mm = (unit_scale.known && unit_scale.scale > 0.0) ? unit_scale.scale : 1.0;

    std::vector<V> traj = extract_vss_trajectory_mm(op, scale_to_mm);
    if (traj.size() < 2)
        throw std::runtime_error("var_section_sweep trajectory requires at least 2 points");

    if (!op.contains("sections") || !op["sections"].is_array() || op["sections"].size() < 2)
        throw std::runtime_error("var_section_sweep requires at least 2 sections [{t, profile}]");

    struct VssSection {
        double t = 0.0;
        J profile;
        std::vector<std::array<double, 2>> pts_2d;
        bool closed = true;
    };
    std::vector<VssSection> secs;
    secs.reserve(op["sections"].size());
    const int n_ring = std::max(8, std::min(48, op.value("ring_samples", 24)));
    for (size_t i = 0; i < op["sections"].size(); ++i) {
        const auto &item = op["sections"][i];
        VssSection s;
        s.t = item.contains("t") && item["t"].is_number()
                  ? std::max(0.0, std::min(1.0, item["t"].get<double>()))
                  : (static_cast<double>(i) / static_cast<double>(op["sections"].size() - 1));
        s.profile = item.contains("profile") ? item["profile"] : item;
        sample_2d_section_profile(s.profile, n_ring, s.pts_2d, s.closed);
        secs.push_back(std::move(s));
    }
    std::sort(secs.begin(), secs.end(),
              [](const VssSection &a, const VssSection &b) { return a.t < b.t; });

    // Compute cumulative arc length and Bishop rotation-minimizing frames along trajectory
    std::vector<double> arc_s(traj.size(), 0.0);
    for (size_t i = 1; i < traj.size(); ++i) {
        V d = add(traj[i], scale(traj[i - 1], -1.0));
        arc_s[i] = arc_s[i - 1] + std::sqrt(dot(d, d));
    }
    const double total_len = arc_s.back();
    if (total_len <= 1e-6)
        throw std::runtime_error("var_section_sweep trajectory has zero length");

    std::vector<V> tangents(traj.size()), normals(traj.size()), binormals(traj.size());
    for (size_t i = 0; i < traj.size(); ++i) {
        V d = (i == 0)                  ? add(traj[1], scale(traj[0], -1.0))
              : (i + 1 == traj.size())  ? add(traj[i], scale(traj[i - 1], -1.0))
                                        : add(traj[i + 1], scale(traj[i - 1], -1.0));
        tangents[i] = normalized(d);
    }
    {
        V ref_up = (std::fabs(tangents[0][0]) < 0.9) ? V{1.0, 0.0, 0.0} : V{0.0, 1.0, 0.0};
        normals[0] = normalized(add(ref_up, scale(tangents[0], -dot(ref_up, tangents[0]))));
        binormals[0] = normalized(cross(tangents[0], normals[0]));
        for (size_t i = 1; i < traj.size(); ++i) {
            V axis = cross(tangents[i - 1], tangents[i]);
            double sin_a = std::sqrt(dot(axis, axis));
            double cos_a = std::max(-1.0, std::min(1.0, dot(tangents[i - 1], tangents[i])));
            if (sin_a > 1e-9) {
                V k = scale(axis, 1.0 / sin_a);
                double ang = std::atan2(sin_a, cos_a);
                double ca = std::cos(ang), sa = std::sin(ang);
                auto rot = [&](const V &v) -> V {
                    return add(scale(v, ca),
                               add(scale(cross(k, v), sa), scale(k, dot(k, v) * (1.0 - ca))));
                };
                normals[i] = normalized(rot(normals[i - 1]));
                normals[i] =
                    normalized(add(normals[i], scale(tangents[i], -dot(normals[i], tangents[i]))));
            } else {
                normals[i] = normals[i - 1];
            }
            binormals[i] = normalized(cross(tangents[i], normals[i]));
        }
    }

    auto eval_frame = [&](double t, V &pos, V &n_out, V &b_out, V &t_out) {
        double target_s = std::max(0.0, std::min(1.0, t)) * total_len;
        size_t seg = 0;
        while (seg + 1 < arc_s.size() - 1 && arc_s[seg + 1] < target_s)
            ++seg;
        double ds = arc_s[seg + 1] - arc_s[seg];
        double alpha = (ds > 1e-9) ? std::max(0.0, std::min(1.0, (target_s - arc_s[seg]) / ds)) : 0.0;
        pos = add(scale(traj[seg], 1.0 - alpha), scale(traj[seg + 1], alpha));
        t_out = normalized(add(scale(tangents[seg], 1.0 - alpha), scale(tangents[seg + 1], alpha)));
        V n_raw = add(scale(normals[seg], 1.0 - alpha), scale(normals[seg + 1], alpha));
        n_out = normalized(add(n_raw, scale(t_out, -dot(n_raw, t_out))));
        b_out = normalized(cross(t_out, n_out));
    };

    J loft_sections = J::array();
    std::vector<V> sec_pos(secs.size()), sec_n(secs.size()), sec_b(secs.size()), sec_t(secs.size());
    bool all_closed = true;
    for (size_t i = 0; i < secs.size(); ++i) {
        all_closed = all_closed && secs[i].closed;
        eval_frame(secs[i].t, sec_pos[i], sec_n[i], sec_b[i], sec_t[i]);
        J pts_3d = J::array();
        for (const auto &uv : secs[i].pts_2d) {
            V q = add(sec_pos[i], add(scale(sec_n[i], uv[0]), scale(sec_b[i], uv[1])));
            pts_3d.push_back(J::array({q[0], q[1], q[2]}));
        }
        const std::string clbl = label + "_vsec_" + std::to_string(i + 1);
        staged_operation_result = J::object();
        has_staged_operation_result = false;
        generic_curve_from_points({{"op", "curve_from_points"},
                                   {"label", clbl},
                                   {"points", std::move(pts_3d)},
                                   {"closed", secs[i].closed}});
        if (!staged_operation_result.contains("curve_id") ||
            !staged_operation_result["curve_id"].is_number_integer())
            throw std::runtime_error("var_section_sweep failed to create 3D section curve " +
                                     std::to_string(i));
        loft_sections.push_back(
            J{{"kind", "curve"}, {"id", staged_operation_result["curve_id"].get<int>()}});
    }

    const std::string loft_lbl = (mode == "surface") ? label : (label + "_quilt");
    staged_operation_result = J::object();
    has_staged_operation_result = false;
    generic_surface_loft({{"op", "surface_loft"},
                          {"label", loft_lbl},
                          {"sections", std::move(loft_sections)},
                          {"interpolation", secs.size() > 2 ? "smooth" : "straight"}});
    if (!staged_operation_result.contains("quilt_id") ||
        !staged_operation_result["quilt_id"].is_number_integer())
        throw std::runtime_error("var_section_sweep boundary blend failed to produce quilt");
    int side_quilt_id = staged_operation_result["quilt_id"].get<int>();
    int result_fid = staged_operation_result.value("feature_id", -1);

    if (mode == "surface") {
        J res = {{"implementation", "bishop_frame_vss_surface_loft"},
                 {"mode", "surface"},
                 {"section_count", (int)secs.size()},
                 {"quilt_id", side_quilt_id},
                 {"feature_id", result_fid}};
        return res;
    }

    if (!all_closed)
        throw std::runtime_error(
            "var_section_sweep mode='" + mode + "' requires closed section profiles for solidification");

    // Cap start & end sections, join into a closed quilt, and solidify (add / cut)
    int cap_start_q = build_planar_cap_quilt(label + "_cap0", sec_pos.front(), sec_n.front(),
                                             sec_b.front(), sec_t.front(), secs.front().pts_2d,
                                             scale_to_mm);
    int cap_end_q = build_planar_cap_quilt(label + "_cap1", sec_pos.back(), sec_n.back(),
                                           sec_b.back(), sec_t.back(), secs.back().pts_2d,
                                           scale_to_mm);
    staged_operation_result = J::object();
    has_staged_operation_result = false;
    generic_quilt_merge({{"op", "quilt_merge"},
                         {"label", label + "_m1"},
                         {"target", {{"kind", "quilt"}, {"id", side_quilt_id}}},
                         {"tool", {{"kind", "quilt"}, {"id", cap_start_q}}}});
    int merged1 = staged_operation_result.at("quilt_id").get<int>();

    staged_operation_result = J::object();
    has_staged_operation_result = false;
    generic_quilt_merge({{"op", "quilt_merge"},
                         {"label", label + "_m2"},
                         {"target", {{"kind", "quilt"}, {"id", merged1}}},
                         {"tool", {{"kind", "quilt"}, {"id", cap_end_q}}}});
    int closed_quilt = staged_operation_result.at("quilt_id").get<int>();

    J solid_op = {{"op", "solidify"},
                  {"label", label},
                  {"mode", mode},
                  {"side", "positive"},
                  {"reference", {{"kind", "quilt"}, {"id", closed_quilt}}}};
    if (op.contains("new_body"))
        solid_op["new_body"] = op["new_body"];
    if (op.contains("body_id"))
        solid_op["body_id"] = op["body_id"];
    staged_operation_result = J::object();
    has_staged_operation_result = false;
    generic_surface_solid(solid_op);
    int solid_fid = feature_id(label);
    return J{{"implementation", "bishop_frame_vss_loft_cap_solidify"},
             {"mode", mode},
             {"section_count", (int)secs.size()},
             {"closed_quilt_id", closed_quilt},
             {"feature_id", solid_fid}};
}
