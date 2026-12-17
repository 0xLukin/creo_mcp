// smt_flange.cpp - sheetmetal flange.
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

// DEV-051 T11 / FEAT-014: bend-end relief. The Creo 12.4 SDK exposes one relief
// compound per bend end (ProSmtFlangeWall.h PRO_E_SMT_BEND_RELIEF_SIDE1/SIDE2)
// with PRO_BEND_RLF_NONE/RIP/STRETCH/RECTANGULAR/OBROUND/PARAM. Only the pre-T11
// tree (both ends NONE) and a rectangular notch with an explicit blind width and
// depth are implemented. Width and depth stay absolute model units and are never
// scaled by the sheet thickness; corner relief, miter cuts and edge rips exist in
// the SDK but are deliberately absent here, so nothing is guessed from the edge
// or corner geometry.
struct FlangeReliefRequest {
    std::string type = "none";
    int type_code = PRO_BEND_RLF_NONE;
    std::string ends = "both";
    double width = 0;
    double depth = 0;
    bool side1 = false;
    bool side2 = false;
};

static FlangeReliefRequest flange_relief_request(const J &op) {
    FlangeReliefRequest request;
    if (!op.contains("relief") || op.at("relief").is_null())
        return request;
    const J &relief = op.at("relief");
    if (!relief.is_object())
        throw std::runtime_error("relief must be an object");
    request.type = relief.value("type", "none");
    request.ends = relief.value("ends", "both");
    request.type_code = bend_relief_type_code(request.type);
    if (request.type_code < 0)
        throw std::runtime_error("Unsupported sheetmetal flange relief type: " + request.type +
                                 " (supported: none, rip, stretch, rectangular, obround)");
    if (request.type_code == PRO_BEND_RLF_NONE) {
        if ((relief.contains("width") && !relief.at("width").is_null()) ||
            (relief.contains("depth") && !relief.at("depth").is_null()))
            throw std::runtime_error("relief type none cannot carry width or depth");
        if (request.ends != "both")
            throw std::runtime_error("relief type none has no ends to select");
        return request;
    }
    if (bend_relief_uses_dimensions(request.type_code)) {
        if (!relief.contains("width") || !relief.contains("depth"))
            throw std::runtime_error("relief type " + request.type +
                                     " requires width and depth in model units");
        request.width = relief.at("width").get<double>();
        request.depth = relief.at("depth").get<double>();
        if (!(request.width > 0))
            throw std::runtime_error("relief width must be greater than zero");
        if (!(request.depth >= 0))
            throw std::runtime_error("relief depth must be zero or greater");
    } else if ((relief.contains("width") && !relief.at("width").is_null()) ||
               (relief.contains("depth") && !relief.at("depth").is_null())) {
        throw std::runtime_error("relief type " + request.type + " cannot carry width or depth");
    }
    if (request.ends == "both")
        request.side1 = request.side2 = true;
    else if (request.ends == "side1")
        request.side1 = true;
    else if (request.ends == "side2")
        request.side2 = true;
    else
        throw std::runtime_error("relief ends must be both, side1 or side2");
    return request;
}

// FEAT-014 2026-11-06: the miter-cut route for a wall whose attachment-edge ends
// meet existing bends. ProSmtFlangeWall.h exposes PRO_E_SMT_MTR_CUTS on the same
// wall feature, so the cut is requested together with the flange instead of a
// separate ProSmtCornerRelief feature. Width/offset are written as BLIND
// (PRO_DIM_ENTER) so the literal value in model units is stored: the first live
// run wrote GAP, and Creo reset both types to PARAM with values 0, so GAP is not
// a literal-length type in this context. The live geometry meaning of the value
// is measured by the box driver before any capability is claimed.
struct FlangeMiterRequest {
    bool requested = false;
    double width = 0;
    double offset = 0;
};

static FlangeMiterRequest flange_miter_request(const J &op) {
    FlangeMiterRequest request;
    if (!op.contains("miter_cuts") || op.at("miter_cuts").is_null())
        return request;
    const J &miter = op.at("miter_cuts");
    if (!miter.is_object())
        throw std::runtime_error("miter_cuts must be an object with width and optional offset");
    if (miter.contains("type") && miter.at("type") != "gap")
        throw std::runtime_error("Unsupported sheetmetal flange miter_cuts type: " +
                                 miter.at("type").dump() + " (supported: gap)");
    request.requested = true;
    if (!miter.contains("width"))
        throw std::runtime_error("miter_cuts requires width in model units");
    request.width = miter.at("width").get<double>();
    request.offset = miter.contains("offset") ? miter.at("offset").get<double>() : request.width;
    if (!(request.width > 0))
        throw std::runtime_error("miter_cuts width must be greater than zero");
    if (!(request.offset >= 0))
        throw std::runtime_error("miter_cuts offset must be zero or greater");
    return request;
}

static void flange_relief_expect(const char *name, const J &side, bool enabled,
                                 const FlangeReliefRequest &request) {
    int expected_type = enabled ? request.type_code : PRO_BEND_RLF_NONE;
    int type = side.at("type").get<int>();
    bool ok = type == expected_type;
    if (ok && enabled && bend_relief_uses_dimensions(request.type_code)) {
        ok = side.at("depth_type").get<int>() == PRO_BEND_RLF_DEPTH_BLIND &&
             fabs(side.at("width_mm").get<double>() - request.width) <= 1e-6 &&
             fabs(side.at("depth_mm").get<double>() - request.depth) <= 1e-6;
    }
    if (ok)
        return;
    throw std::runtime_error(
        "flange relief did not persist into the created feature: " + std::string(name) +
        " recorded type=" + std::to_string(type) +
        " width=" + std::to_string(side.at("width_mm").get<double>()) +
        " depth_type=" + std::to_string(side.at("depth_type").get<int>()) +
        " depth=" + std::to_string(side.at("depth_mm").get<double>()) + "; requested " +
        (enabled ? request.type : "none") + " width=" + std::to_string(request.width) +
        " depth=" + std::to_string(request.depth));
}

// FEAT-014: Creo fills omitted tree elements with defaults, so the miter section is
// read back out of the created feature and the request-vs-created comparison fails
// the feature when the written values did not persist. KEEP_DEF_AREAS is left
// unset on purpose (the SDK marks it optional); the echo records what Creo stored
// so a default it applies is visible instead of guessed.
static J flange_miter_echo(ProElement miter) {
    int add = -1, width_type = -1, offset_type = -1;
    double width = 0, offset = 0;
    CK(ProElementIntegerGet(get_path(miter, J::array({PRO_E_SMT_MTR_CUTS_ADD})), nullptr, &add));
    CK(ProElementIntegerGet(
        get_path(miter, J::array({PRO_E_SMT_MTR_CUTS_WIDTH, PRO_E_SMT_MTR_CUTS_WIDTH_TYPE})),
        nullptr, &width_type));
    CK(ProElementDoubleGet(
        get_path(miter, J::array({PRO_E_SMT_MTR_CUTS_WIDTH, PRO_E_SMT_MTR_CUTS_WIDTH_VAL})),
        nullptr, &width));
    CK(ProElementIntegerGet(
        get_path(miter, J::array({PRO_E_SMT_MTR_CUTS_OFFSET, PRO_E_SMT_MTR_CUTS_OFFSET_TYPE})),
        nullptr, &offset_type));
    CK(ProElementDoubleGet(
        get_path(miter, J::array({PRO_E_SMT_MTR_CUTS_OFFSET, PRO_E_SMT_MTR_CUTS_OFFSET_VAL})),
        nullptr, &offset));
    return {{"add", add},
            {"width_type", width_type},
            {"width_mm", width},
            {"offset_type", offset_type},
            {"offset_mm", offset}};
}

static void flange_miter_expect(const J &echo, const FlangeMiterRequest &request) {
    if (echo.at("add").get<int>() == PRO_B_TRUE &&
        echo.at("width_type").get<int>() == PRO_MITER_CUT_WIDTH_TYPE_BLIND &&
        echo.at("offset_type").get<int>() == PRO_MITER_CUT_OFFSET_TYPE_BLIND &&
        fabs(echo.at("width_mm").get<double>() - request.width) <= 1e-6 &&
        fabs(echo.at("offset_mm").get<double>() - request.offset) <= 1e-6)
        return;
    throw std::runtime_error("flange miter cuts did not persist into the created feature: add=" +
                             std::to_string(echo.at("add").get<int>()) +
                             " width_type=" + std::to_string(echo.at("width_type").get<int>()) +
                             " width=" + std::to_string(echo.at("width_mm").get<double>()) +
                             " offset_type=" + std::to_string(echo.at("offset_type").get<int>()) +
                             " offset=" + std::to_string(echo.at("offset_mm").get<double>()) +
                             "; requested gap width=" + std::to_string(request.width) +
                             " offset=" + std::to_string(request.offset));
}

// DEV-051 T11 2026-10-30: the only measured value here stays the part thickness; the
// corner run and the two comparisons are request arithmetic against the T05 overlap
// bound ((height - radius) x thickness^2 at a shared corner), not native geometry.
static J flange_relief_record(const J &op, const FlangeReliefRequest &request) {
    J sides = J::array();
    for (int index = 0; index < 2; index++) {
        bool enabled = index ? request.side2 : request.side1;
        J row = {{"side", index ? "side2" : "side1"},
                 {"relief_type", enabled ? request.type : "none"}};
        if (enabled && bend_relief_uses_dimensions(request.type_code)) {
            row["width_mm"] = request.width;
            row["depth_type"] = "blind";
            row["depth_mm"] = request.depth;
        }
        sides.push_back(row);
    }
    double thickness = 0;
    bool thickness_known = part_thickness_read(&thickness);
    bool enabled = request.side1 || request.side2;
    double guard_extent = op.value("op", "") == "sheetmetal_flange_profile"
                              ? op.at("profile_guard_extent_mm").get<double>()
                              : op.at("height").get<double>();
    double corner_run = std::max(0.0, guard_extent - op["radius"].get<double>());
    return {{"type", request.type},
            {"ends", request.ends},
            {"sides", sides},
            {"part_thickness_mm", thickness_known ? J(thickness) : J()},
            {"corner_overlap_run_mm", corner_run},
            {"width_at_least_thickness",
             thickness_known && enabled ? J(request.width >= thickness) : J()},
            {"depth_covers_corner_run", enabled ? J(request.depth >= corner_run) : J()}};
}

// DEV-052 N05: forward declaration - the failing create path records the same
// edge forensics as the unhealthy-feature path below.
static J flange_edge_forensics(const J &op);

// DEV-051 T05/T11: a flange wall can only attach to an edge that borders a
// sheetmetal face, so record Creo's own sheetmetal typing of the body's surfaces and
// the attachment edge's sheetmetal contour code next to the element trees.
// DEV-052 N05: staged forensics must stay bounded. Every surface is still logged
// above; the staged record carries at most this many rows.
static const int FLANGE_EVIDENCE_MAX_SURFACES = 64;
static ProError smt_surface_type_cb(ProSurface s, ProError status, ProAppData data) {
    if (status)
        return PRO_TK_NO_ERROR;
    J *out = (J *)data;
    int id = -1;
    ProSurfaceIdGet(s, &id);
    ProSmtSurfType type = PRO_SMT_SURF_NON_SMT;
    ProError code = ProSmtSurfaceTypeGet((ProPart)board, s, &type);
    log("FLANGE_BODY_SURFACE id=%d smt_type=%d code=%d\n", id, (int)type, code);
    if (out->size() < FLANGE_EVIDENCE_MAX_SURFACES)
        out->push_back({{"id", id}, {"smt_type", (int)type}, {"code", code}});
    return PRO_TK_NO_ERROR;
}
// R10: resolves both edge reference shapes; defined with the geometry matcher
// below, declared here because the flange evidence helpers resolve first.
static ProSelection resolve_flange_edge(const J &edge_ref);
static void flange_attachment_evidence(const J &op, J *evidence) {
    try {
        ProSelection sel = resolve_flange_edge(op["edge"]);
        ProModelitem item;
        CK(ProSelectionModelitemGet(sel, &item));
        ProSelectionFree(&sel);
        ProEdge edge;
        CK(ProEdgeInit((ProSolid)board, item.id, &edge));
        ProEdge *contour = nullptr;
        ProError code = ProSmtedgeContourGet((ProPart)board, edge, &contour);
        int count = 0;
        if (!code) {
            CK(ProArraySizeGet((ProArray)contour, &count));
            ProArrayFree((ProArray *)&contour);
        }
        log("FLANGE_ATTACH_EDGE id=%d smt_contour_code=%d contour=%d\n", item.id, code, count);
        (*evidence)["attachment_edge"] = {
            {"id", item.id}, {"smt_edge_contour_code", code}, {"smt_edge_contour_count", count}};
    } catch (ProError code) {
        log("FLANGE_ATTACH_EDGE_FAILED=%d\n", code);
        (*evidence)["attachment_edge"] = {{"edge_error", code}};
    }
    try {
        auto body = active_body();
        J types = J::array();
        ProError code = ProSolidBodySurfaceVisit(&body, smt_surface_type_cb, &types);
        log("FLANGE_BODY_SURFACES code=%d count=%d\n", code, (int)types.size());
        (*evidence)["body_surface_code"] = code;
        (*evidence)["body_surfaces"] = types;
    } catch (ProError code) {
        log("FLANGE_BODY_SURFACES_FAILED=%d\n", code);
        (*evidence)["body_surface_code"] = code;
    }
}
// DEV-051 T05/T11 evidence: Creo answers the flange create with a bare -1
// (PRO_TK_GENERAL_ERROR) and an empty ProFeature error list, so neither the code nor
// the element errors name the rejected element. On the failing path only, this records
// both sides of the comparison the card asks for:
//   flange_attempt.xml  - the tree this implementation builds, before create;
//   flange_expected.xml - the tree Creo itself completes for a minimal incomplete
//                         flange feature (PRO_FEAT_CR_INCOMPLETE_FEAT + extract).
// Both files go to the job output directory and their paths, with every raw code, are
// staged into the failed operation record so the MCP result carries them. The probe
// feature is deleted again; a probe failure is logged and never replaces the original
// create error.
static void flange_tree_evidence(ProElement attempted, const J &op) {
    J evidence = J::object();
    flange_attachment_evidence(op, &evidence);
    try {
        evidence["edge_forensics"] = flange_edge_forensics(op);
    } catch (...) {
        log("FLANGE_EDGE_FORENSICS_FAILED=exception\n");
        evidence["edge_forensics"] = J();
    }
    auto dump = [&](ProElement root, const std::wstring &name, const std::string &key) {
        ProPath output;
        path(output, generic_job + L"\\output\\" + name);
        ProError code = ProElemtreeWrite(root, PRO_ELEMTREE_XML, output);
        log("FLANGE_TREE_%s code=%d file=%s\n", key.c_str(), code, utf8(output).c_str());
        evidence[key] = {{"code", code}, {"file", utf8(output)}};
    };
    dump(attempted, L"flange_attempt.xml", "attempted");
    ProElement probe = nullptr;
    try {
        probe = node(nullptr, PRO_E_FEATURE_TREE);
        integer(probe, PRO_E_FEATURE_TYPE, PRO_FEAT_WALL);
        integer(probe, PRO_E_SMT_WALL_TYPE, PRO_SMT_WALL_TYPE_FLANGE);
        integer(probe, PRO_E_SMT_FLANGE_TYPE, PRO_FLANGE_WALL_TYPE_2D_SWEPT);
        text(probe, PRO_E_STD_FEATURE_NAME,
             wide(op["label"].get<std::string>() + "_probe").c_str());
        ProFeature incomplete = create(probe, PRO_FEAT_CR_INCOMPLETE_FEAT);
        CK(ProElementFree(&probe));
        probe = nullptr;
        evidence["probe_feature_id"] = incomplete.id;
        ProElement expected = nullptr;
        ProError extracted =
            ProFeatureElemtreeExtract(&incomplete, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &expected);
        log("FLANGE_TREE_EXTRACT_INCOMPLETE_FEAT=%d\n", extracted);
        evidence["extract_code"] = extracted;
        if (!extracted && expected) {
            dump(expected, L"flange_expected.xml", "expected");
            ProFeatureElemtreeFree(&incomplete, expected);
        }
        ProIntlist ids = nullptr;
        CK(ProArrayAlloc(1, sizeof(int), 1, (ProArray *)&ids));
        ids[0] = incomplete.id;
        ProFeatureDeleteOptions *options = nullptr;
        CK(ProArrayAlloc(1, sizeof(ProFeatureDeleteOptions), 1, (ProArray *)&options));
        options[0] = PRO_FEAT_DELETE_NO_OPTS;
        ProError removed =
            ProFeatureWithoptionsDelete((ProSolid)board, ids, options, PRO_REGEN_NO_FLAGS);
        ProArrayFree((ProArray *)&ids);
        ProArrayFree((ProArray *)&options);
        log("FLANGE_TREE_PROBE_DELETE=%d\n", removed);
        evidence["probe_delete_code"] = removed;
    } catch (ProError code) {
        log("FLANGE_TREE_PROBE_FAILED=%d\n", code);
        evidence["probe_error"] = code;
        if (probe)
            ProElementFree(&probe);
    } catch (...) {
        log("FLANGE_TREE_PROBE_FAILED=exception\n");
        evidence["probe_error"] = "exception";
        if (probe)
            ProElementFree(&probe);
    }
    // DEV-052 N06: stage the evidence under the key the drivers read
    // (operations[].flange_failure_evidence). Staging the bare block flat made
    // the 2026-10-31 rerun report native_failure_evidence=null even though the
    // native log carried FLANGE_FAILURE_EVIDENCE.
    stage_operation_result({{"flange_failure_evidence", evidence}});
}

// DEV-052 N05 (2026-10-30): third-wall failure forensics. The 2026-10-30 live
// contrast proved the trigger - an attachment-edge end adjacent to an existing
// bend fails even alone - but not the mechanism: whether the section lands out of
// the bendable area or the wall material overlaps a neighbour is not decidable
// from a bare -1 or a status=6 result. These helpers record, on the failing path
// only and with every query failure left null, the measured facts N06 needs:
//   - the attachment edge's length and both end points (normalized params 0/1);
//   - the two faces sharing that edge with Creo's sheetmetal typing, and the
//     two contour-neighbour edges;
//   - the created feature's status and geometry item count right after the
//     regenerate (round six: PRO_FEAT_UNREGENERATED = 6, no geometry items);
//   - the sketch-frame section leg this implementation wrote (request echo; the
//     measured wall placement comes from the driver's inspection, not here).
// Nothing here changes create/regenerate behaviour, the health check verdict or
// the rollback; a forensics failure is logged and never replaces the original
// error.
static J flange_point_json(const ProVector &point, ProError code) {
    if (code)
        return J();
    return {{"x_mm", point[0]}, {"y_mm", point[1]}, {"z_mm", point[2]}};
}

// Reads a face's surface type and id for the adjacency diagnostics. Returns
// the ProSurfacedata type (PRO_SRF_* from ProSurfacedata.h) or -1 when the
// data cannot be read; *face_id is -1 when the id cannot be read.
static int flange_face_type_id(ProSurface face, int *face_id) {
    *face_id = -1;
    ProSurfaceIdGet(face, face_id);
    ProGeomitemdata *sdata = nullptr;
    if (ProSurfaceDataGet(face, &sdata) != PRO_TK_NO_ERROR || !sdata)
        return -1;
    ProSurfacedata *surf = PRO_SURF_DATA(sdata);
    int type = surf ? (int)surf->type : -1;
    ProGeomitemdataFree(&sdata);
    return type;
}

static J flange_edge_forensics(const J &op) {
    J evidence = J::object();
    ProSelection sel = resolve_flange_edge(op["edge"]);
    ProModelitem item;
    CK(ProSelectionModelitemGet(sel, &item));
    ProSelectionFree(&sel);
    ProEdge edge;
    CK(ProEdgeInit((ProSolid)board, item.id, &edge));
    evidence["id"] = item.id;
    double length = 0;
    ProError length_code = ProEdgeLengthEval(edge, &length);
    log("FLANGE_EDGE_FORENSICS id=%d length_code=%d\n", item.id, length_code);
    evidence["length_mm"] = length_code ? J() : J(length);
    ProVector start = {0, 0, 0}, start_d1, start_d2, start_dir;
    ProVector end = {0, 0, 0}, end_d1, end_d2, end_dir;
    ProError start_code = ProEdgeXyzdataEval(edge, 0.0, start, start_d1, start_d2, start_dir);
    ProError end_code = ProEdgeXyzdataEval(edge, 1.0, end, end_d1, end_d2, end_dir);
    log("FLANGE_EDGE_FORENSICS end_code=%d,%d\n", start_code, end_code);
    evidence["end0_mm"] = flange_point_json(start, start_code);
    evidence["end1_mm"] = flange_point_json(end, end_code);
    ProEdge neighbour1 = nullptr, neighbour2 = nullptr;
    ProSurface face1 = nullptr, face2 = nullptr;
    ProError neighbours_code = ProEdgeNeighborsGet(edge, &neighbour1, &neighbour2, &face1, &face2);
    evidence["neighbors_code"] = neighbours_code;
    if (neighbours_code) {
        log("FLANGE_EDGE_FORENSICS neighbors_code=%d\n", neighbours_code);
        evidence["adjacent_faces"] = J();
        evidence["adjacent_edges"] = J();
        return evidence;
    }
    J faces = J::array();
    for (ProSurface face : {face1, face2}) {
        int id = -1;
        ProSmtSurfType type = PRO_SMT_SURF_NON_SMT;
        ProError id_code = ProSurfaceIdGet(face, &id);
        ProError type_code = ProSmtSurfaceTypeGet((ProPart)board, face, &type);
        faces.push_back({{"id", id_code ? J() : J(id)},
                         {"smt_type", type_code ? J() : J((int)type)},
                         {"type_code", type_code}});
    }
    J edges = J::array();
    for (ProEdge neighbour : {neighbour1, neighbour2}) {
        int id = -1;
        ProError id_code = ProEdgeIdGet(neighbour, &id);
        edges.push_back({{"id", id_code ? J() : J(id)}, {"id_code", id_code}});
    }
    evidence["adjacent_faces"] = faces;
    evidence["adjacent_edges"] = edges;
    return evidence;
}

static void flange_created_feature_evidence(const J &op, const ProFeature &created) {
    ProFeature feature = created;
    ProFeatStatus status = PRO_FEAT_INACTIVE;
    ProError status_code = ProFeatureStatusGet(&feature, &status);
    if (status_code)
        log("FLANGE_CREATED_STATUS_QUERY code=%d\n", status_code);
    if (status_code || status == PRO_FEAT_ACTIVE)
        return; // healthy or unqueryable: the shared health check stays the judge
    J evidence = J::object();
    evidence["stage"] = "after_regenerate";
    evidence["feature_status"] = (int)status;
    evidence["feature_status_name"] = status == PRO_FEAT_UNREGENERATED ? "unregenerated" : "other";
    evidence["feature_id"] = feature.id;
    J geometry = J::array();
    ProError geometry_code =
        ProFeatureGeomitemVisit(&feature, PRO_TYPE_UNUSED, collect_geom_ids, nullptr, &geometry);
    evidence["geometry_visit_code"] = geometry_code;
    evidence["geometry_item_count"] = geometry.size();
    log("FLANGE_CREATED_UNHEALTHY id=%d status=%d geometry=%d geom_code=%d\n", feature.id,
        (int)status, (int)geometry.size(), geometry_code);
    try {
        evidence["edge_forensics"] = flange_edge_forensics(op);
        if (op.value("op", "") == "sheetmetal_flange_profile") {
            evidence["section_request"] = {
                {"profile", op.at("profile")},
                {"request_derived_guard_extent_mm", op.at("profile_guard_extent_mm")},
                {"note", "request bound only; no observed wall height"}};
        } else {
            double a = op["angle"].get<double>() * acos(-1.0) / 180;
            double h = op["height"].get<double>();
            evidence["section_leg_sketch"] = {
                {"leg_dx", h * sin(a)},
                {"leg_dy", h * cos(a)},
                {"angle_deg", op["angle"]},
                {"height_mm", h},
                {"note", "request echo of the sketch-frame leg; measured wall placement comes "
                         "from the driver's inspection, not from here"}};
        }
    } catch (...) {
        log("FLANGE_EDGE_FORENSICS_FAILED=exception\n");
        evidence["edge_forensics"] = J();
    }
    log("FLANGE_FAILURE_EVIDENCE=%s\n", evidence.dump().c_str());
    // DEV-052 N06: nested under the key the drivers read; see the note in
    // flange_tree_evidence about the flat-staging propagation gap.
    stage_operation_result({{"flange_failure_evidence", evidence}});
}

// DEV-052 N06 (FEAT-014): the 2026-10-31 N05 rerun proved, on real plate-top
// edges, that a flange whose attachment-edge end abuts an existing bend fails
// inside regeneration (feature_status=6, geometry_item_count=0) while the free
// edge builds, and the failure evidence cannot separate section overrun from
// neighbouring-material overlap - the SDK offers no proven corner relief/miter
// API for this create path. This pre-check therefore repairs nothing. Before
// any element tree exists it looks for the confirmed trigger shape at each end
// of the attachment edge and requires BOTH positive signals:
//   1. adjacency - an edge meeting the attachment edge at that end (vertex
//      fan, ProEdgeVertexdataGet) is an arc that borders a cylindrical face
//      (the bend region's boundary);
//   2. consumption - the arc radius stays within the bend-setback bound
//      radius <= 2*(radius + thickness) + tolerance, so the end was consumed by
//      a bend and not by unrelated curvature. The confirmed 2026-10-31 walls
//      consumed exactly radius+thickness = 3.54 mm of flat per end against the
//      2*(2.54+1) = 7.08 mm bound; for bends up to 90 degrees the flat setback
//      never exceeds the outside arc radius, so the radius bound implements the
//      prescribed "edge shortening <= 2*(R+t) + tolerance" conservatively.
// One end suffices: the live contrast showed a single adjacent end already
// fails the wall. Every query failure, a missing part thickness (read through
// part_thickness_read, which BUG-032 notes can be the part-level default rather
// than the wall thickness - the bound is deliberately generous) or a straight
// neighbour leaves the check silent and returns an empty object, so free-edge
// walls (the T03 first-wall contract included) keep the old behaviour exactly.
// The rejection itself happens in generic_sheetmetal_flange, which stages this
// evidence under flange_failure_evidence and fails the job with
// failure_reason=adjacent_bend_ends before any feature is created.
static const double FLANGE_ADJACENT_BEND_TOLERANCE_MM = 1e-3;

static J flange_adjacent_bend_end_evidence(const J &op, int edge_id) {
    J evidence = J::object();
    try {
        double radius = op["radius"].get<double>();
        double thickness = 0;
        bool thickness_known = part_thickness_read(&thickness);
        if (!thickness_known) {
            log("FLANGE_ADJACENT_BEND skip=thickness_unknown\n");
            return J::object();
        }
        double bound = 2 * (radius + thickness) + FLANGE_ADJACENT_BEND_TOLERANCE_MM;
        ProEdge edge;
        CK(ProEdgeInit((ProSolid)board, edge_id, &edge));
        double length = 0;
        ProError length_code = ProEdgeLengthEval(edge, &length);
        ProVector end0, d0a, d0b, d0c, end1, d1a, d1b, d1c;
        ProError end0_code = ProEdgeXyzdataEval(edge, 0.0, end0, d0a, d0b, d0c);
        ProError end1_code = ProEdgeXyzdataEval(edge, 1.0, end1, d1a, d1b, d1c);
        J ends = J::array({{{"end", 0},
                            {"point_mm", flange_point_json(end0, end0_code)},
                            {"adjacent_bend_end", false}},
                           {{"end", 1},
                            {"point_mm", flange_point_json(end1, end1_code)},
                            {"adjacent_bend_end", false}}});
        bool any_hit = false;
        // ProEdge.h semantics, verified against the SDK header (2026-10-31):
        // ProEdgeNeighborsGet's p_edge1/p_edge2 are "the next edge in the
        // contour on p_face1/p_face2" - the contour walk direction is a face
        // storage detail, so BOTH returned edges can sit at the SAME end of
        // the input edge. The 2026-10-31 live rerun hit exactly that on
        // plate-top edge 197: neighbours 207/104 both resolved to the free
        // corner, the bend-side arc was never examined, and unmatched=0 only
        // meant "matched some end". ProEdgeVertexdataGet is the documented
        // per-end primitive - for PRO_EDGE_START / PRO_EDGE_END it returns
        // every edge meeting at that end (p_vertex_arr) plus the surfaces
        // adjacent to those edges (p_surf_arr) - which is the enumeration the
        // adjacency criterion always meant.
        for (ProType end_query : {PRO_EDGE_START, PRO_EDGE_END}) {
            int which = end_query == PRO_EDGE_START ? 0 : 1;
            ProEdgelist end_edges = nullptr;
            ProType *end_types = nullptr;
            ProSurflist end_surfs = nullptr;
            int end_count = 0;
            ProError vertex_code = ProEdgeVertexdataGet(edge, end_query, &end_edges, &end_types,
                                                        &end_surfs, &end_count);
            if (vertex_code) {
                log("FLANGE_ADJACENT_BEND end=%d vertex_code=%d\n", which, vertex_code);
                continue;
            }
            std::string end_faces;
            for (int i = 0; i < end_count && i < 16; ++i) {
                int face_id = -1;
                int face_type = flange_face_type_id(end_surfs[i], &face_id);
                end_faces += (end_faces.empty() ? "" : ";");
                end_faces += std::to_string(face_id) + ":" + std::to_string(face_type);
            }
            log("FLANGE_ADJACENT_BEND_END end=%d edges=%d faces=%s\n", which, end_count,
                end_faces.c_str());
            bool end_hit = ends[which].value("adjacent_bend_end", false);
            for (int i = 0; i < end_count && i < 16; ++i) {
                ProEdge nb = end_edges[i];
                int nb_id = -1;
                ProEdgeIdGet(nb, &nb_id);
                if (nb_id == edge_id)
                    continue; // the attachment edge meets at its own end
                ProGeomitemdata *data = nullptr;
                ProError data_code = ProEdgeDataGet(nb, &data);
                ProCurvedata *curve = data ? PRO_CURVE_DATA(data) : nullptr;
                // ProCurvedata is a union (ProCurvedata.h) - it has no top-level
                // "type" member; the SDK accessor ProCurvedataTypeGet reads the
                // type shared by every union arm (ProObjects.h: PRO_ENT_ARC = 3).
                ProEnttype curve_ent = PRO_ENT_NONE;
                int curve_type =
                    (curve && ProCurvedataTypeGet(curve, &curve_ent) == PRO_TK_NO_ERROR)
                        ? (int)curve_ent
                        : -1;
                double arc_radius = 0;
                ProVector arc_v1, arc_v2, arc_origin;
                double arc_start = 0, arc_end = 0;
                bool is_arc = !data_code && curve && curve_type == PRO_ENT_ARC &&
                              ProArcdataGet(curve, arc_v1, arc_v2, arc_origin, &arc_start, &arc_end,
                                            &arc_radius) == PRO_TK_NO_ERROR;
                // The neighbour edge's own two faces: ProEdge.h documents
                // ProEdgeNeighborsGet's p_face1/p_face2 as the input edge's
                // adjacent surfaces ("The first/second adjacent surface"), so
                // calling it on the neighbour returns exactly the faces that
                // neighbour borders - the cylinder check keeps its pairing to
                // the arc instead of scanning the whole vertex fan.
                J bend_faces = J::array();
                std::string nb_faces;
                {
                    ProEdge fa1 = nullptr, fa2 = nullptr;
                    ProSurface sfa = nullptr, sfb = nullptr;
                    ProError nb_faces_code = ProEdgeNeighborsGet(nb, &fa1, &fa2, &sfa, &sfb);
                    if (nb_faces_code) {
                        nb_faces = "code=" + std::to_string((int)nb_faces_code);
                    } else {
                        for (ProSurface face : {sfa, sfb}) {
                            if (!face)
                                continue;
                            int face_id = -1;
                            int face_type = flange_face_type_id(face, &face_id);
                            nb_faces += (nb_faces.empty() ? "" : ";");
                            nb_faces += std::to_string(face_id) + ":" + std::to_string(face_type);
                            if (face_type == PRO_SRF_CYL)
                                bend_faces.push_back(face_id);
                        }
                    }
                }
                if (data)
                    ProGeomitemdataFree(&data);
                bool adjacent = is_arc && !bend_faces.empty() && arc_radius <= bound;
                log("FLANGE_ADJACENT_BEND_NB end=%d id=%d curve_type=%d is_arc=%d "
                    "radius=%.4f faces=%s\n",
                    which, nb_id, curve_type, is_arc ? 1 : 0, is_arc ? arc_radius : 0.0,
                    nb_faces.c_str());
                // Keep the first adjacency hit's evidence for this end: a
                // later non-adjacent neighbour (e.g. the straight edge after
                // the bend arc in the vertex fan) must not overwrite the arc's
                // radius with null - the summary reads it as a number.
                if (!end_hit || adjacent) {
                    J row = {{"neighbor_edge_id", nb_id},
                             {"neighbor_edge_type", curve_type},
                             {"neighbor_arc", is_arc},
                             {"neighbor_radius_mm", is_arc ? J(arc_radius) : J()},
                             {"radius_bound_mm", bound},
                             {"bend_face_ids", bend_faces},
                             {"adjacent_bend_end", adjacent}};
                    row["point_mm"] = ends[which].at("point_mm");
                    ends[which].update(row);
                }
                if (adjacent) {
                    end_hit = true;
                    any_hit = true;
                }
                ends[which]["adjacent_bend_end"] = end_hit;
            }
            ProArrayFree((ProArray *)&end_edges);
            ProArrayFree((ProArray *)&end_types);
            ProArrayFree((ProArray *)&end_surfs);
        }
        log("FLANGE_ADJACENT_BEND edge=%d end0=%d end1=%d\n", edge_id,
            ends[0].value("adjacent_bend_end", false) ? 1 : 0,
            ends[1].value("adjacent_bend_end", false) ? 1 : 0);
        if (!any_hit)
            return J::object();
        evidence["stage"] = "before_create";
        evidence["edge_id"] = edge_id;
        evidence["edge_length_mm"] = length_code ? J() : J(length);
        evidence["radius_mm"] = radius;
        evidence["part_thickness_mm"] = thickness;
        evidence["radius_bound_mm"] = bound;
        evidence["tolerance_mm"] = FLANGE_ADJACENT_BEND_TOLERANCE_MM;
        evidence["ends"] = ends;
        return evidence;
    } catch (ProError code) {
        log("FLANGE_ADJACENT_BEND_FAILED=%d\n", code);
        return J::object();
    } catch (...) {
        log("FLANGE_ADJACENT_BEND_FAILED=exception\n");
        return J::object();
    }
}

static std::string flange_adjacent_ends_summary(const J &evidence) {
    std::string summary;
    // Copy, not pointer: value() returns a temporary that would dangle in a
    // pointer initializer_list before the loop body runs.
    const J rows = evidence.value("ends", J::array());
    for (const auto &row : rows) {
        if (!row.value("adjacent_bend_end", false))
            continue;
        summary += (summary.empty() ? "" : "; ");
        summary += "end";
        summary += row.contains("end") && row["end"].is_number()
                       ? std::to_string(row["end"].get<int>())
                       : std::string("?");
        summary += ": neighbour arc edge ";
        summary += row.contains("neighbor_edge_id") && row["neighbor_edge_id"].is_number()
                       ? std::to_string(row["neighbor_edge_id"].get<int>())
                       : std::string("?");
        summary += " radius ";
        summary += row.contains("neighbor_radius_mm") && row["neighbor_radius_mm"].is_number()
                       ? std::to_string(row["neighbor_radius_mm"].get<double>())
                       : std::string("?");
        summary += " mm within the bend-setback bound ";
        summary += row.contains("radius_bound_mm") && row["radius_bound_mm"].is_number()
                       ? std::to_string(row["radius_bound_mm"].get<double>())
                       : std::string("?");
        summary += " mm, bend faces ";
        summary += row["bend_face_ids"].dump();
    }
    return summary;
}

// R09 (FEAT-014, 0.13.0 feedback §3.3): the pre-create error must not hand a
// native_planar model the conversion-only wall_contract recipe. The first-wall
// source is recorded in the model's aliases: wall_contract only for the
// thin-extrusion conversion (creo_sheetmetal_wall), planar_wall only for
// creo_sheetmetal_planar_wall. When neither is present the source is unknown,
// so no first-wall recipe is offered instead of defaulting to the old one.
static std::string flange_first_wall_guide() {
    bool planar = false, conversion = false;
    for (auto item = aliases.begin(); item != aliases.end(); ++item) {
        const J &record = item.value();
        if (!record.is_object())
            continue;
        if (record.contains("planar_wall") && record["planar_wall"].is_object())
            planar = true;
        if (record.contains("wall_contract") && record["wall_contract"].is_object())
            conversion = true;
    }
    if (planar && !conversion)
        return "This model's first wall was created by creo_sheetmetal_planar_wall "
               "(template='native_planar'); that wall's result carries the measured frame "
               "(origin/u_axis/v_axis/normal) and envelope. Pick an edge on a green/white wall "
               "face boundary of that wall; this model has no wall_contract.";
    if (conversion && !planar)
        return "Frame contract: depth grows one-sided along the signed sketch normal and "
               "thickness is the sheet gauge spread centered on the sketch line, so the "
               "green/white wall faces are the gauge faces (see wall_contract.wall_face_ids). "
               "To build a horizontal base plate whose large faces are the wall faces, sketch "
               "on the YZ plane (or a YZ plane with offset) one line along +Y and call "
               "sheetmetal_wall with depth=plate size along the normal and thickness=sheet "
               "thickness; the frozen recipe with coordinates is "
               "examples/sheetmetal_base_yz.json. Confirm the result via wall_contract.frame "
               "and wall_face_ids before attaching flanges.";
    return "This model does not report which first wall created it, so no first-wall recipe is "
           "given here. Re-read the wall faces with creo_inspect_model and pick an edge on a "
           "green/white wall face boundary.";
}

static std::string flange_edge_reference_contract() {
    const int index = generated_identity_index();
    return "operations[i].edge must be {kind:'edge',id:N} whose id is the current edge id read "
           "from creo_inspect_model, or {kind:'edge_geometry',endpoints_mm:[[x,y,z],[x,y,z]],"
           "tolerance_mm:1e-6} whose two straight-edge endpoints match exactly one current model "
           "edge; here i=" +
           std::to_string(index) + " (operations[" + std::to_string(index) + "].edge)";
}

// R10: edge ids change whenever the model rebuilds, so a plan that must keep
// targeting one physical edge can name its two straight-edge endpoints in
// millimetres instead. The match is undirected, must be unique and is re-queried
// on every operation; non-straight edges and an unknown model length unit are
// refused rather than guessed. {kind:'edge',id:N} keeps working unchanged.
struct FlangeEdgeScan {
    V points[2];
    double tolerance = 1e-6;
    double scale = 1;
    std::set<int> seen;
    std::set<int> matches;
    std::vector<geometry_diagnostics::Candidate> candidates;
    int straight = 0;
};
static bool flange_point_within(const V &actual, const V &expected, double tolerance) {
    return fabs(actual[0] - expected[0]) <= tolerance &&
           fabs(actual[1] - expected[1]) <= tolerance && fabs(actual[2] - expected[2]) <= tolerance;
}
static ProError flange_match_edge(ProEdge edge, ProError status, ProAppData data) {
    auto *scan = (FlangeEdgeScan *)data;
    int id = -1;
    if (status || ProEdgeIdGet(edge, &id))
        return PRO_TK_NO_ERROR;
    ProGeomitemdata *geometry = nullptr;
    if (ProEdgeDataGet(edge, &geometry) || !geometry)
        return PRO_TK_NO_ERROR;
    Pro3dPnt start = {}, end = {};
    auto curve = geometry->data.p_curve_data;
    bool straight = curve && !ProLinedataGet(curve, start, end);
    ProGeomitemdataFree(&geometry);
    if (!straight || !scan->seen.insert(id).second)
        return PRO_TK_NO_ERROR;
    scan->straight++;
    V first = {start[0] * scan->scale, start[1] * scan->scale, start[2] * scan->scale};
    V second = {end[0] * scan->scale, end[1] * scan->scale, end[2] * scan->scale};
    scan->candidates.push_back(geometry_diagnostics::candidate(id, first, second, scan->points));
    if ((flange_point_within(first, scan->points[0], scan->tolerance) &&
         flange_point_within(second, scan->points[1], scan->tolerance)) ||
        (flange_point_within(second, scan->points[0], scan->tolerance) &&
         flange_point_within(first, scan->points[1], scan->tolerance)))
        scan->matches.insert(id);
    return PRO_TK_NO_ERROR;
}
struct FlangeSurfaceScan {
    ProSurface surface;
    FlangeEdgeScan *scan;
};
static ProError flange_match_contour(ProContour contour, ProError status, ProAppData data) {
    if (status)
        return PRO_TK_NO_ERROR;
    auto *context = (FlangeSurfaceScan *)data;
    return ProContourEdgeVisit(context->surface, contour, flange_match_edge, nullptr,
                               context->scan);
}
static ProError flange_match_surface(ProSurface surface, ProError status, ProAppData data) {
    if (status)
        return PRO_TK_NO_ERROR;
    FlangeSurfaceScan context{surface, (FlangeEdgeScan *)data};
    return ProSurfaceContourVisit(surface, flange_match_contour, nullptr, &context);
}
int flange_geometry_edge_id(const J &edge_ref) {
    FlangeEdgeScan scan;
    scan.tolerance = edge_ref.value("tolerance_mm", 1e-6);
    for (int end = 0; end < 2; end++) {
        auto point = edge_ref.at("endpoints_mm").at(end);
        scan.points[end] = {point.at(0).get<double>(), point.at(1).get<double>(),
                            point.at(2).get<double>()};
    }
    InspectionLengthUnits units = inspect_length_units((ProMdl)board);
    MillimeterScale scale = length_scale_to_mm((ProMdl)board, units);
    if (!scale.known)
        throw std::runtime_error(
            "sheetmetal_flange edge_geometry cannot convert the model length unit to "
            "millimetres; pass {kind:'edge',id:N} from creo_inspect_model instead");
    scan.scale = scale.scale;
    ProSolidBody *bodies = nullptr;
    int count = 0;
    CK(ProSolidBodiesCollect((ProSolid)board, &bodies));
    CK(ProArraySizeGet((ProArray)bodies, &count));
    for (int index = 0; index < count; index++) {
        ProSolidBodyState state;
        CK(ProSolidBodyStateGet(&bodies[index], &state));
        if (state != PRO_BODY_STATE_ACTIVE)
            continue;
        CK(ProSolidBodySurfaceVisit(&bodies[index], flange_match_surface, (ProAppData)&scan));
    }
    auto point_text = [&scan](int end) {
        return "[" + std::to_string(scan.points[end][0]) + ", " +
               std::to_string(scan.points[end][1]) + ", " + std::to_string(scan.points[end][2]) +
               "]";
    };
    log("FLANGE_EDGE_GEOMETRY straight=%d matches=%d tolerance=%.9f\n", scan.straight,
        (int)scan.matches.size(), scan.tolerance);
    if (scan.matches.size() == 1)
        return *scan.matches.begin();
    if (scan.matches.empty()) {
        std::string nearest;
        J nearest_edges = J::array();
        auto mm = [](double value) {
            std::ostringstream stream;
            stream << std::setprecision(12) << value;
            return stream.str();
        };
        for (const auto &item : geometry_diagnostics::nearest_candidates(scan.candidates)) {
            nearest_edges.push_back(
                {{"id", item.id},
                 {"endpoints_mm", J::array({J::array({item.endpoints[0][0], item.endpoints[0][1],
                                                      item.endpoints[0][2]}),
                                            J::array({item.endpoints[1][0], item.endpoints[1][1],
                                                      item.endpoints[1][2]})})},
                 {"endpoint_errors_mm",
                  J::array({item.endpoint_errors_mm[0], item.endpoint_errors_mm[1]})}});
            auto point = [&mm](const geometry_diagnostics::Point &value) {
                return "[" + mm(value[0]) + ", " + mm(value[1]) + ", " + mm(value[2]) + "]";
            };
            nearest += (nearest.empty() ? "" : "; ") + std::string("id=") +
                       std::to_string(item.id) + " endpoints_mm=" + point(item.endpoints[0]) + "," +
                       point(item.endpoints[1]) + " endpoint_errors_mm=[" +
                       mm(item.endpoint_errors_mm[0]) + ", " + mm(item.endpoint_errors_mm[1]) + "]";
        }
        stage_operation_result({{"edge_geometry_diagnostic",
                                 {{"nearest_edges", nearest_edges},
                                  {"tolerance_mm", scan.tolerance},
                                  {"candidate_limit", 5},
                                  {"straight_edge_count", scan.straight}}}});
        throw std::runtime_error(
            "sheetmetal_flange edge_geometry endpoints " + point_text(0) + " and " + point_text(1) +
            " matched none of the " + std::to_string(scan.straight) +
            " straight model edges (tolerance_mm=" + std::to_string(scan.tolerance) +
            "); nearest straight edges (diagnostic only; endpoint errors use the best "
            "undirected one-to-one request pairing): " +
            (nearest.empty() ? "none" : nearest) +
            "; edge ids and geometry change when the model rebuilds, so re-read "
            "creo_inspect_model edges[].start/end and pass current coordinates");
    }
    std::string ids;
    for (int id : scan.matches)
        ids += (ids.empty() ? "" : ", ") + std::to_string(id);
    throw std::runtime_error(
        "sheetmetal_flange edge_geometry endpoints " + point_text(0) + " and " + point_text(1) +
        " matched " + std::to_string(scan.matches.size()) + " edges (ids " + ids +
        "); use a smaller tolerance_mm or endpoints that belong to exactly one edge");
}
static ProSelection resolve_flange_edge(const J &edge_ref) {
    std::string kind = edge_ref.value("kind", "");
    if (kind == "edge")
        return resolve(edge_ref);
    if (kind == "geometry_selector") {
        if (edge_ref.value("target", "") != "edge")
            throw std::runtime_error(
                "sheetmetal_flange geometry_selector must target an edge, not a surface");
        return resolve(edge_ref);
    }
    return selection(flange_geometry_edge_id(edge_ref), PRO_EDGE);
}

void generic_sheetmetal_flange(const J &input_op) {
    J op = input_op;
    // MCP-P10-01 direct fix (2026-12-05): a flange whose attachment edge ends
    // inside the sheet used to trim the adjacent same-side material (live P10:
    // the Y envelope shrank by 6.35 mm). The native bend-end rip relief keeps
    // that strip (probe: adjacent_material=status none, envelope 44.65x41x30).
    // The rip is not free on every shape: a P08 lip whose edge ends in corner
    // rounds changed volume/surface by ~0.02 % with an eager rip. The fix is
    // therefore lazy: build the pre-fix no-relief tree first, keep it when the
    // receipt finds no adjacent loss, and only when loss is detected delete that
    // feature and rebuild once with rip/both. Explicit relief and
    // auto_relief=false bypass the probe entirely.
    const bool auto_relief_requested =
        (!op.contains("relief") || op.at("relief").is_null()) && op.value("auto_relief", true);
    bool auto_relief_applied = op.value("_auto_relief_retry", false);
    if (auto_relief_applied)
        log("FLANGE_AUTO_RELIEF_RETRY type=rip ends=both\n");
    bool profile_candidate = op.value("op", "") == "sheetmetal_flange_profile";
    J candidate_section;
    if (profile_candidate) {
        if (op.contains("height") || op.contains("angle"))
            throw std::runtime_error("profile flange forbids height/angle");
        // This candidate is only admitted on actual millimeter models. A failed
        // SDK units query propagates; unknown/non-mm never receives mm coordinates.
        ProUnitsystem units;
        ProUnititem length_unit;
        CK(ProMdlPrincipalunitsystemGet(board, &units));
        CK(ProUnitsystemUnitGet(&units, PRO_UNITTYPE_LENGTH, &length_unit));
        if (wcscmp(length_unit.name, L"mm"))
            throw std::runtime_error("profile flange requires actual mm model units");
        double extent;
        candidate_section = flange_profile_request(op.at("profile"), extent);
        op["profile_guard_extent_mm"] = extent;
    } else if (op.contains("profile")) {
        throw std::runtime_error("legacy flange forbids raw profile payload");
    }
    // Validate the relief request before any feature exists so an unsupported
    // combination cannot leave a created-but-wrong wall behind.
    FlangeReliefRequest relief_request = flange_relief_request(op);
    // FEAT-014: the miter request is the only documented release for the
    // adjacent-bend-ends guard below; it is validated here for the same reason.
    FlangeMiterRequest miter_request = flange_miter_request(op);
    J adjacent_allowed;
    int edge_id = -1;
    // R09/R10: name the plan position and the accepted reference shapes before
    // the generic resolver can answer with a bare {kind:...} message.
    {
        J edge_ref = op.value("edge", J());
        bool valid =
            edge_ref.is_object() && edge_ref.contains("kind") && edge_ref["kind"].is_string();
        if (valid && edge_ref["kind"] == "edge")
            valid = edge_ref.contains("id") && edge_ref["id"].is_number_integer() &&
                    edge_ref["id"].get<long long>() >= 0 &&
                    edge_ref["id"].get<long long>() <= 2147483647LL;
        else if (valid && edge_ref["kind"] == "edge_geometry") {
            J endpoints = edge_ref.contains("endpoints_mm") ? edge_ref["endpoints_mm"] : J::array();
            valid = endpoints.is_array() && endpoints.size() == 2;
            for (auto point : endpoints) {
                valid = valid && point.is_array() && point.size() == 3;
                for (auto coordinate : point)
                    valid =
                        valid && coordinate.is_number() && std::isfinite(coordinate.get<double>());
            }
            double tolerance = edge_ref.value("tolerance_mm", 1e-6);
            valid = valid && std::isfinite(tolerance) && tolerance >= 1e-9 && tolerance <= 1000;
        } else
            valid = false;
        if (!valid)
            throw std::runtime_error("sheetmetal_flange " + flange_edge_reference_contract() +
                                     "; got " + edge_ref.dump());
    }
    // DEV-051 T05/T11: a flange can only attach to an edge that borders a sheetmetal
    // wall face. Creo's own query answers PRO_TK_BAD_CONTEXT (-8) for an edge of a side
    // (rim) surface, and ProFeatureWithoptionsCreate then fails with a bare -1 and an
    // empty element error list. Reject that input here, carrying the raw code, so the
    // caller is not sent back to guessing.
    {
        ProSelection probe = resolve_flange_edge(op["edge"]);
        ProModelitem item;
        CK(ProSelectionModelitemGet(probe, &item));
        ProSelectionFree(&probe);
        edge_id = item.id;
        ProEdge handle;
        CK(ProEdgeInit((ProSolid)board, item.id, &handle));
        ProEdge *contour = nullptr;
        ProError code = ProSmtedgeContourGet((ProPart)board, handle, &contour);
        int count = 0;
        if (!code) {
            CK(ProArraySizeGet((ProArray)contour, &count));
            ProArrayFree((ProArray *)&contour);
        }
        log("FLANGE_ATTACH_EDGE id=%d smt_contour_code=%d smt_contour=%d\n", item.id, code, count);
        if (code == PRO_TK_BAD_CONTEXT)
            throw std::runtime_error(
                "sheetmetal_flange cannot attach to edge " + std::to_string(item.id) + " (" +
                flange_edge_reference_contract() +
                "): ProSmtedgeContourGet returned PRO_TK_BAD_CONTEXT (-8), so this edge is not "
                "on a sheetmetal wall face (green/white contour). Pick an edge on a wall face "
                "boundary: an edge shared by two side/rim surfaces cannot carry a flange. " +
                flange_first_wall_guide());
    }
    // DEV-052 N06 (FEAT-014): the confirmed trigger shape - an attachment-edge
    // end adjacent to an existing bend - is refused here, before any feature
    // exists, instead of failing inside regeneration and rolling back. See
    // flange_adjacent_bend_end_evidence for the dual-evidence criterion and its
    // default compatibility: a silent check never blocks the stock path.
    // R09 (0.13.0 feedback §3.1): a supplied bend-end relief parameter
    // (relief_request) never bypasses the refusal, because that relief is not
    // proven to remove corner overlap. FEAT-014 (2026-11-06) adds exactly one
    // release: an explicit miter_cuts request, which puts PRO_E_SMT_MTR_CUTS on
    // the same wall feature so Creo cuts the overlap itself. Without that
    // request the guard behaves exactly as before.
    {
        J adjacency = flange_adjacent_bend_end_evidence(op, edge_id);
        if (!adjacency.empty() && !miter_request.requested) {
            adjacency["failure_reason"] = "adjacent_bend_ends";
            std::string summary = flange_adjacent_ends_summary(adjacency);
            stage_operation_result({{"flange_failure_evidence", adjacency}});
            log("FLANGE_ADJACENT_BEND_REJECT edge=%d %s\n", adjacency["edge_id"].get<int>(),
                summary.c_str());
            throw std::runtime_error(
                "sheetmetal_flange rejected before create (failure_reason=adjacent_bend_ends): "
                "attachment edge " +
                std::to_string(adjacency["edge_id"].get<int>()) +
                " has end(s) adjacent to existing bends: " + summary +
                ". The 2026-10-31 live probes proved this shape fails inside regeneration "
                "(feature_status=6, no geometry) and the failure evidence cannot separate "
                "section overrun from neighbouring-material overlap. The current bend-end relief "
                "is not proven to resolve this corner "
                "overlap: it trims a bend end, not "
                "a corner run or miter. To build such a wall, pass miter_cuts {width, offset} "
                "(FEAT-014): that adds the native PRO_E_SMT_MTR_CUTS gap to this flange so Creo "
                "cuts the end overlap; without it the adjacent guard refuses the wall before "
                "submission whatever relief the caller passes. Attach the flange to an edge "
                "whose ends are clear of existing bends, or request miter_cuts.");
        }
        if (!adjacency.empty()) {
            // Allowed only by the explicit miter request; the evidence is kept in
            // the operation extra so the release is visible in the result.
            adjacency["failure_reason"] = "adjacent_bend_ends";
            adjacency["allowed_by_miter_cut"] = true;
            log("FLANGE_ADJACENT_BEND_ALLOWED edge=%d miter=on\n", adjacency["edge_id"].get<int>());
            adjacent_allowed = adjacency;
        }
    }
    ProSection section;
    CK(ProSection2DAlloc(&section));
    ProName section_name;
    wcscpy_s(section_name, wide(op["label"]).c_str());
    CK(ProSectionNameSet(section, section_name));
    // DEV-051 T05/T11 fourth round: build the section like the stock shapes in
    // <creo_root>/Common Files/text/smt/flange_shapes - every one of them holds a single
    // line, one coordinate system and one length dimension, and none holds a centerline.
    // The leg is measured from the plane normal, not from the parent wall plane: Creo
    // sweeps the section along the edge, sketch +x is the direction normal to the parent
    // wall and sketch +y lies inside the parent wall. Angle 90 therefore needs the leg on
    // sketch +x, and angle 0 is a straight in-plane continuation. The drawn sign does not
    // pick the extension direction (Creo normalises it); PRO_E_SMT_FLANGE_SEC_FLIP does.
    J profile;
    if (profile_candidate)
        profile = candidate_section;
    else {
        double a = op["angle"].get<double>() * acos(-1.0) / 180, h = op["height"];
        double leg[2] = {h * sin(a), h * cos(a)};
        profile = {
            {"profile", J::array({{{"type", "line"},
                                   {"name", "wall"},
                                   {"start", J::array({0, 0})},
                                   {"end", J::array({leg[0], leg[1]})}}})},
            {"dimensions", J::array({{{"name", "height"},
                                      {"type", "length"},
                                      {"refs", J::array({{{"entity", "wall"}}})},
                                      {"value", h},
                                      {"position", J::array({leg[0] * 0.5 + 2 * cos(a),
                                                             leg[1] * 0.5 - 2 * sin(a)})}}})},
            {"constraints", J::array()}};
    }
    J extra = populate_profile(section, profile);
    if (profile_candidate)
        extra["request_derived_guard_extent_mm"] = op.at("profile_guard_extent_mm");
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_WALL);
    integer(root, PRO_E_SMT_WALL_TYPE, PRO_SMT_WALL_TYPE_FLANGE);
    integer(root, PRO_E_SMT_FLANGE_TYPE, PRO_FLANGE_WALL_TYPE_2D_SWEPT);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op["label"]).c_str());
    ProSelection edge = resolve_flange_edge(op["edge"]);
    ProReference edge_ref;
    CK(ProSelectionToReference(edge, &edge_ref));
    ProCollection chain;
    CK(ProCrvcollectionAlloc(&chain));
    ProCrvcollinstr instruction;
    CK(ProCrvcollinstrAlloc(PRO_CURVCOLL_TAN_INSTR, &instruction));
    CK(ProCrvcollinstrReferenceAdd(instruction, edge_ref));
    CK(ProCrvcollectionInstructionAdd(chain, instruction));
    CK(ProElementCollectionSet(node(root, PRO_E_STD_CURVE_COLLECTION_APPL), chain));
    ProCollectionFree(&chain);
    ProSelectionFree(&edge);
    // BUG-047 / DEV-051 A: the edge chain normal is not the direction switch. With
    // flip=false (PRO_FLANGE_TRAJ_NORM_NO_FLIP = 1) and flip=true (-1) the 2026-10-29
    // 22:06 run produced identical bbox, identical volume and the same side, and
    // ProSmtFlangeWall.h lists only PRO_B_TRUE/PRO_B_FALSE for this element, so -1 is not
    // a usable second value. It stays at the stock NO_FLIP like ptu_featcreat's
    // UgSmtFlgWallCreate.c. PRO_E_SMT_FLANGE_SEC_FLIP sets the section extension
    // relative to the attachment face. The separate WALL_THICKNESS_FLIP moves
    // the flange gauge across the free end of the parent wall (BUG-186).
    integer(root, PRO_E_SMT_FLANGE_TRAJ_CRV_NORM, PRO_FLANGE_TRAJ_NORM_NO_FLIP);
    ProElement sec = node(root, PRO_E_STD_SECTION);
    integer(sec, PRO_E_STD_SEC_METHOD, PRO_SEC_SKETCH);
    CK(ProElementSpecialvalueSet(node(sec, PRO_E_SKETCHER), (ProAppData)section));
    integer(root, PRO_E_SMT_WALL_SHARPS_TO_BENDS, PRO_B_TRUE);
    int sec_flip = op.value("flip", false) ? PRO_B_FALSE : PRO_B_TRUE;
    integer(root, PRO_E_SMT_FLANGE_SEC_FLIP, sec_flip);
    log("FLANGE_SIDE sec_flip=%d bend_side=%s\n", sec_flip,
        sec_flip == PRO_B_TRUE ? "outward" : "inward");
    // DEV-051 T05 (2026-10-30): the third-wall trimmed contrast needs a flange that
    // stops short of both chain ends. Without end_trim_mm the tree is byte-for-byte
    // the old one (both sides TO_END, same as the stock UgSmtFlgWallCreate.c). With
    // it, both sides become blind with the requested offset. ProSmtFlangeWall.h only
    // documents DEPTH_OFFSET as "double", so whether Creo measures that offset as a
    // setback from each chain end or a wall length from the section is not decidable
    // offline: the T05 box driver first probes the semantics on a free first wall
    // (measured volume classifies the interpretation) and only then uses the trim on
    // the third wall. This branch exists to make that mandated contrast runnable.
    bool trim_requested = op.contains("end_trim_mm") && !op.at("end_trim_mm").is_null();
    double trim = 0.0;
    if (trim_requested) {
        trim = op.at("end_trim_mm").get<double>();
        if (!(trim > 0.0))
            throw std::runtime_error(
                "sheetmetal_flange end_trim_mm must be a number greater than 0 in model "
                "units; omit it for the full-edge wall");
        log("FLANGE_END_TRIM requested_mm=%.6f\n", trim);
    }
    ProElement depth = node(root, PRO_E_SMT_FLANGE_DEPTH);
    if (trim_requested) {
        integer(node(depth, PRO_E_SMT_FLANGE_SIDE_1_DEPTH), PRO_E_SMT_FLANGE_DEPTH_TYPE,
                PRO_WALL_LEN_TYPE_BLIND);
        real(node(depth, PRO_E_SMT_FLANGE_SIDE_1_DEPTH), PRO_E_SMT_FLANGE_DEPTH_OFFSET, trim);
        integer(node(depth, PRO_E_SMT_FLANGE_SIDE_2_DEPTH), PRO_E_SMT_FLANGE_DEPTH_TYPE,
                PRO_WALL_LEN_TYPE_BLIND);
        real(node(depth, PRO_E_SMT_FLANGE_SIDE_2_DEPTH), PRO_E_SMT_FLANGE_DEPTH_OFFSET, trim);
    } else {
        integer(node(depth, PRO_E_SMT_FLANGE_SIDE_1_DEPTH), PRO_E_SMT_FLANGE_DEPTH_TYPE,
                PRO_WALL_LEN_TYPE_TO_END);
        integer(node(depth, PRO_E_SMT_FLANGE_SIDE_2_DEPTH), PRO_E_SMT_FLANGE_DEPTH_TYPE,
                PRO_WALL_LEN_TYPE_TO_END);
    }
    ProElement fillet = node(root, PRO_E_SMT_FILLETS);
    integer(fillet, PRO_E_SMT_FILLETS_USE_RAD, PRO_B_TRUE);
    integer(fillet, PRO_E_SMT_FILLETS_SIDE, PRO_BEND_RAD_INSIDE);
    real(fillet, PRO_E_SMT_FILLETS_VALUE, op["radius"]);
    const std::string bend_position = op.value("bend_position", "profile_on_edge");
    int height_type_code = PRO_SMT_WALL_HEIGHT_NONE;
    bool uses_bend_pos_offset = false;
    if (bend_position == "profile_on_edge") {
        height_type_code = PRO_SMT_WALL_HEIGHT_NONE;
    } else if (bend_position == "bend_outside") {
        height_type_code = PRO_BEND_POSITION_BEND_OUTSIDE;
    } else if (bend_position == "offset_bend_apex") {
        height_type_code = PRO_BEND_POSITION_OFFSET_BEND_APEX;
        uses_bend_pos_offset = true;
    } else if (bend_position == "offset_bend_start") {
        height_type_code = PRO_BEND_POSITION_OFFSET_BEND_START;
        uses_bend_pos_offset = true;
    } else {
        throw std::runtime_error(
            "sheetmetal_flange bend_position must be profile_on_edge, bend_outside, "
            "offset_bend_apex or offset_bend_start; got " +
            bend_position);
    }
    ProElement wall_height = node(root, PRO_E_SMT_WALL_HEIGHT);
    integer(wall_height, PRO_E_SMT_WALL_HEIGHT_TYPE, height_type_code);
    if (uses_bend_pos_offset) {
        if (!op.contains("bend_position_offset_mm") || op.at("bend_position_offset_mm").is_null())
            throw std::runtime_error("sheetmetal_flange bend_position=" + bend_position +
                                     " requires bend_position_offset_mm");
        real(wall_height, PRO_E_SMT_WALL_HEIGHT_VALUE,
             op.at("bend_position_offset_mm").get<double>());
    }
    log("FLANGE_BEND_POSITION mode=%s code=%d\n", bend_position.c_str(), height_type_code);
    const bool flip_thickness = op.value("flip_thickness", false);
    integer(root, PRO_E_SMT_WALL_THICKNESS_FLIP, flip_thickness ? PRO_B_TRUE : PRO_B_FALSE);
    log("FLANGE_THICKNESS_FLIP requested=%d\n", flip_thickness ? 1 : 0);
    ProElement relief = node(root, PRO_E_SMT_BEND_RELIEF);
    flange_relief_side(relief, PRO_E_SMT_BEND_RELIEF_SIDE1,
                       relief_request.side1 ? relief_request.type_code : PRO_BEND_RLF_NONE,
                       relief_request.width, relief_request.depth);
    flange_relief_side(relief, PRO_E_SMT_BEND_RELIEF_SIDE2,
                       relief_request.side2 ? relief_request.type_code : PRO_BEND_RLF_NONE,
                       relief_request.width, relief_request.depth);
    // FEAT-014: the miter section is written only when requested, so a call
    // without miter_cuts keeps the pre-FEAT-014 element tree byte-for-byte.
    // KEEP_DEF_AREAS is intentionally omitted (SDK: optional).
    if (miter_request.requested) {
        ProElement miter = node(root, PRO_E_SMT_MTR_CUTS);
        integer(miter, PRO_E_SMT_MTR_CUTS_ADD, PRO_B_TRUE);
        ProElement miter_width = node(miter, PRO_E_SMT_MTR_CUTS_WIDTH);
        integer(miter_width, PRO_E_SMT_MTR_CUTS_WIDTH_TYPE, PRO_MITER_CUT_WIDTH_TYPE_BLIND);
        real(miter_width, PRO_E_SMT_MTR_CUTS_WIDTH_VAL, miter_request.width);
        ProElement miter_offset = node(miter, PRO_E_SMT_MTR_CUTS_OFFSET);
        integer(miter_offset, PRO_E_SMT_MTR_CUTS_OFFSET_TYPE, PRO_MITER_CUT_OFFSET_TYPE_BLIND);
        real(miter_offset, PRO_E_SMT_MTR_CUTS_OFFSET_VAL, miter_request.offset);
    }
    ProElement dev = node(root, PRO_E_SMT_DEV_LEN_CALCULATION);
    integer(dev, PRO_E_SMT_DEV_LEN_SOURCE, PRO_DVL_SRC_FEAT_YF_ONLY);
    ProElement y_factor = node(dev, PRO_E_SMT_DEV_LEN_Y_FACTOR);
    integer(y_factor, PRO_E_SMT_DEV_LEN_Y_FACTOR_TYPE, PRO_FACTOR_Y);
    real(y_factor, PRO_E_SMT_DEV_LEN_Y_FACTOR_VALUE, op.value("y_factor", 0.5));
    const J before_envelope = sheetmetal_bend_envelope((ProSolid)board);
    ProFeature f = {};
    try {
        f = create(root);
    } catch (...) {
        // Record both element trees before the failure leaves this scope; the original
        // Toolkit error is rethrown unchanged.
        flange_tree_evidence(root, op);
        throw;
    }
    CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
    // DEV-052 N05: round six left the third wall created but PRO_FEAT_UNREGENERATED
    // (status 6, no geometry) and only the shared health check saw it. Snapshot the
    // created feature right here so the failing record carries the forensics while
    // the feature still exists, before the health check fails the job and the
    // rollback removes it. Healthy features return without staging anything.
    flange_created_feature_evidence(op, f);
    CK(ProElementFree(&root));
    // MCP-P10-01: publish (and optionally reject) material removed outside the
    // bend zone. The measurement happens after regeneration, while the created
    // flange is still in the model; an opted-in rejection lets the job rollback
    // restore the verified baseline.
    const J after_envelope = sheetmetal_bend_envelope((ProSolid)board);
    J adjacent_material =
        flange_adjacent_material_block(before_envelope, after_envelope, op["radius"].get<double>());
    extra["adjacent_material"] = adjacent_material;
    // MCP-P10-01 lazy fallback: the no-relief tree is byte-for-byte the old one,
    // so shapes that never lost material (P08 lips) keep their exact geometry.
    // Only a measured loss triggers one delete-and-rebuild with rip/both.
    if (auto_relief_requested && !auto_relief_applied &&
        adjacent_material.value("status", std::string()) == "detected") {
        log("FLANGE_AUTO_RELIEF_TRIGGER feature_id=%d axes=%s\n", f.id,
            adjacent_material["axes"].dump().c_str());
        delete_feature_quiet(f.id);
        J retry = op;
        retry["relief"] = {{"type", "rip"}, {"ends", "both"}};
        retry["_auto_relief_retry"] = true;
        generic_sheetmetal_flange(retry);
        return;
    }
    if (adjacent_material.value("status", std::string()) == "detected" &&
        op.value("reject_adjacent_material_loss", false)) {
        stage_operation_result({{"flange_adjacent_material", adjacent_material}});
        throw std::runtime_error(
            "sheetmetal_flange removed adjacent material outside the bend zone: " +
            adjacent_material["axes"].dump() +
            " (threshold_mm=" + adjacent_material["threshold_mm"].dump() +
            ", sheet_thickness_mm=" + adjacent_material["sheet_thickness_mm"].dump() +
            ", auto_relief=" + std::string(auto_relief_applied ? "true" : "false") +
            "). The bend line spans only part of the sheet and Creo trimmed the material on "
            "the same side of the line; reject_adjacent_material_loss=true rolled the job "
            "back. " +
            std::string(auto_relief_applied
                            ? "The default rip relief was already applied but did not keep this "
                              "shape; split the adjacent material with sheetmetal_split_area "
                              "first, or use a local sheetmetal_bend/sheetmetal_flange on a free "
                              "edge."
                            : "Set auto_relief=true (default) or pass relief={type:'rip',"
                              "ends:'both'} to keep the strip; split the adjacent material with "
                              "sheetmetal_split_area when the relief cannot be used."));
    }
    // DEV-051 T11 2026-10-30: read the relief section back out of the created feature
    // tree. A silent Creo-side reset to the part defaults would otherwise leave a plain
    // wall while the request echo still says rectangular, so divergence fails here
    // instead of passing a relief that is not in the model.
    if (relief_request.side1 || relief_request.side2 || miter_request.requested) {
        ProElement created = nullptr;
        CK(ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &created));
        J side1, side2;
        if (relief_request.side1 || relief_request.side2) {
            ProElement relief_tree = get_path(created, J::array({PRO_E_SMT_BEND_RELIEF}));
            side1 = flange_relief_side_echo(relief_tree, PRO_E_SMT_BEND_RELIEF_SIDE1);
            side2 = flange_relief_side_echo(relief_tree, PRO_E_SMT_BEND_RELIEF_SIDE2);
        }
        J miter_echo;
        if (miter_request.requested) {
            ProElement miter_tree = get_path(created, J::array({PRO_E_SMT_MTR_CUTS}));
            miter_echo = flange_miter_echo(miter_tree);
        }
        CK(ProFeatureElemtreeFree(&f, created));
        if (relief_request.side1 || relief_request.side2) {
            flange_relief_expect("side1", side1, relief_request.side1, relief_request);
            flange_relief_expect("side2", side2, relief_request.side2, relief_request);
            log("SHEETMETAL_FLANGE_RELIEF_ELEMS side1_type=%d side1_width=%.6f "
                "side1_depth_type=%d side1_depth=%.6f side1_length_type=%d side2_type=%d "
                "side2_width=%.6f side2_depth_type=%d side2_depth=%.6f side2_length_type=%d\n",
                side1.at("type").get<int>(), side1.at("width_mm").get<double>(),
                side1.at("depth_type").get<int>(), side1.at("depth_mm").get<double>(),
                side1.at("length_type").get<int>(), side2.at("type").get<int>(),
                side2.at("width_mm").get<double>(), side2.at("depth_type").get<int>(),
                side2.at("depth_mm").get<double>(), side2.at("length_type").get<int>());
            extra["relief_element_echo"] = {{"side1", side1}, {"side2", side2}};
        }
        if (miter_request.requested) {
            flange_miter_expect(miter_echo, miter_request);
            log("SHEETMETAL_FLANGE_MITER_ELEMS add=%d width_type=%d width=%.6f "
                "offset_type=%d offset=%.6f\n",
                miter_echo.at("add").get<int>(), miter_echo.at("width_type").get<int>(),
                miter_echo.at("width_mm").get<double>(), miter_echo.at("offset_type").get<int>(),
                miter_echo.at("offset_mm").get<double>());
            miter_echo["requested"] = true;
            extra["miter_cuts"] = miter_echo;
        }
    }
    extra["section_path"] = J::array({PRO_E_STD_SECTION, PRO_E_SKETCHER});
    if (trim_requested)
        // Request echo next to the measured geometry: the driver's trim-semantics
        // probe classifies the interpretation from the measured volume, not from
        // this echo, so a misread offset shows up as a geometry mismatch.
        extra["depth_trim"] = {{"end_trim_mm", trim},
                               {"side1_depth_type", PRO_WALL_LEN_TYPE_BLIND},
                               {"side2_depth_type", PRO_WALL_LEN_TYPE_BLIND}};
    extra["bend_side"] = sec_flip == PRO_B_TRUE ? "outward" : "inward";
    extra["sec_flip_element"] = sec_flip;
    extra["bend_position"] = bend_position;
    if (uses_bend_pos_offset)
        extra["bend_position_offset_mm"] = op.at("bend_position_offset_mm").get<double>();
    extra["flange_depth_semantics"] = "total_depth_from_outer_face";
    extra["envelope"] = sheetmetal_envelope_delta(before_envelope, after_envelope);
    if (!profile_candidate) {
        J fmath = sheetmetal_bend_math_receipt(
            op["angle"].get<double>(), op["radius"].get<double>(), op.value("y_factor", 0.5));
        extra["bend_allowance"] = fmath;
        if (fmath.contains("bend_allowance_mm")) {
            extra["bend_allowance_mm"] = fmath.at("bend_allowance_mm");
            extra["bend_deduction_mm"] = fmath.at("bend_deduction_mm");
            extra["k_factor"] = fmath.at("k_factor");
        }
    }
    if (flip_thickness)
        extra["flip_thickness"] = true;
    extra["flip_input"] = op.value("flip", false);
    if (op.contains("relief") && !op.at("relief").is_null())
        extra["relief"] = flange_relief_record(op, relief_request);
    if (auto_relief_applied)
        extra["auto_relief"] = {{"type", "rip"}, {"ends", "both"}};
    else if (auto_relief_requested)
        extra["auto_relief"] = {
            {"type", "none"},
            {"reason", "no adjacent material loss detected; the verified no-relief tree was kept"}};
    // FEAT-014: the adjacency evidence that the miter request released. It is an
    // operation extra, never a failure block: the wall was created.
    if (!adjacent_allowed.is_null())
        extra["adjacent_bend_ends_allowed"] = adjacent_allowed;
    remember(op, f, extra);
}
// MCP-P10-02 direct fix: the bend-with-height route lives after the flange
// definition so the production source has exactly one flange declaration
// (source-guard tests slice the real body, not a forward declaration).
void bend_height_route_to_flange(const J &op, const J &bend_curves, double angle, double radius) {
    J edge_geometry;
    std::string problem;
    try {
        if (!bend_line_edge_geometry(bend_curves.at(0), op.value("fallback_tolerance_mm", 1e-3),
                                     edge_geometry, problem))
            throw std::runtime_error(problem);
    } catch (const std::exception &error) {
        throw std::runtime_error(
            "sheetmetal_bend height route could not match the bend line to exactly one free "
            "model edge: " +
            std::string(error.what()) +
            ". Use one straight curve/sketch line lying exactly on the edge that should carry "
            "the flange, or call sheetmetal_flange with an explicit edge.");
    }
    J flange_op = {{"op", "sheetmetal_flange"},
                   {"label", op.at("label")},
                   {"edge", edge_geometry},
                   {"height", op.at("height")},
                   {"angle", angle},
                   {"radius", radius},
                   {"flip", op.value("fallback_flip", false)},
                   {"y_factor", op.value("y_factor", 0.5)}};
    if (op.contains("relief") && !op.at("relief").is_null())
        flange_op["relief"] = op.at("relief");
    generic_sheetmetal_flange(flange_op);
    ProFeature folded = feature(op.at("label"));
    log("BEND_HEIGHT_ROUTE label=%s edge=%s height_mm=%.6f angle=%.6f radius=%.6f\n",
        op.at("label").get<std::string>().c_str(), edge_geometry.dump().c_str(),
        op.at("height").get<double>(), angle, radius);
    stage_operation_result(
        {{"op", "sheetmetal_bend"},
         {"feature", op.at("label")},
         {"feature_id", folded.id},
         {"route", "flange_on_free_edge"},
         {"requested_height_mm", op.at("height")},
         {"angle_deg", angle},
         {"radius_mm", radius},
         {"edge", edge_geometry},
         {"bend_line_curves", bend_curves},
         {"note",
          "MCP-P10-02: the bend line lies on a free model edge, so this operation created the "
          "verified flange geometry in one call instead of a Bend that Creo 10 leaves "
          "unregenerated. bend_location/fixed_side/direction do not apply to this route."}});
}
