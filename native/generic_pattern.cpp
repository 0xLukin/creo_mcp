// generic_pattern.cpp - DEV-004 P3: one domain of the generic job.
// The split of generic.cpp; shared symbols live in generic_internal.h.
#include "pch.h"
#include "generic_api.h"
#include "generic_internal.h"

void generic_pattern(const J &op) {
    ProFeature leader = feature(op["feature"]);
    ProElement root = node(nullptr, PRO_E_PATTERN_ROOT);
    integer(root, PRO_E_GENPAT_TYPE, PRO_GENPAT_DIM_DRIVEN);
    integer(root, PRO_E_GENPAT_REGEN_METHOD, PRO_PAT_GENERAL);
    ProElement dims = node(root, PRO_E_GENPAT_DIM), dir = node(dims, PRO_E_GENPAT_DIM_FIRST_DIR),
               item = node(dir, PRO_E_GENPAT_DIM_DIR_COMPOUND);
    ProSelection d = resolve({{"kind", "dimension"}, {"id", op["dimension_id"]}});
    ref(item, PRO_E_GENPAT_DIR_DIMENSION, d);
    ProSelectionFree(&d);
    integer(item, PRO_E_GENPAT_DIR_VAR_TYPE, PRO_PAT_VALUE_DRIVEN);
    real(item, PRO_E_GENPAT_DIR_VAR_VALUE, op["increment"]);
    integer(dims, PRO_E_GENPAT_DIM_FIRST_DIR_NUM_INST, op["count"]);
    CK(ProPatternCreate(&leader, PRO_FEAT_PATTERN, root));
    CK(ProElementFree(&root));
    ProPattern pat;
    ProFeature head;
    CK(ProFeaturePatternGet(&leader, PRO_FEAT_PATTERN, &pat));
    CK(ProPatternHeaderGet(&pat, &head));
    ProName name;
    wcscpy_s(name, wide(op["label"]).c_str());
    CK(ProModelitemNameSet(&head, name));
    remember(op, head, {{"leader_id", leader.id}});
}
J populate_profile(ProSection section, const J &op) {
    J entities_spec = op.at("profile");
    Frame frame = {};
    frame.n = {0, 0, 1};
    frame.u = {1, 0, 0};
    ProMatrix loc = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
    const bool mirrored = dot(V{loc[2][0], loc[2][1], loc[2][2]}, frame.n) < 0;
    arc_endpoint_swapped.clear();
    arc_logical_swapped.clear();
    auto project = [](const J &p, double *out) {
        out[0] = p.at(0).get<double>();
        out[1] = p.at(1).get<double>();
    };
    CK(ProSectionIntentManagerModeSet(section, PRO_B_FALSE));
    Pro2dCoordSysdef cs = {};
    cs.type = PRO_2D_COORD_SYS;
    int csid;
    CK(ProSectionEntityAdd(section, (Pro2dEntdef *)&cs, &csid));
    std::map<std::string, int> entities;
    auto add_line = [&](const std::string &name, const J &a, const J &b, bool centerline,
                        bool construction) {
        Pro2dLinedef l = {};
        l.type = centerline ? PRO_2D_CENTER_LINE : PRO_2D_LINE;
        project(a, l.end1);
        project(b, l.end2);
        log("LINE_%s=%.9f,%.9f -> %.9f,%.9f\n", name.c_str(), l.end1[0], l.end1[1], l.end2[0],
            l.end2[1]);
        int id;
        CK(ProSectionEntityAdd(section, (Pro2dEntdef *)&l, &id));
        if (!centerline)
            CK(ProSectionEntityConstructionSet(section, id,
                                               construction ? PRO_B_TRUE : PRO_B_FALSE));
        entities[name] = id;
    };
    for (auto e : entities_spec) {
        std::string type = e.at("type"), name = e.at("name");
        bool construction = e.value("construction", false);
        int id = -1;
        if (type == "line" || type == "centerline") {
            add_line(name, e["start"], e["end"], type == "centerline", construction);
            continue;
        }
        if (type == "rectangle" || type == "polyline") {
            J points;
            if (type == "rectangle") {
                auto a = e["min"], b = e["max"];
                points = J::array({a, J::array({b[0], a[1]}), b, J::array({a[0], b[1]})});
            } else
                points = e["points"];
            int count = (int)points.size(),
                segments = count - 1 + ((type == "rectangle" || e.value("closed", false)) ? 1 : 0);
            for (int i = 0; i < segments; i++)
                add_line(name + "_" + std::to_string(i), points[i], points[(i + 1) % count], false,
                         construction);
            continue;
        }
        if (type == "circle") {
            Pro2dCircledef c = {};
            c.type = PRO_2D_CIRCLE;
            project(e["center"], c.center);
            c.radius = e["radius"];
            CK(ProSectionEntityAdd(section, (Pro2dEntdef *)&c, &id));
        } else if (type == "arc") {
            Pro2dArcdef a = {};
            a.type = PRO_2D_ARC;
            project(e["center"], a.center);
            a.radius = e["radius"];
            double start = e["start_angle"].get<double>() * acos(-1.0) / 180,
                   end = e["end_angle"].get<double>() * acos(-1.0) / 180;
            double p[2], q[2];
            J center = e["center"];
            project(J::array({center[0].get<double>() + a.radius * cos(start),
                              center[1].get<double>() + a.radius * sin(start)}),
                    p);
            project(J::array({center[0].get<double>() + a.radius * cos(end),
                              center[1].get<double>() + a.radius * sin(end)}),
                    q);
            ArcRepresentation rep = arc_representation(
                atan2(p[1] - a.center[1], p[0] - a.center[0]),
                atan2(q[1] - a.center[1], q[0] - a.center[0]), arc_direction(e), mirrored);
            a.start_angle = rep.start_angle;
            a.end_angle = rep.end_angle;
            CK(ProSectionEntityAdd(section, (Pro2dEntdef *)&a, &id));
            arc_endpoint_swapped[id] = rep.swapped;
            arc_logical_swapped[name] = rep.swapped;
        } else if (type == "spline") {
            auto points = e["points"];
            std::vector<std::array<double, 2>> xy(points.size());
            for (size_t i = 0; i < xy.size(); i++)
                project(points[i], xy[i].data());
            Pro2dSplinedef s = {};
            s.type = PRO_2D_SPLINE;
            s.tangency_type =
                e.value("closed", false) ? PRO_2D_SPLINE_TAN_PERIODIC : PRO_2D_SPLINE_TAN_NONE;
            s.n_points = (unsigned)xy.size();
            s.point_arr = (Pro2dPnt *)xy.data();
            CK(ProSectionEntityAdd(section, (Pro2dEntdef *)&s, &id));
        } else if (type == "b_spline") {
            id = add_section_bspline(section, e, project);
        } else if (type == "ellipse") {
            Pro2dEllipsedef ell = {};
            ell.type = PRO_2D_ELLIPSE;
            project(e["center"], ell.origin);
            double align = fabs(dot(frame.u, V{loc[0][0], loc[0][1], loc[0][2]}));
            if (align > 0.99999) {
                ell.x_radius = e["x_radius"];
                ell.y_radius = e["y_radius"];
            } else if (align < 0.00001) {
                ell.x_radius = e["y_radius"];
                ell.y_radius = e["x_radius"];
            } else
                throw std::runtime_error("Ellipse axes must align with the section axes");
            CK(ProSectionEntityAdd(section, (Pro2dEntdef *)&ell, &id));
        } else
            throw std::runtime_error("Unknown sketch entity type");
        CK(ProSectionEntityConstructionSet(section, id, construction ? PRO_B_TRUE : PRO_B_FALSE));
        entities[name] = id;
    }
    if (!op.value("constraints", J::array()).empty()) {
        CK(ProSectionIntentManagerModeSet(section, PRO_B_TRUE));
        std::map<std::string, ProConstraintType> ct = {
            {"coincident", PRO_CONSTRAINT_SAME_POINT},
            {"horizontal", PRO_CONSTRAINT_HORIZONTAL_ENT},
            {"vertical", PRO_CONSTRAINT_VERTICAL_ENT},
            {"point_on", PRO_CONSTRAINT_PNT_ON_ENT},
            {"tangent", PRO_CONSTRAINT_TANGENT_ENTS},
            {"perpendicular", PRO_CONSTRAINT_ORTHOG_ENTS},
            {"equal_radius", PRO_CONSTRAINT_EQUAL_RADII},
            {"parallel", PRO_CONSTRAINT_PARALLEL_ENTS},
            {"equal_length", PRO_CONSTRAINT_EQUAL_SEGMENTS},
            {"collinear", PRO_CONSTRAINT_COLLINEAR_LINES}};
        for (auto c : op["constraints"]) {
            std::vector<ProSelection> refs;
            for (auto r : c["refs"]) {
                ProSelection s = selected(section, entities.at(r["entity"].get<std::string>()),
                                          point_type(r.value("point", "whole")));
                refs.push_back(s);
            }
            int cid;
            ProError err = ProSectionConstraintCreate(section, refs.data(), (int)refs.size(),
                                                      ct.at(c["type"]), &cid);
            for (auto s : refs)
                ProSelectionFree(&s);
            if (err != PRO_TK_E_FOUND)
                check(err, "CreateSketchConstraint");
        }
        CK(ProSectionIntentManagerModeSet(section, PRO_B_FALSE));
    }
    std::map<std::string, ProSecdimType> dt = {{"length", PRO_TK_DIM_LINE},
                                               {"radius", PRO_TK_DIM_RAD},
                                               {"diameter", PRO_TK_DIM_DIA},
                                               {"distance", PRO_TK_DIM_PNT_PNT},
                                               {"horizontal", PRO_TK_DIM_PNT_PNT_HORIZ},
                                               {"vertical", PRO_TK_DIM_PNT_PNT_VERT},
                                               {"line_distance", PRO_TK_DIM_LINE_LINE},
                                               {"angle", PRO_TK_DIM_LINES_ANGLE},
                                               {"arc_angle", PRO_TK_DIM_ARC_ANGLE},
                                               {"ellipse_x_radius", PRO_TK_DIM_ELLIPSE_X_RADIUS},
                                               {"ellipse_y_radius", PRO_TK_DIM_ELLIPSE_Y_RADIUS}};
    J dims = J::object();
    for (auto d : op.value("dimensions", J::array())) {
        std::vector<int> ids;
        std::vector<ProSectionPointType> senses;
        for (auto r : d["refs"]) {
            ids.push_back(entities.at(r["entity"].get<std::string>()));
            senses.push_back(logical_point(ids.back(), point_type(r.value("point", "whole"))));
        }
        double place[2];
        project(d["position"], place);
        int id;
        CK(ProSecdimCreate(section, ids.data(), senses.data(), (int)ids.size(), dt.at(d["type"]),
                           place, &id));
        CK(ProSecdimValueSet(section, id, d["value"]));
        dims[d["name"].get<std::string>()] = id;
    }

    J solver_info = solve_profile(section, op);
    J ids = J::object();
    for (auto item : entities)
        ids[item.first] = item.second;
    return {{"entity_ids", ids}, {"dimension_ids", dims}, {"solver", solver_info}};
}
#include "component_transform.h"
// R05 (BUG-045/FEAT-012): the assembly receipt serializes the transform it just
// read back, so the row-major matrix helper is forward declared for advanced.cpp.
J matrix_json(const ProMatrix matrix);
// Result split helpers are defined after the feature modules; forward declared
// here so component sources can resolve controlled detail references (BUG-077).
J read_inspection_ref(const J &ref);
static J choice_inspection(const J &holder, const char *key);
#include "appearance.h"
#include "surface_loft_panel.h"
// BUG-120/D2: the curve-reference rules and their Toolkit adapter. Generic.cpp is
// the only compile unit with the Toolkit headers, so the adapter rides here.
#include "panel_references_sdk.h"
// BUG-120/D3: the selection protocol state machine. Pure C++, so it rides the same
// translation unit and is compiled against the real build configuration.
#include "panel_selection_state.h"
// FEAT-101 3A: the section/guide mesh precheck shared by both surface_loft
// routes (pure rules in loft_precheck.h); must precede surface_loft.cpp.
#include "loft_precheck_sdk.h"
// surface_loft.cpp is its own translation unit (DEV-004 P3); its entry point is
// declared in generic_api.h.
// BUG-120/D3: the panel route's execution sequence. Included after blend_create.cpp
// because it reuses the resident-callback helpers defined there.
#include "quilt_query.h"
#include "panel_run.h"
#include "planar_wall.h"
// DEV-089 T3: composed open-polyline base flange (planar wall + 90 degree
// flange). Included after planar_wall.cpp because it reuses that file's
// measured body, volume and envelope helpers.
// FEAT-053: three-point datum plane ({kind:'through_points'}). Each label names
// a datum_points feature contributing exactly one PRO_POINT; three non-collinear
// points determine the plane through three PRO_DTMPLN_THRU constraints. The
// points are read back and judged before creation with dimensionless ratios of
// their own spacings, so the verdict never depends on the absolute
// world-coordinate size (docs/work-items/FEAT-053.md), and the created plane is
// verified against the same points afterwards. The reported plane_frame is the
// real read-back frame; downstream work must use it instead of reconstructing
// a frame from the input (Q06).
static constexpr double kThruPointsDuplicateRatio = 1e-9;
static constexpr double kThruPointsCollinearRatio = 1e-6;
static constexpr double kThruPointsAlignTolerance = 1e-9;
static constexpr double kThruPointsDistanceFloorMm = 1e-6;
static constexpr double kThruPointsDistanceRatio = 1e-9;
struct ThruPointRef {
    std::string label;
    int feature_id;
    int point_id;
    V position;
};
static ThruPointRef resolve_through_point(const std::string &label) {
    ThruPointRef result;
    result.label = label;
    result.feature_id = feature_id(label);
    ProFeature f;
    CK(ProModelitemInit(board, result.feature_id, PRO_FEATURE, &f));
    ProFeattype type = {};
    CK(ProFeatureTypeGet(&f, &type));
    if (type != PRO_FEAT_DATUM_POINT)
        throw std::runtime_error("through_points label '" + label +
                                 "' does not identify a datum point feature");
    J ids = J::array();
    CK(ProFeatureGeomitemVisit(&f, PRO_POINT, collect_geom_ids, nullptr, &ids));
    if (ids.size() != 1)
        throw std::runtime_error("through_points label '" + label +
                                 "' must contain exactly one point (a single PRO_POINT); found " +
                                 std::to_string(ids.size()));
    result.point_id = ids[0]["id"].get<int>();
    ProPoint point;
    CK(ProPointInit((ProSolid)board, result.point_id, &point));
    ProVector coordinates;
    CK(ProPointCoordGet(point, coordinates));
    result.position = {coordinates[0], coordinates[1], coordinates[2]};
    for (double value : result.position)
        if (!std::isfinite(value))
            throw std::runtime_error("through_points label '" + label +
                                     "' has non-finite coordinates; cannot determine the plane");
    return result;
}
static J classify_through_points(const std::vector<ThruPointRef> &points) {
    V a = points[0].position, b = points[1].position, c = points[2].position;
    V ab = add(b, scale(a, -1)), bc = add(c, scale(b, -1)), ca = add(a, scale(c, -1));
    V ac = add(c, scale(a, -1));
    double sides[3] = {sqrt(dot(ab, ab)), sqrt(dot(bc, bc)), sqrt(dot(ca, ca))};
    double longest = std::max({sides[0], sides[1], sides[2]});
    double shortest = std::min({sides[0], sides[1], sides[2]});
    if (!(longest > 0) || !std::isfinite(longest))
        throw std::runtime_error("through_points cannot determine the plane: the three "
                                 "read-back points do not span a measurable triangle");
    V normal = cross(ab, ac);
    double min_altitude = sqrt(dot(normal, normal)) / longest;
    if (shortest <= kThruPointsDuplicateRatio * longest)
        throw std::runtime_error("through_points refuses repeated points: two of the three "
                                 "read-back points coincide within tolerance");
    if (min_altitude <= kThruPointsCollinearRatio * longest)
        throw std::runtime_error("through_points refuses nearly collinear points: the three "
                                 "read-back points do not determine a unique plane");
    return {{"classification", "ok"},
            {"sides", J::array({sides[0], sides[1], sides[2]})},
            {"longest_side", longest},
            {"min_altitude", min_altitude},
            {"min_altitude_ratio", min_altitude / longest},
            {"duplicate_ratio_tolerance", kThruPointsDuplicateRatio},
            {"collinear_altitude_ratio_tolerance", kThruPointsCollinearRatio}};
}
J through_points_plane(const J &op) {
    const J &reference = op.at("reference");
    const J &labels = reference.at("points");
    if (!labels.is_array() || labels.size() != 3)
        throw std::runtime_error(
            "through_points requires exactly 3 datum_points feature "
            "labels ({kind:'through_points',points:[label_a,label_b,label_c]})");
    if (op.contains("angle") || op.contains("axis") || fabs(op.value("offset", 0.0)) > 1e-9)
        throw std::runtime_error("datum_plane {kind:'through_points'} is fully determined by "
                                 "its three points and cannot be combined with angle, axis or "
                                 "a nonzero offset");
    auto units = inspect_length_units(board);
    MillimeterScale unit_scale = length_scale_to_mm(board, units);
    if (!unit_scale.known)
        throw std::runtime_error("through_points cannot determine the model length unit; "
                                 "cannot verify the three points, refusing to build the plane");
    std::vector<ThruPointRef> points;
    std::set<std::string> seen_labels;
    for (const auto &entry : labels) {
        std::string label = entry.get<std::string>();
        if (!seen_labels.insert(label).second)
            throw std::runtime_error("through_points refuses repeated point labels: " + label);
        ThruPointRef point = resolve_through_point(label);
        for (double &value : point.position)
            value *= unit_scale.scale;
        points.push_back(point);
    }
    J precheck = classify_through_points(points);
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_DATUM);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op.at("label")).c_str());
    ProElement constraints = node(root, PRO_E_DTMPLN_CONSTRAINTS);
    for (const auto &point : points) {
        ProElement c = node(constraints, PRO_E_DTMPLN_CONSTRAINT);
        integer(c, PRO_E_DTMPLN_CONSTR_TYPE, PRO_DTMPLN_THRU);
        ProSelection s = selection(point.point_id, PRO_POINT);
        ref(c, PRO_E_DTMPLN_CONSTR_REF, s);
        ProSelectionFree(&s);
    }
    if (op.value("flip", false))
        integer(root, PRO_E_DTMPLN_FLIP_DIR, PRO_DTMPLN_FLIP_DIR_YES);
    ProFeature f = create(root);
    CK(ProElementFree(&root));
    remember(op, f);
    J points_json = J::array();
    for (const auto &point : points) {
        points_json.push_back({{"label", point.label},
                               {"feature_id", point.feature_id},
                               {"point_id", point.point_id},
                               {"position", xyz(point.position.data())}});
    }
    planes.clear();
    CK(ProFeatureGeomitemVisit(&f, PRO_SURFACE, geom_cb, nullptr, nullptr));
    if (planes.size() != 1) {
        stage_operation_result({{"mode", "through_points"}, {"precheck", precheck}});
        throw std::runtime_error("through_points verification failed: the created feature "
                                 "must own exactly one plane surface; found " +
                                 std::to_string(planes.size()));
    }
    const Plane &surface = planes[0];
    V normal = normalized(V{surface.n[0], surface.n[1], surface.n[2]});
    V origin = {surface.o[0] * unit_scale.scale, surface.o[1] * unit_scale.scale,
                surface.o[2] * unit_scale.scale};
    double longest = precheck["longest_side"].get<double>();
    double distance_tolerance =
        std::max(kThruPointsDistanceFloorMm, kThruPointsDistanceRatio * longest);
    J distances = J::array();
    double max_distance = 0;
    for (const auto &point : points) {
        double distance = fabs(dot(add(point.position, scale(origin, -1)), normal));
        distances.push_back(distance);
        max_distance = std::max(max_distance, distance);
    }
    V ab = add(points[1].position, scale(points[0].position, -1));
    V ac = add(points[2].position, scale(points[0].position, -1));
    double alignment = dot(normal, normalized(cross(ab, ac)));
    ProElement tree = nullptr;
    CK(ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &tree));
    // BUG-098: reading each constraint's type/reference through
    // ProElemtreeElementGet/ProElementReferenceGet blocked this machine's
    // Toolkit on a freshly created datum plane, so the live path counts the
    // array only and reports the per-reference evidence as unavailable instead
    // of hanging the channel. The creation tree already carries exactly three
    // PRO_DTMPLN_THRU selections; schema and the offline driver verify labels.
    ProElempath constraints_path = nullptr;
    CK(ProElempathAlloc(&constraints_path));
    ProElempathItem constraints_item = {};
    constraints_item.type = PRO_ELEM_PATH_ITEM_TYPE_ID;
    constraints_item.path_item.elem_id = (ProElemId)PRO_E_DTMPLN_CONSTRAINTS;
    CK(ProElempathDataSet(constraints_path, &constraints_item, 1));
    int constraint_total = -1;
    ProError count_code = ProElementArrayCount(tree, constraints_path, &constraint_total);
    ProElempathFree(&constraints_path);
    ProFeatureElemtreeFree(&f, tree);
    bool constraints_ok = count_code == PRO_TK_NO_ERROR && constraint_total == 3;
    bool distances_ok = max_distance <= distance_tolerance;
    bool alignment_ok = fabs(fabs(alignment) - 1) <= kThruPointsAlignTolerance;
    J verification = {
        {"point_distances", distances},
        {"max_point_distance", max_distance},
        {"distance_tolerance", distance_tolerance},
        {"normal_alignment", alignment},
        {"alignment_tolerance", kThruPointsAlignTolerance},
        {"constraint_count", constraint_total},
        {"constraint_count_status",
         {{"available", count_code == PRO_TK_NO_ERROR},
          {"query_code", (int)count_code},
          {"expected", 3}}},
        {"constraints", J::array()},
        {"references_ok", nullptr},
        {"references_status",
         {{"available", false},
          {"reason", "reference_element_query_deferred_after_bug098"},
          {"detail",
           "ProElemtreeElementGet/ProElementReferenceGet blocked the channel on a fresh datum "
           "plane; only the constraint array count is queried"}}},
        {"verified", distances_ok && alignment_ok && constraints_ok}};
    J details = {{"mode", "through_points"},
                 {"plane_frame",
                  {{"surface_id", surface.id},
                   {"normal", xyz(normal.data())},
                   {"origin", xyz(origin.data())},
                   {"length_unit", length_unit_json(units, unit_scale)}}},
                 {"points", points_json},
                 {"precheck", precheck},
                 {"verification", verification}};
    if (!distances_ok || !alignment_ok || !constraints_ok) {
        stage_operation_result(details);
        std::string reason = !distances_ok   ? "a point does not lie on the created plane"
                             : !alignment_ok ? "the normal is not equivalent to the point-leg "
                                               "cross product"
                                             : "the created feature does not own exactly three "
                                               "datum-plane constraints";
        throw std::runtime_error("through_points verification failed: " + reason);
    }
    return details;
}
