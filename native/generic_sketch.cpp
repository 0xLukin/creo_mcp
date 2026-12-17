// generic_sketch.cpp - DEV-004 P3: one domain of the generic job.
// The split of generic.cpp; shared symbols live in generic_internal.h.
#include "pch.h"
#include "generic_api.h"
#include "section_diagnostics.h"
#include "generic_internal.h"
#include "endpoint_weld.h"

static bool canonical_principal_normal(const J &reference, V &expected_normal) {
    if (!reference.is_object() || reference.value("kind", "") != "datum_plane")
        return false;
    auto it = reference.find("axis");
    if (it == reference.end() || !it->is_string())
        return false;
    const std::string axis = it->get<std::string>();
    if (axis == "z") {
        expected_normal = {0, 0, 1};
        return true;
    }
    if (axis == "y") {
        expected_normal = {0, -1, 0};
        return true;
    }
    if (axis == "x") {
        expected_normal = {1, 0, 0};
        return true;
    }
    return false;
}
ProFeature offset_plane(const J &reference, double offset, const std::wstring &name, double *angle,
                        const J *axis, bool flip, bool *effective_flip_out,
                        bool *canonical_aligned_out) {
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_DATUM);
    text(root, PRO_E_STD_FEATURE_NAME, name.c_str());
    ProElement constraints = node(root, PRO_E_DTMPLN_CONSTRAINTS);
    ProElement c = node(constraints, PRO_E_DTMPLN_CONSTRAINT);
    ProSelection s = resolve(reference);
    // BUG-187: align non-angled offset datum planes created from principal
    // references (axis="x"|"y"|"z") to the canonical capabilities frames
    // (YZ=+X, XZ=-Y, XY=+Z) by default, so default XZ offsets do not silently
    // inherit Creo's +Y TOP normal and invert sketch v_axis/extrude direction.
    bool effective_flip = flip;
    bool canonical_aligned = false;
    V canonical_n = {};
    if (!angle && canonical_principal_normal(reference, canonical_n)) {
        ProModelitem ref_item;
        if (ProSelectionModelitemGet(s, &ref_item) == PRO_TK_NO_ERROR) {
            ProSurface ref_surface;
            if (ProSurfaceInit((ProSolid)board, ref_item.id, &ref_surface) == PRO_TK_NO_ERROR) {
                ProGeomitemdata *ref_data = nullptr;
                if (ProSurfaceDataGet(ref_surface, &ref_data) == PRO_TK_NO_ERROR && ref_data) {
                    auto ref_shape = ref_data->data.p_surface_data;
                    if (ref_shape && ref_shape->type == PRO_SRF_PLANE) {
                        V ref_n = normalized({ref_shape->srf_shape.plane.e3[0],
                                              ref_shape->srf_shape.plane.e3[1],
                                              ref_shape->srf_shape.plane.e3[2]});
                        if (dot(ref_n, canonical_n) < -0.9999) {
                            effective_flip = !flip;
                            canonical_aligned = true;
                        }
                    }
                    ProGeomitemdataFree(&ref_data);
                }
            }
        }
    }
    integer(c, PRO_E_DTMPLN_CONSTR_TYPE, angle ? PRO_DTMPLN_ANG : PRO_DTMPLN_OFFS);
    ref(c, PRO_E_DTMPLN_CONSTR_REF, s);
    real(c, angle ? PRO_E_DTMPLN_CONSTR_REF_ANGLE : PRO_E_DTMPLN_CONSTR_REF_OFFSET,
         angle ? *angle : offset);
    ProSelectionFree(&s);
    if (angle) {
        if (!axis)
            throw std::runtime_error("Angled plane requires an axis");
        ProElement through = node(constraints, PRO_E_DTMPLN_CONSTRAINT);
        integer(through, PRO_E_DTMPLN_CONSTR_TYPE, PRO_DTMPLN_THRU);
        s = resolve(*axis);
        ref(through, PRO_E_DTMPLN_CONSTR_REF, s);
        ProSelectionFree(&s);
    }
    if (effective_flip)
        integer(root, PRO_E_DTMPLN_FLIP_DIR, PRO_DTMPLN_FLIP_DIR_YES);
    if (effective_flip_out)
        *effective_flip_out = effective_flip;
    if (canonical_aligned_out)
        *canonical_aligned_out = canonical_aligned;
    ProFeature f = create(root);
    CK(ProElementFree(&root));
    return f;
}
// FEAT-053/BUG-097 L2: through_points supports have no exactly perpendicular
// datum plane on this SDK, and the kernel then parks the unfinished sketch on
// world XY (identity section location) until CompleteFeature fails with an
// empty ProErrorList. `orientation_exact` says whether the chosen orientation
// reference really is perpendicular, so sketch() can build helper planes.

static Frame sketch_frame(const J &op) {
    Frame f = {};
    J p = op.at("plane");
    if (p.is_string()) {
        std::string name = p;
        int axis = name == "XY" ? 2 : name == "XZ" ? 1 : 0;
        f.n = axis == 2 ? V{0, 0, 1} : axis == 1 ? V{0, -1, 0} : V{1, 0, 0};
        f.u = axis == 0 ? V{0, 1, 0} : V{1, 0, 0};
        double offset = op.value("offset", 0.0);
        J reference = {{"kind", "datum_plane"},
                       {"axis", axis == 0   ? "x"
                                : axis == 1 ? "y"
                                            : "z"},
                       {"offset", 0}};
        if (fabs(offset) > 1e-9) {
            auto df =
                offset_plane(reference, offset, wide(op.at("label").get<std::string>() + "_plane"));
            planes.clear();
            CK(ProFeatureGeomitemVisit(&df, PRO_SURFACE, geom_cb, nullptr, nullptr));
            if (planes.size() != 1)
                throw PRO_TK_GENERAL_ERROR;
            f.surface = planes[0].id;
        } else {
            ProSelection s = resolve(reference);
            ProModelitem mi;
            CK(ProSelectionModelitemGet(s, &mi));
            f.surface = mi.id;
            ProSelectionFree(&s);
        }
    } else {
        ProSelection s = resolve(p.at("reference"));
        ProModelitem mi;
        CK(ProSelectionModelitemGet(s, &mi));
        f.surface = mi.id;
        ProSelectionFree(&s);
    }
    // Read the actual selected support once for both named and explicit forms.
    // The reported frame is the frame used to build the section, not an echo
    // of the input selection or an assumed world-XY plane.
    ProSurface support;
    CK(ProSurfaceInit((ProSolid)board, f.surface, &support));
    ProGeomitemdata *data = nullptr;
    CK(ProSurfaceDataGet(support, &data));
    auto shape = data ? data->data.p_surface_data : nullptr;
    bool planar = shape && shape->type == PRO_SRF_PLANE;
    V support_normal = {}, support_origin = {};
    if (planar) {
        support_normal = {shape->srf_shape.plane.e3[0], shape->srf_shape.plane.e3[1],
                          shape->srf_shape.plane.e3[2]};
        support_origin = {shape->srf_shape.plane.origin[0], shape->srf_shape.plane.origin[1],
                          shape->srf_shape.plane.origin[2]};
    }
    if (data)
        ProGeomitemdataFree(&data);
    if (!planar)
        throw std::runtime_error("Sketch support must be planar");
    support_normal = normalized(support_normal);
    if (p.is_string()) {
        if (fabs(fabs(dot(support_normal, f.n)) - 1) > 1e-7)
            throw std::runtime_error("Named sketch plane does not match the resolved support");
        f.n = scale(support_normal, dot(support_normal, f.n) < 0 ? -1 : 1);
        f.origin = support_origin;
        f.u = normalized(add(f.u, scale(f.n, -dot(f.u, f.n))));
    } else {
        // BUG-187: a dict plane may pin the side it publishes. flip keeps the
        // selected support but reverses its normal, which reverses v_axis and
        // the extrusion direction without moving the sketch plane.
        f.n = p.value("flip", false) ? scale(support_normal, -1) : support_normal;
        f.origin = p.contains("origin") ? vec(p["origin"]) : support_origin;
        // BUG-095: an explicit origin is rejected against the actual support
        // plane, and the rejection now carries the measured evidence instead
        // of a bare message. signed_distance is n·(origin - support_origin)
        // with the normalized support normal the sketch frame actually uses;
        // constant_mm completes the plane equation n·x = constant. The
        // suggested origin is an explicit projection of the requested point
        // onto that plane: advice only, never an applied modification. The
        // 1e-6 mm admission threshold is unchanged.
        V origin_delta = add(f.origin, scale(support_origin, -1));
        double signed_distance = dot(f.n, origin_delta);
        if (fabs(signed_distance) > 1e-6) {
            char message[256];
            std::snprintf(message, sizeof(message),
                          "Sketch origin is outside support plane: signed distance %.9g mm "
                          "exceeds the 1e-06 mm tolerance; see sketch_origin_diagnostics in "
                          "the operation result",
                          signed_distance);
            V suggested = add(f.origin, scale(f.n, -signed_distance));
            stage_operation_result(
                {{"sketch_origin_diagnostics",
                  {{"status", "origin_outside_support_plane"},
                   {"distance_to_plane_mm", fabs(signed_distance)},
                   {"signed_distance_to_plane_mm", signed_distance},
                   {"origin_tolerance_mm", 1e-6},
                   {"support_plane",
                    {{"normal", J::array({f.n[0], f.n[1], f.n[2]})},
                     {"constant_mm", dot(f.n, support_origin)}}},
                   {"requested_origin", J::array({f.origin[0], f.origin[1], f.origin[2]})},
                   {"suggested_origin", J::array({suggested[0], suggested[1], suggested[2]})}}}});
            throw std::runtime_error(message);
        }
        V preferred = p.contains("u_axis") ? vec(p["u_axis"])
                                           : (fabs(f.n[0]) < 0.9 ? V{1, 0, 0} : V{0, 1, 0});
        double magnitude = sqrt(dot(preferred, preferred));
        if (magnitude < 1e-9)
            throw std::runtime_error("Sketch u_axis must be a nonzero direction vector");
        V in_plane = add(preferred, scale(f.n, -dot(preferred, f.n)));
        if (sqrt(dot(in_plane, in_plane)) < 1e-9 * magnitude)
            throw std::runtime_error("Sketch u_axis is parallel to the support plane normal");
        f.u = normalized(in_plane);
    }
    f.v = normalized(cross(f.n, f.u));
    if (!p.is_string() && p.contains("v_axis")) {
        // BUG-187: pin the sketch v_axis instead of accepting whatever the
        // support normal implies. When both u_axis and v_axis are supplied,
        // verify orthogonality in the plane and derive normal = u_axis x v_axis
        // so an inverted support normal cannot silently flip v_axis.
        V requested_v = vec(p["v_axis"]);
        double v_magnitude = sqrt(dot(requested_v, requested_v));
        if (v_magnitude < 1e-9)
            throw std::runtime_error("Sketch v_axis must be a nonzero direction vector");
        V v_in_plane = add(requested_v, scale(f.n, -dot(requested_v, f.n)));
        if (sqrt(dot(v_in_plane, v_in_plane)) < 1e-9 * v_magnitude)
            throw std::runtime_error("Sketch v_axis is parallel to the support plane normal");
        f.v = normalized(v_in_plane);
        if (p.contains("u_axis")) {
            if (fabs(dot(f.u, f.v)) > 1e-6)
                throw std::runtime_error(
                    "Sketch u_axis and v_axis must be orthogonal in the plane");
            f.n = normalized(cross(f.u, f.v));
        } else {
            f.u = normalized(cross(f.v, f.n));
        }
    }
    double best = 10;
    f.orientation = -1;
    collect_datum_planes_quiet();
    for (auto p : planes) {
        V normal = {p.n[0], p.n[1], p.n[2]};
        double d = fabs(dot(f.n, normal));
        if (d < best && d < 0.95) {
            best = d;
            f.orientation = p.id;
        }
    }
    if (f.orientation < 0)
        throw std::runtime_error("No sketch orientation reference");
    f.orientation_exact = best < 1e-6;
    return f;
}
// Declared here so sketch() can create the helper support features without
// moving the whole feature group; generic_points() is defined in surfaces.cpp.
// through_points_plane() is defined in generic_pattern.cpp; generic_internal.h
// declares it.
static std::string helper_label() {
    static int sequence = 0;
    for (;;) {
        std::string label = "mdo" + std::to_string(++sequence);
        if (!aliases.contains(label))
            return label;
    }
}
// BUG-097 L2: two datum planes exactly perpendicular to an oblique support
// fully determine the sketch frame (one orientation reference, one projection
// anchor). They are ordinary datum_point/datum_plane features so the sketch
// keeps a native, editable support instead of a hand-built matrix.
static int build_helper_orientation(Frame &frame) {
    V locations[4] = {frame.origin, add(frame.origin, frame.u), add(frame.origin, frame.v),
                      add(frame.origin, frame.n)};
    std::string labels[4];
    for (int i = 0; i < 4; i++) {
        labels[i] = helper_label();
        J op = {{"op", "datum_points"},
                {"label", labels[i]},
                {"reference", {{"kind", "default_csys"}}},
                {"points", J::array({J{{"name", "p"}, {"position", xyz(locations[i].data())}}})}};
        generic_points(op);
    }
    auto plane = [&](int a, int b, int c) {
        J op = {{"op", "datum_plane"},
                {"label", helper_label()},
                {"reference",
                 {{"kind", "through_points"},
                  {"points", J::array({labels[a], labels[b], labels[c]})}}}};
        J details = through_points_plane(op);
        return details["plane_frame"]["surface_id"].get<int>();
    };
    int normal_u = plane(0, 2, 3);
    plane(0, 1, 3);
    return normal_u;
}
// BUG-173: compute the mean 2D coordinate of the requested sketch entities so a
// helper anchor plane passes through the profile region rather than far away.
static std::array<double, 2> sketch_entity_centroid(const J &op) {
    double sum_u = 0.0, sum_v = 0.0;
    int count = 0;
    auto push_pt = [&](const J &pt) {
        if (pt.is_array() && pt.size() >= 2 && pt[0].is_number() && pt[1].is_number()) {
            const double u = pt[0].get<double>(), v = pt[1].get<double>();
            if (std::isfinite(u) && std::isfinite(v)) {
                sum_u += u;
                sum_v += v;
                count++;
            }
        }
    };
    if (op.contains("entities") && op["entities"].is_array()) {
        for (const auto &e : op["entities"]) {
            if (!e.is_object())
                continue;
            for (const char *key : {"start", "end", "min", "max", "center", "origin"})
                if (e.contains(key))
                    push_pt(e[key]);
            for (const char *list_key : {"points", "control_points"})
                if (e.contains(list_key) && e[list_key].is_array())
                    for (const auto &pt : e[list_key])
                        push_pt(pt);
        }
    }
    if (count == 0)
        return {0.0, 0.0};
    return {sum_u / count, sum_v / count};
}
// BUG-173: when a singly-tilted support plane is perpendicular to one existing
// datum plane (so orientation_exact=true and build_helper_orientation did not
// run), no second perpendicular datum plane may exist in the model. Creo's
// ProSectionEntityFromProjection returns PRO_TK_BAD_INPUTS (-2) on oblique
// datum planes, leaving the section with only one reference and causing
// ProSectionSolve to fail with -1 and zero section errors. Build one
// deterministic datum plane perpendicular to BOTH frame.n and orient_normal,
// passing through the profile centroid, before creating the incomplete sketch.
static int build_helper_anchor_plane(const Frame &frame, const V &orient_normal, const J &op) {
    V orient_unit = normalized(orient_normal);
    V anchor_normal = normalized(cross(frame.n, orient_unit));
    const auto centroid = sketch_entity_centroid(op);
    V base = add(frame.origin, add(scale(frame.u, centroid[0]), scale(frame.v, centroid[1])));
    V locations[3] = {base, add(base, scale(orient_unit, 100.0)), add(base, scale(frame.n, 100.0))};
    std::string labels[3];
    for (int i = 0; i < 3; i++) {
        labels[i] = helper_label();
        J pt_op = {
            {"op", "datum_points"},
            {"label", labels[i]},
            {"reference", {{"kind", "default_csys"}}},
            {"points", J::array({J{{"name", "p"}, {"position", xyz(locations[i].data())}}})}};
        generic_points(pt_op);
    }
    J pl_op = {
        {"op", "datum_plane"},
        {"label", helper_label()},
        {"reference",
         {{"kind", "through_points"}, {"points", J::array({labels[0], labels[1], labels[2]})}}}};
    J details = through_points_plane(pl_op);
    int surface_id = details["plane_frame"]["surface_id"].get<int>();
    log("SKETCH_ANCHOR_HELPER=1 support=%d anchor=%d normal=%.6f,%.6f,%.6f\n", frame.surface,
        surface_id, anchor_normal[0], anchor_normal[1], anchor_normal[2]);
    return surface_id;
}
ProSectionPointType point_type(const std::string &s) {
    return s == "start"    ? PRO_ENT_START
           : s == "end"    ? PRO_ENT_END
           : s == "center" ? PRO_ENT_CENTER
                           : PRO_ENT_WHOLE;
}
// FEAT-034/T02: one explicit direction field. dir=+1 sweeps counterclockwise
// from the logical start to the logical end in the user's sketch frame (the
// legacy meaning of start/end); dir=-1 sweeps clockwise. A stored Pro2dArcdef
// is always counterclockwise, so a clockwise arc or a mirrored section frame
// stores the two angles swapped; the swap map keeps the user's logical
// endpoints under their own names and start/end dimension references.
std::map<int, bool> arc_endpoint_swapped;
std::map<std::string, bool> arc_logical_swapped;
int arc_direction(const J &e) {
    if (!e.contains("dir"))
        return 1;
    const J &value = e.at("dir");
    if (!value.is_number_integer())
        throw std::runtime_error(
            "Arc dir must be the strict integer +1 (counterclockwise) or -1 (clockwise)");
    int dir = value.get<int>();
    if (dir != 1 && dir != -1)
        throw std::runtime_error(
            "Arc dir must be the strict integer +1 (counterclockwise) or -1 (clockwise)");
    return dir;
}
// ArcRepresentation is declared in generic_api.h so sketch_edit.cpp shares it.
ArcRepresentation arc_representation(double logical_start, double logical_end, int dir,
                                     bool mirrored) {
    double start = logical_start, end = logical_end;
    bool swapped = false;
    if (dir == -1) {
        std::swap(start, end);
        swapped = !swapped;
    }
    if (mirrored) {
        std::swap(start, end);
        swapped = !swapped;
    }
    double turn = 2 * acos(-1.0);
    if (fabs(remainder(end - start, turn)) < 1e-12)
        throw std::runtime_error("Arc sweep must be strictly between 0 and 360 degrees; "
                                 "use circle for a complete circle");
    start = fmod(start + turn, turn);
    end = fmod(end + turn, turn);
    if (fabs(start) < 1e-12)
        start = 0;
    if (fabs(end) < 1e-12)
        end = 0;
    if (end <= start)
        end += turn;
    return {start, end, swapped};
}
// FEAT-034/T02: a user start/end reference must stay on the user's own
// endpoint even when the stored representation is swapped.
ProSectionPointType logical_point(int entity, ProSectionPointType type) {
    if (type != PRO_ENT_START && type != PRO_ENT_END)
        return type;
    auto swapped = arc_endpoint_swapped.find(entity);
    if (swapped != arc_endpoint_swapped.end() && swapped->second)
        return type == PRO_ENT_START ? PRO_ENT_END : PRO_ENT_START;
    return type;
}
// Constraint references need a real location on the referenced entity; the
// section origin degenerates with arcs centered there (BUG-068) and idx_pnt
// must stay unused for non-spline entities per the Toolkit contract.
ProSelection selected(ProSection section, int id, ProSectionPointType type) {
    type = logical_point(id, type);
    Pro2dEntdef *def = nullptr;
    CK(ProSectionEntityGet(section, id, &def));
    Pro2dPnt p;
    bool have = false;
    if (def->type == PRO_2D_LINE || def->type == PRO_2D_CENTER_LINE) {
        auto line = (Pro2dLinedef *)def;
        if (type == PRO_ENT_END) {
            p[0] = line->end2[0];
            p[1] = line->end2[1];
        } else if (type == PRO_ENT_START) {
            p[0] = line->end1[0];
            p[1] = line->end1[1];
        } else {
            p[0] = (line->end1[0] + line->end2[0]) / 2;
            p[1] = (line->end1[1] + line->end2[1]) / 2;
        }
        have = true;
    } else if (def->type == PRO_2D_CIRCLE) {
        auto circle = (Pro2dCircledef *)def;
        if (type == PRO_ENT_CENTER) {
            p[0] = circle->center[0];
            p[1] = circle->center[1];
        } else {
            p[0] = circle->center[0] + circle->radius;
            p[1] = circle->center[1];
        }
        have = true;
    } else if (def->type == PRO_2D_ARC) {
        auto arc = (Pro2dArcdef *)def;
        if (type == PRO_ENT_START || type == PRO_ENT_END) {
            double a = type == PRO_ENT_START ? arc->start_angle : arc->end_angle;
            p[0] = arc->center[0] + arc->radius * cos(a);
            p[1] = arc->center[1] + arc->radius * sin(a);
        } else if (type == PRO_ENT_CENTER) {
            p[0] = arc->center[0];
            p[1] = arc->center[1];
        } else {
            double a = (arc->start_angle + arc->end_angle) / 2;
            p[0] = arc->center[0] + arc->radius * cos(a);
            p[1] = arc->center[1] + arc->radius * sin(a);
        }
        have = true;
    }
    ProSelection s = nullptr;
    CK(ProSectionEntityGetSelected(section, id, type, have ? p : nullptr, PRO_VALUE_UNUSED, &s));
    return s;
}
// BUG-097 L2: structured failure receipt for feature completion. The
// ProErrorlist traversal in errors() (geometry.cpp) has always logged and
// concatenated element errors; the actual loss point was downstream �?a failed
// CompleteFeature only surfaced "Toolkit call CompleteFeature failed with code
// -1", leaving the element/type/error triples and the original section solver
// messages in native.log. The report below is bounded (element sample cap 20,
// section sample cap 20, totals kept) and every missing piece stays explicitly
// unavailable instead of being fabricated.
J last_feature_error_report = nullptr;
J feature_error_report(const char *api, ProError code, const char *failed_stage) {
    J sample = J::array();
    for (const auto &entry : feature_error_entries)
        sample.push_back(
            {{"element", entry.element}, {"type", entry.type}, {"error", entry.error}});
    J section = J::array();
    for (const auto &message : section_error_messages)
        section.push_back(message);
    J section_errors = {{"available", section_error_captured},
                        {"total", section_error_captured ? J(section_error_total) : J(nullptr)},
                        {"truncated", section_error_captured &&
                                          section_error_total > (int)section_error_messages.size()},
                        {"sample", section}};
    if (!section_error_captured)
        section_errors["unavailable_reason"] = "no section solve ran before this failure";
    return {{"api", api},
            {"code", code},
            {"failed_stage", failed_stage},
            {"element_errors",
             {{"total", feature_error_total},
              {"truncated", feature_error_total > (int)feature_error_entries.size()},
              {"sample", sample}}},
            {"section_errors", section_errors}};
}
void redefine(ProFeature *f, ProElement root) {
    ProFeatureCreateOptions *options = nullptr;
    CK(ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, (ProArray *)&options));
    options[0] = PRO_FEAT_CR_NO_OPTS;
    ProErrorlist es = {};
    ProError e = ProFeatureWithoptionsRedefine(nullptr, f, root, options, PRO_REGEN_NO_FLAGS, &es);
    errors(es);
    ProArrayFree((ProArray *)&options);
    if (e != PRO_TK_NO_ERROR)
        last_feature_error_report =
            feature_error_report("ProFeatureWithoptionsRedefine", e, "CompleteFeature");
    check(e, "CompleteFeature");
}
// BUG-064/T05: datum-plane projections into a sketch only succeed when the
// plane is orthogonal to the support plane. On a tilted support every
// principal datum plane is oblique, so the sketch is left with the single
// orientation projection and ProSectionSolve fails. A datum axis parallel to
// the support plane still projects to a line reference; collect those axes.
struct AxisRef {
    int id;
    V direction;
};
static std::vector<AxisRef> axis_refs;
static ProError axis_ref_cb(ProGeomitem *item, ProError status, ProAppData) {
    if (status)
        return PRO_TK_NO_ERROR;
    AxisGeometry geometry = inspect_axis_geometry(item);
    if (geometry.known)
        axis_refs.push_back(
            {item->id, {geometry.direction[0], geometry.direction[1], geometry.direction[2]}});
    return PRO_TK_NO_ERROR;
}
static ProError axis_feat_cb(ProFeature *f, ProError status, ProAppData) {
    ProFeattype type;
    if (!status && ProFeatureTypeGet(f, &type) == PRO_TK_NO_ERROR &&
        (type == PRO_FEAT_DATUM_AXIS || type == PRO_FEAT_DATUM))
        ProFeatureGeomitemVisit(f, PRO_AXIS, axis_ref_cb, nullptr, nullptr);
    return PRO_TK_NO_ERROR;
}
// DEV-047 T06: describe the solved section with the entities the kernel will
// actually use. A failed feature creation can then distinguish an open or
// branched contour from a geometry or feature-tree problem without guessing
// the cause from a bare Toolkit code.
struct SectionEdge {
    int entity;
    int first;
    int second;
    std::vector<std::array<double, 2>> samples;
};
static double polygon_signed_area_2d(const std::vector<std::array<double, 2>> &poly) {
    if (poly.size() < 3)
        return 0.0;
    double sum = 0.0;
    for (size_t i = 0; i < poly.size(); i++) {
        const auto &a = poly[i];
        const auto &b = poly[(i + 1) % poly.size()];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    return 0.5 * sum;
}
static bool point_in_polygon_2d(const std::array<double, 2> &p,
                                const std::vector<std::array<double, 2>> &poly) {
    if (poly.size() < 3)
        return false;
    bool inside = false;
    for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
        double xi = poly[i][0], yi = poly[i][1];
        double xj = poly[j][0], yj = poly[j][1];
        bool intersect = ((yi > p[1]) != (yj > p[1])) &&
                         (p[0] < (xj - xi) * (p[1] - yi) / ((yj - yi) + 1e-30) + xi);
        if (intersect)
            inside = !inside;
    }
    return inside;
}
static bool sample_section_entity_2d(ProSection section, int entity, int steps,
                                     std::vector<std::array<double, 2>> &out) {
    out.clear();
    out.reserve((size_t)steps + 1);
    for (int k = 0; k <= steps; k++) {
        double t = (double)k / (double)steps;
        ProVector pt = {0.0, 0.0, 0.0};
        if (ProSectionEntityEval(section, entity, t, pt, nullptr, nullptr) != PRO_TK_NO_ERROR)
            return false;
        if (!std::isfinite(pt[0]) || !std::isfinite(pt[1]))
            return false;
        out.push_back({pt[0], pt[1]});
    }
    return out.size() >= 2;
}
J section_profile_summary(ProSection section, const char *phase) {
    J summary = {{"available", false}, {"query_code", 0}};
    ProIntlist ids = nullptr;
    int count = 0;
    ProError code = ProSectionEntityIdsGet(section, &ids, &count);
    if (code) {
        summary["query_code"] = code;
        log("SECTION_PROFILE_UNAVAILABLE phase=%s code=%d\n", phase, code);
        return summary;
    }
    const double tolerance = 1e-6;
    std::vector<std::array<double, 2>> points, representatives;
    std::vector<std::vector<int>> members;
    std::vector<int> node_entity;
    std::vector<SectionEdge> edges;
    std::vector<std::pair<std::vector<std::array<double, 2>>, double>> closed_geom;
    bool area_available = true;
    int curves = 0, standalone = 0, construction = 0, references = 0, unsupported = 0, bsplines = 0,
        text_entities = 0;
    auto node = [&](const std::array<double, 2> &point, int entity) {
        for (size_t index = 0; index < representatives.size(); index++) {
            if (hypot(point[0] - representatives[index][0], point[1] - representatives[index][1]) <=
                tolerance) {
                int position = (int)points.size();
                points.push_back(point);
                members[index].push_back(position);
                return (int)index;
            }
        }
        int position = (int)points.size();
        points.push_back(point);
        representatives.push_back(point);
        members.push_back({position});
        node_entity.push_back(entity);
        return (int)representatives.size() - 1;
    };
    auto edge = [&](int entity, const std::array<double, 2> &a, const std::array<double, 2> &b,
                    std::vector<std::array<double, 2>> samples) {
        curves++;
        if (samples.size() >= 2) {
            double d_fwd = hypot(samples.front()[0] - a[0], samples.front()[1] - a[1]) +
                           hypot(samples.back()[0] - b[0], samples.back()[1] - b[1]);
            double d_rev = hypot(samples.front()[0] - b[0], samples.front()[1] - b[1]) +
                           hypot(samples.back()[0] - a[0], samples.back()[1] - a[1]);
            if (d_rev < d_fwd)
                std::reverse(samples.begin(), samples.end());
        }
        edges.push_back({entity, node(a, entity), node(b, entity), std::move(samples)});
    };
    for (int index = 0; index < count; index++) {
        int entity = ids[index];
        ProBoolean is_construction = PRO_B_FALSE, is_projection = PRO_B_FALSE;
        if (!ProSectionEntityIsConstruction(section, entity, &is_construction) && is_construction) {
            construction++;
            continue;
        }
        if (!ProSectionEntityIsProjection(section, entity, &is_projection) && is_projection) {
            references++;
            continue;
        }
        Pro2dEntdef *def = nullptr;
        if (ProSectionEntityGet(section, entity, &def)) {
            unsupported++;
            continue;
        }
        if (def->type == PRO_2D_CENTER_LINE)
            continue; // Construction axis for revolve; never a profile boundary.
        if (def->type == PRO_2D_LINE) {
            auto line = (Pro2dLinedef *)def;
            std::array<double, 2> a = {line->end1[0], line->end1[1]};
            std::array<double, 2> b = {line->end2[0], line->end2[1]};
            edge(entity, a, b, {a, b});
        } else if (def->type == PRO_2D_ARC) {
            auto arc = (Pro2dArcdef *)def;
            auto at = [&](double angle) {
                return std::array<double, 2>{arc->center[0] + arc->radius * cos(angle),
                                             arc->center[1] + arc->radius * sin(angle)};
            };
            std::vector<std::array<double, 2>> samples;
            if (!sample_section_entity_2d(section, entity, 48, samples))
                area_available = false;
            edge(entity, at(arc->start_angle), at(arc->end_angle), std::move(samples));
        } else if (def->type == PRO_2D_CIRCLE) {
            standalone++;
            auto circle = (Pro2dCircledef *)def;
            double r = fabs(circle->radius);
            std::vector<std::array<double, 2>> poly;
            poly.reserve(64);
            const double two_pi = 2.0 * acos(-1.0);
            for (int k = 0; k < 64; k++) {
                double ang = two_pi * (double)k / 64.0;
                poly.push_back(
                    {circle->center[0] + r * cos(ang), circle->center[1] + r * sin(ang)});
            }
            closed_geom.push_back({std::move(poly), acos(-1.0) * r * r});
        } else if (def->type == PRO_2D_ELLIPSE) {
            standalone++;
            auto ellipse = (Pro2dEllipsedef *)def;
            std::vector<std::array<double, 2>> poly;
            if (!sample_section_entity_2d(section, entity, 64, poly))
                area_available = false;
            else
                closed_geom.push_back(
                    {std::move(poly), acos(-1.0) * fabs(ellipse->x_radius * ellipse->y_radius)});
        } else if (def->type == PRO_2D_SPLINE) {
            auto spline = (Pro2dSplinedef *)def;
            if (spline->n_points < 2)
                unsupported++;
            else if (spline->tangency_type == PRO_2D_SPLINE_TAN_PERIODIC) {
                standalone++;
                std::vector<std::array<double, 2>> poly;
                if (!sample_section_entity_2d(section, entity, 64, poly))
                    area_available = false;
                else
                    closed_geom.push_back({poly, fabs(polygon_signed_area_2d(poly))});
            } else {
                std::vector<std::array<double, 2>> samples;
                if (!sample_section_entity_2d(section, entity, 64, samples))
                    area_available = false;
                edge(entity, {spline->point_arr[0][0], spline->point_arr[0][1]},
                     {spline->point_arr[spline->n_points - 1][0],
                      spline->point_arr[spline->n_points - 1][1]},
                     std::move(samples));
            }
        } else if (def->type == PRO_2D_B_SPLINE) {
            bsplines++;
            // FEAT-066: a clamped B-spline interpolates its first and last
            // control point, so the profile contour endpoints are those two.
            auto bspline = (Pro2dBSplinedef *)def;
            if (bspline->num_c_points < 2 || !bspline->c_pnts)
                unsupported++;
            else {
                std::vector<std::array<double, 2>> samples;
                if (!sample_section_entity_2d(section, entity, 64, samples))
                    area_available = false;
                edge(entity, {bspline->c_pnts[0][0], bspline->c_pnts[0][1]},
                     {bspline->c_pnts[bspline->num_c_points - 1][0],
                      bspline->c_pnts[bspline->num_c_points - 1][1]},
                     std::move(samples));
            }
        } else if (def->type == PRO_2D_POLYLINE) {
            auto polyline = (Pro2dPolylinedef *)def;
            if (polyline->n_points < 2)
                unsupported++;
            else {
                std::vector<std::array<double, 2>> samples;
                samples.reserve((size_t)polyline->n_points);
                for (unsigned int k = 0; k < polyline->n_points; k++)
                    samples.push_back({polyline->point_arr[k][0], polyline->point_arr[k][1]});
                edge(entity, {polyline->point_arr[0][0], polyline->point_arr[0][1]},
                     {polyline->point_arr[polyline->n_points - 1][0],
                      polyline->point_arr[polyline->n_points - 1][1]},
                     std::move(samples));
            }
        } else if (def->type == PRO_2D_TEXT) {
            standalone++;
            text_entities++;
            area_available = false;
        }
    }
    std::vector<int> degrees(representatives.size(), 0);
    std::vector<std::vector<std::pair<int, int>>> adjacency(representatives.size());
    for (int index = 0; index < (int)edges.size(); index++) {
        degrees[edges[index].first]++;
        degrees[edges[index].second]++;
        adjacency[edges[index].first].push_back({index, edges[index].second});
        adjacency[edges[index].second].push_back({index, edges[index].first});
    }
    std::vector<bool> used(edges.size(), false);
    int contours = 0, closed = 0, open_ends = 0, branched = 0;
    std::string open_log;
    for (size_t seed = 0; seed < edges.size(); seed++) {
        if (used[seed])
            continue;
        contours++;
        bool all_closed = true;
        std::vector<int> stack = {(int)seed}, component_edges, component_nodes;
        while (!stack.empty()) {
            int current = stack.back();
            stack.pop_back();
            if (used[current])
                continue;
            used[current] = true;
            component_edges.push_back(current);
            int nodes[2] = {edges[current].first, edges[current].second};
            for (int end : nodes) {
                component_nodes.push_back(end);
                for (auto neighbour : adjacency[end])
                    if (!used[neighbour.first])
                        stack.push_back(neighbour.first);
            }
        }
        std::sort(component_nodes.begin(), component_nodes.end());
        component_nodes.erase(std::unique(component_nodes.begin(), component_nodes.end()),
                              component_nodes.end());
        for (int current : component_nodes) {
            if (degrees[current] != 2)
                all_closed = false;
            if (degrees[current] == 1) {
                open_ends++;
                char line[256];
                snprintf(line, sizeof(line),
                         "SECTION_PROFILE_OPEN phase=%s entity=%d point=%.9f,%.9f\n", phase,
                         node_entity[current], representatives[current][0],
                         representatives[current][1]);
                open_log += line;
            } else if (degrees[current] > 2)
                branched++;
        }
        if (all_closed) {
            closed++;
            if (area_available && !component_edges.empty()) {
                std::vector<bool> walked(edges.size(), false);
                std::vector<std::array<double, 2>> poly;
                int start_edge = component_edges[0];
                walked[start_edge] = true;
                int curr_node = edges[start_edge].second;
                const auto &s0 = edges[start_edge].samples;
                if (s0.size() < 2) {
                    area_available = false;
                } else {
                    for (size_t k = 0; k + 1 < s0.size(); k++)
                        poly.push_back(s0[k]);
                    size_t walked_count = 1;
                    while (walked_count < component_edges.size()) {
                        int next_edge = -1;
                        bool forward = true;
                        for (auto neighbour : adjacency[curr_node]) {
                            if (!walked[neighbour.first]) {
                                next_edge = neighbour.first;
                                forward = (edges[next_edge].first == curr_node);
                                break;
                            }
                        }
                        if (next_edge < 0) {
                            area_available = false;
                            break;
                        }
                        walked[next_edge] = true;
                        walked_count++;
                        const auto &sk = edges[next_edge].samples;
                        if (sk.size() < 2) {
                            area_available = false;
                            break;
                        }
                        if (forward) {
                            for (size_t k = 0; k + 1 < sk.size(); k++)
                                poly.push_back(sk[k]);
                            curr_node = edges[next_edge].second;
                        } else {
                            for (size_t k = sk.size() - 1; k > 0; k--)
                                poly.push_back(sk[k]);
                            curr_node = edges[next_edge].first;
                        }
                    }
                    if (area_available && poly.size() >= 3) {
                        double area = fabs(polygon_signed_area_2d(poly));
                        if (std::isfinite(area))
                            closed_geom.push_back({std::move(poly), area});
                        else
                            area_available = false;
                    }
                }
            }
        }
    }
    contours += standalone;
    closed += standalone;
    bool has_solved_area = false;
    double solved_section_area_mm2 = 0.0;
    if (area_available && unsupported == 0 && !closed_geom.empty()) {
        double total_area = 0.0;
        for (size_t i = 0; i < closed_geom.size(); i++) {
            int depth = 0;
            const auto &probe = closed_geom[i].first[0];
            for (size_t j = 0; j < closed_geom.size(); j++) {
                if (i == j)
                    continue;
                if (closed_geom[i].second >= closed_geom[j].second - 1e-9)
                    continue;
                if (point_in_polygon_2d(probe, closed_geom[j].first))
                    depth++;
            }
            total_area += closed_geom[i].second * (depth % 2 == 0 ? 1.0 : -1.0);
        }
        if (std::isfinite(total_area) && total_area > 0.0) {
            has_solved_area = true;
            solved_section_area_mm2 = total_area;
        }
    }
    // BUG-049/N03: bounded endpoint-gap diagnostics for the two-stage
    // comparison (input analysis vs solved section). The clustering tolerance
    // above is this diagnostic's own sampling value; it is never claimed to be
    // a kernel welding tolerance. Every open end keeps its total in
    // open_ends; the samples below are capped and flagged when truncated.
    double max_cluster_spread = 0.0;
    for (size_t cluster = 0; cluster < members.size(); cluster++) {
        const std::vector<int> &list = members[cluster];
        for (size_t a = 0; a < list.size(); a++)
            for (size_t b = a + 1; b < list.size(); b++)
                max_cluster_spread =
                    std::max(max_cluster_spread, hypot(points[list[a]][0] - points[list[b]][0],
                                                       points[list[a]][1] - points[list[b]][1]));
    }
    double max_endpoint_gap = 0.0;
    std::vector<J> all_open_samples;
    for (size_t current = 0; current < representatives.size(); current++) {
        if (degrees[current] != 1)
            continue;
        int nearest = -1;
        double nearest_gap = 0.0;
        for (size_t other = 0; other < representatives.size(); other++) {
            if (other == current)
                continue;
            double distance = hypot(representatives[current][0] - representatives[other][0],
                                    representatives[current][1] - representatives[other][1]);
            if (nearest < 0 || distance < nearest_gap) {
                nearest = (int)other;
                nearest_gap = distance;
            }
        }
        max_endpoint_gap = std::max(max_endpoint_gap, nearest_gap);
        all_open_samples.push_back(
            {{"entity", node_entity[current]},
             {"point", {representatives[current][0], representatives[current][1]}},
             {"nearest_entity", nearest < 0 ? J(nullptr) : J(node_entity[nearest])},
             {"nearest_point",
              nearest < 0 ? J(nullptr)
                          : J::array({representatives[nearest][0], representatives[nearest][1]})},
             {"nearest_gap_mm", nearest_gap}});
    }
    std::sort(all_open_samples.begin(), all_open_samples.end(), [](const J &a, const J &b) {
        double ga = a.value("nearest_gap_mm", 0.0), gb = b.value("nearest_gap_mm", 0.0);
        if (ga != gb)
            return ga < gb;
        int ea = a.value("entity", 0), eb = b.value("entity", 0);
        if (ea != eb)
            return ea < eb;
        return a.value("nearest_entity", -1) < b.value("nearest_entity", -1);
    });
    J open_samples = J::array();
    const size_t max_open_samples = 20;
    bool open_samples_truncated = all_open_samples.size() > max_open_samples;
    for (size_t i = 0; i < std::min(all_open_samples.size(), max_open_samples); i++)
        open_samples.push_back(all_open_samples[i]);
    summary = {
        {"available", true},
        {"entities", curves + standalone},
        {"curves", curves},
        {"standalone_curves", standalone},
        {"contours", contours},
        {"closed_contours", closed},
        {"b_spline_entities", bsplines},
        {"text_entities", text_entities},
        {"solved_section_area_mm2", has_solved_area ? J(solved_section_area_mm2) : J(nullptr)},
        {"open_ends", open_ends},
        {"branched_points", branched},
        {"construction_entities", construction},
        {"reference_entities", references},
        {"unsupported_entities", unsupported},
        {"tolerance_mm", tolerance},
        {"tolerance_scope", "diagnostic_endpoint_clustering"},
        {"max_cluster_spread_mm", max_cluster_spread},
        {"max_endpoint_gap_mm", max_endpoint_gap},
        {"open_end_samples", open_samples},
        {"open_end_samples_truncated", open_samples_truncated}};
    log("SECTION_PROFILE phase=%s entities=%d curves=%d standalone=%d contours=%d closed=%d "
        "open_ends=%d branched=%d construction=%d references=%d unsupported=%d tolerance_mm=%.9g "
        "cluster_spread_mm=%.9g endpoint_gap_mm=%.9g\n",
        phase, curves + standalone, curves, standalone, contours, closed, open_ends, branched,
        construction, references, unsupported, tolerance, max_cluster_spread, max_endpoint_gap);
    if (!open_log.empty())
        log("%s", open_log.c_str());
    if (ids)
        ProArrayFree((ProArray *)&ids);
    return summary;
}
// FEAT-034/T02: report the stored section arc geometry as the user's logical
// start/end, tangents, direction and sweep in the sketch-local frame. A failed
// query keeps its raw code and null values; requested input values are never
// echoed as a measured result.
J arc_geometry_report(ProSection section, ProError unavailable_code, const J &entity_specs,
                      const std::map<std::string, int> &entities, const V &origin, const V &u,
                      const V &v, const ProMatrix &loc, bool mirrored) {
    J report = J::array();
    auto to_user = [&](const std::array<double, 2> &xy) {
        V w = {loc[3][0] + xy[0] * loc[0][0] + xy[1] * loc[1][0],
               loc[3][1] + xy[0] * loc[0][1] + xy[1] * loc[1][1],
               loc[3][2] + xy[0] * loc[0][2] + xy[1] * loc[1][2]};
        V offset = add(w, scale(origin, -1));
        return J::array({dot(offset, u), dot(offset, v)});
    };
    for (auto e : entity_specs) {
        if (!e.is_object() || e.value("type", "") != "arc")
            continue;
        std::string name = e.value("name", "");
        J entry = {{"name", name},
                   {"source", "unknown"},
                   {"query_code", nullptr},
                   {"frame", nullptr},
                   {"start_uv", nullptr},
                   {"end_uv", nullptr},
                   {"center_uv", nullptr},
                   {"radius_mm", nullptr},
                   {"start_tangent_uv", nullptr},
                   {"end_tangent_uv", nullptr},
                   {"dir", nullptr},
                   {"sweep_deg", nullptr}};
        auto known = entities.find(name);
        Pro2dEntdef *def = nullptr;
        ProError code = PRO_TK_E_NOT_FOUND;
        if (known != entities.end())
            code = section ? ProSectionEntityGet(section, known->second, &def) : unavailable_code;
        else
            code = unavailable_code;
        if (code == PRO_TK_NO_ERROR && def && def->type == PRO_2D_ARC) {
            auto arc = (Pro2dArcdef *)def;
            auto swapped_entry = arc_logical_swapped.find(name);
            bool flip = swapped_entry != arc_logical_swapped.end() && swapped_entry->second;
            auto at = [&](double angle) {
                return std::array<double, 2>{arc->center[0] + arc->radius * cos(angle),
                                             arc->center[1] + arc->radius * sin(angle)};
            };
            std::array<double, 2> s = flip ? at(arc->end_angle) : at(arc->start_angle),
                                  t = flip ? at(arc->start_angle) : at(arc->end_angle);
            J start_uv = to_user(s), end_uv = to_user(t),
              center = to_user({arc->center[0], arc->center[1]});
            double a0 = atan2(start_uv[1].get<double>() - center[1].get<double>(),
                              start_uv[0].get<double>() - center[0].get<double>()),
                   a1 = atan2(end_uv[1].get<double>() - center[1].get<double>(),
                              end_uv[0].get<double>() - center[0].get<double>());
            int dir = (flip ? -1 : 1) * (mirrored ? -1 : 1);
            auto tangent = [&](double angle) {
                return J::array(
                    {dir > 0 ? -sin(angle) : sin(angle), dir > 0 ? cos(angle) : -cos(angle)});
            };
            entry["source"] = "native";
            entry["query_code"] = 0;
            entry["frame"] = "sketch_local";
            entry["start_uv"] = start_uv;
            entry["end_uv"] = end_uv;
            // BUG-049/N03: measured center and radius for the two-stage
            // comparison against the input echo; null when not queryable.
            entry["center_uv"] = center;
            entry["radius_mm"] = arc->radius;
            entry["start_tangent_uv"] = tangent(a0);
            entry["end_tangent_uv"] = tangent(a1);
            entry["dir"] = dir;
            entry["sweep_deg"] = (arc->end_angle - arc->start_angle) * 180 / acos(-1.0);
        } else
            entry["query_code"] = code;
        report.push_back(entry);
    }
    return report;
}

static J bspline_polyline_points(const J &entity, int segments) {
    const J &control = entity.at("control_points");
    const auto knots = entity.at("knots").get<std::vector<double>>();
    const J raw_weights = entity.value("weights", J(nullptr));
    const auto weights = raw_weights.is_null() ? std::vector<double>(control.size(), 1.0)
                                               : raw_weights.get<std::vector<double>>();
    const int degree = entity.at("degree");
    const int count = (int)control.size();
    const double first = knots.at(degree), last = knots.at(count);
    std::vector<V> homogeneous;
    for (int i = 0; i < count; i++) {
        const double w = weights.at(i);
        homogeneous.push_back(
            {control[i][0].get<double>() * w, control[i][1].get<double>() * w, w});
    }
    J points = J::array({control.front()});
    std::vector<V> work(degree + 1);
    for (int i = 1; i < segments; i++) {
        const double t = first + (last - first) * ((double)i / segments);
        const int span = (int)(std::upper_bound(knots.begin(), knots.end(), t) - knots.begin()) - 1;
        if (span < degree || span >= count)
            throw std::runtime_error("B-spline approximation could not resolve the knot span");
        for (int j = 0; j <= degree; j++)
            work[j] = homogeneous[span - degree + j];
        for (int level = 1; level <= degree; level++)
            for (int j = degree; j >= level; j--) {
                const int index = span - degree + j;
                const double alpha =
                    (t - knots[index]) / (knots[index + degree - level + 1] - knots[index]);
                work[j] = add(scale(work[j - 1], 1.0 - alpha), scale(work[j], alpha));
            }
        const auto &p = work[degree];
        const double x = p[0] / p[2], y = p[1] / p[2];
        if (!std::isfinite(x) || !std::isfinite(y))
            throw std::runtime_error("B-spline approximation produced a nonfinite coordinate");
        points.push_back({x, y});
    }
    points.push_back(control.back());
    return points;
}

void delete_feature_quiet(int feat_id);

struct SketchAutodimSolveFailed : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// Extract closed, non-self-intersecting 2D TrueType glyph contours (outer loops + inner holes)
// via Windows GDI GetGlyphOutlineW(GGO_NATIVE). Avoids Creo 12.4 async ProSectionEntityAdd
// (PRO_2D_TEXT) internal ORDER_DEBUG / PRO_TK_BAD_INPUTS faults while producing true 3D-extrudable
// solid emboss/engrave contours for ASCII, symbols, and CJK text.
static std::vector<std::vector<std::array<double, 2>>> vectorize_truetype_text_loops(
    const std::string &text_utf8, double ox, double oy, double height_mm, double angle_deg,
    const std::string &font_req, bool bold) {
    std::wstring wtext = wide(text_utf8);
    if (wtext.empty())
        return {};

    bool has_non_ascii = false;
    for (wchar_t ch : wtext) {
        if (ch > 0x7F) {
            has_non_ascii = true;
            break;
        }
    }

    auto normalize_font_face = [&](const std::string &req) -> std::wstring {
        std::string lo = req;
        std::transform(lo.begin(), lo.end(), lo.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (lo.empty() || lo == "font" || lo == "font3d" || lo == "default" || lo == "filled")
            return has_non_ascii ? L"Microsoft YaHei" : L"Arial";
        if (lo == "arial")
            return L"Arial";
        return wide(req);
    };

    HDC hdc = CreateCompatibleDC(nullptr);
    if (!hdc)
        throw std::runtime_error("Failed to create Win32 GDI device context for text vectorization");

    struct GdiGuard {
        HDC dc = nullptr;
        HFONT font = nullptr;
        HGDIOBJ old_obj = nullptr;
        ~GdiGuard() {
            if (dc && old_obj)
                SelectObject(dc, old_obj);
            if (font)
                DeleteObject(font);
            if (dc)
                DeleteDC(dc);
        }
    } guard;
    guard.dc = hdc;

    constexpr int kEmHeight = 1000;
    auto select_tt_font = [&](const std::wstring &face) -> bool {
        LOGFONTW lf = {};
        lf.lfHeight = -kEmHeight;
        lf.lfWeight = bold ? FW_BOLD : FW_NORMAL;
        lf.lfCharSet = DEFAULT_CHARSET;
        lf.lfOutPrecision = OUT_TT_ONLY_PRECIS;
        lf.lfClipPrecision = CLIP_DEFAULT_PRECIS;
        lf.lfQuality = ANTIALIASED_QUALITY;
        lf.lfPitchAndFamily = DEFAULT_PITCH | FF_DONTCARE;
        wcsncpy_s(lf.lfFaceName, LF_FACESIZE, face.c_str(), _TRUNCATE);
        HFONT hf = CreateFontIndirectW(&lf);
        if (!hf)
            return false;
        HGDIOBJ prev = SelectObject(hdc, hf);
        TEXTMETRICW tm = {};
        bool is_tt = GetTextMetricsW(hdc, &tm) && ((tm.tmPitchAndFamily & TMPF_TRUETYPE) != 0);
        if (!is_tt) {
            SelectObject(hdc, prev);
            DeleteObject(hf);
            return false;
        }
        if (guard.font) {
            SelectObject(hdc, guard.old_obj);
            DeleteObject(guard.font);
            guard.old_obj = SelectObject(hdc, hf);
        } else {
            guard.old_obj = prev;
        }
        guard.font = hf;
        return true;
    };

    std::wstring primary_face = normalize_font_face(font_req);
    if (!select_tt_font(primary_face)) {
        const wchar_t *fallbacks[] = {has_non_ascii ? L"Microsoft YaHei" : L"Arial", L"Arial",
                                      L"Segoe UI", L"Verdana", L"Tahoma"};
        bool ok = false;
        for (const wchar_t *fb : fallbacks) {
            if (select_tt_font(fb)) {
                ok = true;
                break;
            }
        }
        if (!ok)
            throw std::runtime_error("No TrueType font available for sketch text vectorization");
    }

    MAT2 mat = {};
    mat.eM11.value = 1;
    mat.eM22.value = 1;

    // Calibrate exact scale so nominal capital letter height matches height_mm.
    double cap_height = 716.0;
    {
        GLYPHMETRICS hgm = {};
        DWORD hres = GetGlyphOutlineW(hdc, static_cast<UINT>(L'H'), GGO_METRICS, &hgm, 0, nullptr,
                                      &mat);
        if (hres != GDI_ERROR && hgm.gmBlackBoxY > 100) {
            cap_height = static_cast<double>(hgm.gmBlackBoxY);
        } else {
            TEXTMETRICW tm = {};
            if (GetTextMetricsW(hdc, &tm) && tm.tmAscent > tm.tmInternalLeading)
                cap_height = static_cast<double>(tm.tmAscent - tm.tmInternalLeading);
        }
    }
    const double scale = height_mm / cap_height;
    const double min_font_seg = std::max(8.0, 0.02 / scale);
    const double rad = angle_deg * acos(-1.0) / 180.0;
    const double ca = cos(rad);
    const double sa = sin(rad);

    auto fx_to_dbl = [](const FIXED &fx) -> double {
        return static_cast<double>(fx.value) + static_cast<double>(fx.fract) / 65536.0;
    };

    std::vector<std::vector<std::array<double, 2>>> out_loops;
    double pen_x = 0.0;
    bool have_prev_right = false;
    double prev_right_x = 0.0;

    for (wchar_t wch : wtext) {
        if (wch == L'\r' || wch == L'\n')
            continue;
        GLYPHMETRICS gm = {};
        DWORD cb = GetGlyphOutlineW(hdc, static_cast<UINT>(wch), GGO_NATIVE, &gm, 0, nullptr, &mat);
        if (cb == GDI_ERROR)
            continue;
        if (cb == 0) {
            const double sp = (gm.gmCellIncX > 0) ? static_cast<double>(gm.gmCellIncX)
                                                  : cap_height * 0.35;
            pen_x += sp;
            continue;
        }
        std::vector<BYTE> buf(static_cast<size_t>(cb));
        DWORD cb2 = GetGlyphOutlineW(hdc, static_cast<UINT>(wch), GGO_NATIVE, &gm, cb, buf.data(),
                                     &mat);
        if (cb2 == GDI_ERROR || cb2 == 0)
            continue;

        std::vector<std::vector<std::array<double, 2>>> glyph_loops;
        double glyph_min_x = 1e18;
        double glyph_max_x = -1e18;
        bool has_glyph_pts = false;

        const size_t buf_size = static_cast<size_t>(cb2);
        size_t offset = 0;
        while (offset + sizeof(TTPOLYGONHEADER) <= buf_size) {
            const auto *hdr = reinterpret_cast<const TTPOLYGONHEADER *>(buf.data() + offset);
            const size_t hdr_cb = static_cast<size_t>(hdr->cb);
            if (hdr->dwType != TT_POLYGON_TYPE || hdr_cb < sizeof(TTPOLYGONHEADER) ||
                offset + hdr_cb > buf_size)
                break;

            std::vector<std::array<double, 2>> raw_pts;
            std::array<double, 2> cur = {fx_to_dbl(hdr->pfxStart.x), fx_to_dbl(hdr->pfxStart.y)};
            raw_pts.push_back(cur);

            size_t curve_off = sizeof(TTPOLYGONHEADER);
            while (curve_off + offsetof(TTPOLYCURVE, apfx) <= hdr_cb) {
                const auto *crv =
                    reinterpret_cast<const TTPOLYCURVE *>(buf.data() + offset + curve_off);
                const size_t cp = static_cast<size_t>(crv->cpfx);
                const size_t step = offsetof(TTPOLYCURVE, apfx) + cp * sizeof(POINTFX);
                if (cp == 0 || curve_off + step > hdr_cb)
                    break;
                if (crv->wType == TT_PRIM_LINE) {
                    for (size_t k = 0; k < cp; ++k) {
                        cur = {fx_to_dbl(crv->apfx[k].x), fx_to_dbl(crv->apfx[k].y)};
                        raw_pts.push_back(cur);
                    }
                } else if (crv->wType == TT_PRIM_QSPLINE) {
                    std::array<double, 2> p0 = cur;
                    for (size_t j = 0; j + 1 < cp; ++j) {
                        std::array<double, 2> p1 = {fx_to_dbl(crv->apfx[j].x),
                                                    fx_to_dbl(crv->apfx[j].y)};
                        std::array<double, 2> p2;
                        if (j + 2 == cp) {
                            p2 = {fx_to_dbl(crv->apfx[j + 1].x), fx_to_dbl(crv->apfx[j + 1].y)};
                        } else {
                            p2 = {0.5 * (p1[0] + fx_to_dbl(crv->apfx[j + 1].x)),
                                  0.5 * (p1[1] + fx_to_dbl(crv->apfx[j + 1].y))};
                        }
                        constexpr int kSteps = 3;
                        for (int s = 1; s <= kSteps; ++s) {
                            const double t = static_cast<double>(s) / static_cast<double>(kSteps);
                            const double u = 1.0 - t;
                            raw_pts.push_back(
                                {u * u * p0[0] + 2.0 * u * t * p1[0] + t * t * p2[0],
                                 u * u * p0[1] + 2.0 * u * t * p1[1] + t * t * p2[1]});
                        }
                        p0 = p2;
                    }
                    cur = p0;
                } else if (crv->wType == TT_PRIM_CSPLINE) {
                    std::array<double, 2> p0 = cur;
                    for (size_t j = 0; j + 2 < cp; j += 3) {
                        std::array<double, 2> p1 = {fx_to_dbl(crv->apfx[j].x),
                                                    fx_to_dbl(crv->apfx[j].y)};
                        std::array<double, 2> p2 = {fx_to_dbl(crv->apfx[j + 1].x),
                                                    fx_to_dbl(crv->apfx[j + 1].y)};
                        std::array<double, 2> p3 = {fx_to_dbl(crv->apfx[j + 2].x),
                                                    fx_to_dbl(crv->apfx[j + 2].y)};
                        constexpr int kSteps = 4;
                        for (int s = 1; s <= kSteps; ++s) {
                            const double t = static_cast<double>(s) / static_cast<double>(kSteps);
                            const double u = 1.0 - t;
                            raw_pts.push_back(
                                {u * u * u * p0[0] + 3.0 * u * u * t * p1[0] +
                                     3.0 * u * t * t * p2[0] + t * t * t * p3[0],
                                 u * u * u * p0[1] + 3.0 * u * u * t * p1[1] +
                                     3.0 * u * t * t * p2[1] + t * t * t * p3[1]});
                        }
                        p0 = p3;
                    }
                    cur = p0;
                }
                curve_off += step;
            }

            std::vector<std::array<double, 2>> clean;
            if (!raw_pts.empty()) {
                clean.push_back(raw_pts[0]);
                for (size_t k = 1; k < raw_pts.size(); ++k) {
                    if (hypot(raw_pts[k][0] - clean.back()[0], raw_pts[k][1] - clean.back()[1]) >=
                        min_font_seg)
                        clean.push_back(raw_pts[k]);
                }
                while (clean.size() > 2 &&
                       hypot(clean.back()[0] - clean.front()[0],
                             clean.back()[1] - clean.front()[1]) < min_font_seg) {
                    clean.pop_back();
                }
            }
            if (clean.size() >= 3) {
                for (const auto &pt : clean) {
                    glyph_min_x = std::min(glyph_min_x, pt[0]);
                    glyph_max_x = std::max(glyph_max_x, pt[0]);
                    has_glyph_pts = true;
                }
                glyph_loops.push_back(std::move(clean));
            }
            offset += hdr_cb;
        }

        if (has_glyph_pts) {
            double shift_x = pen_x;
            const double min_gap = cap_height * 0.05;
            if (have_prev_right && (shift_x + glyph_min_x) < prev_right_x + min_gap)
                shift_x = (prev_right_x + min_gap) - glyph_min_x;

            for (const auto &gl : glyph_loops) {
                std::vector<std::array<double, 2>> mm_loop;
                mm_loop.reserve(gl.size());
                for (const auto &pt : gl) {
                    const double lx = (pt[0] + shift_x) * scale;
                    const double ly = pt[1] * scale;
                    mm_loop.push_back({ox + lx * ca - ly * sa, oy + lx * sa + ly * ca});
                }
                if (mm_loop.size() >= 3 && fabs(polygon_signed_area_2d(mm_loop)) >= 1e-4)
                    out_loops.push_back(std::move(mm_loop));
            }
            prev_right_x = shift_x + glyph_max_x;
            have_prev_right = true;
            const double cell_adv =
                (gm.gmCellIncX > 0) ? static_cast<double>(gm.gmCellIncX) : (glyph_max_x + min_gap);
            pen_x = std::max(shift_x + cell_adv, prev_right_x + cap_height * 0.06);
        } else {
            pen_x += (gm.gmCellIncX > 0) ? static_cast<double>(gm.gmCellIncX) : cap_height * 0.35;
        }
    }
    return out_loops;
}

static J sketch_attempt(const J &op, const J &approximations, const char *force_mode,
                        const std::string &fallback_from, const std::string &autodim_error) {
    Frame frame = sketch_frame(op);
    if (!frame.orientation_exact) {
        log("SKETCH_ORIENTATION_HELPER=1 support=%d\n", frame.surface);
        frame.orientation = build_helper_orientation(frame);
    }
    // BUG-173: before opening an incomplete sketch feature, make sure at least
    // one datum plane perpendicular to BOTH the support plane and the
    // orientation plane exists. Standard XY/XZ/YZ supports already satisfy this
    // via the template datum planes (zero extra features created); singly-tilted
    // through_points planes get one reusable helper anchor plane so
    // ProSectionEntityFromProjection succeeds deterministically and
    // pin_coordinate_origin can pin both section axes.
    collect_datum_planes_quiet();
    V orient_normal = frame.n;
    for (const auto &p : planes)
        if (p.id == frame.orientation)
            orient_normal = normalized(V{p.n[0], p.n[1], p.n[2]});
    int helper_anchor_surface_id = -1;
    bool has_orthogonal_anchor = false;
    for (const auto &p : planes) {
        if (p.id == frame.orientation)
            continue;
        V n = normalized(V{p.n[0], p.n[1], p.n[2]});
        if (fabs(dot(n, frame.n)) < 1e-5 && fabs(dot(n, orient_normal)) < 1e-5) {
            has_orthogonal_anchor = true;
            break;
        }
    }
    if (!has_orthogonal_anchor && fabs(dot(orient_normal, frame.n)) < 1e-5) {
        helper_anchor_surface_id = build_helper_anchor_plane(frame, orient_normal, op);
    }
    ProSelection plane_ref = selection(frame.surface, PRO_SURFACE),
                 orient = selection(frame.orientation, PRO_SURFACE);
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_CURVE);
    integer(root, PRO_E_CURVE_TYPE, PRO_CURVE_TYPE_SKETCHED);
    std::wstring label = wide(op.at("label"));
    text(root, PRO_E_STD_FEATURE_NAME, label.c_str());
    ProElement setup = node(node(root, PRO_E_STD_SECTION), PRO_E_STD_SEC_SETUP_PLANE);
    ref(setup, PRO_E_STD_SEC_PLANE, plane_ref);
    integer(setup, PRO_E_STD_SEC_PLANE_VIEW_DIR, PRO_SEC_VIEW_DIR_SIDE_ONE);
    integer(setup, PRO_E_STD_SEC_PLANE_ORIENT_DIR, PRO_SEC_ORIENT_DIR_UP);
    ref(setup, PRO_E_STD_SEC_PLANE_ORIENT_REF, orient);
    ProFeature f = {};
    bool root_extracted = false;
    bool in_solve = false;
    bool fallback_eligible = false;
    try {
        f = create(root, PRO_FEAT_CR_INCOMPLETE_FEAT);
        CK(ProElementFree(&root));
        root = nullptr;
        CK(ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &root));
        root_extracted = true;
        ProElement sk = get(root, {PRO_E_STD_SECTION, PRO_E_SKETCHER});
        ProSection section = nullptr;
        CK(ProElementSpecialvalueGet(sk, nullptr, (ProAppData *)&section));
        int projected;
        CK(ProSectionEntityFromProjection(section, orient, &projected));
        std::vector<int> coordinate_anchors = {projected};
        collect_datum_planes_quiet();
        // BUG-087 + BUG-173: order candidate datum planes so planes perpendicular
        // to both support and orientation (including any helper anchor just built)
        // are tried first, followed by planes perpendicular to the support, and
        // finally general non-parallel planes as a last resort. This avoids
        // hundreds of guaranteed PRO_TK_BAD_INPUTS (-2) calls on oblique planes.
        for (const auto &p : planes)
            if (p.id == frame.orientation)
                orient_normal = normalized(V{p.n[0], p.n[1], p.n[2]});
        std::vector<int> tier0, tier1, tier2;
        for (const auto &p : planes) {
            V n = normalized(V{p.n[0], p.n[1], p.n[2]});
            if (p.id == frame.orientation || fabs(dot(n, frame.n)) >= 0.95)
                continue;
            double to_orientation = fabs(dot(n, orient_normal));
            if (to_orientation >= 1 - 1e-6) {
                log("SKETCH_ANCHOR_SKIPPED=%d parallel_to_orientation=%.9f\n", p.id,
                    to_orientation);
                continue;
            }
            double to_support = fabs(dot(n, frame.n));
            if (p.id == helper_anchor_surface_id)
                tier0.insert(tier0.begin(), p.id);
            else if (to_support < 1e-5 && to_orientation < 1e-5)
                tier0.push_back(p.id);
            else if (to_support < 1e-4)
                tier1.push_back(p.id);
            else
                tier2.push_back(p.id);
        }
        auto try_anchor_planes = [&](const std::vector<int> &ids) {
            for (int pid : ids) {
                if (coordinate_anchors.size() >= 2)
                    return;
                ProSelection s = selection(pid, PRO_SURFACE);
                ProError e = ProSectionEntityFromProjection(section, s, &projected);
                ProSelectionFree(&s);
                log("PROJECT_REFERENCE=%d code=%d entity=%d\n", pid, e, projected);
                if (!e) {
                    coordinate_anchors.push_back(projected);
                    log("SKETCH_ANCHOR_PLANE=%d\n", pid);
                    return;
                }
            }
        };
        try_anchor_planes(tier0);
        try_anchor_planes(tier1);
        try_anchor_planes(tier2);
        if (coordinate_anchors.size() == 1) {
            // No usable datum plane existed, so the section carries only the
            // orientation reference and ProSectionSolve fails. Fall back to a
            // datum axis parallel to the support plane; its projection is a line
            // reference. An oblique axis would project to a point and is skipped.
            V orient_line = cross(frame.n, orient_normal);
            double length = sqrt(dot(orient_line, orient_line));
            axis_refs.clear();
            CK(ProSolidFeatVisit((ProSolid)board, axis_feat_cb, nullptr, nullptr));
            for (auto &a : axis_refs) {
                if (fabs(dot(a.direction, frame.n)) > 1e-6)
                    continue;
                if (length > 1e-9 && fabs(dot(a.direction, orient_line)) / length > 1 - 1e-6)
                    continue;
                ProSelection s = selection(a.id, PRO_AXIS);
                ProError e = ProSectionEntityFromProjection(section, s, &projected);
                ProSelectionFree(&s);
                log("PROJECT_REFERENCE_AXIS=%d code=%d entity=%d\n", a.id, e, projected);
                if (!e) {
                    coordinate_anchors.push_back(projected);
                    log("SKETCH_ANCHOR_AXIS=%d\n", a.id);
                    break;
                }
            }
            if (coordinate_anchors.size() == 1)
                log("SKETCH_REFERENCE_INCOMPLETE axes=%d\n", (int)axis_refs.size());
        }
        ProMatrix loc;
        CK(ProSectionLocationGet(section, loc));
        for (int row = 0; row < 4; row++)
            log("SECTION_MATRIX_%d=%.9f,%.9f,%.9f,%.9f\n", row, loc[row][0], loc[row][1],
                loc[row][2], loc[row][3]);
        // BUG-097 L1: on an incomplete feature over an oblique support,
        // ProSectionLocationGet has been observed returning the identity while the
        // sketch is placed on a plane where the identity cannot be the true
        // location: a true identity would mean the section coordinate system is
        // the world axes with the section plane at world Z=0 through the origin.
        // Mapping world coordinates through that placeholder writes world XY into
        // the section. Detect the full 4x4 identity, but only fall back to the
        // placement frame basis when the identity is actually impossible for this
        // sketch; on a support where identity is a legitimate placement (world XY
        // through the origin, e.g. the named XY plane) the location matrix keeps
        // the mapping and the two projections coincide there anyway. This is not
        // the external patch pasted in: the plausibility guard and diagnostics are
        // derived from the current source and the frame semantics above.
        const bool loc_is_identity = [&]() {
            for (int row = 0; row < 4; row++)
                for (int col = 0; col < 4; col++)
                    if (fabs(loc[row][col] - (row == col ? 1.0 : 0.0)) > 1e-12)
                        return false;
            return true;
        }();
        const bool identity_plausible =
            fabs(frame.n[0]) < 1e-9 && fabs(frame.n[1]) < 1e-9 && fabs(frame.n[2] - 1) < 1e-9 &&
            fabs(frame.origin[0]) < 1e-9 && fabs(frame.origin[1]) < 1e-9 &&
            fabs(frame.origin[2]) < 1e-9;
        const bool use_frame_basis = loc_is_identity && !identity_plausible;
        log("SECTION_LOCATION_IDENTITY=%d using_%s identity_plausible=%d\n",
            loc_is_identity ? 1 : 0, use_frame_basis ? "frame_basis" : "location_matrix",
            identity_plausible ? 1 : 0);
        J section_location = {{"matrix_identity", loc_is_identity},
                              {"identity_plausible", identity_plausible},
                              {"uv_mapping", use_frame_basis ? "frame_basis" : "location_matrix"}};
        // The inverse mapping used by the arc/round-trip reports must mirror the
        // projection above: with the frame-basis fallback the location matrix is a
        // placeholder, so report against the placement frame itself instead of the
        // meaningless identity.
        ProMatrix effective_loc;
        if (use_frame_basis) {
            for (int col = 0; col < 3; col++) {
                effective_loc[0][col] = frame.u[col];
                effective_loc[1][col] = frame.v[col];
                effective_loc[2][col] = frame.n[col];
                effective_loc[3][col] = frame.origin[col];
            }
            effective_loc[0][3] = effective_loc[1][3] = effective_loc[2][3] = 0.0;
            effective_loc[3][3] = 1.0;
        } else
            memcpy(effective_loc, loc, sizeof(effective_loc));
        const bool mirrored =
            use_frame_basis ? false : dot(V{loc[2][0], loc[2][1], loc[2][2]}, frame.n) < 0;
        arc_endpoint_swapped.clear();
        arc_logical_swapped.clear();
        auto project = [&](const J &p, double *out) {
            V w = add(frame.origin, add(scale(frame.u, p.at(0).get<double>()),
                                        scale(frame.v, p.at(1).get<double>())));
            if (use_frame_basis) {
                // The location matrix is a placeholder, so project with the exact
                // frame the sketch was placed with: the section coordinates are the
                // user's own frame coordinates until the kernel reports otherwise.
                V d = add(w, scale(frame.origin, -1));
                out[0] = dot(d, frame.u);
                out[1] = dot(d, frame.v);
                return;
            }
            for (int i = 0; i < 2; i++)
                out[i] = (w[0] - loc[3][0]) * loc[i][0] + (w[1] - loc[3][1]) * loc[i][1] +
                         (w[2] - loc[3][2]) * loc[i][2];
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
        // FEAT-039/W01: a controlled weld regularises the request coordinates
        // before anything is written, so the move is bounded by construction.
        J spec = op.at("entities");
        J weld_report = apply_endpoint_weld(op, spec);
        bool has_text_entity = false;
        std::map<std::string, int> measurable_entities;
        for (auto e : spec) {
            std::string type = e.at("type"), name = e.at("name");
            bool construction = e.value("construction", false);
            int id = -1;
            if (type == "line" || type == "centerline") {
                add_line(name, e["start"], e["end"], type == "centerline", construction);
                measurable_entities[name] = entities[name];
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
                    segments =
                        count - 1 + ((type == "rectangle" || e.value("closed", false)) ? 1 : 0);
                for (int i = 0; i < segments; i++) {
                    std::string seg_name = name + "_" + std::to_string(i);
                    add_line(seg_name, points[i], points[(i + 1) % count], false, construction);
                    measurable_entities[seg_name] = entities[seg_name];
                }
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
                // Under the frame-basis fallback the location matrix is a
                // placeholder; the alignment check then follows the assumed
                // section axes (the placement frame) instead of the identity.
                double align = fabs(
                    dot(frame.u, V{effective_loc[0][0], effective_loc[0][1], effective_loc[0][2]}));
                if (align > 0.99999) {
                    ell.x_radius = e["x_radius"];
                    ell.y_radius = e["y_radius"];
                } else if (align < 0.00001) {
                    ell.x_radius = e["y_radius"];
                    ell.y_radius = e["x_radius"];
                } else
                    throw std::runtime_error("Ellipse axes must align with the section axes");
                CK(ProSectionEntityAdd(section, (Pro2dEntdef *)&ell, &id));
            } else if (type == "text") {
                std::string text_str = e.value("text", e.value("string", e.value("value", std::string())));
                if (text_str.empty())
                    throw std::runtime_error("Sketch text entity requires a non-empty 'text' string");
                double h_mm = e.contains("height_mm") && e["height_mm"].is_number()
                                  ? e["height_mm"].get<double>()
                                  : e.value("height", 5.0);
                if (!(h_mm > 0.0) || !std::isfinite(h_mm))
                    throw std::runtime_error("Sketch text entity requires positive height_mm");
                double ang_deg = e.contains("angle_deg") && e["angle_deg"].is_number()
                                     ? e["angle_deg"].get<double>()
                                     : e.value("angle", 0.0);
                double ox = 0.0, oy = 0.0;
                if (e.contains("origin") && e["origin"].is_array() && e["origin"].size() >= 2) {
                    ox = e["origin"][0].get<double>();
                    oy = e["origin"][1].get<double>();
                } else if (e.contains("position") && e["position"].is_array() &&
                           e["position"].size() >= 2) {
                    ox = e["position"][0].get<double>();
                    oy = e["position"][1].get<double>();
                }
                std::string font_str = e.value("font", e.value("font_name", std::string()));
                bool bold = e.value("bold", true);
                auto loops =
                    vectorize_truetype_text_loops(text_str, ox, oy, h_mm, ang_deg, font_str, bold);
                if (loops.empty())
                    throw std::runtime_error(
                        "Sketch text entity produced no closed TrueType glyph contours for '" +
                        text_str + "'");
                size_t loop_idx = 0;
                for (const auto &loop : loops) {
                    const size_t npts = loop.size();
                    for (size_t k = 0; k < npts; ++k) {
                        const auto &a = loop[k];
                        const auto &b = loop[(k + 1) % npts];
                        std::string seg_name =
                            name + "_L" + std::to_string(loop_idx) + "_" + std::to_string(k);
                        add_line(seg_name, J::array({a[0], a[1]}), J::array({b[0], b[1]}), false,
                                 construction);
                        measurable_entities[seg_name] = entities[seg_name];
                    }
                    ++loop_idx;
                }
                has_text_entity = true;
                continue;
            } else
                throw std::runtime_error("Unknown sketch entity type");
            if (type != "text") {
                CK(ProSectionEntityConstructionSet(section, id,
                                                   construction ? PRO_B_TRUE : PRO_B_FALSE));
                measurable_entities[name] = id;
            }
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
        std::map<std::string, ProSecdimType> dt = {
            {"length", PRO_TK_DIM_LINE},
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
        J coordinate_plan;
        J solving_op = op;
        if (has_text_entity) {
            last_sketch_solver_info = {
                {"requested", op.value("dimensioning", "auto")},
                {"used", "coordinates"},
                {"selection_reason", "truetype_text_rigid_solve"}};
        } else if (force_mode != nullptr) {
            last_sketch_solver_info = {
                {"requested", op.value("dimensioning", "auto")},
                {"used", force_mode},
                {"selection_reason", "autodim_failed_fallback_to_coordinates"}};
        } else {
            last_sketch_solver_info = profile_dimensioning_choice(op);
        }
        solving_op["dimensioning"] = last_sketch_solver_info["used"];
        fallback_eligible = (!has_text_entity && force_mode == nullptr &&
                             op.value("dimensioning", "auto") == "auto" &&
                             last_sketch_solver_info["used"] == "autodim" &&
                             op.value("dimensions", J::array()).empty() &&
                             op.value("constraints", J::array()).empty());
        if (fallback_eligible) {
            for (const auto &entity : op.at("entities")) {
                if (entity.value("type", "") == "spline") {
                    fallback_eligible = false;
                    break;
                }
            }
        }
        // FEAT-010/BUG-049: resolve the deviation policy before solving so a
        // malformed explicit tolerance fails before any mutation.
        const DeviationPolicy deviation_policy =
            resolve_geometry_tolerance(op, solving_op["dimensioning"].get<std::string>());
        const char *deviation_context = std::string(deviation_policy.source) == "request"
                                            ? "geometry_tolerance_mm"
                                            : "Coordinate dimensioning";
        J deviation_targets;
        last_sketch_reference_info = {
            {"anchor_count", (int)coordinate_anchors.size()},
            {"reference_incomplete", coordinate_anchors.size() < 2},
            {"helper_orientation_created", !frame.orientation_exact},
            {"helper_anchor_created", helper_anchor_surface_id >= 0},
            {"entity_count", (int)entities.size()},
            {"origin_pin_u", nullptr},
            {"origin_pin_v", nullptr},
            {"origin_pin_available", nullptr},
        };
        if (solving_op["dimensioning"] == "coordinates") {
            if (!op.value("dimensions", J::array()).empty() ||
                !op.value("constraints", J::array()).empty())
                throw std::runtime_error("Coordinate dimensioning cannot be combined with supplied "
                                         "dimensions/constraints");
            // The section axes are whatever Creo picked for the support plane and its
            // orientation reference; the sketch u axis may meet them at any angle.
            // Coordinate dimensions are created and verified in native section
            // coordinates either way, so name the input u/v components after their
            // dominant section axis instead of rejecting unaligned frames. Under
            // the frame-basis fallback the assumed section x axis is frame.u, so
            // the effective matrix (not the placeholder identity) answers here.
            double u_to_section_x =
                dot(frame.u, V{effective_loc[0][0], effective_loc[0][1], effective_loc[0][2]});
            std::array<int, 2> axes = fabs(u_to_section_x) >= sqrt(0.5) ? std::array<int, 2>{0, 1}
                                                                        : std::array<int, 2>{1, 0};
            log("COORDINATE_AXES u_to_section_x=%.9f axes=%d,%d\n", u_to_section_x, axes[0],
                axes[1]);
            // BUG-242 / BUG-244: a closed multi-arc profile makes ProSectionSolve
            // infer coincidence/tangency constraints that fight the coordinate
            // dimensions, moving arc centres by up to 0.126 mm. Per Creo 10 SDK
            // ProSection.h and pt_section/TestSect.c, ProSectionSolveRigid fixes all
            // entity coordinates relative to the first section csys and goes straight
            // to ProSectionRegenerate without calling ProSectionAutodim (which can
            // hang or crash Creo 10 with -11 PRO_TK_COMM_ERROR on dense multi-arc
            // closed loops). Capture the target snapshot BEFORE solving so post-solve
            // geometry deviation measures against the authored input.
            pre_solved_with_autodim = false;
            bool has_arc = false;
            for (const auto &entity : op.at("entities"))
                if (entity.at("type").get_ref<const std::string &>() == "arc")
                    has_arc = true;
            bool rigid_solved = false;
            J pre_rigid_targets = nullptr;
            if (has_arc || has_text_entity) {
                pre_rigid_targets = section_target_snapshot(section, entities);
                ProWSecerror rigid_error = nullptr;
                if (ProSecerrorAlloc(&rigid_error) == PRO_TK_NO_ERROR) {
                    ProError rigid_code = ProSectionSolveRigid(section, &rigid_error);
                    log("SKETCH_RIGID_SOLVE=%d\n", (int)rigid_code);
                    rigid_solved = rigid_code == PRO_TK_NO_ERROR;
                    ProSecerrorFree(&rigid_error);
                }
            }
            if (rigid_solved) {
                pre_solved_with_autodim = true;
                deviation_targets = pre_rigid_targets;
                coordinate_plan = {
                    {"dimension_ids", dims}, {"targets", deviation_targets}, {"origin_id", csid}};
            } else {
                coordinate_plan =
                    coordinate_dimensions(section, csid, entities, axes, coordinate_anchors);
                dims = coordinate_plan["dimension_ids"];
                deviation_targets = coordinate_plan["targets"];
            }
        }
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
            CK(ProSecdimCreate(section, ids.data(), senses.data(), (int)ids.size(),
                               dt.at(d["type"]), place, &id));
            CK(ProSecdimValueSet(section, id, d["value"]));
            dims[d["name"].get<std::string>()] = id;
        }
        // Non-coordinates modes snapshot the pre-solve section so the solved
        // geometry can be measured against the same named entities afterwards.
        if (deviation_targets.is_null() && !measurable_entities.empty())
            deviation_targets = section_target_snapshot(section, measurable_entities);
        in_solve = true;
        J solver_info = solve_profile(section, solving_op);
        in_solve = false;
        solver_info["requested"] = op.value("dimensioning", "auto");
        if (!fallback_from.empty()) {
            solver_info["fallback_from"] = fallback_from;
            solver_info["autodim_error"] = autodim_error;
            solver_info["selection_reason"] = "autodim_failed_fallback_to_coordinates";
        }
        J deviation_regenerate =
            deviation_targets.is_null()
                ? skipped_geometry_deviation("text_entities_use_font_outlines")
                : geometry_deviation_stage(section, deviation_targets, deviation_policy);
        // FEAT-039/W01: the weld residual is read back while the solved section is
        // still the one the entities were written into.
        double weld_residual = -1.0;
        if (weld_report.value("applied_pairs", 0) > 0)
            weld_residual = endpoint_weld_residual(section, entities, weld_report);
        solver_info["section_location"] = section_location;
        if (!coordinate_plan.is_null())
            solver_info["coordinate_geometry"] =
                verify_coordinate_plan(section, coordinate_plan["targets"],
                                       coordinate_plan["origin_id"], deviation_policy);
        CK(ProElementSpecialvalueSet(sk, (ProAppData)section));
        redefine(&f, root);
        CK(ProFeatureElemtreeFree(&f, root));
        root = nullptr;
        ProSelectionFree(&plane_ref);
        plane_ref = nullptr;
        ProSelectionFree(&orient);
        orient = nullptr;
        ProSection saved = nullptr;
        ProError copy_code = ProFeatureSectionCopy(&f, 0, &saved);
        J native_section = {{"available", false}, {"query_code", copy_code}};
        J arc_geometry = J::array();
        J deviation_feature;
        if (!copy_code) {
            try {
                native_section = section_profile_summary(saved, "sketch");
                arc_geometry =
                    arc_geometry_report(saved, copy_code, op["entities"], entities, frame.origin,
                                        frame.u, frame.v, effective_loc, mirrored);
                if (!coordinate_plan.is_null())
                    solver_info["coordinate_geometry_after_creation"] =
                        verify_coordinate_plan(saved, coordinate_plan["targets"],
                                               coordinate_plan["origin_id"], deviation_policy);
                deviation_feature =
                    deviation_targets.is_null()
                        ? skipped_geometry_deviation("text_entities_use_font_outlines")
                        : geometry_deviation_stage(saved, deviation_targets, deviation_policy);
            } catch (...) {
                ProSectionFree(&saved);
                throw;
            }
            CK(ProSectionFree(&saved));
        } else if (!coordinate_plan.is_null())
            check(copy_code, "CopySketchSection");
        else {
            log("SECTION_PROFILE_UNAVAILABLE phase=sketch copy_code=%d\n", copy_code);
            deviation_feature = unavailable_deviation_stage(
                "the solved feature section could not be copied (code " +
                std::to_string((int)copy_code) + ")");
        }
        if (arc_geometry.empty())
            arc_geometry =
                arc_geometry_report(nullptr, copy_code, op["entities"], entities, frame.origin,
                                    frame.u, frame.v, effective_loc, mirrored);
        solver_info["native_section"] = native_section;
        // FEAT-010/BUG-049: publish the two-stage fidelity report on the
        // operation result; an enforced policy rejects before the feature ships.
        J geometry_deviation = geometry_deviation_report(
            deviation_regenerate, deviation_feature, deviation_policy.tolerance,
            deviation_policy.enforce, deviation_policy.source);
        // BUG-108: publish the shift verdict next to geometry_deviation before the
        // policy is enforced, so the coordinates verdict is the one the shape gate
        // sees. A deformed sketch is still rejected; a provable rigid translation
        // inside the limit is accepted and says so.
        J sketch_shifted;
        if (!coordinate_plan.is_null()) {
            const J &verification = solver_info.contains("coordinate_geometry_after_creation")
                                        ? solver_info["coordinate_geometry_after_creation"]
                                        : solver_info["coordinate_geometry"];
            sketch_shifted = sketch_shift_block(verification, deviation_policy);
            geometry_deviation["shift_detected"] = sketch_shifted["detected"];
            geometry_deviation["accepted_by_request"] = sketch_shifted["accepted_by_request"];
            geometry_deviation["accepted_rigid"] = sketch_shifted["accepted_rigid"];
            if (sketch_shifted["rigid"].is_boolean()) {
                geometry_deviation["rigid"] = sketch_shifted["rigid"];
                geometry_deviation["translation_mm"] = sketch_shifted["translation_mm"];
                geometry_deviation["translation_magnitude_mm"] =
                    sketch_shifted["translation_magnitude_mm"];
                if (sketch_shifted["residual_mm"].is_number()) {
                    geometry_deviation["shape_deviation_mm"] = sketch_shifted["residual_mm"];
                    geometry_deviation["residual_mm"] = sketch_shifted["residual_mm"];
                }
            }
        } else {
            geometry_deviation["shift_detected"] = nullptr;
            geometry_deviation["accepted_by_request"] = nullptr;
            // Only a measured coordinates solve can prove a rigid translation.
            geometry_deviation["accepted_rigid"] = false;
        }
        if (!has_text_entity || !measurable_entities.empty())
            enforce_geometry_deviation(geometry_deviation, deviation_policy, deviation_context);
        solver_info["geometry_deviation"] = geometry_deviation;
        solver_info["sketch_shifted"] = sketch_shifted;
        J ids = J::object();
        for (auto item : entities)
            ids[item.first] = item.second;
        remember(
            op, f,
            {{"feature_id", (int)f.id},
             {"entity_ids", ids},
             {"dimension_ids", dims},
             {"solver", solver_info},
             {"geometry", spec},
             {"geometry_stale", false},
             {"last_dimensioning", op.value("dimensioning", "auto")},
             {"surface_id", frame.surface},
             {"normal", frame.n},
             {"origin", frame.origin},
             {"u_axis", frame.u},
             {"v_axis", frame.v},
             {"section_normal_sign",
              use_frame_basis ? 1
                              : (dot(V{loc[2][0], loc[2][1], loc[2][2]}, frame.n) > 0 ? 1 : -1)}});
        if (op.contains("profile"))
            aliases[op["label"].get<std::string>()]["airfoil"] = op["profile"];
        // FEAT-008/T09B: publish the section entity ids on the operation record so
        // the reported revolve_axis.id for an internal centerline is verifiable
        // from the client-visible result (same id space, no guessing).
        // BUG-120/T2-B: the curves this section actually owns, read one by one. T2 on
        // Creo 10 showed one straight line reporting two curve-type items (43/45) plus a
        // third non-curve entry (44), and nothing in the public inspect output says which
        // is which. These facts use the same calls the panel route uses, so a client can
        // see why a position has more than one candidate id instead of guessing.
        J curve_facts = J::array();
        {
            J owned = J::array();
            if (!ProFeatureGeomitemVisit(&f, PRO_CURVE, collect_geom_ids, nullptr, &owned))
                for (auto &entry : owned) {
                    const int owned_id = entry.value("id", 0);
                    ProCurve owned_curve;
                    if (ProCurveInit((ProSolid)board, owned_id, &owned_curve) != PRO_TK_NO_ERROR) {
                        curve_facts.push_back({{"id", owned_id}, {"readable", false}});
                        continue;
                    }
                    ProEnttype owned_kind = (ProEnttype)0;
                    const ProError kind_code = ProCurveTypeGet(owned_curve, &owned_kind);
                    double owned_length = 0.0;
                    const ProError length_code = ProCurveLengthEval(owned_curve, &owned_length);
                    curve_facts.push_back(
                        {{"id", owned_id},
                         {"readable", true},
                         {"type", kind_code == PRO_TK_NO_ERROR ? J((int)owned_kind) : J(nullptr)},
                         {"type_code", (int)kind_code},
                         {"composite", kind_code == PRO_TK_NO_ERROR
                                           ? J(owned_kind == PRO_ENT_CMP_CRV)
                                           : J(nullptr)},
                         {"length_mm",
                          length_code == PRO_TK_NO_ERROR ? J(owned_length) : J(nullptr)},
                         {"length_code", (int)length_code}});
                }
        }
        J sketch_result = {{"feature_id", (int)f.id},
                           {"curve_facts", curve_facts},
                           {"surface_id", frame.surface},
                           {"solver", sketch_solver_receipt(solver_info)},
                           {"section_references", last_sketch_reference_info},
                           {"origin", frame.origin},
                           {"normal", frame.n},
                           {"u_axis", frame.u},
                           {"v_axis", frame.v},
                           {"native_section", native_section},
                           {"arc_geometry", arc_geometry},
                           {"geometry_deviation", geometry_deviation},
                           {"section_location", section_location},
                           {"entity_ids", ids}};
        // BUG-187: warn when an implicit dictionary sketch plane (no explicit
        // v_axis and no flip=true) resolves to the opposite normal of one of the
        // canonical principal frames (XY=+Z, XZ=-Y, YZ=+X), preventing silent
        // v_axis/extrusion sign inversion.
        if (!op.at("plane").is_string() && !op.at("plane").contains("v_axis") &&
            !op.at("plane").value("flip", false)) {
            struct PrincipalFrameSpec {
                const char *name;
                V normal;
                V v_axis;
            };
            static const PrincipalFrameSpec kCanonicalFrames[] = {
                {"XY", {0, 0, 1}, {0, 1, 0}},
                {"XZ", {0, -1, 0}, {0, 0, 1}},
                {"YZ", {1, 0, 0}, {0, 0, 1}},
            };
            for (const auto &spec_frame : kCanonicalFrames) {
                if (dot(frame.n, spec_frame.normal) < -1.0 + 1e-6) {
                    sketch_result["frame_warning"] = {
                        {"code", "frame_mismatch"},
                        {"principal_frame", spec_frame.name},
                        {"canonical_normal", xyz(spec_frame.normal.data())},
                        {"canonical_v_axis", xyz(spec_frame.v_axis.data())},
                        {"actual_normal", frame.n},
                        {"actual_v_axis", frame.v},
                        {"message",
                         std::string("Dictionary sketch plane normal is opposite to frames.") +
                             spec_frame.name +
                             " canonical normal; pass explicit v_axis or flip=true if you intended "
                             "the canonical frame orientation."}};
                    break;
                }
            }
        }
        // FEAT-039/W01: the endpoint weld is reported with what the native side
        // actually did. The coordinates were regularised before the entities were
        // written, so the move is bounded by the request, and the residual is
        // measured on the solved section.
        if (solver_info.contains("weld_requested")) {
            weld_report["epsilon_mm"] = solver_info.value("epsilon_mm", J(nullptr));
            weld_report["epsilon_source"] = solver_info.value("epsilon_source", J(nullptr));
            weld_report["max_residual_mm"] = weld_residual >= 0.0 ? J(weld_residual) : J(nullptr);
            weld_report["applied"] = weld_report.value("applied_pairs", 0) > 0;
            weld_report["note"] =
                "the endpoints were regularised before the entities were written, so the move is "
                "bounded by max_endpoint_move_mm; the residual is measured on the solved section";
            sketch_result["endpoint_weld_native"] = weld_report;
        }
        if (!sketch_shifted.is_null())
            sketch_result["sketch_shifted"] = sketch_shifted;
        if (!approximations.empty())
            sketch_result["b_spline_approximations"] = std::move(approximations);
        return sketch_result;
    } catch (const std::exception &ex) {
        log("BUG220_TRACE catch_std id=%d message=%s\n", (int)f.id, ex.what());
        if (root) {
            if (root_extracted)
                ProFeatureElemtreeFree(&f, root);
            else
                ProElementFree(&root);
            root = nullptr;
        }
        // BUG-220: the normal path frees these before the deviation check runs;
        // freeing an already-freed selection hangs the Toolkit, so the catch
        // only releases handles that are still owned.
        if (plane_ref)
            ProSelectionFree(&plane_ref);
        if (orient)
            ProSelectionFree(&orient);
        if (f.id > 0) // BUG-220: roll back the feature this attempt created, committed or not
            delete_feature_quiet(f.id);
        log("BUG220_TRACE catch_std cleanup done id=%d\n", (int)f.id);
        if (in_solve && fallback_eligible)
            throw SketchAutodimSolveFailed(ex.what());
        throw;
    } catch (ProError code) {
        // BUG-207: check() throws the bare ProError, not a std::exception, so the
        // std::exception handler never saw the very failures the auto->coordinates
        // fallback exists for (AutodimensionSketch=-1 went straight to the
        // caller and the fallback log line was unreachable from Toolkit codes).
        if (root) {
            if (root_extracted)
                ProFeatureElemtreeFree(&f, root);
            else
                ProElementFree(&root);
            root = nullptr;
        }
        // BUG-220: the normal path frees these before the deviation check runs;
        // freeing an already-freed selection hangs the Toolkit, so the catch
        // only releases handles that are still owned.
        if (plane_ref)
            ProSelectionFree(&plane_ref);
        if (orient)
            ProSelectionFree(&orient);
        if (f.id > 0) // BUG-220: roll back the feature this attempt created, committed or not
            delete_feature_quiet(f.id);
        if (in_solve && fallback_eligible)
            throw SketchAutodimSolveFailed("Toolkit call " + last_toolkit_error + "=" +
                                           std::to_string((int)code) + " during sketch solve");
        throw;
    } catch (...) {
        if (root) {
            if (root_extracted)
                ProFeatureElemtreeFree(&f, root);
            else
                ProElementFree(&root);
            root = nullptr;
        }
        // BUG-220: the normal path frees these before the deviation check runs;
        // freeing an already-freed selection hangs the Toolkit, so the catch
        // only releases handles that are still owned.
        if (plane_ref)
            ProSelectionFree(&plane_ref);
        if (orient)
            ProSelectionFree(&orient);
        if (f.id > 0) // BUG-220: roll back the feature this attempt created, committed or not
            delete_feature_quiet(f.id);
        if (in_solve && fallback_eligible)
            throw SketchAutodimSolveFailed("non-Toolkit exception during sketch solve");
        throw;
    }
}

J sketch(J op) {
    J approximations = J::array();
    for (auto &entity : op.at("entities")) {
        if (entity.value("type", "") != "b_spline" || !entity.contains("approximation_segments") ||
            entity["approximation_segments"].is_null())
            continue;
        const int segments = entity.at("approximation_segments");
        const J name = entity.at("name");
        J points = bspline_polyline_points(entity, segments);
        entity = {{"type", "polyline"},
                  {"name", name},
                  {"points", std::move(points)},
                  {"construction", entity.value("construction", false)}};
        approximations.push_back({{"entity", name}, {"segments", segments}});
    }
    try {
        return sketch_attempt(op, approximations, nullptr, "", "");
    } catch (const SketchAutodimSolveFailed &autodim_err) {
        log("SKETCH_AUTO_FALLBACK_TO_COORDINATES reason=%s\n", autodim_err.what());
        try {
            return sketch_attempt(op, approximations, "coordinates", "autodim", autodim_err.what());
        } catch (const std::exception &coord_err) {
            throw std::runtime_error(std::string(autodim_err.what()) +
                                     "; coordinates fallback also failed: " + coord_err.what());
        }
    }
}
// ProFeatureWithoptionsCreate reports an invalid section only as a bare code;
// Toolkit validation stays authoritative. Report the native section counts
// when they are available and say plainly when they do not identify the cause
// instead of naming one (R3 §4.2: the old text implied an invalid profile).
std::string section_create_failure(const J &op, bool revolve, ProError error, const J &section) {
    return build_section_create_failure(op, revolve, error, section);
}
// BUG-083: a malformed revolve axis must fail with an actionable message before
// any keyed access; the Python precheck normally rejects these earlier.
