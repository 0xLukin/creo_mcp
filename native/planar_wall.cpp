#include "pch.h"
#include "generic_api.h"
#include "inspection_units.h"
#include "assembly_units.h"
#include "surface_measure.h"
#include "planar_wall.h"
// FEAT-058: native rectangular unattached planar wall and its in-place resize.
// See native/planar_wall.h for the measured basis and the tree rationale.

#include <set>

// R03: the walls this job created. The resize context is decided by execution
// order, not by a label: a wall created earlier in the same plan was never
// saved and reloaded, so its gauge belongs to ``current_plan``.
static std::set<std::string> planar_walls_created_this_job;

// The primary wall is a sheetmetal feature: CREO refuses it (or creates a
// feature that cannot regenerate) outside a sheetmetal part, so the subtype is
// checked before anything is written to the model.
static bool planar_wall_part_is_sheetmetal(ProError *code = nullptr) {
    ProMdlsubtype subtype = PROMDLSTYPE_PART_SOLID;
    ProError query = ProMdlSubtypeGet(board, &subtype);
    if (code)
        *code = query;
    return query == PRO_TK_NO_ERROR && subtype == PROMDLSTYPE_PART_SHEETMETAL;
}

static void planar_wall_require_empty_sheetmetal(const char *op) {
    ProError code = PRO_TK_NO_ERROR;
    if (!planar_wall_part_is_sheetmetal(&code))
        throw std::runtime_error(
            std::string(op) +
            " needs a sheetmetal part: the native unattached planar wall only regenerates in "
            "one (ProMdlSubtypeGet=" +
            std::to_string((int)code) + "); create the model from the sheetmetal template");
    J state = inspection();
    if (state["has_solid"].get<bool>())
        throw std::runtime_error(std::string(op) +
                                 " creates the first wall; this model already has geometry");
}

// ProFlatSrf.h Table 4 and the wall-feature help: PRO_E_STD_SMT_THICKNESS is
// refused once the part owns the sheetmetal thickness parameter. Drive the
// parameter first and let the element be written only when it does not exist.
static bool planar_wall_drive_thickness(double thickness) {
    ProModelitem owner;
    if (ProMdlToModelitem(board, &owner) != PRO_TK_NO_ERROR)
        return false;
    ProName name;
    wcscpy_s(name, L"SMT_THICKNESS");
    ProParameter parameter;
    if (ProParameterInit(&owner, name, &parameter) != PRO_TK_NO_ERROR)
        return false;
    ProParamvalue value = {};
    value.type = PRO_PARAM_DOUBLE;
    value.value.d_val = thickness;
    ProError code = ProParameterValueWithUnitsSet(&parameter, &value, nullptr);
    log("PLANAR_WALL_THICKNESS source=parameter code=%d mm=%.9f\n", (int)code, thickness);
    if (code != PRO_TK_NO_ERROR)
        throw std::runtime_error("Setting the sheetmetal thickness parameter failed with code " +
                                 std::to_string((int)code));
    return true;
}

// Signed extents of the wall's box along the sketch frame. The envelope is the
// only shape evidence that separates length from width on a rotated frame, so
// it is measured per axis and never sorted into a world bounding box.
J planar_wall_envelope(const J &bounds, const V &origin, const V &u, const V &v, const V &n) {
    V low = vec(bounds[0]), high = vec(bounds[1]);
    auto extent = [&](const V &axis) {
        double lo = 0, hi = 0;
        bool first = true;
        for (int corner = 0; corner < 8; corner++) {
            V point = {corner & 1 ? high[0] : low[0], corner & 2 ? high[1] : low[1],
                       corner & 4 ? high[2] : low[2]};
            V offset = {point[0] - origin[0], point[1] - origin[1], point[2] - origin[2]};
            double value = dot(offset, axis);
            if (first || value < lo)
                lo = value;
            if (first || value > hi)
                hi = value;
            first = false;
        }
        return J{{"min", lo}, {"max", hi}};
    };
    return J{{"u", extent(u)}, {"v", extent(v)}, {"n", extent(n)}};
}

// Union of the boxes of the bodies that carry material: the sheetmetal
// template may keep an empty body next to the new wall body.
J planar_wall_material_bounds(const J &state) {
    bool found = false;
    V low = {0, 0, 0}, high = {0, 0, 0};
    for (const auto &body : state["bodies"]) {
        if (!body.contains("bbox") || !body["bbox"].is_array())
            continue;
        V a = vec(body["bbox"][0]), b = vec(body["bbox"][1]);
        for (int axis = 0; axis < 3; axis++) {
            low[axis] = found ? std::min(low[axis], a[axis]) : a[axis];
            high[axis] = found ? std::max(high[axis], b[axis]) : b[axis];
        }
        found = true;
    }
    if (!found)
        throw std::runtime_error("The wall was created but no body carries geometry");
    return J::array({J::array({low[0], low[1], low[2]}), J::array({high[0], high[1], high[2]})});
}

// The wall's body is the only sheetmetal body that carries geometry; the stock
// template keeps an empty body next to it. Gauge and part link are read from
// that body - never taken from the request - so a wall that ignores the
// requested thickness cannot look verified. SDK generations that do not declare
// the body reads stay compilable through the generated capability macros; there
// the thickness is reported as unverified instead of being invented.
// PlanarWallBodies is declared in generic_api.h (shared with base_flange.cpp).

PlanarWallBodies planar_wall_bodies() {
    PlanarWallBodies evidence;
    ProSolidBody *bodies = nullptr;
    CK(ProSolidBodiesCollect((ProSolid)board, &bodies));
    int count = 0;
    CK(ProArraySizeGet((ProArray)bodies, &count));
    evidence.total = count;
    int material_index = -1;
    double material_size = 0;
    for (int i = 0; i < count; i++) {
        ProBoolean smt = PRO_B_FALSE;
        if (ProSolidBodyIsSheetmetal(&bodies[i], &smt) != PRO_TK_NO_ERROR || !smt)
            continue;
        evidence.sheetmetal++;
        ProOutline outline = {};
        if (ProSolidBodyOutlineGet(&bodies[i], outline) != PRO_TK_NO_ERROR)
            continue;
        double size = 0;
        for (int axis = 0; axis < 3; axis++)
            size += fabs(outline[1][axis] - outline[0][axis]);
        if (size <= PLANAR_WALL_ENVELOPE_TOLERANCE)
            continue;
        evidence.material++;
        if (size > material_size) {
            material_size = size;
            material_index = i;
            for (int row = 0; row < 2; row++)
                for (int axis = 0; axis < 3; axis++)
                    evidence.outline[row][axis] = outline[row][axis];
            evidence.outline_known = true;
        }
    }
    if (evidence.material != 1) {
        // The gauge belongs to the wall, so exactly one body may carry its
        // material. Reading the largest of several would publish a number that
        // cannot be attributed to this wall.
        evidence.gauge_reason = "thickness_material_body_not_unique";
    } else {
#if defined(CREO_MCP_HAS_ProSmtBodyThicknessValueGet) &&                                            \
    !defined(CREO_MCP_FORCE_NO_SHEETMETAL_THICKNESS_API)
        evidence.gauge_source = "api";
        double value = 0;
        evidence.thickness_code = ProSmtBodyThicknessValueGet(&bodies[material_index], &value);
        evidence.thickness_known =
            evidence.thickness_code == PRO_TK_NO_ERROR && std::isfinite(value);
        if (evidence.thickness_code != PRO_TK_NO_ERROR)
            evidence.gauge_reason = "thickness_api_query_failed";
        else if (!std::isfinite(value))
            evidence.gauge_reason = "thickness_value_not_finite";
        if (evidence.thickness_known)
            evidence.thickness = value;
#else
        evidence.thickness_code = -1; // -1: this SDK generation declares no body gauge read
        evidence.gauge_source = "missing_api";
        evidence.gauge_reason = "thickness_api_unavailable";
#endif
    }
    if (material_index >= 0) {
#ifdef CREO_MCP_HAS_ProSmtBodyIsLinkedToPart
        ProBoolean linked = PRO_B_FALSE;
        if (ProSmtBodyIsLinkedToPart(&bodies[material_index], &linked) == PRO_TK_NO_ERROR) {
            evidence.linked = linked == PRO_B_TRUE;
            evidence.linked_known = true;
        }
#endif
    }
    ProArrayFree((ProArray *)&bodies);
    return evidence;
}

static void planar_wall_log_bodies(const PlanarWallBodies &bodies, const char *phase) {
    log("PLANAR_WALL_BODIES phase=%s total=%d sheetmetal=%d material=%d thickness_mm=%.9f "
        "thickness_known=%d thickness_code=%d gauge_source=%s gauge_reason=%s linked=%d "
        "linked_known=%d\n",
        phase, bodies.total, bodies.sheetmetal, bodies.material, bodies.thickness,
        (int)bodies.thickness_known, bodies.thickness_code, bodies.gauge_source.c_str(),
        bodies.gauge_reason.empty() ? "-" : bodies.gauge_reason.c_str(), (int)bodies.linked,
        (int)bodies.linked_known);
}

// Why the gauge could not be read, for the refusal message. The reason is kept
// next to the raw Toolkit code instead of being replaced by it.
static std::string planar_wall_gauge_failure(const PlanarWallBodies &bodies) {
    if (!bodies.gauge_reason.empty())
        return bodies.gauge_reason;
    return "ProSmtBodyThicknessValueGet=" + std::to_string(bodies.thickness_code);
}

// FEAT-058/R03: one gauge receipt per operation. ``status`` separates a
// verified reading from a missing SDK declaration (unverified), a reading that
// disagrees (mismatch) and a gauge that could not be measured at all
// (unavailable); ``source`` says whether the API answered, was absent or was
// never asked; ``context`` ties the value to this plan or to the loaded file.
// Nothing here invents a value: an unreadable gauge publishes null.
static J planar_wall_thickness_validation(const PlanarWallBodies &bodies, double thickness,
                                          const char *context) {
    J block = {{"status", "unavailable"},
               {"source", bodies.gauge_source},
               {"value_mm", nullptr},
               {"reason", bodies.gauge_reason.empty() ? J(nullptr) : J(bodies.gauge_reason)},
               {"context", context}};
    double measured = bodies.thickness;
    bool known = bodies.thickness_known;
    if (!known && bodies.geometry_known) {
        measured = bodies.geometry_span;
        known = true;
    }
    if (known) {
        block["value_mm"] = measured;
        if (fabs(measured - thickness) <= 1e-6) {
            block["status"] = "verified";
            block["reason"] = nullptr;
        } else {
            block["status"] = "mismatch";
            block["reason"] = "thickness_measured_mismatch";
        }
    } else if (bodies.gauge_source == "missing_api") {
        block["status"] = "unverified";
    }
    return block;
}

// R03: a frame axis is axis-aligned only when exactly one component is a unit
// value. A rotated frame cannot use the box extent as a normal span.
static bool planar_wall_axis_aligned(const V &axis) {
    int unit = 0;
    for (double component : axis) {
        if (!std::isfinite(component))
            return false;
        if (fabs(fabs(component) - 1) <= 1e-6)
            unit++;
        else if (fabs(component) > 1e-6)
            return false;
    }
    return unit == 1;
}

// FEAT-058/R03: when this SDK generation declares no body gauge API, the wall's
// own material extent along the frame normal is the only independent gauge. It
// is accepted only for one material body, a pure rectangle (no downstream
// feature) and an axis-aligned frame; the driving size, signed envelope and
// volume stay cross-checks and never become the source. An API that exists but
// fails never reaches this fallback.
static void planar_wall_geometry_gauge(PlanarWallBodies &bodies, const V &normal, double thickness,
                                       const V &u, const V &v, int child_count) {
    if (bodies.thickness_known || bodies.gauge_source != "missing_api")
        return;
    if (bodies.material != 1 || !bodies.outline_known) {
        bodies.gauge_reason = "thickness_material_body_not_unique";
        return;
    }
    if (child_count != 0) {
        bodies.gauge_reason = "thickness_geometry_has_downstream_features";
        return;
    }
    if (!planar_wall_axis_aligned(u) || !planar_wall_axis_aligned(v) ||
        !planar_wall_axis_aligned(normal)) {
        bodies.gauge_reason = "thickness_geometry_frame_not_axis_aligned";
        return;
    }
    double span = 0;
    for (int axis = 0; axis < 3; axis++)
        span += fabs(normal[axis]) * fabs(bodies.outline[1][axis] - bodies.outline[0][axis]);
    if (!std::isfinite(span) || span <= PLANAR_WALL_ENVELOPE_TOLERANCE) {
        bodies.gauge_reason = "thickness_geometry_span_unavailable";
        return;
    }
    bodies.geometry_span = span;
    bodies.geometry_known = true;
    bodies.gauge_source = "geometry_normal_span";
    bodies.gauge_reason.clear();
    log("PLANAR_WALL_GEOMETRY_GAUGE span_mm=%.9f requested_mm=%.9f\n", span, thickness);
}

// A span-only envelope accepted a wall that grew on the opposite side of the
// sketch plane at the wrong origin offset. The rectangle starts at ``origin``
// (sketch-local [u0, v0] in mm) so the accepted interval is signed:
// u[u0,u0+L], v[v0,v0+W] and either n[0,t] or n[-t,0]. R10: a non-zero origin
// keeps the named-plane frame and only moves the rectangle, so the interval
// moves with it instead of being compared against 0..L.
static void planar_wall_require_envelope(const J &envelope, double length, double width,
                                         double thickness, bool negative, const char *phase,
                                         double u0, double v0) {
    struct Expected {
        const char *axis;
        double low;
        double high;
    } expected[3] = {{"u", u0, u0 + length},
                     {"v", v0, v0 + width},
                     {"n", negative ? -thickness : 0.0, negative ? 0.0 : thickness}};
    for (const auto &axis : expected) {
        const J &entry = envelope[axis.axis];
        double low = entry["min"].get<double>();
        double high = entry["max"].get<double>();
        double scale = std::max(std::max(fabs(axis.high - axis.low), 1.0), fabs(low) + fabs(high));
        double tolerance =
            std::max(PLANAR_WALL_ENVELOPE_TOLERANCE, scale * PLANAR_WALL_ENVELOPE_TOLERANCE);
        if (fabs(low - axis.low) > tolerance || fabs(high - axis.high) > tolerance)
            throw std::runtime_error(
                std::string("The ") + phase + " wall envelope on " + axis.axis + " is [" +
                std::to_string(low) + ", " + std::to_string(high) +
                "] mm instead of the requested [" + std::to_string(axis.low) + ", " +
                std::to_string(axis.high) +
                "] mm: the wall grew on the wrong side of the sketch plane or away from the "
                "sketch origin");
    }
    log("PLANAR_WALL_ENVELOPE phase=%s direction=%s u=[%.9f,%.9f] v=[%.9f,%.9f] "
        "n=[%.9f,%.9f]\n",
        phase, negative ? "negative" : "positive", envelope["u"]["min"].get<double>(),
        envelope["u"]["max"].get<double>(), envelope["v"]["min"].get<double>(),
        envelope["v"]["max"].get<double>(), envelope["n"]["min"].get<double>(),
        envelope["n"]["max"].get<double>());
}

// Count the point dimensions the driving sketch actually carries. A rectangle
// solved with fewer than four leaves the section free to move, which must never
// look like a verified wall (FEAT-058 square case).
static int planar_wall_dimension_count(const std::string &sketch_name) {
    const J *meta = alias_entry(sketch_name);
    if (!meta || !meta->contains("dimension_ids") || !(*meta)["dimension_ids"].is_object())
        return 0;
    int count = 0;
    for (auto it = (*meta)["dimension_ids"].begin(); it != (*meta)["dimension_ids"].end(); ++it) {
        const std::string &name = it.key();
        if (name.rfind("coord_origin_", 0) == 0)
            continue;
        if (name.size() > 2 && (name.compare(name.size() - 2, 2, "_x") == 0 ||
                                name.compare(name.size() - 2, 2, "_y") == 0))
            count++;
    }
    return count;
}

double planar_wall_measured_volume(const J &state) {
    if (!state["volume_mm3"].is_number())
        throw std::runtime_error(
            "The wall exists but the solid volume could not be measured (volume_query_code=" +
            (state["volume_query_code"].is_number()
                 ? std::to_string(state["volume_query_code"].get<int>())
                 : std::string("null")) +
            ")");
    return state["volume_mm3"].get<double>();
}

// The measured signed envelope is appended when it is available: a volume
// mismatch on a non-zero origin is otherwise only a number, and the axis that
// solved to the wrong side cannot be identified from it.
static void planar_wall_require_volume_expected(double measured, double expected, const char *phase,
                                                const J *envelope, const char *expression) {
    double tolerance = std::max(0.01, fabs(expected) * PLANAR_WALL_VOLUME_TOLERANCE);
    log("PLANAR_WALL_VOLUME phase=%s measured_mm3=%.9f expected_mm3=%.9f tolerance=%.9f\n", phase,
        measured, expected, tolerance);
    if (fabs(measured - expected) > tolerance) {
        std::string message = std::string("The ") + phase + " wall volume " +
                              std::to_string(measured) + " mm3 does not match " + expression +
                              " = " + std::to_string(expected) + " mm3";
        if (envelope) {
            message += " (measured u=[" + std::to_string((*envelope)["u"]["min"].get<double>()) +
                       ", " + std::to_string((*envelope)["u"]["max"].get<double>()) + "] v=[" +
                       std::to_string((*envelope)["v"]["min"].get<double>()) + ", " +
                       std::to_string((*envelope)["v"]["max"].get<double>()) + "] n=[" +
                       std::to_string((*envelope)["n"]["min"].get<double>()) + ", " +
                       std::to_string((*envelope)["n"]["max"].get<double>()) + "] mm)";
        }
        throw std::runtime_error(message);
    }
}

static void planar_wall_require_volume(double measured, double length, double width,
                                       double thickness, const char *phase,
                                       const J *envelope = nullptr) {
    planar_wall_require_volume_expected(measured, length * width * thickness, phase, envelope,
                                        "length*width*thickness");
}

// R10/H01: a coordinate dimension reports the distance to a section axis, so
// its value cannot say which side the point sits on. These two dumps record the
// references of every driven dimension and the solved rectangle corners, so a
// wrong branch can be read from native.log instead of inferred from a volume.
static void planar_wall_log_dimension_reference(ProSection section, int id, const std::string &name,
                                                const char *phase) {
    int *entities = nullptr, count = 0;
    ProSectionPointType *points = nullptr;
    if (ProSecdimReferencesGet(section, id, &entities, &points, &count) != PRO_TK_NO_ERROR)
        return;
    std::string refs;
    for (int i = 0; i < count; i++)
        refs += (i ? "," : "") + std::to_string(entities[i]) + ":" + std::to_string((int)points[i]);
    ProSecdimType type = PRO_TK_DIM_NONE;
    ProSecdimTypeGet(section, id, &type);
    Pro2dPnt place = {0, 0};
    ProSecdimLocationGet(section, id, place);
    log("PLANAR_WALL_RESIZE_DIMREF phase=%s name=%s id=%d type=%d refs=%s place=%.9f,%.9f\n", phase,
        name.c_str(), id, (int)type, refs.c_str(), place[0], place[1]);
    ProArrayFree((ProArray *)&entities);
    ProArrayFree((ProArray *)&points);
}

// A coordinate dimension's value is a distance along the direction the
// dimension was created with, and that direction is fixed in the dimension. It
// cannot be read from the value alone, but it follows from the pair (current
// value, current point coordinate): value = side * coordinate, so side is the
// sign of their product. Without this the resize assumed the direction from the
// recorded size, which is only right before the first crossing (H01: a second
// resize assumed the reversed side and solved v [-116,-64] for 150x180).
static bool planar_wall_dimension_side(ProSection section, int id, int axis, double value,
                                       double &side) {
    int *entities = nullptr, count = 0;
    ProSectionPointType *points = nullptr;
    if (ProSecdimReferencesGet(section, id, &entities, &points, &count) != PRO_TK_NO_ERROR)
        return false;
    bool found = false;
    double coordinate = 0;
    for (int i = 0; i < count; i++) {
        Pro2dEntdef *def = nullptr;
        if (ProSectionEntityGet(section, entities[i], &def) != PRO_TK_NO_ERROR || !def)
            continue;
        if (def->type != PRO_2D_LINE && def->type != PRO_2D_CENTER_LINE)
            continue;
        auto line = (Pro2dLinedef *)def;
        const double *point = points[i] == PRO_ENT_END     ? line->end2
                              : points[i] == PRO_ENT_START ? line->end1
                                                           : nullptr;
        if (!point)
            continue;
        coordinate = point[axis];
        found = true;
    }
    ProArrayFree((ProArray *)&entities);
    ProArrayFree((ProArray *)&points);
    if (!found)
        return false;
    side = value * coordinate > 0 ? 1.0 : value * coordinate < 0 ? -1.0 : 0.0;
    return true;
}

static void planar_wall_log_corners(ProSection section, const J &sketch_meta, const char *phase) {
    if (!sketch_meta.contains("entity_ids") || !sketch_meta["entity_ids"].is_object())
        return;
    for (int corner = 0; corner < 4; corner++) {
        const std::string name = "wall_" + std::to_string(corner);
        if (!sketch_meta["entity_ids"].contains(name))
            continue;
        Pro2dEntdef *def = nullptr;
        if (ProSectionEntityGet(section, sketch_meta["entity_ids"][name].get<int>(), &def) !=
                PRO_TK_NO_ERROR ||
            !def || def->type != PRO_2D_LINE)
            continue;
        auto line = (Pro2dLinedef *)def;
        log("PLANAR_WALL_RESIZE_CORNER phase=%s entity=%s start=%.9f,%.9f end=%.9f,%.9f\n", phase,
            name.c_str(), line->end1[0], line->end1[1], line->end2[0], line->end2[1]);
    }
}

// PRO_E_STD_DIRECTION grows along the *support surface* normal, which is not
// always the reported frame normal: the named-plane sketch keeps the requested
// axis as its view normal while the datum plane under it may point the other
// way, so XZ with direction=positive grew toward -n. The wall is documented to
// grow toward +n, so the tree direction is corrected by the support normal the
// sketch really sits on.
static V planar_wall_support_normal(const J &plane) {
    J reference = plane.is_string() ? J{{"kind", "datum_plane"},
                                        {"axis", plane == "XY"   ? "z"
                                                 : plane == "XZ" ? "y"
                                                                 : "x"},
                                        {"offset", 0}}
                                    : plane.at("reference");
    ProSelection support = resolve(reference);
    ProModelitem item;
    CK(ProSelectionModelitemGet(support, &item));
    ProSurface surface;
    CK(ProSurfaceInit((ProSolid)board, item.id, &surface));
    ProSelectionFree(&support);
    ProGeomitemdata *data = nullptr;
    CK(ProSurfaceDataGet(surface, &data));
    V normal = {0, 0, 0};
    if (data && data->data.p_surface_data && data->data.p_surface_data->type == PRO_SRF_PLANE) {
        auto &axis = data->data.p_surface_data->srf_shape.plane.e3;
        normal = {axis[0], axis[1], axis[2]};
    }
    if (data)
        ProGeomitemdataFree(&data);
    return normalized(normal);
}

void generic_sheetmetal_planar_wall(const J &op) {
    planar_wall_require_empty_sheetmetal("sheetmetal_planar_wall");
    std::string label = op["label"].get<std::string>();
    const bool profiled = op.contains("profile") && !op.at("profile").is_null();
    double length = 0.0, width = 0.0;
    double thickness = op["thickness"].get<double>();
    bool negative = op.value("direction", "positive") == "negative";
    // R10: the origin is a sketch-local [u0, v0] offset in mm. The named-plane
    // frame (and therefore u/v/n and the growth direction) is left untouched;
    // only the rectangle coordinates move, so the recorded frame stays the one
    // Creo reported and a resize keeps the same placement.
    J origin_pair = op.value("origin", J::array({0.0, 0.0}));
    if (!origin_pair.is_array() || origin_pair.size() != 2 || !origin_pair[0].is_number() ||
        !origin_pair[1].is_number() || !std::isfinite(origin_pair[0].get<double>()) ||
        !std::isfinite(origin_pair[1].get<double>()))
        throw std::runtime_error(
            "sheetmetal_planar_wall origin must be a finite [u0, v0] pair in mm");
    double u0 = origin_pair[0].get<double>(), v0 = origin_pair[1].get<double>();

    // MCP-P10-04: a closed polygon profile replaces the rectangle. Every point
    // is a sketch-frame [u, v] in mm and the origin still shifts the whole
    // profile, matching the rectangle contract. Area and u/v extents are
    // measured here and become the analytic volume/envelope expectation.
    J profile_points = J::array();
    double profile_area_mm2 = 0.0;
    double profile_umin = 0.0, profile_umax = 0.0, profile_vmin = 0.0, profile_vmax = 0.0;
    if (profiled) {
        const J &profile = op.at("profile");
        if (!profile.is_array() || profile.size() < 3)
            throw std::runtime_error(
                "sheetmetal_planar_wall profile must be an array of at least three [u, v] points");
        if (op.contains("length") || op.contains("width"))
            throw std::runtime_error(
                "sheetmetal_planar_wall accepts either profile or length/width, not both");
        std::vector<double> us, vs;
        for (size_t index = 0; index < profile.size(); ++index) {
            const J &point = profile[index];
            if (!point.is_array() || point.size() != 2 || !point[0].is_number() ||
                !point[1].is_number() || !std::isfinite(point[0].get<double>()) ||
                !std::isfinite(point[1].get<double>()))
                throw std::runtime_error("sheetmetal_planar_wall profile[" + std::to_string(index) +
                                         "] must be finite [u, v]");
            const double u = point[0].get<double>() + u0, v = point[1].get<double>() + v0;
            if (!us.empty() && std::fabs(u - us.back()) < 1e-12 && std::fabs(v - vs.back()) < 1e-12)
                throw std::runtime_error(
                    "sheetmetal_planar_wall profile contains two identical consecutive points");
            us.push_back(u);
            vs.push_back(v);
            if (us.size() == 1) {
                profile_umin = profile_umax = u;
                profile_vmin = profile_vmax = v;
            } else {
                profile_umin = std::min(profile_umin, u);
                profile_umax = std::max(profile_umax, u);
                profile_vmin = std::min(profile_vmin, v);
                profile_vmax = std::max(profile_vmax, v);
            }
            profile_points.push_back(J::array({u, v}));
        }
        if (std::fabs(us.front() - us.back()) < 1e-12 && std::fabs(vs.front() - vs.back()) < 1e-12)
            throw std::runtime_error(
                "sheetmetal_planar_wall profile must omit the duplicated final point; the wall "
                "closes the polygon");
        double twice_area = 0.0;
        for (size_t index = 0; index < us.size(); ++index) {
            const size_t next = (index + 1) % us.size();
            twice_area += us[index] * vs[next] - us[next] * vs[index];
        }
        profile_area_mm2 = std::fabs(twice_area) / 2.0;
        if (!(profile_area_mm2 > 1e-9))
            throw std::runtime_error(
                "sheetmetal_planar_wall profile encloses no area; supply a non-degenerate "
                "closed polygon");
        length = profile_umax - profile_umin;
        width = profile_vmax - profile_vmin;
    } else {
        length = op["length"].get<double>();
        width = op["width"].get<double>();
    }

    // 1) The driving sketch: one rectangle or one closed polygon covering the
    //    requested region, fully dimensioned by coordinates so a later resize
    //    can drive the rectangle dimensions.
    std::string sketch_name = label + "_sk";
    // The internal sketch is a real feature name: creating it while the name is
    // already taken would overwrite a managed alias behind the caller's back.
    if (alias_entry(label) || alias_entry(sketch_name))
        throw std::runtime_error(
            "The planar wall would create " + label + " and " + sketch_name +
            ", but that name already exists in this model; managed labels are never overwritten");
    J entities = J::array();
    if (profiled) {
        entities.push_back(
            {{"type", "polyline"}, {"name", "wall"}, {"points", profile_points}, {"closed", true}});
    } else {
        entities.push_back(J{{"type", "rectangle"},
                             {"name", "wall"},
                             {"min", J::array({u0, v0})},
                             {"max", J::array({u0 + length, v0 + width})}});
    }
    J sketch_op = {{"op", "sketch"},
                   {"label", sketch_name},
                   {"plane", op["plane"]},
                   {"entities", entities},
                   {"dimensioning", "coordinates"}};
    J sketch_details = sketch(sketch_op);
    ProFeature sketch_feature = feature(sketch_name);
    V origin = vec(sketch_details["origin"]), u = vec(sketch_details["u_axis"]),
      v = vec(sketch_details["v_axis"]), n = vec(sketch_details["normal"]);

    // 2) The wall itself: the Fill tree with the sheetmetal branch.
    bool thickness_from_parameter = planar_wall_drive_thickness(thickness);
    ProSelection reference = selection(sketch_feature.id, PRO_FEATURE);
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_DATUM_SURF);
    integer(root, PRO_E_FEATURE_FORM, PRO_FLAT);
    text(root, PRO_E_STD_FEATURE_NAME, wide(label).c_str());
    ref(node(root, PRO_E_STD_SECTION), PRO_E_SEC_USE_SKETCH, reference);
    ProSelectionFree(&reference);
    integer(root, PRO_E_IS_UNATTACHED_WALL, PRO_B_TRUE);
    V support_normal = planar_wall_support_normal(op["plane"]);
    bool support_flipped = dot(support_normal, n) < 0;
    // +1 grows along +support_normal. Aligned support: that is +n. Flipped
    // support: the tree sign has to be inverted to still grow toward +n.
    int tree_direction = (support_flipped == negative) ? 1 : -1;
    log("PLANAR_WALL_DIRECTION requested=%s support_flipped=%d tree=%d support_n=%.6f,%.6f,%.6f "
        "frame_n=%.6f,%.6f,%.6f\n",
        negative ? "negative" : "positive", (int)support_flipped, tree_direction, support_normal[0],
        support_normal[1], support_normal[2], n[0], n[1], n[2]);
    integer(root, PRO_E_STD_DIRECTION, tree_direction);
    integer(root, PRO_E_STD_SMT_SWAP_DRV_SIDE, PRO_B_FALSE);
    integer(node(root, PRO_E_BODY), PRO_E_BODY_USE, PRO_BODY_USE_NEW);
    // PRO_E_SMT_NEW_BODY_LINKED is documented as PRO_B_TRUE with a new body while
    // ProExtrude.h types the element as an option; report the write code instead
    // of hiding a disagreement behind a blanket cast.
    ProError linked = ProElementIntegerSet(node(root, PRO_E_SMT_NEW_BODY_LINKED), PRO_B_TRUE);
    log("PLANAR_WALL_LINKED code=%d\n", (int)linked);
    if (!thickness_from_parameter)
        real(root, PRO_E_STD_SMT_THICKNESS, thickness);
    ProFeature wall = create(root);
    CK(ProElementFree(&root));
    CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));

    // 3) The wall is accepted only on measured evidence.
    J state = inspection();
    double measured = planar_wall_measured_volume(state);
    if (profiled)
        planar_wall_require_volume_expected(measured, profile_area_mm2 * thickness, "created",
                                            nullptr, "profile_area*thickness");
    else
        planar_wall_require_volume(measured, length, width, thickness, "created");
    J bounds = planar_wall_material_bounds(state);
    J envelope = planar_wall_envelope(bounds, origin, u, v, n);
    int dimensions = planar_wall_dimension_count(sketch_name);
    PlanarWallBodies bodies = planar_wall_bodies();
    planar_wall_log_bodies(bodies, "created");
    log("PLANAR_WALL_CREATED feature_id=%d sketch=%s dimensions=%d form=%s\n", wall.id,
        sketch_name.c_str(), dimensions, profiled ? "polygon" : "rectangle");
    if (dimensions < PLANAR_WALL_MIN_DIMENSIONS)
        throw std::runtime_error("The driving sketch carries only " + std::to_string(dimensions) +
                                 " point dimensions; the rectangle would stay under-constrained");
    if (!bodies.sheetmetal)
        throw std::runtime_error(
            "The wall regenerated but no body reports the sheetmetal state; the feature is not a "
            "sheetmetal wall in this part");
    if (!bodies.material)
        throw std::runtime_error(
            "The wall regenerated but no sheetmetal body carries geometry; the feature did not "
            "build a wall body");
    planar_wall_require_envelope(envelope, length, width, thickness, negative, "created",
                                 profiled ? profile_umin : u0, profiled ? profile_vmin : v0);
    log("PLANAR_WALL_ORIGIN u0=%.9f v0=%.9f\n", u0, v0);
    // R03: a wall just created by this job has no downstream feature, so the
    // geometry fallback can measure its own material extent.
    planar_wall_geometry_gauge(bodies, n, thickness, u, v, 0);
    // The gauge is read back from the wall's own body. A measured value that
    // disagrees fails the operation; an unreadable one is published as
    // unverified (older SDKs) instead of being replaced by the request.
    if (bodies.thickness_known && fabs(bodies.thickness - thickness) > 1e-6)
        throw std::runtime_error("The wall body carries " + std::to_string(bodies.thickness) +
                                 " mm instead of the requested " + std::to_string(thickness) +
                                 " mm; the sheetmetal gauge was not applied");
    if (bodies.geometry_known && fabs(bodies.geometry_span - thickness) > 1e-6)
        throw std::runtime_error("The wall body spans " + std::to_string(bodies.geometry_span) +
                                 " mm along the normal instead of the requested " +
                                 std::to_string(thickness) +
                                 " mm; the measured geometry does not carry the gauge");
#if defined(CREO_MCP_HAS_ProSmtBodyThicknessValueGet) &&                                            \
    !defined(CREO_MCP_FORCE_NO_SHEETMETAL_THICKNESS_API)
    if (!bodies.thickness_known)
        throw std::runtime_error("The wall body thickness could not be read (" +
                                 planar_wall_gauge_failure(bodies) +
                                 "); the gauge cannot be verified independently");
#endif

    J frame = {{"origin", xyz(origin.data())},
               {"u_axis", xyz(u.data())},
               {"v_axis", xyz(v.data())},
               {"normal", xyz(n.data())}};
    std::string direction = negative ? "negative" : "positive";
    remember(op, wall,
             {{"planar_wall",
               {{"sketch", sketch_name},
                {"length", length},
                {"width", width},
                {"thickness", thickness},
                {"direction", direction},
                {"origin", J::array({u0, v0})},
                {"profile", profiled},
                {"profile_area_mm2", profiled ? J(profile_area_mm2) : J(nullptr)},
                {"frame", frame}}}});
    planar_walls_created_this_job.insert(label);
    stage_operation_result(
        {{"op", "sheetmetal_planar_wall"},
         {"feature", label},
         {"feature_id", wall.id},
         {"sketch", sketch_name},
         {"form", profiled ? "polygon" : "rectangle"},
         {"length", length},
         {"width", width},
         {"thickness", thickness},
         {"direction", direction},
         {"origin", J::array({u0, v0})},
         {"profile_points", profiled ? profile_points : J(nullptr)},
         {"profile_area_mm2", profiled ? J(profile_area_mm2) : J(nullptr)},
         {"square", !profiled && fabs(length - width) <= 1e-9},
         {"dimension_count", dimensions},
         {"volume_mm3", measured},
         {"frame", frame},
         {"envelope", envelope},
         {"bounds_mm", bounds},
         {"sheetmetal_body", bodies.sheetmetal > 0},
         {"sheetmetal_bodies", bodies.sheetmetal},
         {"material_bodies", bodies.material},
         {"thickness_source", thickness_from_parameter ? "parameter" : "element"},
         {"thickness_measured_mm", bodies.thickness_known ? J(bodies.thickness) : J(nullptr)},
         {"thickness_verified", bodies.thickness_known},
         {"thickness_body_code", bodies.thickness_code},
         {"thickness_geometry_span_mm",
          bodies.geometry_known ? J(bodies.geometry_span) : J(nullptr)},
         {"wall_created_this_job", true},
         {"thickness_validation",
          planar_wall_thickness_validation(bodies, thickness, "current_plan")},
         {"body_linked", bodies.linked_known ? J(bodies.linked) : J(nullptr)}});
}

// MCP-P10-03 direct fix (2026-12-05): add a planar wall's material to an
// existing sheetmetal body. ProFlatSrf.h Table 4 documents the selected-body
// branch (PRO_E_BODY_USE=PRO_BODY_USE_SELECTED + PRO_E_BODY_SELECT) next to the
// new-body branch used by the first wall; PRO_E_SMT_NEW_BODY_LINKED is mandatory
// only for NEW. The part already owns SMT_THICKNESS, so the wall inherits the
// gauge and this tree deliberately writes no thickness element: re-driving the
// parameter would re-gauge the whole part. The added volume is measured against
// the pre-create part volume instead of the whole-body volume.
void generic_sheetmetal_attached_wall(const J &op) {
    ProError subtype_code = PRO_TK_NO_ERROR;
    if (!planar_wall_part_is_sheetmetal(&subtype_code))
        throw std::runtime_error(
            "sheetmetal_attached_wall needs a sheetmetal part (ProMdlSubtypeGet=" +
            std::to_string((int)subtype_code) +
            "); the selected-body Fill tree only regenerates in a sheetmetal model");
    const std::string label = op["label"].get<std::string>();
    const std::string sketch_name = label + "_sk";
    if (alias_entry(label) || alias_entry(sketch_name))
        throw std::runtime_error(
            "sheetmetal_attached_wall would create " + label + " and " + sketch_name +
            ", but that name already exists in this model; managed labels are never overwritten");
    const bool profiled = op.contains("profile") && !op.at("profile").is_null();
    double length = 0.0, width = 0.0;
    const double thickness = op["thickness"].get<double>();
    if (!(std::isfinite(thickness) && thickness > 0.0))
        throw std::runtime_error("sheetmetal_attached_wall thickness must be finite positive mm");
    const bool negative = op.value("direction", "positive") == "negative";
    double u0 = 0.0, v0 = 0.0;
    if (op.contains("origin") && op["origin"].is_array() && op["origin"].size() == 2) {
        u0 = op["origin"][0].get<double>();
        v0 = op["origin"][1].get<double>();
    }
    J profile_points = J::array();
    double profile_area_mm2 = 0.0;
    double profile_umin = 0.0, profile_umax = 0.0, profile_vmin = 0.0, profile_vmax = 0.0;
    if (profiled) {
        const J &profile = op.at("profile");
        if (!profile.is_array() || profile.size() < 3)
            throw std::runtime_error("sheetmetal_attached_wall profile must be an array of at "
                                     "least three [u, v] points");
        if ((op.contains("length") && !op.at("length").is_null()) ||
            (op.contains("width") && !op.at("width").is_null()))
            throw std::runtime_error(
                "sheetmetal_attached_wall accepts either profile or length/width, not both");
        for (size_t index = 0; index < profile.size(); ++index) {
            const J &point = profile[index];
            if (!point.is_array() || point.size() != 2 || !point[0].is_number() ||
                !point[1].is_number())
                throw std::runtime_error("sheetmetal_attached_wall profile[" +
                                         std::to_string(index) + "] must be [u, v]");
            const double u = point[0].get<double>() + u0;
            const double v = point[1].get<double>() + v0;
            if (!std::isfinite(u) || !std::isfinite(v))
                throw std::runtime_error("sheetmetal_attached_wall profile[" +
                                         std::to_string(index) + "] must be finite");
            if (index > 0) {
                const double pu = profile_points[index - 1][0].get<double>();
                const double pv = profile_points[index - 1][1].get<double>();
                if (std::hypot(u - pu, v - pv) < 1e-8)
                    throw std::runtime_error("sheetmetal_attached_wall profile contains two "
                                             "identical consecutive points");
            }
            if (index == 0) {
                profile_umin = profile_umax = u;
                profile_vmin = profile_vmax = v;
            } else {
                profile_umin = std::min(profile_umin, u);
                profile_umax = std::max(profile_umax, u);
                profile_vmin = std::min(profile_vmin, v);
                profile_vmax = std::max(profile_vmax, v);
            }
            profile_points.push_back(J::array({u, v}));
        }
        if (std::hypot(profile_points[0][0].get<double>() -
                           profile_points[profile_points.size() - 1][0].get<double>(),
                       profile_points[0][1].get<double>() -
                           profile_points[profile_points.size() - 1][1].get<double>()) < 1e-8)
            throw std::runtime_error(
                "sheetmetal_attached_wall profile must omit the duplicated final point; the wall "
                "closes the polygon");
        double twice_area = 0.0;
        for (size_t index = 0; index < profile_points.size(); ++index) {
            const size_t next = (index + 1) % profile_points.size();
            twice_area +=
                profile_points[index][0].get<double>() * profile_points[next][1].get<double>() -
                profile_points[next][0].get<double>() * profile_points[index][1].get<double>();
        }
        profile_area_mm2 = std::fabs(twice_area) / 2.0;
        if (!(profile_area_mm2 > 1e-9))
            throw std::runtime_error(
                "sheetmetal_attached_wall profile encloses no area; supply a non-degenerate "
                "closed polygon");
        length = profile_umax - profile_umin;
        width = profile_vmax - profile_vmin;
    } else {
        length = op["length"].get<double>();
        width = op["width"].get<double>();
        if (!(std::isfinite(length) && length > 0.0) || !(std::isfinite(width) && width > 0.0))
            throw std::runtime_error(
                "sheetmetal_attached_wall length and width must be finite positive mm");
    }
    // Target body: an explicit body_id, otherwise the single sheetmetal body
    // that carries material. Selecting "the largest" or the default body would
    // publish a receipt for a body the caller did not name.
    ProSolidBody *bodies = nullptr;
    CK(ProSolidBodiesCollect((ProSolid)board, &bodies));
    int body_count = 0;
    CK(ProArraySizeGet((ProArray)bodies, &body_count));
    const int requested_body =
        op.contains("body_id") && !op["body_id"].is_null() ? op["body_id"].get<int>() : 0;
    int chosen_index = -1, chosen_id = 0, material_bodies = 0, sheetmetal_bodies = 0;
    for (int index = 0; index < body_count; index++) {
        ProBoolean sheetmetal = PRO_B_FALSE;
        if (ProSolidBodyIsSheetmetal(&bodies[index], &sheetmetal) != PRO_TK_NO_ERROR || !sheetmetal)
            continue;
        sheetmetal_bodies++;
        ProOutline outline = {};
        if (ProSolidBodyOutlineGet(&bodies[index], outline) != PRO_TK_NO_ERROR)
            continue;
        double size = 0.0;
        for (int axis = 0; axis < 3; axis++)
            size += std::fabs(outline[1][axis] - outline[0][axis]);
        if (size <= PLANAR_WALL_ENVELOPE_TOLERANCE)
            continue;
        material_bodies++;
        if (requested_body != 0 && bodies[index].id == requested_body) {
            chosen_index = index;
            chosen_id = bodies[index].id;
        } else if (requested_body == 0 && material_bodies == 1) {
            chosen_index = index;
            chosen_id = bodies[index].id;
        }
    }
    ProArrayFree((ProArray *)&bodies);
    if (requested_body != 0) {
        if (chosen_index < 0)
            throw std::runtime_error(
                "sheetmetal_attached_wall body_id " + std::to_string(requested_body) +
                " is not a sheetmetal body with material in this part; read bodies[] from "
                "creo_inspect_model and pass a current body id");
    } else if (material_bodies != 1) {
        throw std::runtime_error(
            "sheetmetal_attached_wall needs exactly one sheetmetal body with material when "
            "body_id is omitted, but this part reports " +
            std::to_string(material_bodies) +
            "; pass body_id from creo_inspect_model bodies[] to choose the target");
    }
    log("ATTACHED_WALL_BODY requested=%d chosen=%d sheetmetal_bodies=%d material_bodies=%d\n",
        requested_body, chosen_id, sheetmetal_bodies, material_bodies);
    double gauge = 0.0;
    if (!sheetmetal_body_thickness_mm(&gauge))
        throw std::runtime_error(
            "sheetmetal_attached_wall cannot read the part sheet gauge, so the requested " +
            std::to_string(thickness) +
            " mm cannot be checked; inspect the sheetmetal thickness first");
    if (std::fabs(gauge - thickness) > 1e-6)
        throw std::runtime_error(
            "sheetmetal_attached_wall uses the part sheet gauge " + std::to_string(gauge) +
            " mm, but the request carries " + std::to_string(thickness) +
            " mm. A second wall cannot re-gauge the part; pass the measured gauge or create a "
            "separate sheetmetal model");
    J before_state = inspection();
    const double before_volume = planar_wall_measured_volume(before_state);
    const PlanarWallBodies before_bodies = planar_wall_bodies();
    // Driving sketch: closed polygon profile (FEAT-125 MCP-12) or closed rectangle.
    J entities = J::array();
    if (profiled) {
        entities.push_back(J{
            {"type", "polyline"}, {"name", "wall"}, {"points", profile_points}, {"closed", true}});
    } else {
        entities.push_back(J{{"type", "rectangle"},
                             {"name", "wall"},
                             {"min", J::array({u0, v0})},
                             {"max", J::array({u0 + length, v0 + width})}});
    }
    J sketch_op = {{"op", "sketch"},
                   {"label", sketch_name},
                   {"plane", op["plane"]},
                   {"entities", entities},
                   {"dimensioning", "coordinates"}};
    J sketch_details = sketch(sketch_op);
    ProFeature sketch_feature = feature(sketch_name);
    V origin = vec(sketch_details["origin"]), u = vec(sketch_details["u_axis"]),
      v = vec(sketch_details["v_axis"]), n = vec(sketch_details["normal"]);
    ProSelection reference = selection(sketch_feature.id, PRO_FEATURE);
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_DATUM_SURF);
    integer(root, PRO_E_FEATURE_FORM, PRO_FLAT);
    text(root, PRO_E_STD_FEATURE_NAME, wide(label).c_str());
    ref(node(root, PRO_E_STD_SECTION), PRO_E_SEC_USE_SKETCH, reference);
    ProSelectionFree(&reference);
    integer(root, PRO_E_IS_UNATTACHED_WALL, PRO_B_TRUE);
    V support_normal = planar_wall_support_normal(op["plane"]);
    const bool support_flipped = dot(support_normal, n) < 0;
    const int tree_direction = (support_flipped == negative) ? 1 : -1;
    integer(root, PRO_E_STD_DIRECTION, tree_direction);
    integer(root, PRO_E_STD_SMT_SWAP_DRV_SIDE, PRO_B_FALSE);
    ProElement body_options = node(root, PRO_E_BODY);
    integer(body_options, PRO_E_BODY_USE, PRO_BODY_USE_SELECTED);
    ProSelection body_selection = selection(chosen_id, PRO_BODY);
    ref(body_options, PRO_E_BODY_SELECT, body_selection);
    ProSelectionFree(&body_selection);
    log("ATTACHED_WALL_TREE direction=%s support_flipped=%d tree=%d body_id=%d length=%.6f "
        "width=%.6f origin=%.6f,%.6f\n",
        negative ? "negative" : "positive", (int)support_flipped, tree_direction, chosen_id, length,
        width, u0, v0);
    ProFeature wall = create(root);
    CK(ProElementFree(&root));
    CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
    if (!feature_is_healthy_active(&wall))
        throw std::runtime_error(
            "sheetmetal_attached_wall created feature #" + std::to_string(wall.id) + " ('" + label +
            "') but regeneration did not leave it active; the selected-body Fill tree was "
            "refused by the kernel (the operation is rolled back)");
    J state = inspection();
    const double after_volume = planar_wall_measured_volume(state);
    const double added = after_volume - before_volume;
    const double expected = (profiled ? profile_area_mm2 : (length * width)) * thickness;
    const double tolerance = std::max(0.01, std::fabs(expected) * PLANAR_WALL_VOLUME_TOLERANCE);
    std::string status = "verified";
    if (!(added > 1e-6))
        throw std::runtime_error(
            "sheetmetal_attached_wall added no material: part volume stayed " +
            std::to_string(after_volume) + " mm3 (expected +" + std::to_string(expected) +
            " mm3). Check the plane, origin, direction and that the rectangle is not outside "
            "the existing body");
    if (added > expected + tolerance)
        throw std::runtime_error(
            "sheetmetal_attached_wall added " + std::to_string(added) +
            " mm3, more than length*width*thickness = " + std::to_string(expected) +
            " mm3; the created wall is larger than requested");
    if (std::fabs(added - expected) > tolerance)
        status = "partial_overlap";
    const PlanarWallBodies after_bodies = planar_wall_bodies();
    if (after_bodies.total != before_bodies.total)
        throw std::runtime_error(
            "sheetmetal_attached_wall created a new body (bodies " +
            std::to_string(before_bodies.total) + " -> " + std::to_string(after_bodies.total) +
            ") instead of adding material to the selected body; the selected-body element was "
            "not honoured");
    if (after_bodies.material != 1)
        throw std::runtime_error(
            "sheetmetal_attached_wall left " + std::to_string(after_bodies.material) +
            " sheetmetal bodies with material; the target body is no longer unique");
    J bounds = planar_wall_material_bounds(state);
    J envelope = planar_wall_envelope(bounds, origin, u, v, n);
    // Placement is only judged when the measured added volume is the nominal
    // patch: an overlapping (partial_overlap) wall cannot prove its far face
    // from the union envelope.
    if (status == "verified") {
        const double slack = 1e-3;
        const double want_u_low = profiled ? profile_umin : u0;
        const double want_u_high = profiled ? profile_umax : (u0 + length);
        const double want_v_low = profiled ? profile_vmin : v0;
        const double want_v_high = profiled ? profile_vmax : (v0 + width);
        const double n_low = negative ? -thickness : 0.0;
        const double n_high = negative ? 0.0 : thickness;
        const auto &eu = envelope["u"];
        const auto &ev = envelope["v"];
        const auto &en = envelope["n"];
        if (eu["min"].get<double>() > want_u_low + slack ||
            eu["max"].get<double>() < want_u_high - slack ||
            ev["min"].get<double>() > want_v_low + slack ||
            ev["max"].get<double>() < want_v_high - slack ||
            en["min"].get<double>() > n_low + slack || en["max"].get<double>() < n_high - slack)
            throw std::runtime_error(
                "sheetmetal_attached_wall volume matched but the material envelope does not "
                "contain the requested patch: u=[" +
                std::to_string(eu["min"].get<double>()) + ", " +
                std::to_string(eu["max"].get<double>()) + "] v=[" +
                std::to_string(ev["min"].get<double>()) + ", " +
                std::to_string(ev["max"].get<double>()) + "] n=[" +
                std::to_string(en["min"].get<double>()) + ", " +
                std::to_string(en["max"].get<double>()) + "] mm; check plane/origin/direction");
    }
    J frame = {{"origin", xyz(origin.data())},
               {"u_axis", xyz(u.data())},
               {"v_axis", xyz(v.data())},
               {"normal", xyz(n.data())}};
    const std::string direction = negative ? "negative" : "positive";
    J receipt = {{"op", "sheetmetal_attached_wall"},
                 {"form", profiled ? "polygon" : "rectangle"},
                 {"profile", profiled},
                 {"profile_area_mm2", profiled ? J(profile_area_mm2) : J(nullptr)},
                 {"feature", label},
                 {"feature_id", wall.id},
                 {"sketch", sketch_name},
                 {"body_id", chosen_id},
                 {"length", length},
                 {"width", width},
                 {"thickness", thickness},
                 {"direction", direction},
                 {"origin", J::array({u0, v0})},
                 {"frame", frame},
                 {"envelope", envelope},
                 {"volume_before_mm3", before_volume},
                 {"volume_after_mm3", after_volume},
                 {"volume_added_mm3", added},
                 {"expected_volume_mm3", expected},
                 {"volume_status", status},
                 {"sheetmetal_bodies", after_bodies.sheetmetal},
                 {"material_bodies", after_bodies.material},
                 {"body_count_before", before_bodies.total},
                 {"body_count_after", after_bodies.total}};
    remember(op, wall, {{"attached_wall", receipt}});
    stage_operation_result(receipt);
}

// Resize drives the existing sketch's coordinate dimensions: the wall keeps its
// feature id and its thickness, and unrelated constraints are never rebuilt.
void generic_resize_sheetmetal_planar_wall(const J &op) {
    std::string label = op["feature"].get<std::string>();
    const J *wall_meta = alias_entry(label);
    if (!wall_meta || !wall_meta->contains("planar_wall"))
        throw std::runtime_error(
            "resize_sheetmetal_planar_wall only resizes walls created by sheetmetal_planar_wall: " +
            label);
    J record = (*wall_meta)["planar_wall"];
    if (record.value("profile", false))
        throw std::runtime_error(
            "resize_sheetmetal_planar_wall only resizes the rectangular form: " + label +
            " was created from a closed polygon profile and has no length/width dimensions to "
            "drive; rebuild it if the outline must change");
    std::string sketch_name = record["sketch"].get<std::string>();
    double thickness = record["thickness"].get<double>();
    bool negative = record.value("direction", "positive") == "negative";
    J frame = record.value("frame", J::object());
    // Older records have no origin: the rectangle started at the sketch origin.
    J recorded_origin = record.value("origin", J::array({0.0, 0.0}));
    if (!recorded_origin.is_array() || recorded_origin.size() != 2 ||
        !recorded_origin[0].is_number() || !recorded_origin[1].is_number())
        throw std::runtime_error("The recorded planar wall " + label +
                                 " carries no usable [u0, v0] origin; the resize is refused");
    double u0 = recorded_origin[0].get<double>(), v0 = recorded_origin[1].get<double>();
    double length = op["length"].get<double>();
    double width = op["width"].get<double>();
    ProFeature wall = feature(label);
    // R03: only a wall loaded from the saved file is a saved read. A wall this
    // job created earlier in the same plan was never saved, so its gauge is the
    // current plan's, even though this resize re-measures it.
    const bool created_this_job = planar_walls_created_this_job.count(label) > 0;
    const char *loaded_context = created_this_job ? "current_plan" : "saved_loaded";

    // The part was loaded from the saved file at the start of this job, so a
    // wall created by an earlier job was read back from disk here.
    PlanarWallBodies loaded = planar_wall_bodies();
    planar_wall_log_bodies(loaded, "loaded");
    if (loaded.thickness_known && fabs(loaded.thickness - thickness) > 1e-6)
        throw std::runtime_error("The saved wall carries " + std::to_string(loaded.thickness) +
                                 " mm instead of the recorded " + std::to_string(thickness) +
                                 " mm; the sheetmetal gauge did not survive save/reload");
#if defined(CREO_MCP_HAS_ProSmtBodyThicknessValueGet) &&                                            \
    !defined(CREO_MCP_FORCE_NO_SHEETMETAL_THICKNESS_API)
    if (!loaded.thickness_known)
        throw std::runtime_error("The saved wall body thickness could not be read (" +
                                 planar_wall_gauge_failure(loaded) +
                                 "); the gauge cannot be verified before resizing");
#endif

    // A downstream feature would be silently rebuilt by an in-place reshape.
    int *children = nullptr, child_count = 0;
    CK(ProFeatureChildrenGet(&wall, &children, &child_count));
    J child_ids = J::array();
    for (int i = 0; i < child_count; i++)
        child_ids.push_back(children[i]);
    if (child_count)
        ProArrayFree((ProArray *)&children);
    log("PLANAR_WALL_RESIZE feature_id=%d children=%d\n", wall.id, child_count);
    if (child_count)
        throw std::runtime_error("Feature " + label + " has downstream dependencies " +
                                 child_ids.dump() +
                                 "; the in-place resize is refused so they are not rebuilt");
    // R03: with no body API, the loaded wall is measured from its own material
    // extent. The child count is zero here, so the rectangle has no hole or
    // downstream dependency.
    planar_wall_geometry_gauge(loaded, vec(frame["normal"]), thickness, vec(frame["u_axis"]),
                               vec(frame["v_axis"]), child_count);
    if (loaded.geometry_known && fabs(loaded.geometry_span - thickness) > 1e-6)
        throw std::runtime_error("The saved wall spans " + std::to_string(loaded.geometry_span) +
                                 " mm along the normal instead of the recorded " +
                                 std::to_string(thickness) + " mm");

    const J *sketch_meta = alias_entry(sketch_name);
    if (!sketch_meta || !sketch_meta->contains("dimension_ids"))
        throw std::runtime_error("The driving sketch " + sketch_name +
                                 " has no recorded dimensions to drive");
    J ids = (*sketch_meta)["dimension_ids"];
    ProFeature sketch_feature = feature(sketch_name);
    ProElement root = nullptr;
    CK(ProFeatureElemtreeExtract(&sketch_feature, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &root));
    J path = sketch_meta->value("section_path", J::array({PRO_E_STD_SECTION, PRO_E_SKETCHER}));
    ProElement section_element = get_path(root, path);
    ProSection section = nullptr;
    CK(ProElementSpecialvalueGet(section_element, nullptr, (ProAppData *)&section));

    // Read every dimension before writing any, so a partially readable section
    // leaves the model untouched. R10: a coordinate dimension is a distance from
    // a section axis, so its value alone cannot say which side of the section
    // origin a corner sits on (a wall centred on the frame reports the same
    // magnitude on both sides). The section location matrix maps the recorded
    // frame to section coordinates and the rectangle table maps each dimension
    // name back to its frame corner, so the resize keeps the recorded origin.
    const double recorded_length = record["length"].get<double>();
    const double recorded_width = record["width"].get<double>();
    V frame_origin = vec(frame["origin"]), frame_u = vec(frame["u_axis"]),
      frame_v = vec(frame["v_axis"]);
    ProMatrix loc;
    CK(ProSectionLocationGet(section, loc));
    log("PLANAR_WALL_RESIZE_LOCATION m=%.9f,%.9f,%.9f,%.9f;%.9f,%.9f,%.9f,%.9f;"
        "%.9f,%.9f,%.9f,%.9f;%.9f,%.9f,%.9f,%.9f\n",
        loc[0][0], loc[0][1], loc[0][2], loc[0][3], loc[1][0], loc[1][1], loc[1][2], loc[1][3],
        loc[2][0], loc[2][1], loc[2][2], loc[2][3], loc[3][0], loc[3][1], loc[3][2], loc[3][3]);
    bool loc_is_identity = true;
    for (int row = 0; row < 4; row++)
        for (int col = 0; col < 4; col++)
            if (fabs(loc[row][col] - (row == col ? 1.0 : 0.0)) > 1e-12)
                loc_is_identity = false;
    // The identity is a real placement only for world XY through the origin.
    const bool frame_is_world_xy = fabs(frame_origin[0]) < 1e-9 && fabs(frame_origin[1]) < 1e-9 &&
                                   fabs(frame_origin[2]) < 1e-9 && fabs(frame_u[0] - 1) < 1e-9 &&
                                   fabs(frame_u[1]) < 1e-9 && fabs(frame_u[2]) < 1e-9 &&
                                   fabs(frame_v[0]) < 1e-9 && fabs(frame_v[1] - 1) < 1e-9 &&
                                   fabs(frame_v[2]) < 1e-9;
    struct AxisMap {
        int axis = -1;
        double slope = 1;
        double offset = 0;
    } map_u, map_v;
    if (loc_is_identity && !frame_is_world_xy) {
        // The location matrix is the BUG-097 placeholder, so the section really
        // is placed with the recorded frame: section x/y are frame u/v.
        map_u = {0, 1, 0};
        map_v = {1, 1, 0};
    } else {
        for (int axis = 0; axis < 2; axis++) {
            V row = {loc[axis][0], loc[axis][1], loc[axis][2]};
            double du = dot(row, frame_u), dv = dot(row, frame_v);
            double offset = dot(V{frame_origin[0] - loc[3][0], frame_origin[1] - loc[3][1],
                                  frame_origin[2] - loc[3][2]},
                                row);
            if (fabs(fabs(du) - 1) <= 1e-6 && fabs(dv) <= 1e-6) {
                if (map_u.axis >= 0)
                    throw std::runtime_error("The driving sketch section repeats the recorded "
                                             "frame u axis; the resize is refused");
                map_u = {axis, du > 0 ? 1.0 : -1.0, offset};
            } else if (fabs(fabs(dv) - 1) <= 1e-6 && fabs(du) <= 1e-6) {
                if (map_v.axis >= 0)
                    throw std::runtime_error("The driving sketch section repeats the recorded "
                                             "frame v axis; the resize is refused");
                map_v = {axis, dv > 0 ? 1.0 : -1.0, offset};
            }
        }
    }
    if (map_u.axis < 0 || map_v.axis < 0 || map_u.axis == map_v.axis)
        throw std::runtime_error("The driving sketch section axes do not align with the recorded "
                                 "wall frame; the resize is refused");
    log("PLANAR_WALL_RESIZE axes u=%d,v=%d slope=%d,%d offset=%.9f,%.9f origin=%.9f,%.9f\n",
        map_u.axis, map_v.axis, (int)map_u.slope, (int)map_v.slope, map_u.offset, map_v.offset, u0,
        v0);
    planar_wall_log_corners(section, *sketch_meta, "before");

    // Rectangle traversal: min -> (max.x,min.y) -> max -> (min.x,max.y).
    static const double corner_u[4][2] = {{0, 1}, {1, 1}, {1, 0}, {0, 0}};
    static const double corner_v[4][2] = {{0, 0}, {0, 1}, {1, 1}, {1, 0}};
    struct Target {
        int id;
        double value;
    };
    std::vector<Target> writes;
    for (auto it = ids.begin(); it != ids.end(); ++it) {
        const std::string &name = it.key();
        if (name.rfind("coord_", 0) != 0 || name.size() <= 8)
            continue;
        int axis = -1;
        if (name.size() > 2 && name.compare(name.size() - 2, 2, "_x") == 0)
            axis = 0;
        else if (name.size() > 2 && name.compare(name.size() - 2, 2, "_y") == 0)
            axis = 1;
        else
            continue;
        std::string body = name.substr(6, name.size() - 8);
        bool end = body.size() > 4 && body.compare(body.size() - 4, 4, "_end") == 0;
        bool start = body.size() > 6 && body.compare(body.size() - 6, 6, "_start") == 0;
        std::string entity = body.substr(0, body.size() - (end ? 4 : 6));
        if ((!end && !start) || entity.rfind("wall_", 0) != 0 || entity.size() != 6 ||
            entity[5] < '0' || entity[5] > '3')
            throw std::runtime_error("The driving sketch dimension " + name +
                                     " is not part of the recorded rectangle; the wall stayed "
                                     "untouched");
        int corner = entity[5] - '0';
        bool at_end = end;
        double recorded_u = u0 + corner_u[corner][at_end ? 1 : 0] * recorded_length;
        double recorded_v = v0 + corner_v[corner][at_end ? 1 : 0] * recorded_width;
        double resized_u = u0 + corner_u[corner][at_end ? 1 : 0] * length;
        double resized_v = v0 + corner_v[corner][at_end ? 1 : 0] * width;
        // The dimension suffix names the frame axis, not the section axis: the
        // coordinate dimensioning names u as _x and v as _y after the section
        // axis that carries them (COORDINATE_AXES).
        bool on_u = axis == 0;
        double slope = on_u ? map_u.slope : map_v.slope;
        double offset = on_u ? map_u.offset : map_v.offset;
        double current = 0;
        CK(ProSecdimValueGet(section, it.value().get<int>(), &current));
        double recorded_coordinate = slope * (on_u ? recorded_u : recorded_v) + offset;
        double resized_coordinate = slope * (on_u ? resized_u : resized_v) + offset;
        double expected = fabs(recorded_coordinate);
        double tolerance = std::max(1e-6, fabs(expected) * 1e-6);
        // A negative dimension value is the documented way to put the
        // referenced point on the other side of the section axis, so a corner
        // that must cross the origin is written negative. The sign follows the
        // dimension's fixed direction, which is measured from the current value
        // and point (see planar_wall_dimension_side); writing fabs() kept every
        // corner on its creation side (H01: 185x232 -> 100x60 at origin
        // [-92.5,-116] solved v [-116,56] and was refused).
        double side = 0;
        if (!planar_wall_dimension_side(section, it.value().get<int>(),
                                        on_u ? map_u.axis : map_v.axis, current, side) ||
            side == 0)
            side = recorded_coordinate < 0 ? -1.0 : 1.0;
        const double written = side * resized_coordinate;
        if (fabs(fabs(current) - expected) > tolerance)
            throw std::runtime_error("The driving sketch dimension " + name + " is " +
                                     std::to_string(current) + " mm instead of the recorded " +
                                     std::to_string(expected) + " mm; the wall stayed untouched");
        log("PLANAR_WALL_RESIZE_DIMENSION name=%s id=%d recorded_signed_mm=%.9f "
            "target_signed_mm=%.9f current_mm=%.9f target_magnitude_mm=%.9f side=%.0f "
            "written_mm=%.9f\n",
            name.c_str(), it.value().get<int>(), recorded_coordinate, resized_coordinate, current,
            fabs(resized_coordinate), side, written);
        planar_wall_log_dimension_reference(section, it.value().get<int>(), name, "before");
        writes.push_back({it.value().get<int>(), written});
    }
    if (writes.empty())
        throw std::runtime_error("The driving sketch carries no readable coordinate dimensions; "
                                 "the wall stayed untouched");
    for (const auto &target : writes)
        CK(ProSecdimValueSet(section, target.id, target.value));
    ProWSecerror error = nullptr;
    CK(ProSecerrorAlloc(&error));
    CK(ProSectionRegenerate(section, &error));
    ProSecerrorFree(&error);
    planar_wall_log_corners(section, *sketch_meta, "after_solve");
    CK(ProElementSpecialvalueSet(section_element, (ProAppData)section));
    redefine(&sketch_feature, root);
    CK(ProFeatureElemtreeFree(&sketch_feature, root));
    mark_sketch_geometry_stale();
    CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));

    // The wall must still be the same feature, at the same thickness, with the
    // new extent; all three come from the model, not from the request.
    ProFeature after_wall = feature(label);
    J state = inspection();
    double measured = planar_wall_measured_volume(state);
    J bounds = planar_wall_material_bounds(state);
    J envelope = planar_wall_envelope(bounds, vec(frame["origin"]), vec(frame["u_axis"]),
                                      vec(frame["v_axis"]), vec(frame["normal"]));
    log("PLANAR_WALL_RESIZE_ENVELOPE u=[%.9f,%.9f] v=[%.9f,%.9f] n=[%.9f,%.9f]\n",
        envelope["u"]["min"].get<double>(), envelope["u"]["max"].get<double>(),
        envelope["v"]["min"].get<double>(), envelope["v"]["max"].get<double>(),
        envelope["n"]["min"].get<double>(), envelope["n"]["max"].get<double>());
    planar_wall_require_volume(measured, length, width, thickness, "resized", &envelope);
    int dimensions = planar_wall_dimension_count(sketch_name);
    PlanarWallBodies bodies = planar_wall_bodies();
    planar_wall_log_bodies(bodies, "resized");
    log("PLANAR_WALL_RESIZED feature_before=%d feature_after=%d dimensions=%d volume_mm3=%.9f\n",
        wall.id, after_wall.id, dimensions, measured);
    if (after_wall.id != wall.id)
        throw std::runtime_error("The resize changed the wall feature identity (" +
                                 std::to_string(wall.id) + " -> " + std::to_string(after_wall.id) +
                                 ")");
    if (dimensions < PLANAR_WALL_MIN_DIMENSIONS)
        throw std::runtime_error("The resize left the sketch with only " +
                                 std::to_string(dimensions) + " point dimensions");
    if (!bodies.material)
        throw std::runtime_error("The resize left no sheetmetal body carrying geometry");
    planar_wall_require_envelope(envelope, length, width, thickness, negative, "resized", u0, v0);
    if (bodies.thickness_known && fabs(bodies.thickness - thickness) > 1e-6)
        throw std::runtime_error("The resized wall carries " + std::to_string(bodies.thickness) +
                                 " mm instead of the recorded " + std::to_string(thickness) +
                                 " mm; the in-place resize changed the gauge");
    // R03: the resized wall is a pure rectangle with no downstream feature, so
    // its own material extent can stand in for the missing body API.
    planar_wall_geometry_gauge(bodies, vec(frame["normal"]), thickness, vec(frame["u_axis"]),
                               vec(frame["v_axis"]), 0);
    if (bodies.geometry_known && fabs(bodies.geometry_span - thickness) > 1e-6)
        throw std::runtime_error("The resized wall spans " + std::to_string(bodies.geometry_span) +
                                 " mm along the normal instead of the recorded " +
                                 std::to_string(thickness) + " mm");

    aliases[label]["planar_wall"]["length"] = length;
    aliases[label]["planar_wall"]["width"] = width;
    stage_operation_result(
        {{"op", "resize_sheetmetal_planar_wall"},
         {"feature", label},
         {"feature_id", after_wall.id},
         {"feature_id_before", wall.id},
         {"sketch", sketch_name},
         {"length", length},
         {"width", width},
         {"thickness", thickness},
         {"direction", negative ? "negative" : "positive"},
         {"origin", J::array({u0, v0})},
         {"square", fabs(length - width) <= 1e-9},
         {"dimension_count", dimensions},
         {"volume_mm3", measured},
         {"frame", frame},
         {"envelope", envelope},
         {"bounds_mm", bounds},
         {"sheetmetal_body", bodies.sheetmetal > 0},
         {"sheetmetal_bodies", bodies.sheetmetal},
         {"material_bodies", bodies.material},
         {"thickness_source", record.value("thickness_source", "parameter")},
         {"thickness_measured_mm", bodies.thickness_known ? J(bodies.thickness) : J(nullptr)},
         {"thickness_verified", bodies.thickness_known},
         {"thickness_body_code", bodies.thickness_code},
         {"thickness_geometry_span_mm",
          bodies.geometry_known ? J(bodies.geometry_span) : J(nullptr)},
         {"thickness_loaded_mm", loaded.thickness_known ? J(loaded.thickness) : J(nullptr)},
         {"thickness_loaded_geometry_span_mm",
          loaded.geometry_known ? J(loaded.geometry_span) : J(nullptr)},
         {"wall_created_this_job", created_this_job},
         {"thickness_validation",
          planar_wall_thickness_validation(bodies, thickness, "current_plan")},
         {"thickness_loaded_validation",
          planar_wall_thickness_validation(loaded, thickness, loaded_context)},
         {"body_linked", bodies.linked_known ? J(bodies.linked) : J(nullptr)}});
}
