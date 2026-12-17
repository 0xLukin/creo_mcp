// generic_solid.cpp - DEV-004 P3: one domain of the generic job.
// The split of generic.cpp; shared symbols live in generic_internal.h.
#include "pch.h"
#include "generic_api.h"
#include "generic_internal.h"

static void validate_revolve_axis(const J &op) {
    if (!op.contains("axis"))
        return; // internal reference: the sketch's construction centerline
    const J &axis = op["axis"];
    std::string problem;
    if (!axis.is_object() || axis.empty())
        problem = "it is not a non-empty object";
    else if (!axis.contains("kind") || !axis["kind"].is_string())
        problem = "the kind key is missing or not a string";
    else if (axis["kind"] == "axis") {
        if (!axis.contains("id") || !axis["id"].is_number_integer() ||
            axis["id"].get<long long>() < 0)
            problem = "kind 'axis' requires a nonnegative integer id";
    } else if (axis["kind"] == "datum_axis_feature") {
        if (!axis.contains("label") || !axis["label"].is_string() ||
            axis["label"].get<std::string>().empty())
            problem = "kind 'datum_axis_feature' requires a nonempty label";
    } else if (axis["kind"] == "sketch_points") {
        auto valid_pt = [](const J &v) {
            return v.is_array() && v.size() == 2 && v[0].is_number() && v[1].is_number() &&
                   std::isfinite(v[0].get<double>()) && std::isfinite(v[1].get<double>());
        };
        if (!axis.contains("start_mm") || !axis.contains("end_mm") || !valid_pt(axis["start_mm"]) ||
            !valid_pt(axis["end_mm"]))
            problem = "kind 'sketch_points' requires finite 2D start_mm and end_mm points";
        else {
            double dx = axis["end_mm"][0].get<double>() - axis["start_mm"][0].get<double>();
            double dy = axis["end_mm"][1].get<double>() - axis["start_mm"][1].get<double>();
            if (hypot(dx, dy) < 1e-6)
                problem = "kind 'sketch_points' start_mm and end_mm must be distinct (>= 1e-6 mm)";
        }
    } else
        problem = "kind '" + axis["kind"].get<std::string>() + "' is not a revolve axis";
    if (!problem.empty())
        throw std::runtime_error(
            "Invalid revolve axis: " + problem +
            ". Use {\"kind\":\"datum_axis_feature\",\"label\":\"axis_label\"} (create that datum "
            "axis feature first), {\"kind\":\"axis\",\"id\":N} from model inspection, "
            "{\"kind\":\"sketch_points\",\"start_mm\":[u1,v1],\"end_mm\":[u2,v2]}, or omit "
            "axis to revolve about the sketch centerline (one construction centerline required)");
}
// FEAT-008/T09B: classify the resolved axis by provenance. ProAxisSurfaceGet
// reports the surface that owns the axis: an owning surface means the axis
// resolves from surface geometry (a cylinder/hole axis), while a datum axis
// has no owning surface. Unknown probes stay unknown.
static std::string classify_axis_provenance(int axis_id, ProError &surface_code) {
    ProAxis handle = nullptr;
    ProError init_code = ProAxisInit((ProSolid)board, axis_id, &handle);
    if (init_code) {
        surface_code = init_code;
        return "unknown";
    }
    ProSurface owner_surface = nullptr;
    surface_code = ProAxisSurfaceGet(board, handle, &owner_surface);
    if (surface_code == PRO_TK_NO_ERROR)
        return "surface";
    if (surface_code == PRO_TK_E_NOT_FOUND)
        return "datum_axis";
    return "unknown";
}
// DEV-093 / 0.27.0 feedback (T4): report how the explicit revolve axis sits
// with respect to the sketch plane it is paired with. Creo revolves about any
// line in space, so a non-coplanar axis is not an error by itself - the numbers
// exist because a regeneration refusal is otherwise a bare kernel sentence and
// the caller cannot tell an axis/plane mismatch from a bad profile. These
// thresholds only classify the report; they never admit or refuse a feature.
static constexpr double REVOLVE_AXIS_PLANE_DISTANCE_MM = 1e-6;
static constexpr double REVOLVE_AXIS_PLANE_ANGLE_DEG = 1e-3;

static J revolve_axis_plane_relation(const J &op, int axis_id, ProError axis_code) {
    J relation = {{"available", false},
                  {"source", "unavailable"},
                  {"reason", nullptr},
                  {"query_code", nullptr},
                  {"axis_origin_mm", nullptr},
                  {"axis_direction", nullptr},
                  {"plane_origin_mm", nullptr},
                  {"plane_normal", nullptr},
                  {"signed_distance_mm", nullptr},
                  {"origin_distance_mm", nullptr},
                  {"direction_angle_to_plane_deg", nullptr},
                  {"direction_angle_to_normal_deg", nullptr},
                  {"axis_lies_in_plane", nullptr},
                  {"thresholds",
                   {{"distance_mm", REVOLVE_AXIS_PLANE_DISTANCE_MM},
                    {"angle_deg", REVOLVE_AXIS_PLANE_ANGLE_DEG}}},
                  {"note",
                   "Measured axis geometry against the sketch alias frame. A non-coplanar axis "
                   "is not an error by itself and these numbers do not on their own show why "
                   "Creo refused the feature."}};
    if (axis_code || axis_id < 0) {
        relation["reason"] = "axis_unresolved";
        relation["query_code"] = axis_code;
        return relation;
    }
    ProGeomitem item = {};
    ProError item_code = ProModelitemInit(board, axis_id, PRO_AXIS, &item);
    if (item_code) {
        relation["reason"] = "axis_item_unavailable";
        relation["query_code"] = item_code;
        return relation;
    }
    AxisGeometry geometry = inspect_axis_geometry(&item);
    if (!geometry.known) {
        relation["reason"] = "axis_geometry_unreadable";
        relation["query_code"] = geometry.data_code;
        return relation;
    }
    const J *entry = op.contains("sketch") && op["sketch"].is_string()
                         ? alias_entry(op["sketch"].get<std::string>())
                         : nullptr;
    // A malformed alias degrades to "unavailable": this report is a diagnosis,
    // never a precondition of the feature.
    auto frame_vector = [](const J &value) {
        return value.is_array() && value.size() == 3 && value[0].is_number() &&
               value[1].is_number() && value[2].is_number();
    };
    if (!entry || !entry->contains("origin") || !entry->contains("normal") ||
        !frame_vector((*entry)["origin"]) || !frame_vector((*entry)["normal"])) {
        relation["reason"] = "sketch_alias_frame_unavailable";
        return relation;
    }
    const V plane_origin = vec((*entry)["origin"]);
    const V plane_normal = normalized(vec((*entry)["normal"]));
    const V axis_origin = {geometry.origin[0], geometry.origin[1], geometry.origin[2]};
    const V axis_direction = {geometry.direction[0], geometry.direction[1], geometry.direction[2]};
    const double signed_distance = dot(plane_normal, add(axis_origin, scale(plane_origin, -1.0)));
    const double along_normal = std::fabs(dot(axis_direction, plane_normal));
    const double half_pi = 3.14159265358979323846;
    const double angle_to_plane = std::asin(std::min(1.0, along_normal)) * 180.0 / half_pi;
    const double angle_to_normal = std::acos(std::min(1.0, along_normal)) * 180.0 / half_pi;
    relation.update(
        {{"available", true},
         {"source", "measured_axis_and_sketch_alias"},
         {"reason", nullptr},
         {"query_code", geometry.line_code ? J(*geometry.line_code) : J(geometry.data_code)},
         {"axis_origin_mm", J::array({axis_origin[0], axis_origin[1], axis_origin[2]})},
         {"axis_direction", J::array({axis_direction[0], axis_direction[1], axis_direction[2]})},
         {"plane_origin_mm", J::array({plane_origin[0], plane_origin[1], plane_origin[2]})},
         {"plane_normal", J::array({plane_normal[0], plane_normal[1], plane_normal[2]})},
         {"signed_distance_mm", signed_distance},
         {"origin_distance_mm", std::fabs(signed_distance)},
         {"direction_angle_to_plane_deg", angle_to_plane},
         {"direction_angle_to_normal_deg", angle_to_normal},
         {"axis_lies_in_plane", std::fabs(signed_distance) <= REVOLVE_AXIS_PLANE_DISTANCE_MM &&
                                    angle_to_plane <= REVOLVE_AXIS_PLANE_ANGLE_DEG}});
    return relation;
}

// The same numbers as one sentence, so a failed revolve does not require opening
// the operation record. Empty when the relation could not be measured.
std::string revolve_axis_plane_relation_text(const J &relation) {
    if (!relation.is_object() || !relation.value("available", false))
        return "";
    const J &ao = relation["axis_origin_mm"], &ad = relation["axis_direction"];
    const J &po = relation["plane_origin_mm"], &pn = relation["plane_normal"];
    char numbers[640];
    std::snprintf(
        numbers, sizeof(numbers),
        " Revolve axis (mm): origin (%.9g, %.9g, %.9g), direction (%.9g, %.9g, %.9g). Sketch "
        "plane (mm): origin (%.9g, %.9g, %.9g), normal (%.9g, %.9g, %.9g). The axis origin is "
        "%.9g mm from the plane, and the axis is %.9g deg out of the plane (%.9g deg from its "
        "normal). See revolve_axis_plane_relation in the operation result; these measured "
        "numbers do not on their own show why Creo refused the feature.",
        ao[0].get<double>(), ao[1].get<double>(), ao[2].get<double>(), ad[0].get<double>(),
        ad[1].get<double>(), ad[2].get<double>(), po[0].get<double>(), po[1].get<double>(),
        po[2].get<double>(), pn[0].get<double>(), pn[1].get<double>(), pn[2].get<double>(),
        relation["origin_distance_mm"].get<double>(),
        relation["direction_angle_to_plane_deg"].get<double>(),
        relation["direction_angle_to_normal_deg"].get<double>());
    return numbers;
}

// Preserve the original refusal text when a diagnosis has to be appended: a
// Toolkit code is thrown as an int, so a std::exception-only catch would lose it.
std::string native_exception_text(const std::exception_ptr &error) {
    try {
        std::rethrow_exception(error);
    } catch (const std::exception &typed) {
        return typed.what();
    } catch (ProError code) {
        return "native Toolkit error code " + std::to_string(code);
    } catch (...) {
        return "unrecognized native error";
    }
}

// FEAT-008/T09B: report the axis a revolve actually resolved to. Values come
// only from the executor's own queries (the created feature's axis geomitem,
// the explicit axis geomitem, ProAxisSurfaceGet provenance or the sketch
// section centerline); request parameters are never echoed as measured
// geometry and unknown stays null with raw query codes. Origin/direction are
// model coordinates for frame="model" and sketch section (u,v) coordinates
// for frame="sketch_local".
static J revolve_axis_report(const J &op, ProFeature &created, ProFeature &sketch_f,
                             int explicit_axis_id, ProError explicit_axis_code) {
    bool explicit_source = op.contains("axis") && !op.at("axis").is_null() &&
                           op.at("axis").value("kind", "") != "sketch_points";
    J report = {{"source", explicit_source ? "explicit" : "internal_centerline"},
                {"kind", "unknown"},
                {"id", nullptr},
                {"frame", nullptr},
                {"origin", nullptr},
                {"direction", nullptr},
                {"geometry_known", false},
                {"query_code", nullptr},
                {"resolution",
                 {{"feature_axis_query_code", nullptr},
                  {"axis_item_query_code", nullptr},
                  {"axis_surface_query_code", nullptr},
                  {"section_centerline_count", nullptr},
                  {"section_query_code", nullptr}}}};
    auto units = inspect_length_units(board);
    report["length_unit"] = length_unit_json(units, length_scale_to_mm(board, units));
    // The created revolve feature's own axis geomitem is the most direct
    // statement of the axis actually used.
    J axes = feature_axes(&created);
    report["resolution"]["feature_axis_query_code"] = axes["axes_query_code"];
    const J *feature_axis = nullptr;
    if (axes["datum_axes"].is_array() && axes["datum_axes"].size() == 1 &&
        axes["datum_axes"][0].is_object())
        feature_axis = &axes["datum_axes"][0];
    bool feature_known = feature_axis && feature_axis->contains("geometry_known") &&
                         (*feature_axis)["geometry_known"].is_boolean() &&
                         (*feature_axis)["geometry_known"].get<bool>();
    if (explicit_source) {
        report["resolution"]["axis_item_query_code"] = explicit_axis_code;
        if (explicit_axis_code || explicit_axis_id < 0)
            return report; // resolution failed: honest unknown, raw code kept
        report["id"] = explicit_axis_id;
        ProError surface_code = PRO_TK_NO_ERROR;
        report["kind"] = classify_axis_provenance(explicit_axis_id, surface_code);
        report["resolution"]["axis_surface_query_code"] = surface_code;
        ProGeomitem item = {};
        ProError item_code = ProModelitemInit(board, explicit_axis_id, PRO_AXIS, &item);
        AxisGeometry geometry;
        if (!item_code)
            geometry = inspect_axis_geometry(&item);
        else
            geometry.data_code = item_code;
        if (geometry.known) {
            report["origin"] = geometry.origin;
            report["direction"] = geometry.direction;
            report["frame"] = "model";
            report["geometry_known"] = true;
            report["query_code"] =
                geometry.line_code ? J(*geometry.line_code) : J(geometry.data_code);
        } else if (feature_known) {
            report["origin"] = (*feature_axis)["origin"];
            report["direction"] = (*feature_axis)["direction"];
            report["frame"] = "model";
            report["geometry_known"] = true;
            report["query_code"] = (*feature_axis)["data_query_code"];
        } else
            report["query_code"] = geometry.data_code;
        return report;
    }
    // Internal fallback: the axis decision came from the sketch's construction
    // centerline. Count only user-drawn centerlines so a silent pick stays
    // discoverable; when more than one true user centerline exists the chosen
    // one is not guessable, so id stays null and the caller must supply an
    // explicit axis (the count is reported either way).
    report["kind"] = "section_centerline";
    ProSection saved = nullptr;
    ProError copy_code = ProFeatureSectionCopy(&sketch_f, 0, &saved);
    if (copy_code) {
        report["resolution"]["section_query_code"] = copy_code;
    } else {
        // FEAT-008/T09B (10-31 live run): on the section copied from the
        // created sketch feature the system reference projections no longer
        // report themselves as projections (native log SECTION_CENTERLINE_PROBE
        // entity=3/4/9 is_projection=0 for a sketch with one drawn centerline),
        // so the probe below alone still counted 3. The sketch's own record is
        // authoritative for what the user drew: the ids it registered for
        // entities whose declared type is "centerline". When the record has no
        // centerline entry the projection probe stays the only classifier and
        // a failed probe keeps the entity counted (never silently dropped).
        std::set<int> user_centerlines;
        const J *sketch_meta =
            op.at("sketch").is_string() ? alias_entry(op.at("sketch").get<std::string>()) : nullptr;
        if (sketch_meta && sketch_meta->contains("entity_ids") &&
            sketch_meta->contains("geometry")) {
            const J &record_ids = sketch_meta->at("entity_ids");
            for (const J &e : sketch_meta->at("geometry"))
                if (e.is_object() && e.value("type", "") == "centerline" && e.contains("name") &&
                    record_ids.contains(e.at("name").get<std::string>()))
                    user_centerlines.insert(
                        record_ids.at(e.at("name").get<std::string>()).get<int>());
            if (sketch_meta->contains("revolve_centerline_id") &&
                sketch_meta->at("revolve_centerline_id").is_number_integer())
                user_centerlines.insert(sketch_meta->at("revolve_centerline_id").get<int>());
            log("SECTION_CENTERLINE_META drawn_user_lines=%zu\n", user_centerlines.size());
        }
        ProIntlist ids = nullptr;
        int count = 0;
        ProError ids_code = ProSectionEntityIdsGet(saved, &ids, &count);
        std::vector<int> centerlines;
        std::array<double, 2> start = {}, end = {};
        if (ids_code) {
            report["resolution"]["section_query_code"] = ids_code;
        } else {
            for (int index = 0; index < count; index++) {
                Pro2dEntdef *def = nullptr;
                if (ProSectionEntityGet(saved, ids[index], &def))
                    continue;
                if (def->type != PRO_2D_CENTER_LINE)
                    continue;
                // Sketch creation projects the orientation and anchor
                // references into the section (sketch()), and Creo stores
                // those system references as center-line entities too, so the
                // type alone does not identify a user centerline: the 10-29
                // live run counted 3 for one drawn line. An entity "created by
                // projection" (ProSectionEntityIsProjection, same filter as
                // the profile summary walk) is a system reference, never a
                // user line; a failed probe cannot classify, so the entity
                // stays counted instead of being silently dropped.
                ProBoolean is_projection = PRO_B_FALSE;
                ProError projection_code =
                    ProSectionEntityIsProjection(saved, ids[index], &is_projection);
                log("SECTION_CENTERLINE_PROBE entity=%d code=%d is_projection=%d\n", ids[index],
                    (int)projection_code, is_projection == PRO_B_TRUE ? 1 : 0);
                if (!user_centerlines.empty()) {
                    // The sketch record knows the drawn centerlines; every
                    // other section centerline is a system reference.
                    if (user_centerlines.find(ids[index]) == user_centerlines.end())
                        continue;
                } else if (!projection_code && is_projection == PRO_B_TRUE)
                    continue;
                if (centerlines.empty()) {
                    auto line = (Pro2dLinedef *)def;
                    start = {line->end1[0], line->end1[1]};
                    end = {line->end2[0], line->end2[1]};
                }
                centerlines.push_back(ids[index]);
            }
            report["resolution"]["section_centerline_count"] = (int)centerlines.size();
        }
        ProSectionFree(&saved);
        if (centerlines.size() == 1)
            report["id"] = centerlines[0];
        if (!feature_known && centerlines.size() == 1) {
            double dx = end[0] - start[0], dy = end[1] - start[1];
            double length = std::hypot(dx, dy);
            report["origin"] = J::array({start[0], start[1]});
            report["frame"] = "sketch_local";
            report["query_code"] = PRO_TK_NO_ERROR;
            if (std::isfinite(length) && length > 1e-12) {
                report["direction"] = J::array({dx / length, dy / length});
                report["geometry_known"] = true;
            }
        }
    }
    if (feature_known) {
        report["origin"] = (*feature_axis)["origin"];
        report["direction"] = (*feature_axis)["direction"];
        report["frame"] = "model";
        report["geometry_known"] = true;
        report["query_code"] = (*feature_axis)["data_query_code"];
    }
    return report;
}
J extrude_depth_report(ProFeature &f, const J &op);
// B2/F11: a zero-material cut publishes the geometry it actually used instead
// of asking the caller to guess it. The frame is read from the sketch alias
// (the same frame sketch() built), the depth from the created feature's own
// element tree, and the volumes from the regeneration comparison. Nothing is
// echoed from the request as a measurement; when the alias or the effective
// depth is unreadable the interval stays explicitly unavailable rather than
// being backfilled from op["depth"]. through_all has no finite interval.
static J cut_geometry_context(const J &op, bool revolve, int direction_sign, double before_volume,
                              double after_volume, double removed, double threshold,
                              const J &depth_report, ProFeature &sketch_feature,
                              const std::string &applied_direction) {
    J context = {{"status", "no_material_removed"},
                 {"operation", revolve ? "revolve" : "extrude"},
                 {"mode", "cut"},
                 {"sketch", op.at("sketch")},
                 {"direction", applied_direction},
                 {"direction_sign", direction_sign},
                 {"volume_mm3",
                  {{"before", before_volume},
                   {"after", after_volume},
                   {"removed", removed},
                   {"zero_material_threshold", threshold}}},
                 {"note", "The frame is read from the sketch alias and the effective depth from "
                          "the created feature's element tree; the interval is derived from "
                          "those readings, not measured as a swept volume."}};
    const J *entry =
        op["sketch"].is_string() ? alias_entry(op["sketch"].get<std::string>()) : nullptr;
    J frame = {{"available", false}, {"source", "unavailable"}, {"reason", nullptr}};
    V origin = {}, normal = {};
    // vec() reads three doubles without guarding its indices; a malformed alias
    // must degrade to an unavailable frame, never replace the cut failure with
    // an unrelated JSON exception.
    auto frame_vector = [](const J &value) {
        return value.is_array() && value.size() == 3 && value[0].is_number() &&
               value[1].is_number() && value[2].is_number();
    };
    if (entry && entry->is_object() && entry->contains("origin") && entry->contains("normal") &&
        frame_vector((*entry)["origin"]) && frame_vector((*entry)["normal"])) {
        origin = vec((*entry)["origin"]);
        normal = vec((*entry)["normal"]);
        frame = {{"available", true},
                 {"source", "sketch_alias"},
                 {"reason", nullptr},
                 {"origin_mm", (*entry)["origin"]},
                 {"normal", (*entry)["normal"]}};
        for (const char *key : {"u_axis", "v_axis", "surface_id", "section_normal_sign"})
            frame[key] = entry->contains(key) ? (*entry)[key] : J(nullptr);
    } else
        frame["reason"] = op["sketch"].is_string() ? "sketch_alias_unavailable"
                                                   : "sketch_reference_is_not_a_label";
    context["sketch_frame"] = frame;
    context["extrude_depth"] = revolve ? J(nullptr) : depth_report;
    context["revolve_angle_deg"] = revolve ? J(op.value("angle", 360.0)) : J(nullptr);
    J interval = {{"available", false},
                  {"source", "unavailable"},
                  {"reason", nullptr},
                  {"axis", nullptr},
                  {"origin_mm", nullptr},
                  {"start_offset_mm", nullptr},
                  {"end_offset_mm", nullptr},
                  {"start_point_mm", nullptr},
                  {"end_point_mm", nullptr},
                  {"effective_depth_type", nullptr},
                  {"effective_depth_mm", nullptr},
                  {"direction_sign", direction_sign}};
    const J effective_type = depth_report.value("effective_depth_type", J(nullptr));
    const J effective_depth = depth_report.value("effective_depth_mm", J(nullptr));
    if (effective_type.is_string())
        interval["effective_depth_type"] = effective_type;
    if (effective_depth.is_number())
        interval["effective_depth_mm"] = effective_depth;
    if (revolve)
        interval["reason"] = "revolve_cut_has_no_linear_depth";
    else if (!frame["available"].get<bool>())
        interval["reason"] = "sketch_frame_unavailable";
    else if (!effective_depth.is_number() || effective_depth.get<double>() <= 0.0)
        interval["reason"] =
            effective_type.is_string() && effective_type.get<std::string>() == "through_all"
                ? "through_all_has_no_finite_depth"
                : "effective_depth_unreadable";
    else {
        double depth = effective_depth.get<double>();
        bool symmetric =
            effective_type.is_string() && effective_type.get<std::string>() == "symmetric";
        double start = symmetric ? -depth / 2 : 0.0, end = symmetric ? depth / 2 : depth;
        V axis = scale(normal, (double)direction_sign);
        V start_point = add(origin, scale(axis, start));
        V end_point = add(origin, scale(axis, end));
        interval = {{"available", true},           {"source", "feature_tree_and_sketch_alias"},
                    {"reason", nullptr},           {"axis", axis},
                    {"origin_mm", origin},         {"start_offset_mm", start},
                    {"end_offset_mm", end},        {"start_point_mm", start_point},
                    {"end_point_mm", end_point},   {"effective_depth_type", effective_type},
                    {"effective_depth_mm", depth}, {"direction_sign", direction_sign}};
    }
    context["depth_interval_mm"] = interval;
    ProSection section = nullptr;
    const ProError copied = ProFeatureSectionCopy(&sketch_feature, 0, &section);
    if (copied == PRO_TK_NO_ERROR) {
        J summary;
        try {
            summary = section_profile_summary(section, "cut_no_material");
        } catch (...) {
            ProSectionFree(&section);
            throw;
        }
        CK(ProSectionFree(&section));
        for (const char *key : {"available", "query_code", "b_spline_entities", "closed_contours",
                                "open_ends", "solved_section_area_mm2"})
            if (summary.contains(key))
                context["native_section"][key] = summary[key];
        context["solved_section_area_mm2"] = summary.value("solved_section_area_mm2", J(nullptr));
    } else {
        context["native_section"] = {{"available", false}, {"query_code", copied}};
        context["solved_section_area_mm2"] = nullptr;
    }
    return context;
}
// The text stays a readable summary; the structured block is the receipt.
static std::string cut_no_material_failure(bool revolve, const J &context) {
    const bool regen_failed = context.value("feature_regeneration_failed", false);
    std::string message = std::string(revolve ? "Revolve" : "Extrude") +
                          (regen_failed ? " cut failed to regenerate and removed no material."
                                        : " cut removes no material.");
    const J &section = context["native_section"];
    if (regen_failed) {
        int st = context.value("created_feature_status", -1);
        message +=
            " Creo left the cut feature in non-active status (ProFeatStatus=" + std::to_string(st) +
            "); this indicates a kernel boolean/regeneration failure (such as a tangent "
            "end cap, coplanar boundary, or complex fillet intersection) rather than "
            "necessarily missing material. Adjust the sketch offset or cut depth slightly "
            "so the cut cleanly enters and exits the solid.";
    } else if (section.value("b_spline_entities", 0) > 0 && section.value("closed_contours", 0) > 0)
        message += " The solved section contains a closed contour and B-splines. Creo can report "
                   "zero removal for this combination. If an approximation is acceptable, create "
                   "the B-spline with approximation_segments or provide a sampled polyline.";
    else
        message += " Check the sketch position, direction and depth against existing geometry.";
    const J &frame = context["sketch_frame"];
    if (frame.value("available", false)) {
        const J &origin = frame["origin_mm"], &normal = frame["normal"];
        char numbers[256];
        std::snprintf(numbers, sizeof(numbers),
                      " Sketch origin (mm) = (%.6g, %.6g, %.6g); normal = (%.6g, %.6g, %.6g); "
                      "direction sign = %d.",
                      origin[0].get<double>(), origin[1].get<double>(), origin[2].get<double>(),
                      normal[0].get<double>(), normal[1].get<double>(), normal[2].get<double>(),
                      context["direction_sign"].get<int>());
        message += numbers;
    }
    const J &interval = context["depth_interval_mm"];
    if (interval.value("available", false)) {
        char numbers[192];
        std::snprintf(numbers, sizeof(numbers),
                      " Effective depth %.6g mm spans [%.6g, %.6g] mm along the reported axis.",
                      interval["effective_depth_mm"].get<double>(),
                      interval["start_offset_mm"].get<double>(),
                      interval["end_offset_mm"].get<double>());
        message += numbers;
    } else
        message += " Effective depth interval is unavailable (" +
                   interval["reason"].get<std::string>() + ").";
    message += " Confirm the reported interval still contains material: an earlier cut on the "
               "same band leaves nothing for a later cut to remove.";
    message += " See cut_geometry_context in the operation result for the structured receipt.";
    return message;
}
// mirror_draft_sweep.cpp defines get_path; the scope readback below needs it.
// get_path() is defined in mirror_draft_sweep.cpp; generic_api.h declares it.
// B4/F08: read the applied scope back from the created feature tree. The
// request is never echoed as the applied value: every unreadable step keeps
// applied_body_ids null and stores its own query code, and a receipt whose
// source cannot be read is not labelled "feature_tree".
static J scope_applied_report(const J &op, ProFeature f, const J &before) {
    J requested = op.at("scope").at("body_ids");
    J report = {{"requested_body_ids", requested},
                {"applied_body_ids", nullptr},
                {"source", "feature_tree"},
                {"query_code", nullptr},
                {"non_target_bodies_unchanged", nullptr}};
    ProElement tree = nullptr;
    ProError code = ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &tree);
    if (code == PRO_TK_NO_ERROR) {
        try {
            ProElement body = get_path(tree, J::array({PRO_E_BODY}));
            ProElement use_element = get_path(body, J::array({PRO_E_BODY_USE}));
            int use = PRO_BODY_USE_ALL;
            ProError use_code = ProElementIntegerGet(use_element, nullptr, &use);
            // A cut whose element no longer says "selected body" did not apply
            // the requested scope; success would claim geometry never scoped.
            if (use_code != PRO_TK_NO_ERROR)
                code = use_code;
            else if (use != PRO_BODY_USE_SELECTED)
                code = PRO_TK_BAD_INPUTS;
            else {
                ProElement select = get_path(body, J::array({PRO_E_BODY_SELECT}));
                ProReference *refs = nullptr;
                code = ProElementReferencesGet(select, nullptr, &refs);
                if (code == PRO_TK_NO_ERROR && refs) {
                    int rcount = 0;
                    code = ProArraySizeGet((ProArray)refs, &rcount);
                    J applied_ids = J::array();
                    for (int ri = 0; code == PRO_TK_NO_ERROR && ri < rcount; ri++) {
                        ProType type = PRO_TYPE_UNUSED;
                        int id = -1;
                        ProError type_code = ProReferenceTypeGet(refs[ri], &type);
                        ProError id_code = ProReferenceIdGet(refs[ri], &id);
                        code = type_code ? type_code : id_code;
                        if (code == PRO_TK_NO_ERROR && type != PRO_BODY)
                            code = PRO_TK_BAD_INPUTS;
                        if (code == PRO_TK_NO_ERROR)
                            applied_ids.push_back(id);
                    }
                    if (code == PRO_TK_NO_ERROR && !applied_ids.empty())
                        report["applied_body_ids"] = applied_ids;
                    else if (code == PRO_TK_NO_ERROR)
                        code = PRO_TK_BAD_INPUTS;
                    ProReferencearrayFree(refs);
                } else {
                    ProReference reference = nullptr;
                    code = ProElementReferenceGet(select, nullptr, &reference);
                    if (code == PRO_TK_NO_ERROR && reference) {
                        ProType type = PRO_TYPE_UNUSED;
                        int id = -1;
                        ProError type_code = ProReferenceTypeGet(reference, &type);
                        ProError id_code = ProReferenceIdGet(reference, &id);
                        code = type_code ? type_code : id_code;
                        // A same-numbered reference of another kind is not the body.
                        if (code == PRO_TK_NO_ERROR && type != PRO_BODY)
                            code = PRO_TK_BAD_INPUTS;
                        if (code == PRO_TK_NO_ERROR)
                            report["applied_body_ids"] = J::array({id});
                    } else if (code == PRO_TK_NO_ERROR)
                        code = PRO_TK_BAD_INPUTS;
                    if (reference)
                        ProReferenceFree(reference);
                }
            }
        } catch (ProError missing) {
            // get_path throws when the created feature has no such element;
            // that is an unreadable receipt, not a crash.
            code = missing;
        }
    }
    report["query_code"] = code;
    if (code != PRO_TK_NO_ERROR)
        report["source"] = "feature_tree_unreadable";
    if (tree)
        CK(ProFeatureElemtreeFree(&f, tree));
    if (report["applied_body_ids"].is_array())
        report["non_target_bodies_unchanged"] =
            non_target_bodies_unchanged(before, body_fingerprints(), requested);
    return report;
}
// ---------------------------------------------------------------------------
// FEAT-070: rebuild a stale/invalid body reference on an existing solidify /
// patch feature. In Creo a failed PRO_E_BODY_SELECT reference (status
// PRO_REF_INVALID) self-locks the feature GUI and refuses regeneration even
// when a valid solid body exists. The repair extracts the feature element
// tree, validates the current body reference, rewrites PRO_E_BODY_USE /
// PRO_E_BODY_SELECT to a resolvable target body, redefines and regenerates.
// Any failure throws so the job finalizer rolls back to its saved checkpoint;
// the model is never left dirty. Partial receipts are staged before throwing
// so the failed operation record carries old_body / phase / raw Toolkit code.
// ---------------------------------------------------------------------------
static std::string feat070_body_use_label(int use) {
    if (use == PRO_BODY_USE_NEW)
        return "new";
    if (use == PRO_BODY_USE_ALL)
        return "all";
    if (use == PRO_BODY_USE_SELECTED)
        return "selected";
    return "unknown";
}
static std::string feat070_lower(const std::string &s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s)
        out.push_back((c >= 'A' && c <= 'Z') ? char(c - 'A' + 'a') : c);
    return out;
}
// Best-effort body counts + volume for the before/after receipt. A failed
// model may refuse mass-property evaluation; null is reported rather than
// aborting the repair. Also returns the live inspection state (features[]) so
// the target feature can be resolved by its Creo name.
static J feat070_snapshot() {
    J state = nullptr;
    try {
        state = inspection(false);
    } catch (...) {
        state = nullptr;
    }
    J counts = nullptr;
    if (state.is_object() && state.contains("body_counts") && state["body_counts"].is_object())
        counts = {{"objects", state["body_counts"].value("objects", 0)},
                  {"active", state["body_counts"].value("active", 0)},
                  {"with_material", state["body_counts"].value("with_material", 0)}};
    bool vol_ok = true;
    double vol = 0.0;
    try {
        vol = volume();
    } catch (...) {
        vol_ok = false;
    }
    return {
        {"state", state}, {"body_counts", counts}, {"volume_mm3", vol_ok ? J(vol) : J(nullptr)}};
}
// Resolve the target feature by id (int / digit string), MCP-owned label, or
// live Creo feature name (adopted / real parts are not registered aliases).
static int feat070_resolve_feature(const J &target, const J &state, std::string &out_name) {
    out_name.clear();
    bool numeric = target.is_number_integer();
    if (!numeric && target.is_string()) {
        const std::string &s = target.get_ref<const std::string &>();
        numeric = !s.empty() && s.find_first_not_of("0123456789") == std::string::npos;
    }
    int id = -1;
    if (numeric) {
        id = feature_id(target);
    } else if (target.is_string()) {
        try {
            id = feature_id(target);
        } catch (const std::exception &) {
            id = -1;
        }
        if (id < 0 && state.is_object() && state.contains("features")) {
            const std::string want = target.get<std::string>();
            const std::string want_lo = feat070_lower(want);
            for (const auto &f : state["features"]) {
                if (!f.contains("id"))
                    continue;
                const std::string name = f.value("name", "");
                if (name == want || feat070_lower(name) == want_lo) {
                    id = f["id"].get<int>();
                    break;
                }
            }
        }
    }
    if (id < 0)
        throw std::runtime_error(
            "FEAT070_FEATURE_NOT_FOUND: target feature was not found by id or name; run "
            "creo_inspect_model and pass the feature id");
    if (state.is_object() && state.contains("features"))
        for (const auto &f : state["features"])
            if (f.contains("id") && f["id"].get<int>() == id) {
                out_name = f.value("name", "");
                break;
            }
    return id;
}
// Read the current PRO_E_BODY / PRO_E_BODY_USE / PRO_E_BODY_SELECT from an
// extracted tree and decide whether the body reference is valid. Mirrors
// scope_applied_report() and adds the ProReferenceStatus check that catches
// PRO_REF_INVALID (the exact self-locked state FEAT-070 targets).
static J feat070_read_body_reference(ProElement tree, int &query_code) {
    query_code = PRO_TK_NO_ERROR;
    J report = {{"use", nullptr},    {"use_name", nullptr},   {"ref_type_int", nullptr},
                {"ref_id", nullptr}, {"ref_status", nullptr}, {"valid", false}};
    ProElement body = nullptr;
    try {
        body = get_path(tree, {PRO_E_BODY});
    } catch (ProError missing) {
        query_code = missing;
        return report;
    }
    ProElement use_elem = nullptr;
    try {
        use_elem = get_path(body, {PRO_E_BODY_USE});
    } catch (ProError missing) {
        query_code = missing;
        return report;
    }
    int use = PRO_BODY_USE_SELECTED;
    ProError c = ProElementIntegerGet(use_elem, nullptr, &use);
    query_code = c;
    if (c != PRO_TK_NO_ERROR)
        return report;
    report["use"] = use;
    report["use_name"] = feat070_body_use_label(use);
    if (use != PRO_BODY_USE_SELECTED)
        return report;
    ProElement select_elem = nullptr;
    try {
        select_elem = get_path(body, {PRO_E_BODY_SELECT});
    } catch (ProError) {
        // USE=SELECTED without a SELECT child is itself an invalid reference.
        query_code = PRO_TK_NO_ERROR;
        report["ref_status"] = "missing";
        return report;
    }
    ProReference reference = nullptr;
    c = ProElementReferenceGet(select_elem, nullptr, &reference);
    query_code = c;
    if (c != PRO_TK_NO_ERROR || !reference) {
        report["ref_status"] = c == PRO_TK_NO_ERROR ? "null" : "reference_get_failed";
        return report;
    }
    ProType rtype = PRO_TYPE_UNUSED;
    int rid = -1;
    ProError tc = ProReferenceTypeGet(reference, &rtype);
    ProError ic = ProReferenceIdGet(reference, &rid);
    report["ref_type_int"] = tc == PRO_TK_NO_ERROR ? J((int)rtype) : J(nullptr);
    report["ref_id"] = ic == PRO_TK_NO_ERROR ? J(rid) : J(nullptr);
    // ProRefState is the status enum used by ProReferenceStatusGet in both the
    // Creo 10 and Creo 13 Toolkit SDKs (ProRefInfo.h). The type is read here to
    // detect PRO_REF_INVALID, the exact self-locked state FEAT-070 targets.
    ProRefState status;
    ProError sc = ProReferenceStatusGet(reference, &status);
    if (sc == PRO_TK_NO_ERROR) {
        if (status == PRO_REF_INVALID)
            report["ref_status"] = "invalid";
        else if (status == PRO_REF_MISSING)
            report["ref_status"] = "missing";
        else
            report["ref_status"] = "ok";
    } else if (sc == PRO_TK_EMPTY) {
        report["ref_status"] = "ok";
    } else {
        report["ref_status"] = "unknown";
    }
    bool type_ok = (tc == PRO_TK_NO_ERROR && rtype == PRO_BODY);
    bool resolvable = (sc == PRO_TK_EMPTY || (sc == PRO_TK_NO_ERROR && status != PRO_REF_INVALID &&
                                              status != PRO_REF_MISSING));
    report["valid"] = type_ok && resolvable && rid >= 0;
    query_code = PRO_TK_NO_ERROR;
    return report;
}
J generic_redefine_solidify_body(const J &op) {
    const std::string strategy = op.value("body_strategy", std::string("existing"));
    if (strategy != "existing" && strategy != "body_id" && strategy != "new")
        throw std::runtime_error(
            "FEAT070_BAD_STRATEGY: body_strategy must be 'existing', 'body_id' or 'new'");

    J before = feat070_snapshot();
    const J &state = before["state"];

    std::string feature_name;
    int fid = feat070_resolve_feature(op.at("feature"), state, feature_name);
    ProFeature f = feature(fid);

    ProElement tree = nullptr;
    ProError ec = ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &tree);
    if (ec != PRO_TK_NO_ERROR || !tree) {
        stage_operation_result({{"phase", "extract"},
                                {"feature_id", fid},
                                {"feature_name", feature_name},
                                {"feature_incomplete", true},
                                {"body_counts_before", before["body_counts"]},
                                {"volume_before_mm3", before["volume_mm3"]}});
        throw std::runtime_error("FEAT070_EXTRACT_FAILED: ProFeatureElemtreeExtract failed (code " +
                                 std::to_string((int)ec) + ") for feature " + std::to_string(fid) +
                                 "; the feature tree cannot be read");
    }

    int old_query = PRO_TK_NO_ERROR;
    J old_body = feat070_read_body_reference(tree, old_query);
    old_body["query_code"] = old_query;

    auto free_tree = [&]() {
        if (tree) {
            ProFeatureElemtreeFree(&f, tree);
            tree = nullptr;
        }
    };
    ProSelection target_sel = nullptr;
    auto free_sel = [&]() {
        if (target_sel) {
            ProSelectionFree(&target_sel);
            target_sel = nullptr;
        }
    };
    auto fail = [&](const std::string &phase, const std::string &message, const J &extra) {
        free_sel();
        free_tree();
        J receipt = {{"phase", phase},
                     {"feature_id", fid},
                     {"feature_name", feature_name},
                     {"old_body", old_body},
                     {"feature_incomplete", true},
                     {"body_counts_before", before["body_counts"]},
                     {"volume_before_mm3", before["volume_mm3"]}};
        if (extra.is_object())
            receipt.update(extra);
        stage_operation_result(std::move(receipt));
        throw std::runtime_error(message);
    };

    ProElement body_elem = nullptr;
    try {
        body_elem = get_path(tree, {PRO_E_BODY});
    } catch (ProError missing) {
        fail("locate_body_branch",
             "FEAT070_NO_BODY_BRANCH: feature " + std::to_string(fid) +
                 " has no PRO_E_BODY body-options branch; only solidify/patch features "
                 "carry one (query_code=" +
                 std::to_string(missing) + ")",
             J::object());
    }

    J new_body = {{"strategy", strategy},    {"use", nullptr},    {"use_name", nullptr},
                  {"ref_type_int", nullptr}, {"ref_id", nullptr}, {"ref_resolved", false}};

    if (strategy == "new") {
        new_body["use"] = PRO_BODY_USE_NEW;
        new_body["use_name"] = "new";
        ProElement use_elem = nullptr;
        try {
            use_elem = get_path(body_elem, {PRO_E_BODY_USE});
        } catch (ProError) {
            use_elem = nullptr;
        }
        try {
            if (use_elem)
                CK(ProElementIntegerSet(use_elem, PRO_BODY_USE_NEW));
            else
                integer(body_elem, PRO_E_BODY_USE, PRO_BODY_USE_NEW);
        } catch (ProError pe) {
            fail("write_body_use",
                 "FEAT070_WRITE_USE_FAILED: could not set PRO_E_BODY_USE (code " +
                     std::to_string(pe) + ")",
                 {{"new_body", new_body}});
        }
    } else {
        bool has_solid = state.is_object() && state.value("has_solid", false);
        if (!has_solid)
            fail("resolve_body",
                 "FEAT070_NO_SOLID_BODY: strategy '" + strategy +
                     "' requires a solid body but this part has none; use body_strategy='new'",
                 {{"new_body", new_body}});
        try {
            if (strategy == "existing")
                target_sel = resolve({{"kind", "body"}});
            else {
                int bid = op.value("body_id", -1);
                if (bid < 0)
                    fail("resolve_body",
                         "FEAT070_MISSING_BODY_ID: body_strategy='body_id' requires body_id",
                         {{"new_body", new_body}});
                require_scopable_body(bid);
                target_sel = resolve({{"kind", "body"}, {"id", bid}});
            }
        } catch (ProError pe) {
            fail("resolve_body",
                 "FEAT070_RESOLVE_BODY_FAILED: could not resolve target body (code " +
                     std::to_string(pe) + ")",
                 {{"new_body", new_body}});
        } catch (const std::runtime_error &) {
            throw; // require_scopable_body already carries a clear message
        }
        // NOTE: local is named body_ref (not ref) to avoid shadowing the
        // geometry.cpp helper ref(ProElement, int, ProSelection) used below.
        ProReference body_ref = nullptr;
        ProError rc = ProSelectionToReference(target_sel, &body_ref);
        if (rc != PRO_TK_NO_ERROR || !body_ref) {
            fail("resolve_body",
                 "FEAT070_BODY_REF_FAILED: resolved body selection is not a usable reference "
                 "(code " +
                     std::to_string((int)rc) + ")",
                 {{"new_body", new_body}});
        }
        ProType rtype = PRO_TYPE_UNUSED;
        int rid = -1;
        ProError tc = ProReferenceTypeGet(body_ref, &rtype);
        ProError ic = ProReferenceIdGet(body_ref, &rid);
        if (tc != PRO_TK_NO_ERROR || rtype != PRO_BODY) {
            ProReferenceFree(&body_ref);
            fail("resolve_body",
                 "FEAT070_BODY_NOT_BODY: resolved reference is not a body (type=" +
                     std::to_string(tc == PRO_TK_NO_ERROR ? (int)rtype : -1) + ")",
                 {{"new_body", new_body}});
        }
        new_body["use"] = PRO_BODY_USE_SELECTED;
        new_body["use_name"] = "selected";
        new_body["ref_type_int"] = (int)rtype;
        new_body["ref_id"] = rid;
        new_body["ref_resolved"] = true;

        try {
            ProElement use_elem = nullptr;
            try {
                use_elem = get_path(body_elem, {PRO_E_BODY_USE});
            } catch (ProError) {
                use_elem = nullptr;
            }
            if (use_elem)
                CK(ProElementIntegerSet(use_elem, PRO_BODY_USE_SELECTED));
            else
                integer(body_elem, PRO_E_BODY_USE, PRO_BODY_USE_SELECTED);
            ProElement select_elem = nullptr;
            try {
                select_elem = get_path(body_elem, {PRO_E_BODY_SELECT});
            } catch (ProError) {
                select_elem = nullptr;
            }
            if (select_elem)
                CK(ProElementReferenceSet(select_elem, body_ref));
            else
                ref(body_elem, PRO_E_BODY_SELECT, target_sel);
        } catch (ProError pe) {
            ProReferenceFree(&body_ref);
            fail("write_body_ref",
                 "FEAT070_WRITE_REF_FAILED: could not rewrite PRO_E_BODY_SELECT (code " +
                     std::to_string(pe) + ")",
                 {{"new_body", new_body}});
        }
        ProReferenceFree(&body_ref);
    }

    // Mirror the repo's redefine() helper: ProFeatureWithoptionsRedefine must
    // receive an allocated options array (PRO_FEAT_CR_NO_OPTS) and a real
    // ProErrorlist; passing nullptr for either dereferences null in the SDK
    // and crashes the worker (observed 2026-11-20 on Creo 10 / release 42).
    ProFeatureCreateOptions *rd_opts = nullptr;
    CK(ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, (ProArray *)&rd_opts));
    rd_opts[0] = PRO_FEAT_CR_NO_OPTS;
    ProErrorlist rd_errors = {};
    log("FEAT070 redefine feature=%d strategy=%s\n", fid, strategy.c_str());
    ProError redefine_code =
        ProFeatureWithoptionsRedefine(nullptr, &f, tree, rd_opts, PRO_REGEN_NO_FLAGS, &rd_errors);
    errors(rd_errors);
    ProArrayFree((ProArray *)&rd_opts);
    free_tree();
    free_sel();
    log("FEAT070 redefine_code=%d\n", (int)redefine_code);
    if (redefine_code != PRO_TK_NO_ERROR) {
        stage_operation_result({{"phase", "redefine"},
                                {"feature_id", fid},
                                {"feature_name", feature_name},
                                {"old_body", old_body},
                                {"new_body", new_body},
                                {"redefine_code", (int)redefine_code},
                                {"feature_incomplete", true},
                                {"body_counts_before", before["body_counts"]},
                                {"volume_before_mm3", before["volume_mm3"]}});
        throw std::runtime_error(
            "FEAT070_REDEFINE_FAILED: ProFeatureWithoptionsRedefine returned code " +
            std::to_string((int)redefine_code) + " for feature " + std::to_string(fid) +
            "; the model has been rolled back");
    }

    log("FEAT070 regenerate feature=%d\n", fid);
    ProError regenerate_code = ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS);
    log("FEAT070 regenerate_code=%d\n", (int)regenerate_code);
    ProBoolean incomplete = PRO_B_TRUE;
    ProFeatureIsIncomplete(&f, &incomplete);
    bool feature_incomplete = (incomplete == PRO_B_TRUE);
    if (regenerate_code != PRO_TK_NO_ERROR || feature_incomplete) {
        J after = feat070_snapshot();
        stage_operation_result({{"phase", "regenerate"},
                                {"feature_id", fid},
                                {"feature_name", feature_name},
                                {"old_body", old_body},
                                {"new_body", new_body},
                                {"redefine_code", (int)redefine_code},
                                {"regenerate_code", (int)regenerate_code},
                                {"feature_incomplete", feature_incomplete},
                                {"body_counts_before", before["body_counts"]},
                                {"body_counts_after", after["body_counts"]},
                                {"volume_before_mm3", before["volume_mm3"]},
                                {"volume_after_mm3", after["volume_mm3"]}});
        throw std::runtime_error("FEAT070_REGENERATE_FAILED: ProSolidRegenerate returned code " +
                                 std::to_string((int)regenerate_code) +
                                 (feature_incomplete ? " and the feature remains incomplete" : "") +
                                 "; the model has been rolled back");
    }

    J after = feat070_snapshot();
    return {
        {"feature_id", fid},
        {"feature_name", feature_name},
        {"old_body", old_body},
        {"new_body", new_body},
        {"redefine_code", (int)redefine_code},
        {"regenerate_code", (int)regenerate_code},
        {"feature_incomplete", feature_incomplete},
        {"body_counts_before", before["body_counts"]},
        {"body_counts_after", after["body_counts"]},
        {"volume_before_mm3", before["volume_mm3"]},
        {"volume_after_mm3", after["volume_mm3"]},
    };
}
// BUG-272: snapshot non-centerline entities before inserting a sketch_points
// revolve axis so we can verify zero profile distortion before committing any
// redefine().
struct SketchEntitySnapshot {
    int id = -1;
    int type = 0;
    double p0[2] = {0.0, 0.0};
    double p1[2] = {0.0, 0.0};
    double center[2] = {0.0, 0.0};
    double radius = 0.0;
    double start_angle = 0.0;
    double end_angle = 0.0;
};

static std::vector<SketchEntitySnapshot> snapshot_non_centerline_entities(ProSection section) {
    std::vector<SketchEntitySnapshot> out;
    ProIntlist ids = nullptr;
    int count = 0;
    if (ProSectionEntityIdsGet(section, &ids, &count) != PRO_TK_NO_ERROR || !ids || count <= 0)
        return out;
    for (int i = 0; i < count; ++i) {
        Pro2dEntdef *def = nullptr;
        if (ProSectionEntityGet(section, ids[i], &def) != PRO_TK_NO_ERROR || !def)
            continue;
        if (def->type == PRO_2D_CENTER_LINE || def->type == PRO_2D_CONSTR_CIRCLE)
            continue;
        SketchEntitySnapshot snap;
        snap.id = ids[i];
        snap.type = (int)def->type;
        if (def->type == PRO_2D_LINE) {
            auto *l = (Pro2dLinedef *)def;
            snap.p0[0] = l->end1[0];
            snap.p0[1] = l->end1[1];
            snap.p1[0] = l->end2[0];
            snap.p1[1] = l->end2[1];
            out.push_back(snap);
        } else if (def->type == PRO_2D_ARC) {
            auto *a = (Pro2dArcdef *)def;
            snap.center[0] = a->center[0];
            snap.center[1] = a->center[1];
            snap.radius = a->radius;
            snap.start_angle = a->start_angle;
            snap.end_angle = a->end_angle;
            snap.p0[0] = a->center[0] + a->radius * cos(a->start_angle);
            snap.p0[1] = a->center[1] + a->radius * sin(a->start_angle);
            snap.p1[0] = a->center[0] + a->radius * cos(a->end_angle);
            snap.p1[1] = a->center[1] + a->radius * sin(a->end_angle);
            out.push_back(snap);
        } else if (def->type == PRO_2D_CIRCLE) {
            auto *c = (Pro2dCircledef *)def;
            snap.center[0] = c->center[0];
            snap.center[1] = c->center[1];
            snap.radius = c->radius;
            out.push_back(snap);
        } else if (def->type == PRO_2D_POINT) {
            auto *p = (Pro2dPointdef *)def;
            snap.p0[0] = p->pnt[0];
            snap.p0[1] = p->pnt[1];
            out.push_back(snap);
        }
    }
    ProArrayFree((ProArray *)&ids);
    return out;
}

static double max_snapshot_drift_mm(ProSection section,
                                    const std::vector<SketchEntitySnapshot> &before,
                                    int &worst_entity_id) {
    double max_drift = 0.0;
    worst_entity_id = -1;
    auto update = [&](double d, int id) {
        if (d > max_drift) {
            max_drift = d;
            worst_entity_id = id;
        }
    };
    for (const auto &snap : before) {
        Pro2dEntdef *def = nullptr;
        if (ProSectionEntityGet(section, snap.id, &def) != PRO_TK_NO_ERROR || !def) {
            update(1e9, snap.id);
            continue;
        }
        if (snap.type == PRO_2D_LINE && def->type == PRO_2D_LINE) {
            auto *l = (Pro2dLinedef *)def;
            double d0 = hypot(l->end1[0] - snap.p0[0], l->end1[1] - snap.p0[1]);
            double d1 = hypot(l->end2[0] - snap.p1[0], l->end2[1] - snap.p1[1]);
            double d0_sw = hypot(l->end1[0] - snap.p1[0], l->end1[1] - snap.p1[1]);
            double d1_sw = hypot(l->end2[0] - snap.p0[0], l->end2[1] - snap.p0[1]);
            update(std::min(std::max(d0, d1), std::max(d0_sw, d1_sw)), snap.id);
        } else if (snap.type == PRO_2D_ARC && def->type == PRO_2D_ARC) {
            auto *a = (Pro2dArcdef *)def;
            double dc = hypot(a->center[0] - snap.center[0], a->center[1] - snap.center[1]);
            double dr = fabs(a->radius - snap.radius);
            double ax0 = a->center[0] + a->radius * cos(a->start_angle);
            double ay0 = a->center[1] + a->radius * sin(a->start_angle);
            double ax1 = a->center[0] + a->radius * cos(a->end_angle);
            double ay1 = a->center[1] + a->radius * sin(a->end_angle);
            double dp = std::min(std::max(hypot(ax0 - snap.p0[0], ay0 - snap.p0[1]),
                                          hypot(ax1 - snap.p1[0], ay1 - snap.p1[1])),
                                 std::max(hypot(ax0 - snap.p1[0], ay0 - snap.p1[1]),
                                          hypot(ax1 - snap.p0[0], ay1 - snap.p0[1])));
            update(std::max({dc, dr, dp}), snap.id);
        } else if (snap.type == PRO_2D_CIRCLE && def->type == PRO_2D_CIRCLE) {
            auto *c = (Pro2dCircledef *)def;
            double dc = hypot(c->center[0] - snap.center[0], c->center[1] - snap.center[1]);
            double dr = fabs(c->radius - snap.radius);
            update(std::max(dc, dr), snap.id);
        } else if (snap.type == PRO_2D_POINT && def->type == PRO_2D_POINT) {
            auto *p = (Pro2dPointdef *)def;
            update(hypot(p->pnt[0] - snap.p0[0], p->pnt[1] - snap.p0[1]), snap.id);
        }
    }
    return max_drift;
}

// DEV-100 (§8) / BUG-272: ensure the target sketch carries a construction
// centerline collinear with axis={kind:"sketch_points",start_mm,end_mm} without
// distorting existing solid profile geometry. Returns measured max entity drift
// in mm (0.0 when reused).
static double ensure_revolve_sketch_centerline(const J &op, ProFeature &sketch_f) {
    if (!op.contains("axis") || !op["axis"].is_object() ||
        op["axis"].value("kind", "") != "sketch_points")
        return 0.0;
    const J *meta =
        op["sketch"].is_string() ? alias_entry(op["sketch"].get<std::string>()) : nullptr;
    if (!meta || !meta->contains("origin") || !meta->contains("u_axis") ||
        !meta->contains("v_axis"))
        throw std::runtime_error(
            "Revolve axis kind 'sketch_points' requires a sketch label with stored frame metadata; "
            "pass a sketch label or use an explicit datum_axis_feature");
    ProElement root = nullptr;
    CK(ProFeatureElemtreeExtract(&sketch_f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &root));
    try {
        J saved_path = meta->value("section_path", J::array({PRO_E_STD_SECTION, PRO_E_SKETCHER}));
        ProElement sk = get_path(root, saved_path);
        ProSection section = nullptr;
        CK(ProElementSpecialvalueGet(sk, nullptr, (ProAppData *)&section));
        CK(ProSectionIntentManagerModeSet(section, PRO_B_FALSE));
        ProMatrix loc;
        CK(ProSectionLocationGet(section, loc));
        V origin = vec((*meta)["origin"]);
        V u_axis = vec((*meta)["u_axis"]);
        V v_axis = vec((*meta)["v_axis"]);
        V normal = meta->contains("normal") ? vec((*meta)["normal"]) : V{0.0, 0.0, 1.0};
        bool loc_is_identity = true;
        for (int row = 0; row < 4 && loc_is_identity; row++)
            for (int col = 0; col < 4 && loc_is_identity; col++)
                if (fabs(loc[row][col] - (row == col ? 1.0 : 0.0)) > 1e-12)
                    loc_is_identity = false;
        const bool identity_plausible = fabs(normal[0]) < 1e-9 && fabs(normal[1]) < 1e-9 &&
                                        fabs(normal[2] - 1.0) < 1e-9 && fabs(origin[0]) < 1e-9 &&
                                        fabs(origin[1]) < 1e-9 && fabs(origin[2]) < 1e-9;
        const bool use_frame_basis = loc_is_identity && !identity_plausible;
        double target_pts[2][2];
        const J pt_specs[2] = {op["axis"]["start_mm"], op["axis"]["end_mm"]};
        for (int p_idx = 0; p_idx < 2; p_idx++) {
            double u_val = pt_specs[p_idx][0].get<double>();
            double v_val = pt_specs[p_idx][1].get<double>();
            if (use_frame_basis) {
                target_pts[p_idx][0] = u_val;
                target_pts[p_idx][1] = v_val;
            } else {
                V w = add(origin, add(scale(u_axis, u_val), scale(v_axis, v_val)));
                for (int i = 0; i < 2; i++)
                    target_pts[p_idx][i] = (w[0] - loc[3][0]) * loc[i][0] +
                                           (w[1] - loc[3][1]) * loc[i][1] +
                                           (w[2] - loc[3][2]) * loc[i][2];
            }
        }
        double tdx = target_pts[1][0] - target_pts[0][0];
        double tdy = target_pts[1][1] - target_pts[0][1];
        double tlen = hypot(tdx, tdy);
        if (tlen < 1e-9)
            throw std::runtime_error("Projected sketch_points revolve axis is degenerate");

        std::set<int> known_user_centerlines;
        if (meta->contains("entity_ids") && meta->contains("geometry")) {
            const J &record_ids = meta->at("entity_ids");
            for (const J &e : meta->at("geometry"))
                if (e.is_object() && e.value("type", "") == "centerline" && e.contains("name") &&
                    record_ids.contains(e.at("name").get<std::string>()))
                    known_user_centerlines.insert(
                        record_ids.at(e.at("name").get<std::string>()).get<int>());
        }
        if (meta->contains("revolve_centerline_id") &&
            meta->at("revolve_centerline_id").is_number_integer())
            known_user_centerlines.insert(meta->at("revolve_centerline_id").get<int>());

        int existing_centerlines = 0;
        bool collinear_found = false;
        for (int cl_ent_id : known_user_centerlines) {
            Pro2dEntdef *def = nullptr;
            if (ProSectionEntityGet(section, cl_ent_id, &def) != PRO_TK_NO_ERROR || !def)
                continue;
            if (def->type != PRO_2D_CENTER_LINE)
                continue;
            existing_centerlines++;
            auto *line = (Pro2dLinedef *)def;
            double d1 = fabs((line->end1[0] - target_pts[0][0]) * tdy -
                             (line->end1[1] - target_pts[0][1]) * tdx) /
                        tlen;
            double d2 = fabs((line->end2[0] - target_pts[0][0]) * tdy -
                             (line->end2[1] - target_pts[0][1]) * tdx) /
                        tlen;
            if (d1 <= 1e-6 && d2 <= 1e-6)
                collinear_found = true;
        }

        if (existing_centerlines == 1 && collinear_found) {
            log("REVOLVE_SKETCH_POINTS_CENTERLINE=reused\n");
            CK(ProFeatureElemtreeFree(&sketch_f, root));
            return 0.0;
        }
        if (existing_centerlines > 0)
            throw std::runtime_error(
                "Revolve sketch_points axis conflicts with an existing construction centerline "
                "in the sketch; omit axis to use the existing centerline or use an explicit "
                "datum_axis_feature");

        const auto before_entities = snapshot_non_centerline_entities(section);

        Pro2dLinedef cl = {};
        cl.type = PRO_2D_CENTER_LINE;
        cl.end1[0] = target_pts[0][0];
        cl.end1[1] = target_pts[0][1];
        cl.end2[0] = target_pts[1][0];
        cl.end2[1] = target_pts[1][1];
        int cl_id = -1;
        CK(ProSectionEntityAdd(section, (Pro2dEntdef *)&cl, &cl_id));

        // BUG-272: never run ProSectionAutodim on an already-solved sketch
        // (especially dimensioning="coordinates"), as autodim re-solves the
        // entire profile and can silently deform closed thin-wall contours.
        // Solve in coordinates mode (epsilon=1e-9, no autodim unless solve
        // fails), then strictly verify zero drift on every pre-existing
        // profile entity before redefining the sketch.
        CK(ProSectionEpsilonSet(section, 0.000000001));
        ProWSecerror sec_err = nullptr;
        CK(ProSecerrorAlloc(&sec_err));
        ProError direct_solve = ProSectionSolve(section, &sec_err);
        ProError direct_regen = direct_solve == PRO_TK_NO_ERROR
                                    ? ProSectionRegenerate(section, &sec_err)
                                    : direct_solve;
        ProSecerrorFree(&sec_err);
        if (direct_solve != PRO_TK_NO_ERROR || direct_regen != PRO_TK_NO_ERROR) {
            log("REVOLVE_SKETCH_POINTS_DIRECT_SOLVE=%d regen=%d; fallback=coordinates\n",
                (int)direct_solve, (int)direct_regen);
            solve_profile(section, J{{"dimensioning", "coordinates"}});
        }

        int worst_id = -1;
        const double max_drift_mm = max_snapshot_drift_mm(section, before_entities, worst_id);
        log("REVOLVE_SKETCH_POINTS_DRIFT max_mm=%.9g worst_entity_id=%d checked=%zu\n",
            max_drift_mm, worst_id, before_entities.size());
        constexpr double kMaxAllowedDriftMm = 1e-4;
        if (max_drift_mm > kMaxAllowedDriftMm) {
            char msg[512];
            std::snprintf(
                msg, sizeof(msg),
                "REVOLVE_SKETCH_POINTS_DISTORTED: inserting sketch_points revolve axis moved "
                "existing sketch entity id=%d by %.6f mm (limit %.6f mm); sketch was NOT modified. "
                "Define a {\"type\":\"centerline\",...} entity directly inside the sketch and omit "
                "axis, or pass an explicit datum_axis_feature.",
                worst_id, max_drift_mm, kMaxAllowedDriftMm);
            throw std::runtime_error(msg);
        }

        CK(ProElementSpecialvalueSet(sk, (ProAppData)section));
        redefine(&sketch_f, root);
        CK(ProFeatureElemtreeFree(&sketch_f, root));
        aliases[op["sketch"].get<std::string>()]["revolve_centerline_id"] = cl_id;
        log("REVOLVE_SKETCH_POINTS_CENTERLINE=added id=%d end1=%.9f,%.9f end2=%.9f,%.9f\n", cl_id,
            cl.end1[0], cl.end1[1], cl.end2[0], cl.end2[1]);
        return max_drift_mm;
    } catch (...) {
        ProFeatureElemtreeFree(&sketch_f, root);
        throw;
    }
}

// gap 5.8 (BUG-240): the material side along the sketch normal, measured from
// the regeneration outline in a frame whose third axis is that normal. Datums
// and curves are excluded so a datum plane's display extent is not mistaken for
// material. The outline is a box in the requested orientation, so the interval
// is conservative: it can be larger than the true swept material, but it never
// reports material on a side where the box has none.
static bool material_interval_along_normal(const V &origin, const V &normal, double &lo, double &hi,
                                           ProError &code) {
    const double length = std::sqrt(dot(normal, normal));
    if (!std::isfinite(length) || length < 1e-12) {
        code = PRO_TK_BAD_INPUTS;
        return false;
    }
    const V n = scale(normal, 1.0 / length);
    const V helper = std::fabs(n[0]) < 0.9 ? V{1, 0, 0} : V{0, 1, 0};
    V u = cross(helper, n);
    const double u_length = std::sqrt(dot(u, u));
    if (!std::isfinite(u_length) || u_length < 1e-12) {
        code = PRO_TK_BAD_INPUTS;
        return false;
    }
    u = scale(u, 1.0 / u_length);
    const V v = cross(n, u);
    ProMatrix frame = {
        {u[0], u[1], u[2], 0}, {v[0], v[1], v[2], 0}, {n[0], n[1], n[2], 0}, {0, 0, 0, 1}};
    ProSolidOutlExclTypes excludes[] = {PRO_OUTL_EXC_DATUM_PLANE, PRO_OUTL_EXC_DATUM_POINT,
                                        PRO_OUTL_EXC_DATUM_CSYS, PRO_OUTL_EXC_DATUM_AXES,
                                        PRO_OUTL_EXC_ALL_CRVS};
    Pro3dPnt corners[2] = {};
    code = ProSolidOutlineCompute((ProSolid)board, frame, excludes, 5, corners);
    if (code != PRO_TK_NO_ERROR)
        return false;
    const double base = dot(origin, n);
    const double first = corners[0][2] - base, second = corners[1][2] - base;
    lo = std::min(first, second);
    hi = std::max(first, second);
    return true;
}

static J thin_material_side_probe(ProFeature &created, const J &op, bool revolve,
                                  const J *axis_report) {
    J probe = {{"thin_side", op.value("thin_side", std::string("both"))},
               {"thickness_mm", op["thin"].is_number() ? J(op["thin"].get<double>()) : J(nullptr)},
               {"surface_count", 0},
               {"feature_bbox_mm", nullptr}};
    auto units = inspect_length_units(board);
    auto scale_info = length_scale_to_mm(board, units);
    const double scale = (scale_info.known && scale_info.scale > 0.0) ? scale_info.scale : 1.0;

    bool has_axis = false;
    double ax_o[3] = {0.0, 0.0, 0.0};
    double ax_d[3] = {0.0, 0.0, 1.0};
    if (revolve && axis_report && axis_report->value("geometry_known", false) &&
        axis_report->contains("origin") && axis_report->at("origin").is_array() &&
        axis_report->at("origin").size() == 3 && axis_report->contains("direction") &&
        axis_report->at("direction").is_array() && axis_report->at("direction").size() == 3) {
        for (int i = 0; i < 3; ++i) {
            ax_o[i] = axis_report->at("origin")[i].get<double>() * scale;
            ax_d[i] = axis_report->at("direction")[i].get<double>();
        }
        double dlen = std::sqrt(ax_d[0] * ax_d[0] + ax_d[1] * ax_d[1] + ax_d[2] * ax_d[2]);
        if (dlen > 1e-12) {
            for (int i = 0; i < 3; ++i)
                ax_d[i] /= dlen;
            has_axis = true;
        }
    }

    J srf_ids = J::array();
    if (ProFeatureGeomitemVisit(&created, PRO_SURFACE, collect_geom_ids, nullptr, &srf_ids) !=
        PRO_TK_NO_ERROR)
        return probe;

    bool have_box = false;
    double bmin[3] = {0.0, 0.0, 0.0};
    double bmax[3] = {0.0, 0.0, 0.0};
    bool have_rad = false;
    double r_min = 0.0, r_max = 0.0, a_min = 0.0, a_max = 0.0;
    int srf_count = 0;

    for (const J &entry : srf_ids) {
        if (!entry.is_object() || !entry.contains("id") || !entry["id"].is_number_integer())
            continue;
        ProGeomitem gi = {};
        if (ProModelitemInit(board, entry["id"].get<int>(), PRO_SURFACE, &gi) != PRO_TK_NO_ERROR)
            continue;
        ProSurface srf = nullptr;
        if (ProGeomitemToSurface(&gi, &srf) != PRO_TK_NO_ERROR || !srf)
            continue;
        ProGeomitemdata *data = nullptr;
        if (ProSurfaceDataGet(srf, &data) != PRO_TK_NO_ERROR || !data ||
            !data->data.p_surface_data) {
            if (data)
                ProGeomitemdataFree(&data);
            continue;
        }
        ++srf_count;
        auto *p = data->data.p_surface_data;
        for (int i = 0; i < 3; ++i) {
            double lo = p->xyz_min[i] * scale;
            double hi = p->xyz_max[i] * scale;
            if (!have_box) {
                bmin[i] = lo;
                bmax[i] = hi;
            } else {
                bmin[i] = std::min(bmin[i], lo);
                bmax[i] = std::max(bmax[i], hi);
            }
        }
        have_box = true;
        ProGeomitemdataFree(&data);
    }

    if (has_axis) {
        J edge_ids = J::array();
        if (ProFeatureGeomitemVisit(&created, PRO_EDGE, collect_geom_ids, nullptr, &edge_ids) ==
            PRO_TK_NO_ERROR) {
            for (const J &entry : edge_ids) {
                if (!entry.is_object() || !entry.contains("id") || !entry["id"].is_number_integer())
                    continue;
                ProGeomitem gi = {};
                if (ProModelitemInit(board, entry["id"].get<int>(), PRO_EDGE, &gi) !=
                    PRO_TK_NO_ERROR)
                    continue;
                ProEdge edge = nullptr;
                if (ProGeomitemToEdge(&gi, &edge) != PRO_TK_NO_ERROR || !edge)
                    continue;
                for (int k = 0; k <= 4; ++k) {
                    ProVector xyz_pt = {};
                    if (ProEdgeXyzdataEval(edge, k * 0.25, xyz_pt, nullptr, nullptr, nullptr) !=
                        PRO_TK_NO_ERROR)
                        continue;
                    double dx = xyz_pt[0] * scale - ax_o[0];
                    double dy = xyz_pt[1] * scale - ax_o[1];
                    double dz = xyz_pt[2] * scale - ax_o[2];
                    double axial = dx * ax_d[0] + dy * ax_d[1] + dz * ax_d[2];
                    double rx = dx - axial * ax_d[0];
                    double ry = dy - axial * ax_d[1];
                    double rz = dz - axial * ax_d[2];
                    double rad = std::sqrt(rx * rx + ry * ry + rz * rz);
                    if (!have_rad) {
                        r_min = r_max = rad;
                        a_min = a_max = axial;
                        have_rad = true;
                    } else {
                        r_min = std::min(r_min, rad);
                        r_max = std::max(r_max, rad);
                        a_min = std::min(a_min, axial);
                        a_max = std::max(a_max, axial);
                    }
                }
            }
        }
    }

    probe["surface_count"] = srf_count;
    if (have_box) {
        probe["feature_bbox_mm"] = J::array(
            {J::array({bmin[0], bmin[1], bmin[2]}), J::array({bmax[0], bmax[1], bmax[2]})});
    }
    if (have_rad) {
        probe["min_radius_mm"] = r_min;
        probe["max_radius_mm"] = r_max;
        probe["axial_min_mm"] = a_min;
        probe["axial_max_mm"] = a_max;
    }
    return probe;
}

J extrude_or_revolve(const J &op, bool revolve) {
    if (revolve)
        validate_revolve_axis(op);
    ProFeature sketch_f = feature(op.at("sketch"));
    const bool sketch_points_axis = revolve && op.contains("axis") && op["axis"].is_object() &&
                                    op["axis"].value("kind", "") == "sketch_points";
    double sketch_points_axis_drift_mm = 0.0;
    if (sketch_points_axis)
        sketch_points_axis_drift_mm = ensure_revolve_sketch_centerline(op, sketch_f);
    bool cut = op.value("mode", "add") == "cut";
    double before_volume = cut ? volume() : 0.0;
    // B4/F08: the non-target comparison needs the state before the feature
    // exists; captured only for a scoped cut so unscoped plans pay nothing.
    J bodies_before = cut && op.contains("scope") ? body_fingerprints() : J(nullptr);
    ProSelection s = selection(sketch_f.id, PRO_FEATURE);
    std::string mode = op.value("mode", "add"), direction = op.value("direction", "positive");
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE,
            mode == "cut"       ? PRO_FEAT_CUT
            : mode == "surface" ? PRO_FEAT_DATUM_SURF
                                : PRO_FEAT_PROTRUSION);
    integer(root, PRO_E_FEATURE_FORM, revolve ? PRO_REVOLVE : PRO_EXTRUDE);
    integer(root, PRO_E_EXT_SURF_CUT_SOLID_TYPE,
            mode == "surface" ? PRO_EXT_FEAT_TYPE_SURFACE : PRO_EXT_FEAT_TYPE_SOLID);
    integer(root, PRO_E_REMOVE_MATERIAL,
            mode == "cut" ? PRO_EXT_MATERIAL_REMOVE : PRO_EXT_MATERIAL_ADD);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op.at("label")).c_str());
    ref(node(root, PRO_E_STD_SECTION), PRO_E_SEC_USE_SKETCH, s);
    ProSelectionFree(&s);
    if (mode != "surface")
        body_options(root, op);
    int sign = 1;
    if (op["sketch"].is_string()) {
        if (const J *entry = alias_entry(op["sketch"].get<std::string>()))
            sign = entry->value("section_normal_sign", 1);
    }
    if (direction == "negative")
        sign = -sign;
    std::string applied_direction = direction;
    J cut_direction = nullptr;
    if (!revolve && cut && op.value("into_material", false)) {
        const J *entry =
            op["sketch"].is_string() ? alias_entry(op["sketch"].get<std::string>()) : nullptr;
        auto frame_vector = [](const J &value) {
            return value.is_array() && value.size() == 3 && value[0].is_number() &&
                   value[1].is_number() && value[2].is_number();
        };
        if (!entry || !entry->is_object() || !entry->contains("origin") ||
            !entry->contains("normal") || !frame_vector((*entry)["origin"]) ||
            !frame_vector((*entry)["normal"]))
            throw std::runtime_error(
                "INTO_MATERIAL_FRAME_UNAVAILABLE: into_material needs a sketch label whose alias "
                "records the sketch origin and normal; use an MCP-created sketch or set direction "
                "explicitly");
        const V origin = vec((*entry)["origin"]), normal = vec((*entry)["normal"]);
        double lo = 0.0, hi = 0.0;
        ProError outline_code = PRO_TK_NO_ERROR;
        if (!material_interval_along_normal(origin, normal, lo, hi, outline_code))
            throw std::runtime_error(
                "INTO_MATERIAL_SOLID_UNAVAILABLE: the existing solid could not be measured along "
                "the sketch normal (query code " +
                std::to_string((int)outline_code) +
                "); set direction explicitly before the first solid exists");
        // Material wholly on one side picks that side. A plane inside or through
        // the box picks the side with more material; equal extents keep positive.
        const double tolerance = 1e-6;
        int want = 0;
        if (hi <= tolerance)
            want = -1;
        else if (lo >= -tolerance)
            want = 1;
        else
            want = (-lo >= hi) ? -1 : 1;
        const int normal_sign = entry->value("section_normal_sign", 1);
        sign = normal_sign * want;
        applied_direction = want > 0 ? "positive" : "negative";
        cut_direction = {{"requested_direction", direction},
                         {"applied_direction", applied_direction},
                         {"method", "regeneration_outline_along_sketch_normal"},
                         {"material_interval_mm", {{"min", lo}, {"max", hi}}},
                         {"query_code", (int)outline_code},
                         {"basis", "conservative_orientation_box"}};
        char material_line[256];
        std::snprintf(material_line, sizeof(material_line),
                      "INTO_MATERIAL interval=[%.6f,%.6f] applied=%s\n", lo, hi,
                      applied_direction.c_str());
        log(material_line);
    }
    log("DIRECTION_SIGN=%d\n", sign);
    integer(root, PRO_E_STD_DIRECTION, sign > 0 ? 1 : -1);
    if (op.contains("thin")) {
        integer(root, PRO_E_FEAT_FORM_IS_THIN,
                revolve ? PRO_REV_FEAT_FORM_THIN : PRO_EXT_FEAT_FORM_THIN);
        real(root, PRO_E_THICKNESS, op["thin"]);
        std::string thin_side = op.value("thin_side", std::string("both"));
        int side_val = revolve ? PRO_REV_MATERIAL_BOTH_SIDES : PRO_EXT_MATERIAL_BOTH_SIDES;
        if (thin_side == "side_one")
            side_val = revolve ? PRO_REV_MATERIAL_SIDE_ONE : PRO_EXT_MATERIAL_SIDE_ONE;
        else if (thin_side == "side_two")
            side_val = revolve ? PRO_REV_MATERIAL_SIDE_TWO : PRO_EXT_MATERIAL_SIDE_TWO;
        integer(root, PRO_E_STD_MATRLSIDE, side_val);
    } else if (!revolve && cut) {
        // ProExtrude.h Table 4.2 marks PRO_E_STD_MATRLSIDE mandatory for Solid Cut
        // alongside PRO_E_FEAT_FORM_IS_THIN = PRO_EXT_FEAT_FORM_NO_THIN.
        integer(root, PRO_E_FEAT_FORM_IS_THIN, PRO_EXT_FEAT_FORM_NO_THIN);
        integer(root, PRO_E_STD_MATRLSIDE, PRO_EXT_MATERIAL_SIDE_TWO);
    }
    // FEAT-008/T09B: keep the resolved axis identity for the result report.
    int revolve_axis_id = -1;
    ProError revolve_axis_code = PRO_TK_NO_ERROR;
    if (revolve) {
        if (op.contains("axis") && !sketch_points_axis) {
            integer(root, PRO_E_REVOLVE_AXIS_OPT, PRO_REV_AXIS_EXT_REF);
            ProSelection a = resolve(op["axis"]);
            ProModelitem axis_item = {};
            revolve_axis_code = ProSelectionModelitemGet(a, &axis_item);
            if (!revolve_axis_code && axis_item.type == PRO_AXIS)
                revolve_axis_id = axis_item.id;
            ref(root, PRO_E_REVOLVE_AXIS, a);
            ProSelectionFree(&a);
            // DEV-093 T4: stage the measured axis/plane relation before the
            // kernel sees the feature, so a regeneration refusal still carries
            // the numbers in its operation record.
            J staged = has_staged_operation_result ? staged_operation_result : J::object();
            staged["revolve_axis_plane_relation"] =
                revolve_axis_plane_relation(op, revolve_axis_id, revolve_axis_code);
            stage_operation_result(staged);
        } else {
            // BUG-233: precheck that an MCP-created sketch actually contains a
            // user construction centerline when revolve omits an explicit axis,
            // avoiding opaque ProFeatureWithoptionsCreate=-1 ("cause is not determined").
            if (!sketch_points_axis && op["sketch"].is_string()) {
                const J *sketch_meta = alias_entry(op["sketch"].get<std::string>());
                if (sketch_meta && sketch_meta->contains("geometry") &&
                    sketch_meta->at("geometry").is_array()) {
                    int drawn_centerlines = 0;
                    for (const J &e : sketch_meta->at("geometry")) {
                        if (e.is_object() && e.value("type", "") == "centerline")
                            ++drawn_centerlines;
                    }
                    if (sketch_meta->contains("revolve_centerline_id") &&
                        sketch_meta->at("revolve_centerline_id").is_number_integer())
                        ++drawn_centerlines;
                    if (drawn_centerlines == 0) {
                        ProElementFree(&root);
                        throw std::runtime_error(
                            "REVOLVE_AXIS_MISSING: revolve without an explicit axis requires a "
                            "construction centerline in sketch '" +
                            op["sketch"].get<std::string>() +
                            "' (found 0 user centerlines). Add a {\"type\":\"centerline\",...} "
                            "entity to the sketch or pass an explicit axis (e.g. "
                            "{\"kind\":\"sketch_points\",\"points\":[[u1,v1],[u2,v2]]} or a "
                            "datum axis).");
                    }
                }
            }
            integer(root, PRO_E_REVOLVE_AXIS_OPT, PRO_REV_AXIS_INT_REF);
        }
        ProElement angles = node(root, PRO_E_REV_ANGLE), from = node(angles, PRO_E_REV_ANGLE_FROM),
                   to = node(angles, PRO_E_REV_ANGLE_TO);
        integer(from, PRO_E_REV_ANGLE_FROM_TYPE, PRO_REV_ANG_FROM_NONE);
        integer(to, PRO_E_REV_ANGLE_TO_TYPE,
                direction == "symmetric" ? PRO_REV_ANG_SYMMETRIC : PRO_REV_ANG_TO_ANGLE);
        real(to, PRO_E_REV_ANGLE_TO_VAL, op.value("angle", 360.0));
    } else {
        ProElement dep = node(root, PRO_E_STD_EXT_DEPTH), from = node(dep, PRO_E_EXT_DEPTH_FROM),
                   to = node(dep, PRO_E_EXT_DEPTH_TO);
        std::string depth_type_str = op.value("depth_type", "blind");
        bool through_all = depth_type_str == "through_all";
        bool to_next = depth_type_str == "to_next";
        bool to_surface = depth_type_str == "to_surface";
        std::string depth2_type_str = (!through_all && direction != "symmetric" &&
                                       op.contains("depth2_type") && op["depth2_type"].is_string())
                                          ? op["depth2_type"].get<std::string>()
                                          : "";
        bool depth2_to_next = depth2_type_str == "to_next";
        bool depth2_to_surface = depth2_type_str == "to_surface";
        bool has_depth2 = !through_all && !depth2_to_next && !depth2_to_surface &&
                          direction != "symmetric" && op.contains("depth2") &&
                          op["depth2"].is_number();
        // A symmetric through-all cut must pierce both directions; TO_ALL with
        // FROM_NONE only removes material on one side (measured as half the
        // expected volume in the T05 acceptance matrix).
        integer(from, PRO_E_EXT_DEPTH_FROM_TYPE,
                through_all && direction == "symmetric" ? PRO_EXT_DEPTH_FROM_ALL
                : depth2_to_next                        ? PRO_EXT_DEPTH_FROM_NEXT
                : depth2_to_surface                     ? PRO_EXT_DEPTH_FROM_REF
                : has_depth2                            ? PRO_EXT_DEPTH_FROM_BLIND
                                                        : PRO_EXT_DEPTH_FROM_NONE);
        if (has_depth2)
            real(from, PRO_E_EXT_DEPTH_FROM_VALUE, op["depth2"].get<double>());
        else if (depth2_to_surface) {
            ProSelection sel = resolve(op.at("depth2_surface_ref"));
            ref(from, PRO_E_EXT_DEPTH_FROM_REF, sel);
            ProSelectionFree(&sel);
        }
        integer(to, PRO_E_EXT_DEPTH_TO_TYPE,
                through_all                ? PRO_EXT_DEPTH_TO_ALL
                : to_next                  ? PRO_EXT_DEPTH_TO_NEXT
                : to_surface               ? PRO_EXT_DEPTH_TO_REF
                : direction == "symmetric" ? PRO_EXT_DEPTH_SYMMETRIC
                                           : PRO_EXT_DEPTH_TO_BLIND);
        if (to_surface) {
            ProSelection sel = resolve(op.at("to_surface_ref"));
            ref(to, PRO_E_EXT_DEPTH_TO_REF, sel);
            ProSelectionFree(&sel);
        } else if (!through_all && !to_next)
            real(to, PRO_E_EXT_DEPTH_TO_VALUE, op.value("depth", 1.0));
        if (!through_all && op.contains("draft_angle") && op["draft_angle"].is_number()) {
            double draft_deg = op["draft_angle"].get<double>();
            ProElement drft = node(root, PRO_E_EXT_COMP_DRFT_ANG);
            integer(drft, PRO_E_EXT_DRFT_ANG, PRO_EXT_DRFT_ANG_DRAFT);
            real(drft, PRO_E_EXT_DRFT_ANG_VAL, draft_deg);
        }
    }
    auto capture_failed_section = [&]() {
        J section = {{"available", false}};
        ProSection saved = nullptr;
        ProError copy_code = ProFeatureSectionCopy(&sketch_f, 0, &saved);
        if (!copy_code) {
            section = section_profile_summary(saved, "feature_create_failure");
            ProSectionFree(&saved);
        } else
            section["query_code"] = copy_code;
        J staged = has_staged_operation_result ? staged_operation_result : J::object();
        staged["native_section"] = section;
        stage_operation_result(staged);
        return section;
    };
    ProFeature f = {};
    try {
        f = create(root);
    } catch (ProError error) {
        ProElementFree(&root);
        if (last_toolkit_error != "ProFeatureWithoptionsCreate")
            throw;
        J section = capture_failed_section();
        throw std::runtime_error(section_create_failure(op, revolve, error, section));
    } catch (const std::runtime_error &err) {
        ProElementFree(&root);
        J section = capture_failed_section();
        if (section.value("available", false) && section.value("open_ends", 0) > 0) {
            throw std::runtime_error(std::string(err.what()) + ". " +
                                     section_create_failure(op, revolve, PRO_TK_NO_ERROR, section));
        }
        throw;
    }
    CK(ProElementFree(&root));
    ProFeatStatus created_status = PRO_FEAT_ACTIVE;
    {
        if (ProFeatureStatusGet(&f, &created_status) == PRO_TK_NO_ERROR &&
            created_status != PRO_FEAT_ACTIVE) {
            log("CREATED_FEATURE_STATUS=%d feature_id=%d\n", (int)created_status, f.id);
            J section = capture_failed_section();
            if (section.value("available", false) && section.value("open_ends", 0) > 0)
                throw std::runtime_error(
                    section_create_failure(op, revolve, PRO_TK_GENERAL_ERROR, section));
        }
    }
    remember(op, f);
    J details = {{"feature_id", f.id}};
    if (!cut_direction.is_null())
        details["cut_direction"] = cut_direction;
    const bool is_thin = op.contains("thin") && !op["thin"].is_null();
    if (is_thin)
        details["thin_side"] = op.value("thin_side", std::string("both"));
    if (revolve) {
        details["revolve_axis"] =
            revolve_axis_report(op, f, sketch_f, revolve_axis_id, revolve_axis_code);
        if (sketch_points_axis)
            details["sketch_points_axis_drift_mm"] = sketch_points_axis_drift_mm;
        if (op.contains("angle_clamped_from_deg") && op["angle_clamped_from_deg"].is_number())
            details["angle_clamped_from_deg"] = op["angle_clamped_from_deg"];
    } else
        details["extrude_depth"] = extrude_depth_report(f, op);
    if (is_thin) {
        const J *ax_ptr =
            (revolve && details.contains("revolve_axis")) ? &details["revolve_axis"] : nullptr;
        details["material_side_probe"] = thin_material_side_probe(f, op, revolve, ax_ptr);
    }
    if (!revolve && op.contains("scope")) {
        details["scope_applied"] = scope_applied_report(op, f, bodies_before);
        const J &applied = details["scope_applied"];
        // The receipt is evidence, not a formality: a scope the created feature
        // does not carry (unreadable element, "all bodies", or a different id)
        // must fail instead of reporting success for geometry it never scoped.
        auto sorted_ids = [](const J &arr) -> std::vector<int> {
            std::vector<int> v;
            if (arr.is_array()) {
                for (const auto &x : arr)
                    if (x.is_number_integer())
                        v.push_back(x.get<int>());
            }
            std::sort(v.begin(), v.end());
            return v;
        };
        bool resolved =
            applied["query_code"] == PRO_TK_NO_ERROR && applied["applied_body_ids"].is_array() &&
            sorted_ids(applied["applied_body_ids"]) == sorted_ids(op.at("scope").at("body_ids"));
        if (!resolved) {
            J staged = has_staged_operation_result ? staged_operation_result : J::object();
            staged["scope_applied"] = applied;
            stage_operation_result(staged);
            throw std::runtime_error(
                "F08_SCOPE_RESOLVE_FAILED: the created feature does not carry the requested "
                "scope.body_ids; see scope_applied in the operation result and "
                "creo_capabilities known_limitations.cut_scope");
        }
        const J &unchanged = applied["non_target_bodies_unchanged"];
        if (unchanged.is_boolean() && !unchanged.get<bool>()) {
            J staged = has_staged_operation_result ? staged_operation_result : J::object();
            staged["scope_applied"] = applied;
            stage_operation_result(staged);
            throw std::runtime_error(
                "F08_SCOPE_NON_TARGET_CHANGED: a body outside scope.body_ids changed; the cut "
                "touched geometry it was told to leave alone");
        }
    }
    if (cut) {
        CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
        double after_volume = volume();
        double removed = before_volume - after_volume;
        log("CUT_MATERIAL_REMOVED_MM3=%.12f\n", removed);
        double threshold = std::max(1e-9, fabs(before_volume) * 1e-12);
        if (removed <= threshold) {
            ProFeatStatus post_status = created_status;
            ProFeatureStatusGet(&f, &post_status);
            J depth_report = revolve ? J::object() : details["extrude_depth"];
            J context =
                cut_geometry_context(op, revolve, sign, before_volume, after_volume, removed,
                                     threshold, depth_report, sketch_f, applied_direction);
            context["created_feature_status"] = (int)post_status;
            context["feature_regeneration_failed"] = (post_status != PRO_FEAT_ACTIVE);
            J staged = has_staged_operation_result ? staged_operation_result : J::object();
            staged["cut_geometry_context"] = context;
            stage_operation_result(staged);
            throw std::runtime_error(cut_no_material_failure(revolve, context));
        }
        details["material_removed_mm3"] = removed;
        ProSection cut_sec = nullptr;
        if (ProFeatureSectionCopy(&sketch_f, 0, &cut_sec) == PRO_TK_NO_ERROR) {
            J sec_summary;
            try {
                sec_summary = section_profile_summary(cut_sec, "cut_success");
            } catch (...) {
                ProSectionFree(&cut_sec);
                throw;
            }
            CK(ProSectionFree(&cut_sec));
            details["solved_section_area_mm2"] =
                sec_summary.value("solved_section_area_mm2", J(nullptr));
            J compact_sec = J::object();
            for (const char *key : {"available", "b_spline_entities", "closed_contours",
                                    "open_ends", "solved_section_area_mm2"})
                if (sec_summary.contains(key))
                    compact_sec[key] = sec_summary[key];
            details["native_section"] = std::move(compact_sec);
        }
    }
    int active = active_body_count();
    if (active == 1 && !op.value("skip_empty_body_cleanup", false)) {
        // BUG-208: cleanup of an undeletable empty base body (sheetmetal
        // template) is skipped and disclosed instead of failing the feature.
        J cleanup = remove_empty_body();
        if (cleanup.contains("skipped") && cleanup["skipped"].is_array() &&
            !cleanup["skipped"].empty())
            details["empty_body_cleanup"] = cleanup;
    }
    return details;
}
