// smt_wall_bend.cpp - sheetmetal wall, bend, rip and split-area.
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

// T03/BUG-032: the first wall is one thin extrusion of one open straight line,
// converted into a native sheetmetal wall. The conversion re-drives the body from
// a single driving face, so a closed contour, an arc or a chain has no defined
// depth/thickness geometry and its depth would be silently replaced by the
// thickness (the reported closed rectangle kept one volume for depth 1 and 30).
// Reject those sections before any feature is created; the independent tool and
// execute_plan share this native path. Only real geometry counts: every section
// built by native/generic.cpp also carries the PRO_2D_COORD_SYS placement entity,
// and ProSectionEntityIdsGet lists it as an entity, so counting raw ids rejected
// every legal one-line section with "2 drawing entities (1 straight lines)".
static double first_wall_line_length(ProFeature sketch) {
    ProSection section = nullptr;
    ProError code = ProFeatureSectionCopy(&sketch, 0, &section);
    if (code)
        throw std::runtime_error("sheetmetal_wall could not read the first wall sketch section "
                                 "(code " +
                                 std::to_string(code) + ")");
    ProIntlist ids = nullptr;
    int count = 0;
    code = ProSectionEntityIdsGet(section, &ids, &count);
    std::string problem;
    if (code)
        problem = "sheetmetal_wall could not list the first wall section entities (code " +
                  std::to_string(code) + ")";
    int curves = 0, lines = 0;
    double length = 0;
    for (int index = 0; problem.empty() && index < count; index++) {
        ProBoolean construction = PRO_B_FALSE, projection = PRO_B_FALSE;
        if (!ProSectionEntityIsConstruction(section, ids[index], &construction) && construction)
            continue;
        if (!ProSectionEntityIsProjection(section, ids[index], &projection) && projection)
            continue;
        Pro2dEntdef *def = nullptr;
        if (ProSectionEntityGet(section, ids[index], &def) || !def) {
            problem = "sheetmetal_wall could not read first wall section entity " +
                      std::to_string(ids[index]);
            break;
        }
        // The section coordinate system is the sketch placement marker added by
        // the section builder, and a point is no curve: neither is first wall
        // geometry, so neither may count as a drawing entity. Every other type
        // (line, arc, circle, spline, polyline, composite curve) still counts, so
        // the "exactly one open straight line" rule keeps rejecting closed
        // contours, arcs and multi-entity chains.
        if (def->type == PRO_2D_COORD_SYS || def->type == PRO_2D_POINT)
            continue;
        if (def->type == PRO_2D_CENTER_LINE)
            continue;
        curves++;
        if (def->type != PRO_2D_LINE)
            continue;
        auto line = (Pro2dLinedef *)def;
        lines++;
        length = hypot(line->end2[0] - line->end1[0], line->end2[1] - line->end1[1]);
    }
    if (ids)
        ProArrayFree((ProArray *)&ids);
    ProSectionFree(&section);
    if (problem.empty() && (curves != 1 || lines != 1))
        problem = "sheetmetal_wall creates the first wall from exactly one open straight line; "
                  "the section has " +
                  std::to_string(curves) + " drawing entities (" + std::to_string(lines) +
                  " straight lines). Closed contours, arcs, splines and multi-entity chains are "
                  "not supported for the first wall";
    if (problem.empty() && !(length > 0))
        problem = "sheetmetal_wall requires a straight line with a nonzero length";
    if (!problem.empty())
        throw std::runtime_error(problem);
    log("SHEETMETAL_WALL_LINE_LENGTH_MM=%.12f\n", length);
    return length;
}
// BUG-090: ProSmtPartThicknessValueGet is not declared in every SDK generation
// (Creo 10 lacks it, 2026-10-29/30 external build reports). The generated
// CREO_MCP_HAS_ capability macros keep missing APIs out of the compile unit, and
// every caller here reads the part-level thickness through this one helper.
// Without the value getter the fallbacks read the same model state through the
// thickness dimension or the SMT_THICKNESS parameter that drives it
// (BUG-032/T03), so the value still comes from the model and never from the
// request. When no path can read a value the caller must treat the thickness as
// unknown: the first wall then fails explicitly and only informational fields
// may degrade to null.
bool part_thickness_read(double *mm) {
#ifdef CREO_MCP_HAS_ProSmtPartThicknessValueGet
    return ProSmtPartThicknessValueGet(ProMdlToPart(board), mm) == PRO_TK_NO_ERROR;
#else
#ifdef CREO_MCP_HAS_ProSmtPartThicknessGet
    ProDimension dimension;
    if (ProSmtPartThicknessGet(ProMdlToPart(board), &dimension) == PRO_TK_NO_ERROR &&
        ProDimensionValueGet(&dimension, mm) == PRO_TK_NO_ERROR)
        return true;
#endif
    ProModelitem owner;
    if (ProMdlToModelitem(board, &owner) != PRO_TK_NO_ERROR)
        return false;
    ProName param_name;
    wcscpy_s(param_name, L"SMT_THICKNESS");
    ProParameter param;
    if (ProParameterInit(&owner, param_name, &param) != PRO_TK_NO_ERROR)
        return false;
    ProParamvalue value = {};
    if (ProParameterValueWithUnitsGet(&param, &value, nullptr) != PRO_TK_NO_ERROR ||
        value.type != PRO_PARAM_DOUBLE)
        return false;
    *mm = value.value.d_val;
    return true;
#endif
}
void generic_sheetmetal_wall(const J &op) {
    // Preserve the editable driving sketch, then convert its thin native extrusion.
    J state = inspection();
    if (state["has_solid"].get<bool>())
        throw std::runtime_error(
            "sheetmetal_wall creates the first wall; attach later walls with sheetmetal_flange");
    double thickness = op["thickness"].get<double>();
    double depth = op["depth"].get<double>();
    double line_length = first_wall_line_length(feature(op["sketch"]));
    std::string base = "b_" + op["label"].get<std::string>().substr(0, 25);
    J extrude = {{"op", "extrude"},
                 {"label", base},
                 {"sketch", op["sketch"]},
                 {"depth", op["depth"]},
                 {"mode", "add"},
                 {"direction", op.value("direction", "positive")},
                 {"thin", op["thickness"]},
                 {"new_body", true},
                 {"skip_empty_body_cleanup", true}};
    extrude_or_revolve(extrude, false);
    state = inspection();
    int active = -1;
    for (auto item : state["bodies"])
        if (item["state"].get<int>() == PRO_BODY_STATE_ACTIVE)
            active = item["id"];
    if (active < 0)
        throw std::runtime_error("No active thin body");
    ProSelection body = selection(active, PRO_BODY);
    // The conversion re-thickens the body along the driving face normal with
    // PRO_E_STD_SMT_THICKNESS. Driving from the largest face replaced the requested
    // depth with the thickness whenever thickness > depth (185x232x1 became
    // 185x232x232 = 9957440 mm3, BUG-032), so the driving face must be normal to
    // the sheet thickness axis and let the conversion keep the thin section.
    J body_box;
    for (auto item : state["bodies"])
        if (item["id"].get<int>() == active && item.contains("bbox"))
            body_box = item["bbox"];
    if (!body_box.is_array() || body_box.size() != 2)
        throw std::runtime_error("Sheetmetal conversion needs the new wall body outline");
    V extent = {}, low = vec(body_box[0]), high = vec(body_box[1]);
    for (int i = 0; i < 3; i++)
        extent[i] = fabs(high[i] - low[i]);
    int axis = -1;
    double closest = 1e9;
    for (int i = 0; i < 3; i++) {
        double relative = fabs(extent[i] - thickness) / thickness;
        if (relative < closest) {
            closest = relative;
            axis = i;
        }
    }
    if (axis < 0 || closest > 0.02)
        throw std::runtime_error(
            "Sheetmetal conversion could not identify the sheet thickness axis of the new wall; "
            "the body extents do not contain the requested thickness " +
            std::to_string(thickness) +
            " mm, so the wall cannot keep the requested depth and thickness");
    J face;
    double best = -1;
    for (auto surf : state["surfaces"]) {
        if (!surf.contains("normal"))
            continue;
        V normal = vec(surf["normal"]);
        if (fabs(normal[axis]) < 0.999)
            continue;
        V a = vec(surf["bbox"][1]), b = vec(surf["bbox"][0]);
        if (fabs(a[axis] - b[axis]) > 1e-6)
            continue; // Only faces bounding the body on the thickness axis.
        double area = 1;
        for (int i = 0; i < 3; i++)
            if (i != axis)
                area *= fabs(a[i] - b[i]);
        if (area > best) {
            best = area;
            face = surf;
        }
    }
    if (face.is_null())
        throw std::runtime_error("Sheetmetal conversion needs a planar driving face normal to "
                                 "the sheet thickness axis");
    log("SHEETMETAL_WALL_DRIVING_FACE id=%d axis=%d normal=%.9f,%.9f,%.9f area_mm2=%.9f\n",
        face["id"].get<int>(), axis, vec(face["normal"])[0], vec(face["normal"])[1],
        vec(face["normal"])[2], best);
    ProSelection drive = selection(face["id"], PRO_SURFACE);
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_DATUM_SURF);
    integer(root, PRO_E_DTM_SRF_TYPE, PRO_DTM_SRF_AS_WALL);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op["label"]).c_str());
    ref(root, PRO_E_SMT_CONV_BODY, body);
    ref(root, PRO_E_SMT_DRV_SURF, drive);
    real(root, PRO_E_STD_SMT_THICKNESS, op["thickness"]);
    integer(root, PRO_E_STD_MATRLSIDE, 0);
    integer(root, PRO_E_STD_SMT_SWAP_DRV_SIDE, 0);
    integer(root, PRO_E_SMT_ADJACENT_RND_OPTS, PRO_SMT_ADJ_RND_RECREATE);
    integer(root, PRO_E_SMT_KEEP_NOT_CLASS_SURFS, PRO_SMT_IGNORE_NOT_CLASS_SURFS);
    ProFeature f = create(root);
    ProElementFree(&root);
    ProSelectionFree(&body);
    ProSelectionFree(&drive);
    state = inspection();
    bool native_smt = false;
    ProSolidBody *bodies = nullptr;
    CK(ProSolidBodiesCollect((ProSolid)board, &bodies));
    int count;
    CK(ProArraySizeGet((ProArray)bodies, &count));
    for (int i = 0; i < count; i++) {
        ProBoolean smt;
        if (!ProSolidBodyIsSheetmetal(&bodies[i], &smt) && smt)
            native_smt = true;
    }
    ProArrayFree((ProArray *)&bodies);
    if (!native_smt)
        throw std::runtime_error("No native sheetmetal body was produced");
    // Supported first walls keep the declared parameters: one straight line of
    // length L, thin width = thickness, extrusion depth = depth, so the wall is
    // L x thickness x depth. Anything else means the conversion traded one
    // parameter for another, which must not surface as a silent success.
    double expected = line_length * thickness * depth, measured = volume();
    log("SHEETMETAL_WALL_VOLUME line_mm=%.9f thickness_mm=%.9f depth_mm=%.9f expected_mm3=%.9f "
        "measured_mm3=%.9f\n",
        line_length, thickness, depth, expected, measured);
    if (fabs(measured - expected) > std::max(0.01, expected * 1e-3))
        throw std::runtime_error(
            "Sheetmetal wall volume " + std::to_string(measured) +
            " mm3 does not match line length x thickness x depth (" + std::to_string(expected) +
            " mm3); the native conversion changed the requested depth or thickness");
    // BUG-032/T03: the PRO_E_STD_SMT_THICKNESS element above only drives the
    // converted body geometry. The part-level sheetmetal thickness - the
    // dimension ProSmtPartThicknessGet returns and ProSmtPartThicknessValueGet
    // reads - keeps the template default (3.71 mm was read back on a 1 mm wall,
    // T11 round 6), so every downstream thickness rule computes against the
    // wrong value. Sync that dimension to the requested thickness, re-prove the
    // geometry, and fail when either side disagrees; wall_contract records what
    // the part actually reports, never a request echo.
    double part_before = 0;
    if (!part_thickness_read(&part_before))
        throw std::runtime_error(
            "sheetmetal_wall could not read the part-level sheetmetal thickness after the "
            "conversion, so the requested thickness cannot be proven to be in effect");
    log("SHEETMETAL_WALL_PART_THICKNESS before_mm=%.9f requested_mm=%.9f\n", part_before,
        thickness);
    bool synced = false;
    if (fabs(part_before - thickness) > 1e-6) {
        // BUG-032/T03 live (2026-10-30): setting the dimension returned by
        // ProSmtPartThicknessGet reports PRO_TK_NO_ERROR but has no effect - the
        // regeneration that follows recomputes the sheetmetal relations and puts the
        // template default back (3.71 mm stayed on every case). The part thickness is
        // driven by the SMT_THICKNESS parameter, so set that and keep the dimension
        // write only as a fallback for a part that does not expose the parameter.
        ProModelitem owner;
        CK(ProMdlToModelitem(board, &owner));
        ProName param_name;
        wcscpy_s(param_name, L"SMT_THICKNESS");
        ProParameter param;
        if (ProParameterInit(&owner, param_name, &param) == PRO_TK_NO_ERROR) {
            ProParamvalue value = {};
            value.type = PRO_PARAM_DOUBLE;
            value.value.d_val = thickness;
            CK(ProParameterValueWithUnitsSet(&param, &value, nullptr));
            log("SHEETMETAL_WALL_PART_THICKNESS driver=SMT_THICKNESS set_mm=%.9f\n", thickness);
        } else {
#ifdef CREO_MCP_HAS_ProSmtPartThicknessGet
            ProDimension dimension;
            CK(ProSmtPartThicknessGet(ProMdlToPart(board), &dimension));
            CK(ProDimensionValueSet(&dimension, thickness));
            log("SHEETMETAL_WALL_PART_THICKNESS driver=dimension_fallback set_mm=%.9f\n",
                thickness);
#else
            throw std::runtime_error(
                "sheetmetal_wall cannot sync the part thickness: the model exposes no "
                "SMT_THICKNESS parameter and this SDK build has no "
                "ProSmtPartThicknessGet dimension fallback");
#endif
        }
        CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
        double regenerated = volume();
        log("SHEETMETAL_WALL_PART_THICKNESS synced_mm=%.9f regenerated_mm3=%.9f\n", thickness,
            regenerated);
        if (fabs(regenerated - expected) > std::max(0.01, expected * 1e-3))
            throw std::runtime_error(
                "sheetmetal_wall part thickness sync changed the wall geometry: volume " +
                std::to_string(regenerated) +
                " mm3 no longer matches line length x thickness x depth (" +
                std::to_string(expected) + " mm3)");
        measured = regenerated;
        synced = true;
    }
    double part_after = 0;
    if (!part_thickness_read(&part_after))
        throw std::runtime_error("sheetmetal_wall could not re-read the part-level sheetmetal "
                                 "thickness after the sync");
    if (fabs(part_after - thickness) > 1e-6)
        throw std::runtime_error(
            "sheetmetal_wall left the part-level sheetmetal thickness at " +
            std::to_string(part_after) + " mm instead of the requested wall thickness " +
            std::to_string(thickness) +
            " mm; the conversion did not sync the part thickness parameter, so thickness "
            "rules must not run against this wall");
    // P08/BUG-032/FEAT-008: publish the measured frame and the measured wall
    // faces. Every value comes from the created model (the sketch's recorded
    // frame, the converted body bbox and the sheetmetal surface types); the
    // request is never echoed as evidence. A correct volume alone cannot show
    // a swapped depth/thickness pair or an unexpected wall-face orientation -
    // the 2026-10-31 feedback built a geometrically perfect 185x232x1 plate
    // whose green/white wall faces were the 185x1 rim strips.
    J frame = nullptr;
    J wall_face_ids = J::array();
    bool wall_faces_complete = true;
    V wall_center = {};
    bool wall_center_known = false;
    for (auto item : state["bodies"])
        if (item.contains("bbox") && item["bbox"].is_array() && item["bbox"].size() == 2) {
            V low = vec(item["bbox"][0]), high = vec(item["bbox"][1]);
            wall_center = scale(add(low, high), 0.5);
            wall_center_known = true;
            break;
        }
    for (auto surf : state["surfaces"]) {
        if (!surf.contains("sheetmetal_type")) {
            wall_faces_complete = false;
            continue;
        }
        int smt_type = surf["sheetmetal_type"].get<int>();
        if ((smt_type == PRO_SMT_SURF_FACE || smt_type == PRO_SMT_SURF_OFFSET) &&
            wall_face_ids.size() < 64)
            wall_face_ids.push_back(surf["id"]);
    }
    const J *sketch_record =
        op["sketch"].is_string() ? alias_entry(op["sketch"].get<std::string>()) : nullptr;
    if (sketch_record && sketch_record->contains("normal") && sketch_record->contains("origin") &&
        wall_center_known) {
        V sketch_normal = normalized(vec((*sketch_record)["normal"]));
        V sketch_origin = vec((*sketch_record)["origin"]);
        V delta = add(wall_center, scale(sketch_origin, -1));
        V depth_direction = scale(sketch_normal, dot(delta, sketch_normal) >= 0 ? 1.0 : -1.0);
        V thickness_direction = vec(face["normal"]);
        V face_origin = face.contains("origin") ? vec(face["origin"]) : wall_center;
        double material = dot(add(wall_center, scale(face_origin, -1)), thickness_direction);
        frame = {{"sketch_normal", xyz(sketch_normal.data())},
                 {"sketch_origin", xyz(sketch_origin.data())},
                 {"depth_direction", xyz(depth_direction.data())},
                 {"thickness_direction", xyz(thickness_direction.data())},
                 {"material_side",
                  material < 0 ? "opposite_thickness_direction" : "along_thickness_direction"}};
    }
    // Evidence-based, non-blocking hint: thickness >= depth is exactly the
    // signature of the historical depth/thickness swap (BUG-032 T03), but a
    // thick gauge is a legal input, so this only restates the measured axes
    // and the standard recipe - it never rejects.
    J parameter_hint = nullptr;
    if (!frame.is_null() && thickness >= depth)
        parameter_hint =
            "thickness >= depth: thickness is the sheet gauge spread centered on the sketch "
            "line and depth grows one-sided along the signed sketch normal, so a gauge larger "
            "than the depth means the wall faces (wall_face_ids) are not the largest faces. "
            "Flanges attach on those green/white wall faces. For the standard horizontal base "
            "plate recipe see examples/sheetmetal_base_yz.json. This hint does not reject the "
            "wall.";
    remember(op, f,
             {{"base_feature", base},
              {"construction", "thin_extrude_then_native_sheetmetal_conversion"},
              {"wall_contract",
               {{"line_length_mm", line_length},
                {"expected_volume_mm3", expected},
                {"measured_volume_mm3", measured},
                {"driving_face_id", face["id"]},
                {"driving_axis", axis},
                {"part_thickness_before_mm", part_before},
                {"part_thickness_mm", part_after},
                {"part_thickness_synced", synced},
                {"frame", frame},
                {"wall_face_ids", wall_face_ids},
                {"wall_face_ids_complete", wall_faces_complete},
                {"parameter_hint", parameter_hint}}}});
}
void generic_sheetmetal_unbend(const J &op) {
    bool back = op["op"] == "sheetmetal_bend_back", flat = op["op"] == "sheetmetal_flat_pattern";
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE,
            back   ? PRO_FEAT_BEND_BACK
            : flat ? PRO_FEAT_FLAT_PAT
                   : PRO_FEAT_UNBEND);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op["label"]).c_str());
    bool all = op["references"].empty();
    integer(root, back ? PRO_E_SMT_BEND_BACK_SUB_TYPE : PRO_E_SMT_UNBEND_SUB_TYPE, all ? 0 : 1);
    ProElement fixed = node(root, PRO_E_SMT_PRIMARY_FIXED_GEOM);
    ProSelection s = resolve(op["fixed_surface"]);
    ref(fixed, PRO_E_SMT_FIXED_REF, s);
    ProSelectionFree(&s);
    integer(fixed, PRO_E_SMT_FIXED_REF_SIDE, PRO_SMT_FIXED_SIDE_UNDEF);
    if (!all) {
        ProElement arr = node(root, back ? PRO_E_SMT_BBACK_REF_ARR : PRO_E_SMT_UNBEND_REF_ARR);
        for (auto reference : op["references"]) {
            ProElement item = node(arr, back ? PRO_E_SMT_BBACK_REF : PRO_E_SMT_UNBEND_REF);
            s = resolve(reference);
            ref(item, back ? PRO_E_SMT_BBACK_SINGLE_REF : PRO_E_SMT_UNBEND_SINGLE_REF, s);
            ProSelectionFree(&s);
        }
    }
    if (!back) {
        ProElement relief = node(root, PRO_E_SMT_ADD_CORNER_RELIEFS_OPTS);
        CK(ProElementBooleanSet(node(relief, PRO_E_SMT_ADD_CORNER_RELIEFS), PRO_B_FALSE));
        CK(ProElementBooleanSet(node(root, PRO_E_SMT_FLATTEN_FORM_WALLS), PRO_B_FALSE));
        CK(ProElementBooleanSet(node(root, PRO_E_SMT_FLATTEN_ALL_FORMS), PRO_B_FALSE));
        CK(ProElementBooleanSet(node(root, PRO_E_SMT_FLATTEN_PROJ_CUTS), PRO_B_FALSE));
        CK(ProElementBooleanSet(node(root, PRO_E_SMT_MERGE_SAME_SIDES), PRO_B_TRUE));
    }
    ProFeature f = create(root);
    ProElementFree(&root);
    remember(op, f);
}
// FEAT-119: the sketched bend (Creo "Bend", PRO_FEAT_BEND). The 2026-12-04 TXT
// feedback (5.1) named it as the core blocker: the arm is drawn flat and then
// bent along a line, which sheetmetal_flange cannot express because it needs a
// free edge. The bend line comes from an existing sketch feature on the wall
// face (PRO_E_SEC_USE_SKETCH), so the caller keeps this project's own sketch
// frame instead of an undocumented section frame, and the reference surface is
// resolved with the same selector contract as every other surface reference.
//
// PRO_E_SMT_BEND_FIXED_SIDE / _LOCATION / _DIRECTION are ProBendSide
// (PRO_SMT_BEND_SIDE_ONE = 0, PRO_SMT_BEND_SIDE_TWO = 1). The SDK does not say
// which physical side "one" is: it depends on the bend line's direction on the
// reference surface. The receipt therefore echoes the requested enum values
// together with the measured post-bend envelope, so a caller that needs the
// other side can see it instead of guessing.
static int bend_side_value(const std::string &name, const char *field, bool allow_both = false) {
    if (name == "one")
        return PRO_SMT_BEND_SIDE_ONE;
    if (name == "two")
        return PRO_SMT_BEND_SIDE_TWO;
    if (allow_both && name == "both")
        return PRO_SMT_BEND_BOTH_SIDES;
    throw std::runtime_error(std::string("sheetmetal_bend ") + field +
                             (allow_both ? " must be 'one', 'two' or 'both' (ProBendSide); got '"
                                         : " must be 'one' or 'two' (ProBendSide); got '") +
                             name + "'");
}
// FEAT-119: derive the bend line chain from a sketch feature.
//
// The SDK documents PRO_SMT_BEND_LINE_SKETCH with PRO_E_SEC_USE_SKETCH, but the
// 2026-12-04 live probe on Creo 10 refused that tree with
// ProFeatureWithoptionsCreate=-1 and an empty element error list for a sketch
// that was itself created on the reference face (all four side/face variants).
// The same line accepted as PRO_SMT_BEND_LINE_CURVE bends correctly, so the
// sketch route is delivered through the curve form: the sketch's own curve
// chain is read out of the feature and handed to the proven tree. A single
// composite chain wins; otherwise the sketch's plain curves are passed as the
// chain and Creo validates that they are linear.
J bend_line_curves(ProFeature sketch_f) {
    J owned = J::array();
    CK(ProFeatureGeomitemVisit(&sketch_f, PRO_CURVE, collect_geom_ids, nullptr, &owned));
    J composite = J::array(), plain = J::array();
    for (auto entry : owned) {
        const int curve_id = entry.value("id", 0);
        ProCurve curve;
        if (ProCurveInit((ProSolid)board, curve_id, &curve) != PRO_TK_NO_ERROR)
            continue;
        ProEnttype kind = (ProEnttype)0;
        if (ProCurveTypeGet(curve, &kind) != PRO_TK_NO_ERROR)
            continue;
        double length = 0.0;
        if (ProCurveLengthEval(curve, &length) == PRO_TK_NO_ERROR && length <= 1e-9)
            continue;
        J reference = {{"kind", "curve"}, {"id", curve_id}};
        if (kind == PRO_ENT_CMP_CRV)
            composite.push_back(reference);
        else
            plain.push_back(reference);
    }
    // A single line curve bends correctly; the sketch's composite curve is
    // refused by regeneration even when it is the same single line, so the
    // plain curves are the primary chain and the composite is only the
    // fallback when the sketch holds nothing else.
    if (plain.size() >= 1)
        return plain;
    if (composite.size() == 1)
        return J::array({composite[0]});
    throw std::runtime_error(
        "sheetmetal_bend sketch contains no curve that can serve as the bend line; draw one "
        "straight line in the sketch, or pass curves explicitly");
}

// Bend-end relief is shared by sheetmetal_flange and sheetmetal_bend; both use
// the same rectangular notch with an explicit blind width and depth
// (ProSmtFlangeWall.h ProBendRlfType). The definitions live here because the
// bend, declared below, is the first consumer in this translation unit.
int bend_relief_type_code(const std::string &name) {
    if (name == "none")
        return PRO_BEND_RLF_NONE;
    if (name == "rip")
        return PRO_BEND_RLF_RIP;
    if (name == "stretch")
        return PRO_BEND_RLF_STRETCH;
    if (name == "rectangular")
        return PRO_BEND_RLF_RECTANGULAR;
    if (name == "obround")
        return PRO_BEND_RLF_OBROUND;
    return -1;
}

bool bend_relief_uses_dimensions(int type_code) {
    return type_code == PRO_BEND_RLF_RECTANGULAR || type_code == PRO_BEND_RLF_OBROUND;
}

void flange_relief_side(ProElement relief, int side, int type_code, double width, double depth) {
    ProElement item = node(relief, side);
    integer(item, PRO_E_BEND_RELIEF_TYPE, type_code);
    if (!bend_relief_uses_dimensions(type_code))
        return;
    // SDK note: width and blind depth apply to rectangular and obround notches;
    // rip and stretch take no width/depth values. Depth is measured from the bend edge.
    real(item, PRO_E_BEND_RELIEF_WIDTH, width);
    integer(item, PRO_E_BEND_RELIEF_DEPTH_TYPE, PRO_BEND_RLF_DEPTH_BLIND);
    real(item, PRO_E_BEND_RELIEF_DEPTH, depth);
}

// DEV-051 T11 2026-10-30: Creo fills every relief element the tree omits with part
// defaults - the flange_expected.xml probes show PARAM (5) and all-zero values - so a
// silently reset request would leave a plain wall while the caller still reads
// "rectangular" from its own request echo. After a successful create the relief
// section is read back out of the created feature tree: values are recorded and the
// request-vs-created comparison fails the feature when the written values did not
// persist. Length type, length and angle are recorded but not asserted; leaving them
// unset is deliberate and their effective defaults remain an open live question.
J flange_relief_side_echo(ProElement relief, int side) {
    ProElement item = get_path(relief, J::array({side}));
    int type = -1, depth_type = -1, length_type = -1;
    double width = 0, depth = 0, length = 0, angle = 0;
    CK(ProElementIntegerGet(get_path(item, J::array({PRO_E_BEND_RELIEF_TYPE})), nullptr, &type));
    CK(ProElementDoubleGet(get_path(item, J::array({PRO_E_BEND_RELIEF_WIDTH})), nullptr, &width));
    CK(ProElementIntegerGet(get_path(item, J::array({PRO_E_BEND_RELIEF_DEPTH_TYPE})), nullptr,
                            &depth_type));
    CK(ProElementDoubleGet(get_path(item, J::array({PRO_E_BEND_RELIEF_DEPTH})), nullptr, &depth));
    CK(ProElementIntegerGet(get_path(item, J::array({PRO_E_BEND_RELIEF_LENGTH_TYPE})), nullptr,
                            &length_type));
    CK(ProElementDoubleGet(get_path(item, J::array({PRO_E_BEND_RELIEF_LENGTH})), nullptr, &length));
    CK(ProElementDoubleGet(get_path(item, J::array({PRO_E_BEND_RELIEF_ANGLE})), nullptr, &angle));
    return {{"type", type},      {"width_mm", width},          {"depth_type", depth_type},
            {"depth_mm", depth}, {"length_type", length_type}, {"length_mm", length},
            {"angle", angle}};
}

// Gap 5.1 (2026-12-04): a bend receipt that only echoes the request cannot
// prove where the sheet folded. Measure the material envelope with the same
// tessellated solid-union scan the inspection uses, before and after the bend,
// so the caller gets the requested post-fold assertion instead of being told to
// read it from a later inspection. A failed measurement stays explicit.
J sheetmetal_bend_envelope(ProSolid part) {
    solid_bounds::Bounds bounds;
    const auto scale = length_scale_to_mm((ProMdl)part, inspect_length_units(part));
    if (!scale.known)
        return {{"status", "unavailable"}, {"reason", "unknown_length_unit"}};
    const ProMatrix to_mm = {
        {scale.scale, 0, 0, 0}, {0, scale.scale, 0, 0}, {0, 0, scale.scale, 0}, {0, 0, 0, 1}};
    const ProError code = solid_bounds::scan_part(part, to_mm, bounds);
    if (code != PRO_TK_NO_ERROR || bounds.reason || bounds.facets <= 0)
        return {{"status", "unavailable"},
                {"reason", bounds.reason
                               ? J(bounds.reason)
                               : (code == PRO_TK_NO_ERROR ? J("no_solid") : J("scan_failed"))},
                {"query_code", static_cast<int>(code)}};
    return {
        {"status", "measured"},
        {"basis", "tessellated_solid_union"},
        {"target_chord_height_mm", solid_bounds::target_chord_mm},
        {"min", {bounds.lo[0], bounds.lo[1], bounds.lo[2]}},
        {"max", {bounds.hi[0], bounds.hi[1], bounds.hi[2]}},
        {"size",
         {bounds.hi[0] - bounds.lo[0], bounds.hi[1] - bounds.lo[1], bounds.hi[2] - bounds.lo[2]}}};
}

// MCP-P10-01 (2026-12-05): a flange on a bend line that only spans part of the
// sheet trims the adjacent material on the same side of the line instead of
// leaving it in place. Creo offers no documented "trim_adjacent=false" element,
// so the executor measures the pre/post material envelope and reports any axis
// whose span shrank by more than the bend allowance (radius + sheet thickness).
// A legitimate flange only consumes the bend zone at its attachment edge; a
// larger inward move means pre-existing material disappeared.
bool sheetmetal_body_thickness_mm(double *value) {
#if defined(CREO_MCP_HAS_ProSmtBodyThicknessValueGet) &&                                            \
    !defined(CREO_MCP_FORCE_NO_SHEETMETAL_THICKNESS_API)
    // The default body is not necessarily the sheetmetal material body: the
    // gauge call fails on it while the wall body answers. Pick the same body
    // planar_wall_bodies() trusts (one sheetmetal body with material), so the
    // flange loss threshold uses the real gauge.
    ProSolidBody *bodies = nullptr;
    if (ProSolidBodiesCollect((ProSolid)board, &bodies) != PRO_TK_NO_ERROR)
        return false;
    int count = 0;
    if (ProArraySizeGet((ProArray)bodies, &count) != PRO_TK_NO_ERROR) {
        ProArrayFree((ProArray *)&bodies);
        return false;
    }
    int material_index = -1;
    double material_size = 0.0;
    int material_count = 0;
    for (int index = 0; index < count; ++index) {
        ProBoolean sheetmetal = PRO_B_FALSE;
        if (ProSolidBodyIsSheetmetal(&bodies[index], &sheetmetal) != PRO_TK_NO_ERROR || !sheetmetal)
            continue;
        ProOutline outline = {};
        if (ProSolidBodyOutlineGet(&bodies[index], outline) != PRO_TK_NO_ERROR)
            continue;
        double size = 0.0;
        for (int axis = 0; axis < 3; ++axis)
            size += std::fabs(outline[1][axis] - outline[0][axis]);
        if (size <= 1e-9)
            continue;
        ++material_count;
        if (size > material_size) {
            material_size = size;
            material_index = index;
        }
    }
    bool known = false;
    if (material_count == 1 && material_index >= 0) {
        double thickness = 0.0;
        if (ProSmtBodyThicknessValueGet(&bodies[material_index], &thickness) == PRO_TK_NO_ERROR &&
            std::isfinite(thickness) && thickness > 0.0) {
            const auto scale =
                length_scale_to_mm((ProMdl)board, inspect_length_units((ProSolid)board));
            *value = scale.known ? thickness * scale.scale : thickness;
            known = true;
        }
    }
    ProArrayFree((ProArray *)&bodies);
    if (known)
        return true;
#endif
    // This SDK generation declares no body gauge read (planar_wall reports
    // thickness_body_code=-1), so fall back to the part's SMT_THICKNESS
    // parameter that the first wall itself drove. Only a positive finite value
    // is used; otherwise the caller keeps status=unavailable.
    ProModelitem owner;
    if (ProMdlToModelitem((ProMdl)board, &owner) == PRO_TK_NO_ERROR) {
        ProName name;
        wcscpy_s(name, L"SMT_THICKNESS");
        ProParameter parameter;
        if (ProParameterInit(&owner, name, &parameter) == PRO_TK_NO_ERROR) {
            ProParamvalue parameter_value = {};
            if (ProParameterValueWithUnitsGet(&parameter, &parameter_value, nullptr) ==
                PRO_TK_NO_ERROR) {
                double thickness = 0.0;
                if (parameter_value.type == PRO_PARAM_DOUBLE)
                    thickness = parameter_value.value.d_val;
                else if (parameter_value.type == PRO_PARAM_INTEGER)
                    thickness = static_cast<double>(parameter_value.value.i_val);
                if (std::isfinite(thickness) && thickness > 0.0) {
                    const auto scale =
                        length_scale_to_mm((ProMdl)board, inspect_length_units((ProSolid)board));
                    *value = scale.known ? thickness * scale.scale : thickness;
                    return true;
                }
            }
        }
    }
    (void)value;
    return false;
}

J flange_adjacent_material_block(const J &before, const J &after, double radius) {
    J block = {{"status", "unavailable"},
               {"basis", "tessellated_solid_union"},
               {"threshold_mm", nullptr},
               {"sheet_thickness_mm", nullptr},
               {"axes", J::array()},
               {"note",
                "compares the material envelope before and after the flange; an axis span that "
                "shrinks by more than radius + sheet thickness lost pre-existing material "
                "outside the bend zone"}};
    if (before.value("status", std::string()) != "measured" ||
        after.value("status", std::string()) != "measured") {
        block["reason"] = "envelope_unavailable";
        return block;
    }
    double thickness = 0.0;
    if (!sheetmetal_body_thickness_mm(&thickness)) {
        block["reason"] = "sheet_thickness_unavailable";
        return block;
    }
    const double threshold = radius + thickness + 0.05;
    block["threshold_mm"] = threshold;
    block["sheet_thickness_mm"] = thickness;
    const char *axes[] = {"x", "y", "z"};
    J losses = J::array();
    for (int axis = 0; axis < 3; ++axis) {
        const double before_size = before.at("size")[axis].get<double>();
        const double after_size = after.at("size")[axis].get<double>();
        const double shrink = before_size - after_size;
        if (shrink > threshold) {
            losses.push_back({{"axis", axes[axis]},
                              {"removed_span_mm", shrink},
                              {"before_min_mm", before.at("min")[axis]},
                              {"before_max_mm", before.at("max")[axis]},
                              {"after_min_mm", after.at("min")[axis]},
                              {"after_max_mm", after.at("max")[axis]}});
        }
    }
    block["axes"] = losses;
    block["status"] = losses.empty() ? "none" : "detected";
    if (!losses.empty())
        block["warning"] =
            "the flange removed material on the same side of the bend line outside the bend "
            "zone; Creo has no native trim_adjacent=false. Split the adjacent material away "
            "first (sheetmetal_split_area) or use a local sheetmetal_bend with relief.";
    return block;
}

int flange_geometry_edge_id(const J &);
void bend_height_route_to_flange(const J &op, const J &bend_curves, double angle, double radius);

// MCP-P10-02 direct fix (2026-12-05): a local bend line that lies exactly on a
// free sheet edge is geometrically a flange, not a Bend. The live matrix proved
// every Bend variant over the P10 notch either fails regeneration or folds the
// wrong region, while the flange on the same edge produces the ear. The height
// route therefore reads the one straight bend-line curve, converts its endpoints
// to millimetres and reuses the flange edge resolver (exactly one undirected
// match). It never creates a Bend first, so no unregenerated feature is left.
bool bend_line_edge_geometry(const J &curve_ref, double tolerance, J &edge_geometry,
                             std::string &problem) {
    if (!curve_ref.is_object() || !curve_ref.contains("id") ||
        !curve_ref["id"].is_number_integer()) {
        problem = "the bend line curve reference carries no integer id";
        return false;
    }
    ProGeomitem item;
    if (ProModelitemInit((ProMdl)board, curve_ref["id"].get<int>(), PRO_CURVE, &item) !=
        PRO_TK_NO_ERROR) {
        problem = "the bend line curve id does not resolve to a PRO_CURVE";
        return false;
    }
    ProGeomitemdata *data = nullptr;
    if (ProGeomitemdataGet(&item, &data) != PRO_TK_NO_ERROR || !data) {
        problem = "the bend line curve has no readable geometry data";
        return false;
    }
    Pro3dPnt start = {}, end = {};
    const ProError line_code = data->data.p_curve_data
                                   ? ProLinedataGet(data->data.p_curve_data, start, end)
                                   : PRO_TK_BAD_INPUTS;
    ProGeomitemdataFree(&data);
    if (line_code != PRO_TK_NO_ERROR) {
        problem = "the bend line is not one straight line (ProLinedataGet=" +
                  std::to_string((int)line_code) + ")";
        return false;
    }
    const auto scale = length_scale_to_mm((ProMdl)board, inspect_length_units((ProMdl)board));
    if (!scale.known) {
        problem =
            "the model length unit cannot be converted to millimetres, so the bend line cannot "
            "name a free edge";
        return false;
    }
    J endpoints = J::array(
        {J::array({start[0] * scale.scale, start[1] * scale.scale, start[2] * scale.scale}),
         J::array({end[0] * scale.scale, end[1] * scale.scale, end[2] * scale.scale})});
    edge_geometry = {
        {"kind", "edge_geometry"}, {"endpoints_mm", endpoints}, {"tolerance_mm", tolerance}};
    // Reuse the flange resolver so the same unique-match rule and the same
    // nearest-edge diagnostics apply. A throw is turned into the caller's
    // height-route message below.
    flange_geometry_edge_id(edge_geometry);
    return true;
}

J sheetmetal_bend_math_receipt(double angle_deg, double radius, double y_factor) {
    // FEAT-125 (MCP-11): Creo Y-factor relates to K-factor by Y = (pi/2) * K.
    // Bend allowance BA = theta_rad * (R + K * t); bend deduction BD = 2*(R+t)*tan(theta/2) - BA.
    constexpr double kPi = 3.14159265358979323846;
    const double k_factor = y_factor * 2.0 / kPi;
    const double theta_rad = angle_deg * kPi / 180.0;
    J math_block = {{"angle_deg", angle_deg},
                    {"radius_mm", radius},
                    {"y_factor", y_factor},
                    {"k_factor", k_factor}};
    double thickness = 0.0;
    if (sheetmetal_body_thickness_mm(&thickness) && thickness > 0.0) {
        const double ba = theta_rad * (radius + k_factor * thickness);
        const double ossb = (radius + thickness) * std::tan(theta_rad * 0.5);
        const double bd = 2.0 * ossb - ba;
        math_block["sheet_thickness_mm"] = thickness;
        math_block["bend_allowance_mm"] = ba;
        math_block["outside_setback_mm"] = ossb;
        math_block["bend_deduction_mm"] = bd;
    }
    return math_block;
}

J sheetmetal_envelope_delta(const J &before_envelope, const J &after_envelope) {
    J out = {{"before", before_envelope}, {"after", after_envelope}};
    if (before_envelope.value("status", "") == "measured" &&
        after_envelope.value("status", "") == "measured") {
        J growth = J::object();
        J grown_axes = J::array();
        J shrunk_axes = J::array();
        const char *axes[] = {"x", "y", "z"};
        double fold_vec[3] = {0.0, 0.0, 0.0};
        for (int axis = 0; axis < 3; ++axis) {
            const double dmin = after_envelope.at("min")[axis].get<double>() -
                                before_envelope.at("min")[axis].get<double>();
            const double dmax = after_envelope.at("max")[axis].get<double>() -
                                before_envelope.at("max")[axis].get<double>();
            growth[axes[axis]] = {{"min", dmin}, {"max", dmax}};
            if (dmax > 0.05) {
                grown_axes.push_back(std::string("+") + axes[axis]);
                fold_vec[axis] += dmax;
            }
            if (dmin < -0.05) {
                grown_axes.push_back(std::string("-") + axes[axis]);
                fold_vec[axis] += dmin;
            }
            if (dmax < -0.05)
                shrunk_axes.push_back(std::string("+") + axes[axis]);
            if (dmin > 0.05)
                shrunk_axes.push_back(std::string("-") + axes[axis]);
        }
        out["growth_mm"] = growth;
        out["grown_axes"] = grown_axes;
        out["shrunk_axes"] = shrunk_axes;
        const double norm = std::sqrt(fold_vec[0] * fold_vec[0] + fold_vec[1] * fold_vec[1] +
                                      fold_vec[2] * fold_vec[2]);
        if (norm > 1e-6) {
            out["fold_direction_world"] =
                J::array({fold_vec[0] / norm, fold_vec[1] / norm, fold_vec[2] / norm});
        }
    }
    return out;
}

void generic_sheetmetal_bend(const J &op) {
    // Everything is validated before a feature exists, so an unusable request
    // cannot leave a created-but-wrong bend behind.
    const bool explicit_curves = op.contains("curves") && !op.at("curves").is_null();
    if (explicit_curves) {
        if (!op.at("curves").is_array() || op.at("curves").empty())
            throw std::runtime_error(
                "sheetmetal_bend curves must be a non-empty array of curve references "
                "({kind:'curve', id:N}) forming one straight bend line");
    } else if (!op.contains("sketch") || !op.at("sketch").is_string()) {
        throw std::runtime_error(
            "sheetmetal_bend requires either curves (a curve chain bend line) or sketch "
            "(a sketch feature on the wall face containing the bend line)");
    }
    const double angle = op.at("angle_deg").get<double>();
    if (!(std::isfinite(angle) && angle > 0.0 && angle < 180.0))
        throw std::runtime_error(
            "sheetmetal_bend angle_deg must be greater than 0 and less than 180");
    const double radius = op.at("radius").get<double>();
    if (!(std::isfinite(radius) && radius > 0.0))
        throw std::runtime_error("sheetmetal_bend radius must be a number greater than 0");
    const std::string angle_type = op.value("angle_type", "external");
    if (angle_type != "internal" && angle_type != "external")
        throw std::runtime_error("sheetmetal_bend angle_type must be 'internal' or 'external'");
    const std::string radius_side = op.value("radius_side", "inside");
    if (radius_side != "inside" && radius_side != "outside")
        throw std::runtime_error("sheetmetal_bend radius_side must be 'inside' or 'outside'");
    const std::string fixed_side = op.value("fixed_side", "one");
    const std::string bend_location = op.value("bend_location", "one");
    const std::string direction = op.value("direction", "one");
    // Optional bend-end relief, same contract as sheetmetal_flange: none, rip,
    // stretch, rectangular and obround (ProSmtFlangeWall.h ProBendRlfType).
    // Everything is validated before the feature exists.
    bool relief_enabled = false, relief_side1 = false, relief_side2 = false;
    std::string relief_type = "none";
    int relief_code = PRO_BEND_RLF_NONE;
    double relief_width = 0.0, relief_depth = 0.0;
    if (op.contains("relief") && !op.at("relief").is_null()) {
        const J &relief = op.at("relief");
        relief_type = relief.value("type", "none");
        relief_code = bend_relief_type_code(relief_type);
        if (relief_code < 0)
            throw std::runtime_error(
                "sheetmetal_bend relief supports none, rip, stretch, rectangular or obround "
                "(ProBendRlfType); got " +
                relief_type);
        if (relief_code != PRO_BEND_RLF_NONE) {
            if (bend_relief_uses_dimensions(relief_code)) {
                if (!relief.contains("width") || !relief.contains("depth"))
                    throw std::runtime_error("sheetmetal_bend relief type " + relief_type +
                                             " requires width and depth in model units");
                relief_width = relief.at("width").get<double>();
                relief_depth = relief.at("depth").get<double>();
                if (!(relief_width > 0.0))
                    throw std::runtime_error(
                        "sheetmetal_bend relief width must be greater than zero");
                if (!(relief_depth >= 0.0))
                    throw std::runtime_error(
                        "sheetmetal_bend relief depth must be zero or greater");
            } else if ((relief.contains("width") && !relief.at("width").is_null()) ||
                       (relief.contains("depth") && !relief.at("depth").is_null())) {
                throw std::runtime_error("sheetmetal_bend relief type " + relief_type +
                                         " cannot carry width or depth");
            }
            const std::string ends = relief.value("ends", "both");
            if (ends == "both")
                relief_side1 = relief_side2 = true;
            else if (ends == "side1")
                relief_side1 = true;
            else if (ends == "side2")
                relief_side2 = true;
            else
                throw std::runtime_error(
                    "sheetmetal_bend relief ends must be both, side1 or side2");
            relief_enabled = true;
        }
    }

    J bend_curves = J::array();
    int sketch_feature_id = -1;
    if (explicit_curves) {
        bend_curves = op.at("curves");
    } else {
        ProFeature sketch_f = feature(op.at("sketch"));
        sketch_feature_id = sketch_f.id;
        ProFeattype sketch_type = PRO_FEAT_CURVE;
        CK(ProFeatureTypeGet(&sketch_f, &sketch_type));
        if (sketch_type != PRO_FEAT_CURVE)
            throw std::runtime_error("sheetmetal_bend sketch must name a sketch feature, not " +
                                     std::string(type_name(sketch_type)));
        // Creo 10 creates the bend but leaves it unregenerated when the bend line
        // sketch exists only in this session; the same bend on the saved and
        // reloaded sketch regenerates correctly (four live variants, including
        // both faces and a named plane). Refuse by name before any feature
        // exists so the caller gets the two-step route instead of a bare
        // regeneration failure.
        if (!op.contains("height") && created_this_job(op.at("sketch").get<std::string>()))
            throw std::runtime_error(
                "sheetmetal_bend cannot consume bend-line sketch '" +
                op.at("sketch").get<std::string>() +
                "' created in the same job: Creo 10 creates the bend but regenerates it as "
                "unregenerated while the sketch exists only in the current session. Submit the "
                "sketch in its own job, wait for it to succeed, then submit sheetmetal_bend "
                "against that saved sketch label in a second job; passing curves explicitly in "
                "the same job fails the same way.");
        bend_curves = bend_line_curves(sketch_f);
    }
    // The reference face is informational in the curve form (ProSmtBend.h Note
    // 1: PRO_E_SMT_BEND_REF_SURFACE belongs to the SKETCH / INTERNAL_LINE
    // forms). It is still validated when the caller names one, so a wrong face
    // cannot pass silently.
    int surface_id = -1;
    if (op.contains("surface") && op.at("surface").is_object()) {
        ProSelection surface = resolve(op.at("surface"));
        ProModelitem surface_item;
        CK(ProSelectionModelitemGet(surface, &surface_item));
        ProSelectionFree(&surface);
        if (surface_item.type != PRO_SURFACE)
            throw std::runtime_error(
                "sheetmetal_bend surface must resolve to a surface item; name a surface selector "
                "or an explicit {kind:'surface', id:N}");
        surface_id = surface_item.id;
    }

    // MCP-P10-02 direct fix (2026-12-05): with an explicit height the caller is
    // asking for the local free-edge fold, which Creo cannot build as a Bend.
    // Match the single straight bend-line curve to exactly one current edge and
    // delegate to the flange, so one call produces the target ear.
    if (op.contains("height") && !op.at("height").is_null()) {
        if (angle_type != "external" || radius_side != "inside")
            throw std::runtime_error(
                "sheetmetal_bend height route supports angle_type='external' and "
                "radius_side='inside' only; call sheetmetal_flange directly for another "
                "section geometry");
        if (bend_curves.size() != 1)
            throw std::runtime_error(
                "sheetmetal_bend height route requires exactly one straight bend-line curve "
                "whose endpoints match one free model edge; got " +
                std::to_string((int)bend_curves.size()) +
                " curves. Draw one line, or call sheetmetal_flange with an explicit edge.");
        bend_height_route_to_flange(op, bend_curves, angle, radius);
        return;
    }

    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_BEND);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op.at("label")).c_str());
    integer(root, PRO_E_SMT_BEND_FORM, PRO_SMT_BEND_FORM_ANGLE);
    ProElement line = node(root, PRO_E_SMT_BEND_LINE);
    integer(line, PRO_E_SMT_BEND_LINE_TYPE, PRO_SMT_BEND_LINE_CURVE);
    ProElement bend_curve = node(line, PRO_E_SMT_BEND_CURVE);
    curve_collection(node(bend_curve, PRO_E_STD_CURVE_COLLECTION_APPL), bend_curves);
    integer(bend_curve, PRO_E_SMT_BEND_CURVE_USE_OFFSET, PRO_B_FALSE);
    integer(root, PRO_E_SMT_BEND_FIXED_SIDE, bend_side_value(fixed_side, "fixed_side"));
    integer(root, PRO_E_SMT_BEND_LOCATION, bend_side_value(bend_location, "bend_location", true));
    integer(root, PRO_E_SMT_BEND_DIRECTION, bend_side_value(direction, "direction"));
    ProElement bend_angle = node(root, PRO_E_SMT_BEND_ANGLE);
    integer(bend_angle, PRO_E_SMT_BEND_ANGLE_TYPE,
            angle_type == "internal" ? PRO_SMT_BEND_ANGLE_INTERNAL : PRO_SMT_BEND_ANGLE_EXTERNAL);
    real(bend_angle, PRO_E_SMT_BEND_ANGLE_VALUE, angle);
    ProElement fillets = node(root, PRO_E_SMT_FILLETS);
    integer(fillets, PRO_E_SMT_FILLETS_SIDE,
            radius_side == "outside" ? PRO_BEND_RAD_OUTSIDE : PRO_BEND_RAD_INSIDE);
    real(fillets, PRO_E_SMT_FILLETS_VALUE, radius);
    if (relief_enabled) {
        ProElement relief = node(root, PRO_E_SMT_BEND_RELIEF);
        flange_relief_side(relief, PRO_E_SMT_BEND_RELIEF_SIDE1,
                           relief_side1 ? relief_code : PRO_BEND_RLF_NONE, relief_width,
                           relief_depth);
        flange_relief_side(relief, PRO_E_SMT_BEND_RELIEF_SIDE2,
                           relief_side2 ? relief_code : PRO_BEND_RLF_NONE, relief_width,
                           relief_depth);
    }
    ProElement dev = node(root, PRO_E_SMT_DEV_LEN_CALCULATION);
    integer(dev, PRO_E_SMT_DEV_LEN_SOURCE, PRO_DVL_SRC_FEAT_YF_ONLY);
    // 2026-12-04 P08 probe: writing only the Y-factor VALUE left Creo at
    // PRO_FACTOR_NOT_DEFINED, so the bend used no developed-length allowance
    // (the ear came out 3.14 mm = the R1/t2 allowance too long). The factor
    // TYPE is mandatory beside the value (ProSmtFlangeWall.h ProDvlLenFactor).
    ProElement y_factor = node(dev, PRO_E_SMT_DEV_LEN_Y_FACTOR);
    integer(y_factor, PRO_E_SMT_DEV_LEN_Y_FACTOR_TYPE, PRO_FACTOR_Y);
    real(y_factor, PRO_E_SMT_DEV_LEN_Y_FACTOR_VALUE, op.value("y_factor", 0.5));
    log("BEND_REQUEST line=curve explicit_curves=%d curve_count=%d surface_id=%d fixed_side=%s "
        "location=%s direction=%s angle=%.6f type=%s radius=%.6f radius_side=%s\n",
        explicit_curves ? 1 : 0, (int)bend_curves.size(), surface_id, fixed_side.c_str(),
        bend_location.c_str(), direction.c_str(), angle, angle_type.c_str(), radius,
        radius_side.c_str());
    const J before_envelope = sheetmetal_bend_envelope((ProSolid)board);
    ProFeature f = create(root);
    const ProError regen_code = ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS);
    ProElementFree(&root);
    // MCP-P10-02 (2026-12-05): a Bend created on a local line whose sheet is
    // still connected around both line ends regenerates as unregenerated. The
    // shared health check only names the status, so diagnose it here while the
    // feature and the pre-bend envelope still exist and publish the actionable
    // cause instead of leaving the caller with "unregenerated".
    if (regen_code != PRO_TK_NO_ERROR || !feature_is_healthy_active(&f)) {
        ProFeatStatus status = PRO_FEAT_INVALID;
        const ProError status_code = ProFeatureStatusGet(&f, &status);
        J diag = {
            {"failure_reason",
             regen_code != PRO_TK_NO_ERROR ? "bend_regeneration_failed" : "bend_unregenerated"},
            {"regeneration_query_code", (int)regen_code},
            {"feature_status", (int)status},
            {"feature_status_name", status == PRO_FEAT_UNREGENERATED ? "unregenerated" : "other"},
            {"status_query_code", (int)status_code},
            {"bend_line_curve_count", (int)bend_curves.size()},
            {"angle_deg", angle},
            {"radius_mm", radius},
            {"fixed_side", fixed_side},
            {"bend_location", bend_location},
            {"direction", direction},
            {"before_envelope", before_envelope},
            {"explanation",
             "Creo created the Bend feature but could not regenerate it. A local bend "
             "line only folds when the sheet is separated along the line: material "
             "remaining connected around both line ends keeps the bend unregenerated. "
             "Add a through relief/closed cutout at the line ends (or enclose the line "
             "in a sheetmetal_split_area), widen the bend line to a free edge, or use "
             "sheetmetal_flange on a free edge."}};
        if (sketch_feature_id >= 0) {
            diag["sketch"] = op.at("sketch");
            diag["sketch_feature_id"] = sketch_feature_id;
        }
        stage_operation_result({{"bend_failure", diag}});
        throw std::runtime_error(
            "sheetmetal_bend created Bend feature #" + std::to_string(f.id) + " ('" +
            op.at("label").get<std::string>() +
            "') but regeneration left it unregenerated (feature_status=" +
            std::to_string((int)status) +
            ", regeneration_query_code=" + std::to_string((int)regen_code) +
            "). A local bend line needs the sheet separated at both line ends: add a through "
            "relief or closed cutout crossing the line ends (or enclose the line in a "
            "sheetmetal_split_area), widen the line to a free edge, or use sheetmetal_flange "
            "on a free edge; evidence is in operations[" +
            std::to_string(operation_position) + "].bend_failure");
    }
    // Creo fills omitted relief elements with part defaults, so a requested notch
    // is read back from the created feature and the written type/width/depth must
    // persist; a silent reset is a failure, not a success with a stale echo.
    J relief_receipt = nullptr;
    if (relief_enabled) {
        ProElement tree = nullptr;
        if (ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &tree) !=
            PRO_TK_NO_ERROR)
            throw std::runtime_error(
                "sheetmetal_bend relief could not be read back from the created feature; the "
                "bend was rolled back instead of reporting an unverified notch");
        ProElement relief_node = get_path(tree, J::array({PRO_E_SMT_BEND_RELIEF}));
        J sides = J::array();
        for (int index = 0; index < 2; ++index) {
            const bool enabled = index ? relief_side2 : relief_side1;
            const int side_id = index ? PRO_E_SMT_BEND_RELIEF_SIDE2 : PRO_E_SMT_BEND_RELIEF_SIDE1;
            J echo = flange_relief_side_echo(relief_node, side_id);
            const int expected_type = enabled ? relief_code : PRO_BEND_RLF_NONE;
            bool persisted = echo.at("type").get<int>() == expected_type;
            if (enabled && bend_relief_uses_dimensions(relief_code))
                persisted = persisted &&
                            echo.at("depth_type").get<int>() == PRO_BEND_RLF_DEPTH_BLIND &&
                            fabs(echo.at("width_mm").get<double>() - relief_width) <= 1e-6 &&
                            fabs(echo.at("depth_mm").get<double>() - relief_depth) <= 1e-6;
            if (!persisted) {
                ProElementFree(&tree);
                throw std::runtime_error(
                    "sheetmetal_bend relief did not persist into the created feature (" +
                    std::string(index ? "side2" : "side1") + "): " + echo.dump() + "; requested " +
                    relief_type + " width=" + std::to_string(relief_width) +
                    " depth=" + std::to_string(relief_depth));
            }
            echo["side"] = index ? "side2" : "side1";
            sides.push_back(echo);
        }
        ProElementFree(&tree);
        relief_receipt = {{"type", relief_type}, {"sides", sides}};
        if (bend_relief_uses_dimensions(relief_code)) {
            relief_receipt["width_mm"] = relief_width;
            relief_receipt["depth_type"] = "blind";
            relief_receipt["depth_mm"] = relief_depth;
        }
    }
    const J after_envelope = sheetmetal_bend_envelope((ProSolid)board);
    J envelope = sheetmetal_envelope_delta(before_envelope, after_envelope);
    const J bend_math = sheetmetal_bend_math_receipt(angle, radius, op.value("y_factor", 0.5));
    const bool dry_run = op.value("dry_run", false);
    if (dry_run) {
        log("BEND_DRY_RUN deleting temporary bend feature_id=%d\n", f.id);
        delete_feature_quiet(f.id);
        ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS);
    }
    J bend_effect = {{"before_bbox_mm", before_envelope},
                     {"after_bbox_mm", after_envelope},
                     {"growth_mm", envelope.value("growth_mm", J::object())},
                     {"grown_axes", envelope.value("grown_axes", J::array())},
                     {"shrunk_axes", envelope.value("shrunk_axes", J::array())}};
    if (envelope.contains("fold_direction_world"))
        bend_effect["fold_direction_world"] = envelope.at("fold_direction_world");
    J bend_receipt = {{"bend_line_type", "curve"},
                      {"curves", bend_curves},
                      {"fixed_side", fixed_side},
                      {"bend_location", bend_location},
                      {"direction", direction},
                      {"angle_deg", angle},
                      {"angle_type", angle_type},
                      {"radius_mm", radius},
                      {"radius_side", radius_side},
                      {"dry_run", dry_run},
                      {"envelope", envelope},
                      {"bend_effect", bend_effect},
                      {"bend_allowance", bend_math},
                      {"side_semantics",
                       "fixed_side / bend_location / direction are the native ProBendSide enum; "
                       "compare bend_effect.fold_direction_world and envelope.growth_mm with the "
                       "intended fold, or probe with dry_run=true before committing"}};
    if (bend_math.contains("bend_allowance_mm")) {
        bend_receipt["bend_allowance_mm"] = bend_math.at("bend_allowance_mm");
        bend_receipt["bend_deduction_mm"] = bend_math.at("bend_deduction_mm");
        bend_receipt["k_factor"] = bend_math.at("k_factor");
    }
    if (dry_run)
        bend_receipt["feature_deleted_after_probe"] = true;
    if (sketch_feature_id >= 0) {
        bend_receipt["sketch"] = op.at("sketch");
        bend_receipt["sketch_feature_id"] = sketch_feature_id;
        bend_receipt["curves_derived_from_sketch"] = true;
    }
    if (surface_id >= 0)
        bend_receipt["surface_id"] = surface_id;
    if (!relief_receipt.is_null())
        bend_receipt["relief"] = relief_receipt;
    if (!dry_run)
        remember(op, f, {{"bend", bend_receipt}});
    stage_operation_result({{"op", "sheetmetal_bend"}, {"bend", bend_receipt}});
}
// FEAT-119 (gap 5.1): the regular rip (Creo Sheetmetal "Regular Rip",
// PRO_FEAT_RIP + PRO_SMT_RIP_REGULAR). The sketched bend delivered above folds
// every connected side of its line; the 2026-12-04 P08 rebuild needs a local
// fold, so the sheet has to be torn along a sketch section first. The documented
// tree (ProSmtRegularRip.h) is a section reference, the projection normal
// (ProSmtCutNormDir), the projection side (ProSmtProjDir) and the material
// direction (ProSketchRipMatSide), plus one selected body. The section is a
// saved sketch feature because a same-job section regenerates unregenerated in
// Creo 10 (the bend hit the same boundary), so it is refused by name first.
void generic_sheetmetal_rip(const J &op) {
    if (!op.contains("sketch") || !op.at("sketch").is_string())
        throw std::runtime_error(
            "sheetmetal_rip requires sketch (a saved rip-line sketch feature)");
    const std::string normal_dir = op.value("normal_dir", "green");
    if (normal_dir != "green" && normal_dir != "white")
        throw std::runtime_error("sheetmetal_rip normal_dir must be 'green' (driven surface) or "
                                 "'white' (offset surface); got '" +
                                 normal_dir + "'");
    const std::string projection = op.value("projection", "one");
    if (projection != "one" && projection != "two")
        throw std::runtime_error(
            "sheetmetal_rip projection must be 'one' or 'two' (ProSmtProjDir); 'both' is "
            "refused because the 2026-12-04 Creo 10 probe created the rip but regenerated it "
            "unregenerated (status 6), while 'one' regenerated on the same section; got '" +
            projection + "'");
    const std::string material_side = op.value("material_side", "one");
    if (material_side != "one" && material_side != "two")
        throw std::runtime_error(
            "sheetmetal_rip material_side must be 'one' or 'two' (ProSketchRipMatSide); got '" +
            material_side + "'");
    ProFeature sketch_f = feature(op.at("sketch"));
    ProFeattype sketch_type = PRO_FEAT_CURVE;
    CK(ProFeatureTypeGet(&sketch_f, &sketch_type));
    if (sketch_type != PRO_FEAT_CURVE)
        throw std::runtime_error("sheetmetal_rip sketch must name a sketch feature, not " +
                                 std::string(type_name(sketch_type)));
    if (created_this_job(op.at("sketch").get<std::string>()))
        throw std::runtime_error(
            "sheetmetal_rip cannot consume rip-line sketch '" + op.at("sketch").get<std::string>() +
            "' created in the same job: Creo 10 creates the rip but regenerates it as "
            "unregenerated while the section exists only in the current session. Submit the "
            "sketch in its own job, wait for it to succeed, then submit sheetmetal_rip against "
            "that saved sketch label in a second job.");
    // The element tree needs exactly one selected body (ProSmtSplitArea.h note
    // 6). Omitted, the resolver picks the current default body; an explicit
    // reference is validated to be a body before a feature exists.
    ProSelection body_sel = op.contains("body") && op.at("body").is_object()
                                ? resolve(op.at("body"))
                                : resolve({{"kind", "body"}});
    ProModelitem body_item;
    CK(ProSelectionModelitemGet(body_sel, &body_item));
    if (body_item.type != PRO_BODY) {
        ProSelectionFree(&body_sel);
        throw std::runtime_error("sheetmetal_rip body must resolve to a body item, not " +
                                 std::string(type_name(body_item.type)));
    }
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_RIP);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op.at("label")).c_str());
    integer(root, PRO_E_SMT_RIP_TYPE, PRO_SMT_RIP_REGULAR);
    ProSelection sketch_sel = selection(sketch_f.id, PRO_FEATURE);
    ref(node(root, PRO_E_STD_SECTION), PRO_E_SEC_USE_SKETCH, sketch_sel);
    ProSelectionFree(&sketch_sel);
    integer(root, PRO_E_SMT_CUT_NORMAL_DIR,
            normal_dir == "white" ? PRO_SMT_CUT_DRVSIDE_WHITE : PRO_SMT_CUT_DRVSIDE_GREEN);
    integer(root, PRO_E_SMT_PROJ_DIR,
            projection == "two" ? PRO_SMT_PROJ_DIR_TWO : PRO_SMT_PROJ_DIR_ONE);
    integer(root, PRO_E_STD_MATRLSIDE,
            material_side == "one" ? PRO_SKETCHRIP_MATSIDE_ONE : PRO_SKETCHRIP_MATSIDE_TWO);
    ProElement body_element = node(root, PRO_E_BODY);
    integer(body_element, PRO_E_BODY_USE, PRO_BODY_USE_SELECTED);
    ref(body_element, PRO_E_BODY_SELECT, body_sel);
    const int body_id = body_item.id;
    ProSelectionFree(&body_sel);
    log("RIP_REQUEST sketch=%s sketch_id=%d normal=%s projection=%s material_side=%s body=%d\n",
        op.at("sketch").get<std::string>().c_str(), sketch_f.id, normal_dir.c_str(),
        projection.c_str(), material_side.c_str(), body_id);
    ProFeature f = create(root);
    CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
    ProElementFree(&root);
    // A rip removes no material, so the receipt states that explicitly instead
    // of publishing a geometry delta that would read like a cut.
    J rip_receipt = {{"rip_type", "regular"},
                     {"sketch", op.at("sketch")},
                     {"sketch_feature_id", sketch_f.id},
                     {"normal_dir", normal_dir},
                     {"projection", projection},
                     {"material_side", material_side},
                     {"body_id", body_id},
                     {"material_removed", false},
                     {"note",
                      "a regular rip tears the sheet along the section without removing "
                      "material; the section must reach a sheet edge at both ends, and a bend "
                      "submitted on the torn line regenerates unregenerated (the tear removes "
                      "the material the bend needs), so a rip is relief rather than a local-bend "
                      "precursor"}};
    remember(op, f, {{"rip", rip_receipt}});
    stage_operation_result({{"op", "sheetmetal_rip"}, {"rip", rip_receipt}});
}

// FEAT-119 (gap 5.1, local bend): sheet metal split area (Creo "Split Area",
// PRO_FEAT_DEFORM_AREA). The regular rip above must reach a sheet edge at both
// ends, so it cannot isolate an interior tab; the split area is the documented
// route that divides one wall into separate areas (ProSmtSplitArea.h) and is
// the remaining candidate for a local bend. The tree takes a saved sketch
// section, the projection normal (ProSmtCutNormDir), the projection side
// (ProSmtProjDir one/two/both), the area direction (ProSplitAreaMatSide one/two)
// and exactly one selected body. It is validated before any feature exists.
void generic_sheetmetal_split_area(const J &op) {
    if (!op.contains("sketch") || !op.at("sketch").is_string())
        throw std::runtime_error(
            "sheetmetal_split_area requires sketch (a saved split-area sketch feature)");
    const std::string normal_dir = op.value("normal_dir", "green");
    if (normal_dir != "green" && normal_dir != "white")
        throw std::runtime_error(
            "sheetmetal_split_area normal_dir must be 'green' (driven surface) or 'white' "
            "(offset surface); got '" +
            normal_dir + "'");
    const std::string projection = op.value("projection", "both");
    if (projection != "one" && projection != "two" && projection != "both")
        throw std::runtime_error(
            "sheetmetal_split_area projection must be 'one', 'two' or 'both' (ProSmtProjDir); "
            "got '" +
            projection + "'");
    const std::string material_side = op.value("material_side", "one");
    if (material_side != "one" && material_side != "two")
        throw std::runtime_error("sheetmetal_split_area material_side must be 'one' or 'two' "
                                 "(ProSplitAreaMatSide); got '" +
                                 material_side + "'");
    ProFeature sketch_f = feature(op.at("sketch"));
    ProFeattype sketch_type = PRO_FEAT_CURVE;
    CK(ProFeatureTypeGet(&sketch_f, &sketch_type));
    if (sketch_type != PRO_FEAT_CURVE)
        throw std::runtime_error("sheetmetal_split_area sketch must name a sketch feature, not " +
                                 std::string(type_name(sketch_type)));
    if (created_this_job(op.at("sketch").get<std::string>()))
        throw std::runtime_error(
            "sheetmetal_split_area cannot consume split-area sketch '" +
            op.at("sketch").get<std::string>() +
            "' created in the same job: Creo 10 regenerates a same-job section as unregenerated. "
            "Submit the sketch in its own job, wait for it to succeed, then submit "
            "sheetmetal_split_area against that saved sketch label in a second job.");
    ProSelection body_sel = op.contains("body") && op.at("body").is_object()
                                ? resolve(op.at("body"))
                                : resolve({{"kind", "body"}});
    ProModelitem body_item;
    CK(ProSelectionModelitemGet(body_sel, &body_item));
    if (body_item.type != PRO_BODY) {
        ProSelectionFree(&body_sel);
        throw std::runtime_error("sheetmetal_split_area body must resolve to a body item, not " +
                                 std::string(type_name(body_item.type)));
    }
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_DEFORM_AREA);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op.at("label")).c_str());
    ProSelection sketch_sel = selection(sketch_f.id, PRO_FEATURE);
    ref(node(root, PRO_E_STD_SECTION), PRO_E_SEC_USE_SKETCH, sketch_sel);
    ProSelectionFree(&sketch_sel);
    integer(root, PRO_E_SMT_CUT_NORMAL_DIR,
            normal_dir == "white" ? PRO_SMT_CUT_DRVSIDE_WHITE : PRO_SMT_CUT_DRVSIDE_GREEN);
    integer(root, PRO_E_SMT_PROJ_DIR,
            projection == "one"   ? PRO_SMT_PROJ_DIR_ONE
            : projection == "two" ? PRO_SMT_PROJ_DIR_TWO
                                  : PRO_SMT_PROJ_DIR_BOTH);
    integer(root, PRO_E_STD_MATRLSIDE,
            material_side == "one" ? PRO_SPLITAREA_MATSIDE_ONE : PRO_SPLITAREA_MATSIDE_TWO);
    ProElement body_element = node(root, PRO_E_BODY);
    integer(body_element, PRO_E_BODY_USE, PRO_BODY_USE_SELECTED);
    ref(body_element, PRO_E_BODY_SELECT, body_sel);
    const int body_id = body_item.id;
    ProSelectionFree(&body_sel);
    log("SPLIT_AREA_REQUEST sketch=%s sketch_id=%d normal=%s projection=%s material_side=%s "
        "body=%d\n",
        op.at("sketch").get<std::string>().c_str(), sketch_f.id, normal_dir.c_str(),
        projection.c_str(), material_side.c_str(), body_id);
    ProFeature f = create(root);
    CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
    ProElementFree(&root);
    J receipt = {{"area_type", "split"},
                 {"sketch", op.at("sketch")},
                 {"sketch_feature_id", sketch_f.id},
                 {"normal_dir", normal_dir},
                 {"projection", projection},
                 {"material_side", material_side},
                 {"body_id", body_id},
                 {"material_removed", false},
                 {"note",
                  "a split area divides the wall's deform areas without removing material; a "
                  "bend submitted after it is the test of whether the fold became local"}};
    remember(op, f, {{"split_area", receipt}});
    stage_operation_result({{"op", "sheetmetal_split_area"}, {"split_area", receipt}});
}
