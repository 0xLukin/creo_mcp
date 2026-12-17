// generic_dispatch.cpp - DEV-004 P3: one domain of the generic job.
// The split of generic.cpp; shared symbols live in generic_internal.h.
#include "pch.h"
#include "generic_api.h"
#include "generic_internal.h"
#include "appearance.h"
#include "surface_loft_panel.h"
#include "panel_references_sdk.h"
#include "panel_selection_state.h"
#include "loft_precheck_sdk.h"
#include "quilt_query.h"
#include "panel_run.h"
#include "planar_wall.h"

extern void generic_traj_rib(const J &op);
extern J generic_helical_sweep(const J &op);
extern J generic_var_section_sweep(const J &op);

static void execute_operation_body(const J &op) {
    std::string kind = op.at("op");
    J details = J::object();
    staged_operation_result = J::object();
    has_staged_operation_result = false;
    // FEAT-051: round/chamfer/draft carry per-operation material evidence. The
    // quilt round is included so a surface-only result reports
    // material_measurement=not_applicable instead of omitting the field.
    // BUG-153/183: a cut publishes the same before/after/delta triple as an
    // additive feature (its material_removed_mm3 already came from those two
    // volume probes) so a through_all cut is auditable from the receipt alone.
    const std::string default_sweep_mode = (kind == "var_section_sweep") ? "surface" : "add";
    const bool additive_op =
        (kind == "extrude" || kind == "revolve" || kind == "sweep" || kind == "loft" ||
         kind == "helical_sweep" || kind == "var_section_sweep") &&
        op.value("mode", default_sweep_mode) == "add";
    const bool cut_op =
        (kind == "extrude" || kind == "revolve" || kind == "sweep" || kind == "loft" ||
         kind == "helical_sweep" || kind == "var_section_sweep") &&
        op.value("mode", default_sweep_mode) == "cut";
    const bool round_dry_run = (kind == "round" || kind == "chamfer") && op.value("dry_run", false);
    const bool material_op =
        !round_dry_run && (additive_op || cut_op || kind == "round" || kind == "chamfer" ||
                           kind == "draft" || kind == "surface_round" || kind == "axis_pattern" ||
                           kind == "linear_pattern" || kind == "curve_pattern");
    const bool had_solid = additive_op && model_has_solid();
    material_probe_active = material_op;
    material_probe_before = VolumeProbe{};
    if (material_op)
        material_probe_before = probe_volume();
    log("PHASE=%s%s%s\n", kind.c_str(), op.contains("label") ? ":" : "",
        op.value("label", "").c_str());
    if (kind == "sketch" || kind == "airfoil_sketch")
        details = sketch(op);
    else if (kind == "update_sketch_geometry" || kind == "update_airfoil")
        generic_sketch_edit(op);
    else if (kind == "feature_group")
        generic_group(op);
    else if (kind == "reorder_features")
        generic_reorder(op);
    else if (kind == "feature_state")
        details = generic_feature_state(op);
    else if (kind == "axis_pattern")
        generic_axis_pattern(op);
    else if (kind == "linear_pattern")
        generic_linear_pattern(op);
    else if (kind == "curve_pattern")
        generic_curve_pattern(op);
    else if (kind == "geometry_transform")
        generic_transform(op);
    else if (kind == "set_geometry_transform")
        generic_transform_update(op);
    else if (kind == "extrude" || kind == "revolve")
        details = extrude_or_revolve(op, kind == "revolve");
    else if (kind == "hole")
        details = generic_hole(op);
    else if (kind == "cosmetic_thread")
        details = generic_cosmetic_thread(op);
    else if (kind == "set_material")
        details = generic_set_material(op);
    else if (kind == "check_interference")
        details = generic_check_interference(op);
    else if (kind == "round" || kind == "chamfer")
        details = generic_round(op, kind == "chamfer");
    else if (kind == "shell")
        details = generic_shell(op);
    else if (kind == "dimension_pattern")
        generic_pattern(op);
    else if (kind == "mirror")
        details = generic_mirror(op);
    else if (kind == "draft")
        details = generic_draft(op);
    else if (kind == "sweep")
        details = generic_sweep(op);
    else if (kind == "helical_sweep")
        details = generic_helical_sweep(op);
    else if (kind == "var_section_sweep")
        details = generic_var_section_sweep(op);
    else if (kind == "loft")
        details = generic_loft(op);
    else if (kind == "udf_inspect" || kind == "udf_create")
        generic_udf(op);
    else if (kind == "datum_csys")
        generic_csys(op);
    else if (kind == "datum_points")
        generic_points(op);
    else if (kind == "surface_fill")
        generic_fill(op);
    else if (kind == "thicken" || kind == "surface_thicken" || kind == "solidify")
        generic_surface_solid(op);
    else if (kind == "redefine_solidify_body")
        // FEAT-070: rebuild an invalid body reference on an existing
        // solidify/patch feature; returns a repair receipt as details.
        details = generic_redefine_solidify_body(op);
    else if (kind == "surface_offset")
        generic_surface_offset(op);
    else if (kind == "surface_trim")
        generic_surface_trim(op);
    else if (kind == "surface_loft" || kind == "boundary_blend") {
        // BUG-120/D1: creation_route names the backend. An explicit panel request
        // never falls back to the element tree, because only the panel route is
        // expected to complete on a host whose kernel refuses the tree readback.
        std::string route = "element_tree";
        auto route_it = op.find("creation_route");
        if (route_it != op.end() && route_it->is_string())
            route = route_it->get<std::string>();
        // Only an absent field falls back to the element tree. An unrecognised
        // route is refused, because silently building the tree is exactly the
        // fallback BUG-120 rules out.
        if (route == "element_tree")
            generic_surface_loft(op);
        else if (route == "resident_panel")
            generic_surface_loft_panel(op);
        else
            throw std::runtime_error(
                "SURFACE_LOFT_UNKNOWN_ROUTE: creation_route must be element_tree or "
                "resident_panel; no feature was created and the request was not retried on "
                "another route.");
    } else if (kind == "surface_boundary_fill")
        generic_surface_boundary_fill(op);
    else if (kind == "surface_round")
        generic_surface_round(op);
    else if (kind == "surface_group_measure")
        generic_surface_group_measure(op);
    else if (kind == "surface_curvature")
        generic_surface_curvature(op);
    else if (kind == "surface_quality_inspect")
        generic_surface_quality_inspect(op);
    else if (kind == "quilt_merge")
        generic_quilt_merge(op);
    else if (kind == "project_curve")
        generic_project_curve(op);
    else if (kind == "curve_from_points")
        generic_curve_from_points(op);
    else if (kind == "curve_two_projections")
        generic_curve_two_projections(op);
    else if (kind == "curve_from_surface_uv")
        generic_curve_from_surface_uv(op);
    else if (kind == "import_geometry")
        generic_import_geometry(op);
    else if (kind == "boolean_bodies")
        generic_boolean(op);
    else if (kind == "rib")
        generic_rib(op);
    else if (kind == "traj_rib")
        generic_traj_rib(op);
    else if (kind == "sheetmetal_wall")
        generic_sheetmetal_wall(op);
    else if (kind == "sheetmetal_planar_wall")
        generic_sheetmetal_planar_wall(op);
    else if (kind == "sheetmetal_attached_wall")
        generic_sheetmetal_attached_wall(op);
    else if (kind == "resize_sheetmetal_planar_wall")
        generic_resize_sheetmetal_planar_wall(op);
    else if (kind == "sheetmetal_base_flange")
        generic_sheetmetal_base_flange(op);
    else if (kind == "sheetmetal_flange" || kind == "sheetmetal_flange_profile")
        generic_sheetmetal_flange(op);
    else if (kind == "sheetmetal_corner_relief")
        generic_sheetmetal_corner_relief(op);
    else if (kind == "sheetmetal_quilt_form")
        generic_sheetmetal_quilt_form(op);
    else if (kind == "sheetmetal_unbend" || kind == "sheetmetal_flat_pattern" ||
             kind == "sheetmetal_bend_back")
        generic_sheetmetal_unbend(op);
    else if (kind == "sheetmetal_bend")
        generic_sheetmetal_bend(op);
    else if (kind == "sheetmetal_rip")
        generic_sheetmetal_rip(op);
    else if (kind == "sheetmetal_split_area")
        generic_sheetmetal_split_area(op);
    else if (kind == "assemble_component")
        assemble_component(op);
    else if (kind == "component_placement" || kind == "component_constraints" ||
             kind == "remove_component")
        modify_component(op);
    else if (kind == "recolor_assembly")
        recolor_assembly(op);
    else if (kind == "recolor_part")
        recolor_part(op);
    else if (kind == "datum_plane") {
        const J &plane_reference = op.at("reference");
        std::string plane_ref_kind = plane_reference.is_object() &&
                                             plane_reference.contains("kind") &&
                                             plane_reference["kind"].is_string()
                                         ? plane_reference["kind"].get<std::string>()
                                         : std::string();
        // FEAT-053 backstops; the Python contract rejects these first. The
        // external 0.10.0 spellings must be converted to the explicit form
        // instead of being forwarded to the executor.
        if (plane_reference.is_object() && plane_reference.contains("thru_points"))
            throw std::runtime_error(
                "datum_plane three-point references require the explicit form "
                "{kind:'through_points',points:[label_a,label_b,label_c]}; the external "
                "{thru_points:[...]} spelling is rejected and must be converted first");
        if (plane_ref_kind == "datum_point_feature")
            throw std::runtime_error(
                "{kind:'datum_point_feature',label:...} is the executor-internal point "
                "selection, not a datum_plane reference; convert it to "
                "{kind:'through_points',points:[label_a,label_b,label_c]}");
        if (plane_ref_kind == "through_points") {
            details = through_points_plane(op);
        } else {
            double angle = op.value("angle", 0.0);
            // BUG-094 backstops; the Python PlaneOp contract rejects these first.
            if (op.contains("angle") && fabs(op.value("offset", 0.0)) > 1e-9)
                throw std::runtime_error(
                    "datum_plane cannot combine an explicit angle with a nonzero offset; the "
                    "angled constraint silently drops the offset. Submit two explicit "
                    "datum_plane operations instead");
            if (op.contains("angle")) {
                const J axis_ref = op.value("axis", J());
                std::string axis_kind = axis_ref.is_object() && axis_ref.contains("kind") &&
                                                axis_ref["kind"].is_string()
                                            ? axis_ref["kind"].get<std::string>()
                                            : std::string();
                if (axis_kind != "axis" && axis_kind != "datum_axis_feature")
                    throw std::runtime_error(
                        "An angled datum_plane requires axis {kind:'axis',id:N} or "
                        "{kind:'datum_axis_feature',label:'...'}; rejected: " +
                        (axis_kind.empty() ? std::string("(missing kind)") : axis_kind));
            }
            J axis = op.value("axis", J());
            bool requested_flip = op.value("flip", false);
            bool effective_flip = requested_flip;
            bool canonical_aligned = false;
            auto f = offset_plane(op["reference"], op.value("offset", 0.0), wide(op["label"]),
                                  op.contains("angle") ? &angle : nullptr,
                                  op.contains("axis") ? &axis : nullptr, requested_flip,
                                  &effective_flip, &canonical_aligned);
            remember(op, f);
            planes.clear();
            if (ProFeatureGeomitemVisit(&f, PRO_SURFACE, geom_cb, nullptr, nullptr) ==
                    PRO_TK_NO_ERROR &&
                planes.size() == 1) {
                auto units = inspect_length_units(board);
                MillimeterScale unit_scale = length_scale_to_mm(board, units);
                double scale_mm = unit_scale.known ? unit_scale.scale : 1.0;
                const Plane &surface = planes[0];
                V normal = normalized(V{surface.n[0], surface.n[1], surface.n[2]});
                V origin = {surface.o[0] * scale_mm, surface.o[1] * scale_mm,
                            surface.o[2] * scale_mm};
                details = {{"mode", op.contains("angle") ? "angled" : "offset"},
                           {"plane_frame",
                            {{"surface_id", surface.id},
                             {"origin", xyz(origin.data())},
                             {"normal", xyz(normal.data())},
                             {"requested_flip", requested_flip},
                             {"effective_flip", effective_flip},
                             {"canonical_frame_aligned", canonical_aligned}}}};
            }
        }
    } else if (kind == "datum_axis") {
        if (!op.contains("references") || !op["references"].is_array() ||
            op["references"].empty()) {
            throw std::runtime_error(
                "datum_axis requires a non-empty 'references' array (e.g. 2 points, 2 planes, or "
                "1 cylindrical face), or supply origin+direction / plane1+plane2.");
        }
        ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
        try {
            integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_DATUM_AXIS);
            text(root, PRO_E_STD_FEATURE_NAME, wide(op["label"]).c_str());
            ProElement cs = node(root, PRO_E_DTMAXIS_CONSTRAINTS);
            for (const auto &r : op["references"]) {
                ProElement c = node(cs, PRO_E_DTMAXIS_CONSTRAINT);
                integer(c, PRO_E_DTMAXIS_CONSTR_TYPE, PRO_DTMAXIS_CONSTR_TYPE_THRU);
                ProSelection s = resolve(r);
                ref(c, PRO_E_DTMAXIS_CONSTR_REF, s);
                ProSelectionFree(&s);
            }
            ProFeature f = create(root);
            CK(ProElementFree(&root));
            root = nullptr;
            remember(op, f);
            details = feature_axes(&f);
            auto units = inspect_length_units(board);
            details["length_unit"] = length_unit_json(units, length_scale_to_mm(board, units));
        } catch (...) {
            if (root)
                ProElementFree(&root);
            throw;
        }
    } else if (kind == "set_dimensions") {
        std::vector<DimensionTarget> targets;
        targets.reserve(op["values"].size());
        for (const auto &value : op["values"])
            targets.push_back(read_dimension_target(board, value));
        check_dimension_targets(targets, op["values"]);
        for (auto &target : targets)
            CK(ProDimensionValueSet(&target.dim, target.requested));
        mark_sketch_geometry_stale();
    } else if (kind == "set_sketch_dimensions") {
        ProFeature f = feature(op["sketch"]);
        ProElement root = nullptr;
        CK(ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &root));
        const J *meta =
            op["sketch"].is_string() ? alias_entry(op["sketch"].get<std::string>()) : nullptr;
        J saved_path =
            meta ? meta->value("section_path", J::array({PRO_E_STD_SECTION, PRO_E_SKETCHER}))
                 : J::array({PRO_E_STD_SECTION, PRO_E_SKETCHER});
        ProElement sk = get_path(root, saved_path);
        ProSection s = nullptr;
        CK(ProElementSpecialvalueGet(sk, nullptr, (ProAppData *)&s));
        J ids = meta ? meta->value("dimension_ids", J::object()) : J::object();
        for (auto it = op["values"].begin(); it != op["values"].end(); ++it) {
            int id = ids.contains(it.key()) ? ids[it.key()].get<int>() : std::stoi(it.key());
            CK(ProSecdimValueSet(s, id, it.value()));
        }
        ProWSecerror err = nullptr;
        CK(ProSecerrorAlloc(&err));
        CK(ProSectionRegenerate(s, &err));
        ProSecerrorFree(&err);
        CK(ProElementSpecialvalueSet(sk, (ProAppData)s));
        redefine(&f, root);
        CK(ProFeatureElemtreeFree(&f, root));
        // Numeric references and relations to other sketches need the same
        // invalidation as label-based edits.
        mark_sketch_geometry_stale();
    } else if (kind == "set_parameters") {
        parameters(op);
        mark_sketch_geometry_stale();
    } else if (kind == "set_relations") {
        ProModelitem owner;
        CK(ProMdlToModelitem(board, &owner));
        ProRelset rel;
        ProError e = ProModelitemToRelset(&owner, &rel);
        if (e == PRO_TK_E_NOT_FOUND)
            CK(ProRelsetCreate(&owner, &rel));
        else
            check(e, "GetRelations");
        std::vector<std::wstring> storage;
        for (auto line : op["lines"])
            storage.push_back(wide(line));
        std::vector<ProWstring> ptrs;
        for (auto &line : storage)
            ptrs.push_back(const_cast<wchar_t *>(line.c_str()));
        CK(ProRelsetRelationsSet(&rel, ptrs.data(), (int)ptrs.size()));
        CK(ProRelsetRegenerate(&rel));
        mark_sketch_geometry_stale();
    } else if (kind == "feature_tree") {
        ProElement root = tree_from_json(op["tree"]);
        ProFeature f = create(root);
        CK(ProElementFree(&root));
        remember(op, f);
    } else if (kind == "export") {
        if (op["format"] == "native_bundle") {
            if (!assembly_model())
                throw std::runtime_error("native_bundle requires an assembly");
            // The read-only Python finalizer copies only verified owned snapshots.
            // No Toolkit save, regeneration or source mutation occurs here.
            stage_operation_result({{"op", kind}, {"format", "native_bundle"}});
        } else {
            std::string format = op["format"], extension = format == "step"   ? ".stp"
                                                           : format == "stl"  ? ".stl"
                                                           : format == "iges" ? ".igs"
                                                                              : ".jpg";
            ProPath output;
            path(output, generic_job + L"\\output\\" + model_name + wide(extension));
            J export_result = {{"op", kind}, {"file", utf8(output)}};
            J stl_export;
            if (format == "jpeg") {
                // Same shared capture as the automatic job preview (T07). Unlike
                // that preview, this image is the requested operation result, so a
                // failed capture fails this input (recorded with the raw codes in
                // its single T02 result record) rather than the whole job silently
                // claiming an image it did not write.
                const J options = op.value("jpeg_options", J::object());
                const std::string view = options.value("view", "isometric");
                const int width = options.value("width_px", 800);
                const int height = options.value("height_px", 600);
                ProMatrix front = {{1, 0, 0, 0}, {0, 0, -1, 0}, {0, 1, 0, 0}, {0, 0, 0, 1}};
                ProMatrix back = {{-1, 0, 0, 0}, {0, 0, 1, 0}, {0, 1, 0, 0}, {0, 0, 0, 1}};
                ProMatrix top = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
                ProMatrix bottom = {{1, 0, 0, 0}, {0, -1, 0, 0}, {0, 0, -1, 0}, {0, 0, 0, 1}};
                ProMatrix right = {{0, 0, 1, 0}, {1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 0, 1}};
                ProMatrix left = {{0, 0, -1, 0}, {-1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 0, 1}};
                ProMatrix custom = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
                bool use_custom = false;
                if (options.contains("view_matrix") && options["view_matrix"].is_array() &&
                    options["view_matrix"].size() == 3) {
                    use_custom = true;
                    for (int r = 0; r < 3; r++) {
                        for (int c = 0; c < 3; c++)
                            custom[r][c] = options["view_matrix"][r][c].get<double>();
                        custom[r][3] = 0.0;
                    }
                    custom[3][0] = custom[3][1] = custom[3][2] = 0.0;
                    custom[3][3] = 1.0;
                }
                auto matrix = use_custom         ? custom
                              : view == "front"  ? front
                              : view == "back"   ? back
                              : view == "top"    ? top
                              : view == "bottom" ? bottom
                              : view == "right"  ? right
                              : view == "left"   ? left
                                                 : preview_isometric_view;
                PreviewStepOutcome preview = capture_preview(
                    board, generic_job + L"\\output\\" + model_name + wide(extension), true,
                    width / 100.0, height / 100.0, PRORASTERTYPE_JPEG, matrix);
                J preview_json = preview_outcome_json(preview);
                preview_json["requested_view"] = use_custom ? "custom_matrix" : view;
                if (use_custom)
                    preview_json["requested_view_matrix"] = options["view_matrix"];
                preview_json["requested_size_px"] = {width, height};
                log("PREVIEW=%s\n", preview_json.dump().c_str());
                export_result["preview_code"] = preview.raster_code;
                export_result["preview"] = std::move(preview_json);
                if (!preview_written(preview)) {
                    stage_operation_result(export_result);
                    throw std::runtime_error(
                        "Preview capture failed at " + preview.failed_step + " (code " +
                        std::to_string(preview.failed_code) + ", raster code " +
                        std::to_string(preview.raster_code) + "): " + utf8(preview.path));
                }
            } else if (format == "stl") {
                // BUG-130 Task 6: the validated plan may carry an explicit
                // quality request; otherwise the historical defaults apply.
                StlExportOptions stl_options;
                if (op.contains("stl_options") && op["stl_options"].is_object()) {
                    const J &requested = op["stl_options"];
                    if (requested.contains("chord_height_mm") &&
                        requested["chord_height_mm"].is_number())
                        stl_options.chord_height_mm = requested["chord_height_mm"].get<double>();
                    if (requested.contains("angle_control") &&
                        requested["angle_control"].is_number())
                        stl_options.angle_control = requested["angle_control"].get<double>();
                }
                stl_export = write_stl(board, output, stl_options);
            } else {
                ProIntf3DExportType t =
                    format == "step" ? PRO_INTF_EXPORT_STEP : PRO_INTF_EXPORT_IGES;
                CK(ProIntf3DFileWriteWithDefaultProfile((ProSolid)board, t, output));
            }
            if (!stl_export.is_null())
                export_result["stl_export"] = stl_export;
            stage_operation_result(export_result);
        }
    } else if (kind == "dump_tree") {
        ProFeature f = feature(op["feature"]);
        ProElement root;
        CK(ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &root));
        ProPath output;
        path(output, generic_job + L"\\output\\feature_" + std::to_wstring(f.id) + L".xml");
        CK(ProElemtreeWrite(root, PRO_ELEMTREE_XML, output));
        CK(ProFeatureElemtreeFree(&f, root));
        stage_operation_result({{"op", kind}, {"file", utf8(output)}});
    } else if (kind == "mass_properties") {
        stage_operation_result({{"op", kind}, {"mass_properties", mass_properties_json(op)}});
    } else if (kind == "edge_nearest") {
        stage_operation_result({{"op", kind}, {"edge_nearest", generic_edge_nearest(op)}});
    } else if (kind == "probe_points") {
        stage_operation_result({{"op", kind}, {"probe_points", generic_probe_points(op)}});
    } else if (kind != "regenerate" && kind != "save")
        throw std::runtime_error("Operation is not implemented: " + kind);
    if (kind != "export" && kind != "dump_tree" && kind != "udf_inspect" &&
        kind != "mass_properties" && kind != "surface_group_measure" &&
        kind != "surface_curvature" && kind != "surface_quality_inspect" &&
        kind != "edge_nearest" && kind != "probe_points")
        CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
    const bool needs_full_post_state =
        has_staged_operation_result &&
        staged_operation_result.value("creation_route", std::string()) == "resident_panel";
    bool post_has_solid = false;
    if (needs_full_post_state) {
        J post_state = inspection();
        // BUG-120 task 3: a panel loft names the feature and quilt it just created by
        // comparing this model before the dialog with the model after the operation.
        // BUG-034: the same step binds the op label to that feature for later references.
        panel_attach_post_operation_geometry(op, staged_operation_result, post_state);
        post_has_solid = post_state["has_solid"].get<bool>();
    } else {
        check_model_health();
        if (material_op)
            post_has_solid = model_has_solid();
    }
    // One terminal record for this input. Branch details and the staged detail
    // are merged here; effect_status stays unknown until the job-level
    // finalizer knows whether the save committed or the rollback restored the
    // verified baseline (T02).
    J result = has_staged_operation_result ? staged_operation_result : J::object();
    result.update(details);
    // BUG-169: every feature-creating operation that registered itself via
    // remember(op, f) publishes its own feature_id directly in its operation
    // record so callers never observe feature_id=null while aliases has the id.
    if (op.contains("label") && op["label"].is_string() && !result.contains("feature_id")) {
        if (const J *entry = alias_entry(op["label"].get<std::string>())) {
            if (entry->value("op", "") == kind && entry->contains("feature_id") &&
                entry->at("feature_id").is_number_integer())
                result["feature_id"] = entry->at("feature_id");
        }
    }
    if (material_op) {
        // MCP-P10-06 (2026-12-05): a round/chamfer can be created and healthy
        // while Creo's mass property still returns the pre-feature volume. Force
        // a full regeneration before the after-side probe so the delta reflects
        // the geometry that the created fillet surfaces describe.
        if (kind == "round" || kind == "chamfer")
            ProSolidRegenerate((ProSolid)board, PRO_REGEN_FORCE_REGEN);
        // A cut that removes the last solid still measured a real before volume;
        // only a model that never had one stays not_applicable.
        J mat = material_observation_json(material_probe_before, true, probe_volume(),
                                          !post_has_solid && !additive_op && !cut_op);
        result.update(mat);
        if (additive_op)
            verify_add_volume(result, had_solid, post_has_solid);
        if (kind == "axis_pattern" || kind == "linear_pattern") {
            const J &delta = mat["material_delta_mm3"];
            result["volume_delta_mm3"] = delta;
            const std::string regen = kind == "axis_pattern"
                                          ? op.value("regen_method", std::string("general"))
                                          : std::string("general");
            result["regen_method"] = regen;
            const int count = op.value("count", 0);
            if (kind == "axis_pattern" && op.contains("label") && op["label"].is_string()) {
                const J *pat_meta = alias_entry(op["label"].get<std::string>());
                if (pat_meta && pat_meta->is_object()) {
                    for (const char *k :
                         {"instance_count", "angles_deg", "angles_truncated", "axis_id",
                          "axis_origin_mm", "axis_direction", "leader_has_cut"}) {
                        if (pat_meta->contains(k))
                            result[k] = pat_meta->at(k);
                    }
                    if (pat_meta->value("leader_has_cut", false) && delta.is_number() &&
                        delta.get<double>() > 1e-6) {
                        char warn[512];
                        std::snprintf(
                            warn, sizeof(warn),
                            "Pattern leader contains cut/hole feature(s), yet volume_delta_mm3 is "
                            "positive (+%.6f mm3). Verify axis_origin_mm and axis_direction match "
                            "the intended rotation axis.",
                            delta.get<double>());
                        result["unexpected_volume_sign"] = warn;
                    }
                }
            }
            if (regen == "identical" && count >= 2 && mat["volume_before_mm3"].is_number() &&
                mat["volume_after_mm3"].is_number()) {
                const double vb = mat["volume_before_mm3"].get<double>();
                const double va = mat["volume_after_mm3"].get<double>();
                if (vb > 1e-9 && std::fabs(va - count * vb) / vb <= 1e-4) {
                    result["non_merged_overlap_warning"] =
                        "regen_method='identical' skips boolean intersection between pattern "
                        "instances and produced volume_after_mm3 ~= count * volume_before_mm3; "
                        "if instances intersect each other or the model, rerun with "
                        "regen_method='general' (default) so Creo boolean-merges overlapping "
                        "geometry.";
                }
            }
        }
        if (kind == "round" && !round_dry_run) {
            J delta = mat["material_delta_mm3"];
            result["volume_delta_mm3"] = delta;
            // MCP-P10-06: fillet surfaces are proof that material was reshaped.
            // An effectively unchanged volume beside those surfaces is a stale
            // mass-property reading, not "neutral" geometry; report it as
            // unreliable instead of letting a gate conclude the round did
            // nothing.
            const int created_surfaces = result.value("created_surface_count", 0);
            const double created_area = result.value("created_surface_area_mm2", 0.0);
            if (delta.is_number() && created_surfaces > 0 && created_area >= 1.0 &&
                std::fabs(delta.get<double>()) < 1e-4) {
                result["material_measurement"]["status"] = "unreliable";
                result["material_measurement"]["reason"] =
                    "round_volume_unchanged_while_fillet_surfaces_exist";
                result["round_volume_check"] = {
                    {"status", "unreliable"},
                    {"created_surface_count", created_surfaces},
                    {"created_surface_area_mm2", created_area},
                    {"measured_material_delta_mm3", delta},
                    {"note",
                     "the before/after mass-property volumes agree to <1e-4 mm3 while the round "
                     "created fillet surfaces; material_delta_mm3 is withheld as unknown"}};
                result["material_delta_mm3"] = nullptr;
                result["volume_delta_mm3"] = nullptr;
                delta = nullptr;
            }
            std::string round_kind = "unknown";
            // BUG-267: a full round is a distinct shape, not a convex/concave
            // material verdict; keep the receipt the tree builder published.
            if (result.value("surface_type", std::string()) == "full_round") {
                round_kind = "full";
            } else if (delta.is_number()) {
                const double dv = delta.get<double>();
                round_kind = dv < -1e-6 ? "convex" : (dv > 1e-6 ? "concave" : "neutral");
            }
            result["round_kind"] = round_kind;
            const std::string expected_kind =
                op.contains("expected_round_kind") && op["expected_round_kind"].is_string()
                    ? op["expected_round_kind"].get<std::string>()
                    : "";
            const std::string expected_sign =
                op.contains("expected_material_delta_sign") &&
                        op["expected_material_delta_sign"].is_string()
                    ? op["expected_material_delta_sign"].get<std::string>()
                    : "";
            bool mismatch = false;
            if (!expected_kind.empty() && round_kind != expected_kind)
                mismatch = true;
            if (!expected_sign.empty()) {
                if (!delta.is_number())
                    mismatch = true;
                else if (expected_sign == "negative" && !(delta.get<double>() < -1e-6))
                    mismatch = true;
                else if (expected_sign == "positive" && !(delta.get<double>() > 1e-6))
                    mismatch = true;
            }
            const bool has_delta_range = op.contains("expected_material_delta_mm3") &&
                                         op["expected_material_delta_mm3"].is_object();
            if (has_delta_range) {
                const J &rng = op["expected_material_delta_mm3"];
                if (!delta.is_number()) {
                    mismatch = true;
                } else {
                    const double dval = delta.get<double>();
                    if (rng.contains("min") && rng["min"].is_number() &&
                        dval < rng["min"].get<double>())
                        mismatch = true;
                    if (rng.contains("max") && rng["max"].is_number() &&
                        dval > rng["max"].get<double>())
                        mismatch = true;
                }
            }
            if (mismatch) {
                J diag = {{"round_kind", round_kind}, {"material_delta_mm3", delta}};
                J edge_diags = diagnose_round_edges(op.at("references"), inspect_mm_scale);
                if (!edge_diags.empty())
                    diag["edge_diagnostics"] = edge_diags;
                stage_operation_result({{"round_kind", round_kind},
                                        {"material_delta_mm3", delta},
                                        {"volume_delta_mm3", delta},
                                        {"round_failure", diag}});
                std::string msg = "round expectation failed: measured round_kind=" + round_kind +
                                  ", material_delta_mm3=" + delta.dump();
                if (!expected_kind.empty())
                    msg += ", expected_round_kind=" + expected_kind;
                if (!expected_sign.empty())
                    msg += ", expected_material_delta_sign=" + expected_sign;
                if (has_delta_range)
                    msg +=
                        ", expected_material_delta_mm3=" + op["expected_material_delta_mm3"].dump();
                if (!edge_diags.empty()) {
                    const J &e0 = edge_diags[0];
                    if (e0.contains("dihedral_angle_deg"))
                        msg += " (edge " + std::to_string(e0.value("edge_id", -1)) +
                               " dihedral_deg=" +
                               std::to_string(e0["dihedral_angle_deg"].get<double>()) + ")";
                }
                throw std::runtime_error(msg);
            }
        }
    }
    result.update({{"op", kind},
                   {"index", operation_position},
                   {"label", op.value("label", "")},
                   {"succeeded", true},
                   {"execution_status", "succeeded"},
                   {"effect_status", "unknown"}});
    append_operation_result(std::move(result));
}
// A failing operation still yields exactly one terminal record: execution is
// failed and the job finalizer decides the effect from real rollback evidence.
void execute_operation(const J &op) {
    material_probe_active = false;
    material_probe_before = VolumeProbe{};
    // BUG-097 L2: the structured CompleteFeature receipt belongs to the
    // operation that produced it; clear per operation so a later failure can
    // never publish a stale report from an earlier one.
    last_feature_error_report = nullptr;
    try {
        execute_operation_body(op);
    } catch (...) {
        std::exception_ptr error = std::current_exception();
        std::string kind = op.at("op");
        J failure = has_staged_operation_result ? staged_operation_result : J::object();
        // Earlier failures retain the before probe. A guard failure already
        // staged both measurements and must keep the observed after state.
        if (material_probe_active && !failure.contains("material_measurement"))
            failure.update(
                material_observation_json(material_probe_before, false, VolumeProbe{}, false));
        if (!last_feature_error_report.is_null())
            failure["feature_errors"] = last_feature_error_report;
        failure.update({{"op", kind},
                        {"index", operation_position},
                        {"label", op.value("label", "")},
                        {"succeeded", false},
                        {"execution_status", "failed"},
                        {"effect_status", "unknown"}});
        // DEV-093 T4: repeat the measured axis/plane numbers in the message so a
        // revolve refusal is diagnosable without opening the operation record.
        // Nothing is appended when the relation could not be measured.
        const std::string plane_relation =
            has_staged_operation_result
                ? revolve_axis_plane_relation_text(
                      staged_operation_result.value("revolve_axis_plane_relation", J::object()))
                : std::string();
        append_operation_result(std::move(failure));
        if (plane_relation.empty())
            std::rethrow_exception(error);
        throw std::runtime_error(native_exception_text(error) + plane_relation);
    }
}
// Close the per-operation records against the request. Success marks the
// operations that actually ran as committed (a successful save/reload advanced
// the revision; read-only jobs confirm no model write instead). Failure keeps
// the executed/failed records and appends the operations that were never
// started as not_executed/no_effect. rolled_back is only used when the native
// rollback restored and verified the saved baseline. BUG-114: a cleanup-proven
// new-model erasure releases only the managed-model effect of operations that
// do not write external files; external outputs (export/dump_tree) keep
// unknown, because erasing the session model never deletes them. Without
// either proof the effect stays unknown and is never inferred from the job
// status alone.
static bool operation_writes_external_outputs(const std::string &kind) {
    return kind == "export" || kind == "dump_tree";
}

bool cleanup_clears_managed_effect(const J &report) {
    if (!report.contains("failed_model_cleanup") || !report["failed_model_cleanup"].is_object())
        return false;
    const J &receipt = report["failed_model_cleanup"];
    if (!receipt.value("attempted", false) || receipt.value("status", std::string()) != "erased" ||
        receipt.value("reason", std::string()) != "cleaned" ||
        !receipt.value("absence_verified", false))
        return false;
    // A bare erase code is not enough: only the full cleaned shape qualifies.
    return receipt.contains("erase_code") && receipt["erase_code"].is_number_integer() &&
           receipt["erase_code"].get<int>() == 0;
}

void finalize_operation_results(const J &request, bool succeeded, bool rolled_back, bool readonly,
                                bool cleanup_confirmed) {
    if (succeeded) {
        for (auto &item : operation_results)
            if (item.value("execution_status", "unknown") == "succeeded")
                item["effect_status"] = readonly ? "no_effect" : "committed";
        return;
    }
    for (auto &item : operation_results) {
        std::string execution = item.value("execution_status", "unknown");
        if (execution == "not_executed")
            item["effect_status"] = "no_effect";
        else if (execution == "succeeded" || execution == "failed") {
            if (rolled_back)
                item["effect_status"] = "rolled_back";
            else if (cleanup_confirmed &&
                     !operation_writes_external_outputs(item.value("op", std::string())))
                item["effect_status"] = "no_effect";
            else
                item["effect_status"] = "unknown";
        }
    }
    int count = request.contains("operations") && request["operations"].is_array()
                    ? (int)request["operations"].size()
                    : 0;
    for (int index = (int)operation_results.size(); index < count; index++) {
        const J &input = request["operations"][index];
        J entry = {{"op", input.value("op", "")},        {"index", index},
                   {"label", input.value("label", "")},  {"succeeded", false},
                   {"execution_status", "not_executed"}, {"effect_status", "no_effect"}};
        append_operation_result(std::move(entry));
    }
}
// FEAT-067: the millimetre bounding box of the material bodies, taken from the
// per-body outline the inspection already recorded. Native units are scaled,
// never assumed: an unknown conversion leaves the box unmeasured so a plan can
// never pass by comparing millimetres against native units.
