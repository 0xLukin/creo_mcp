// generic_refs.cpp - DEV-004 P3: the second half of generic_inspection.cpp.
// Shared symbols live in generic_internal.h.
#include "pch.h"
#include "generic_api.h"
#include "generic_internal.h"
#include "quilt_query.h"
#include "semantic_geom_resolver.h"
#include <ProCurve.h>

namespace creov2 {
ProSelection resolve_selector_v2_to_selection(const J &sel, const std::string &default_select);
}

ProSelection resolve(const J &r) {
    // Unified Selector v2 bridge: every native op calling resolve() seamlessly supports
    // Selector v2 ({select: "face"|"edge"|"datum", where: {...}}) and bare {id, at_revision}!
    if (r.is_object() && !r.contains("kind") &&
        (r.contains("select") || (r.contains("id") && r["id"].is_number_integer()))) {
        return creov2::resolve_selector_v2_to_selection(r, "face");
    }
    // BUG-094 backstop: fail with a clear message instead of a JSON missing-key error.
    if (!r.is_object() || !r.contains("kind") || !r["kind"].is_string())
        throw std::runtime_error("Reference requires a {kind:...} or Selector v2 {select:...} object");
    if (r.at("kind") == "default_csys") {
        return selection(find_default_csys_id(), PRO_CSYS);
    }
    if (r.at("kind") == "feature_face") {
        if (!r.contains("feature"))
            throw std::runtime_error(
                "feature_face reference requires 'feature' (prior feature label or id)");
        V want_dir = {0.0, 0.0, 1.0};
        if (r.contains("normal") && r["normal"].is_array() && r["normal"].size() == 3) {
            want_dir = normalized(vec(r["normal"]));
        } else {
            const std::string face_name = r.value("face", "top");
            if (face_name == "top")
                want_dir = {0.0, 0.0, 1.0};
            else if (face_name == "bottom")
                want_dir = {0.0, 0.0, -1.0};
            else if (face_name == "right")
                want_dir = {1.0, 0.0, 0.0};
            else if (face_name == "left")
                want_dir = {-1.0, 0.0, 0.0};
            else if (face_name == "back")
                want_dir = {0.0, 1.0, 0.0};
            else if (face_name == "front")
                want_dir = {0.0, -1.0, 0.0};
            else
                throw std::runtime_error(
                    "feature_face.face must be one of top|bottom|front|back|left|right (or supply "
                    "normal:[nx,ny,nz])");
        }
        ProFeature owner = feature(r.at("feature"));
        J surf_items = J::array();
        const ProError vc =
            ProFeatureGeomitemVisit(&owner, PRO_SURFACE, collect_geom_ids, nullptr, &surf_items);
        if (vc != PRO_TK_NO_ERROR)
            throw std::runtime_error("feature_face could not enumerate surfaces of feature");
        int best_id = -1;
        double best_proj = -std::numeric_limits<double>::infinity();
        int match_count = 0;
        for (const auto &item : surf_items) {
            int sid = item.at("id").get<int>();
            ProSurface surf = nullptr;
            if (ProSurfaceInit((ProSolid)board, sid, &surf) != PRO_TK_NO_ERROR)
                continue;
            ProGeomitemdata *data = nullptr;
            if (ProSurfaceDataGet(surf, &data) != PRO_TK_NO_ERROR || !data)
                continue;
            const bool is_plane =
                data->data.p_surface_data && data->data.p_surface_data->type == PRO_SRF_PLANE;
            if (is_plane) {
                const auto &pl = data->data.p_surface_data->srf_shape.plane;
                V n = normalized({pl.e3[0], pl.e3[1], pl.e3[2]});
                if (data->data.p_surface_data->orient == PRO_SURF_ORIENT_IN) {
                    n = scale(n, -1.0);
                }
                if (dot(n, want_dir) >= 0.999) {
                    V c = {(data->data.p_surface_data->xyz_min[0] +
                            data->data.p_surface_data->xyz_max[0]) *
                               0.5,
                           (data->data.p_surface_data->xyz_min[1] +
                            data->data.p_surface_data->xyz_max[1]) *
                               0.5,
                           (data->data.p_surface_data->xyz_min[2] +
                            data->data.p_surface_data->xyz_max[2]) *
                               0.5};
                    double proj = dot(c, want_dir);
                    ++match_count;
                    if (proj > best_proj) {
                        best_proj = proj;
                        best_id = sid;
                    }
                }
            }
            ProGeomitemdataFree(&data);
        }
        if (best_id < 0)
            throw std::runtime_error(
                "feature_face matched no planar face with the requested orientation on feature");
        return selection(best_id, PRO_SURFACE);
    }
    if (r.at("kind") == "point_on_face") {
        if (!r.contains("point_mm") || !r["point_mm"].is_array() || r["point_mm"].size() != 3)
            throw std::runtime_error("point_on_face reference requires point_mm:[x,y,z]");
        MillimeterScale scale_info = length_scale_to_mm((ProMdl)board, inspect_length_units(board));
        const double mm_scale = scale_info.known ? scale_info.scale : 1.0;
        const V pt_mm = vec(r.at("point_mm"));
        const double tol_mm = r.value("tolerance_mm", 0.1);
        const bool has_normal =
            r.contains("normal") && r["normal"].is_array() && r["normal"].size() == 3;
        const V want_n = has_normal ? normalized(vec(r.at("normal"))) : V{0.0, 0.0, 0.0};
        J state = selector_inspection_cache ? *selector_inspection_cache : inspection(false);
        std::vector<int> hits;
        for (const auto &s : state.value("surfaces", J::array())) {
            const int sid = s.value("id", -1);
            if (sid < 0)
                continue;
            ProSurface surf = nullptr;
            if (ProSurfaceInit((ProSolid)board, sid, &surf) != PRO_TK_NO_ERROR)
                continue;
            ProGeomitemdata *data = nullptr;
            if (ProSurfaceDataGet(surf, &data) != PRO_TK_NO_ERROR || !data ||
                !data->data.p_surface_data || data->data.p_surface_data->type != PRO_SRF_PLANE) {
                if (data)
                    ProGeomitemdataFree(&data);
                continue;
            }
            const auto &sd = *data->data.p_surface_data;
            V origin_mm = {sd.srf_shape.plane.origin[0] * mm_scale,
                           sd.srf_shape.plane.origin[1] * mm_scale,
                           sd.srf_shape.plane.origin[2] * mm_scale};
            V n = normalized(
                {sd.srf_shape.plane.e3[0], sd.srf_shape.plane.e3[1], sd.srf_shape.plane.e3[2]});
            if (sd.orient == PRO_SURF_ORIENT_IN) {
                n = scale(n, -1.0);
            }
            const double plane_dist = fabs(dot(add(pt_mm, scale(origin_mm, -1.0)), n));
            const double bmin[3] = {sd.xyz_min[0] * mm_scale - tol_mm,
                                    sd.xyz_min[1] * mm_scale - tol_mm,
                                    sd.xyz_min[2] * mm_scale - tol_mm};
            const double bmax[3] = {sd.xyz_max[0] * mm_scale + tol_mm,
                                    sd.xyz_max[1] * mm_scale + tol_mm,
                                    sd.xyz_max[2] * mm_scale + tol_mm};
            ProGeomitemdataFree(&data);
            const bool in_box = pt_mm[0] >= bmin[0] && pt_mm[0] <= bmax[0] && pt_mm[1] >= bmin[1] &&
                                pt_mm[1] <= bmax[1] && pt_mm[2] >= bmin[2] && pt_mm[2] <= bmax[2];
            if (plane_dist <= tol_mm && in_box) {
                if (!has_normal || dot(n, want_n) >= 0.99)
                    hits.push_back(sid);
            }
        }
        if (hits.empty())
            throw std::runtime_error(
                "point_on_face matched no planar face containing point_mm (check coordinates or "
                "normal, or widen tolerance_mm)");
        if (hits.size() > 1) {
            std::string ids;
            for (size_t i = 0; i < hits.size(); ++i)
                ids += (i ? ", " : "") + std::to_string(hits[i]);
            throw std::runtime_error("point_on_face matched multiple planar faces (ids " + ids +
                                     "); pass normal:[nx,ny,nz] to disambiguate");
        }
        ProSelection sel = selection(hits[0], PRO_SURFACE);
        ProPoint3d pick = {pt_mm[0] / mm_scale, pt_mm[1] / mm_scale, pt_mm[2] / mm_scale};
        ProSelectionPoint3dSet(pick, &sel);
        return sel;
    }
    if (r.at("kind") == "semantic_ref") {
        MillimeterScale selector_scale =
            length_scale_to_mm((ProMdl)board, inspect_length_units(board));
        if (!selector_scale.known)
            throw std::runtime_error(
                "semantic_ref cannot convert the model length unit to millimetres; pass an "
                "explicit geometry id from creo_inspect_model instead");
        J state = selector_inspection_cache ? *selector_inspection_cache : inspection(false);
        if (r.contains("feature")) {
            ProFeature owner = feature(r.at("feature"));
            const std::string target = r.value("target", "");
            if (target == "surface" || target == "edge") {
                J surface_items = J::array();
                const ProError sc = ProFeatureGeomitemVisit(&owner, PRO_SURFACE, collect_geom_ids,
                                                            nullptr, &surface_items);
                if (sc != PRO_TK_E_NOT_FOUND)
                    check(sc, "ProFeatureGeomitemVisit(semantic_ref owner surfaces)");
                std::set<int> owned_surfaces;
                for (const auto &item : surface_items)
                    owned_surfaces.insert(item.at("id").get<int>());
                if (target == "surface") {
                    J filtered = J::array();
                    for (auto &item : state.at("surfaces"))
                        if (owned_surfaces.count(item.at("id").get<int>()))
                            filtered.push_back(std::move(item));
                    state["surfaces"] = std::move(filtered);
                } else {
                    J edge_items = J::array();
                    const ProError ec = ProFeatureGeomitemVisit(&owner, PRO_EDGE, collect_geom_ids,
                                                                nullptr, &edge_items);
                    if (ec != PRO_TK_E_NOT_FOUND)
                        check(ec, "ProFeatureGeomitemVisit(semantic_ref owner edges)");
                    std::set<int> owned_edges;
                    for (const auto &item : edge_items)
                        owned_edges.insert(item.at("id").get<int>());
                    J filtered = J::array();
                    for (auto &item : state.at("edges")) {
                        bool belongs = owned_edges.count(item.at("id").get<int>()) > 0;
                        if (!belongs && item.contains("adjacent_surfaces") &&
                            item["adjacent_surfaces"].is_array()) {
                            for (const auto &sid : item["adjacent_surfaces"]) {
                                if (sid.is_number_integer() &&
                                    owned_surfaces.count(sid.get<int>()) > 0) {
                                    belongs = true;
                                    break;
                                }
                            }
                        }
                        if (belongs)
                            filtered.push_back(std::move(item));
                    }
                    state["edges"] = std::move(filtered);
                }
            }
        }
        auto outcome = creo_mcp::semantic::resolve_semantic_geomitem(r, state, (ProSolid)board,
                                                                    selector_scale.scale);
        if (outcome.status != "RESOLVED") {
            stage_operation_result({{"semantic_ref_diagnostic", outcome.diagnostic}});
            throw std::runtime_error(outcome.error);
        }
        stage_operation_result({{"semantic_ref_resolution", outcome.diagnostic}});
        if (outcome.geom_type == PRO_EDGE) {
            ProEdge edge = nullptr;
            const ProError code = ProEdgeInit((ProSolid)board, outcome.matched_id, &edge);
            if (code != PRO_TK_NO_ERROR)
                throw std::runtime_error("semantic_ref matched edge id " +
                                         std::to_string(outcome.matched_id) +
                                         " but ProEdgeInit returned " + std::to_string(code));
        } else if (outcome.geom_type == PRO_SURFACE) {
            ProSurface surface = nullptr;
            const ProError code = ProSurfaceInit((ProSolid)board, outcome.matched_id, &surface);
            if (code != PRO_TK_NO_ERROR)
                throw std::runtime_error("semantic_ref matched surface id " +
                                         std::to_string(outcome.matched_id) +
                                         " but ProSurfaceInit returned " + std::to_string(code));
        } else if (outcome.geom_type == PRO_CURVE) {
            ProCurve curve = nullptr;
            const ProError code = ProCurveInit((ProSolid)board, outcome.matched_id, &curve);
            if (code != PRO_TK_NO_ERROR)
                throw std::runtime_error("semantic_ref matched curve id " +
                                         std::to_string(outcome.matched_id) +
                                         " but ProCurveInit returned " + std::to_string(code));
        }
        return selection(outcome.matched_id, outcome.geom_type);
    }
    if (r.at("kind") == "geometry_selector") {
        // DEV-089 T1: resolve one physical edge/face by measured geometry so a
        // plan survives a rebuild that renumbers ids. Zero or multiple matches
        // are refused with the candidate count; the first candidate is never
        // chosen. An assembly-space selector is mapped into the placed
        // component's frame first (see occurrence_placement_available).
        const std::string selector_space = r.value("coordinate_space", "model");
        J selector = r;
        if (selector_space == "assembly") {
            if (!occurrence_placement_available)
                throw std::runtime_error(
                    "geometry_selector coordinate_space='assembly' needs a placed component "
                    "context: use it on assembly_reference of a component constraint that names "
                    "assembly_component, not on the moving component or a part feature");
            selector = selector_to_component_model(r, occurrence_placement);
        } else if (selector_space != "model") {
            throw std::runtime_error(
                "geometry_selector coordinate_space must be 'model' or 'assembly', not '" +
                selector_space + "'");
        }
        MillimeterScale selector_scale =
            length_scale_to_mm((ProMdl)board, inspect_length_units(board));
        if (!selector_scale.known)
            throw std::runtime_error(
                "geometry_selector cannot convert the model length unit to millimetres; pass an "
                "explicit geometry id from creo_inspect_model instead");
        J state = selector_inspection_cache ? *selector_inspection_cache : inspection(false);
        if (selector.contains("feature")) {
            ProFeature owner = feature(selector.at("feature"));
            J surface_items = J::array();
            const ProError surf_code = ProFeatureGeomitemVisit(
                &owner, PRO_SURFACE, collect_geom_ids, nullptr, &surface_items);
            if (surf_code != PRO_TK_E_NOT_FOUND)
                check(surf_code, "ProFeatureGeomitemVisit(selector owner surfaces)");
            std::set<int> owned_surfaces;
            for (const auto &item : surface_items)
                owned_surfaces.insert(item.at("id").get<int>());
            if (selector.at("target") == "edge") {
                // FEAT-076: include both edges owned directly by the feature and edges
                // bordering any surface owned by that feature (e.g. cut rims).
                J edge_items = J::array();
                const ProError edge_code = ProFeatureGeomitemVisit(
                    &owner, PRO_EDGE, collect_geom_ids, nullptr, &edge_items);
                if (edge_code != PRO_TK_E_NOT_FOUND)
                    check(edge_code, "ProFeatureGeomitemVisit(edge selector owner)");
                std::set<int> owned_edges;
                for (const auto &item : edge_items)
                    owned_edges.insert(item.at("id").get<int>());
                J &edges = state.at("edges");
                J filtered = J::array();
                for (auto &item : edges) {
                    bool belongs = owned_edges.count(item.at("id").get<int>()) > 0;
                    if (!belongs && item.contains("adjacent_surfaces") &&
                        item["adjacent_surfaces"].is_array()) {
                        for (const auto &sid : item["adjacent_surfaces"]) {
                            if (sid.is_number_integer() &&
                                owned_surfaces.count(sid.get<int>()) > 0) {
                                belongs = true;
                                break;
                            }
                        }
                    }
                    if (belongs)
                        filtered.push_back(std::move(item));
                }
                edges = std::move(filtered);
            } else {
                J &surfaces = state.at("surfaces");
                J filtered = J::array();
                for (auto &item : surfaces)
                    if (owned_surfaces.count(item.at("id").get<int>()))
                        filtered.push_back(std::move(item));
                surfaces = std::move(filtered);
            }
        }
        GeometrySelectorOutcome selector_outcome =
            match_geometry_selector(selector, state, selector_scale.scale);
        if (selector.contains("feature"))
            selector_outcome.diagnostic["feature"] = selector["feature"];
        // DEV-098 / BUG-182: keep the caller's coordinate space visible and project
        // nearest_surfaces back into assembly coordinates so callers do not have to
        // guess which frame origin_mm/normal belong to.
        if (selector_space == "assembly") {
            selector_outcome.diagnostic["requested_coordinate_space"] = "assembly";
            selector_outcome.diagnostic["nearest_coordinate_space"] = "component";
            if (selector_outcome.diagnostic.contains("nearest_surfaces") &&
                selector_outcome.diagnostic["nearest_surfaces"].is_array()) {
                for (auto &item : selector_outcome.diagnostic["nearest_surfaces"]) {
                    item["coordinate_space"] = "component";
                    if (item.contains("origin_mm"))
                        item["assembly_origin_mm"] =
                            model_point_to_assembly(item["origin_mm"], occurrence_placement);
                    if (item.contains("normal"))
                        item["assembly_normal"] =
                            model_vector_to_assembly(item["normal"], occurrence_placement);
                    if (item.contains("axis"))
                        item["assembly_axis"] =
                            model_vector_to_assembly(item["axis"], occurrence_placement);
                }
            }
            if (!selector_outcome.matched) {
                selector_outcome.error +=
                    " (requested coordinate_space='assembly' was transformed into the placed "
                    "component's model frame to search component faces; nearest_surfaces carries "
                    "component origin_mm/normal alongside assembly_origin_mm/assembly_normal and "
                    "copyable suggested_reference).";
            }
        }
        if (!selector_outcome.matched) {
            stage_operation_result({{"geometry_selector_diagnostic", selector_outcome.diagnostic}});
            throw std::runtime_error(selector_outcome.error);
        }
        stage_operation_result({{"geometry_selector_resolution", selector_outcome.diagnostic}});
        // BUG-155: validate the matched id against the type the selector asked for.
        // Without this an id/type mismatch only surfaced later as a bare
        // ProModelitemInit -23 with no target or id in the message.
        if (selector_outcome.target == "edge") {
            ProEdge edge;
            const ProError code = ProEdgeInit((ProSolid)board, selector_outcome.id, &edge);
            if (code != PRO_TK_NO_ERROR)
                throw std::runtime_error("geometry_selector matched edge id " +
                                         std::to_string(selector_outcome.id) +
                                         " but ProEdgeInit returned " + std::to_string(code));
        } else {
            ProSurface surface;
            const ProError code = ProSurfaceInit((ProSolid)board, selector_outcome.id, &surface);
            if (code != PRO_TK_NO_ERROR)
                throw std::runtime_error("geometry_selector matched surface id " +
                                         std::to_string(selector_outcome.id) +
                                         " but ProSurfaceInit returned " + std::to_string(code));
        }
        return selection(selector_outcome.id,
                         selector_outcome.target == "edge" ? PRO_EDGE : PRO_SURFACE);
    }
    if (r.at("kind") == "quilt_feature")
        return resolve_quilt_reference(r, (ProSolid)board, inspect_length_units(board),
                                       length_scale_to_mm(board, inspect_length_units(board)));
    if (r.at("kind") == "datum_csys_feature" || r.at("kind") == "datum_point_feature") {
        ProType type = r["kind"] == "datum_csys_feature" ? PRO_CSYS : PRO_POINT;
        ProFeature f = feature(r.at("label"));
        J ids = J::array();
        CK(ProFeatureGeomitemVisit(&f, type, collect_geom_ids, nullptr, &ids));
        if (ids.size() != 1)
            throw std::runtime_error("Feature reference must identify exactly one geometry item");
        return selection(ids[0]["id"], type);
    }
    std::string kind = r.at("kind");
    if (kind == "part") {
        ProModelitem mi;
        CK(ProMdlToModelitem(board, &mi));
        ProSelection s;
        CK(ProSelectionAlloc(nullptr, &mi, &s));
        return s;
    }
    if (kind == "quilt")
        // S00 R1: validated against the real quilt collection, with bounded
        // candidates in the failure message; never a blind PRO_QUILT pick.
        return resolve_quilt_reference(r, (ProSolid)board, inspect_length_units(board),
                                       length_scale_to_mm(board, inspect_length_units(board)));
    if (kind == "csys" || kind == "point")
        return selection(r.at("id"), kind == "csys" ? PRO_CSYS : PRO_POINT);
    if (kind == "feature")
        return selection(feature_id(r.contains("label") ? r["label"] : r["id"]), PRO_FEATURE);
    if (kind == "body") {
        int id = r.value("id", -1);
        if (id < 0) {
            ProSolidBody b;
            CK(ProSolidDefaultBodyGet((ProSolid)board, &b));
            id = b.id;
        }
        return selection(id, PRO_BODY);
    }
    if (kind == "surface" || kind == "edge" || kind == "axis" || kind == "curve" ||
        kind == "dimension") {
        int id = r.at("id");
        return selection(id, kind == "surface" ? PRO_SURFACE
                             : kind == "edge"  ? PRO_EDGE
                             : kind == "axis"  ? PRO_AXIS
                             : kind == "curve" ? PRO_CURVE
                                               : PRO_DIMENSION);
    }
    if (kind == "plane" || kind == "datum_plane") {
        // Backstop for the Python contract: this branch resolves by id/axis/
        // normal only. The 2026-11-04 trim probe submitted
        // {kind:'datum_plane',label:'RIGHT'}; the label was dropped, the default
        // axis filter picked TOP, and the trim never regenerated. Refuse the
        // label instead of choosing a different plane than the caller named.
        if (r.contains("label"))
            throw std::runtime_error(
                std::string("Kind '") + kind +
                "' plane references resolve by id/axis/normal and do not honour a label; use "
                "{kind:'datum_feature',label:...} for a plane feature label");
        J candidates = J::array();
        J datum_list = J::array();
        if (kind == "datum_plane") {
            collect_datum_planes_quiet();
            for (const auto &p : planes)
                datum_list.push_back({{"id", p.id}, {"normal", xyz(p.n)}, {"origin", xyz(p.o)}});
            candidates = datum_list;
        } else {
            J state = selector_inspection_cache ? *selector_inspection_cache : inspection(false);
            datum_list = state["datum_planes"];
            candidates = state["surfaces"];
        }
        if (r.contains("id")) {
            if (r.contains("axis") || r.contains("normal") || r.contains("offset"))
                throw std::runtime_error("Plane id cannot be combined with axis, normal or offset");
            const J &raw_id = r.at("id");
            if (!raw_id.is_number_integer() || raw_id < 0 || raw_id > 2147483647)
                throw std::runtime_error("Plane geometry id must be a nonnegative 32-bit integer");
            int id = raw_id.get<int>();
            // A generic plane ID may name either a solid face or a datum plane;
            // datum_plane IDs must appear in the dedicated inspection collection.
            if (kind == "plane")
                for (const auto &datum : datum_list)
                    candidates.push_back(datum);
            for (const auto &candidate : candidates) {
                if (candidate.at("id").get<int>() != id)
                    continue;
                if (!candidate.contains("normal"))
                    throw std::runtime_error("Plane geometry id is not a planar surface: " +
                                             std::to_string(id));
                return selection(id, PRO_SURFACE);
            }
            throw std::runtime_error((kind == "datum_plane" ? "Datum plane geometry id not found: "
                                                            : "Plane geometry id not found: ") +
                                     std::to_string(id));
        }
        V desired;
        if (r.contains("normal"))
            desired = normalized(vec(r["normal"]));
        else {
            std::string axis = r.value("axis", "z");
            desired = axis == "x" ? V{1, 0, 0} : axis == "y" ? V{0, 1, 0} : V{0, 0, 1};
        }
        double offset = r.value("offset", 0.0);
        std::vector<int> matches;
        for (auto &p : candidates) {
            if (!p.contains("normal"))
                continue;
            V normal = normalized(vec(p["normal"])), origin = vec(p["origin"]);
            if (fabs(fabs(dot(normal, desired)) - 1) < 1e-7 &&
                fabs(dot(origin, desired) - offset) < 1e-6)
                matches.push_back(p["id"].get<int>());
        }
        if (kind == "datum_plane" && fabs(offset) < 1e-9 && matches.size() > 1)
            matches = {*std::min_element(matches.begin(), matches.end())};
        if (matches.size() != 1) {
            if (kind == "plane" && candidates.empty()) {
                throw std::runtime_error(
                    "Plane reference {kind:'plane', normal, offset} only matches solid faces, "
                    "and this model has 0 solid surfaces yet (has_solid=false). On an empty "
                    "part or sheetmetal model, use {kind:'datum_plane', axis:'x'|'y'|'z', "
                    "offset:N} or {kind:'datum_plane', id:N} from inspect");
            }
            // BUG-116: report how many faces matched instead of only "not one",
            // and name the form that survives a populated model.
            std::string planes;
            for (size_t i = 0; i < matches.size(); i++)
                planes += (i ? "," : "") + std::to_string(matches[i]);
            throw std::runtime_error(
                "Plane reference must identify exactly one surface; " +
                std::to_string(matches.size()) + " candidate surface(s) match normal/offset " +
                (r.contains("normal") ? J(r["normal"]).dump()
                                      : std::string("axis=") + r.value("axis", "z")) +
                " offset=" + std::to_string(offset) + " (ids: " + planes +
                "). Use an explicit surface or plane id from inspect, or the geometric form "
                "{kind:'plane',normal:[...],offset:N}; the datum_plane axis+offset form needs "
                "exactly one datum plane at that height");
        }
        return selection(matches[0], PRO_SURFACE);
    }
    if (kind == "datum_axis_feature") {
        ProFeature f = feature(r.at("label"));
        J ids = J::array();
        CK(ProFeatureGeomitemVisit(&f, PRO_AXIS, collect_geom_ids, nullptr, &ids));
        if (ids.size() != 1)
            throw std::runtime_error("Datum feature must have one axis");
        return selection(ids[0]["id"], PRO_AXIS);
    }
    if (kind == "datum_feature") {
        const J &label_ref = r.at("label");
        if (label_ref.is_string()) {
            const std::string label = label_ref.get<std::string>();
            if (!alias_entry(label) && !feature_tombstones.contains(label)) {
                const int default_plane_id = find_default_datum_plane_surface_id(label);
                if (default_plane_id >= 0)
                    return selection(default_plane_id, PRO_SURFACE);
            }
        }
        int fid = feature_id(label_ref);
        ProFeature f = feature(fid);
        ProFeattype type;
        CK(ProFeatureTypeGet(&f, &type));
        if (type != PRO_FEAT_DATUM)
            throw std::runtime_error("Datum feature label does not identify a datum plane");
        planes.clear();
        CK(ProFeatureGeomitemVisit(&f, PRO_SURFACE, geom_cb, nullptr, nullptr));
        if (planes.size() != 1)
            throw std::runtime_error("Datum feature does not contain one plane");
        return selection(planes[0].id, PRO_SURFACE);
    }
    throw std::runtime_error("Unknown model reference kind: " + kind);
}
void set_refs(ProElement e, const J &refs) {
    ProReference *values = nullptr;
    CK(ProArrayAlloc((int)refs.size(), sizeof(ProReference), 1, (ProArray *)&values));
    for (size_t i = 0; i < refs.size(); i++) {
        ProSelection s = resolve(refs[i]);
        CK(ProSelectionToReference(s, &values[i]));
        ProSelectionFree(&s);
    }
    CK(ProElementReferencesSet(e, values));
    ProArrayFree((ProArray *)&values);
}
// FEAT-119: labels created by this worker session. A sheetmetal bend cannot
// consume a bend-line sketch created in the same job - Creo 10 creates the bend
// but regenerates it as unregenerated, while the same bend on a saved and
// reloaded sketch regenerates correctly. The executor refuses that shape by
// name so the caller gets the two-step route instead of a bare regeneration
// failure.
static std::set<std::string> labels_created_this_job;
bool created_this_job(const std::string &label) {
    return labels_created_this_job.count(label) > 0;
}
void remember(const J &op, ProFeature f, J extra) {
    std::string label = op.at("label");
    extra["feature_id"] = f.id;
    extra["op"] = op.at("op");
    aliases[label] = extra;
    labels_created_this_job.insert(label);
}
// Dimension and relation edits reshape sketch entities behind the recorded
// entity payloads; mark every sketch alias so a later byte-identical
// replacement cannot be mistaken for a no-op against the live section.
void mark_sketch_geometry_stale() {
    for (auto it = aliases.begin(); it != aliases.end(); ++it)
        if (it.value().contains("entity_ids"))
            it.value()["geometry_stale"] = true;
}
// B4/F08: per-body material evidence for a scoped cut. Only active bodies are
// fingerprinted; a body whose surfaces cannot be visited keeps a null
// surface_count so a comparison can answer "unknown" instead of "equal".
static ProError count_body_surface(ProSurface surface, ProError status, ProAppData data) {
    (void)surface;
    if (status == PRO_TK_NO_ERROR)
        (*(int *)data)++;
    return PRO_TK_NO_ERROR;
}
J body_fingerprints() {
    if (assembly_model())
        return nullptr;
    ProSolidBody *list = nullptr;
    ProError collect = ProSolidBodiesCollect((ProSolid)board, &list);
    if (collect != PRO_TK_NO_ERROR) {
        if (list)
            ProArrayFree((ProArray *)&list);
        return nullptr;
    }
    int n = 0;
    CK(ProArraySizeGet((ProArray)list, &n));
    J out = J::object();
    for (int i = 0; i < n; i++) {
        ProSolidBodyState state;
        CK(ProSolidBodyStateGet(&list[i], &state));
        if (state != PRO_BODY_STATE_ACTIVE)
            continue;
        int surfaces = 0;
        ProError visit = ProSolidBodySurfaceVisit(&list[i], count_body_surface, &surfaces);
        Pro3dPnt bounds[2];
        ProError outline = ProSolidBodyOutlineGet(&list[i], bounds);
        out[std::to_string(list[i].id)] = {
            {"surface_count", visit == PRO_TK_NO_ERROR ? J(surfaces) : J(nullptr)},
            {"visit_code", visit},
            {"bbox_query_code", outline},
            {"bbox",
             outline == PRO_TK_NO_ERROR ? J::array({xyz(bounds[0]), xyz(bounds[1])}) : J(nullptr)}};
    }
    if (list)
        ProArrayFree((ProArray *)&list);
    return out;
}
static bool same_point(const J &a, const J &b) {
    if (!a.is_array() || !b.is_array() || a.size() != b.size())
        return false;
    for (size_t i = 0; i < a.size(); i++)
        if (fabs(a[i].get<double>() - b[i].get<double>()) > 1e-6)
            return false;
    return true;
}
static bool same_bbox(const J &a, const J &b) {
    if (!a.is_array() || !b.is_array() || a.size() != 2 || b.size() != 2)
        return false;
    return same_point(a[0], b[0]) && same_point(a[1], b[1]);
}
// True when every body outside the requested scope kept its surface count and
// bounding box. null means the comparison could not be made; it is never
// reported as true on missing evidence, and a half-known pair (one side's
// query failed) is unknown rather than "changed" or "equal".
J non_target_bodies_unchanged(const J &before, const J &after, const J &requested) {
    if (!before.is_object() || !after.is_object())
        return nullptr;
    std::set<std::string> targets;
    for (const auto &id : requested)
        targets.insert(std::to_string(id.get<int>()));
    bool unknown = false;
    for (auto it = before.begin(); it != before.end(); ++it) {
        if (targets.count(it.key()))
            continue;
        if (!after.contains(it.key()))
            return false;
        const J &was = it.value(), &now = after[it.key()];
        const J &was_surfaces = was.value("surface_count", J(nullptr));
        const J &now_surfaces = now.value("surface_count", J(nullptr));
        const J &was_bbox = was.value("bbox", J(nullptr));
        const J &now_bbox = now.value("bbox", J(nullptr));
        if (!was_surfaces.is_number() || !now_surfaces.is_number() || !was_bbox.is_array() ||
            !now_bbox.is_array()) {
            unknown = true;
            continue;
        }
        if (was_surfaces != now_surfaces || !same_bbox(was_bbox, now_bbox))
            return false;
    }
    // A body that appeared outside the scope is also a change: a scoped cut
    // cannot create one, so claiming the rest stayed put would hide it.
    for (auto it = after.begin(); it != after.end(); ++it)
        if (!before.contains(it.key()) && !targets.count(it.key()))
            return false;
    return unknown ? J(nullptr) : J(true);
}
static std::vector<int> scope_body_ids(const J &op) {
    const J &arr = op.at("scope").at("body_ids");
    if (!arr.is_array() || arr.empty())
        throw std::runtime_error(
            "F08_SCOPE_INVALID_SHAPE: scope.body_ids must be a non-empty list");
    std::vector<int> result;
    std::set<int> seen;
    constexpr int initial_body_id = -5778;
    for (const auto &value : arr) {
        if (!value.is_number_integer())
            throw std::runtime_error(
                "F08_SCOPE_INVALID_BODY_ID: use a positive 32-bit integer or Creo's initial body "
                "ID");
        const double id = value.get<double>();
        if (!(id == initial_body_id || (id > 0 && id <= std::numeric_limits<int>::max())))
            throw std::runtime_error(
                "F08_SCOPE_INVALID_BODY_ID: use a positive 32-bit integer or Creo's initial body "
                "ID");
        int bid = value.get<int>();
        if (!seen.insert(bid).second)
            throw std::runtime_error(
                "F08_SCOPE_DUPLICATE_BODY_ID: scope.body_ids must not repeat a body ID");
        result.push_back(bid);
    }
    return result;
}
// The requested body must exist and hold material before the feature is built;
// otherwise the feature would report success while removing nothing.
void require_scopable_body(int id) {
    ProSolidBody *list = nullptr;
    int n = 0;
    CK(ProSolidBodiesCollect((ProSolid)board, &list));
    CK(ProArraySizeGet((ProArray)list, &n));
    bool found = false;
    ProSolidBodyState found_state = PRO_BODY_STATE_NONE;
    std::vector<int> active_ids;
    for (int i = 0; i < n; i++) {
        if (list[i].owner != board || list[i].type != PRO_BODY)
            continue;
        ProSolidBodyState st = PRO_BODY_STATE_NONE;
        if (ProSolidBodyStateGet(&list[i], &st) == PRO_TK_NO_ERROR && st == PRO_BODY_STATE_ACTIVE)
            active_ids.push_back(list[i].id);
        if (list[i].id == id) {
            found = true;
            CK(ProSolidBodyStateGet(&list[i], &found_state));
        }
    }
    if (list)
        ProArrayFree((ProArray *)&list);
    auto format_ids = [](const std::vector<int> &ids) {
        std::string s = "[";
        for (size_t i = 0; i < ids.size(); i++) {
            if (i > 0)
                s += ", ";
            s += std::to_string(ids[i]);
        }
        s += "]";
        return s;
    };
    if (!found)
        throw std::runtime_error(
            "F08_SCOPE_RESOLVE_FAILED: scope.body_ids names body id " + std::to_string(id) +
            " that this part does not contain (available_body_ids=" + format_ids(active_ids) +
            "); inspect bodies[].id and retry");
    if (found_state != PRO_BODY_STATE_ACTIVE)
        throw std::runtime_error(
            "F08_SCOPE_RESOLVE_FAILED: scope.body_ids names body id " + std::to_string(id) +
            " without active material (available_body_ids=" + format_ids(active_ids) + ")");
}
void body_options(ProElement root, const J &op) {
    std::string mode = op.value("mode", "add");
    bool new_body = op.value("new_body", false);
    ProElement b = node(root, PRO_E_BODY);
    if (mode == "cut") {
        if (op.contains("scope")) {
            std::vector<int> targets = scope_body_ids(op);
            for (int target : targets)
                require_scopable_body(target);
            integer(b, PRO_E_BODY_USE, PRO_BODY_USE_SELECTED);
            if (targets.size() == 1) {
                // Explicit scope is an exact ID. The generic resolver interprets
                // negative IDs as a request for the current default body.
                ProSelection s = selection(targets[0], PRO_BODY);
                ref(b, PRO_E_BODY_SELECT, s);
                ProSelectionFree(&s);
            } else {
                // Feedback 2026-12-03 S3: ProBodyOpts.h allows PRO_E_BODY_SELECT
                // to reference multiple selected bodies for a cut feature.
                ProReference *values = nullptr;
                CK(ProArrayAlloc((int)targets.size(), sizeof(ProReference), 1,
                                 (ProArray *)&values));
                for (size_t i = 0; i < targets.size(); i++) {
                    ProSelection s = selection(targets[i], PRO_BODY);
                    CK(ProSelectionToReference(s, &values[i]));
                    ProSelectionFree(&s);
                }
                CK(ProElementReferencesSet(node(b, PRO_E_BODY_SELECT), values));
                ProArrayFree((ProArray *)&values);
            }
        } else if ((op.value("depth_type", "blind") == "to_next" ||
                    op.value("depth_type", "blind") == "to_surface" ||
                    (op.contains("depth2_type") && op["depth2_type"].is_string() &&
                     (op["depth2_type"].get<std::string>() == "to_next" ||
                      op["depth2_type"].get<std::string>() == "to_surface"))) &&
                   model_has_solid()) {
            // FEAT-126: Creo multibody cuts with PRO_BODY_USE_ALL do not resolve
            // PRO_EXT_DEPTH_TO_NEXT / PRO_EXT_DEPTH_FROM_NEXT (they create a 0-volume cut).
            // Binding PRO_BODY_USE_SELECTED to the default body makes unscoped to_next cuts work.
            integer(b, PRO_E_BODY_USE, PRO_BODY_USE_SELECTED);
            ProSelection s = resolve({{"kind", "body"}});
            ref(b, PRO_E_BODY_SELECT, s);
            ProSelectionFree(&s);
        } else
            integer(b, PRO_E_BODY_USE, PRO_BODY_USE_ALL);
        return;
    }
    if (!model_has_solid() || new_body)
        integer(b, PRO_E_BODY_USE, PRO_BODY_USE_NEW);
    else {
        integer(b, PRO_E_BODY_USE, PRO_BODY_USE_SELECTED);
        ProSelection s = resolve({{"kind", "body"}});
        ref(b, PRO_E_BODY_SELECT, s);
        ProSelectionFree(&s);
    }
}
