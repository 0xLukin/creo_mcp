// generic_hole.cpp - DEV-004 P3: the second half of generic_solid.cpp.
// Shared symbols live in generic_internal.h.
#include "pch.h"
#include "generic_api.h"
#include "generic_internal.h"
#include "inspection_units.h"
#include "mass_properties.h"
#include <ProMaterial.h>
#include <ProThread.h>

static bool hole_plane_normal(ProSelection selection, V &normal, const char *role) {
    ProModelitem item;
    CK(ProSelectionModelitemGet(selection, &item));
    if (item.type != PRO_SURFACE)
        return false; // Edge/axis references retain Toolkit's own validation.
    ProSurface surface;
    CK(ProSurfaceInit((ProSolid)board, item.id, &surface));
    ProGeomitemdata *data = nullptr;
    CK(ProSurfaceDataGet(surface, &data));
    bool planar =
        data && data->data.p_surface_data && data->data.p_surface_data->type == PRO_SRF_PLANE;
    if (planar) {
        const auto &plane = data->data.p_surface_data->srf_shape.plane;
        normal = {plane.e3[0], plane.e3[1], plane.e3[2]};
    }
    if (data)
        CK(ProGeomitemdataFree(&data));
    if (!planar)
        throw std::runtime_error(std::string("Linear hole ") + role +
                                 " must be planar; use a plane/straight edge reference");
    normal = normalized(normal);
    return true;
}
static void validate_hole_planes(ProSelection face, ProSelection first, ProSelection second) {
    V primary, normals[2];
    if (!hole_plane_normal(face, primary, "placement"))
        throw std::runtime_error("Linear hole placement must be a planar surface or datum plane");
    bool planar[2] = {hole_plane_normal(first, normals[0], "reference1"),
                      hole_plane_normal(second, normals[1], "reference2")};
    ProSelection references[] = {first, second};
    for (int i = 0; i < 2; ++i) {
        ProModelitem item;
        CK(ProSelectionModelitemGet(references[i], &item));
        if (item.type == PRO_EDGE) {
            ProEdge edge;
            CK(ProEdgeInit((ProSolid)board, item.id, &edge));
            ProGeomitemdata *data = nullptr;
            CK(ProEdgeDataGet(edge, &data));
            Pro3dPnt start, end;
            ProError line = ProLinedataGet(data->data.p_curve_data, start, end);
            CK(ProGeomitemdataFree(&data));
            if (line)
                throw std::runtime_error("Linear hole requires straight edge references");
            V direction = normalized(add(vec(xyz(end)), scale(vec(xyz(start)), -1)));
            if (fabs(dot(primary, direction)) > 1e-7)
                throw std::runtime_error("Hole edge references must lie in the placement plane");
            normals[i] = normalized(cross(primary, direction));
            planar[i] = true;
        }
        if (!planar[i])
            continue;
        V projected = add(normals[i], scale(primary, -dot(primary, normals[i])));
        if (dot(projected, projected) < 1e-14)
            throw std::runtime_error(
                "Hole reference" + std::to_string(i + 1) +
                " is parallel to placement; choose a plane crossing the placement plane");
        normals[i] = normalized(projected);
    }
    if (planar[0] && planar[1] && fabs(dot(normals[0], normals[1])) > 1 - 1e-7)
        throw std::runtime_error(
            "Hole secondary references do not provide independent location constraints");
}
static void seed_hole_edge_selections(ProSelection &face, ProSelection &first,
                                      ProSelection &second) {
    ProModelitem refs[2];
    CK(ProSelectionModelitemGet(first, &refs[0]));
    CK(ProSelectionModelitemGet(second, &refs[1]));
    if (refs[0].type != PRO_EDGE && refs[1].type != PRO_EDGE)
        return;
    ProModelitem primary;
    CK(ProSelectionModelitemGet(face, &primary));
    ProSurface surface;
    CK(ProSurfaceInit((ProSolid)board, primary.id, &surface));
    ProGeomitemdata *data = nullptr;
    CK(ProSurfaceDataGet(surface, &data));
    V origin = vec(xyz(data->data.p_surface_data->srf_shape.plane.origin));
    V normal = normalized(vec(xyz(data->data.p_surface_data->srf_shape.plane.e3)));
    ProPoint3d pick;
    for (int i = 0; i < 3; ++i)
        pick[i] =
            (data->data.p_surface_data->xyz_min[i] + data->data.p_surface_data->xyz_max[i]) / 2;
    CK(ProGeomitemdataFree(&data));
    CK(ProSelectionPoint3dSet(pick, &face));
    ProUvParam uv;
    CK(ProSurfaceParamEval((ProSolid)board, surface, pick, uv));
    CK(ProSelectionUvParamSet(face, uv));
    // Creo uses the selected points to choose the signed side of edge-derived planes.
    // An ID-only selection can choose an outward side on an identical later request.
    log("HOLE_PLACEMENT_PICK=%.9f,%.9f,%.9f\n", pick[0], pick[1], pick[2]);
    ProSelection *selections[] = {&first, &second};
    for (int i = 0; i < 2; ++i) {
        if (refs[i].type != PRO_EDGE)
            continue;
        ProEdge edge;
        CK(ProEdgeInit((ProSolid)board, refs[i].id, &edge));
        ProVector derivative, second_derivative, direction;
        CK(ProEdgeXyzdataEval(edge, 0.5, pick, derivative, second_derivative, direction));
        if (fabs(dot(add(vec(xyz(pick)), scale(origin, -1)), normal)) > 1e-6)
            throw std::runtime_error("Hole edge references must lie in the placement plane");
        CK(ProSelectionPoint3dSet(pick, selections[i]));
    }
}
// get_optional() is declared in generic_api.h and defined further down, after
// the round/chamfer/draft readbacks that share it.
// FEAT-035 increment: since 0.10.0 a custom blind hole dimensions its depth to
// the drill tip (PRO_HLE_DEP_TIP_DIM_SCHEME), but that basis only lived in the
// release notes, so a stored plan replayed on an older build silently becomes
// shallower. Read the scheme back from the created feature tree; a plain
// straight hole uses a different element path, so it legitimately reports
// null rather than a guessed basis.
static J hole_depth_basis_json(ProFeature &f) {
    J block = {{"depth_basis", nullptr},
               {"depth_scheme_code", nullptr},
               {"depth_scheme_query", "PRO_E_HLE_DEPTH_DIM_TYPE"},
               {"query_code", nullptr}};
    ProElement tree = nullptr;
    ProError code = ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &tree);
    block["query_code"] = (int)code;
    if (code != PRO_TK_NO_ERROR)
        return block;
    ProElement scheme = get_optional(tree, {PRO_E_HLE_COM, PRO_E_HLE_DEPTH_DIM_TYPE}, &code);
    if (code == PRO_TK_NO_ERROR && scheme) {
        int value = 0;
        if (!ProElementIntegerGet(scheme, nullptr, &value)) {
            block["depth_scheme_code"] = value;
            block["depth_basis"] = value == PRO_HLE_DEP_TIP_DIM_SCHEME ? "tip" : "not_tip";
        }
    }
    ProFeatureElemtreeFree(&f, tree);
    return block;
}
// FEAT-035 standard hole: the request is not evidence. Read the thread back
// from the hole feature Creo actually built, after regeneration, and report
// null when the element is missing instead of echoing the input. Element ids
// come from ProHole.h: the depth VALUE is PRO_E_HLE_THRDDEPTH (double), while
// PRO_E_HLE_THRD_DEPTH is its type enum; PRO_E_THREAD_DEPTH belongs to the
// cosmetic thread feature and says nothing about a hole.
static std::string narrow(const wchar_t *text) {
    if (!text)
        return std::string();
    int size = WideCharToMultiByte(CP_UTF8, 0, text, -1, nullptr, 0, nullptr, nullptr);
    if (size <= 1)
        return std::string();
    std::string out((size_t)size - 1, '\0');
    WideCharToMultiByte(CP_UTF8, 0, text, -1, out.data(), size, nullptr, nullptr);
    return out;
}
// The installed hole chart names a size by its fastener id ("M6x1" for ISO
// coarse M6), never by the nominal "M6" the frozen table exposes. The resolved
// id travels with the operation, and the chart itself still has the final say:
// an unknown id comes back as PRO_TK_INVALID_NAME from the setter.
static std::string std_hole_fastener_id(const J &op) {
    const J &standard = op["standard"];
    if (standard.contains("fastener_id") && standard["fastener_id"].is_string())
        return standard["fastener_id"].get<std::string>();
    return standard.at("size").get<std::string>();
}
static J hole_thread_json(ProFeature &f, const J &op) {
    J block = {{"add_thread", nullptr},
               {"thread_depth_mm", nullptr},
               {"thread_depth_type", nullptr},
               {"thread_series", nullptr},
               {"screw_size", nullptr},
               {"standard_type", nullptr},
               {"requested_thread_depth_mm", op["standard"].at("thread_depth")},
               {"requested_fastener_id", std_hole_fastener_id(op)},
               {"verified", false},
               {"query_code", nullptr}};
    ProElement tree = nullptr;
    ProError code = ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &tree);
    block["query_code"] = (int)code;
    if (code != PRO_TK_NO_ERROR)
        return block;
    ProError com_code = PRO_TK_NO_ERROR;
    ProElement com = get_optional(tree, {PRO_E_HLE_COM}, &com_code);
    if (com_code == PRO_TK_NO_ERROR && com) {
        const struct {
            const char *key;
            int id;
        } ints[] = {{"add_thread", PRO_E_HLE_ADD_THREAD},
                    {"thread_depth_type", PRO_E_HLE_THRD_DEPTH},
                    {"thread_series", PRO_E_HLE_THRDSERIS},
                    {"screw_size", PRO_E_HLE_SCREWSIZE},
                    {"standard_type", PRO_E_HLE_STAN_TYPE}};
        for (const auto &item : ints) {
            ProError c = PRO_TK_NO_ERROR;
            ProElement elem = get_optional(com, {item.id}, &c);
            if (c != PRO_TK_NO_ERROR || !elem)
                continue;
            int value = 0;
            if (!ProElementIntegerGet(elem, nullptr, &value))
                block[item.key] = value;
        }
        ProError depth_code = PRO_TK_NO_ERROR;
        ProElement depth = get_optional(com, {PRO_E_HLE_THRDDEPTH}, &depth_code);
        if (depth_code == PRO_TK_NO_ERROR && depth) {
            double value = 0.0;
            if (!ProElementDoubleGet(depth, nullptr, &value))
                block["thread_depth_mm"] = value;
        }
    }
    // Names, not indices: the chart decides what "ISO"/"M6" mean, so the
    // receipt carries the names Creo resolved rather than our raw ints.
    wchar_t *series_name = nullptr;
    ProError series_name_code = ProElementHoleThreadSeriesGet(tree, (ProMdl)board, &series_name);
    block["thread_series_name_query_code"] = (int)series_name_code;
    if (series_name_code == PRO_TK_NO_ERROR && series_name) {
        block["thread_series_name"] = narrow(series_name);
        ProWstringFree(series_name);
    }
    wchar_t *size_name = nullptr;
    ProError size_name_code = ProElementHoleScrewSizeGet(tree, (ProMdl)board, &size_name);
    block["screw_size_name_query_code"] = (int)size_name_code;
    if (size_name_code == PRO_TK_NO_ERROR && size_name) {
        block["screw_size_name"] = narrow(size_name);
        ProWstringFree(size_name);
    }
    // Fallback: Creo may relocate the depth into another subnode, so keep the
    // tree ids in the native log and take a relocated depth when the direct
    // path was empty. A silent miss stays null instead of echoing the request.
    struct ScanState {
        bool relocated = false;
        double depth = 0.0;
        std::vector<int> ids;
    } scan;
    if (!block["thread_depth_mm"].is_number()) {
        ProElemtreeElementVisit(
            tree, nullptr, nullptr,
            [](ProElement, ProElement elem, ProElempath, ProAppData data) -> ProError {
                auto *state = (ScanState *)data;
                ProElemId id = (ProElemId)0;
                if (ProElementIdGet(elem, &id))
                    return PRO_TK_NO_ERROR;
                if (state->ids.size() < 128)
                    state->ids.push_back((int)id);
                if ((int)id == PRO_E_HLE_THRDDEPTH) {
                    double value = 0.0;
                    if (!ProElementDoubleGet(elem, nullptr, &value)) {
                        state->relocated = true;
                        state->depth = value;
                    }
                }
                return PRO_TK_NO_ERROR;
            },
            &scan);
        if (scan.relocated)
            block["thread_depth_mm"] = scan.depth;
    }
    if (!scan.ids.empty()) {
        log("HOLE_THREAD_TREE_IDS");
        for (int id : scan.ids)
            log(" %d", id);
        log("\n");
    }
    double requested = op["standard"].at("thread_depth").get<double>();
    bool depth_ok = block["thread_depth_mm"].is_number() &&
                    fabs(block["thread_depth_mm"].get<double>() - requested) <= 1e-6;
    bool names_ok = block["thread_series_name"].is_string() &&
                    block["screw_size_name"].is_string() &&
                    block["thread_series_name"].get<std::string>() ==
                        op["standard"].at("series").get<std::string>() &&
                    block["screw_size_name"].get<std::string>() == std_hole_fastener_id(op);
    bool verified = block["add_thread"].is_number() &&
                    block["add_thread"].get<int>() == PRO_HLE_ADD_THREAD && depth_ok && names_ok;
    block["verified"] = verified;
    log("HOLE_THREAD add_thread=%s depth=%s requested=%.9f verified=%d\n",
        block["add_thread"].dump().c_str(), block["thread_depth_mm"].dump().c_str(), requested,
        (int)verified);
    ProFeatureElemtreeFree(&f, tree);
    return block;
}
// FEAT-035 standard tapped hole. ProHole.h Table Hole:2 makes the standard
// branch its own element tree: PRO_E_HLE_TYPE_NEW = STANDARD, a tapped stan
// type, chart-bound series/size, and the thread depth pair. The straight-hole
// tree accepts an ADD_THREAD flag but drops the depth, so a standard hole that
// borrowed it would only look threaded.
static void standard_hole_elements(ProElement com, ProElement root, const J &op) {
    const J &standard = op["standard"];
    // The prepared row carries the chart's tap drill; native never derives it
    // from the nominal diameter, which would drill the wrong hole.
    if (!standard.contains("tap_drill_mm") || !standard["tap_drill_mm"].is_number() ||
        !(standard["tap_drill_mm"].get<double>() > 0.0))
        throw std::runtime_error(
            "Standard hole requires the resolved hole-table tap drill diameter");
    double tap_drill = standard["tap_drill_mm"].get<double>();
    double thread_depth = standard.at("thread_depth").get<double>();
    integer(com, PRO_E_HLE_STAN_TYPE, PRO_HLE_TAPPED_TYPE);
    integer(com, PRO_E_HLE_FITTYPE, PRO_HLE_CLOSE_FIT);
    integer(com, PRO_E_HLE_ADD_THREAD, PRO_HLE_ADD_THREAD);
    integer(com, PRO_E_HLE_ADD_CBORE, PRO_HLE_NO_CBORE);
    integer(com, PRO_E_HLE_ADD_CSINK, PRO_HLE_NO_CSINK);
    integer(com, PRO_E_HLE_ADD_EXIT_CSINK, PRO_HLE_NO_EXIT_CSINK);
    real(com, PRO_E_HLE_HOLEDIAM, tap_drill);
    real(com, PRO_E_HLE_DRILLANGLE, 118.0);
    real(com, PRO_E_HLE_THRDDEPTH, thread_depth);
    integer(com, PRO_E_HLE_THRD_DEPTH, PRO_HLE_VARIABLE_THREAD);
    integer(com, PRO_E_HLE_DEPTH,
            op.contains("depth") ? PRO_HLE_STD_VAR_DEPTH : PRO_HLE_STD_THRU_ALL_DEPTH);
    if (op.contains("depth")) {
        real(com, PRO_E_HLE_DRILLDEPTH, op.at("depth"));
        integer(com, PRO_E_HLE_DEPTH_DIM_TYPE, PRO_HLE_DEP_SHOULDER_DIM_SCHEME);
    }
    // Chart-bound lookups: "M6x1" is the chart's fastener id, "M6" is not.
    integer(com, PRO_E_HLE_THRDSERIS, 0);
    integer(com, PRO_E_HLE_SCREWSIZE, 0);
    std::wstring series = wide(standard.at("series").get<std::string>());
    std::wstring fastener = wide(std_hole_fastener_id(op));
    ProError series_code = ProElementHoleThreadSeriesSet(root, (ProMdl)board, series.data());
    log("HOLE_THREAD_SERIES_SET name=%ls code=%d\n", series.c_str(), (int)series_code);
    if (series_code != PRO_TK_NO_ERROR)
        throw std::runtime_error(
            "Standard hole thread series " + standard.at("series").get<std::string>() +
            " is not in the installed hole chart (code " + std::to_string((int)series_code) + ")");
    ProError size_code = ProElementHoleScrewSizeSet(root, (ProMdl)board, fastener.data());
    log("HOLE_THREAD_SIZE_SET name=%ls code=%d\n", fastener.c_str(), (int)size_code);
    if (size_code != PRO_TK_NO_ERROR)
        throw std::runtime_error("Standard hole size " + std_hole_fastener_id(op) +
                                 " is not in the installed " +
                                 standard.at("series").get<std::string>() + " hole chart (code " +
                                 std::to_string((int)size_code) + ")");
}
J generic_hole(const J &op) {
    double before_volume = volume();
    bool counterbore = op.contains("counterbore");
    bool countersink = op.contains("countersink");
    if (counterbore && countersink)
        throw std::runtime_error("Counterbore and countersink are mutually exclusive");
    bool custom = counterbore || countersink;
    bool standard = op.contains("standard") && !op["standard"].is_null();
    if (custom && standard)
        throw std::runtime_error("Standard threaded holes and custom holes are mutually exclusive");
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_HOLE);
    integer(root, PRO_E_FEATURE_FORM, PRO_HLE_TYPE_STRAIGHT);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op.at("label")).c_str());
    ProElement com = node(root, PRO_E_HLE_COM);
    integer(com, PRO_E_HLE_TYPE_NEW,
            custom ? PRO_HLE_CUSTOM_TYPE
                   : (standard ? PRO_HLE_NEW_TYPE_STANDARD : PRO_HLE_NEW_TYPE_STRAIGHT));
    if (custom) {
        integer(com, PRO_E_HLE_ADD_CBORE, counterbore ? PRO_HLE_ADD_CBORE : PRO_HLE_NO_CBORE);
        integer(com, PRO_E_HLE_ADD_CSINK, countersink ? PRO_HLE_ADD_CSINK : PRO_HLE_NO_CSINK);
        real(com, PRO_E_HLE_HOLEDIAM, op.at("diameter"));
        integer(com, PRO_E_HLE_DEPTH,
                op.contains("depth") ? PRO_HLE_STD_VAR_DEPTH : PRO_HLE_STD_THRU_ALL_DEPTH);
        if (op.contains("depth")) {
            real(com, PRO_E_HLE_DRILLDEPTH, op.at("depth"));
            // FEAT-035/T12: the blind depth is the overall depth from the
            // placement face down to the drill tip, so the custom hole
            // dimensions till the tip. The plain straight-hole branch keeps
            // its own element tree and its flat-bottomed overall depth.
            integer(com, PRO_E_HLE_DEPTH_DIM_TYPE, PRO_HLE_DEP_TIP_DIM_SCHEME);
        }
        if (counterbore) {
            real(com, PRO_E_HLE_CBOREDIAM, op["counterbore"].at("diameter"));
            real(com, PRO_E_HLE_CBOREDEPTH, op["counterbore"].at("depth"));
        }
        if (countersink) {
            real(com, PRO_E_HLE_CSINKDIAM, op["countersink"].at("diameter"));
            real(com, PRO_E_HLE_CSINKANGLE, op["countersink"].at("angle"));
        }
    } else if (standard) {
        standard_hole_elements(com, root, op);
    } else {
        integer(com, PRO_E_HLE_MAKE_LIGHTWT, PRO_HLE_REGULAR);
        real(com, PRO_E_DIAMETER, op.at("diameter"));
        ProElement dep = node(com, PRO_E_HOLE_STD_DEPTH);
        ProElement to = node(dep, PRO_E_HOLE_DEPTH_TO);
        integer(to, PRO_E_HOLE_DEPTH_TO_TYPE,
                op.contains("depth") ? PRO_HLE_STRGHT_BLIND_DEPTH : PRO_HLE_STRGHT_THRU_ALL_DEPTH);
        if (op.contains("depth"))
            real(to, PRO_E_EXT_DEPTH_TO_VALUE, op.at("depth"));
        integer(node(dep, PRO_E_HOLE_DEPTH_FROM), PRO_E_HOLE_DEPTH_FROM_TYPE,
                PRO_HLE_STRGHT_NONE_DEPTH);
    }
    integer(com, PRO_E_HLE_CRDIR_FLIP,
            op.value("flip", false) ? PRO_HLE_CR_IN_SIDE_TWO : PRO_HLE_CR_IN_SIDE_ONE);
    integer(com, PRO_E_HLE_TOP_CLEARANCE, PRO_HOLE_GEN_CLRNCE);
#if defined(CREO_MCP_HAS_PRO_E_HLE_ADD_PARAMETERS) &&                                               \
    defined(CREO_MCP_HAS_PRO_HOLE_NO_PARAMETERS_FLAG)
    integer(com, PRO_E_HLE_ADD_PARAMETERS, PRO_HOLE_NO_PARAMETERS_FLAG);
#endif
    integer(com, PRO_E_HLE_ADD_NOTE, PRO_HOLE_NO_NOTE_FLAG);
    ProElement placement = node(root, PRO_E_HLE_PLACEMENT);
    ProSelection face = nullptr, r1 = nullptr, r2 = nullptr;
    try {
        auto resolve_hole_slot = [&](const char *slot, const J &ref_obj) -> ProSelection {
            try {
                return resolve(ref_obj);
            } catch (const std::exception &exc) {
                throw std::runtime_error(std::string("hole.") + slot + ": " + exc.what());
            }
        };
        face = resolve_hole_slot("placement", op["placement"]);
        double a = op.value("offset1", 0.0), b = op.value("offset2", 0.0);
        const bool auto_point_refs = op["placement"].is_object() &&
                                     op["placement"].value("kind", "") == "point_on_face" &&
                                     (!op.contains("reference1") || op["reference1"].is_null()) &&
                                     (!op.contains("reference2") || op["reference2"].is_null());
        if (auto_point_refs) {
            V primary = {0.0, 0.0, 1.0};
            if (!hole_plane_normal(face, primary, "placement"))
                throw std::runtime_error(
                    "hole.placement: point_on_face must resolve to a planar surface");
            // Choose the two principal datum planes most orthogonal to the placement normal.
            struct AxisChoice {
                const char *axis;
                int coord;
                double align;
            };
            AxisChoice axes[3] = {
                {"x", 0, fabs(primary[0])}, {"y", 1, fabs(primary[1])}, {"z", 2, fabs(primary[2])}};
            std::sort(axes, axes + 3,
                      [](const AxisChoice &u, const AxisChoice &v) { return u.align < v.align; });
            J ref1_auto = {{"kind", "datum_plane"}, {"axis", axes[0].axis}};
            J ref2_auto = {{"kind", "datum_plane"}, {"axis", axes[1].axis}};
            r1 = resolve_hole_slot("reference1", ref1_auto);
            r2 = resolve_hole_slot("reference2", ref2_auto);
            const auto &pt = op["placement"].at("point_mm");
            a = pt.at(axes[0].coord).get<double>();
            b = pt.at(axes[1].coord).get<double>();
        } else {
            if (!op.contains("reference1") || op["reference1"].is_null())
                throw std::runtime_error(
                    "hole.reference1 is required unless placement uses kind='point_on_face'");
            if (!op.contains("reference2") || op["reference2"].is_null())
                throw std::runtime_error(
                    "hole.reference2 is required unless placement uses kind='point_on_face'");
            r1 = resolve_hole_slot("reference1", op["reference1"]);
            r2 = resolve_hole_slot("reference2", op["reference2"]);
        }
        validate_hole_planes(face, r1, r2);
        seed_hole_edge_selections(face, r1, r2);
        ref(placement, PRO_E_HLE_PRIM_REF, face);
        integer(placement, PRO_E_HLE_PL_TYPE, PRO_HLE_PL_TYPE_LIN);
        ref(placement, PRO_E_HLE_DIM_REF1, r1);
        ref(placement, PRO_E_HLE_DIM_REF2, r2);
        integer(placement, PRO_E_HLE_PLC_ALIGN_OPT1,
                a == 0 ? PRO_HLE_PLC_ALIGN : PRO_HLE_PLC_NOT_ALIGN);
        integer(placement, PRO_E_HLE_PLC_ALIGN_OPT2,
                b == 0 ? PRO_HLE_PLC_ALIGN : PRO_HLE_PLC_NOT_ALIGN);
        real(placement, PRO_E_HLE_DIM_DIST1, a);
        real(placement, PRO_E_HLE_DIM_DIST2, b);
        integer(node(root, PRO_E_BODY), PRO_E_BODY_USE, PRO_BODY_USE_ALL);
        ProFeature f = create(root);
        CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
        double removed = before_volume - volume();
        log("HOLE_MATERIAL_REMOVED_MM3=%.12f\n", removed);
        if (removed <= std::max(1e-9, fabs(before_volume) * 1e-12))
            throw std::runtime_error("Hole removes no material; check reference offsets, "
                                     "placement, flip and overlap with existing holes");
        J axes = J::array();
        J geometry = J::array();
        CK(ProFeatureGeomitemVisit(&f, PRO_AXIS, collect_geom_ids, nullptr, &axes));
        for (const auto &axis : axes) {
            ProGeomitem item;
            CK(ProModelitemInit(board, axis["id"], PRO_AXIS, &item));
            ProGeomitemdata *data = nullptr;
            CK(ProGeomitemdataGet(&item, &data));
            Pro3dPnt start, end;
            CK(ProLinedataGet(data->data.p_curve_data, start, end));
            log("HOLE_AXIS id=%d start=%.9f,%.9f,%.9f end=%.9f,%.9f,%.9f\n", axis["id"].get<int>(),
                start[0], start[1], start[2], end[0], end[1], end[2]);
            geometry.push_back({{"id", axis["id"]}, {"start", xyz(start)}, {"end", xyz(end)}});
            CK(ProGeomitemdataFree(&data));
        }
        CK(ProElementFree(&root));
        ProSelectionFree(&face);
        ProSelectionFree(&r1);
        ProSelectionFree(&r2);
        remember(op, f);
        J basis = hole_depth_basis_json(f);
        J out = {{"feature_id", f.id},
                 {"material_removed_mm3", removed},
                 {"axes", geometry},
                 {"depth_basis", basis["depth_basis"]},
                 {"depth_scheme_code", basis["depth_scheme_code"]},
                 {"depth_scheme_query", basis["depth_scheme_query"]}};
        // Plain holes keep their old receipt; only a standard hole carries the
        // readback of the thread Creo really stored. The frozen receipt keys
        // (thread_metadata/thread_metadata_verified) are composed in Python from
        // this evidence plus the table identity.
        if (op.contains("standard") && !op["standard"].is_null())
            out["thread_readback"] = hole_thread_json(f, op);
        return out;
    } catch (...) {
        if (face)
            ProSelectionFree(&face);
        if (r1)
            ProSelectionFree(&r1);
        if (r2)
            ProSelectionFree(&r2);
        if (root)
            ProElementFree(&root);
        throw;
    }
}
void curve_collection_with_propagation(ProElement element, const J &refs, bool propagate_chain) {
    ProCollection coll;
    CK(ProCrvcollectionAlloc(&coll));
    for (auto item : refs) {
        ProSelection s = resolve(item);
        ProReference reference;
        CK(ProSelectionToReference(s, &reference));
        ProCrvcollinstr instr;
        CK(ProCrvcollinstrAlloc(PRO_CURVCOLL_ADD_ONE_INSTR, &instr));
        CK(ProCrvcollinstrReferenceAdd(instr, reference));
        CK(ProCrvcollectionInstructionAdd(coll, instr));
        CK(ProCrvcollinstrFree(instr));
        ProSelectionFree(&s);
    }
    if (propagate_chain) {
        ProCrvcollinstr tan_instr;
        CK(ProCrvcollinstrAlloc(PRO_CURVCOLL_ADD_TANGENT_INSTR, &tan_instr));
        CK(ProCrvcollectionInstructionAdd(coll, tan_instr));
        CK(ProCrvcollinstrFree(tan_instr));
    }
    CK(ProElementCollectionSet(element, coll));
    CK(ProCollectionFree(&coll));
}
void curve_collection(ProElement element, const J &refs) {
    curve_collection_with_propagation(element, refs, false);
}
// FEAT-051: per-operation material evidence for round/chamfer/draft. The two
// probes reuse the lightweight mass-property query the cut path already takes
// around feature creation; no extra full inspection runs per operation. Values
// are reported in mm^3 only when the model's length-unit scale to mm is known
// (native volume * scale^3); everything unestablished stays null and the raw
// query codes are preserved. Zero deltas are legal reported values.

// Keep the before-side probe for the shared tail and the single failure record.
VolumeProbe material_probe_before;
bool material_probe_active = false;
VolumeProbe probe_volume() {
    VolumeProbe probe;
    ProMassProperty property = {};
    probe.code = ProSolidMassPropertyWithDensityGet((ProSolid)board, nullptr,
                                                    PRO_MP_DENS_USE_ALWAYS, 1.0, &property);
    probe.ran = true;
    probe.native_volume = property.volume;
    probe.finite = std::isfinite(property.volume);
    log("VOLUME_PROBE code=%d native=%.12f\n", probe.code, probe.native_volume);
    return probe;
}
// `no_solid_confirmed` marks a verified material-free model (has_solid=false):
// the volume values then stay null with status not_applicable while the query
// codes keep whatever the probes actually returned. A missing after-side probe
// (failed operation) keeps its code null instead of inventing a result.
J material_observation_json(const VolumeProbe &before, bool after_ran, const VolumeProbe &after,
                            bool no_solid_confirmed) {
    auto units = inspect_length_units(board);
    MillimeterScale scale = length_scale_to_mm(board, units);
    const double factor = scale.scale * scale.scale * scale.scale;
    auto established = [&](const VolumeProbe &probe) {
        return probe.ran && probe.code == PRO_TK_NO_ERROR && probe.finite && scale.known;
    };
    J before_mm3 = nullptr, after_mm3 = nullptr, delta = nullptr;
    if (!no_solid_confirmed) {
        if (established(before))
            before_mm3 = before.native_volume * factor;
        if (after_ran && established(after))
            after_mm3 = after.native_volume * factor;
        if (!before_mm3.is_null() && !after_mm3.is_null())
            delta = after_mm3.get<double>() - before_mm3.get<double>();
    }
    const char *status =
        no_solid_confirmed ? "not_applicable" : (!delta.is_null() ? "measured" : "unknown");
    return {{"volume_before_mm3", before_mm3},
            {"volume_after_mm3", after_mm3},
            {"material_delta_mm3", delta},
            {"material_measurement",
             {{"status", status},
              {"before_query_code", before.ran ? J((int)before.code) : J(nullptr)},
              {"after_query_code", after_ran && after.ran ? J((int)after.code) : J(nullptr)}}}};
}

// BUG-191: guard every additive operation between regeneration and save.
// Only an independently confirmed absence of solid bodies establishes zero.
void verify_add_volume(J &result, bool had_solid, bool has_solid) {
    auto establish = [](J &volume, bool solid) {
        if (!solid)
            volume = 0.0;
        else if (!volume.is_number() || !std::isfinite(volume.get<double>()) ||
                 volume.get<double>() <= 0.0)
            volume = nullptr;
    };
    J &before = result.at("volume_before_mm3");
    J &after = result.at("volume_after_mm3");
    establish(before, had_solid);
    establish(after, has_solid);
    const bool measured = before.is_number() && after.is_number();
    J delta = nullptr, tolerance = nullptr;
    const char *reason = nullptr;
    if (measured) {
        const double difference = after.get<double>() - before.get<double>();
        const double limit = std::max(1e-6, before.get<double>() * 1e-12);
        delta = difference;
        tolerance = limit;
        if (!has_solid || difference < -limit)
            reason = had_solid ? "add_reduced_volume" : "add_produced_no_solid";
    } else {
        reason = "add_volume_unverified";
    }
    result["material_delta_mm3"] = delta;
    result["material_measurement"]["status"] = measured ? "measured" : "unknown";
    result["add_volume_check"] = {{"status", reason ? "failed" : "passed"},
                                  {"reason", reason ? J(reason) : J(nullptr)},
                                  {"tolerance_mm3", tolerance}};
    if (reason) {
        stage_operation_result(result);
        throw std::runtime_error(std::string(reason) + ": additive operation could not be saved " +
                                 "(volume before/after in mm3: " + before.dump() + "/" +
                                 after.dump() + ", tolerance: " + tolerance.dump() + ")");
    }
}
// Non-throwing tree navigation for readback: raw codes instead of exceptions,
// so a missing element degrades one field to unknown instead of failing the
// result of an already-created feature.
ProElement get_optional(ProElement root, std::initializer_list<int> ids, ProError *code) {
    std::vector<ProElempathItem> items;
    for (int id : ids) {
        ProElempathItem item = {};
        item.type = PRO_ELEM_PATH_ITEM_TYPE_ID;
        item.path_item.elem_id = (ProElemId)id;
        items.push_back(item);
    }
    ProElempath path = nullptr;
    *code = ProElempathAlloc(&path);
    if (!*code)
        *code = ProElempathDataSet(path, items.data(), (int)items.size());
    ProElement result = nullptr;
    if (!*code)
        *code = ProElemtreeElementGet(root, path, &result);
    if (path)
        ProElempathFree(&path);
    return result;
}
// W05: the request side is what the caller actually sent (null when
// validate_operations recorded an omission in defaulted_fields, because the
// operation it hands over already carries the applied default), and the
// effective side is read from the created feature's own tree. A through-all
// feature stores no blind value, so effective_depth_mm stays null there
// instead of repeating the 1 mm default. Unreadable paths keep their raw
// query code and never fabricate.
J extrude_depth_report(ProFeature &f, const J &op) {
    J defaulted = op.value("defaulted_fields", J::array());
    J block = {{"source", "unknown"},
               {"query_code", nullptr},
               {"requested_depth_type", nullptr},
               {"requested_depth_mm", nullptr},
               {"effective_depth_type", nullptr},
               {"effective_depth_mm", nullptr},
               {"defaulted_fields", defaulted}};
    bool type_omitted = false, depth_omitted = false;
    for (auto field : defaulted) {
        if (field == "depth_type")
            type_omitted = true;
        if (field == "depth")
            depth_omitted = true;
    }
    if (!type_omitted && op.contains("depth_type"))
        block["requested_depth_type"] = op["depth_type"];
    if (!depth_omitted && op.contains("depth"))
        block["requested_depth_mm"] = op["depth"];
    ProElement tree = nullptr;
    ProError code = ProFeatureElemtreeExtract(&f, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &tree);
    block["query_code"] = (int)code;
    if (code != PRO_TK_NO_ERROR)
        return block;
    block["source"] = "feature_tree";
    ProError path_code = PRO_TK_NO_ERROR;
    ProElement type_elem = get_optional(
        tree, {PRO_E_STD_EXT_DEPTH, PRO_E_EXT_DEPTH_TO, PRO_E_EXT_DEPTH_TO_TYPE}, &path_code);
    int type = 0;
    if (path_code == PRO_TK_NO_ERROR && type_elem &&
        !ProElementIntegerGet(type_elem, nullptr, &type)) {
        block["effective_depth_type"] = type == PRO_EXT_DEPTH_TO_ALL      ? "through_all"
                                        : type == PRO_EXT_DEPTH_TO_NEXT   ? "to_next"
                                        : type == PRO_EXT_DEPTH_TO_REF    ? "to_surface"
                                        : type == PRO_EXT_DEPTH_SYMMETRIC ? "symmetric"
                                                                          : "blind";
        if (type != PRO_EXT_DEPTH_TO_ALL && type != PRO_EXT_DEPTH_TO_NEXT &&
            type != PRO_EXT_DEPTH_TO_REF) {
            ProElement value_elem = get_optional(
                tree, {PRO_E_STD_EXT_DEPTH, PRO_E_EXT_DEPTH_TO, PRO_E_EXT_DEPTH_TO_VALUE},
                &path_code);
            double value = 0;
            if (path_code == PRO_TK_NO_ERROR && value_elem &&
                !ProElementDoubleGet(value_elem, nullptr, &value))
                block["effective_depth_mm"] = value;
            else
                block["query_code"] = (int)(path_code ? path_code : PRO_TK_GENERAL_ERROR);
        }
        ProError from_code = PRO_TK_NO_ERROR;
        ProElement from_type_elem = get_optional(
            tree, {PRO_E_STD_EXT_DEPTH, PRO_E_EXT_DEPTH_FROM, PRO_E_EXT_DEPTH_FROM_TYPE},
            &from_code);
        int from_type = 0;
        if (from_code == PRO_TK_NO_ERROR && from_type_elem &&
            !ProElementIntegerGet(from_type_elem, nullptr, &from_type)) {
            if (from_type == PRO_EXT_DEPTH_FROM_NEXT) {
                block["effective_depth2_type"] = "to_next";
                if (op.contains("depth2_type") && op["depth2_type"].is_string())
                    block["requested_depth2_type"] = op["depth2_type"];
            } else if (from_type == PRO_EXT_DEPTH_FROM_REF) {
                block["effective_depth2_type"] = "to_surface";
                if (op.contains("depth2_type") && op["depth2_type"].is_string())
                    block["requested_depth2_type"] = op["depth2_type"];
            } else if (from_type == PRO_EXT_DEPTH_FROM_BLIND) {
                block["effective_depth2_type"] = "blind";
                block["requested_depth2_mm"] =
                    op.contains("depth2") && op["depth2"].is_number() ? op["depth2"] : J(nullptr);
                ProElement from_val_elem = get_optional(
                    tree, {PRO_E_STD_EXT_DEPTH, PRO_E_EXT_DEPTH_FROM, PRO_E_EXT_DEPTH_FROM_VALUE},
                    &from_code);
                double from_val = 0;
                if (from_code == PRO_TK_NO_ERROR && from_val_elem &&
                    !ProElementDoubleGet(from_val_elem, nullptr, &from_val)) {
                    block["effective_depth2_mm"] = from_val;
                    if (block["effective_depth_mm"].is_number())
                        block["effective_total_depth_mm"] =
                            block["effective_depth_mm"].get<double>() + from_val;
                }
            }
        }
        // MCP-P10-05 (2026-12-05): both_sides=true / direction='symmetric' means
        // depth is the TOTAL span, not depth on each side. Publish the actual
        // interval on the sketch normal for every blind extrusion so the caller
        // never has to infer it from a no-material error message.
        {
            J span = {{"axis", "sketch_normal"},
                      {"source", "feature_tree"},
                      {"start", nullptr},
                      {"end", nullptr},
                      {"depth_meaning", "total_span"}};
            const bool symmetric = type == PRO_EXT_DEPTH_SYMMETRIC;
            if (type == PRO_EXT_DEPTH_TO_ALL) {
                span["source"] = "not_applicable";
                span["depth_meaning"] = "not_applicable";
                span["reason"] = "through_all_has_no_blind_span";
            } else if (type == PRO_EXT_DEPTH_TO_NEXT) {
                span["source"] = "not_applicable";
                span["depth_meaning"] = "not_applicable";
                span["reason"] = "to_next_has_no_blind_span";
            } else if (type == PRO_EXT_DEPTH_TO_REF) {
                span["source"] = "not_applicable";
                span["depth_meaning"] = "not_applicable";
                span["reason"] = "to_surface_has_no_blind_span";
            } else if (block["effective_depth_mm"].is_number()) {
                double value = block["effective_depth_mm"].get<double>();
                if (symmetric) {
                    span["start"] = -value / 2.0;
                    span["end"] = value / 2.0;
                } else {
                    const std::string direction = op.value("direction", "positive");
                    double back = 0.0;
                    if (block.contains("effective_depth2_mm") &&
                        block["effective_depth2_mm"].is_number())
                        back = block["effective_depth2_mm"].get<double>();
                    if (direction == "negative") {
                        span["start"] = -value;
                        span["end"] = back;
                    } else {
                        span["start"] = -back;
                        span["end"] = value;
                    }
                    if (back > 0.0)
                        span["depth_meaning"] = "two_sided_asymmetric";
                }
            } else {
                span["source"] = "unknown";
            }
            block["depth_span_mm"] = span;
        }
        if (op.contains("draft_angle") && op["draft_angle"].is_number()) {
            block["requested_draft_angle_deg"] = op["draft_angle"].get<double>();
            ProError drft_code = PRO_TK_NO_ERROR;
            ProElement drft_opt =
                get_optional(tree, {PRO_E_EXT_COMP_DRFT_ANG, PRO_E_EXT_DRFT_ANG}, &drft_code);
            int drft_enabled = PRO_EXT_DRFT_ANG_NO_DRAFT;
            if (drft_code == PRO_TK_NO_ERROR && drft_opt &&
                !ProElementIntegerGet(drft_opt, nullptr, &drft_enabled) &&
                drft_enabled == PRO_EXT_DRFT_ANG_DRAFT) {
                block["draft_enabled"] = true;
                ProElement drft_val = get_optional(
                    tree, {PRO_E_EXT_COMP_DRFT_ANG, PRO_E_EXT_DRFT_ANG_VAL}, &drft_code);
                double eff_deg = 0.0;
                if (drft_code == PRO_TK_NO_ERROR && drft_val &&
                    !ProElementDoubleGet(drft_val, nullptr, &eff_deg))
                    block["effective_draft_angle_deg"] = eff_deg;
            } else {
                block["draft_enabled"] = false;
            }
        }
    } else
        block["query_code"] = (int)(path_code ? path_code : PRO_TK_GENERAL_ERROR);
    ProFeatureElemtreeFree(&f, tree);
    return block;
}

J generic_cosmetic_thread(const J &op) {
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_THREAD);

    ProSelection surf = resolve(op.at("surface"));
    ref(root, PRO_E_THRD_SURF_NEW, surf);
    ProSelectionFree(&surf);

    double diam = op.at("thread_diameter").get<double>();
    real(root, PRO_E_THRD_DIAM_NEW, diam);

    ProSelection start_sel = resolve(op.at("start_ref"));
    ref(root, PRO_E_THRD_START_REF_NEW, start_sel);
    ProSelectionFree(&start_sel);

    ProElement dep = node(root, PRO_E_THRD_DEP_COMP_NEW);
    bool to_selected = op.contains("end_ref") && !op["end_ref"].is_null();
    CK(ProElementBooleanSet(node(dep, PRO_E_THRD_DEP_OPT_NEW),
                            to_selected ? PRO_B_TRUE : PRO_B_FALSE));
    if (to_selected) {
        ProSelection end_sel = resolve(op.at("end_ref"));
        ref(dep, PRO_E_THRD_END_REF, end_sel);
        ProSelectionFree(&end_sel);
    } else {
        integer(dep, PRO_E_THRD_FLIP_OPT_NEW,
                op.value("flip", false) ? PRO_COSTHREAD_THD_FLIP_OPT_FLIP
                                        : PRO_COSTHREAD_THD_FLIP_OPT_NORM);
        real(dep, PRO_E_THRD_DEP_VAL_NEW, op.at("depth").get<double>());
    }

    ProFeature f = {};
    try {
        f = create(root, PRO_FEAT_CR_DEFINE_MISS_ELEMS);
    } catch (...) {
        ProElementFree(&root);
        throw;
    }
    ProElementFree(&root);
    remember(op, f);
    J details = {
        {"feature_id", f.id},
        {"thread_diameter_mm", diam},
        {"depth_mode", to_selected ? "to_selected" : "blind"},
    };
    if (!to_selected)
        details["depth_mm"] = op.at("depth").get<double>();
    return details;
}

J generic_set_material(const J &op) {
    ProMdlType mdl_type = PRO_MDL_UNUSED;
    CK(ProMdlTypeGet(board, &mdl_type));
    if (mdl_type != PRO_MDL_PART)
        throw std::runtime_error("set_material requires a part model");
    std::string mat_name = op.at("name").get<std::string>();
    double density_g_cm3 = op.at("density_g_cm3").get<double>();

    auto len_units = inspect_length_units(board);
    auto len_scale = length_scale_to_mm(board, len_units);
    auto mass_reading = inspect_mass_unit(board);
    double g_per_mass = 1000.0;
    if (mass_reading.code == PRO_TK_NO_ERROR) {
        auto known_g = grams_per_mass_unit(mass_reading.unit.name);
        if (known_g.has_value() && *known_g > 0.0)
            g_per_mass = *known_g;
    }
    double mm_per_len = (len_scale.known && len_scale.scale > 0.0) ? len_scale.scale : 1.0;
    // density_g_cm3 * 1e-3 g/mm^3 -> native_mass_unit / native_len_unit^3
    double native_density =
        (density_g_cm3 * 1e-3) / g_per_mass * (mm_per_len * mm_per_len * mm_per_len);

    ProName wname = {};
    std::wstring wupper = wide(mat_name);
    for (auto &ch : wupper)
        ch = (wchar_t)towupper(ch);
    wcscpy_s(wname, wupper.c_str());
    ProMaterialdata mdata = {};
    mdata.mass_density = native_density;
    if (op.contains("young_modulus_mpa") && op["young_modulus_mpa"].is_number())
        mdata.young_modulus = op["young_modulus_mpa"].get<double>();
    if (op.contains("poisson_ratio") && op["poisson_ratio"].is_number())
        mdata.poisson_ratio = op["poisson_ratio"].get<double>();

    ProMaterial mat = {};
    ProError err = ProMaterialCreate((ProSolid)board, wname, &mdata, &mat);
    if (err == PRO_TK_E_FOUND) {
        wcscpy_s(mat.matl_name, wname);
        mat.part = (ProSolid)board;
        ProMaterialItem mat_item = {};
        CK(ProModelitemByNameInit(board, PRO_RP_MATERIAL, wname, &mat_item));
        ProParamvalue pv = {};
        pv.type = PRO_PARAM_DOUBLE;
        pv.value.d_val = native_density;
        CK(ProMaterialPropertySet(&mat_item, PRO_MATPROP_MASS_DENSITY, &pv, nullptr));
        if (op.contains("young_modulus_mpa") && op["young_modulus_mpa"].is_number()) {
            pv.value.d_val = op["young_modulus_mpa"].get<double>();
            CK(ProMaterialPropertySet(&mat_item, PRO_MATPROP_YOUNG_MODULUS, &pv, nullptr));
        }
        if (op.contains("poisson_ratio") && op["poisson_ratio"].is_number()) {
            pv.value.d_val = op["poisson_ratio"].get<double>();
            CK(ProMaterialPropertySet(&mat_item, PRO_MATPROP_POISSON_RATIO, &pv, nullptr));
        }
    } else {
        check(err, "MaterialCreate");
    }
    CK(ProMaterialCurrentSet(&mat));
    CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
    return {{"material_name", mat_name},
            {"density_g_cm3", density_g_cm3},
            {"native_mass_density", native_density},
            {"grams_per_mass_unit", g_per_mass}};
}
// FEAT-051: applied_set_count is proven only by the created feature's own
// element tree; the requested input count is reported separately and never
// presented as evidence (no input echo, no full-model edge-count difference).
