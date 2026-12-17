#pragma once

#include "assembly_units.h"

#include <ProAsmcomp.h>
#include <ProAsmcomppath.h>
#include <ProSolid.h>
#include <ProSolidBody.h>
#include <ProSurface.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

// FEAT-078: project tessellated, trimmed material faces into the requested
// frame. The regeneration outline can include cut and revolve envelopes.
// FEAT-120: an assembly also keeps one box per component occurrence and the
// point/component behind every envelope extreme, so an out-of-tolerance
// extreme can be traced to the instance that owns it.
namespace solid_bounds {
inline constexpr double target_chord_mm = 0.001;
inline constexpr int max_faces = 20000;
inline constexpr int max_facets = 4000000;
inline constexpr int max_occurrences = 4096;
//: FEAT-120: how many per-component boxes are published. A larger assembly
//: still reports the envelope and the extremes; only the box list is capped.
inline constexpr int max_component_boxes = 1024;
//: FEAT-120 range 2: cylinder faces per component and in total are capped so a
//: large assembly cannot turn the hole-axis audit into an unbounded response.
inline constexpr int max_cylinder_axes_per_component = 64;
inline constexpr int max_cylinder_axes = 512;
//: The native regeneration outline and the tessellated bounds are measured from
//: different representations; the chord height is the declared tessellation
//: error, so a small tolerance keeps tiny legitimate differences consistent.
inline constexpr double outline_tolerance_mm = 0.05;
inline constexpr double infinity = std::numeric_limits<double>::infinity();

//: FEAT-120 range 2: one cylinder face transformed into world millimetres.
//: ``span`` is measured along ``axis`` from ``origin`` using the face's own
//: tessellated vertices, so it describes this face, not the whole hole.
struct CylinderAxis {
    int surface_id = -1;
    double origin[3]{};
    double axis[3]{0.0, 0.0, 1.0};
    double radius = 0.0;
    double span[2]{0.0, 0.0};
    bool span_known = false;
};

struct Bounds {
    double lo[3]{infinity, infinity, infinity};
    double hi[3]{-infinity, -infinity, -infinity};
    // FEAT-120: the tessellated vertex that produced each extreme. Without it
    // an envelope extreme can only be reported as a number, never traced back
    // to a point or to the component that owns it.
    double lo_point[3][3]{};
    double hi_point[3][3]{};
    //: FEAT-120 range 3: the surface that owns the extreme vertex.
    int lo_surface[3]{-1, -1, -1};
    int hi_surface[3]{-1, -1, -1};
    int faces = 0;
    int facets = 0;
    int occurrences = 0;
    const char *reason = nullptr;
    ProError code = PRO_TK_NO_ERROR;

    ProError fail(const char *why, ProError raw_code = PRO_TK_NO_ERROR) {
        if (!reason) {
            reason = why;
            code = raw_code;
        }
        return PRO_TK_GENERAL_ERROR;
    }
};

//: FEAT-120: fold one occurrence's box into the envelope, keeping the vertex
//: that produced every extreme.
inline void merge_bounds(Bounds &into, const Bounds &from) {
    for (int axis = 0; axis < 3; ++axis) {
        if (from.lo[axis] < into.lo[axis]) {
            into.lo[axis] = from.lo[axis];
            into.lo_surface[axis] = from.lo_surface[axis];
            for (int k = 0; k < 3; ++k)
                into.lo_point[axis][k] = from.lo_point[axis][k];
        }
        if (from.hi[axis] > into.hi[axis]) {
            into.hi[axis] = from.hi[axis];
            into.hi_surface[axis] = from.hi_surface[axis];
            for (int k = 0; k < 3; ++k)
                into.hi_point[axis][k] = from.hi_point[axis][k];
        }
    }
    into.faces += from.faces;
    into.facets += from.facets;
}

// Row-vector direction transform: the linear part only (no translation), then
// normalized. Used to carry a cylinder axis from part coordinates into the
// occurrence's world frame.
inline bool transform_direction(const ProMatrix matrix, const double direction[3], double out[3]) {
    out[0] =
        direction[0] * matrix[0][0] + direction[1] * matrix[1][0] + direction[2] * matrix[2][0];
    out[1] =
        direction[0] * matrix[0][1] + direction[1] * matrix[1][1] + direction[2] * matrix[2][1];
    out[2] =
        direction[0] * matrix[0][2] + direction[1] * matrix[1][2] + direction[2] * matrix[2][2];
    const double length = std::sqrt(out[0] * out[0] + out[1] * out[1] + out[2] * out[2]);
    if (!std::isfinite(length) || length <= 0.0)
        return false;
    for (int axis = 0; axis < 3; ++axis)
        out[axis] /= length;
    return true;
}

//: FEAT-120: one component occurrence measured in root coordinates.
struct ComponentBox {
    int feature_id = -1;
    int depth = 0;
    std::vector<int> path;
    Bounds bounds;
    //: FEAT-120 range 2: cylinder faces of this occurrence in world mm.
    std::vector<CylinderAxis> cylinders;
    bool cylinders_truncated = false;
    bool measured = false;
};

struct Mesh {
    ProTessellation tessellation = nullptr;
    Pro3dPnt *vertices = nullptr;
    ProTriangle *facets = nullptr;

    ~Mesh() {
        if (vertices)
            ProArrayFree((ProArray *)&vertices);
        if (facets)
            ProArrayFree((ProArray *)&facets);
        if (tessellation)
            ProTessellationFree(tessellation);
    }
};

struct PartScan {
    Bounds &bounds;
    const ProMatrix &to_mm;
    ProSurfaceTessellationInput input = nullptr;
    //: Non-null only for an assembly occurrence scan; a standalone part keeps
    //: the existing bounds-only path.
    std::vector<CylinderAxis> *cylinders = nullptr;
    bool cylinders_truncated = false;
};

inline ProError visit_face(ProSurface face, ProError status, ProAppData data) {
    auto &scan = *static_cast<PartScan *>(data);
    auto &bounds = scan.bounds;
    if (status)
        return bounds.fail("surface_visit_failed", status);
    if (++bounds.faces > max_faces)
        return bounds.fail("face_budget_exceeded");
    Mesh mesh;
    ProError code = ProSurfaceTessellationGet(face, scan.input, &mesh.tessellation);
    if (code || !mesh.tessellation)
        return bounds.fail("surface_tessellation_failed", code);
    int vertices = 0, facets = 0;
    if ((code = ProTessellationVerticesGet(mesh.tessellation, &mesh.vertices)) || !mesh.vertices ||
        (code = ProTessellationFacetsGet(mesh.tessellation, &mesh.facets)) || !mesh.facets ||
        (code = ProArraySizeGet((ProArray)mesh.vertices, &vertices)) ||
        (code = ProArraySizeGet((ProArray)mesh.facets, &facets)) || vertices <= 0 || facets <= 0)
        return bounds.fail("surface_mesh_unavailable", code);
    if (facets > max_facets - bounds.facets)
        return bounds.fail("facet_budget_exceeded");
    bounds.facets += facets;
    int surface_id = -1;
    ProSurfaceIdGet(face, &surface_id);
    // FEAT-120 range 2: a cylinder face contributes its world axis and radius.
    // Only an assembly occurrence asks for this, so a standalone part pays
    // nothing and keeps its existing bounds-only path.
    bool is_cylinder = false;
    double cylinder_origin[3] = {}, cylinder_axis[3] = {0.0, 0.0, 1.0};
    double cylinder_radius = 0.0, cylinder_min = infinity, cylinder_max = -infinity;
    if (scan.cylinders) {
        ProGeomitemdata *surface_data = nullptr;
        if (ProSurfaceDataGet(face, &surface_data) == PRO_TK_NO_ERROR && surface_data) {
            if (surface_data->obj_type == PRO_SURFACE && surface_data->data.p_surface_data &&
                surface_data->data.p_surface_data->type == PRO_SRF_CYL) {
                const ProCylinderdata &cylinder =
                    surface_data->data.p_surface_data->srf_shape.cylinder;
                cylinder_radius = cylinder.radius;
                transform_point(scan.to_mm, cylinder.origin, cylinder_origin);
                const double raw[3] = {cylinder.e3[0], cylinder.e3[1], cylinder.e3[2]};
                is_cylinder = transform_direction(scan.to_mm, raw, cylinder_axis);
            }
            ProGeomitemdataFree(&surface_data);
        }
    }
    // Only points referenced by a trimmed face's triangles are eligible.
    for (int i = 0; i < facets; ++i) {
        for (int index : mesh.facets[i]) {
            if (index < 0 || index >= vertices)
                return bounds.fail("invalid_surface_mesh");
            double point[3];
            transform_point(scan.to_mm, mesh.vertices[index], point);
            for (int axis = 0; axis < 3; ++axis) {
                if (!std::isfinite(point[axis]))
                    return bounds.fail("invalid_surface_mesh");
                if (point[axis] < bounds.lo[axis]) {
                    bounds.lo[axis] = point[axis];
                    bounds.lo_surface[axis] = surface_id;
                    for (int k = 0; k < 3; ++k)
                        bounds.lo_point[axis][k] = point[k];
                }
                if (point[axis] > bounds.hi[axis]) {
                    bounds.hi[axis] = point[axis];
                    bounds.hi_surface[axis] = surface_id;
                    for (int k = 0; k < 3; ++k)
                        bounds.hi_point[axis][k] = point[k];
                }
            }
            if (is_cylinder) {
                const double relative[3] = {point[0] - cylinder_origin[0],
                                            point[1] - cylinder_origin[1],
                                            point[2] - cylinder_origin[2]};
                const double t = relative[0] * cylinder_axis[0] + relative[1] * cylinder_axis[1] +
                                 relative[2] * cylinder_axis[2];
                cylinder_min = std::min(cylinder_min, t);
                cylinder_max = std::max(cylinder_max, t);
            }
        }
    }
    if (is_cylinder) {
        if (scan.cylinders->size() >= (size_t)max_cylinder_axes_per_component) {
            scan.cylinders_truncated = true;
        } else {
            CylinderAxis entry;
            entry.surface_id = surface_id;
            entry.radius = cylinder_radius;
            for (int axis = 0; axis < 3; ++axis) {
                entry.origin[axis] = cylinder_origin[axis];
                entry.axis[axis] = cylinder_axis[axis];
            }
            if (std::isfinite(cylinder_min) && std::isfinite(cylinder_max) &&
                cylinder_max > cylinder_min) {
                entry.span[0] = cylinder_min;
                entry.span[1] = cylinder_max;
                entry.span_known = true;
            }
            scan.cylinders->push_back(entry);
        }
    }
    return PRO_TK_NO_ERROR;
}

inline ProError scan_part(ProSolid part, const ProMatrix &to_mm, Bounds &bounds,
                          std::vector<CylinderAxis> *cylinders = nullptr,
                          bool *cylinders_truncated = nullptr) {
    double largest_projection_scale = 0.0;
    for (int axis = 0; axis < 3; ++axis)
        largest_projection_scale = std::max(
            largest_projection_scale, std::hypot(to_mm[0][axis], to_mm[1][axis], to_mm[2][axis]));
    if (!std::isfinite(largest_projection_scale) || largest_projection_scale <= 0.0)
        return bounds.fail("invalid_component_transform");

    if (cylinders)
        cylinders->clear();
    if (cylinders_truncated)
        *cylinders_truncated = false;
    PartScan scan{bounds, to_mm, nullptr, cylinders, false};
    ProSolidBody *bodies = nullptr;
    int count = 0;
    ProError code = ProSolidBodiesCollect(part, &bodies);
    if (!code && bodies)
        code = ProArraySizeGet((ProArray)bodies, &count);
    if (code)
        bounds.fail("body_query_failed", code);
    for (int i = 0; i < count && !bounds.reason; ++i) {
        ProSolidBodyState state;
        if ((code = ProSolidBodyStateGet(&bodies[i], &state))) {
            bounds.fail("body_state_failed", code);
            break;
        }
        if (state != PRO_BODY_STATE_ACTIVE)
            continue;
        ProBoolean construction = PRO_B_FALSE;
        if ((code = ProSolidBodyIsConstruction(&bodies[i], &construction))) {
            bounds.fail("body_type_failed", code);
            break;
        }
        if (construction == PRO_B_TRUE)
            continue;
        if (!scan.input) {
            code = ProSurfacetessellationinputAlloc(&scan.input);
            if (!code)
                code = ProSurfacetessellationinputChordheightSet(
                    scan.input, target_chord_mm / largest_projection_scale);
            if (code || !scan.input) {
                bounds.fail("surface_tessellation_setup_failed", code);
                break;
            }
        }
        code = ProSolidBodySurfaceVisit(&bodies[i], visit_face, &scan);
        if (code && code != PRO_TK_E_NOT_FOUND)
            bounds.fail("surface_visit_failed", code);
    }
    if (scan.input)
        ProSurfacetessellationinputFree(scan.input);
    if (bodies)
        ProArrayFree((ProArray *)&bodies);
    if (cylinders_truncated)
        *cylinders_truncated = scan.cylinders_truncated;
    return bounds.reason ? PRO_TK_GENERAL_ERROR : PRO_TK_NO_ERROR;
}

struct AssemblyScan {
    Bounds &bounds;
    ProSolid root;
    double root_scale;
    ProIdTable path_ids{};
    int depth = 0;
    // FEAT-120: one entry per part occurrence, in visit order.
    std::vector<ComponentBox> components;
};

inline ProError visit_assembly_feature(ProFeature *feature, ProError status, ProAppData data) {
    auto &scan = *static_cast<AssemblyScan *>(data);
    auto &bounds = scan.bounds;
    if (status)
        return bounds.fail("component_visit_failed", status);
    ProFeattype type;
    ProError code = ProFeatureTypeGet(feature, &type);
    if (code)
        return bounds.fail("component_type_failed", code);
    if (type != PRO_FEAT_COMPONENT && type != PRO_FEAT_ASSEM_CUT)
        return PRO_TK_NO_ERROR;
    ProFeatStatus state;
    if ((code = ProFeatureStatusGet(feature, &state)))
        return bounds.fail("component_status_failed", code);
    if (state == PRO_FEAT_SUPPRESSED || state == PRO_FEAT_FAMTAB_SUPPRESSED ||
        state == PRO_FEAT_SIMP_REP_SUPPRESSED || state == PRO_FEAT_PROG_SUPPRESSED)
        return PRO_TK_NO_ERROR;
    if (type == PRO_FEAT_ASSEM_CUT)
        return bounds.fail("assembly_context_cut");
    if (state != PRO_FEAT_ACTIVE)
        return bounds.fail("component_inactive");
    if (++bounds.occurrences > max_occurrences || scan.depth == PRO_MAX_ASSEM_LEVEL)
        return bounds.fail("assembly_budget_exceeded");

    ProMdl model = nullptr;
    ProMdlType model_type;
    if ((code = ProAsmcompMdlGet((ProAsmcomp *)feature, &model)) || !model ||
        (code = ProMdlTypeGet(model, &model_type)))
        return bounds.fail("component_model_unavailable", code);
    scan.path_ids[scan.depth++] = feature->id;
    if (model_type == PRO_MDL_ASSEMBLY) {
        code = ProSolidFeatVisit((ProSolid)model, visit_assembly_feature, nullptr, &scan);
        if (code)
            bounds.fail("component_visit_failed", code);
    } else if (model_type == PRO_MDL_PART) {
        ProAsmcomppath path;
        ProMatrix to_mm;
        if ((code = ProAsmcomppathInit(scan.root, scan.path_ids, scan.depth, &path)) ||
            (code = ProAsmcomppathTrfGet(&path, PRO_B_TRUE, to_mm))) {
            bounds.fail("component_transform_failed", code);
        } else {
            // The bottom-up matrix maps native part coordinates into native
            // root coordinates. Scaling its output columns converts to mm.
            for (auto &row : to_mm)
                for (int axis = 0; axis < 3; ++axis)
                    row[axis] *= scan.root_scale;
            if (!matrix_entries_finite(to_mm))
                bounds.fail("invalid_component_transform");
            else {
                // FEAT-120: measure the occurrence on its own, so the envelope
                // stays the union of the component boxes and every extreme can
                // name the component that produced it.
                Bounds local;
                std::vector<CylinderAxis> cylinders;
                bool cylinders_truncated = false;
                ProError scan_code =
                    scan_part((ProSolid)model, to_mm, local, &cylinders, &cylinders_truncated);
                ComponentBox box;
                box.feature_id = feature->id;
                box.depth = scan.depth;
                box.path.assign(scan.path_ids, scan.path_ids + scan.depth);
                box.measured = !local.reason && local.facets > 0;
                box.bounds = local;
                box.cylinders = std::move(cylinders);
                box.cylinders_truncated = cylinders_truncated;
                if (scan.components.size() < (size_t)max_component_boxes)
                    scan.components.push_back(box);
                if (local.reason)
                    bounds.fail(local.reason, local.code);
                else if (scan_code != PRO_TK_NO_ERROR)
                    bounds.fail("surface_visit_failed", scan_code);
                else
                    merge_bounds(bounds, local);
            }
        }
    } else {
        bounds.fail("unsupported_component_model");
    }
    --scan.depth;
    return bounds.reason ? PRO_TK_GENERAL_ERROR : PRO_TK_NO_ERROR;
}

inline void publish_components(nlohmann::json &inspection,
                               const std::vector<ComponentBox> &components, const Bounds &bounds,
                               bool measured);

inline void inspect(ProSolid model, bool assembly, const MillimeterScale &scale,
                    nlohmann::json &inspection) {
    Bounds bounds;
    std::vector<ComponentBox> components;
    if (!scale.known) {
        bounds.fail("unknown_length_unit");
    } else if (assembly) {
        AssemblyScan scan{bounds, model, scale.scale};
        const ProError code = ProSolidFeatVisit(model, visit_assembly_feature, nullptr, &scan);
        if (code)
            bounds.fail("component_visit_failed", code);
        components = std::move(scan.components);
    } else {
        const ProMatrix to_mm = {
            {scale.scale, 0, 0, 0}, {0, scale.scale, 0, 0}, {0, 0, scale.scale, 0}, {0, 0, 0, 1}};
        scan_part(model, to_mm, bounds);
    }
    inspection["bounding_box_source"] = "solid_face_tessellation";
    const bool measured = !bounds.reason && bounds.facets > 0;
    inspection["bounding_box_status"] = {
        {"state", bounds.reason   ? "unavailable"
                  : bounds.facets ? "measured"
                                  : "no_solid"},
        {"reason", bounds.reason ? nlohmann::json(bounds.reason) : nlohmann::json(nullptr)},
        {"query_code", (measured || bounds.code != PRO_TK_NO_ERROR)
                           ? nlohmann::json(static_cast<int>(bounds.code))
                           : nlohmann::json(nullptr)},
        {"basis", measured ? nlohmann::json("tessellated_solid_union") : nlohmann::json(nullptr)},
        {"target_chord_height_mm", target_chord_mm},
        {"measurement_method", measured ? nlohmann::json("tessellated") : nlohmann::json(nullptr)},
        {"method_error_bound_mm",
         measured ? nlohmann::json(target_chord_mm) : nlohmann::json(nullptr)},
        {"error_bound_direction", measured ? nlohmann::json("inward") : nlohmann::json(nullptr)},
    };
    if (!bounds.reason && bounds.facets)
        inspection["bounding_box_mm"] = {
            {"min", bounds.lo},
            {"max", bounds.hi},
            {"size",
             {bounds.hi[0] - bounds.lo[0], bounds.hi[1] - bounds.lo[1],
              bounds.hi[2] - bounds.lo[2]}},
        };
    // FEAT-120: the kernel's own regeneration outline beside the tessellated
    // bounds. The audit compares this third representation instead of treating
    // the tessellation as the only measurement; a difference is published, not
    // hidden. Datums/curves are excluded so a datum plane's display extent is
    // not mistaken for material.
    if (scale.known) {
        ProMatrix identity = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
        ProSolidOutlExclTypes excludes[] = {PRO_OUTL_EXC_DATUM_PLANE, PRO_OUTL_EXC_DATUM_POINT,
                                            PRO_OUTL_EXC_DATUM_CSYS, PRO_OUTL_EXC_DATUM_AXES,
                                            PRO_OUTL_EXC_ALL_CRVS};
        Pro3dPnt corners[2] = {};
        const ProError outline_code = ProSolidOutlineCompute(model, identity, excludes, 5, corners);
        nlohmann::json outline = {{"available", outline_code == PRO_TK_NO_ERROR},
                                  {"query_code", (int)outline_code},
                                  {"basis", "regeneration_outline"}};
        if (outline_code == PRO_TK_NO_ERROR) {
            double lo[3] = {infinity, infinity, infinity};
            double hi[3] = {-infinity, -infinity, -infinity};
            for (int axis = 0; axis < 3; ++axis) {
                const double first = corners[0][axis] * scale.scale;
                const double second = corners[1][axis] * scale.scale;
                lo[axis] = std::min(first, second);
                hi[axis] = std::max(first, second);
            }
            outline["min"] = {lo[0], lo[1], lo[2]};
            outline["max"] = {hi[0], hi[1], hi[2]};
            outline["size"] = {hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]};
            if (measured) {
                double delta = 0.0;
                double extent = 0.0;
                for (int axis = 0; axis < 3; ++axis) {
                    delta = std::max(delta, std::fabs(lo[axis] - bounds.lo[axis]));
                    delta = std::max(delta, std::fabs(hi[axis] - bounds.hi[axis]));
                    extent = std::max(extent, hi[axis] - lo[axis]);
                }
                // BUG-269: the fixed 0.05 mm gate misreported revolved parts whose
                // tessellated silhouette lags the exact regeneration outline. Screen
                // with the declared chord height plus a 0.05% envelope allowance
                // instead of a constant, so the comparison still catches a real
                // envelope error without flagging a tessellation-only difference.
                const double outline_tol_mm =
                    std::max({outline_tolerance_mm, 2.0 * target_chord_mm, 5.0e-4 * extent});
                inspection["outline_vs_tessellation"] = {
                    {"state", delta <= outline_tol_mm ? "consistent" : "mismatch"},
                    {"max_delta_mm", delta},
                    {"tolerance_mm", outline_tol_mm},
                    {"tolerance_basis",
                     "max(0.05, 2*target_chord_height_mm, 0.0005*max_envelope_extent_mm)"},
                    {"basis", "native_regeneration_outline_minus_tessellated_bounds"},
                };
            }
        }
        inspection["native_outline_mm"] = outline;
    }
    // FEAT-120: the per-component audit. It is published for an assembly even
    // when the envelope failed, because a component that could not be measured
    // is exactly the evidence an envelope anomaly needs.
    // FEAT-143: parts also publish the six-direction tessellated extreme points
    // (min/max value_mm, point_mm, surface_id) so callers can verify true
    // trimmed-surface extremes on B-spline/lofted parts alongside
    // native_outline_mm without exporting STL.
    if (assembly) {
        publish_components(inspection, components, bounds, measured);
    } else if (measured) {
        static const char *axes[3] = {"x", "y", "z"};
        nlohmann::json extremes = nlohmann::json::object();
        for (int axis = 0; axis < 3; ++axis) {
            extremes[axes[axis]] = {
                {"min",
                 {{"value_mm", bounds.lo[axis]},
                  {"point_mm",
                   {bounds.lo_point[axis][0], bounds.lo_point[axis][1], bounds.lo_point[axis][2]}},
                  {"surface_id", bounds.lo_surface[axis]},
                  {"source", "solid_face_tessellation"}}},
                {"max",
                 {{"value_mm", bounds.hi[axis]},
                  {"point_mm",
                   {bounds.hi_point[axis][0], bounds.hi_point[axis][1], bounds.hi_point[axis][2]}},
                  {"surface_id", bounds.hi_surface[axis]},
                  {"source", "solid_face_tessellation"}}},
            };
        }
        inspection["bounding_box_extremes"] = extremes;
    }
}

//: FEAT-120: per-component boxes, the component behind every envelope extreme
//: and the envelope/union self-check.
inline void publish_components(nlohmann::json &inspection,
                               const std::vector<ComponentBox> &components, const Bounds &bounds,
                               bool measured) {
    nlohmann::json boxes = nlohmann::json::array();
    int measured_count = 0;
    for (const ComponentBox &box : components) {
        if (box.measured)
            ++measured_count;
        nlohmann::json entry = {
            {"feature_id", box.feature_id},
            {"path", box.path},
            {"depth", box.depth},
            {"state", box.measured ? "measured" : (box.bounds.reason ? "unavailable" : "no_solid")},
            {"reason",
             box.bounds.reason ? nlohmann::json(box.bounds.reason) : nlohmann::json(nullptr)},
            {"faces", box.bounds.faces},
            {"facets", box.bounds.facets},
            {"cylindrical_axis_count", (int)box.cylinders.size()},
            {"cylindrical_axes_truncated", box.cylinders_truncated},
            {"source", "solid_face_tessellation"},
        };
        if (box.measured)
            entry["bounding_box_mm"] = {
                {"min", box.bounds.lo},
                {"max", box.bounds.hi},
                {"size",
                 {box.bounds.hi[0] - box.bounds.lo[0], box.bounds.hi[1] - box.bounds.lo[1],
                  box.bounds.hi[2] - box.bounds.lo[2]}},
            };
        boxes.push_back(entry);
    }
    inspection["component_bounds"] = {
        {"source", "solid_face_tessellation"},
        {"applicability", "assembly_only"},
        {"component_count", (int)components.size()},
        {"measured_component_count", measured_count},
        {"truncated", (int)components.size() >= max_component_boxes},
        {"items", boxes},
    };
    // FEAT-120 range 2: one flat, bounded list of world-space cylinder axes.
    // These are cylinder faces, not necessarily holes: a boss and a hole look
    // the same from the surface data, so the block names the face it measured.
    nlohmann::json axis_items = nlohmann::json::array();
    int axis_count = 0;
    bool axes_truncated = false;
    for (const ComponentBox &box : components) {
        if (box.cylinders_truncated)
            axes_truncated = true;
        for (const CylinderAxis &axis : box.cylinders) {
            ++axis_count;
            if (axis_items.size() >= (size_t)max_cylinder_axes) {
                axes_truncated = true;
                break;
            }
            nlohmann::json item = {
                {"feature_id", box.feature_id},
                {"path", box.path},
                {"depth", box.depth},
                {"surface_id", axis.surface_id},
                {"radius_mm", axis.radius},
                {"axis_world", {axis.axis[0], axis.axis[1], axis.axis[2]}},
                {"origin_mm", {axis.origin[0], axis.origin[1], axis.origin[2]}},
                {"state", "measured"},
                {"basis", "surface_cylinder_data_transformed_by_occurrence"},
            };
            if (axis.span_known) {
                const double start[3] = {axis.origin[0] + axis.axis[0] * axis.span[0],
                                         axis.origin[1] + axis.axis[1] * axis.span[0],
                                         axis.origin[2] + axis.axis[2] * axis.span[0]};
                const double end[3] = {axis.origin[0] + axis.axis[0] * axis.span[1],
                                       axis.origin[1] + axis.axis[1] * axis.span[1],
                                       axis.origin[2] + axis.axis[2] * axis.span[1]};
                item["span_mm"] = {axis.span[0], axis.span[1]};
                item["start_mm"] = {start[0], start[1], start[2]};
                item["end_mm"] = {end[0], end[1], end[2]};
            }
            axis_items.push_back(item);
        }
    }
    inspection["component_cylindrical_axes"] = {
        {"source", "solid_face_tessellation"},
        {"applicability", "assembly_only"},
        {"axis_count", axis_count},
        {"returned_count", (int)axis_items.size()},
        {"truncated", axes_truncated},
        {"basis", "surface_cylinder_data_transformed_by_occurrence"},
        {"note", "cylinder faces, not necessarily holes; span_mm is measured from the face "
                 "vertices along axis_world starting at origin_mm"},
        {"items", axis_items},
    };
    if (!measured)
        return;
    // The envelope extreme per axis, with the point that produced it and the
    // component that owns it - the reverse lookup an out-of-tolerance extreme
    // needs.
    static const char *axes[3] = {"x", "y", "z"};
    nlohmann::json extremes = nlohmann::json::object();
    for (int axis = 0; axis < 3; ++axis) {
        const ComponentBox *low_owner = nullptr, *high_owner = nullptr;
        for (const ComponentBox &box : components) {
            if (!box.measured)
                continue;
            if (!low_owner || box.bounds.lo[axis] < low_owner->bounds.lo[axis])
                low_owner = &box;
            if (!high_owner || box.bounds.hi[axis] > high_owner->bounds.hi[axis])
                high_owner = &box;
        }
        nlohmann::json entry = nlohmann::json::object();
        if (low_owner)
            entry["min"] = {
                {"value_mm", low_owner->bounds.lo[axis]},
                {"point_mm", low_owner->bounds.lo_point[axis]},
                {"feature_id", low_owner->feature_id},
                {"surface_id", low_owner->bounds.lo_surface[axis]},
                {"path", low_owner->path},
            };
        if (high_owner)
            entry["max"] = {
                {"value_mm", high_owner->bounds.hi[axis]},
                {"point_mm", high_owner->bounds.hi_point[axis]},
                {"feature_id", high_owner->feature_id},
                {"surface_id", high_owner->bounds.hi_surface[axis]},
                {"path", high_owner->path},
            };
        extremes[axes[axis]] = entry;
    }
    inspection["bounding_box_extremes"] = extremes;
    // Envelope self-check: the published envelope must be the union of the
    // component boxes. A difference means the two were measured differently.
    double delta = 0.0;
    bool consistent = true;
    for (int axis = 0; axis < 3; ++axis) {
        double lo = infinity, hi = -infinity;
        for (const ComponentBox &box : components) {
            if (!box.measured)
                continue;
            lo = std::min(lo, box.bounds.lo[axis]);
            hi = std::max(hi, box.bounds.hi[axis]);
        }
        if (lo == infinity)
            continue;
        delta = std::max(delta, std::fabs(lo - bounds.lo[axis]));
        delta = std::max(delta, std::fabs(hi - bounds.hi[axis]));
        if (std::fabs(lo - bounds.lo[axis]) > 1e-9 || std::fabs(hi - bounds.hi[axis]) > 1e-9)
            consistent = false;
    }
    inspection["envelope_consistency"] = {
        {"state", consistent ? "consistent" : "mismatch"},
        {"max_delta_mm", delta},
        {"basis", "union_of_component_boxes"},
    };
}
} // namespace solid_bounds
