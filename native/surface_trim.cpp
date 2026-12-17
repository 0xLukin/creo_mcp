#include "pch.h"
#include "generic_api.h"
#include "inspection_units.h"
#include "assembly_units.h"
#include "quilt_query.h"
#include "surface_measure.h"
// surface_trim.cpp — FEAT-039/S02: the high-level surface trim.
//
// Contract: docs/development/G5-NATIVE-CONTRACT.md §2.3 (the documented
// ProTrim.h trees), §3.3 (first-release boundary), §4.4.2/§4.5 (measurement and
// retained-side fields). This module reuses the S01 quilt reference resolution
// and the shared quilt measurement; it never enumerates quilts itself and never
// invents a retained side.
//
// Two documented variants are built: "Use Quilt" (tool = quilt or datum plane)
// and "Use Curve" (tool = one curve, ProTrim.h §3.1/§3.2). The curve variant is
// what lets a projected curve trim the quilt it was projected onto.
//
// This file is included by generic.cpp after the shared element-tree,
// inspection and quilt helpers are visible; it defines no entry point of its
// own beyond generic_surface_trim.
#include <ProTrim.h>
#include "trim_keep_point.h"

struct SurfaceTrimTool {
    ProSelection selection = nullptr;
    std::string kind; // "quilt" | "datum_plane" | "curve"
    ProVector normal = {0.0, 0.0, 0.0};
    bool normal_known = false;
    int curve_id = -1;
    int quilt_id = -1;
    ProQuilt quilt = nullptr;
    // Measured geometry of a quilt tool. A planar tool face gives a real world
    // normal with source "tool_quilt_face_normal"; a curved one stays null so
    // callers never read an averaged vector as a plane normal.
    RegionGeometry geometry;
};

// The tool side of the trim tree. A quilt reference goes through the S01
// resolver; a datum plane is resolved as its owning feature and also yields
// the real plane normal for kept_side_basis (§4.5); a curve is resolved as the
// curve geometry item itself, which is what PRO_E_STD_CURVE_COLLECTION_APPL
// takes.
static SurfaceTrimTool surface_trim_tool(const J &reference) {
    SurfaceTrimTool tool;
    std::string kind = reference.value("kind", "");
    auto units = inspect_length_units(board);
    auto scale = length_scale_to_mm(board, units);
    if (kind == "quilt" || kind == "quilt_feature") {
        tool.kind = "quilt";
        tool.selection = resolve_quilt_reference(reference, (ProSolid)board, units, scale);
        tool.quilt_id = quilt_selection_id(tool.selection);
        if (ProQuiltInit((ProSolid)board, tool.quilt_id, &tool.quilt) == PRO_TK_NO_ERROR)
            tool.geometry = quilt_region_geometry(tool.quilt);
        else
            tool.geometry.reason = "tool_quilt_init_failed";
        return tool;
    }
    if (kind == "datum_plane") {
        tool.kind = "datum_plane";
        tool.selection = resolve({{"kind", "datum_feature"}, {"label", reference.at("label")}});
        // resolve() leaves exactly one entry in `planes` for a datum feature.
        // The plane data normal is normalized here so tool_normal (contract
        // §4.5: a unit normal) never inherits the stored vector's length.
        if (planes.size() == 1) {
            const double length =
                std::sqrt(planes[0].n[0] * planes[0].n[0] + planes[0].n[1] * planes[0].n[1] +
                          planes[0].n[2] * planes[0].n[2]);
            if (std::isfinite(length) && length > 1e-12) {
                for (int i = 0; i < 3; i++)
                    tool.normal[i] = planes[0].n[i] / length;
                tool.normal_known = true;
            }
        }
        return tool;
    }
    if (kind == "curve" || kind == "curve_feature") {
        tool.kind = "curve";
        tool.selection = resolve(reference);
        tool.curve_id = reference.contains("id") ? reference["id"].get<int>() : -1;
        return tool;
    }
    throw std::runtime_error("surface_trim tool must be one quilt, one datum plane or one "
                             "curve; kind '" +
                             kind + "' is not a trimming tool");
}

// The retained region after the trim. Review focus 1 of the plan, confirmed on
// hardware (2026-11-04): visiting PRO_QUILT on a trim feature returns -4, the
// same failure 0.11.7 F03 reported. A trim re-trims the target quilt instead
// of owning a new geometry item, so a failed visit is not fatal: fall back to
// the target quilt and record the visit code plus where the id came from.
static int surface_trim_kept_quilt(ProFeature feature, int target_id, const char *&source,
                                   ProError &visit_code) {
    J ids = J::array();
    visit_code = ProFeatureGeomitemVisit(&feature, PRO_QUILT, collect_geom_ids, nullptr, &ids);
    if (visit_code == PRO_TK_NO_ERROR) {
        if (ids.size() == 1) {
            source = "feature_quilt_geomitem";
            return ids[0]["id"];
        }
        if (ids.size() > 1)
            throw std::runtime_error("Trim feature owns " + std::to_string((int)ids.size()) +
                                     " quilts; the retained region is ambiguous");
    }
    // No directly owned geometry item: the result is the re-trimmed target.
    ProQuilt requery = nullptr;
    if (ProQuiltInit((ProSolid)board, target_id, &requery))
        return -1;
    source = visit_code == PRO_TK_NO_ERROR ? "retrimmed_target_quilt"
                                           : "retrimmed_target_quilt_visit_failed";
    return target_id;
}

// FEAT-102: the projection of one point onto a quilt, measured face by face.
// ProSurfaceParamEval answers the closest UV on the underlying geometry, so
// the point must also be checked against the trimmed face (ProSurfaceUvpntVerify
// tells inside the contour from outside). The closest face wins; the result
// carries the status the receipt reports, and nothing is fabricated when the
// kernel cannot answer.
static void copy_vector(ProVector &to, const ProVector &from) {
    for (int i = 0; i < 3; i++)
        to[i] = from[i];
}

// KeepPointProjection is declared in generic_api.h (shared with quilt_merge.cpp); see
// that struct for the field meanings.

struct KeepPointFaceAccumulator {
    ProSolid solid = nullptr;
    ProVector *point = nullptr;
    KeepPointProjection *best = nullptr;
};

static ProError keep_point_face_cb(ProSurface surface, ProError status, ProAppData data) {
    auto *acc = (KeepPointFaceAccumulator *)data;
    if (status)
        return PRO_TK_NO_ERROR; // one unreadable face does not stop the others
    ProUvParam uv = {0.0, 0.0};
    ProError code = ProSurfaceParamEval(acc->solid, surface, *acc->point, uv);
    if (code)
        return PRO_TK_NO_ERROR;
    ProVector evaluated = {0.0, 0.0, 0.0};
    ProVector deriv1[2] = {};
    ProVector deriv2[3] = {};
    ProVector normal = {0.0, 0.0, 0.0};
    code = ProSurfaceXyzdataEval(surface, uv, evaluated, deriv1, deriv2, normal);
    if (code)
        return PRO_TK_NO_ERROR;
    double distance = 0.0;
    for (int i = 0; i < 3; i++) {
        const double d = (*acc->point)[i] - evaluated[i];
        distance += d * d;
    }
    distance = std::sqrt(distance);
    if (acc->best->available && distance >= acc->best->distance)
        return PRO_TK_NO_ERROR;
    ProUvStatus uv_status = PRO_UV_OUTSIDE;
    code = ProSurfaceUvpntVerify(acc->solid, surface, uv, &uv_status);
    if (code)
        return PRO_TK_NO_ERROR;
    acc->best->available = true;
    acc->best->reason = nullptr;
    copy_vector(acc->best->point, evaluated);
    copy_vector(acc->best->normal, normal);
    acc->best->distance = distance;
    acc->best->on_face = uv_status == PRO_UV_INSIDE;
    ProSurfaceIdGet(surface, &acc->best->face_id);
    return PRO_TK_NO_ERROR;
}

// Project P onto every face of the quilt and keep the closest evaluation.
KeepPointProjection keep_point_project(ProQuilt quilt, ProSolid solid, ProVector &point) {
    KeepPointProjection best;
    best.reason = "projection_no_face_answered";
    KeepPointFaceAccumulator acc;
    acc.solid = solid;
    acc.point = &point;
    acc.best = &best;
    ProError code = ProQuiltSurfaceVisit(quilt, keep_point_face_cb, nullptr, &acc);
    if (code) {
        best.available = false;
        best.reason = "projection_surface_visit_failed";
        best.query_code = code;
    } else if (!best.available && best.face_id < 0) {
        best.query_code = PRO_TK_GENERAL_ERROR;
    }
    return best;
}

// The signed distance of a point to the trimming tool, in native units. A
// datum plane answers (p - o) . n with its unit normal; a quilt tool answers
// (p - R) . N with R the closest point on the tool quilt (over every face;
// Creo splits a 360 deg revolved face at its seam, live 2026-11-30: two
// faces with consistent outward normals) and N the face normal at R. The
// sign is only meaningful together with the anchored sign-to-flag mapping. A
// tool that cannot answer reports why.
struct KeepPointToolDistance {
    bool available = false;
    const char *reason = nullptr;
    ProError query_code = PRO_TK_NO_ERROR;
    double value = 0.0;          // native units
    const char *basis = nullptr; // "datum_plane_normal" | "tool_quilt_face_normal"
    int face_count = 0;          // faces visited on the tool quilt
    int face_id = -1;            // the face that answered
    ProVector normal{0.0, 0.0, 0.0};
    ProVector closest{0.0, 0.0, 0.0};
};

static KeepPointToolDistance keep_point_tool_distance(const SurfaceTrimTool &tool, ProSolid solid,
                                                      const ProVector &point) {
    KeepPointToolDistance out;
    if (tool.kind == "datum_plane" && tool.normal_known) {
        double value = 0.0;
        for (int i = 0; i < 3; i++)
            value += (point[i] - planes[0].o[i]) * tool.normal[i];
        out.available = true;
        out.value = value;
        out.basis = "datum_plane_normal";
        copy_vector(out.normal, tool.normal);
        for (int i = 0; i < 3; i++)
            out.closest[i] = point[i] - value * tool.normal[i];
        return out;
    }
    if (tool.kind == "quilt" && tool.quilt && tool.geometry.available) {
        // Step 3a: one curved surface. The projection onto the tool quilt gives R
        // and the face normal at R gives N; (Q - R) . N is signed by the face
        // orientation, which the live acceptance anchors once per tool kind.
        ProVector query = {point[0], point[1], point[2]};
        const KeepPointProjection r = keep_point_project(tool.quilt, solid, query);
        out.face_count = tool.geometry.face_count;
        if (r.available) {
            double value = 0.0;
            for (int i = 0; i < 3; i++)
                value += (point[i] - r.point[i]) * r.normal[i];
            out.available = true;
            out.value = value;
            out.basis = "tool_quilt_face_normal";
            out.face_id = r.face_id;
            copy_vector(out.normal, r.normal);
            copy_vector(out.closest, r.point);
            return out;
        }
        out.reason = r.reason;
        out.query_code = r.query_code;
        return out;
    }
    out.reason = tool.kind == "curve"                    ? "tool_curve_has_no_normal"
                 : (tool.kind == "quilt" && !tool.quilt) ? "tool_quilt_unresolved"
                 : (tool.kind == "quilt" && !tool.geometry.available)
                     ? "tool_quilt_geometry_unavailable"
                     : "tool_normal_unavailable";
    return out;
}

void generic_surface_trim(const J &op) {
    // FEAT-102: keep_side and keep_near_point are alternatives. With a point,
    // the flag is decided from the point's projection onto the target quilt and
    // is only known after the tool has been resolved; the request must not
    // carry both.
    const bool has_keep_point = op.contains("keep_near_point") && op["keep_near_point"].is_array();
    std::string keep_side;
    if (!has_keep_point) {
        keep_side = op.at("keep_side").get<std::string>();
        if (keep_side != "one" && keep_side != "two")
            throw std::runtime_error("surface_trim keep_side must be one or two");
    }
    ProVector keep_point{0.0, 0.0, 0.0};
    if (has_keep_point) {
        const J &point = op["keep_near_point"];
        if (point.size() != 3 || !point[0].is_number() || !point[1].is_number() ||
            !point[2].is_number())
            throw std::runtime_error("surface_trim keep_near_point must be [x, y, z] in mm");
        for (int i = 0; i < 3; i++)
            keep_point[i] = point[i].get<double>();
    }

    auto units = inspect_length_units(board);
    auto scale = length_scale_to_mm(board, units);
    if (has_keep_point && !scale.known)
        throw std::runtime_error(
            "surface_trim keep_near_point needs a known length unit scale; the model's unit "
            "system could not be read");

    // §3.3: one quilt target, one quilt/datum-plane tool.
    ProSelection target_selection =
        resolve_quilt_reference(op.at("target"), (ProSolid)board, units, scale);
    int target_id = quilt_selection_id(target_selection);
    ProQuilt target_quilt = nullptr;
    MeasurementOutcome area_before;
    RegionGeometry target_geometry;
    if (ProQuiltInit((ProSolid)board, target_id, &target_quilt)) {
        area_before.reason = "target_quilt_init_failed";
        target_geometry.reason = "target_quilt_init_failed";
    } else {
        area_before = quilt_area_native(target_quilt);
        target_geometry = quilt_region_geometry(target_quilt);
    }

    SurfaceTrimTool tool = surface_trim_tool(op.at("tool"));

    // FEAT-102 step 1: the point names the region to keep. P is projected onto
    // the target quilt (Q); the signed distance of Q to the tool decides the
    // flag. A projection that is not on any face, or a distance within the side
    // tolerance of the cut line, is refused before a feature is built.
    KeepPointProjection keep_projection;
    KeepPointToolDistance keep_distance;
    if (has_keep_point) {
        if (tool.kind == "curve" || op.contains("offset_mm"))
            throw std::runtime_error(
                "surface_trim keep_near_point applies to the use-quilt trimming variant with a "
                "datum plane or a quilt tool; a curve tool or an offset has no "
                "normal to decide a side from");
        if (!target_quilt)
            throw std::runtime_error(
                "surface_trim keep_near_point could not resolve the target quilt to project "
                "the point onto");
        ProVector point_native{keep_point[0] / scale.scale, keep_point[1] / scale.scale,
                               keep_point[2] / scale.scale};
        keep_projection = keep_point_project(target_quilt, (ProSolid)board, point_native);
        if (!keep_projection.available)
            throw std::runtime_error(
                std::string("surface_trim keep_near_point could not be projected onto the "
                            "target quilt (") +
                (keep_projection.reason ? keep_projection.reason : "projection_failed") + ")");
        if (!keep_projection.on_face)
            throw std::runtime_error(
                "surface_trim keep_near_point does not lie over the target quilt: its projection "
                "fell outside every face contour, so there is no side to keep");
        keep_distance = keep_point_tool_distance(tool, (ProSolid)board, keep_projection.point);
        if (!keep_distance.available)
            throw std::runtime_error(
                std::string("surface_trim keep_near_point cannot decide the retained side "
                            "(无法判断保留侧): the trimming tool has no usable normal (") +
                (keep_distance.reason ? keep_distance.reason : "tool_normal_unavailable") + ")");
        const double tolerance_native = creo_mcp::kTrimSideToleranceMm / scale.scale;
        const creo_mcp::KeepPointDecision decision =
            creo_mcp::decide_keep_point(keep_distance.value, tolerance_native);
        if (!decision.decided())
            throw std::runtime_error(
                "surface_trim keep_near_point cannot decide the retained side (无法判断保留侧): "
                "the point's projection lies on or within " +
                std::to_string(creo_mcp::kTrimSideToleranceMm) +
                " mm of the trimming tool (signed distance " +
                std::to_string(keep_distance.value * scale.scale) +
                " mm); move the point away "
                "from the cut line or pass keep_side explicitly");
        keep_side = creo_mcp::keep_side_for(decision.side);
    }

    // §4.5: keep_side selects the retained region. The 2026-11-04 live probe
    // (build/_live_trim_probe.py) measured that PRO_E_PRIMARY_QLTSIDE alone does
    // not move the retained region: keep_side one and two both kept the same
    // 700 mm2 side of an asymmetric plane cut through the 40x20 fill. The
    // material side is the element that flips it, so both elements follow
    // keep_side and can never disagree.
    int primary_side = keep_side == "one" ? PRO_TRIM_PRIM_QLT_SIDE_ONE : PRO_TRIM_PRIM_QLT_SIDE_TWO;
    int material_side = keep_side == "one" ? PRO_TRIM_MATL_SIDE_ONE : PRO_TRIM_MATL_SIDE_TWO;

    bool curve_tool = tool.kind == "curve";
    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_CUT);
    if (!curve_tool)
        integer(root, PRO_E_FEATURE_FORM, PRO_USE_SURFS);
    // PRO_E_SRF_TRIM_TYPE is non-redefinable mandatory; both type elements must
    // agree (ProTrim.h §2.1/§3.1/§4.2). The use-curve tree has no FEATURE_FORM
    // and takes its trimming geometry from PRO_E_STD_CURVE_COLLECTION_APPL.
    // PRO_E_THICKNESS/PRO_E_SRF_OFFS_METHOD only belong to the Thin variant
    // (ProTrim.h §4.1), so an offset request must switch the trim type to
    // PRO_SURF_TRIM_THIN; attaching those elements to the use-quilt tree is
    // accepted by the kernel but ignored (2026-11-04 probe, contract §2.7).
    bool offset_tool = !curve_tool && op.contains("offset_mm");
    int trim_type = curve_tool ? PRO_SURF_TRIM_USE_CRV
                               : (offset_tool ? PRO_SURF_TRIM_THIN : PRO_SURF_TRIM_USE_QLT);
    integer(root, PRO_E_SRF_TRIM_TYPE, trim_type);
    integer(root, PRO_E_SURF_TRIM_TYPE, trim_type);
    text(root, PRO_E_STD_FEATURE_NAME, wide(op["label"]).c_str());
    ref(root, PRO_E_TRIM_QUILT, target_selection);
    if (curve_tool)
        curve_collection(node(root, PRO_E_STD_CURVE_COLLECTION_APPL), J::array({op.at("tool")}));
    else
        ref(root, PRO_E_STD_USEQLT_QLT, tool.selection);
    // "Keep trim surface" stays off in this release; only the two side
    // elements follow keep_side. The Thin tree documents neither side element,
    // so an offset request writes no keep_side at all (contract §2.7b).
    if (!offset_tool) {
        integer(root, PRO_E_MATERIAL_SIDE, material_side);
        integer(root, PRO_E_PRIMARY_QLTSIDE, primary_side);
    }
    if (!curve_tool)
        integer(root, PRO_E_KEEP_TRIM_SURF_OPT, PRO_KEEP_TRIM_SURF_OPT_NO);
    // FEAT-039/S07: the documented thin-trim route (ProTrim.h §4.1) offsets the
    // trimming surface by PRO_E_THICKNESS along PRO_E_STD_USEQLT_SIDE before it
    // cuts, so the distance and its direction are explicit instead of inherited
    // from a GUI view. Live 2026-11-06: this removes a band of offset_mm on a
    // quilt tool; the direction elements were inert and offset_side is still
    // gated by capabilities.require_available.
    if (offset_tool) {
        real(root, PRO_E_THICKNESS, op["offset_mm"]);
        integer(root, PRO_E_STD_USEQLT_SIDE,
                op["offset_side"] == "one" ? PRO_TRIM_STD_QUILT_SIDE_ONE
                                           : PRO_TRIM_STD_QUILT_SIDE_TWO);
        integer(root, PRO_E_SRF_OFFS_METHOD, PRO_TRIM_SRF_OFFS_METH_NORMTOSURF);
    }
    ProFeature feature = create(root);
    ProElementFree(&root);
    ProSelectionFree(&target_selection);
    ProSelectionFree(&tool.selection);

    // A use-curve trim resolves its trimming geometry during regeneration: read
    // straight after creation and the feature is PRO_FEAT_FAILED even though
    // the kernel accepted the tree (live 2026-11-04, feature_status=6 with an
    // unchanged area). The use-quilt variant is active at that point, so only
    // the curve variant pays for the extra regenerate.
    if (curve_tool)
        CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));

    ProFeatStatus status;
    CK(ProFeatureStatusGet(&feature, &status));

    const char *kept_source = nullptr;
    ProError kept_visit_code = PRO_TK_NO_ERROR;
    int kept_id = surface_trim_kept_quilt(feature, target_id, kept_source, kept_visit_code);
    bool kept_handle_available = false;
    MeasurementOutcome area_after;
    RegionGeometry kept_geometry;
    ProQuilt kept_quilt = nullptr;
    if (kept_id < 0) {
        area_after.reason = "kept_quilt_unresolved";
        kept_geometry.reason = "kept_quilt_unresolved";
    } else {
        if (ProQuiltInit((ProSolid)board, kept_id, &kept_quilt)) {
            area_after.reason = "kept_quilt_init_failed";
            kept_geometry.reason = "kept_quilt_init_failed";
        } else {
            kept_handle_available = true;
            area_after = quilt_area_native(kept_quilt);
            kept_geometry = quilt_region_geometry(kept_quilt);
        }
    }

    J details =
        area_fields_json(area_before, units, scale, "area_before_mm2", "area_before_status");
    J after = area_fields_json(area_after, units, scale, "area_after_mm2", "area_after_status");
    for (auto it = after.begin(); it != after.end(); ++it)
        details[it.key()] = it.value();
    details["keep_side"] = keep_side;
    details["offset_mm"] = offset_tool ? op["offset_mm"] : J(nullptr);
    details["offset_side"] = offset_tool ? op["offset_side"] : J(nullptr);
    details["kept_quilt_id"] = kept_id < 0 ? J(nullptr) : J(kept_id);
    details["kept_quilt_source"] = kept_source ? J(kept_source) : J(nullptr);
    // Where the retained id came from, and what the direct visit said. F03's
    // -4 stays visible instead of being hidden behind a fallback.
    details["kept_quilt_visit_code"] = (int)kept_visit_code;
    // H16: separate "the measurement could read this region" from "the id is a
    // handle a later operation can reference". `result_quilt_id` is only set
    // after ProQuiltInit accepted it, so a successful receipt carries a usable
    // reference for consecutive trims, thicken and group measurement.
    details["result_quilt_id"] = kept_handle_available ? J(kept_id) : J(nullptr);
    details["result_quilt_handle"] = {
        {"available", kept_handle_available},
        {"id", kept_handle_available ? J(kept_id) : J(nullptr)},
        {"source", kept_source ? J(kept_source) : J(nullptr)},
        {"visit_code", (int)kept_visit_code},
        {"basis", kept_handle_available
                      ? J(kept_source && std::string(kept_source) == "feature_quilt_geomitem"
                              ? "owned_quilt_geometry_item"
                              : "retrimmed_target_quilt")
                      : J(nullptr)},
        {"reusable_as",
         kept_handle_available
             ? J("quilt reference for surface_trim.target, thicken or surface_group_measure")
             : J(nullptr)},
    };
    // §4.5 kept_side_basis. Every value below is measured: the centroids, bounds
    // and directions come from the sampled tessellation of the target and the
    // retained quilt (quilt_region_geometry), and tool_normal is either the
    // datum-plane axis (sign anchored by the 2026-11-04 live binding) or the
    // measured face normal of a planar quilt tool. A curve or curved quilt tool
    // reports no normal instead of inventing a side.
    const char *tool_normal_source = nullptr;
    J tool_normal_json = nullptr;
    if (tool.normal_known) {
        tool_normal_json = J::array({tool.normal[0], tool.normal[1], tool.normal[2]});
        tool_normal_source = "datum_plane_axis";
    } else if (tool.geometry.available && tool.geometry.planar) {
        tool_normal_json = region_direction_json(tool.geometry);
        tool_normal_source = "tool_quilt_face_normal";
    }
    J centroid_delta = nullptr;
    if (target_geometry.available && kept_geometry.available && scale.known) {
        const double delta[3] = {kept_geometry.centroid[0] - target_geometry.centroid[0],
                                 kept_geometry.centroid[1] - target_geometry.centroid[1],
                                 kept_geometry.centroid[2] - target_geometry.centroid[2]};
        centroid_delta = xyz_json(delta, scale);
    }
    // signed_offset_mm = (kept_centroid - target_centroid) · tool_normal. The
    // sign is only meaningful when the tool normal's own sign is anchored, which
    // is the datum-plane case; a quilt/curve tool keeps it null with a reason.
    MeasurementOutcome signed_offset;
    if (tool.normal_known && target_geometry.available && kept_geometry.available) {
        double projected = 0.0;
        for (int i = 0; i < 3; i++)
            projected += (kept_geometry.centroid[i] - target_geometry.centroid[i]) * tool.normal[i];
        signed_offset.available = true;
        signed_offset.value = projected;
    } else if (!tool.normal_known) {
        signed_offset.reason = "tool_normal_unavailable";
    } else {
        const RegionGeometry &missing = target_geometry.available ? kept_geometry : target_geometry;
        signed_offset.reason =
            target_geometry.available ? "kept_centroid_unavailable" : "target_centroid_unavailable";
        signed_offset.query_code = missing.query_code;
    }
    J signed_offset_json = nullptr;
    if (signed_offset.available && scale.known)
        signed_offset_json = signed_offset.value * scale.scale;

    // Combined status of the two centroids, kept separate from the per-side
    // statuses so a failure on one side is not hidden by a success on the other.
    MeasurementOutcome centroid_outcome;
    if (target_geometry.available && kept_geometry.available) {
        centroid_outcome.available = true;
    } else if (!target_geometry.available) {
        centroid_outcome.reason = target_geometry.reason;
        centroid_outcome.query_code = target_geometry.query_code;
    } else {
        centroid_outcome.reason = kept_geometry.reason;
        centroid_outcome.query_code = kept_geometry.query_code;
    }
    J centroid_status = measurement_status_json(centroid_outcome, units, scale);
    centroid_status["source"] = J("surface_tessellation");
    const J target_status = region_status_json(target_geometry, units, scale);
    const J kept_status = region_status_json(kept_geometry, units, scale);
    details["kept_side_basis"] = {
        {"keep_side", keep_side},
        {"tool_kind", tool.kind},
        {"tool_curve_id", curve_tool && tool.curve_id >= 0 ? J(tool.curve_id) : J(nullptr)},
        {"tool_quilt_id", tool.quilt_id >= 0 ? J(tool.quilt_id) : J(nullptr)},
        // A curve tool has no normal of its own: ProTrim.h defines its two sides
        // along the curve direction, so nothing is reported where a plane normal
        // would be.
        {"side_reference", curve_tool ? "curve_direction" : "tool_plane_normal"},
        {"primary_quilt_side_value", primary_side},
        {"material_side_value", material_side},
        {"tool_normal", tool_normal_json},
        {"tool_normal_source", tool_normal_source ? J(tool_normal_source) : J(nullptr)},
        {"target_centroid", region_centroid_json(target_geometry, scale)},
        {"target_centroid_status", target_status},
        {"kept_centroid", region_centroid_json(kept_geometry, scale)},
        {"kept_centroid_status", kept_status},
        {"centroid_delta_mm", centroid_delta},
        {"target_bbox_mm", region_bbox_json(target_geometry, scale)},
        {"target_bbox_status", target_status},
        {"kept_bbox_mm", region_bbox_json(kept_geometry, scale)},
        {"kept_bbox_status", kept_status},
        {"target_direction", region_direction_json(target_geometry)},
        {"target_direction_status", region_direction_status_json(target_geometry, units, scale)},
        {"kept_direction", region_direction_json(kept_geometry)},
        {"kept_direction_status", region_direction_status_json(kept_geometry, units, scale)},
        {"signed_offset_mm", signed_offset_json},
        {"signed_offset_status", measurement_status_json(signed_offset, units, scale)},
        {"centroid_status", centroid_status},
    };
    // FEAT-102 step 2: with a reference point, the receipt repeats the point,
    // its projection Q before the trim, the signed distance that decided the
    // flag, and the post-trim check of Q against the retained quilt. The
    // retained area is the area_after value already reported above.
    if (has_keep_point) {
        const double tolerance_native = creo_mcp::kTrimSideToleranceMm / scale.scale;
        KeepPointProjection after =
            kept_handle_available
                ? keep_point_project(kept_quilt, (ProSolid)board, keep_projection.point)
                : KeepPointProjection{};
        if (!kept_handle_available) {
            after.available = false;
            after.reason = kept_geometry.reason ? kept_geometry.reason : "kept_quilt_unresolved";
        }
        creo_mcp::KeepPointCheck check;
        check.distance_to_result_mm = after.available ? after.distance * scale.scale : 0.0;
        check.projection_on_face = after.available && after.on_face;
        check.tolerance_mm = creo_mcp::kTrimSideToleranceMm;
        const bool projection_kept = after.available && creo_mcp::projection_is_kept(check);
        J retained_area =
            area_fields_json(area_after, units, scale, "retained_area_mm2", "retained_area_status");
        for (auto it = retained_area.begin(); it != retained_area.end(); ++it)
            details[it.key()] = it.value();
        details["keep_near_point"] = {
            {"point_mm", xyz_json(keep_point, scale)},
            {"projection_mm", keep_projection.available && scale.known
                                  ? xyz_json(keep_projection.point, scale)
                                  : J(nullptr)},
            {"projection_status",
             {{"available", keep_projection.available},
              {"reason", keep_projection.reason ? J(keep_projection.reason) : J(nullptr)},
              {"query_code", (int)keep_projection.query_code}}},
            {"projection_distance_mm", keep_projection.available && scale.known
                                           ? J(keep_projection.distance * scale.scale)
                                           : J(nullptr)},
            {"projection_face_id",
             keep_projection.face_id >= 0 ? J(keep_projection.face_id) : J(nullptr)},
            {"projection_on_face", keep_projection.on_face},
            {"side_basis", keep_distance.basis ? J(keep_distance.basis) : J(nullptr)},
            {"tool_face_count",
             keep_distance.face_count > 0 ? J(keep_distance.face_count) : J(nullptr)},
            {"tool_face_id", keep_distance.face_id >= 0 ? J(keep_distance.face_id) : J(nullptr)},
            {"point_signed_offset_mm", J(keep_distance.value * scale.scale)},
            {"projection_signed_offset_mm",
             keep_projection.available ? J(keep_distance.value * scale.scale) : J(nullptr)},
            {"side_tolerance_mm", J(creo_mcp::kTrimSideToleranceMm)},
            {"decided_keep_side", keep_side},
            {"projection_kept", projection_kept},
            {"projection_to_result_mm",
             after.available ? J(after.distance * scale.scale) : J(nullptr)},
            {"projection_to_result_status",
             {{"available", after.available},
              {"reason", after.reason ? J(after.reason) : J(nullptr)},
              {"query_code", (int)after.query_code}}},
            {"projection_to_result_on_face", after.available ? J(after.on_face) : J(nullptr)},
        };
    }
    // A trim that does not regenerate is a hard failure, but the caller needs
    // the raw reason instead of a guess: the status code, the resolved ids and
    // whether the tool was a datum plane or a quilt. The block is staged with
    // the measurement fields already taken, so the failed operation record
    // carries both sides (execute_operation keeps the staged result).
    if (status != PRO_FEAT_ACTIVE) {
        J owned = J::array();
        ProError owned_code =
            ProFeatureGeomitemVisit(&feature, PRO_QUILT, collect_geom_ids, nullptr, &owned);
        details["regeneration"] = {{"failed_stage", "surface_trim_regeneration"},
                                   {"feature_id", feature.id},
                                   {"feature_status", (int)status},
                                   {"target_quilt_id", target_id},
                                   {"tool_kind", tool.kind},
                                   {"primary_quilt_side_value", primary_side},
                                   {"material_side_value", material_side},
                                   {"owned_quilt_visit_code", (int)owned_code},
                                   {"owned_quilt_ids", owned}};
        stage_operation_result(details);
        throw std::runtime_error(
            "Surface trim regeneration failed (feature_status=" + std::to_string((int)status) +
            ", feature_id=" + std::to_string(feature.id) + ", target_quilt_id=" +
            std::to_string(target_id) + ", tool=" + tool.kind + ", keep_side=" + keep_side +
            "); check that the tool actually intersects the target quilt and partitions a "
            "removable region. Intersection alone may be insufficient: an open intersection "
            "arc may need a closed loop or connections to target boundaries. Intersection "
            "curves were not measured; this is troubleshooting guidance, not a detected cause");
    }
    stage_operation_result(details);
    // Honest success test: a trim that removes nothing is a failure, not a
    // success with equal areas. Unit-unknown runs keep their null areas and
    // are judged by the geometry statuses instead.
    if (area_before.available && area_after.available && area_after.value >= area_before.value)
        throw std::runtime_error(
            "Surface trim removed no area (before=" + std::to_string(area_before.value) +
            " after=" + std::to_string(area_after.value) +
            " native units); the tool does not cut this target quilt");
    if (!area_after.available)
        throw std::runtime_error("Surface trim produced no measurable retained region" +
                                 std::string(area_after.reason ? ": " : "") +
                                 (area_after.reason ? area_after.reason : ""));
    // Contract §4.5: with readable centroids the retained side must agree with
    // the anchored tool normal; a contradiction fails and rolls back instead of
    // reporting a side the measured geometry does not show. A zero projection is
    // not a contradiction - the centroid sits on the tool plane, so the side is
    // merely unproven.
    if (signed_offset.available && signed_offset.value != 0.0) {
        const bool expected_positive = keep_side == "one";
        if ((signed_offset.value > 0.0) != expected_positive) {
            stage_operation_result(details);
            throw std::runtime_error(
                "Surface trim kept the opposite side of the tool normal (keep_side=" + keep_side +
                ", signed_offset=" + std::to_string(signed_offset.value) +
                " native length units, target_centroid=(" +
                std::to_string(target_geometry.centroid[0]) + ", " +
                std::to_string(target_geometry.centroid[1]) + ", " +
                std::to_string(target_geometry.centroid[2]) + "), kept_centroid=(" +
                std::to_string(kept_geometry.centroid[0]) + ", " +
                std::to_string(kept_geometry.centroid[1]) + ", " +
                std::to_string(kept_geometry.centroid[2]) + "))");
        }
    }
    // FEAT-102 step 2: the projection of the reference point must still belong
    // to the retained quilt. If it does not, the side flag was written
    // backwards for this tool; fail so the job-level checkpoint rollback
    // restores the model instead of reporting a side the geometry contradicts.
    if (has_keep_point && !details["keep_near_point"]["projection_kept"].get<bool>()) {
        stage_operation_result(details);
        const J &block = details["keep_near_point"];
        std::string reason = block["projection_to_result_status"]["reason"].is_string()
                                 ? block["projection_to_result_status"]["reason"].get<std::string>()
                                 : "projection_left_the_retained_quilt";
        throw std::runtime_error(
            "surface_trim keep_near_point kept the opposite side: the "
            "projection of the reference point is no longer on the retained quilt (reason " +
            reason + ", distance_to_result_mm=" +
            (block["projection_to_result_mm"].is_number()
                 ? std::to_string(block["projection_to_result_mm"].get<double>())
                 : std::string("unknown")) +
            ", on_face=" +
            (block["projection_to_result_on_face"].is_boolean()
                 ? std::string(block["projection_to_result_on_face"].get<bool>() ? "true" : "false")
                 : std::string("unknown")) +
            "); decided_keep_side=" + keep_side +
            ", side_basis=" + (keep_distance.basis ? keep_distance.basis : "unknown") +
            "; this is a side-flag mapping error for this tool kind");
    }
    remember(op, feature,
             {{"quilt_id", kept_id < 0 ? J(nullptr) : J(kept_id)},
              {"result_quilt_id", kept_handle_available ? J(kept_id) : J(nullptr)},
              {"kept_quilt_source", kept_source ? J(kept_source) : J(nullptr)}});
}
