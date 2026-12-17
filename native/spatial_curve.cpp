#include "pch.h"
#include "generic_api.h"
#include "surface_measure.h"
#include <ProCurve.h>
// spatial_curve.cpp — FEAT-100: 3D spatial curves from point lists (IBL),
// two-projection sketches (PRO_CURVE_TYPE_TWO_PROJ), and surface-UV point
// prototypes.
//
// Contract: docs/development/G5-NATIVE-CONTRACT.md §4.4.1 (every measurement
// ships its unit context, never fabricates zero on failure).
//
// Included by generic.cpp after project_curve.cpp / surface_curvature.cpp.
#include <ProDtmCrv.h>
#include <ProGeomitem.h>
#include <ProImportfeat.h>
#include <ProIntfData.h>
#include <ProSurface.h>
#include <ProUvStat.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

struct SpatialCurveCandidate {
    int id = -1;
    ProEnttype ent_type = PRO_ENT_NONE;
    bool composite = false;
    ProCurve curve = nullptr;
    MeasurementOutcome length;
    bool endpoints_known = false;
    ProVector start_pt{};
    ProVector end_pt{};
};

static std::vector<SpatialCurveCandidate> collect_spatial_curves(ProFeature &feat,
                                                                 const MillimeterScale &scale) {
    J raw_ids = J::array();
    ProError visit_code =
        ProFeatureGeomitemVisit(&feat, PRO_CURVE, collect_geom_ids, nullptr, &raw_ids);
    if (visit_code || raw_ids.empty())
        return {};
    std::vector<SpatialCurveCandidate> out;
    for (const auto &entry : raw_ids) {
        SpatialCurveCandidate c;
        c.id = entry.at("id").get<int>();
        if (ProCurveInit((ProSolid)board, c.id, &c.curve) != PRO_TK_NO_ERROR || !c.curve)
            continue;
        ProEnttype type = PRO_ENT_NONE;
        if (ProCurveTypeGet(c.curve, &type) == PRO_TK_NO_ERROR) {
            c.ent_type = type;
            c.composite = (type == PRO_ENT_CMP_CRV);
        }
        c.length = curve_length_native(c.curve);
        if (curve_endpoints_native(c.curve).available && scale.known) {
            c.endpoints_known = true;
            for (int i = 0; i < 3; i++) {
                c.start_pt[i] = curve_endpoint_start[i];
                c.end_pt[i] = curve_endpoint_end[i];
            }
        }
        out.push_back(c);
    }
    return out;
}

static void measure_point_errors_against_curve(ProCurve curve,
                                               const std::vector<std::array<double, 3>> &pts_mm,
                                               const MillimeterScale &scale, J &errors_out,
                                               double &max_err_mm, bool &errors_ok) {
    errors_out = J::array();
    max_err_mm = 0.0;
    errors_ok = false;
    if (!curve || !scale.known)
        return;
    bool all_ok = true;
    for (const auto &p_mm : pts_mm) {
        ProVector xyz_native = {p_mm[0] / scale.scale, p_mm[1] / scale.scale,
                                p_mm[2] / scale.scale};
        double param = 0.0;
        if (ProCurveParamEval(curve, xyz_native, &param) != PRO_TK_NO_ERROR ||
            !std::isfinite(param)) {
            all_ok = false;
            errors_out.push_back(nullptr);
            continue;
        }
        ProVector on_curve = {0.0, 0.0, 0.0};
        if (ProCurveXyzdataEval(curve, param, on_curve, nullptr, nullptr) != PRO_TK_NO_ERROR) {
            all_ok = false;
            errors_out.push_back(nullptr);
            continue;
        }
        const double dx = (on_curve[0] * scale.scale) - p_mm[0];
        const double dy = (on_curve[1] * scale.scale) - p_mm[1];
        const double dz = (on_curve[2] * scale.scale) - p_mm[2];
        const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (!std::isfinite(dist)) {
            all_ok = false;
            errors_out.push_back(nullptr);
            continue;
        }
        max_err_mm = std::max(max_err_mm, dist);
        errors_out.push_back(dist);
    }
    errors_ok = all_ok && !pts_mm.empty();
}

static ProFeature create_curve_from_ibl_points(const std::string &label,
                                               const std::vector<std::array<double, 3>> &pts_mm,
                                               bool closed, const MillimeterScale &scale,
                                               std::string &ibl_path_out) {
    if (!scale.known || !(scale.scale > 0.0))
        throw std::runtime_error("curve_from_points requires a known model length unit scale");
    if (pts_mm.size() < 2)
        throw std::runtime_error("curve_from_points requires at least 2 points");

    const std::wstring dir = generic_job.empty() ? std::wstring(L".") : generic_job;
    const std::wstring wpath = dir + L"\\" + wide(label) + L"_curve.ibl";
    ibl_path_out = utf8(wpath);
    {
        std::ofstream out(wpath.c_str(), std::ios::out | std::ios::trunc);
        if (!out)
            throw std::runtime_error("Failed to create temporary IBL file: " + ibl_path_out);
        out << (closed ? "closed\n" : "open\n") << "arclength\n"
            << "begin section ! 1\n"
            << "begin curve ! 1\n"
            << std::setprecision(15);
        for (const auto &p : pts_mm) {
            out << "  " << (p[0] / scale.scale) << " " << (p[1] / scale.scale) << " "
                << (p[2] / scale.scale) << "\n";
        }
    }

    ProPath path_buf;
    path(path_buf, wpath);
    ProFeature feat{};
    const ProError code =
        ProDatumcurveFromfileCreate((ProSolid)board, path_buf, PRO_INTF_IBL, nullptr, &feat);
    std::error_code ec;
    std::filesystem::remove(std::filesystem::path(wpath), ec);
    if (code != PRO_TK_NO_ERROR)
        throw std::runtime_error("ProDatumcurveFromfileCreate(PRO_INTF_IBL) failed with code " +
                                 std::to_string((int)code));

    // Name the feature with the requested label when permitted.
    ProModelitem item{};
    if (ProModelitemInit(board, feat.id, PRO_FEATURE, &item) == PRO_TK_NO_ERROR)
        ProModelitemNameSet(&item, const_cast<wchar_t *>(wide(label).c_str()));

    return feat;
}

void generic_curve_from_points(const J &op) {
    const std::string label = op.at("label").get<std::string>();
    const J &raw_pts = op.at("points");
    if (!raw_pts.is_array() || raw_pts.size() < 2)
        throw std::runtime_error("curve_from_points requires at least 2 [x,y,z] points");
    const bool closed = op.value("closed", false);

    std::vector<std::array<double, 3>> pts_mm;
    pts_mm.reserve(raw_pts.size());
    for (const auto &pt : raw_pts) {
        if (!pt.is_array() || pt.size() != 3)
            throw std::runtime_error("curve_from_points points must be [x,y,z] arrays");
        const double x = pt[0].get<double>();
        const double y = pt[1].get<double>();
        const double z = pt[2].get<double>();
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
            throw std::runtime_error("curve_from_points coordinates must be finite");
        pts_mm.push_back({x, y, z});
    }

    auto units = inspect_length_units(board);
    auto scale = length_scale_to_mm(board, units);
    std::string ibl_path;
    ProFeature feat = create_curve_from_ibl_points(label, pts_mm, closed, scale, ibl_path);

    auto candidates = collect_spatial_curves(feat, scale);
    if (candidates.empty())
        throw std::runtime_error("curve_from_points created feature " + std::to_string(feat.id) +
                                 " but produced no curve geometry item");

    const SpatialCurveCandidate *chosen = &candidates[0];
    for (const auto &c : candidates) {
        if (!c.composite) {
            chosen = &c;
            break;
        }
    }

    J curve_ids = J::array();
    for (const auto &c : candidates)
        curve_ids.push_back(c.id);

    J errors_mm = J::array();
    double max_err_mm = 0.0;
    bool errors_ok = false;
    measure_point_errors_against_curve(chosen->curve, pts_mm, scale, errors_mm, max_err_mm,
                                       errors_ok);

    J details = {{"op", "curve_from_points"},
                 {"label", label},
                 {"feature_id", (int)feat.id},
                 {"curve_id", chosen->id},
                 {"curve_ids", curve_ids},
                 {"point_count", (int)pts_mm.size()},
                 {"closed", closed},
                 {"temp_ibl_removed", true},
                 {"unit_name", units.length.name[0] ? J(utf8(units.length.name)) : J(nullptr)},
                 {"length_scale_to_mm", scale.known ? J(scale.scale) : J(nullptr)},
                 {"curve_length_mm", chosen->length.available && scale.known
                                         ? J(chosen->length.value * scale.scale)
                                         : J(nullptr)},
                 {"endpoints_mm", chosen->endpoints_known
                                      ? J(J::array({xyz_json(chosen->start_pt, scale),
                                                    xyz_json(chosen->end_pt, scale)}))
                                      : J(nullptr)},
                 {"max_point_error_mm", errors_ok ? J(max_err_mm) : J(nullptr)},
                 {"point_errors_mm", errors_mm},
                 {"parametric_point_edit_supported", false}};
    remember(op, feat);
    stage_operation_result(details);
}

void generic_curve_two_projections(const J &op) {
    const std::string label = op.at("label").get<std::string>();
    const std::string first_sketch = op.at("first_sketch").get<std::string>();
    const std::string second_sketch = op.at("second_sketch").get<std::string>();
    if (first_sketch == second_sketch)
        throw std::runtime_error("curve_two_projections requires two distinct sketches");

    ProFeature f1 = feature(first_sketch);
    ProFeature f2 = feature(second_sketch);
    ProSelection sel1 = selection(f1.id, PRO_FEATURE);
    ProSelection sel2 = selection(f2.id, PRO_FEATURE);

    ProElement root = node(nullptr, PRO_E_FEATURE_TREE);
    integer(root, PRO_E_FEATURE_TYPE, PRO_FEAT_CURVE);
    integer(root, PRO_E_CURVE_TYPE, PRO_CURVE_TYPE_TWO_PROJ);
    text(root, PRO_E_STD_FEATURE_NAME, wide(label).c_str());
    integer(root, PRO_E_CRV_IP_REF_TYPE, PRO_CURVE_TYPE_TWO_PROJ);
    ref(node(node(root, PRO_E_CRV_IP_COMP_SEC1), PRO_E_STD_SECTION), PRO_E_SEC_USE_SKETCH, sel1);
    ref(node(node(root, PRO_E_CRV_IP_COMP_SEC2), PRO_E_STD_SECTION), PRO_E_SEC_USE_SKETCH, sel2);
    ProSelectionFree(&sel1);
    ProSelectionFree(&sel2);

    ProFeature feat = create(root);
    ProFeatStatus status = PRO_FEAT_INVALID;
    CK(ProFeatureStatusGet(&feat, &status));
    if (status != PRO_FEAT_ACTIVE)
        throw std::runtime_error("curve_two_projections regeneration failed (feature_status=" +
                                 std::to_string((int)status) +
                                 ", feature_id=" + std::to_string((int)feat.id) + ")");

    auto units = inspect_length_units(board);
    auto scale = length_scale_to_mm(board, units);
    auto candidates = collect_spatial_curves(feat, scale);
    if (candidates.empty())
        throw std::runtime_error("curve_two_projections produced no curve geometry item");

    std::vector<const SpatialCurveCandidate *> simple_branches;
    J all_ids = J::array();
    J branch_records = J::array();
    for (const auto &c : candidates) {
        all_ids.push_back(c.id);
        if (!c.composite) {
            simple_branches.push_back(&c);
            branch_records.push_back(
                {{"curve_id", c.id},
                 {"length_mm",
                  c.length.available && scale.known ? J(c.length.value * scale.scale) : J(nullptr)},
                 {"endpoints_mm", c.endpoints_known ? J(J::array({xyz_json(c.start_pt, scale),
                                                                  xyz_json(c.end_pt, scale)}))
                                                    : J(nullptr)}});
        }
    }

    const int branch_count =
        simple_branches.empty() ? (int)candidates.size() : (int)simple_branches.size();
    const bool multiple_branches = branch_count > 1;
    const SpatialCurveCandidate *primary =
        simple_branches.empty() ? &candidates[0] : simple_branches[0];

    J details = {{"op", "curve_two_projections"},
                 {"label", label},
                 {"first_sketch", first_sketch},
                 {"second_sketch", second_sketch},
                 {"feature_id", (int)feat.id},
                 {"curve_id", primary->id},
                 {"curve_ids", all_ids},
                 {"branch_count", branch_count},
                 {"multiple_branches", multiple_branches},
                 {"branch_notice",
                  multiple_branches
                      ? J("Two-projection intersection produced multiple curve branches; inspect "
                          "branches[] and curve_ids to pick the intended branch")
                      : J(nullptr)},
                 {"branches", branch_records},
                 {"curve_length_mm", primary->length.available && scale.known
                                         ? J(primary->length.value * scale.scale)
                                         : J(nullptr)},
                 {"unit_name", units.length.name[0] ? J(utf8(units.length.name)) : J(nullptr)},
                 {"length_scale_to_mm", scale.known ? J(scale.scale) : J(nullptr)},
                 {"associative_to_sketches", true}};
    stage_operation_result(details);
}

void generic_curve_from_surface_uv(const J &op) {
    const std::string label = op.at("label").get<std::string>();
    const J &surf_ref = op.at("surface");
    if (!surf_ref.is_object() || surf_ref.value("kind", "") != "surface" ||
        !surf_ref.contains("id") || !surf_ref.at("id").is_number_integer())
        throw std::runtime_error("curve_from_surface_uv surface must be {kind:\"surface\",id:N}");
    const int surface_id = surf_ref.at("id").get<int>();
    const J &raw_uv = op.at("uv_points");
    if (!raw_uv.is_array() || raw_uv.size() < 2)
        throw std::runtime_error("curve_from_surface_uv requires at least 2 [u,v] points");
    const bool closed = op.value("closed", false);

    ProSurface surf = nullptr;
    if (ProSurfaceInit((ProSolid)board, surface_id, &surf) != PRO_TK_NO_ERROR || !surf)
        throw std::runtime_error("curve_from_surface_uv could not resolve surface " +
                                 std::to_string(surface_id));

    auto units = inspect_length_units(board);
    auto scale = length_scale_to_mm(board, units);
    if (!scale.known || !(scale.scale > 0.0))
        throw std::runtime_error("curve_from_surface_uv requires a known model length unit scale");

    std::vector<std::array<double, 3>> pts_mm;
    pts_mm.reserve(raw_uv.size());
    int outside_count = 0;
    for (const auto &uv_item : raw_uv) {
        if (!uv_item.is_array() || uv_item.size() != 2)
            throw std::runtime_error("curve_from_surface_uv uv_points must be [u,v] arrays");
        ProUvParam uv = {uv_item[0].get<double>(), uv_item[1].get<double>()};
        if (!std::isfinite(uv[0]) || !std::isfinite(uv[1]))
            throw std::runtime_error("curve_from_surface_uv UV coordinates must be finite");
        ProUvStatus uv_stat = PRO_UV_OUTSIDE;
        if (ProSurfaceUvpntVerify((ProSolid)board, surf, uv, &uv_stat) == PRO_TK_NO_ERROR &&
            uv_stat != PRO_UV_INSIDE)
            outside_count++;
        ProVector xyz{}, d1[2]{}, d2[3]{}, nrm{};
        const ProError eval_code = ProSurfaceXyzdataEval(surf, uv, xyz, d1, d2, nrm);
        if (eval_code != PRO_TK_NO_ERROR)
            throw std::runtime_error("ProSurfaceXyzdataEval failed at UV with code " +
                                     std::to_string((int)eval_code));
        pts_mm.push_back({xyz[0] * scale.scale, xyz[1] * scale.scale, xyz[2] * scale.scale});
    }

    std::string ibl_path;
    ProFeature feat = create_curve_from_ibl_points(label, pts_mm, closed, scale, ibl_path);
    auto candidates = collect_spatial_curves(feat, scale);
    if (candidates.empty())
        throw std::runtime_error("curve_from_surface_uv produced no curve geometry item");

    const SpatialCurveCandidate *chosen = &candidates[0];
    for (const auto &c : candidates) {
        if (!c.composite) {
            chosen = &c;
            break;
        }
    }

    J errors_mm = J::array();
    double max_err_mm = 0.0;
    bool errors_ok = false;
    measure_point_errors_against_curve(chosen->curve, pts_mm, scale, errors_mm, max_err_mm,
                                       errors_ok);

    J details = {
        {"op", "curve_from_surface_uv"},
        {"prototype", true},
        {"label", label},
        {"surface_id", surface_id},
        {"feature_id", (int)feat.id},
        {"curve_id", chosen->id},
        {"uv_point_count", (int)pts_mm.size()},
        {"outside_contour_count", outside_count},
        {"closed", closed},
        {"max_point_error_mm", errors_ok ? J(max_err_mm) : J(nullptr)},
        {"curve_length_mm",
         chosen->length.available ? J(chosen->length.value * scale.scale) : J(nullptr)},
        {"associative_to_parent_surface", false},
        {"prototype_note",
         "Creo TOOLKIT has no documented parametric UV-point-list curve-on-surface tree; "
         "this prototype evaluates UV on the target surface into an imported IBL curve, so "
         "cross-seam spans are not bridged and parent-surface edits do not update the curve"}};
    stage_operation_result(details);
}
