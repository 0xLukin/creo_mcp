#include "pch.h"
#include "generic_api.h"
#include "inspection_units.h"
#include "assembly_units.h"
// P1-6 / FEAT-129: read-only point-in-solid and ray-material-interval probe.
//
// Uses ProSolidRayIntersectionCompute (ProSolid.h) against the live solid's
// active-body surfaces (filtering out datum planes, quilts and edge duplicates).
// Three non-axis-aligned rays cast from each query point vote on inside_solid
// via odd/even crossing parity after deduplicating coincident hits within
// tolerance; any hit within boundary_tol marks on_boundary=true. When the
// caller also supplies an explicit unit direction, one extra ray along that
// direction reports the signed material intervals [t_start, t_end] in mm.

#include <algorithm>
#include <array>
#include <cmath>
#include <set>
#include <vector>

static ProError collect_active_solid_surface_ids(std::set<int> &out_ids) {
    ProSolidBody *bodies = nullptr;
    const ProError collect_code = ProSolidBodiesCollect((ProSolid)board, &bodies);
    if (collect_code != PRO_TK_NO_ERROR)
        return collect_code;
    int body_count = 0;
    if (ProArraySizeGet((ProArray)bodies, &body_count) != PRO_TK_NO_ERROR) {
        ProArrayFree((ProArray *)&bodies);
        return PRO_TK_GENERAL_ERROR;
    }
    struct Collect {
        std::set<int> *ids;
        ProError code = PRO_TK_NO_ERROR;
    } ctx{&out_ids, PRO_TK_NO_ERROR};
    for (int i = 0; i < body_count; ++i) {
        ProSolidBodyState state = PRO_BODY_STATE_ACTIVE;
        if (ProSolidBodyStateGet(&bodies[i], &state) != PRO_TK_NO_ERROR ||
            state != PRO_BODY_STATE_ACTIVE)
            continue;
        ProError visit = ProSolidBodySurfaceVisit(
            &bodies[i],
            [](ProSurface srf, ProError status, ProAppData data) -> ProError {
                auto *c = (Collect *)data;
                if (status != PRO_TK_NO_ERROR) {
                    if (c->code == PRO_TK_NO_ERROR)
                        c->code = status;
                    return status;
                }
                int id = -1;
                if (ProSurfaceIdGet(srf, &id) == PRO_TK_NO_ERROR)
                    c->ids->insert(id);
                return PRO_TK_NO_ERROR;
            },
            &ctx);
        if (visit != PRO_TK_NO_ERROR && ctx.code == PRO_TK_NO_ERROR)
            ctx.code = visit;
    }
    ProArrayFree((ProArray *)&bodies);
    return ctx.code;
}

struct RayCastHits {
    ProError query_code = PRO_TK_NO_ERROR;
    std::vector<double> signed_t_native;
};

static RayCastHits cast_solid_ray(const double origin_native[3], const double unit_dir[3],
                                  const std::set<int> &solid_surfaces, double aperture_native,
                                  double merge_tol_native) {
    RayCastHits out;
    ProRay ray = {};
    for (int k = 0; k < 3; ++k) {
        ray.start_point[k] = origin_native[k];
        ray.dir_vector[k] = unit_dir[k];
    }
    ProSelection *sel_arr = nullptr;
    int count = 0;
    out.query_code = ProSolidRayIntersectionCompute(board, aperture_native, &ray, &sel_arr, &count);
    // ProSolid.h: ProSolidRayIntersectionCompute allocates p_sel_arr and reuses it
    // on subsequent calls — caller must NOT free sel_arr or its elements.
    if (out.query_code != PRO_TK_NO_ERROR) {
        if (out.query_code == PRO_TK_E_NOT_FOUND)
            out.query_code = PRO_TK_NO_ERROR;
        return out;
    }
    std::vector<double> raw_t;
    raw_t.reserve(count);
    for (int i = 0; i < count; ++i) {
        ProModelitem item = {};
        if (ProSelectionModelitemGet(sel_arr[i], &item) != PRO_TK_NO_ERROR)
            continue;
        if (item.type != PRO_SURFACE)
            continue;
        if (solid_surfaces.find(item.id) == solid_surfaces.end())
            continue;
        ProPoint3d hit = {};
        if (ProSelectionPoint3dGet(sel_arr[i], hit) != PRO_TK_NO_ERROR)
            continue;
        double t = (hit[0] - origin_native[0]) * unit_dir[0] +
                   (hit[1] - origin_native[1]) * unit_dir[1] +
                   (hit[2] - origin_native[2]) * unit_dir[2];
        if (std::isfinite(t))
            raw_t.push_back(t);
    }
    std::sort(raw_t.begin(), raw_t.end());
    for (double t : raw_t) {
        if (out.signed_t_native.empty() ||
            std::fabs(t - out.signed_t_native.back()) > merge_tol_native)
            out.signed_t_native.push_back(t);
    }
    return out;
}

J generic_probe_points(const J &op) {
    const InspectionLengthUnits units = inspect_length_units(board);
    const MillimeterScale scale = length_scale_to_mm(board, units);
    const bool has_points =
        op.contains("points") && op["points"].is_array() && !op["points"].empty();
    bool has_dir = false;
    double user_dir[3] = {0.0, 0.0, 0.0};
    if (op.contains("direction") && op["direction"].is_array() && op["direction"].size() == 3) {
        double dx = op["direction"][0].get<double>();
        double dy = op["direction"][1].get<double>();
        double dz = op["direction"][2].get<double>();
        double len = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (std::isfinite(len) && len > 1e-12) {
            user_dir[0] = dx / len;
            user_dir[1] = dy / len;
            user_dir[2] = dz / len;
            has_dir = true;
        }
    }

    J response = {
        {"status", "unavailable"},
        {"reason", nullptr},
        {"query_code", 0},
        {"units", units.code == PRO_TK_NO_ERROR ? J(utf8(units.length.name)) : J(nullptr)},
        {"scale_to_mm", scale.known ? J(scale.scale) : J(nullptr)},
        {"direction", has_dir ? J::array({user_dir[0], user_dir[1], user_dir[2]}) : J(nullptr)},
        {"active_solid_surface_count", 0},
        {"results", J::array()},
    };

    if (!has_points) {
        response["reason"] = "invalid_points";
        response["query_code"] = (int)PRO_TK_BAD_INPUTS;
        return response;
    }
    if (!scale.known) {
        response["reason"] = "unit_scale_unknown";
        response["query_code"] =
            (int)(scale.unit_query_code != PRO_TK_NO_ERROR ? scale.unit_query_code
                                                           : scale.conversion_query_code);
        return response;
    }

    std::set<int> solid_surfaces;
    const ProError surf_code = collect_active_solid_surface_ids(solid_surfaces);
    response["active_solid_surface_count"] = (int)solid_surfaces.size();
    if (surf_code != PRO_TK_NO_ERROR && solid_surfaces.empty()) {
        response["reason"] = "solid_surfaces_unavailable";
        response["query_code"] = (int)surf_code;
        return response;
    }

    // Three irrational-ratio unit vectors minimize grazing hits on principal planes/edges.
    static const std::array<std::array<double, 3>, 3> vote_dirs = {{
        {0.7310552645526453, 0.5170390814141414, 0.4452291109911099},
        {0.3191538243211462, 0.8414709848078965, -0.4362705152035401},
        {-0.6123724356957945, 0.2738612787525831, 0.7416198487095663},
    }};
    // Normalize exact unit length at runtime to avoid any rounding drift.
    std::array<std::array<double, 3>, 3> dirs = vote_dirs;
    for (auto &d : dirs) {
        double n = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        d[0] /= n;
        d[1] /= n;
        d[2] /= n;
    }

    // ProSolid.h: aperture_radius is in pixels (<= 0 uses Creo's default).
    const double aperture_pixels = 0.0;
    const double merge_tol_native = 1e-3 / scale.scale;
    const double boundary_tol_native = 1e-3 / scale.scale;

    J results = J::array();
    int point_index = 0;
    for (const auto &pt : op["points"]) {
        double p_mm[3] = {pt[0].get<double>(), pt[1].get<double>(), pt[2].get<double>()};
        double p_native[3] = {p_mm[0] / scale.scale, p_mm[1] / scale.scale, p_mm[2] / scale.scale};

        int inside_votes = 0;
        int outside_votes = 0;
        bool on_boundary = false;
        int valid_rays = 0;
        ProError first_ray_err = PRO_TK_NO_ERROR;

        if (solid_surfaces.empty()) {
            outside_votes = 3;
            valid_rays = 3;
        } else {
            for (const auto &d : dirs) {
                RayCastHits hits = cast_solid_ray(p_native, d.data(), solid_surfaces,
                                                  aperture_pixels, merge_tol_native);
                if (hits.query_code != PRO_TK_NO_ERROR) {
                    if (first_ray_err == PRO_TK_NO_ERROR)
                        first_ray_err = hits.query_code;
                    continue;
                }
                ++valid_rays;
                int pos_count = 0;
                bool boundary_hit = false;
                for (double t : hits.signed_t_native) {
                    if (std::fabs(t) <= boundary_tol_native) {
                        boundary_hit = true;
                        break;
                    }
                    if (t > 0.0)
                        ++pos_count;
                }
                if (boundary_hit) {
                    on_boundary = true;
                } else if ((pos_count % 2) == 1) {
                    ++inside_votes;
                } else {
                    ++outside_votes;
                }
            }
        }

        J entry = {
            {"index", point_index},
            {"point_mm", J::array({p_mm[0], p_mm[1], p_mm[2]})},
            {"inside_solid",
             valid_rays > 0 ? J(on_boundary || inside_votes > outside_votes) : J(nullptr)},
            {"on_boundary", valid_rays > 0 ? J(on_boundary) : J(nullptr)},
            {"votes",
             {{"inside", inside_votes}, {"outside", outside_votes}, {"valid_rays", valid_rays}}},
        };
        if (first_ray_err != PRO_TK_NO_ERROR)
            entry["ray_query_code"] = (int)first_ray_err;

        if (has_dir) {
            if (solid_surfaces.empty()) {
                entry["material_intervals_mm"] = J::array();
                entry["ray_hits_mm"] = J::array();
            } else {
                RayCastHits dh = cast_solid_ray(p_native, user_dir, solid_surfaces, aperture_pixels,
                                                merge_tol_native);
                J hits_mm = J::array();
                for (double t : dh.signed_t_native)
                    hits_mm.push_back(t * scale.scale);
                entry["ray_hits_mm"] = hits_mm;
                J intervals = J::array();
                for (size_t k = 0; k + 1 < dh.signed_t_native.size(); k += 2) {
                    intervals.push_back(J::array({dh.signed_t_native[k] * scale.scale,
                                                  dh.signed_t_native[k + 1] * scale.scale}));
                }
                entry["material_intervals_mm"] = intervals;
                if (dh.query_code != PRO_TK_NO_ERROR)
                    entry["direction_query_code"] = (int)dh.query_code;
            }
        }
        results.push_back(std::move(entry));
        ++point_index;
    }

    response["status"] = "measured";
    response["results"] = std::move(results);
    return response;
}
