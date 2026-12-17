// surface_quality_toolkit.h — FEAT-099: Creo Toolkit adapters for
// native/surface_quality_core.h.
//
// Adapts ProEdge and ProSurface handles to sq::EdgeEval, sq::FaceEval and
// sq::CurvatureFace so the geometry logic in surface_quality_core.h runs
// unchanged against live Creo geometry.
#pragma once

#include <ProEdge.h>
#include <ProSurface.h>
#include <ProUvStat.h>

#include <cmath>

#include "surface_quality_core.h"

namespace sq_tk {

inline sq::EdgeEval make_edge_eval(ProEdge edge, double length_mm, double scale_to_mm) {
    sq::EdgeEval out;
    out.length = length_mm;
    out.eval = [edge, scale_to_mm](double t, sq::Vec3 &point, sq::Vec3 &tangent) -> bool {
        ProVector xyz = {0.0, 0.0, 0.0};
        ProVector deriv1 = {0.0, 0.0, 0.0};
        ProVector deriv2 = {0.0, 0.0, 0.0};
        ProVector direction = {0.0, 0.0, 0.0};
        if (ProEdgeXyzdataEval(edge, t, xyz, deriv1, deriv2, direction) != PRO_TK_NO_ERROR)
            return false;
        point = sq::v3(xyz[0] * scale_to_mm, xyz[1] * scale_to_mm, xyz[2] * scale_to_mm);
        sq::Vec3 dir = sq::v3(direction[0], direction[1], direction[2]);
        if (sq::norm(dir) > 1e-12 && sq::finite3(dir)) {
            tangent = dir;
        } else {
            tangent =
                sq::v3(deriv1[0] * scale_to_mm, deriv1[1] * scale_to_mm, deriv1[2] * scale_to_mm);
        }
        return sq::finite3(point) && sq::finite3(tangent);
    };
    return out;
}

inline sq::FaceEval make_face_eval(ProSolid solid, ProSurface surface, double scale_to_mm) {
    sq::FaceEval out;
    out.project = [solid, surface, scale_to_mm](const sq::Vec3 &p_mm, double uv[2]) -> bool {
        ProVector xyz = {p_mm.x / scale_to_mm, p_mm.y / scale_to_mm, p_mm.z / scale_to_mm};
        ProUvParam uv_out = {0.0, 0.0};
        if (ProSurfaceParamEval(solid, surface, xyz, uv_out) != PRO_TK_NO_ERROR)
            return false;
        uv[0] = uv_out[0];
        uv[1] = uv_out[1];
        return std::isfinite(uv[0]) && std::isfinite(uv[1]);
    };
    out.eval = [surface, scale_to_mm](const double uv[2], sq::Vec3 &point, sq::Vec3 &du,
                                      sq::Vec3 &dv, sq::Vec3 &normal) -> bool {
        ProUvParam uv_in = {uv[0], uv[1]};
        ProVector xyz = {0.0, 0.0, 0.0};
        ProVector deriv1[2] = {};
        ProVector deriv2[3] = {};
        ProVector nrm = {0.0, 0.0, 0.0};
        if (ProSurfaceXyzdataEval(surface, uv_in, xyz, deriv1, deriv2, nrm) != PRO_TK_NO_ERROR)
            return false;
        point = sq::v3(xyz[0] * scale_to_mm, xyz[1] * scale_to_mm, xyz[2] * scale_to_mm);
        du = sq::v3(deriv1[0][0] * scale_to_mm, deriv1[0][1] * scale_to_mm,
                    deriv1[0][2] * scale_to_mm);
        dv = sq::v3(deriv1[1][0] * scale_to_mm, deriv1[1][1] * scale_to_mm,
                    deriv1[1][2] * scale_to_mm);
        normal = sq::v3(nrm[0], nrm[1], nrm[2]);
        return sq::finite3(point) && sq::finite3(du) && sq::finite3(dv) && sq::finite3(normal);
    };
    out.inside = [solid, surface](const double uv[2]) -> int {
        ProUvParam uv_in = {uv[0], uv[1]};
        ProUvStatus status = PRO_UV_OUTSIDE;
        if (ProSurfaceUvpntVerify(solid, surface, uv_in, &status) != PRO_TK_NO_ERROR)
            return -1;
        return status == PRO_UV_INSIDE ? 1 : 0;
    };
    return out;
}

inline sq::CurvatureFace make_curvature_face(ProSolid solid, ProSurface surface, double u_min,
                                             double u_max, double v_min, double v_max,
                                             double scale_to_mm) {
    sq::CurvatureFace out;
    out.u_min = u_min;
    out.u_max = u_max;
    out.v_min = v_min;
    out.v_max = v_max;
    out.inside = [solid, surface](const double uv[2]) -> int {
        ProUvParam uv_in = {uv[0], uv[1]};
        ProUvStatus status = PRO_UV_OUTSIDE;
        if (ProSurfaceUvpntVerify(solid, surface, uv_in, &status) != PRO_TK_NO_ERROR)
            return -1;
        return status == PRO_UV_INSIDE ? 1 : 0;
    };
    out.curvature = [surface, scale_to_mm](const double uv[2], sq::Vec3 &point, double &kmax,
                                           double &kmin) -> bool {
        ProUvParam uv_in = {uv[0], uv[1]};
        ProVector xyz = {0.0, 0.0, 0.0};
        ProVector deriv1[2] = {};
        ProVector deriv2[3] = {};
        ProVector nrm = {0.0, 0.0, 0.0};
        if (ProSurfaceXyzdataEval(surface, uv_in, xyz, deriv1, deriv2, nrm) != PRO_TK_NO_ERROR)
            return false;
        double cmax = 0.0;
        double cmin = 0.0;
        ProVector dirs[2] = {};
        if (ProSurfacePrincipalCrvtEval(surface, uv_in, &cmax, &cmin, dirs) != PRO_TK_NO_ERROR)
            return false;
        point = sq::v3(xyz[0] * scale_to_mm, xyz[1] * scale_to_mm, xyz[2] * scale_to_mm);
        kmax = cmax / scale_to_mm;
        kmin = cmin / scale_to_mm;
        return sq::finite3(point) && std::isfinite(kmax) && std::isfinite(kmin);
    };
    return out;
}

} // namespace sq_tk
