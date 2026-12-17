"""Pure offline surface & loft preflight: G1/G2 seam curvature evaluation and loft chain continuity checks."""

from __future__ import annotations

import math
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field

Vec3 = tuple[float, float, float]
SeamStatus = Literal["passed", "failed", "incomplete"]

MIN_EDGE_SAMPLES: int = 5
MAX_EDGE_SAMPLES: int = 129


class SeamG1Report(BaseModel):
    """Sampled bilateral G1 tangent & gap continuity assessment."""

    model_config = ConfigDict(extra="forbid")

    status: SeamStatus
    max_gap_mm: float | None = None
    max_normal_angle_deg: float | None = None
    reasons: list[str] = Field(default_factory=list)


class SeamG2Report(BaseModel):
    """Sampled G2 normal-curvature jump assessment across a surface seam."""

    model_config = ConfigDict(extra="forbid")

    status: SeamStatus
    g1_status: SeamStatus
    curvature_tolerance_per_mm: float
    measured_stations: int = 0
    expected_stations: int = 0
    max_jump_per_mm: float | None = None
    worst_station: dict[str, Any] | None = None
    reasons: list[str] = Field(default_factory=list)


class LoftChainReport(BaseModel):
    """Offline preflight report for loft/boundary-blend section & guide curves."""

    model_config = ConfigDict(extra="forbid")

    ok: bool
    section_count: int
    guide_count: int
    all_closed: bool
    all_open: bool
    twist_detected: bool = False
    reversed_section_indices: list[int] = Field(default_factory=list)
    guide_deviations_mm: list[dict[str, Any]] = Field(default_factory=list)
    issues: list[str] = Field(default_factory=list)


def _vec3(value: Any) -> Vec3:
    if (
        not isinstance(value, (list, tuple))
        or len(value) != 3
        or not all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(float(x)) for x in value)
    ):
        raise ValueError("Expected three finite 3D coordinates")
    return (float(value[0]), float(value[1]), float(value[2]))


def _dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _unit(v: Vec3) -> Vec3:
    length = math.hypot(*v)
    if not (1e-12 < length < math.inf):
        raise ValueError("Degenerate zero-length tangent vector")
    return (v[0] / length, v[1] / length, v[2] / length)


def _surface_frame(jet: dict[str, Any]) -> tuple[Vec3, Vec3, Vec3, Vec3]:
    """Build orthonormal tangent frame and second fundamental form (uu, xy, yy) from surface jet."""
    du, dv = _vec3(jet["du"]), _vec3(jet["dv"])
    lu, lv = math.hypot(*du), math.hypot(*dv)
    x, v = _unit(du), _unit(dv)
    perp = _cross(x, v)
    sine = math.hypot(*perp)
    if sine < 1e-10:
        raise ValueError("Singular surface parameterization (du parallel to dv)")
    n = _unit(perp)
    cosine = _dot(x, v)
    uu = _dot(n, _vec3(jet["duu"])) / (lu * lu)
    uv = _dot(n, _vec3(jet["duv"])) / (lu * lv)
    vv = _dot(n, _vec3(jet["dvv"])) / (lv * lv)
    xy = (uv - cosine * uu) / sine
    yy = (vv - 2.0 * cosine * uv + cosine * cosine * uu) / (sine * sine)
    return n, x, _cross(n, x), (uu, xy, yy)


def compare_surface_jets(jet_a: dict[str, Any], jet_b: dict[str, Any]) -> tuple[float, float]:
    """Return (tangent_plane_angle_deg, max_normal_curvature_jump_per_mm) between two surface jets."""
    na, xa, _, (aa, ab, ac) = _surface_frame(jet_a)
    nb, xb, yb, (ba, bb, bc) = _surface_frame(jet_b)
    sign = 1.0 if _dot(na, nb) >= 0.0 else -1.0
    aligned = (sign * nb[0], sign * nb[1], sign * nb[2])
    axis = _cross(na, aligned)
    cosine = max(-1.0, min(1.0, _dot(na, aligned)))
    plane_angle = math.degrees(math.atan2(math.hypot(*axis), cosine))

    # Minimal rotation transporting frame A into B's tangent plane
    first = _cross(axis, xa)
    second = _cross(axis, first)
    denom = max(1e-12, 1.0 + cosine)
    ex = _unit((xa[0] + first[0] + second[0] / denom, xa[1] + first[1] + second[1] / denom, xa[2] + first[2] + second[2] / denom))
    ey = _cross(aligned, ex)
    u, v = _dot(ex, xb), _dot(ex, yb)
    w, z = _dot(ey, xb), _dot(ey, yb)
    da = aa - sign * (ba * u * u + 2.0 * bb * u * v + bc * v * v)
    db = ab - sign * (ba * u * w + bb * (u * z + v * w) + bc * v * z)
    dc = ac - sign * (ba * w * w + 2.0 * bb * w * z + bc * z * z)
    # Spectral norm of symmetric 2x2 curvature-difference tensor
    jump = abs(0.5 * (da + dc)) + math.hypot(0.5 * (da - dc), db)
    if not math.isfinite(jump):
        raise ValueError("Curvature difference is outside finite range")
    return round(plane_angle, 6), round(jump, 6)


def assess_seam_g1(seam: dict[str, Any]) -> SeamG1Report:
    """Assess bilateral G1 continuity (gap and normal angle) from a seam inspection receipt."""
    reasons: list[str] = []
    status_obj = seam.get("status")
    if isinstance(status_obj, dict) and status_obj.get("available") is False:
        return SeamG1Report(status="incomplete", reasons=["measurement_unavailable"])

    gap = seam.get("max_gap_mm")
    angle = seam.get("max_normal_angle_deg")
    tol = seam.get("tolerance_mm", 0.01)
    angle_tol = seam.get("angle_tolerance_deg", 1.0)

    if not isinstance(gap, (int, float)) or not isinstance(angle, (int, float)):
        return SeamG1Report(status="incomplete", reasons=["missing_gap_or_angle_evidence"])

    gap_f, angle_f = float(gap), float(angle)
    tol_f, angle_tol_f = float(tol), float(angle_tol)
    if gap_f > tol_f:
        reasons.append("gap_exceeds_tolerance")
    if angle_f > angle_tol_f:
        reasons.append("angle_exceeds_tolerance")

    n = seam.get("samples_per_edge")
    if isinstance(n, int) and not (MIN_EDGE_SAMPLES <= n <= MAX_EDGE_SAMPLES):
        reasons.append("invalid_sample_density")

    if any(r in reasons for r in ("gap_exceeds_tolerance", "angle_exceeds_tolerance")):
        verdict: SeamStatus = "failed"
    elif reasons:
        verdict = "incomplete"
    else:
        verdict = "passed"
    return SeamG1Report(status=verdict, max_gap_mm=round(gap_f, 6), max_normal_angle_deg=round(angle_f, 6), reasons=reasons)


def assess_seam_g2(seam: dict[str, Any], curvature_tol_per_mm: float = 0.02) -> SeamG2Report:
    """Evaluate sampled G2 normal-curvature continuity using exact jet transport across a seam."""
    if curvature_tol_per_mm < 0.0 or not math.isfinite(curvature_tol_per_mm):
        raise ValueError("curvature_tol_per_mm must be finite and non-negative")

    g1 = assess_seam_g1(seam)
    reasons: list[str] = []
    if g1.status == "failed":
        reasons.append("g1_failed")
    elif g1.status != "passed":
        reasons.append("g1_incomplete")

    gap_tol = float(seam.get("tolerance_mm", 0.01))
    angle_tol = float(seam.get("angle_tolerance_deg", 1.0))
    rows = seam.get("samples")
    if not isinstance(rows, list) or not rows:
        reasons.append("missing_curvature_evidence")
        return SeamG2Report(
            status="failed" if g1.status == "failed" else "incomplete",
            g1_status=g1.status,
            curvature_tolerance_per_mm=curvature_tol_per_mm,
            reasons=reasons,
        )

    measured = 0
    max_jump: float | None = None
    worst: dict[str, Any] | None = None
    for idx, row in enumerate(rows):
        if not isinstance(row, dict) or row.get("paired") is False:
            continue
        try:
            p = _vec3(row["point_self_mm"])
            q = _vec3(row["point_other_mm"])
            if math.dist(p, q) > gap_tol:
                if "gap_exceeds_tolerance" not in reasons:
                    reasons.append("gap_exceeds_tolerance")
                continue
            angle, jump = compare_surface_jets(row["jet_self"], row["jet_other"])
            if angle > angle_tol:
                if "tangent_plane_mismatch" not in reasons:
                    reasons.append("tangent_plane_mismatch")
                continue
        except (KeyError, TypeError, ValueError):
            continue
        measured += 1
        if max_jump is None or jump > max_jump:
            max_jump = jump
            worst = {"station_index": idx, "t_self": row.get("t_self"), "point_mm": list(p), "jump_per_mm": jump}

    if max_jump is not None and max_jump > curvature_tol_per_mm:
        reasons.append("curvature_jump_exceeds_tolerance")

    fail_keys = {"g1_failed", "gap_exceeds_tolerance", "tangent_plane_mismatch", "curvature_jump_exceeds_tolerance"}
    if any(r in fail_keys for r in reasons):
        status: SeamStatus = "failed"
    elif measured == 0 or measured < len(rows):
        if "missing_curvature_evidence" not in reasons:
            reasons.append("missing_curvature_evidence")
        status = "incomplete"
    else:
        status = "passed" if g1.status == "passed" else "incomplete"

    return SeamG2Report(
        status=status,
        g1_status=g1.status,
        curvature_tolerance_per_mm=curvature_tol_per_mm,
        measured_stations=measured,
        expected_stations=len(rows),
        max_jump_per_mm=max_jump,
        worst_station=worst,
        reasons=reasons,
    )


def _polyline_direction_vec(pts: list[Vec3], closed: bool) -> Vec3:
    if closed and len(pts) >= 3:
        # Newell's method polygon normal gives consistent winding orientation in 3D
        nx = ny = nz = 0.0
        n = len(pts)
        for i in range(n):
            p, q = pts[i], pts[(i + 1) % n]
            nx += (p[1] - q[1]) * (p[2] + q[2])
            ny += (p[2] - q[2]) * (p[0] + q[0])
            nz += (p[0] - q[0]) * (p[1] + q[1])
        mag = math.hypot(nx, ny, nz)
        return (nx / mag, ny / mag, nz / mag) if mag > 1e-12 else (0.0, 0.0, 1.0)
    dx = pts[-1][0] - pts[0][0]
    dy = pts[-1][1] - pts[0][1]
    dz = pts[-1][2] - pts[0][2]
    mag = math.hypot(dx, dy, dz)
    return (dx / mag, dy / mag, dz / mag) if mag > 1e-12 else (1.0, 0.0, 0.0)


def _point_to_seg_dist3(p: Vec3, a: Vec3, b: Vec3) -> float:
    ab = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    ap = (p[0] - a[0], p[1] - a[1], p[2] - a[2])
    ab2 = _dot(ab, ab)
    if ab2 <= 1e-15:
        return math.dist(p, a)
    t = max(0.0, min(1.0, _dot(ap, ab) / ab2))
    proj = (a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2])
    return math.dist(p, proj)


def _polyline_min_dist3(poly_a: list[Vec3], poly_b: list[Vec3]) -> float:
    best = math.inf
    for p in poly_a:
        for i in range(len(poly_b) - 1):
            d = _point_to_seg_dist3(p, poly_b[i], poly_b[i + 1])
            if d < best:
                best = d
    for p in poly_b:
        for i in range(len(poly_a) - 1):
            d = _point_to_seg_dist3(p, poly_a[i], poly_a[i + 1])
            if d < best:
                best = d
    return best


def preflight_loft_chains(
    sections: list[list[Vec3]],
    *,
    guides: list[list[Vec3]] | None = None,
    tol_mm: float = 0.02,
) -> LoftChainReport:
    """Validate loft/boundary-blend section closure, winding/direction consistency, and guide contact."""
    issues: list[str] = []
    guide_list = guides or []
    if len(sections) < 2:
        return LoftChainReport(
            ok=False,
            section_count=len(sections),
            guide_count=len(guide_list),
            all_closed=False,
            all_open=False,
            issues=["Loft/boundary_blend requires at least 2 sections."],
        )

    closed_flags: list[bool] = []
    orient_vecs: list[Vec3] = []
    for idx, sec in enumerate(sections):
        if len(sec) < 2:
            issues.append(f"Section[{idx}] has fewer than 2 points.")
            continue
        is_closed = len(sec) >= 4 and math.dist(sec[0], sec[-1]) <= tol_mm
        closed_flags.append(is_closed)
        orient_vecs.append(_polyline_direction_vec(sec, is_closed))
        # Check degenerate consecutive samples
        for k in range(len(sec) - 1):
            if math.dist(sec[k], sec[k + 1]) <= 1e-6:
                issues.append(f"Section[{idx}] has duplicate/zero-length segment at vertex {k}.")
                break

    all_closed = bool(closed_flags) and all(closed_flags)
    all_open = bool(closed_flags) and not any(closed_flags)
    if not all_closed and not all_open:
        issues.append("Mixed open and closed sections detected; loft sections must be uniformly open or closed.")

    reversed_indices: list[int] = []
    if len(orient_vecs) >= 2:
        ref = orient_vecs[0]
        for idx in range(1, len(orient_vecs)):
            if _dot(ref, orient_vecs[idx]) < -0.1:
                reversed_indices.append(idx)
    twist_detected = len(reversed_indices) > 0
    if twist_detected:
        issues.append(
            f"Opposing section winding/direction detected at section indices {reversed_indices}; "
            "reverse those profiles to prevent twisted/self-intersecting loft surfaces."
        )

    guide_devs: list[dict[str, Any]] = []
    for g_idx, guide in enumerate(guide_list):
        if len(guide) < 2:
            issues.append(f"Guide[{g_idx}] has fewer than 2 points.")
            continue
        for s_idx, sec in enumerate(sections):
            if len(sec) < 2:
                continue
            d = _polyline_min_dist3(guide, sec)
            if d > tol_mm:
                guide_devs.append({"guide_index": g_idx, "section_index": s_idx, "gap_mm": round(d, 5)})
                issues.append(f"Guide[{g_idx}] misses Section[{s_idx}] by {d:.4f}mm (> tol {tol_mm}mm).")

    return LoftChainReport(
        ok=len(issues) == 0,
        section_count=len(sections),
        guide_count=len(guide_list),
        all_closed=all_closed,
        all_open=all_open,
        twist_detected=twist_detected,
        reversed_section_indices=reversed_indices,
        guide_deviations_mm=guide_devs,
        issues=issues,
    )
