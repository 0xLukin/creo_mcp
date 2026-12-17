"""Industrial plastic injection-molding macro lowering (6 real-geometry macros, zero stubs).

Pure offline compiler module (zero I/O): validates molding design rules and lowers high-level
macros into deterministic native Creo 12.4 ops aligned with v2_exec_plan & generic_solid.cpp.
Note: Creo extrude draft_angle uses negative values to taper INWARD from the sketch plane.
"""

from __future__ import annotations

import math
from typing import Any

from creo_v2.compiler.dsl_parser import CompiledOp
from creo_v2.compiler.mechanism_macros import MECHANISM_MACROS, lower_single_mechanism_macro
from creo_v2.domain.dfm_rules import (
    BOSS_WALL_RATIO_MAX,
    MAX_RIB_HEIGHT_RATIO,
    MOVING_JOINT_MIN_CLEARANCE_MM,
    RIB_THICKNESS_RATIO_MAX,
    RIB_THICKNESS_RATIO_MIN,
    RIB_TOP_MIN_MM,
    SHUTOFF_MIN_DRAFT_DEG,
    SNAP_FIT_MAX_STRAIN_ABS,
)
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.reverse import SkeletonDocument
from creo_v2.domain.tolerances import (
    M_SCREW_BOSS_TABLE,
    PLASTIC_TOLERANCE_TABLE,
    FitCategory,
)

LOWERABLE_MACROS: frozenset[str] = frozenset(
    {
        "macro:boss", "macro:lip_groove", "macro:rib_network",
        "macro:pin_hole_pair", "macro:mating_half",
        "macro:snap_fit", "macro:hinge_joint",
    }
) | MECHANISM_MACROS
_PLANE_NORMALS: dict[str, tuple[float, float, float]] = {
    "XY": (0.0, 0.0, 1.0),
    "TOP": (0.0, 0.0, 1.0),
    "XZ": (0.0, -1.0, 0.0),
    "FRONT": (0.0, -1.0, 0.0),
    "YZ": (1.0, 0.0, 0.0),
    "RIGHT": (1.0, 0.0, 0.0),
}
_CANON_PLANE: dict[str, str] = {
    "XY": "XY", "TOP": "XY", "XZ": "XZ", "FRONT": "XZ", "YZ": "YZ", "RIGHT": "YZ",
}


def _f(params: dict[str, Any], key: str, default: float) -> float:
    val = params.get(key, default)
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Macro param '{key}' must be numeric.", stage="macro_lowering", guide_topic="toy_macros")
    return float(val)


def _xyz(params: dict[str, Any]) -> tuple[float, float, float]:
    pt = params.get("point") or params.get("center") or [0.0, 0.0, 0.0]
    if not isinstance(pt, (list, tuple)) or len(pt) not in (2, 3):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Macro 'point'/'center' must be [x,y] or [x,y,z].", stage="macro_lowering", guide_topic="toy_macros")
    x, y = float(pt[0]), float(pt[1])
    z = float(pt[2]) if len(pt) == 3 else _f(params, "offset_mm", 0.0)
    return x, y, z


def _project_xyz_to_plane(plane: str, x: float, y: float, z: float) -> tuple[float, float, float]:
    """Project world (x,y,z) into Creo sketch frame (u, v, offset_along_principal_axis).

    Note: In Creo generic_sketch.cpp, XZ (axis='y') datum plane offset moves along world +Y
    even though the resulting plane normal is flipped to (0, -1, 0).
    """
    cp = _CANON_PLANE.get(plane.upper(), "XY")
    if cp == "YZ":
        return (round(y, 4), round(z, 4), round(x, 4))
    if cp == "XZ":
        return (round(x, 4), round(z, 4), round(y, 4))
    return (round(x, 4), round(y, 4), round(z, 4))


def _offset_step_sign(plane: str, direction: str) -> float:
    """Return +1/-1 for how world-axis offset_mm changes when moving along `direction` on `plane`.

    XY (+Z normal, +Z offset) & YZ (+X normal, +X offset): positive=+1, negative=-1.
    XZ (-Y normal, +Y offset): positive moves along -Y (-1), negative moves along +Y (+1).
    """
    cp = _CANON_PLANE.get(plane.upper(), "XY")
    dir_sign = -1.0 if direction == "negative" else 1.0
    return -dir_sign if cp == "XZ" else dir_sign


def _resolve_frame(
    params: dict[str, Any],
    *,
    default_axis: tuple[float, float, float] | None = None,
    xyz: tuple[float, float, float] | None = None,
) -> tuple[str, str, list[float], float, float, float]:
    """Resolve (plane, direction, pull_dir, u, v, offset_mm) honoring explicit plane, axis & pull_dir."""
    px, py, pz = xyz if xyz is not None else _xyz(params)
    raw_axis = params.get("axis")
    axis_vec: tuple[float, float, float] | None = None
    if isinstance(raw_axis, (list, tuple)) and len(raw_axis) == 3:
        axis_vec = (float(raw_axis[0]), float(raw_axis[1]), float(raw_axis[2]))
    elif default_axis is not None:
        axis_vec = default_axis

    if "plane" in params and params["plane"] is not None:
        plane = _CANON_PLANE.get(str(params["plane"]).upper(), str(params["plane"]))
        direction = str(params.get("direction", "positive"))
    elif axis_vec is not None:
        ax, ay, az = axis_vec
        if abs(ax) >= abs(ay) and abs(ax) >= abs(az) and abs(ax) > 1e-6:
            plane, direction = "YZ", ("positive" if ax >= 0 else "negative")
        elif abs(ay) >= abs(ax) and abs(ay) >= abs(az) and abs(ay) > 1e-6:
            # XZ plane normal in Creo generic_sketch.cpp is (0, -1, 0)
            plane, direction = "XZ", ("negative" if ay >= 0 else "positive")
        else:
            plane, direction = "XY", ("positive" if az >= 0 else "negative")
        if "direction" in params and params["direction"] is not None:
            direction = str(params["direction"])
    else:
        plane = "XY"
        direction = str(params.get("direction", "positive"))

    raw_pull = params.get("pull_dir")
    if isinstance(raw_pull, (list, tuple)) and len(raw_pull) == 3:
        dx, dy, dz = float(raw_pull[0]), float(raw_pull[1]), float(raw_pull[2])
        mag = math.sqrt(dx * dx + dy * dy + dz * dz) or 1.0
        pull_dir = [round(dx / mag, 4), round(dy / mag, 4), round(dz / mag, 4)]
    elif axis_vec is not None:
        mag = math.sqrt(axis_vec[0] ** 2 + axis_vec[1] ** 2 + axis_vec[2] ** 2) or 1.0
        pull_dir = [round(axis_vec[0] / mag, 4), round(axis_vec[1] / mag, 4), round(axis_vec[2] / mag, 4)]
    else:
        nx, ny, nz = _PLANE_NORMALS.get(plane.upper(), (0.0, 0.0, 1.0))
        sign = -1.0 if direction == "negative" else 1.0
        pull_dir = [round(nx * sign, 4), round(ny * sign, 4), round(nz * sign, 4)]

    u, v, off = _project_xyz_to_plane(plane, px, py, pz)
    if "point" not in params and "center" not in params and "offset_mm" in params:
        off = _f(params, "offset_mm", off)
    return plane, direction, pull_dir, u, v, off


def _extrude_params(
    *,
    plane: str,
    offset_mm: float,
    direction: str,
    depth_mm: float,
    profile: dict[str, Any],
    draft_deg: float | None = None,
    src_params: dict[str, Any] | None = None,
    allow_depth_override: bool = False,
) -> dict[str, Any]:
    out: dict[str, Any] = {
        "plane": plane,
        "offset_mm": round(offset_mm, 3),
        "direction": direction,
        "profile": profile,
    }
    depth_type = str((src_params or {}).get("depth_type", "blind")).lower() if allow_depth_override else "blind"
    if depth_type not in ("blind", "to_next", "to_surface", "through_all"):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Unsupported depth_type '{depth_type}'.", stage="macro_lowering", guide_topic="toy_macros")
    if depth_type == "to_surface":
        surf_ref = (src_params or {}).get("to_surface_ref")
        if surf_ref is None:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "depth_type='to_surface' requires 'to_surface_ref'.", stage="macro_lowering", guide_topic="toy_macros")
        out["depth_type"] = "to_surface"
        out["to_surface_ref"] = surf_ref
    elif depth_type in ("to_next", "through_all"):
        out["depth_type"] = depth_type
    else:
        out["depth_mm"] = round(depth_mm, 3)

    if draft_deg is not None and abs(draft_deg) > 1e-6 and depth_type != "through_all":
        # Negative angle tapers INWARD from the sketch plane in Creo Pro/TOOLKIT.
        out["draft_angle"] = round(-abs(draft_deg), 3)
    return out


def _plane_normal_vec(plane: str, direction: str) -> list[float]:
    nx, ny, nz = _PLANE_NORMALS.get(plane.upper(), (0.0, 0.0, 1.0))
    sign = -1.0 if direction == "negative" else 1.0
    return [round(nx * sign, 4), round(ny * sign, 4), round(nz * sign, 4)]


def _offset_interval(off: float, sign: float, back_z: float, reach_z: float) -> tuple[float, float]:
    a = off - sign * back_z
    b = off + sign * reach_z
    return (round(min(a, b), 3), round(max(a, b), 3))


def _plane_world_bbox_span(
    plane: str,
    u: float,
    v: float,
    off_lo: float,
    off_hi: float,
    r: float,
    pad: float,
) -> dict[str, list[float]]:
    cp = _CANON_PLANE.get(plane.upper(), "XY")
    if cp == "YZ":
        return {"min": [off_lo, round(u - r - pad, 3), round(v - r - pad, 3)],
                "max": [off_hi, round(u + r + pad, 3), round(v + r + pad, 3)]}
    if cp == "XZ":
        return {"min": [round(u - r - pad, 3), off_lo, round(v - r - pad, 3)],
                "max": [round(u + r + pad, 3), off_hi, round(v + r + pad, 3)]}
    return {"min": [round(u - r - pad, 3), round(v - r - pad, 3), off_lo],
            "max": [round(u + r + pad, 3), round(v + r + pad, 3), off_hi]}


def _plane_world_bbox(
    plane: str, u: float, v: float, off: float, r: float, pad: float, half_z: float = 0.25,
) -> dict[str, list[float]]:
    return _plane_world_bbox_span(plane, u, v, round(off - half_z, 3), round(off + half_z, 3), r, pad)


def _plane_rect_bbox_span(
    plane: str,
    u_min: float,
    u_max: float,
    v_min: float,
    v_max: float,
    off_lo: float,
    off_hi: float,
    pad: float,
) -> dict[str, list[float]]:
    cp = _CANON_PLANE.get(plane.upper(), "XY")
    if cp == "YZ":
        return {"min": [off_lo, round(u_min - pad, 3), round(v_min - pad, 3)],
                "max": [off_hi, round(u_max + pad, 3), round(v_max + pad, 3)]}
    if cp == "XZ":
        return {"min": [round(u_min - pad, 3), off_lo, round(v_min - pad, 3)],
                "max": [round(u_max + pad, 3), off_hi, round(v_max + pad, 3)]}
    return {"min": [round(u_min - pad, 3), round(v_min - pad, 3), off_lo],
            "max": [round(u_max + pad, 3), round(v_max + pad, 3), off_hi]}


def _plane_rect_bbox(
    plane: str,
    u_min: float,
    u_max: float,
    v_min: float,
    v_max: float,
    off: float,
    pad: float,
    half_z: float = 0.25,
) -> dict[str, list[float]]:
    return _plane_rect_bbox_span(plane, u_min, u_max, v_min, v_max, round(off - half_z, 3), round(off + half_z, 3), pad)


def _circle_edge_selector(
    feat_label: str,
    plane: str,
    u: float,
    v: float,
    off: float,
    radius: float,
    *,
    tol_mm: float = 0.2,
    root_sign: float = 0.0,
    root_reach: float = 0.0,
) -> dict[str, Any]:
    pad = max(0.45, radius * 0.25)
    eff_tol = round(max(0.1, tol_mm), 3)
    if root_reach > 0.0 and abs(root_sign) > 0.5:
        off_lo, off_hi = _offset_interval(off, root_sign, 0.35, root_reach)
        bbox = _plane_world_bbox_span(plane, u, v, off_lo, off_hi, radius, pad)
    else:
        bbox = _plane_world_bbox(plane, u, v, off, radius, pad, half_z=0.25)
    return {
        "select": "edge",
        "where": {
            "feature": f"@{feat_label}",
            "curve_type": "circle",
            "radius_mm": round(radius, 3),
            "tol_mm": eff_tol,
            "bbox": bbox,
        },
        "cardinality": "many",
    }


def _rect_poly_from_segment(x1: float, y1: float, x2: float, y2: float, thickness: float) -> list[list[float]]:
    dx, dy = x2 - x1, y2 - y1
    length = math.hypot(dx, dy)
    if length < 1e-4:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Segment length must be > 0.", stage="macro_lowering", guide_topic="toy_macros")
    nx, ny = (-dy / length) * (thickness * 0.5), (dx / length) * (thickness * 0.5)
    return [
        [round(x1 + nx, 4), round(y1 + ny, 4)],
        [round(x2 + nx, 4), round(y2 + ny, 4)],
        [round(x2 - nx, 4), round(y2 - ny, 4)],
        [round(x1 - nx, 4), round(y1 - ny, 4)],
    ]


def _signed_area(pts: list[tuple[float, float]]) -> float:
    acc = 0.0
    for i in range(len(pts)):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % len(pts)]
        acc += x0 * y1 - x1 * y0
    return 0.5 * acc


def _offset_closed_polygon(pts: list[list[float]], inset_mm: float) -> list[list[float]]:
    """Inset (positive) or outset (negative) a closed 2D polygon by exact parallel line intersections."""
    clean: list[tuple[float, float]] = [(float(p[0]), float(p[1])) for p in pts]
    if len(clean) >= 2 and math.hypot(clean[0][0] - clean[-1][0], clean[0][1] - clean[-1][1]) < 1e-6:
        clean = clean[:-1]
    if len(clean) < 3:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Closed contour requires >= 3 distinct vertices.", stage="macro_lowering", guide_topic="toy_macros")
    if _signed_area(clean) < 0.0:
        clean = list(reversed(clean))

    n = len(clean)
    lines: list[tuple[tuple[float, float], tuple[float, float]]] = []
    for i in range(n):
        x0, y0 = clean[i]
        x1, y1 = clean[(i + 1) % n]
        dx, dy = x1 - x0, y1 - y0
        elen = math.hypot(dx, dy)
        if elen < 1e-6:
            continue
        # Left inward normal for CCW polygon
        nx, ny = -dy / elen, dx / elen
        lines.append(((x0 + nx * inset_mm, y0 + ny * inset_mm), (dx / elen, dy / elen)))

    m = len(lines)
    if m < 3:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Degenerate contour edges.", stage="macro_lowering", guide_topic="toy_macros")
    res: list[tuple[float, float]] = []
    for i in range(m):
        p0, d0 = lines[(i - 1) % m]
        p1, d1 = lines[i]
        cross = d0[0] * d1[1] - d0[1] * d1[0]
        if abs(cross) < 1e-7:
            res.append(p1)
        else:
            rx, ry = p1[0] - p0[0], p1[1] - p0[1]
            t = (rx * d1[1] - ry * d1[0]) / cross
            res.append((p0[0] + t * d0[0], p0[1] + t * d0[1]))
    if _signed_area(res) <= 1e-3:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Contour collapsed after {inset_mm:.3f}mm offset.", stage="macro_lowering", guide_topic="toy_macros")
    return [[round(x, 4), round(y, 4)] for x, y in res]


def _crush_rib_pin_polygon(
    cx: float, cy: float, base_r: float, rib_r: float, rib_count: int,
) -> list[list[float]]:
    """Build a crisp, symmetric 2D polygon for a pin with 3-4 evenly spaced flat-top crush ribs."""
    pts: list[list[float]] = []
    rib_half_ang = math.radians(min(10.0, max(5.0, (0.18 / max(base_r, 0.4)) * (180.0 / math.pi))))
    ramp_ang = rib_half_ang * 1.45
    arc_steps = 8
    sector = (2.0 * math.pi) / rib_count
    for k in range(rib_count):
        c_ang = k * sector
        # Symmetric crush rib trapezoid: base -> ramp -> rib_top -> ramp -> base
        pts.append([round(cx + base_r * math.cos(c_ang - ramp_ang), 4), round(cy + base_r * math.sin(c_ang - ramp_ang), 4)])
        pts.append([round(cx + rib_r * math.cos(c_ang - rib_half_ang), 4), round(cy + rib_r * math.sin(c_ang - rib_half_ang), 4)])
        pts.append([round(cx + rib_r * math.cos(c_ang + rib_half_ang), 4), round(cy + rib_r * math.sin(c_ang + rib_half_ang), 4)])
        pts.append([round(cx + base_r * math.cos(c_ang + ramp_ang), 4), round(cy + base_r * math.sin(c_ang + ramp_ang), 4)])
        # Smooth circular base arc between adjacent crush ribs
        a_start = c_ang + ramp_ang
        a_end = (k + 1) * sector - ramp_ang
        for s in range(1, arc_steps):
            theta = a_start + (a_end - a_start) * (s / arc_steps)
            pts.append([round(cx + base_r * math.cos(theta), 4), round(cy + base_r * math.sin(theta), 4)])
    return pts


def _lower_boss(op: CompiledOp, warnings: list[str]) -> list[CompiledOp]:
    """Lower macro:boss with inward outer/inner draft, real crater relief groove, sloped gussets, R0.3 & C0.3."""
    p = op.params
    lbl = op.label or f"boss_{op.index + 1}"
    wall_t = _f(p, "wall_t_mm", 1.4)
    screw = p.get("screw_size")
    if isinstance(screw, str) and screw:
        std = M_SCREW_BOSS_TABLE.get(screw.upper())
        if std is None:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Unsupported screw_size '{screw}'. Supported: {', '.join(sorted(M_SCREW_BOSS_TABLE))}.", stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="tolerance_table")
        inner_dia = _f(p, "inner_dia_mm", std.pilot_hole_dia_mm)
        default_od = max(round(inner_dia + 1.2, 3), min(std.outer_dia_mm, round(inner_dia + 2.0 * min(0.65, BOSS_WALL_RATIO_MAX) * wall_t, 3)))
        outer_dia = _f(p, "outer_dia_mm", default_od)
        height_mm = _f(p, "height_mm", std.min_engagement_mm + 1.0)
    else:
        inner_dia = _f(p, "inner_dia_mm", 1.6)
        outer_dia = _f(p, "outer_dia_mm", round(inner_dia + 2.0 * 0.6 * wall_t, 3))
        height_mm = _f(p, "height_mm", 6.0)

    if outer_dia <= inner_dia + 0.4:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Boss outer_dia_mm ({outer_dia}) must exceed inner_dia_mm ({inner_dia}) by >=0.4mm.", stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="toy_macros")

    boss_wall = (outer_dia - inner_dia) * 0.5
    max_wall = BOSS_WALL_RATIO_MAX * wall_t
    crater_relief = bool(p.get("crater_relief", False))
    if boss_wall > max_wall + 1e-6 and not crater_relief:
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            f"BOSS 单侧壁厚 {boss_wall:.2f}mm 超过防缩水红线 0.7T={max_wall:.2f}mm (T={wall_t}mm)。",
            stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="toy_macros",
            fix_hint=f"收紧 outer_dia_mm <= {inner_dia + 2 * max_wall:.2f}mm，或开启 crater_relief=true 火山口减胶。",
        )
    if boss_wall > 0.6 * wall_t + 1e-6:
        warnings.append(f"{lbl}: BOSS 壁厚 {boss_wall:.2f}mm 处于 0.6T~0.7T 区间，已启用/建议配合火山口减胶防缩水。")

    recess = _f(p, "recess_below_parting_mm", 0.2)
    eff_h = round(height_mm - recess, 3)
    if eff_h <= 0.8:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Effective boss height ({eff_h}mm) must be > 0.8mm.", stage="macro_lowering", op_index=op.index, op_label=lbl)

    draft_deg = _f(p, "draft_deg", 0.5)
    inner_draft_deg = _f(p, "inner_draft_deg", 0.5)
    if draft_deg < 0.0 or draft_deg > 5.0:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Boss draft_deg={draft_deg}° out of [0, 5] range.", stage="macro_lowering", op_index=op.index, op_label=lbl)

    plane, direction, _pull, u, v, off = _resolve_frame(p)
    opp_dir = "negative" if direction == "positive" else "positive"
    sign = _offset_step_sign(plane, direction)
    z_top = round(off + sign * eff_h, 3)
    hole_depth = _f(p, "hole_depth_mm", round(max(1.0, eff_h - 0.5), 3))
    root_fillet = _f(p, "root_fillet_mm", 0.3)
    chamfer_mm = _f(p, "chamfer_mm", 0.3)
    gusset_count = int(p.get("gussets", 0))
    add_details = bool(p.get("add_details", True))

    out: list[CompiledOp] = [
        CompiledOp(
            index=op.index, op="extrude", label=f"{lbl}_cyl",
            params=_extrude_params(
                plane=plane, offset_mm=off, direction=direction, depth_mm=eff_h,
                profile={"type": "circle", "center": [u, v], "diameter_mm": round(outer_dia, 3)},
                draft_deg=draft_deg, src_params=p, allow_depth_override=True,
            ),
        )
    ]

    if crater_relief:
        crater_depth = round(min(0.45 * wall_t, 0.55), 3)
        crater_in = round(outer_dia + 0.15, 3)
        crater_out = round(crater_in + max(0.8, 1.0 * wall_t), 3)
        out.append(
            CompiledOp(
                index=op.index, op="extrude_cut", label=f"{lbl}_crater",
                params=_extrude_params(
                    plane=plane, offset_mm=off, direction=opp_dir, depth_mm=crater_depth,
                    profile={"type": "ring", "center": [u, v], "outer_diameter_mm": crater_out, "inner_diameter_mm": crater_in},
                    draft_deg=1.0,
                ),
            )
        )

    # Fillet clean cylindrical root BEFORE adding gussets so Creo keeps 2 intact 180-deg arcs.
    if add_details and root_fillet > 0:
        boss_root_reach = round(min(eff_h * 0.35, max(0.6, wall_t)), 3)
        out.append(
            CompiledOp(
                index=op.index, op="round", label=f"{lbl}_root_r",
                params={
                    "radius_mm": root_fillet,
                    "edges": _circle_edge_selector(
                        f"{lbl}_cyl", plane, u, v, off, outer_dia * 0.5,
                        tol_mm=0.2, root_sign=sign, root_reach=boss_root_reach,
                    ),
                },
            )
        )

    if gusset_count > 0:
        gusset_count = max(3, min(4, gusset_count))
        gusset_t = round(max(0.5, 0.5 * wall_t), 3)
        gusset_h = round(eff_h * 0.65, 3)
        gusset_len = round(outer_dia * 0.5 + wall_t * 1.2, 3)
        g_draft = max(0.5, draft_deg)
        r_in = outer_dia * 0.35
        if gusset_count == 4 and plane == "XY":
            # True sloped triangular/trapezoidal gussets on orthogonal XZ & YZ vertical planes
            g_specs = [
                ("XZ", v, u + r_in, u + gusset_len),
                ("YZ", u, v + r_in, v + gusset_len),
                ("XZ", v, u - r_in, u - gusset_len),
                ("YZ", u, v - r_in, v - gusset_len),
            ]
            for k, (gp, goff, s_in, s_out) in enumerate(g_specs):
                tip_h = round(min(gusset_h * 0.25, 0.8), 3)
                tri_pts = [
                    [round(s_in, 4), round(off, 4)],
                    [round(s_out, 4), round(off, 4)],
                    [round(s_out, 4), round(off + sign * tip_h, 4)],
                    [round(s_in, 4), round(off + sign * gusset_h, 4)],
                ]
                out.append(
                    CompiledOp(
                        index=op.index, op="extrude", label=f"{lbl}_gusset_{k + 1}",
                        params=_extrude_params(
                            plane=gp, offset_mm=goff, direction="symmetric", depth_mm=gusset_t,
                            profile={"type": "polygon", "points": tri_pts}, draft_deg=g_draft,
                        ),
                    )
                )
        else:
            for k in range(gusset_count):
                ang = (2.0 * math.pi * k) / gusset_count
                x1, y1 = u + r_in * math.cos(ang), v + r_in * math.sin(ang)
                x2, y2 = u + gusset_len * math.cos(ang), v + gusset_len * math.sin(ang)
                out.append(
                    CompiledOp(
                        index=op.index, op="extrude", label=f"{lbl}_gusset_{k + 1}",
                        params=_extrude_params(
                            plane=plane, offset_mm=off, direction=direction, depth_mm=gusset_h,
                            profile={"type": "polygon", "points": _rect_poly_from_segment(x1, y1, x2, y2, gusset_t)},
                            draft_deg=g_draft,
                        ),
                    )
                )

    if inner_dia > 0:
        out.append(
            CompiledOp(
                index=op.index, op="extrude_cut", label=f"{lbl}_hole",
                params=_extrude_params(
                    plane=plane, offset_mm=z_top, direction=opp_dir, depth_mm=hole_depth,
                    profile={"type": "circle", "center": [u, v], "diameter_mm": round(inner_dia, 3)},
                    draft_deg=inner_draft_deg,
                ),
            )
        )

    if add_details and chamfer_mm > 0 and inner_dia > 0:
        out.append(
            CompiledOp(
                index=op.index, op="chamfer", label=f"{lbl}_lead_c",
                params={"distance_mm": chamfer_mm, "edges": _circle_edge_selector(f"{lbl}_hole", plane, u, v, z_top, inner_dia * 0.5, tol_mm=0.2)},
            )
        )
    return out


def _lower_lip_groove(op: CompiledOp, warnings: list[str]) -> list[CompiledOp]:
    """Lower macro:lip_groove for rectangles or custom closed contours, with full-perimeter beauty groove."""
    p = op.params
    lbl = op.label or f"lip_{op.index + 1}"
    tol = PLASTIC_TOLERANCE_TABLE[FitCategory.SHELL_LIP_GROOVE]
    clearance = _f(p, "clearance_mm", tol.default_radial_mm)
    axial_gap = _f(p, "axial_gap_mm", tol.default_axial_mm)
    beauty = _f(p, "beauty_groove_mm", 0.25)

    r_lo, r_hi = tol.radial_clearance_mm
    if not (r_lo - 1e-6 <= clearance <= r_hi + 1e-6):
        warnings.append(f"{lbl}: 止口径向间隙 {clearance:.2f}mm 超出推荐区间 [{r_lo}, {r_hi}]mm。")
    a_lo, a_hi = tol.axial_clearance_mm
    if not (a_lo - 1e-6 <= axial_gap <= a_hi + 1e-6):
        warnings.append(f"{lbl}: 止口轴向避空 {axial_gap:.2f}mm 超出推荐区间 [{a_lo}, {a_hi}]mm。")

    side = str(p.get("side", "lip")).lower()
    if side not in ("lip", "groove", "both"):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"macro:lip_groove side must be lip|groove|both, got '{side}'.", stage="macro_lowering", op_index=op.index, op_label=lbl)

    wall_t = _f(p, "wall_t_mm", 1.4)
    lip_h = _f(p, "lip_height_mm", 1.2)
    step_t = round(wall_t * 0.5, 3)
    draft_deg = _f(p, "draft_deg", 0.5)
    plane, direction, _pull, u, v, z_part = _resolve_frame(p)
    opp_dir = "negative" if direction == "positive" else "positive"

    raw_contour = p.get("contour_points")
    if isinstance(raw_contour, list) and len(raw_contour) >= 3:
        outer_poly = [[float(pt[0]), float(pt[1])] for pt in raw_contour]
    else:
        outer_w = _f(p, "outer_w_mm", 26.8)
        outer_h = _f(p, "outer_h_mm", 31.1)
        if outer_w - 2.0 * wall_t <= 1.0 or outer_h - 2.0 * wall_t <= 1.0:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Shell dimensions too small for lip_groove.", stage="macro_lowering", op_index=op.index, op_label=lbl)
        hw, hh = outer_w * 0.5, outer_h * 0.5
        outer_poly = [
            [round(u - hw, 4), round(v - hh, 4)],
            [round(u + hw, 4), round(v - hh, 4)],
            [round(u + hw, 4), round(v + hh, 4)],
            [round(u - hw, 4), round(v + hh, 4)],
        ]

    out: list[CompiledOp] = []
    if side in ("lip", "both"):
        lip_poly = _offset_closed_polygon(outer_poly, step_t + clearance)
        inner_poly = _offset_closed_polygon(outer_poly, wall_t)
        out.append(
            CompiledOp(
                index=op.index, op="extrude", label=f"{lbl}_lip_outer",
                params=_extrude_params(
                    plane=plane, offset_mm=z_part, direction=direction, depth_mm=lip_h,
                    profile={"type": "polygon", "points": lip_poly}, draft_deg=draft_deg,
                ),
            )
        )
        out.append(
            CompiledOp(
                index=op.index, op="extrude_cut", label=f"{lbl}_lip_cavity",
                params=_extrude_params(
                    plane=plane, offset_mm=z_part, direction=direction, depth_mm=round(lip_h + 0.1, 3),
                    profile={"type": "polygon", "points": inner_poly},
                ),
            )
        )
    if side in ("groove", "both"):
        groove_poly = _offset_closed_polygon(outer_poly, step_t)
        groove_depth = round(lip_h + axial_gap, 3)
        out.append(
            CompiledOp(
                index=op.index, op="extrude_cut", label=f"{lbl}_groove_step",
                params=_extrude_params(
                    plane=plane, offset_mm=z_part, direction=opp_dir, depth_mm=groove_depth,
                    profile={"type": "polygon", "points": groove_poly}, draft_deg=draft_deg,
                ),
            )
        )
    if beauty > 0 and bool(p.get("add_beauty_groove", True)):
        bg = round(max(0.15, min(0.4, beauty)), 3)
        bg_outer = _offset_closed_polygon(outer_poly, -0.2)
        bg_inner = _offset_closed_polygon(outer_poly, bg)
        # Full-perimeter closed ring notch cut around ALL edges of the shell parting rim
        out.append(
            CompiledOp(
                index=op.index, op="extrude_cut", label=f"{lbl}_beauty_notch",
                params=_extrude_params(
                    plane=plane, offset_mm=z_part, direction=opp_dir, depth_mm=bg,
                    profile={
                        "type": "entities",
                        "entities": [
                            {"type": "polyline", "name": f"{lbl}_bg_outer", "points": bg_outer, "closed": True},
                            {"type": "polyline", "name": f"{lbl}_bg_inner", "points": bg_inner, "closed": True},
                        ],
                    },
                ),
            )
        )
    return out


def _lower_rib_network(op: CompiledOp, warnings: list[str]) -> list[CompiledOp]:
    """Lower macro:rib_network enforcing 0.5-0.6T base, >=0.4mm tip, H<=3T, real inward draft & R0.3 root fillet."""
    p = op.params
    lbl = op.label or f"ribs_{op.index + 1}"
    wall_t = _f(p, "wall_t_mm", 1.4)
    rib_t = _f(p, "rib_t_mm", round(wall_t * 0.55, 3))
    height_mm = _f(p, "height_mm", round(wall_t * 2.2, 3))
    draft_deg = _f(p, "draft_deg", 0.8)
    root_fillet = _f(p, "root_fillet_mm", 0.3)
    add_details = bool(p.get("add_details", True))

    if rib_t > wall_t * 0.7 + 1e-6:
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            f"加强筋根厚 {rib_t:.2f}mm 超过防缩水上限 0.7T={wall_t * 0.7:.2f}mm。",
            stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="toy_macros",
            fix_hint=f"建议筋厚控制在 0.5T~0.6T ({wall_t * RIB_THICKNESS_RATIO_MIN:.2f}~{wall_t * RIB_THICKNESS_RATIO_MAX:.2f}mm)。",
        )
    if height_mm > wall_t * MAX_RIB_HEIGHT_RATIO + 1e-6:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"加强筋高度 {height_mm:.2f}mm 超过 3T={wall_t * MAX_RIB_HEIGHT_RATIO:.2f}mm 充模/薄钢料红线。", stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="toy_macros")
    if draft_deg < 0.5 - 1e-6:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"加强筋拔模角 {draft_deg:.2f}° 低于最小要求 0.5°。", stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="toy_macros")
    tip_t = rib_t - 2.0 * height_mm * math.tan(math.radians(draft_deg))
    if tip_t < RIB_TOP_MIN_MM - 1e-6:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"加强筋顶厚 {tip_t:.2f}mm < {RIB_TOP_MIN_MM}mm（走胶不满风险）；请减小筋高或调整拔模角/筋厚。", stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="toy_macros")
    if rib_t > wall_t * RIB_THICKNESS_RATIO_MAX + 1e-6:
        warnings.append(f"{lbl}: 筋厚 {rib_t:.2f}mm 略高于 0.6T ({wall_t * RIB_THICKNESS_RATIO_MAX:.2f}mm)，注意外观面缩水。")

    plane, direction, _pull, u, v, off = _resolve_frame(p)
    segments = p.get("ribs") or p.get("lines")
    seg_list: list[tuple[float, float, float, float]] = []
    if isinstance(segments, list) and segments:
        for seg in segments:
            if not isinstance(seg, dict) or "start" not in seg or "end" not in seg:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Each entry in 'ribs' requires 'start' and 'end' [x,y].", stage="macro_lowering", op_index=op.index, op_label=lbl)
            s, e = seg["start"], seg["end"]
            seg_list.append((float(s[0]), float(s[1]), float(e[0]), float(e[1])))
    else:
        count = max(1, int(p.get("count", 2)))
        span = _f(p, "span_mm", 12.0)
        spacing = _f(p, "spacing_mm", 5.0)
        rib_axis = str(p.get("axis", "x")).lower()
        start_off = -0.5 * (count - 1) * spacing
        for k in range(count):
            delta = start_off + k * spacing
            if rib_axis == "y":
                seg_list.append((u + delta, v - span * 0.5, u + delta, v + span * 0.5))
            else:
                seg_list.append((u - span * 0.5, v + delta, u + span * 0.5, v + delta))

    sign = _offset_step_sign(plane, direction)
    curved_base = bool(p.get("on_curved_surface", False)) or str(p.get("depth_type", "blind")).lower() in ("to_surface", "to_next")
    root_reach = round(min(height_mm * 0.6, max(1.2, wall_t * 1.1)), 3)
    off_lo, off_hi = _offset_interval(off, sign, 0.35, root_reach)

    out: list[CompiledOp] = []
    for idx, (x1, y1, x2, y2) in enumerate(seg_list):
        pts = _rect_poly_from_segment(x1, y1, x2, y2, rib_t)
        r_lbl = f"{lbl}_r{idx + 1}"
        out.append(
            CompiledOp(
                index=op.index, op="extrude", label=r_lbl,
                params=_extrude_params(
                    plane=plane, offset_mm=off, direction=direction, depth_mm=height_mm,
                    profile={"type": "polygon", "points": pts}, draft_deg=draft_deg,
                    src_params=p, allow_depth_override=True,
                ),
            )
        )
        if add_details and root_fillet > 0:
            xs, ys = [pt[0] for pt in pts], [pt[1] for pt in pts]
            pad = max(0.35, rib_t * 0.5)
            where_root: dict[str, Any] = {
                "feature": f"@{r_lbl}",
                "tol_mm": 0.2,
                "bbox": _plane_rect_bbox_span(plane, min(xs), max(xs), min(ys), max(ys), off_lo, off_hi, pad),
            }
            if not curved_base:
                # 42-deg tolerance captures flat AND sloped shelled cavities (up to 42 deg armor slope)
                # while strictly rejecting ~89-deg vertical rib side edges.
                where_root["adjacent_normals"] = [_plane_normal_vec(plane, direction)]
                where_root["tol_deg"] = 42.0
            out.append(
                CompiledOp(
                    index=op.index, op="round", label=f"{r_lbl}_root_r",
                    params={
                        "radius_mm": root_fillet,
                        "edges": {"select": "edge", "where": where_root, "cardinality": "many"},
                    },
                )
            )
    return out


def _lower_pin_or_mating_half(
    op: CompiledOp, warnings: list[str], skeleton: SkeletonDocument | None
) -> list[CompiledOp]:
    """Lower macro:pin_hole_pair or macro:mating_half honoring 3D axis, draft, C0.3 lead-in chamfer & crush ribs."""
    p = op.params
    lbl = op.label or f"pin_{op.index + 1}"
    pair_id = p.get("pair_id")

    if op.op == "macro:mating_half":
        if not isinstance(pair_id, str) or not pair_id:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "macro:mating_half requires 'pair_id' registered in skeleton.yaml.", stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="toy_macros")
        side = str(p.get("side", "")).lower()
        if side not in ("male", "female"):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "macro:mating_half requires side='male' or 'female'.", stage="macro_lowering", op_index=op.index, op_label=lbl)
    else:
        side = str(p.get("side", "male")).lower()
        if side not in ("male", "female", "both"):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Invalid side '{side}'; expected male|female|both.", stage="macro_lowering", op_index=op.index, op_label=lbl)

    pair_spec = skeleton.mating_pairs.get(pair_id) if (skeleton is not None and isinstance(pair_id, str)) else None
    if op.op == "macro:mating_half" and pair_spec is None and "nominal_dia_mm" not in p:
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR, f"pair_id '{pair_id}' not found in .creo_v2/skeleton.yaml mating_pairs.",
            stage="macro_lowering", op_index=op.index, op_label=lbl,
            fix_hint="Register the pair in skeleton.yaml via caliper_blueprint or pass explicit nominal_dia_mm + point.",
        )

    fit_raw = str(p.get("fit") or (pair_spec.fit_category.value if pair_spec else FitCategory.LOCATING_PIN.value))
    try:
        fit_cat = FitCategory(fit_raw)
    except ValueError as exc:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Unknown fit category '{fit_raw}'.", stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="tolerance_table") from exc

    tol = PLASTIC_TOLERANCE_TABLE[fit_cat]
    nom_dia = _f(p, "nominal_dia_mm", pair_spec.nominal_diameter_mm if pair_spec else 2.0)
    radial_clr = _f(p, "radial_clearance_mm", pair_spec.radial_clearance_mm if (pair_spec and pair_spec.radial_clearance_mm is not None) else tol.default_radial_mm)
    axial_gap = _f(p, "axial_gap_mm", pair_spec.axial_clearance_mm if (pair_spec and pair_spec.axial_clearance_mm is not None) else tol.default_axial_mm)
    pin_h = _f(p, "pin_height_mm", 4.0)
    boss_wall = _f(p, "boss_wall_mm", 0.9)
    draft_deg = _f(p, "draft_deg", 0.5)
    chamfer_mm = _f(p, "chamfer_mm", tol.chamfer_mm[0])
    add_details = bool(p.get("add_details", True))

    xyz = pair_spec.center_xyz_mm if (pair_spec is not None and "point" not in p and "center" not in p) else _xyz(p)
    default_axis = pair_spec.axis if pair_spec is not None else None
    plane, direction, _pull, u, v, off = _resolve_frame(p, default_axis=default_axis, xyz=xyz)

    crush_ribs = int(p.get("crush_ribs", 3 if fit_cat == FitCategory.PRESS_FIT_PIN else 0))
    if fit_cat == FitCategory.PRESS_FIT_PIN:
        if crush_ribs < 3:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "紧配插销 (press_fit_pin) 必须使用 3~4 条 0.10~0.15mm 压筋 (crush_ribs=3..4)，严禁全周死过盈撑裂薄壁。", stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="tolerance_table")
        crush_ribs = min(4, crush_ribs)

    opp_dir = "negative" if direction == "positive" else "positive"
    sign = _offset_step_sign(plane, direction)
    out: list[CompiledOp] = []

    if side in ("male", "both"):
        if crush_ribs > 0:
            rib_r = max(0.3, nom_dia * 0.5 - radial_clr)
            base_r = max(0.25, rib_r - 0.12)
            profile: dict[str, Any] = {"type": "polygon", "points": _crush_rib_pin_polygon(u, v, base_r, rib_r, crush_ribs)}
            tip_r = base_r
        else:
            profile = {"type": "circle", "center": [u, v], "diameter_mm": round(nom_dia, 3)}
            # Account for inward draft taper along pin_h at the tip end.
            tip_r = max(0.2, nom_dia * 0.5 - pin_h * math.tan(math.radians(abs(draft_deg))))
        out.append(
            CompiledOp(
                index=op.index, op="extrude", label=f"{lbl}_pin",
                params=_extrude_params(
                    plane=plane, offset_mm=off, direction=direction, depth_mm=pin_h,
                    profile=profile, draft_deg=draft_deg, src_params=p, allow_depth_override=True,
                ),
            )
        )
        if add_details and chamfer_mm > 0 and crush_ribs == 0:
            pin_top = round(off + sign * pin_h, 3)
            out.append(
                CompiledOp(
                    index=op.index, op="chamfer", label=f"{lbl}_pin_c",
                    params={"distance_mm": chamfer_mm, "edges": _circle_edge_selector(f"{lbl}_pin", plane, u, v, pin_top, tip_r, tol_mm=0.2)},
                )
            )

    if side in ("female", "both"):
        hole_dia = round(nom_dia + (0.02 if crush_ribs > 0 else 2.0 * radial_clr), 3)
        outer_dia = round(hole_dia + 2.0 * boss_wall, 3)
        hole_depth = round(pin_h + axial_gap, 3)
        boss_h = round(hole_depth + 0.8, 3)
        z_top = round(off + sign * boss_h, 3)
        out.append(
            CompiledOp(
                index=op.index, op="extrude", label=f"{lbl}_socket_cyl",
                params=_extrude_params(
                    plane=plane, offset_mm=off, direction=direction, depth_mm=boss_h,
                    profile={"type": "circle", "center": [u, v], "diameter_mm": outer_dia},
                    draft_deg=draft_deg, src_params=p, allow_depth_override=True,
                ),
            )
        )
        out.append(
            CompiledOp(
                index=op.index, op="extrude_cut", label=f"{lbl}_socket_hole",
                params=_extrude_params(
                    plane=plane, offset_mm=z_top, direction=opp_dir, depth_mm=hole_depth,
                    profile={"type": "circle", "center": [u, v], "diameter_mm": hole_dia},
                    draft_deg=draft_deg,
                ),
            )
        )
        if add_details and chamfer_mm > 0:
            out.append(
                CompiledOp(
                    index=op.index, op="chamfer", label=f"{lbl}_socket_c",
                    params={"distance_mm": chamfer_mm, "edges": _circle_edge_selector(f"{lbl}_socket_hole", plane, u, v, z_top, hole_dia * 0.5, tol_mm=0.2)},
                )
            )
    return out


def _lower_snap_fit(op: CompiledOp, warnings: list[str]) -> list[CompiledOp]:
    """Lower macro:snap_fit with true tapered cantilever profile, sloped lead-angle hook & >=3-5deg shutoff draft."""
    p = op.params
    lbl = op.label or f"snap_{op.index + 1}"
    strategy = str(p.get("molding_strategy", ""))
    if strategy not in ("pass_through_hole", "lifter"):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "macro:snap_fit requires molding_strategy='pass_through_hole' or 'lifter'.", stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="toy_macros")

    wall_t = _f(p, "wall_t_mm", 1.4)
    beam_t = _f(p, "beam_t_mm", round(wall_t * 0.7, 3))
    beam_len = _f(p, "beam_len_mm", 8.0)
    beam_w = _f(p, "beam_w_mm", 3.5)
    engagement = _f(p, "engagement_mm", 0.6)
    lead_deg = _f(p, "lead_angle_deg", 30.0)
    tapered = bool(p.get("tapered", False))

    if not (0.35 <= engagement <= 1.2):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"卡扣扣合深度 engagement_mm={engagement:.2f}mm 超出塑料玩具合理范围 [0.4, 0.8]mm (上限 1.2mm)。", stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="toy_macros")
    if not (0.4 <= engagement <= 0.8):
        warnings.append(f"{lbl}: 扣合深度 {engagement:.2f}mm 略偏离推荐区间 0.4~0.8mm。")
    if not (15.0 <= lead_deg <= 45.0):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"卡扣导入角 lead_angle_deg={lead_deg:.1f}° 越界 (推荐 25°~35°)。", stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="toy_macros")
    if not (25.0 <= lead_deg <= 35.0):
        warnings.append(f"{lbl}: 导入角 {lead_deg:.1f}° 偏离推荐 25°~35°。")
    if beam_len <= 1.5 or beam_t <= 0.4:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Cantilever beam_len_mm (>1.5) and beam_t_mm (>0.4) invalid.", stage="macro_lowering", op_index=op.index, op_label=lbl)

    coeff = 1.09 if tapered else 1.5
    strain = (coeff * beam_t * engagement) / (beam_len * beam_len)
    if strain > SNAP_FIT_MAX_STRAIN_ABS + 1e-6:
        min_len = math.sqrt((coeff * beam_t * engagement) / SNAP_FIT_MAX_STRAIN_ABS)
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            f"悬臂卡扣 ABS 装配弯曲应变 {strain * 100:.2f}% 超过红线 3.5% (发白断裂风险)。",
            stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="toy_macros",
            fix_hint=f"请将悬臂长 beam_len_mm 增加至 >= {min_len:.2f}mm，或减薄 beam_t_mm / 减小 engagement_mm。",
        )

    plane, direction, pull_dir, u, v, off = _resolve_frame(p)
    opp_dir = "negative" if direction == "positive" else "positive"
    sign = _offset_step_sign(plane, direction)
    out: list[CompiledOp] = []

    if strategy == "pass_through_hole":
        shutoff_deg = _f(p, "shutoff_draft_deg", 5.0)
        if shutoff_deg < SHUTOFF_MIN_DRAFT_DEG - 1e-6:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"穿孔免斜顶插穿面斜度 {shutoff_deg:.1f}° 低于生死红线 {SHUTOFF_MIN_DRAFT_DEG:.1f}° (建议 5.0° 防拉毛起批锋)。",
                stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="toy_macros",
            )
        hole_w = round(beam_w + 0.6, 3)
        hole_h = round(engagement + 0.8, 3)
        hole_cx = round(u + beam_t * 0.5 + hole_h * 0.5, 3)
        hole_depth = _f(p, "wall_cut_depth_mm", round(wall_t + 0.8, 3))
        hole_lbl = f"shutoff_{lbl}_hole"
        out.append(
            CompiledOp(
                index=op.index, op="extrude_cut", label=hole_lbl,
                params=_extrude_params(
                    plane=plane, offset_mm=round(off + sign * 0.2, 3), direction=opp_dir, depth_mm=hole_depth,
                    profile={"type": "rect", "w": hole_h, "h": hole_w, "center": [hole_cx, v]},
                ),
            )
        )
        # Default True: pass_through_hole MUST enforce >=3-5 deg shutoff draft along resolved pull_dir
        if bool(p.get("add_shutoff_draft", True)):
            out.append(
                CompiledOp(
                    index=op.index, op="draft", label=f"shutoff_{lbl}_draft",
                    params={
                        "angle_deg": round(shutoff_deg, 3),
                        "pull_dir": pull_dir,
                        "selector": {"select": "face", "where": {"feature": f"@{hole_lbl}", "role": "side"}, "cardinality": "many"},
                    },
                )
            )
    else:
        warnings.append(f"{lbl}: molding_strategy='lifter' 将增加模具斜顶机构成本。")

    # Side-elevation true cantilever beam (tapered trapezoid if tapered=True) & true lead-angle sloped hook
    side_plane = "XZ" if plane == "XY" else ("XY" if plane == "XZ" else "YZ")
    side_off = v if plane == "XY" else (v if plane == "XZ" else u)
    x_back = round(u - beam_t * 0.5, 4)
    x_front_base = round(u + beam_t * 0.5, 4)
    tip_t = round(max(0.5, beam_t * 0.55), 4) if tapered else beam_t
    x_front_tip = round(x_back + tip_t, 4)
    z_tip = round(off + sign * beam_len, 4)

    beam_poly = [[x_back, round(off, 4)], [x_front_base, round(off, 4)], [x_front_tip, z_tip], [x_back, z_tip]]
    if sign < 0:
        beam_poly.reverse()
    out.append(
        CompiledOp(
            index=op.index, op="extrude", label=f"{lbl}_beam",
            params=_extrude_params(
                plane=side_plane, offset_mm=side_off, direction="symmetric", depth_mm=beam_w,
                profile={"type": "polygon", "points": beam_poly}, draft_deg=0.5,
            ),
        )
    )

    lead_h = round(max(0.5, engagement / math.tan(math.radians(lead_deg))), 4)
    under_h = round(min(0.45, max(0.25, beam_len * 0.06)), 4)
    hook_total = min(beam_len * 0.6, lead_h + under_h)
    lead_h = round(max(0.4, hook_total - under_h), 4)
    z_hook_peak = round(z_tip - sign * lead_h, 4)
    z_hook_base = round(z_hook_peak - sign * under_h, 4)
    # Overlap 0.25mm into beam front face for guaranteed watertight boolean fusion
    x_overlap = round(max(x_back + 0.15, x_front_tip - 0.25), 4)
    x_hook_tip = round(x_front_tip + engagement, 4)
    hook_poly = [
        [x_overlap, z_hook_base],
        [x_hook_tip, z_hook_peak],
        [x_front_tip, z_tip],
        [x_overlap, z_tip],
    ]
    if sign < 0:
        hook_poly.reverse()
    out.append(
        CompiledOp(
            index=op.index, op="extrude", label=f"{lbl}_hook",
            params=_extrude_params(
                plane=side_plane, offset_mm=side_off, direction="symmetric", depth_mm=beam_w,
                profile={"type": "polygon", "points": hook_poly}, draft_deg=0.5,
            ),
        )
    )
    return out


def _c_clip_polygon(cx: float, cy: float, r_in: float, r_out: float, open_half_deg: float = 38.0, steps: int = 16) -> list[list[float]]:
    a0 = math.radians(open_half_deg)
    a1 = 2.0 * math.pi - a0
    outer = [[round(cx + r_out * math.cos(a0 + (a1 - a0) * i / steps), 4), round(cy + r_out * math.sin(a0 + (a1 - a0) * i / steps), 4)] for i in range(steps + 1)]
    inner = [[round(cx + r_in * math.cos(a1 - (a1 - a0) * i / steps), 4), round(cy + r_in * math.sin(a1 - (a1 - a0) * i / steps), 4)] for i in range(steps + 1)]
    return outer + inner


def _hard_stop_sector_polygon(
    cx: float, cy: float, r_in: float, r_out: float, min_deg: float, max_deg: float, steps: int = 10,
) -> list[list[float]]:
    """Build an angular hard-stop lug polygon positioned at the forbidden sweep zone via exact trig."""
    span = (max_deg - min_deg) % 360.0
    if span <= 1.0 or span >= 355.0:
        # Place a compact 24-deg stop lug right after max_deg
        a0_deg, a1_deg = max_deg, max_deg + 24.0
    else:
        # Span a compact stop sector inside the forbidden zone starting at max_deg (capped at 40 deg)
        forbidden = 360.0 - span
        arc_span = min(40.0, max(12.0, forbidden * 0.5))
        a0_deg = max_deg
        a1_deg = max_deg + arc_span
    a0, a1 = math.radians(a0_deg), math.radians(a1_deg)
    outer = [[round(cx + r_out * math.cos(a0 + (a1 - a0) * i / steps), 4), round(cy + r_out * math.sin(a0 + (a1 - a0) * i / steps), 4)] for i in range(steps + 1)]
    inner = [[round(cx + r_in * math.cos(a1 - (a1 - a0) * i / steps), 4), round(cy + r_in * math.sin(a1 - (a1 - a0) * i / steps), 4)] for i in range(steps + 1)]
    return outer + inner


def _parse_hard_stop_range(raw: Any) -> tuple[float, float]:
    if isinstance(raw, (list, tuple)) and len(raw) == 2:
        return (float(raw[0]), float(raw[1]))
    if isinstance(raw, (int, float)) and not isinstance(raw, bool):
        return (0.0, float(raw))
    return (0.0, 180.0)


def _lower_hinge_joint(op: CompiledOp, warnings: list[str]) -> list[CompiledOp]:
    """Lower macro:hinge_joint (pin_knuckle|pin_hinge|c_clip|ball_socket via revolve) with trig hard stop."""
    p = op.params
    lbl = op.label or f"hinge_{op.index + 1}"
    tol = PLASTIC_TOLERANCE_TABLE[FitCategory.MOVING_JOINT]
    joint_type = str(p.get("joint_type", "pin_knuckle")).lower()
    if joint_type == "pin_hinge":
        joint_type = "pin_knuckle"
    if joint_type not in ("pin_knuckle", "c_clip", "ball_socket"):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Unsupported hinge joint_type '{joint_type}'. Allowed: pin_knuckle, pin_hinge, c_clip, ball_socket.", stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="toy_macros")

    radial_gap = _f(p, "radial_gap_mm", tol.default_radial_mm)
    axial_gap = _f(p, "axial_gap_mm", tol.default_axial_mm)
    if radial_gap < MOVING_JOINT_MIN_CLEARANCE_MM - 1e-6:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"活动关节径向间隙 {radial_gap:.3f}mm < {MOVING_JOINT_MIN_CLEARANCE_MM}mm (防卡死红线)。", stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="tolerance_table")
    if axial_gap < tol.axial_clearance_mm[0] - 1e-6:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"活动关节轴向单边间隙 {axial_gap:.3f}mm < {tol.axial_clearance_mm[0]}mm。", stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="tolerance_table")
    if radial_gap > tol.radial_clearance_mm[1] + 1e-6:
        warnings.append(f"{lbl}: 活动间隙 {radial_gap:.2f}mm 超过推荐上限 {tol.radial_clearance_mm[1]}mm，关节可能偏松晃动。")

    shaft_dia = _f(p, "shaft_dia_mm", 2.5)
    knuckle_wall = _f(p, "knuckle_wall_mm", 1.2)
    knuckle_len = _f(p, "knuckle_len_mm", 5.0)
    side = str(p.get("side", "both")).lower()
    if side not in ("male", "female", "both"):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Invalid hinge side '{side}'.", stage="macro_lowering", op_index=op.index, op_label=lbl)

    plane, direction, _pull, u, v, off = _resolve_frame(p)
    opp_dir = "negative" if direction == "positive" else "positive"
    sign = _offset_step_sign(plane, direction)
    add_details = bool(p.get("add_details", True))
    out: list[CompiledOp] = []

    if joint_type == "c_clip":
        r_in = round(shaft_dia * 0.5 + radial_gap, 3)
        r_out = round(r_in + knuckle_wall, 3)
        pts = _c_clip_polygon(u, v, r_in, r_out)
        out.append(
            CompiledOp(
                index=op.index, op="extrude", label=f"{lbl}_c_clip",
                params=_extrude_params(
                    plane=plane, offset_mm=off, direction=direction, depth_mm=knuckle_len,
                    profile={"type": "polygon", "points": pts}, draft_deg=0.5,
                ),
            )
        )
        if add_details:
            c_off_lo, c_off_hi = _offset_interval(off, sign, 0.35, round(min(knuckle_len * 0.45, 1.2), 3))
            out.append(
                CompiledOp(
                    index=op.index, op="round", label=f"{lbl}_c_clip_root_r",
                    params={
                        "radius_mm": 0.3,
                        "edges": {
                            "select": "edge",
                            "where": {
                                "feature": f"@{lbl}_c_clip",
                                "adjacent_normals": [_plane_normal_vec(plane, direction)],
                                "tol_deg": 42.0,
                                "tol_mm": 0.2,
                                "bbox": _plane_world_bbox_span(plane, u, v, c_off_lo, c_off_hi, r_out, 0.4),
                            },
                            "cardinality": "many",
                        },
                    },
                )
            )
    elif joint_type == "ball_socket":
        ball_dia = _f(p, "ball_dia_mm", max(shaft_dia * 1.8, 4.5))
        ball_r = round(ball_dia * 0.5, 6)
        neck_dia = round(max(1.6, ball_dia * 0.58), 3)
        neck_len = _f(p, "neck_len_mm", round(ball_r + 1.5, 3))
        u_sk = round(u, 6)
        z_ctr = round(off + sign * neck_len, 6)
        rev_plane = "XZ" if plane == "XY" else "XY"
        rev_off = round(v, 6)

        if side in ("male", "both"):
            out.append(
                CompiledOp(
                    index=op.index, op="extrude", label=f"{lbl}_ball_neck",
                    params=_extrude_params(
                        plane=plane, offset_mm=off, direction=direction, depth_mm=neck_len,
                        profile={"type": "circle", "center": [u, v], "diameter_mm": neck_dia}, draft_deg=0.5,
                    ),
                )
            )
            ball_sk = f"{lbl}_ball_sk"
            out.append(
                CompiledOp(
                    index=op.index, op="sketch", label=ball_sk,
                    params={
                        "plane": rev_plane, "offset": rev_off, "dimensioning": "coordinates",
                        "geometry_tolerance_mm": 0.001,
                        "entities": [
                            {"type": "centerline", "name": f"{lbl}_ball_axis", "start": [u_sk, round(z_ctr - ball_r - 1.0, 6)], "end": [u_sk, round(z_ctr + ball_r + 1.0, 6)]},
                            {"type": "arc", "name": f"{lbl}_ball_arc", "center": [u_sk, z_ctr], "radius": ball_r, "start_angle": -90.0, "end_angle": 90.0, "dir": 1},
                            {"type": "line", "name": f"{lbl}_ball_close", "start": [u_sk, round(z_ctr + ball_r, 6)], "end": [u_sk, round(z_ctr - ball_r, 6)]},
                        ],
                    },
                )
            )
            out.append(
                CompiledOp(
                    index=op.index, op="revolve", label=f"{lbl}_ball",
                    params={"sketch": ball_sk, "mode": "add", "angle_deg": 360.0, "geometry_tolerance_mm": 0.001},
                )
            )

        if side in ("female", "both"):
            r_in = round(ball_r + radial_gap, 6)
            r_out = round(r_in + knuckle_wall, 6)
            a_top_deg = 48.0  # wraps past equator by 48 deg to capture ball while permitting snap-in
            a_top_rad = math.radians(a_top_deg)
            p_out_top = [round(u_sk + r_out * math.cos(a_top_rad), 6), round(z_ctr + r_out * math.sin(a_top_rad), 6)]
            p_in_top = [round(u_sk + r_in * math.cos(a_top_rad), 6), round(z_ctr + r_in * math.sin(a_top_rad), 6)]
            sock_sk = f"{lbl}_socket_sk"
            out.append(
                CompiledOp(
                    index=op.index, op="sketch", label=sock_sk,
                    params={
                        "plane": rev_plane, "offset": rev_off, "dimensioning": "coordinates",
                        "geometry_tolerance_mm": 0.001,
                        "entities": [
                            {"type": "centerline", "name": f"{lbl}_sock_axis", "start": [u_sk, round(z_ctr - r_out - 1.0, 6)], "end": [u_sk, round(z_ctr + r_out + 1.0, 6)]},
                            {"type": "arc", "name": f"{lbl}_sock_outer", "center": [u_sk, z_ctr], "radius": r_out, "start_angle": -90.0, "end_angle": a_top_deg, "dir": 1},
                            {"type": "line", "name": f"{lbl}_sock_rim", "start": p_out_top, "end": p_in_top},
                            {"type": "arc", "name": f"{lbl}_sock_inner", "center": [u_sk, z_ctr], "radius": r_in, "start_angle": a_top_deg, "end_angle": -90.0, "dir": -1},
                            {"type": "line", "name": f"{lbl}_sock_bot", "start": [u_sk, round(z_ctr - r_in, 6)], "end": [u_sk, round(z_ctr - r_out, 6)]},
                        ],
                    },
                )
            )
            out.append(
                CompiledOp(
                    index=op.index, op="revolve", label=f"{lbl}_socket",
                    params={"sketch": sock_sk, "mode": "add", "angle_deg": 360.0, "geometry_tolerance_mm": 0.001},
                )
            )
            # Relief flex slots at socket rim so ball snaps in without cracking wall
            slot_w = round(max(0.6, ball_dia * 0.16), 3)
            slot_len = round(2.0 * r_out + 0.4, 3)
            slot_depth = round(r_out * 0.9, 3)
            slot_top = round(z_ctr + sign * (r_out + 0.2), 3)
            for s_idx, (sw, sh) in enumerate(((slot_len, slot_w), (slot_w, slot_len)), start=1):
                out.append(
                    CompiledOp(
                        index=op.index, op="extrude_cut", label=f"{lbl}_socket_slot_{s_idx}",
                        params=_extrude_params(
                            plane=plane, offset_mm=slot_top, direction=opp_dir, depth_mm=slot_depth,
                            profile={"type": "rect", "w": sw, "h": sh, "center": [u, v]},
                        ),
                    )
                )
    else:
        if side in ("male", "both"):
            shaft_len = round(knuckle_len + 2.0 * axial_gap + 2.0, 3)
            out.append(
                CompiledOp(
                    index=op.index, op="extrude", label=f"{lbl}_shaft",
                    params=_extrude_params(
                        plane=plane, offset_mm=off, direction=direction, depth_mm=shaft_len,
                        profile={"type": "circle", "center": [u, v], "diameter_mm": round(shaft_dia, 3)},
                        draft_deg=0.5, src_params=p, allow_depth_override=True,
                    ),
                )
            )
        if side in ("female", "both"):
            bore_dia = round(shaft_dia + 2.0 * radial_gap, 3)
            outer_dia = round(bore_dia + 2.0 * knuckle_wall, 3)
            z_k = round(off + sign * (1.0 + axial_gap), 3)
            out.append(
                CompiledOp(
                    index=op.index, op="extrude", label=f"{lbl}_knuckle",
                    params=_extrude_params(
                        plane=plane, offset_mm=z_k, direction=direction, depth_mm=knuckle_len,
                        profile={"type": "circle", "center": [u, v], "diameter_mm": outer_dia},
                        draft_deg=0.5, src_params=p, allow_depth_override=True,
                    ),
                )
            )
            out.append(
                CompiledOp(
                    index=op.index, op="extrude_cut", label=f"{lbl}_bore",
                    params=_extrude_params(
                        plane=plane, offset_mm=round(z_k + sign * knuckle_len, 3), direction=opp_dir,
                        depth_mm=round(knuckle_len + 0.2, 3),
                        profile={"type": "circle", "center": [u, v], "diameter_mm": bore_dia},
                    ),
                )
            )

    if p.get("hard_stop_deg") is not None or bool(p.get("add_hard_stop", True)):
        min_deg, max_deg = _parse_hard_stop_range(p.get("hard_stop_deg"))
        base_r = (_f(p, "ball_dia_mm", max(shaft_dia * 1.8, 4.5)) * 0.5) if joint_type == "ball_socket" else (shaft_dia * 0.5)
        stop_r_in = round(base_r + knuckle_wall + 0.3, 3)
        stop_r_out = round(stop_r_in + 1.2, 3)
        stop_pts = _hard_stop_sector_polygon(u, v, stop_r_in, stop_r_out, min_deg, max_deg)
        out.append(
            CompiledOp(
                index=op.index, op="extrude", label=f"{lbl}_hard_stop",
                params=_extrude_params(
                    plane=plane, offset_mm=off, direction=direction, depth_mm=round(min(2.0, knuckle_len * 0.4), 3),
                    profile={"type": "polygon", "points": stop_pts}, draft_deg=0.5,
                ),
            )
        )
    return out


def lower_plastic_macros(
    ops: list[CompiledOp],
    *,
    skeleton: SkeletonDocument | None = None,
) -> tuple[list[CompiledOp], list[str]]:
    """Expand all 6 industrial plastic macros into validated real-geometry native Creo ops."""
    lowered: list[CompiledOp] = []
    warnings: list[str] = []
    for op in ops:
        if op.op == "macro:boss":
            lowered.extend(_lower_boss(op, warnings))
        elif op.op == "macro:lip_groove":
            lowered.extend(_lower_lip_groove(op, warnings))
        elif op.op == "macro:rib_network":
            lowered.extend(_lower_rib_network(op, warnings))
        elif op.op in ("macro:pin_hole_pair", "macro:mating_half"):
            lowered.extend(_lower_pin_or_mating_half(op, warnings, skeleton))
        elif op.op == "macro:snap_fit":
            lowered.extend(_lower_snap_fit(op, warnings))
        elif op.op == "macro:hinge_joint":
            lowered.extend(_lower_hinge_joint(op, warnings))
        else:
            mech = lower_single_mechanism_macro(op, warnings)
            if mech is not None:
                lowered.extend(mech)
            else:
                lowered.append(op)
    return [item.model_copy(update={"index": i}) for i, item in enumerate(lowered)], warnings
