"""Seven advanced mass-production plastic & transforming-toy mechanism macros (zero I/O).

Extends the 6 core plastic macros to 13 industrial real-geometry macros:
  7.  macro:vent_array        - Acoustic/ventilation hole or slot array with thin-steel web guard
  8.  macro:clearance_pocket  - Sweep-collision avoidance pocket with smooth rounded corners
  9.  macro:panel_line        - Mecha armor parting/detail groove with >=0.7T residual wall guard
  10. macro:gear              - Parametric involute spur gear (module/teeth/backlash + bore/D-flat)
  11. macro:ratchet_joint     - Click-detent ratchet wheel & cantilever pawl with strain verification
  12. macro:dovetail_slider   - Dovetail / T-slot transforming slider pair + end-stop + clearance
  13. macro:magnet_pocket     - Embedded magnet disc / anti-rotation hex-nut pocket + bottom wall guard
"""

from __future__ import annotations

import math
from typing import Any

from creo_v2.compiler.dsl_parser import CompiledOp
from creo_v2.domain.dfm_rules import MIN_STEEL_GAP_MM, check_snap_beam_strength
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.models import MaterialProfile

MECHANISM_MACROS: frozenset[str] = frozenset(
    {
        "macro:vent_array",
        "macro:clearance_pocket",
        "macro:panel_line",
        "macro:gear",
        "macro:ratchet_joint",
        "macro:dovetail_slider",
        "macro:magnet_pocket",
    }
)

_CANON_PLANE: dict[str, str] = {"XY": "XY", "TOP": "XY", "XZ": "XZ", "FRONT": "XZ", "YZ": "YZ", "RIGHT": "YZ"}
_VALID_MATERIALS: frozenset[str] = frozenset({"ABS", "POM", "PP", "PVC", "PC"})


def _f(params: dict[str, Any], key: str, default: float) -> float:
    raw = params.get(key, default)
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            f"Macro parameter '{key}' must be numeric.",
            stage="macro_lowering",
            guide_topic="toy_macros",
        )
    return float(raw)


def _resolve_frame(params: dict[str, Any]) -> tuple[str, str, float, float, float]:
    pt = params.get("point") or params.get("center") or [0.0, 0.0, 0.0]
    if not isinstance(pt, (list, tuple)) or len(pt) not in (2, 3):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Macro 'point'/'center' must be [x,y] or [x,y,z].", stage="macro_lowering")
    px, py = float(pt[0]), float(pt[1])
    pz = float(pt[2]) if len(pt) == 3 else _f(params, "offset_mm", 0.0)

    raw_axis = params.get("axis")
    if "plane" in params and params["plane"] is not None:
        plane = _CANON_PLANE.get(str(params["plane"]).upper(), str(params["plane"]))
        direction = str(params.get("direction", "positive"))
    elif isinstance(raw_axis, (list, tuple)) and len(raw_axis) == 3:
        ax, ay, az = float(raw_axis[0]), float(raw_axis[1]), float(raw_axis[2])
        if abs(ax) >= abs(ay) and abs(ax) >= abs(az) and abs(ax) > 1e-6:
            plane, direction = "YZ", ("positive" if ax >= 0 else "negative")
        elif abs(ay) >= abs(ax) and abs(ay) >= abs(az) and abs(ay) > 1e-6:
            plane, direction = "XZ", ("negative" if ay >= 0 else "positive")
        else:
            plane, direction = "XY", ("positive" if az >= 0 else "negative")
        if params.get("direction") is not None:
            direction = str(params["direction"])
    else:
        plane, direction = "XY", str(params.get("direction", "positive"))

    cp = _CANON_PLANE.get(plane.upper(), "XY")
    if cp == "YZ":
        u, v, off = round(py, 4), round(pz, 4), round(px, 4)
    elif cp == "XZ":
        # Creo XZ (axis='y') datum plane offset moves along world +Y even though normal is -Y.
        u, v, off = round(px, 4), round(pz, 4), round(py, 4)
    else:
        u, v, off = round(px, 4), round(py, 4), round(pz, 4)
    if "point" not in params and "center" not in params and "offset_mm" in params:
        off = round(_f(params, "offset_mm", off), 4)
    return plane, direction, u, v, off


def _offset_step_sign(plane: str, direction: str) -> float:
    cp = _CANON_PLANE.get(plane.upper(), "XY")
    dir_sign = -1.0 if direction == "negative" else 1.0
    return -dir_sign if cp == "XZ" else dir_sign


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
    if depth_type == "to_surface" and (src_params or {}).get("to_surface_ref") is not None:
        out["depth_type"] = "to_surface"
        out["to_surface_ref"] = (src_params or {})["to_surface_ref"]
    elif depth_type in ("to_next", "through_all"):
        out["depth_type"] = depth_type
    else:
        out["depth_mm"] = round(depth_mm, 3)

    if draft_deg is not None and abs(draft_deg) > 1e-6 and depth_type != "through_all":
        out["draft_angle"] = round(-abs(draft_deg), 3)
    return out


def _rounded_rect_polygon(cx: float, cy: float, w: float, h: float, radius: float, steps_per_corner: int = 3) -> list[list[float]]:
    """Build a crisp CCW rounded-rectangle polygon (smooth fillets without fragile post-round selection)."""
    r = max(0.0, min(radius, 0.45 * min(w, h)))
    hw, hh = w * 0.5, h * 0.5
    if r <= 1e-3:
        return [
            [round(cx - hw, 4), round(cy - hh, 4)],
            [round(cx + hw, 4), round(cy - hh, 4)],
            [round(cx + hw, 4), round(cy + hh, 4)],
            [round(cx - hw, 4), round(cy + hh, 4)],
        ]
    corners = [
        (cx + hw - r, cy - hh + r, -0.5 * math.pi, 0.0),
        (cx + hw - r, cy + hh - r, 0.0, 0.5 * math.pi),
        (cx - hw + r, cy + hh - r, 0.5 * math.pi, math.pi),
        (cx - hw + r, cy - hh + r, math.pi, 1.5 * math.pi),
    ]
    pts: list[list[float]] = []
    for ccx, ccy, a0, a1 in corners:
        for i in range(steps_per_corner + 1):
            ang = a0 + (a1 - a0) * (i / steps_per_corner)
            pts.append([round(ccx + r * math.cos(ang), 4), round(ccy + r * math.sin(ang), 4)])
    return pts


def _rect_poly_from_segment(x1: float, y1: float, x2: float, y2: float, width: float) -> list[list[float]]:
    dx, dy = x2 - x1, y2 - y1
    ln = math.hypot(dx, dy)
    if ln < 1e-4:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Panel line segment length must be > 0.", stage="macro_lowering")
    nx, ny = (-dy / ln) * (width * 0.5), (dx / ln) * (width * 0.5)
    return [
        [round(x1 + nx, 4), round(y1 + ny, 4)],
        [round(x2 + nx, 4), round(y2 + ny, 4)],
        [round(x2 - nx, 4), round(y2 - ny, 4)],
        [round(x1 - nx, 4), round(y1 - ny, 4)],
    ]


def _lower_vent_array(op: CompiledOp, warnings: list[str]) -> list[CompiledOp]:
    """Lower macro:vent_array (rect/hex/radial speaker or cooling holes/slots) with thin-steel web guard."""
    p = op.params
    lbl = op.label or f"vent_{op.index + 1}"
    pattern = str(p.get("pattern", "rect")).lower()
    if pattern not in ("rect", "hex", "radial"):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Unsupported vent_array pattern '{pattern}'. Allowed: rect, hex, radial.", stage="macro_lowering", op_index=op.index, op_label=lbl)
    shape = str(p.get("shape", "circle")).lower()
    if shape not in ("circle", "slot"):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Unsupported vent_array shape '{shape}'. Allowed: circle, slot.", stage="macro_lowering", op_index=op.index, op_label=lbl)

    wall_t = _f(p, "wall_t_mm", 1.4)
    cut_depth = _f(p, "depth_mm", round(wall_t + 0.6, 3))
    min_web = _f(p, "min_web_mm", MIN_STEEL_GAP_MM)
    hole_dia = _f(p, "hole_dia_mm", 1.5)
    slot_w = _f(p, "slot_w_mm", 1.2)
    slot_len = _f(p, "slot_len_mm", 5.0)
    feat_span = hole_dia if shape == "circle" else slot_w
    pitch_x = _f(p, "pitch_x_mm", _f(p, "pitch_mm", round(feat_span + max(min_web, 1.0), 3)))
    pitch_y = _f(p, "pitch_y_mm", pitch_x)
    rows = max(1, min(12, int(p.get("rows", 2))))
    cols = max(1, min(12, int(p.get("cols", 3))))

    web_x = pitch_x - feat_span
    web_y = pitch_y - (hole_dia if shape == "circle" else slot_w)
    if (cols > 1 and web_x < min_web - 1e-6) or (rows > 1 and web_y < min_web - 1e-6):
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            f"透气孔阵列相邻筋宽 ({min(web_x, web_y):.2f}mm) < 防薄钢料红线 {min_web:.2f}mm。",
            stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="toy_macros",
            fix_hint=f"请增大 pitch_mm 至 >= {feat_span + min_web:.2f}mm，或缩小孔径/槽宽。",
        )

    plane, direction, u, v, off = _resolve_frame(p)
    cut_dir = "negative" if direction == "positive" else "positive"
    sign = _offset_step_sign(plane, direction)
    cut_off = round(off + sign * 0.2, 3)

    centers: list[tuple[float, float]] = []
    if pattern == "radial":
        ring_count = max(3, min(24, int(p.get("count", 6))))
        ring_r = _f(p, "ring_radius_mm", max(feat_span + min_web, 4.0))
        arc_gap = (2.0 * math.pi * ring_r) / ring_count - feat_span
        if arc_gap < min_web - 1e-6:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"环形透气孔周向筋宽 {arc_gap:.2f}mm < {min_web:.2f}mm（防薄钢料红线）。",
                stage="macro_lowering", op_index=op.index, op_label=lbl,
            )
        if bool(p.get("include_center", True)):
            centers.append((u, v))
        for k in range(ring_count):
            ang = (2.0 * math.pi * k) / ring_count
            centers.append((round(u + ring_r * math.cos(ang), 4), round(v + ring_r * math.sin(ang), 4)))
    else:
        for r_idx in range(rows):
            row_shift = (0.5 * pitch_x) if (pattern == "hex" and r_idx % 2 == 1) else 0.0
            cy = v + (r_idx - 0.5 * (rows - 1)) * pitch_y
            for c_idx in range(cols):
                cx = u + (c_idx - 0.5 * (cols - 1)) * pitch_x + row_shift
                centers.append((round(cx, 4), round(cy, 4)))

    if len(centers) > 48:
        warnings.append(f"{lbl}: 透气孔数量 ({len(centers)}) 较大，已自动限制为前 48 个以保单事务响应速度。")
        centers = centers[:48]

    out: list[CompiledOp] = []
    for idx, (cx, cy) in enumerate(centers, start=1):
        if shape == "circle":
            prof: dict[str, Any] = {"type": "circle", "center": [cx, cy], "diameter_mm": round(hole_dia, 3)}
        else:
            prof = {"type": "polygon", "points": _rounded_rect_polygon(cx, cy, slot_len, slot_w, slot_w * 0.48, steps_per_corner=3)}
        out.append(
            CompiledOp(
                index=op.index, op="extrude_cut", label=f"{lbl}_h{idx}",
                params=_extrude_params(
                    plane=plane, offset_mm=cut_off, direction=cut_dir, depth_mm=cut_depth,
                    profile=prof, draft_deg=0.5, src_params=p, allow_depth_override=True,
                ),
            )
        )
    return out


def _lower_clearance_pocket(op: CompiledOp, warnings: list[str]) -> list[CompiledOp]:
    """Lower macro:clearance_pocket from sweep collision centroid/bbox with smooth R0.5 corners."""
    p = op.params
    lbl = op.label or f"pocket_{op.index + 1}"
    margin = _f(p, "clearance_margin_mm", 0.5)
    fillet_r = _f(p, "fillet_mm", 0.5)
    draft_deg = _f(p, "draft_deg", 1.0)
    wall_t = p.get("wall_t_mm")

    plane, direction, u, v, off = _resolve_frame(p)
    bbox = p.get("bbox_mm")
    if isinstance(bbox, dict) and isinstance(bbox.get("min"), list) and isinstance(bbox.get("max"), list) and len(bbox["min"]) == 3:
        bmin, bmax = [float(x) for x in bbox["min"]], [float(x) for x in bbox["max"]]
        u = round(0.5 * (bmin[0] + bmax[0]), 4)
        v = round(0.5 * (bmin[1] + bmax[1]), 4)
        off = round(bmax[2], 4)
        w = round((bmax[0] - bmin[0]) + 2.0 * margin, 3)
        h = round((bmax[1] - bmin[1]) + 2.0 * margin, 3)
        depth = _f(p, "depth_mm", round(max(0.6, (bmax[2] - bmin[2]) + margin), 3))
    else:
        col_pt = p.get("collision_point")
        if isinstance(col_pt, (list, tuple)) and len(col_pt) == 3:
            plane, direction, u, v, off = _resolve_frame({**p, "point": list(col_pt)})
        size = p.get("size_mm")
        if isinstance(size, (list, tuple)) and len(size) == 2:
            w = round(float(size[0]) + 2.0 * margin, 3)
            h = round(float(size[1]) + 2.0 * margin, 3)
        else:
            w = round(_f(p, "width_mm", 6.0) + 2.0 * margin, 3)
            h = round(_f(p, "height_mm", 6.0) + 2.0 * margin, 3)
        depth = _f(p, "depth_mm", round(1.0 + margin, 3))

    if w <= 0.5 or h <= 0.5 or depth <= 0.2:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "clearance_pocket requires positive width, height (>0.5) and depth (>0.2).", stage="macro_lowering", op_index=op.index, op_label=lbl)

    if isinstance(wall_t, (int, float)) and not isinstance(wall_t, bool):
        rem = float(wall_t) - depth
        if rem < 0.6:
            warnings.append(f"{lbl}: 避位槽深度 {depth:.2f}mm 使局部剩壁厚 {rem:.2f}mm < 0.6mm，建议局部向外凸包增胶或调整运动轨迹。")

    cut_dir = "negative" if direction == "positive" else "positive"
    sign = _offset_step_sign(plane, direction)
    pts = _rounded_rect_polygon(u, v, w, h, fillet_r, steps_per_corner=4)
    return [
        CompiledOp(
            index=op.index, op="extrude_cut", label=f"{lbl}_cut",
            params=_extrude_params(
                plane=plane, offset_mm=round(off + sign * 0.1, 3), direction=cut_dir,
                depth_mm=round(depth + 0.1, 3),
                profile={"type": "polygon", "points": pts}, draft_deg=draft_deg,
                src_params=p, allow_depth_override=True,
            ),
        )
    ]


def _lower_panel_line(op: CompiledOp, warnings: list[str]) -> list[CompiledOp]:
    """Lower macro:panel_line (mecha armor detail grooves) enforcing residual wall >= 0.7T."""
    p = op.params
    lbl = op.label or f"panel_{op.index + 1}"
    wall_t = _f(p, "wall_t_mm", 1.4)
    groove_w = _f(p, "groove_w_mm", 0.4)
    groove_d = _f(p, "groove_depth_mm", 0.35)

    if not (0.2 <= groove_w <= 2.0):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"刻线宽度 groove_w_mm={groove_w:.2f}mm 超出合理范围 [0.2, 2.0]mm。", stage="macro_lowering", op_index=op.index, op_label=lbl)
    min_rem = max(0.6, round(0.7 * wall_t, 4))
    rem_wall = wall_t - groove_d
    if rem_wall < min_rem - 1e-6:
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            f"装甲刻线深度 {groove_d:.2f}mm 导致剩余壁厚 {rem_wall:.2f}mm < 安全红线 {min_rem:.2f}mm (0.7T, T={wall_t}mm)。",
            stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="toy_macros",
            fix_hint=f"请将 groove_depth_mm 收紧至 <= {max(0.15, wall_t - min_rem):.2f}mm。",
        )
    if groove_d > 0.25 * wall_t + 1e-6:
        warnings.append(f"{lbl}: 刻线深度 {groove_d:.2f}mm 超过 0.25T，注意背面应力集中与熔接痕。")

    plane, direction, u, v, off = _resolve_frame(p)
    cut_dir = "negative" if direction == "positive" else "positive"
    sign = _offset_step_sign(plane, direction)
    cut_off = round(off + sign * 0.05, 3)

    segs: list[tuple[float, float, float, float]] = []
    if isinstance(p.get("lines"), list) and p["lines"]:
        for seg in p["lines"]:
            if isinstance(seg, dict) and "start" in seg and "end" in seg:
                s, e = seg["start"], seg["end"]
                segs.append((float(s[0]), float(s[1]), float(e[0]), float(e[1])))
    elif isinstance(p.get("path"), list) and len(p["path"]) >= 2:
        pts_raw = [(float(pt[0]), float(pt[1])) for pt in p["path"]]
        for i in range(len(pts_raw) - 1):
            segs.append((pts_raw[i][0], pts_raw[i][1], pts_raw[i + 1][0], pts_raw[i + 1][1]))
    else:
        w = _f(p, "width_mm", 12.0)
        h = _f(p, "height_mm", 8.0)
        x0, x1, y0, y1 = u - w * 0.5, u + w * 0.5, v - h * 0.5, v + h * 0.5
        segs = [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]

    out: list[CompiledOp] = []
    for idx, (x1, y1, x2, y2) in enumerate(segs, start=1):
        out.append(
            CompiledOp(
                index=op.index, op="extrude_cut", label=f"{lbl}_g{idx}",
                params=_extrude_params(
                    plane=plane, offset_mm=cut_off, direction=cut_dir,
                    depth_mm=round(groove_d + 0.05, 3),
                    profile={"type": "polygon", "points": _rect_poly_from_segment(x1, y1, x2, y2, groove_w)},
                    draft_deg=5.0,
                ),
            )
        )
    return out


def _involute_gear_polygon(
    cx: float, cy: float, module_mm: float, teeth: int, pressure_deg: float, backlash_mm: float,
) -> tuple[list[list[float]], float]:
    """Generate a mathematically exact, non-self-intersecting involute spur gear 2D polygon."""
    alpha = math.radians(pressure_deg)
    r_p = 0.5 * module_mm * teeth
    r_b = r_p * math.cos(alpha)
    r_a = r_p + module_mm
    r_f = max(0.35 * r_p, r_p - 1.25 * module_mm)
    pitch_ang = (2.0 * math.pi) / teeth
    half_tooth = (math.pi / (2.0 * teeth)) - (backlash_mm / (2.0 * r_p))
    inv_alpha = math.tan(alpha) - alpha
    half_base_ang = half_tooth + inv_alpha

    r_start = max(r_b, r_f)
    flank_samples = 4
    pts: list[list[float]] = []

    def _inv_angle_at_r(rad: float) -> float:
        if rad <= r_b + 1e-9:
            return 0.0
        phi = math.acos(max(-1.0, min(1.0, r_b / rad)))
        return math.tan(phi) - phi

    # Clamp tip angle so tooth tip never crosses itself
    tip_offset = half_base_ang - _inv_angle_at_r(r_a)
    if tip_offset < 0.005:
        r_a = r_p + 0.85 * module_mm

    root_half = min(pitch_ang * 0.44, half_base_ang + 0.04)
    for k in range(teeth):
        theta_c = k * pitch_ang
        # Root fillet left point
        a_rl = theta_c - root_half
        pts.append([round(cx + r_f * math.cos(a_rl), 4), round(cy + r_f * math.sin(a_rl), 4)])
        # Left involute flank (root -> tip)
        for s in range(flank_samples):
            rad = r_start + (r_a - r_start) * (s / (flank_samples - 1))
            ang = theta_c - max(0.004, half_base_ang - _inv_angle_at_r(rad))
            pts.append([round(cx + rad * math.cos(ang), 4), round(cy + rad * math.sin(ang), 4)])
        # Right involute flank (tip -> root)
        for s in range(flank_samples - 1, -1, -1):
            rad = r_start + (r_a - r_start) * (s / (flank_samples - 1))
            ang = theta_c + max(0.004, half_base_ang - _inv_angle_at_r(rad))
            pts.append([round(cx + rad * math.cos(ang), 4), round(cy + rad * math.sin(ang), 4)])
        # Root fillet right point
        a_rr = theta_c + root_half
        pts.append([round(cx + r_f * math.cos(a_rr), 4), round(cy + r_f * math.sin(a_rr), 4)])
    return pts, r_f


def _d_shaft_bore_polygon(cx: float, cy: float, radius: float, flat_across: float, steps: int = 20) -> list[list[float]]:
    """Build a D-shaped anti-rotation shaft bore polygon (flat cut on +X side)."""
    x_flat = flat_across - radius
    if abs(x_flat) >= radius - 0.05:
        x_flat = radius * 0.65
    a_flat = math.acos(max(-0.95, min(0.95, x_flat / radius)))
    pts: list[list[float]] = []
    for i in range(steps + 1):
        ang = a_flat + (2.0 * math.pi - 2.0 * a_flat) * (i / steps)
        pts.append([round(cx + radius * math.cos(ang), 4), round(cy + radius * math.sin(ang), 4)])
    return pts


def _lower_gear(op: CompiledOp, warnings: list[str]) -> list[CompiledOp]:
    """Lower macro:gear (parametric involute spur gear with backlash & optional D-flat bore)."""
    p = op.params
    lbl = op.label or f"gear_{op.index + 1}"
    module_mm = _f(p, "module_mm", 0.8)
    teeth = int(p.get("teeth", 16))
    face_w = _f(p, "face_width_mm", 4.0)
    pressure_deg = _f(p, "pressure_angle_deg", 20.0)
    backlash = _f(p, "backlash_mm", 0.05)
    bore_dia = _f(p, "bore_dia_mm", 2.5)
    draft_deg = _f(p, "draft_deg", 0.5)

    if module_mm < 0.3 or module_mm > 5.0:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Gear module_mm={module_mm} out of [0.3, 5.0]mm.", stage="macro_lowering", op_index=op.index, op_label=lbl)
    if teeth < 6 or teeth > 120:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Gear teeth={teeth} out of [6, 120].", stage="macro_lowering", op_index=op.index, op_label=lbl)
    if not (14.5 <= pressure_deg <= 25.0):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Gear pressure_angle_deg={pressure_deg} out of [14.5, 25.0].", stage="macro_lowering", op_index=op.index, op_label=lbl)
    if teeth < 12:
        warnings.append(f"{lbl}: 齿数 {teeth} < 12，存在根切风险，建议采用正变位或增至 >= 12 齿。")

    plane, direction, u, v, off = _resolve_frame(p)
    opp_dir = "negative" if direction == "positive" else "positive"
    sign = _offset_step_sign(plane, direction)
    gear_pts, r_f = _involute_gear_polygon(u, v, module_mm, teeth, pressure_deg, backlash)

    if bore_dia > 0.0 and bore_dia >= 2.0 * r_f - 1.0:
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            f"齿轮轴孔 Ø{bore_dia:.2f}mm 过大，与齿根圆 Ø{2.0 * r_f:.2f}mm 间剩肉厚 < 0.5mm（防撑裂红线）。",
            stage="macro_lowering", op_index=op.index, op_label=lbl,
        )

    out: list[CompiledOp] = [
        CompiledOp(
            index=op.index, op="extrude", label=f"{lbl}_body",
            params=_extrude_params(
                plane=plane, offset_mm=off, direction=direction, depth_mm=face_w,
                profile={"type": "polygon", "points": gear_pts}, draft_deg=draft_deg,
                src_params=p, allow_depth_override=True,
            ),
        )
    ]

    if bore_dia > 0.0:
        d_flat = p.get("d_flat_mm")
        if isinstance(d_flat, (int, float)) and not isinstance(d_flat, bool) and float(d_flat) < bore_dia:
            bore_prof: dict[str, Any] = {
                "type": "polygon",
                "points": _d_shaft_bore_polygon(u, v, bore_dia * 0.5, float(d_flat)),
            }
        else:
            bore_prof = {"type": "circle", "center": [u, v], "diameter_mm": round(bore_dia, 3)}
        out.append(
            CompiledOp(
                index=op.index, op="extrude_cut", label=f"{lbl}_bore",
                params=_extrude_params(
                    plane=plane, offset_mm=round(off + sign * (face_w + 0.1), 3), direction=opp_dir,
                    depth_mm=round(face_w + 0.2, 3), profile=bore_prof, draft_deg=0.3,
                ),
            )
        )
    return out


def _lower_ratchet_joint(op: CompiledOp, warnings: list[str]) -> list[CompiledOp]:
    """Lower macro:ratchet_joint (click-detent wheel + strain-checked cantilever pawl)."""
    p = op.params
    lbl = op.label or f"ratchet_{op.index + 1}"
    teeth = int(p.get("teeth", 12))
    outer_dia = _f(p, "outer_dia_mm", 10.0)
    tooth_d = _f(p, "tooth_depth_mm", 0.65)
    height = _f(p, "height_mm", 3.0)
    bore_dia = _f(p, "bore_dia_mm", 3.0)
    bidirectional = bool(p.get("bidirectional", True))
    add_pawl = bool(p.get("add_pawl", True))
    pawl_len = _f(p, "pawl_beam_len_mm", 6.5)
    pawl_t = _f(p, "pawl_beam_t_mm", 0.8)
    raw_mat = str(p.get("material", "POM")).upper()
    mat: MaterialProfile = raw_mat if raw_mat in _VALID_MATERIALS else "POM"  # type: ignore[assignment]

    if teeth < 6 or teeth > 48:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Ratchet teeth={teeth} out of [6, 48].", stage="macro_lowering", op_index=op.index, op_label=lbl)
    r_out = outer_dia * 0.5
    r_root = r_out - tooth_d
    if r_root <= bore_dia * 0.5 + 0.8:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Ratchet wheel wall between tooth root and bore must be >= 0.8mm.", stage="macro_lowering", op_index=op.index, op_label=lbl)

    if add_pawl:
        chk = check_snap_beam_strength(pawl_t, pawl_len, tooth_d, material=mat, tapered=True)
        if not chk.passed:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"棘轮弹片弯曲应变超标: {chk.message}",
                stage="macro_lowering", op_index=op.index, op_label=lbl,
                fix_hint=chk.recommendation, guide_topic="toy_macros",
            )
        if chk.safety_factor < 1.25:
            warnings.append(f"{lbl}: 棘轮弹片安全系数 {chk.safety_factor:.2f} 偏紧，建议改用 POM 以延长咔嗒疲劳寿命。")

    plane, direction, u, v, off = _resolve_frame(p)
    opp_dir = "negative" if direction == "positive" else "positive"
    sign = _offset_step_sign(plane, direction)

    # Build ratchet wheel polygon (bidirectional symmetric detents or unidirectional sawtooth)
    sector = (2.0 * math.pi) / teeth
    wheel_pts: list[list[float]] = []
    for k in range(teeth):
        a0 = k * sector
        a_peak = a0 + (0.5 * sector if bidirectional else 0.82 * sector)
        wheel_pts.append([round(u + r_root * math.cos(a0), 4), round(v + r_root * math.sin(a0), 4)])
        wheel_pts.append([round(u + r_out * math.cos(a_peak), 4), round(v + r_out * math.sin(a_peak), 4)])

    out: list[CompiledOp] = [
        CompiledOp(
            index=op.index, op="extrude", label=f"{lbl}_wheel",
            params=_extrude_params(
                plane=plane, offset_mm=off, direction=direction, depth_mm=height,
                profile={"type": "polygon", "points": wheel_pts}, draft_deg=0.5,
                src_params=p, allow_depth_override=True,
            ),
        )
    ]

    if bore_dia > 0.0:
        out.append(
            CompiledOp(
                index=op.index, op="extrude_cut", label=f"{lbl}_bore",
                params=_extrude_params(
                    plane=plane, offset_mm=round(off + sign * (height + 0.1), 3), direction=opp_dir,
                    depth_mm=round(height + 0.2, 3),
                    profile={"type": "circle", "center": [u, v], "diameter_mm": round(bore_dia, 3)}, draft_deg=0.3,
                ),
            )
        )

    if add_pawl:
        # Tangential cantilever pawl positioned outside ratchet outer radius with click tip
        py_base = v + r_out + 0.15
        px_tip = u
        px_root = u + pawl_len
        pawl_pts = [
            [round(px_root, 4), round(py_base, 4)],
            [round(px_root, 4), round(py_base + pawl_t, 4)],
            [round(px_tip - 0.5, 4), round(py_base + pawl_t * 0.75, 4)],
            [round(px_tip, 4), round(py_base - tooth_d * 0.55, 4)],
            [round(px_tip + 0.6, 4), round(py_base, 4)],
        ]
        out.append(
            CompiledOp(
                index=op.index, op="extrude", label=f"{lbl}_pawl",
                params=_extrude_params(
                    plane=plane, offset_mm=off, direction=direction, depth_mm=height,
                    profile={"type": "polygon", "points": pawl_pts}, draft_deg=0.5,
                ),
            )
        )
    return out


def _dovetail_cross_section(u: float, z0: float, width: float, depth: float, angle_deg: float, profile_type: str) -> list[list[float]]:
    if profile_type == "t_slot":
        neck_w = max(0.8, width * 0.48)
        head_h = max(0.6, depth * 0.52)
        z_neck = z0 + (depth - head_h)
        z_top = z0 + depth
        return [
            [round(u - neck_w * 0.5, 4), round(z0, 4)],
            [round(u + neck_w * 0.5, 4), round(z0, 4)],
            [round(u + neck_w * 0.5, 4), round(z_neck, 4)],
            [round(u + width * 0.5, 4), round(z_neck, 4)],
            [round(u + width * 0.5, 4), round(z_top, 4)],
            [round(u - width * 0.5, 4), round(z_top, 4)],
            [round(u - width * 0.5, 4), round(z_neck, 4)],
            [round(u - neck_w * 0.5, 4), round(z_neck, 4)],
        ]
    # Standard dovetail: narrow neck at root z0, wider head at z0+depth
    dx = depth / math.tan(math.radians(angle_deg))
    neck_half = max(0.45, width * 0.5 - dx)
    head_half = width * 0.5
    return [
        [round(u - neck_half, 4), round(z0, 4)],
        [round(u + neck_half, 4), round(z0, 4)],
        [round(u + head_half, 4), round(z0 + depth, 4)],
        [round(u - head_half, 4), round(z0 + depth, 4)],
    ]


def _lower_dovetail_slider(op: CompiledOp, warnings: list[str]) -> list[CompiledOp]:
    """Lower macro:dovetail_slider (dovetail or T-slot transforming slider pair + end stop)."""
    p = op.params
    lbl = op.label or f"slider_{op.index + 1}"
    prof_type = str(p.get("profile_type", "dovetail")).lower()
    if prof_type not in ("dovetail", "t_slot"):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Unsupported dovetail_slider profile_type '{prof_type}'.", stage="macro_lowering", op_index=op.index, op_label=lbl)
    side = str(p.get("side", "both")).lower()
    if side not in ("male", "female", "both"):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Invalid slider side '{side}'.", stage="macro_lowering", op_index=op.index, op_label=lbl)

    length = _f(p, "length_mm", 16.0)
    width = _f(p, "width_mm", 5.0)
    depth = _f(p, "depth_mm", 2.5)
    angle_deg = _f(p, "angle_deg", 60.0)
    clearance = _f(p, "clearance_mm", 0.10)
    wall_t = _f(p, "wall_t_mm", 1.4)
    add_stop = bool(p.get("add_end_stop", True))

    if not (45.0 <= angle_deg <= 75.0):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Dovetail angle_deg={angle_deg} out of [45, 75]deg.", stage="macro_lowering", op_index=op.index, op_label=lbl)
    if clearance < 0.05 or clearance > 0.35:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Slider clearance_mm={clearance} out of [0.05, 0.35]mm.", stage="macro_lowering", op_index=op.index, op_label=lbl)
    if width <= 1.8 or depth <= 0.8 or length <= 2.0:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Slider dimensions (width>1.8, depth>0.8, length>2.0) invalid.", stage="macro_lowering", op_index=op.index, op_label=lbl)

    plane, _dir, u, v, off = _resolve_frame(p)
    # Extrude cross-section along slide direction (orthogonal to main plane)
    sec_plane = "YZ" if plane == "XY" else "XY"
    sec_u, sec_v, sec_off = (v, off, u) if plane == "XY" else (u, v, off)

    out: list[CompiledOp] = []
    if side in ("male", "both"):
        male_pts = _dovetail_cross_section(sec_u, sec_v, width, depth, angle_deg, prof_type)
        out.append(
            CompiledOp(
                index=op.index, op="extrude", label=f"{lbl}_male",
                params=_extrude_params(
                    plane=sec_plane, offset_mm=sec_off, direction="positive", depth_mm=length,
                    profile={"type": "polygon", "points": male_pts}, draft_deg=0.3,
                ),
            )
        )

    if side in ("female", "both"):
        # Offset female track horizontally if side='both' so male/female don't fuse in single part tests
        fem_u = sec_u + (width + 2.0 * wall_t + 3.0 if side == "both" else 0.0)
        outer_w = round(width + 2.0 * (wall_t + clearance), 3)
        outer_h = round(depth + wall_t + clearance, 3)
        outer_pts = [
            [round(fem_u - outer_w * 0.5, 4), round(sec_v, 4)],
            [round(fem_u + outer_w * 0.5, 4), round(sec_v, 4)],
            [round(fem_u + outer_w * 0.5, 4), round(sec_v + outer_h, 4)],
            [round(fem_u - outer_w * 0.5, 4), round(sec_v + outer_h, 4)],
        ]
        out.append(
            CompiledOp(
                index=op.index, op="extrude", label=f"{lbl}_female_body",
                params=_extrude_params(
                    plane=sec_plane, offset_mm=sec_off, direction="positive", depth_mm=length,
                    profile={"type": "polygon", "points": outer_pts}, draft_deg=0.3,
                ),
            )
        )
        slot_pts = _dovetail_cross_section(fem_u, sec_v - 0.05, width + 2.0 * clearance, depth + clearance + 0.05, angle_deg, prof_type)
        stop_thick = round(min(wall_t, 1.5), 3) if add_stop else 0.0
        slot_len = round(max(1.5, length - stop_thick), 3)
        out.append(
            CompiledOp(
                index=op.index, op="extrude_cut", label=f"{lbl}_female_slot",
                params=_extrude_params(
                    plane=sec_plane, offset_mm=round(sec_off - 0.1, 3), direction="positive",
                    depth_mm=round(slot_len + 0.1, 3),
                    profile={"type": "polygon", "points": slot_pts},
                ),
            )
        )
        if add_stop:
            warnings.append(f"{lbl}: 已在母槽末端保留 {stop_thick:.2f}mm 物理限位止挡壁防滑脱。")
    elif add_stop:
        stop_pts = [
            [round(sec_u - width * 0.55, 4), round(sec_v, 4)],
            [round(sec_u + width * 0.55, 4), round(sec_v, 4)],
            [round(sec_u + width * 0.55, 4), round(sec_v + depth + 0.4, 4)],
            [round(sec_u - width * 0.55, 4), round(sec_v + depth + 0.4, 4)],
        ]
        out.append(
            CompiledOp(
                index=op.index, op="extrude", label=f"{lbl}_end_stop",
                params=_extrude_params(
                    plane=sec_plane, offset_mm=round(sec_off + length, 3), direction="positive",
                    depth_mm=round(min(wall_t, 1.4), 3), profile={"type": "polygon", "points": stop_pts}, draft_deg=0.5,
                ),
            )
        )
    return out


def _lower_magnet_pocket(op: CompiledOp, warnings: list[str]) -> list[CompiledOp]:
    """Lower macro:magnet_pocket (embedded magnet disc or anti-rotation hex nut with bottom wall guard)."""
    p = op.params
    lbl = op.label or f"mag_{op.index + 1}"
    insert_type = str(p.get("insert_type", "magnet_disc")).lower()
    if insert_type not in ("magnet_disc", "hex_nut"):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Unsupported insert_type '{insert_type}'. Allowed: magnet_disc, hex_nut.", stage="macro_lowering", op_index=op.index, op_label=lbl)

    wall_t = _f(p, "wall_t_mm", 2.4)
    depth = _f(p, "depth_mm", 1.5)
    clearance = _f(p, "clearance_mm", 0.06)
    min_bottom = _f(p, "min_bottom_wall_mm", 0.6)
    rem_bottom = wall_t - depth
    if rem_bottom < min_bottom - 1e-6:
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            f"嵌件槽深 {depth:.2f}mm 导致底部剩余壁厚 {rem_bottom:.2f}mm < 保护红线 {min_bottom:.2f}mm。",
            stage="macro_lowering", op_index=op.index, op_label=lbl, guide_topic="toy_macros",
            fix_hint=f"请减小 depth_mm <= {wall_t - min_bottom:.2f}mm 或局部增厚底壁。",
        )
    if rem_bottom < 0.8:
        warnings.append(f"{lbl}: 嵌槽底壁厚 {rem_bottom:.2f}mm 偏薄，建议胶粘固定而非大力敲击压装。")

    plane, direction, u, v, off = _resolve_frame(p)
    cut_dir = "negative" if direction == "positive" else "positive"
    sign = _offset_step_sign(plane, direction)

    if insert_type == "magnet_disc":
        dia = _f(p, "diameter_mm", 4.0)
        eff_dia = round(dia + 2.0 * clearance, 3)
        prof: dict[str, Any] = {"type": "circle", "center": [u, v], "diameter_mm": eff_dia}
    else:
        flats = _f(p, "across_flats_mm", _f(p, "diameter_mm", 4.0))
        r_circum = (flats + 2.0 * clearance) / math.sqrt(3.0)
        hex_pts = [
            [round(u + r_circum * math.cos(k * math.pi / 3.0), 4), round(v + r_circum * math.sin(k * math.pi / 3.0), 4)]
            for k in range(6)
        ]
        prof = {"type": "polygon", "points": hex_pts}

    return [
        CompiledOp(
            index=op.index, op="extrude_cut", label=f"{lbl}_pocket",
            params=_extrude_params(
                plane=plane, offset_mm=round(off + sign * 0.05, 3), direction=cut_dir,
                depth_mm=round(depth + 0.05, 3), profile=prof, draft_deg=0.5,
                src_params=p, allow_depth_override=True,
            ),
        )
    ]


def lower_single_mechanism_macro(op: CompiledOp, warnings: list[str]) -> list[CompiledOp] | None:
    """Lower one mechanism macro op if handled here; otherwise return None."""
    if op.op == "macro:vent_array":
        return _lower_vent_array(op, warnings)
    if op.op == "macro:clearance_pocket":
        return _lower_clearance_pocket(op, warnings)
    if op.op == "macro:panel_line":
        return _lower_panel_line(op, warnings)
    if op.op == "macro:gear":
        return _lower_gear(op, warnings)
    if op.op == "macro:ratchet_joint":
        return _lower_ratchet_joint(op, warnings)
    if op.op == "macro:dovetail_slider":
        return _lower_dovetail_slider(op, warnings)
    if op.op == "macro:magnet_pocket":
        return _lower_magnet_pocket(op, warnings)
    return None
