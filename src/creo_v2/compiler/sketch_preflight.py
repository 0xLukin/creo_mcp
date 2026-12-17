"""Pure offline 2D sketch preflight: micro-gap endpoint welding, self-intersection guard, and arc-collapse offset."""

from __future__ import annotations

import copy
import math
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field

from creo_v2.domain.errors import CreoV2Error, ErrorCode

Point2D = tuple[float, float]

EXACT_TOLERANCE_MM: float = 1e-9
KERNEL_COINCIDENT_TOLERANCE_MM: float = 1e-6
AUTO_MICRO_WELD_MM: float = 0.005
DEFAULT_CLOSURE_TOL_MM: float = 0.05
MIN_SEGMENT_LEN_MM: float = 1e-5
MIN_ARC_SWEEP_RAD: float = 1e-5


class SketchPreflightResult(BaseModel):
    """Structured offline preflight & micro-welding report for 2D sketch entities."""

    model_config = ConfigDict(extra="forbid")

    ok: bool
    welded_count: int = 0
    max_welded_gap_mm: float = 0.0
    open_gaps: list[dict[str, Any]] = Field(default_factory=list)
    self_intersections: list[dict[str, Any]] = Field(default_factory=list)
    degenerate_entities: list[str] = Field(default_factory=list)
    warnings: list[str] = Field(default_factory=list)
    entities: list[dict[str, Any]] = Field(default_factory=list)


def _dist(a: Point2D, b: Point2D) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _arc_pt(center: Point2D, radius: float, angle_deg: float) -> Point2D:
    rad = math.radians(angle_deg)
    return (center[0] + radius * math.cos(rad), center[1] + radius * math.sin(rad))


def _arc_sweep_rad(start_deg: float, end_deg: float, direction: int) -> float:
    s = math.radians(start_deg)
    e = math.radians(end_deg)
    sweep = (e - s) % (2.0 * math.pi) if direction >= 0 else (s - e) % (2.0 * math.pi)
    if sweep <= 1e-12:
        sweep = 2.0 * math.pi
    return sweep


def _sample_entity_segments(ent: dict[str, Any], arc_steps: int = 12) -> list[tuple[Point2D, Point2D]]:
    """Sample a 2D geometry entity into linear segments for self-intersection checking."""
    et = str(ent.get("type", "")).lower()
    if et == "line":
        st, ed = ent.get("start"), ent.get("end")
        if isinstance(st, (list, tuple)) and isinstance(ed, (list, tuple)) and len(st) == 2 and len(ed) == 2:
            return [((float(st[0]), float(st[1])), (float(ed[0]), float(ed[1])))]
        return []
    if et == "arc":
        c = ent.get("center")
        r = ent.get("radius")
        sa = ent.get("start_angle")
        ea = ent.get("end_angle")
        if not (isinstance(c, (list, tuple)) and len(c) == 2 and isinstance(r, (int, float)) and isinstance(sa, (int, float)) and isinstance(ea, (int, float))):
            return []
        d = int(ent.get("dir", 1))
        d = 1 if d >= 0 else -1
        sweep = _arc_sweep_rad(float(sa), float(ea), d)
        s_rad = math.radians(float(sa))
        cx, cy = float(c[0]), float(c[1])
        rf = float(r)
        pts = [
            (cx + rf * math.cos(s_rad + d * sweep * (i / arc_steps)), cy + rf * math.sin(s_rad + d * sweep * (i / arc_steps)))
            for i in range(arc_steps + 1)
        ]
        return list(zip(pts, pts[1:], strict=False))
    if et == "polyline":
        raw_pts = ent.get("points") or []
        pts = [(float(p[0]), float(p[1])) for p in raw_pts if isinstance(p, (list, tuple)) and len(p) == 2]
        if len(pts) < 2:
            return []
        segs = list(zip(pts, pts[1:], strict=False))
        if ent.get("closed") and len(pts) >= 3:
            segs.append((pts[-1], pts[0]))
        return segs
    return []


def _seg_proper_intersect(a1: Point2D, a2: Point2D, b1: Point2D, b2: Point2D, eps: float = 1e-7) -> Point2D | None:
    """Return interior intersection point of two segments if they cross strictly away from shared endpoints."""
    # Fast bbox reject
    if (
        max(a1[0], a2[0]) < min(b1[0], b2[0]) - eps
        or max(b1[0], b2[0]) < min(a1[0], a2[0]) - eps
        or max(a1[1], a2[1]) < min(b1[1], b2[1]) - eps
        or max(b1[1], b2[1]) < min(a1[1], a2[1]) - eps
    ):
        return None
    # Skip if endpoints touch
    if min(_dist(a1, b1), _dist(a1, b2), _dist(a2, b1), _dist(a2, b2)) <= 1e-4:
        return None
    r = (a2[0] - a1[0], a2[1] - a1[1])
    s = (b2[0] - b1[0], b2[1] - b1[1])
    denom = r[0] * s[1] - r[1] * s[0]
    if abs(denom) <= 1e-12:
        return None
    qp = (b1[0] - a1[0], b1[1] - a1[1])
    t = (qp[0] * s[1] - qp[1] * s[0]) / denom
    u = (qp[0] * r[1] - qp[1] * r[0]) / denom
    if 1e-5 < t < 1.0 - 1e-5 and 1e-5 < u < 1.0 - 1e-5:
        return (round(a1[0] + t * r[0], 6), round(a1[1] + t * r[1], 6))
    return None


def _entity_endpoints(ent: dict[str, Any]) -> tuple[Point2D, Point2D] | None:
    et = str(ent.get("type", "")).lower()
    if et == "line":
        st, ed = ent.get("start"), ent.get("end")
        if isinstance(st, (list, tuple)) and isinstance(ed, (list, tuple)) and len(st) == 2 and len(ed) == 2:
            return ((float(st[0]), float(st[1])), (float(ed[0]), float(ed[1])))
    elif et == "arc":
        c = ent.get("center")
        r = ent.get("radius")
        sa, ea = ent.get("start_angle"), ent.get("end_angle")
        if isinstance(c, (list, tuple)) and len(c) == 2 and isinstance(r, (int, float)) and isinstance(sa, (int, float)) and isinstance(ea, (int, float)):
            ctr = (float(c[0]), float(c[1]))
            return (_arc_pt(ctr, float(r), float(sa)), _arc_pt(ctr, float(r), float(ea)))
    elif et == "b_spline":
        ctrl = ent.get("control_points")
        if isinstance(ctrl, list) and len(ctrl) >= 2:
            c0, c1 = ctrl[0], ctrl[-1]
            if isinstance(c0, (list, tuple)) and isinstance(c1, (list, tuple)) and len(c0) == 2 and len(c1) == 2:
                return ((float(c0[0]), float(c0[1])), (float(c1[0]), float(c1[1])))
    return None


def validate_polygon_points(points: list[Any], *, label: str = "polygon") -> list[str]:
    """Check a closed 2D polygon for zero-length edges or self-intersections."""
    pts = [(float(p[0]), float(p[1])) for p in points if isinstance(p, (list, tuple)) and len(p) == 2]
    if len(pts) >= 2 and _dist(pts[0], pts[-1]) <= 1e-7:
        pts = pts[:-1]
    issues: list[str] = []
    if len(pts) < 3:
        return [f"{label}: closed polygon requires >= 3 distinct vertices"]
    n = len(pts)
    segs: list[tuple[Point2D, Point2D]] = []
    for i in range(n):
        a, b = pts[i], pts[(i + 1) % n]
        if _dist(a, b) <= MIN_SEGMENT_LEN_MM:
            issues.append(f"{label}: zero-length edge between vertex {i} and {(i + 1) % n}")
        segs.append((a, b))
    for i in range(n):
        for j in range(i + 2, n):
            if i == 0 and j == n - 1:
                continue
            hit = _seg_proper_intersect(segs[i][0], segs[i][1], segs[j][0], segs[j][1])
            if hit is not None:
                issues.append(f"{label}: self-intersection between edge {i} and edge {j} at {hit}")
    return issues


def weld_and_validate_sketch_entities(
    entities: list[dict[str, Any]],
    *,
    weld_tol_mm: float = AUTO_MICRO_WELD_MM,
    closure_tol_mm: float = DEFAULT_CLOSURE_TOL_MM,
    require_closed: bool = False,
    auto_weld: bool = True,
) -> SketchPreflightResult:
    """Detect zero-length entities, micro-weld sub-tolerance endpoint gaps, and catch self-intersections."""
    ents = copy.deepcopy(entities)
    degenerate: list[str] = []
    warnings: list[str] = []
    open_gaps: list[dict[str, Any]] = []
    intersections: list[dict[str, Any]] = []

    # 1. Zero-length / degenerate guard
    active_indices: list[int] = []
    for idx, ent in enumerate(ents):
        et = str(ent.get("type", "")).lower()
        name = str(ent.get("name") or f"ent_{idx}")
        if et in ("centerline", "text", "point") or ent.get("construction") is True:
            continue
        if et == "line":
            ep = _entity_endpoints(ent)
            if ep is None or _dist(ep[0], ep[1]) <= MIN_SEGMENT_LEN_MM:
                degenerate.append(f"{name}: zero-length line")
                continue
            active_indices.append(idx)
        elif et == "arc":
            r = ent.get("radius")
            sa, ea = ent.get("start_angle"), ent.get("end_angle")
            if not isinstance(r, (int, float)) or float(r) <= MIN_SEGMENT_LEN_MM:
                degenerate.append(f"{name}: non-positive arc radius")
                continue
            if isinstance(sa, (int, float)) and isinstance(ea, (int, float)):
                if _arc_sweep_rad(float(sa), float(ea), int(ent.get("dir", 1))) <= MIN_ARC_SWEEP_RAD:
                    degenerate.append(f"{name}: degenerate zero-sweep arc")
                    continue
            active_indices.append(idx)
        elif et == "circle":
            r = ent.get("radius")
            if not isinstance(r, (int, float)) or float(r) <= MIN_SEGMENT_LEN_MM:
                degenerate.append(f"{name}: non-positive circle radius")
                continue
        elif et == "polyline":
            raw_pts = ent.get("points") or []
            if len(raw_pts) < 2:
                degenerate.append(f"{name}: polyline requires >= 2 points")
                continue
            active_indices.append(idx)
        elif et == "b_spline":
            ctrl = ent.get("control_points")
            if not isinstance(ctrl, list) or len(ctrl) < 2:
                degenerate.append(f"{name}: b_spline requires >= 2 control_points")
                continue
            ep = _entity_endpoints(ent)
            if ep is None:
                degenerate.append(f"{name}: malformed b_spline endpoints")
                continue
            active_indices.append(idx)

    # 2. Collect weldable endpoints (line / arc) and perform greedy nearest-pair micro-welding
    endpoints: list[dict[str, Any]] = []
    for idx in active_indices:
        ent = ents[idx]
        et = str(ent.get("type", "")).lower()
        ep = _entity_endpoints(ent)
        if ep is None:
            continue
        endpoints.append({"idx": idx, "kind": et, "end": "start", "pt": ep[0], "name": str(ent.get("name") or f"e{idx}")})
        endpoints.append({"idx": idx, "kind": et, "end": "end", "pt": ep[1], "name": str(ent.get("name") or f"e{idx}")})

    # Find endpoints that are already exactly coincident (<= KERNEL_COINCIDENT_TOLERANCE_MM)
    paired_flags = [False] * len(endpoints)
    for i in range(len(endpoints)):
        if paired_flags[i]:
            continue
        for j in range(i + 1, len(endpoints)):
            if paired_flags[j] or endpoints[i]["idx"] == endpoints[j]["idx"]:
                continue
            if _dist(endpoints[i]["pt"], endpoints[j]["pt"]) <= KERNEL_COINCIDENT_TOLERANCE_MM:
                paired_flags[i] = True
                paired_flags[j] = True
                break

    # Candidate weld pairs among remaining unmatched endpoints
    candidates: list[tuple[float, int, int]] = []
    for i in range(len(endpoints)):
        if paired_flags[i]:
            continue
        for j in range(i + 1, len(endpoints)):
            if paired_flags[j] or endpoints[i]["idx"] == endpoints[j]["idx"]:
                continue
            gap = _dist(endpoints[i]["pt"], endpoints[j]["pt"])
            if KERNEL_COINCIDENT_TOLERANCE_MM < gap <= max(weld_tol_mm, closure_tol_mm):
                candidates.append((gap, i, j))
    candidates.sort(key=lambda item: item[0])

    welded_count = 0
    max_welded_gap = 0.0
    used_for_weld: set[int] = set()
    for gap, i, j in candidates:
        if i in used_for_weld or j in used_for_weld:
            continue
        ei, ej = endpoints[i], endpoints[j]
        if gap <= weld_tol_mm and auto_weld:
            # Prefer snapping line endpoint onto exact arc endpoint to preserve arc radius
            if ei["kind"] == "line" and ej["kind"] == "arc":
                target = ej["pt"]
                ents[ei["idx"]][ei["end"]] = [round(target[0], 6), round(target[1], 6)]
                ei["pt"] = target
            elif ej["kind"] == "line" and ei["kind"] == "arc":
                target = ei["pt"]
                ents[ej["idx"]][ej["end"]] = [round(target[0], 6), round(target[1], 6)]
                ej["pt"] = target
            elif ei["kind"] == "line" and ej["kind"] == "line":
                mid = (0.5 * (ei["pt"][0] + ej["pt"][0]), 0.5 * (ei["pt"][1] + ej["pt"][1]))
                mid_list = [round(mid[0], 6), round(mid[1], 6)]
                ents[ei["idx"]][ei["end"]] = list(mid_list)
                ents[ej["idx"]][ej["end"]] = list(mid_list)
                ei["pt"] = mid
                ej["pt"] = mid
            elif ei["kind"] == "line" and ej["kind"] == "b_spline":
                target = ej["pt"]
                ents[ei["idx"]][ei["end"]] = [round(target[0], 6), round(target[1], 6)]
                ei["pt"] = target
            elif ej["kind"] == "line" and ei["kind"] == "b_spline":
                target = ei["pt"]
                ents[ej["idx"]][ej["end"]] = [round(target[0], 6), round(target[1], 6)]
                ej["pt"] = target
            elif ei["kind"] == "b_spline" and ej["kind"] == "b_spline":
                mid = (0.5 * (ei["pt"][0] + ej["pt"][0]), 0.5 * (ei["pt"][1] + ej["pt"][1]))
                mid_list = [round(mid[0], 6), round(mid[1], 6)]
                for item in (ei, ej):
                    c_idx = 0 if item["end"] == "start" else -1
                    ents[item["idx"]]["control_points"][c_idx] = list(mid_list)
                ei["pt"] = mid
                ej["pt"] = mid
            elif ei["kind"] == "b_spline" and ej["kind"] == "arc":
                target = ej["pt"]
                c_idx = 0 if ei["end"] == "start" else -1
                ents[ei["idx"]]["control_points"][c_idx] = [round(target[0], 6), round(target[1], 6)]
                ei["pt"] = target
            elif ej["kind"] == "b_spline" and ei["kind"] == "arc":
                target = ei["pt"]
                c_idx = 0 if ej["end"] == "start" else -1
                ents[ej["idx"]]["control_points"][c_idx] = [round(target[0], 6), round(target[1], 6)]
                ej["pt"] = target
            else:
                # Two arcs within micro-gap: snap both angles cleanly toward midpoint
                mid = (0.5 * (ei["pt"][0] + ej["pt"][0]), 0.5 * (ei["pt"][1] + ej["pt"][1]))
                for item in (ei, ej):
                    arc_ent = ents[item["idx"]]
                    cx, cy = float(arc_ent["center"][0]), float(arc_ent["center"][1])
                    ang_key = "start_angle" if item["end"] == "start" else "end_angle"
                    arc_ent[ang_key] = round(math.degrees(math.atan2(mid[1] - cy, mid[0] - cx)), 6)
                ei["pt"] = mid
                ej["pt"] = mid
            welded_count += 1
            max_welded_gap = max(max_welded_gap, gap)
            paired_flags[i] = True
            paired_flags[j] = True
            used_for_weld.add(i)
            used_for_weld.add(j)
        else:
            open_gaps.append(
                {
                    "entity_a": ei["name"],
                    "end_a": ei["end"],
                    "entity_b": ej["name"],
                    "end_b": ej["end"],
                    "gap_mm": round(gap, 6),
                }
            )
            used_for_weld.add(i)
            used_for_weld.add(j)

    if welded_count > 0:
        warnings.append(
            f"Auto-welded {welded_count} micro-gap endpoint pair(s) (max gap {max_welded_gap:.6f}mm <= {weld_tol_mm}mm)."
        )

    # Record genuinely dangling endpoints if require_closed
    if require_closed:
        dangling = [endpoints[k] for k in range(len(endpoints)) if not paired_flags[k] and k not in used_for_weld]
        if dangling:
            for item in dangling[:10]:
                open_gaps.append(
                    {
                        "entity_a": item["name"],
                        "end_a": item["end"],
                        "entity_b": None,
                        "end_b": None,
                        "gap_mm": None,
                    }
                )

    # 3. Pairwise self-intersection check across sampled entity segments
    ent_segs: list[tuple[str, list[tuple[Point2D, Point2D]]]] = [
        (str(ents[idx].get("name") or f"e{idx}"), _sample_entity_segments(ents[idx]))
        for idx in active_indices
    ]
    for a_i in range(len(ent_segs)):
        name_a, segs_a = ent_segs[a_i]
        for b_i in range(a_i + 1, len(ent_segs)):
            name_b, segs_b = ent_segs[b_i]
            found = False
            for sa in segs_a:
                for sb in segs_b:
                    hit = _seg_proper_intersect(sa[0], sa[1], sb[0], sb[1])
                    if hit is not None:
                        intersections.append({"entity_a": name_a, "entity_b": name_b, "point_mm": list(hit)})
                        found = True
                        break
                if found:
                    break

    ok = (len(degenerate) == 0) and (len(intersections) == 0) and (not require_closed or len(open_gaps) == 0)
    return SketchPreflightResult(
        ok=ok,
        welded_count=welded_count,
        max_welded_gap_mm=round(max_welded_gap, 6),
        open_gaps=open_gaps,
        self_intersections=intersections,
        degenerate_entities=degenerate,
        warnings=warnings,
        entities=ents,
    )


def _line_line_intersect(p1: Point2D, p2: Point2D, p3: Point2D, p4: Point2D) -> Point2D | None:
    d1 = (p2[0] - p1[0], p2[1] - p1[1])
    d2 = (p4[0] - p3[0], p4[1] - p3[1])
    cross = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(cross) < 1e-10:
        return None
    r = (p3[0] - p1[0], p3[1] - p1[1])
    t = (r[0] * d2[1] - r[1] * d2[0]) / cross
    return (p1[0] + t * d1[0], p1[1] + t * d1[1])


def offset_sketch_chain(
    entities: list[dict[str, Any]],
    distance_mm: float,
    *,
    side: Literal["left", "right"] = "left",
    cap_ends: bool = False,
) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Deterministic 2D parallel offset for ordered line/arc chains with concave fillet collapse."""
    if distance_mm <= 0.0:
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            "offset_sketch_chain requires distance_mm > 0.",
            stage="sketch_preflight",
        )
    if not entities:
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            "offset_sketch_chain requires at least one line or arc entity.",
            stage="sketch_preflight",
        )

    sign = 1.0 if side == "left" else -1.0
    collapsed_arcs: list[str] = []
    offset_elems: list[dict[str, Any]] = []

    for idx, ent in enumerate(entities):
        et = str(ent.get("type", "")).lower()
        name = str(ent.get("name") or f"seg_{idx + 1}")
        if et == "line":
            a = (float(ent["start"][0]), float(ent["start"][1]))
            b = (float(ent["end"][0]), float(ent["end"][1]))
            ln = _dist(a, b)
            if ln <= MIN_SEGMENT_LEN_MM:
                continue
            tx, ty = (b[0] - a[0]) / ln, (b[1] - a[1]) / ln
            nx, ny = -ty * sign, tx * sign
            offset_elems.append(
                {
                    "type": "line",
                    "name": f"{name}_off",
                    "start": [round(a[0] + nx * distance_mm, 6), round(a[1] + ny * distance_mm, 6)],
                    "end": [round(b[0] + nx * distance_mm, 6), round(b[1] + ny * distance_mm, 6)],
                }
            )
        elif et == "arc":
            cx, cy = float(ent["center"][0]), float(ent["center"][1])
            r = float(ent["radius"])
            sa, ea = float(ent["start_angle"]), float(ent["end_angle"])
            d = 1 if int(ent.get("dir", 1)) >= 0 else -1
            # For CCW arc (d=+1), left side is inward (shrinks radius); right side expands radius.
            delta_r = -distance_mm if (d * sign > 0) else distance_mm
            new_r = r + delta_r
            if new_r <= 1e-4:
                collapsed_arcs.append(name)
                continue
            offset_elems.append(
                {
                    "type": "arc",
                    "name": f"{name}_off",
                    "center": [round(cx, 6), round(cy, 6)],
                    "radius": round(new_r, 6),
                    "start_angle": round(sa, 6),
                    "end_angle": round(ea, 6),
                    "dir": d,
                }
            )

    if not offset_elems:
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            f"All chain entities collapsed under offset distance {distance_mm}mm.",
            stage="sketch_preflight",
        )

    # Check if source chain is closed
    first_ep = _entity_endpoints(entities[0])
    last_ep = _entity_endpoints(entities[-1])
    is_closed = bool(first_ep and last_ep and _dist(first_ep[0], last_ep[1]) <= 0.05)

    # Trim / extend consecutive offset lines at their exact corner intersections
    n_off = len(offset_elems)
    pair_count = n_off if (is_closed and n_off >= 2) else max(0, n_off - 1)
    for i in range(pair_count):
        cur = offset_elems[i]
        nxt = offset_elems[(i + 1) % n_off]
        if cur["type"] == "line" and nxt["type"] == "line":
            p1 = (float(cur["start"][0]), float(cur["start"][1]))
            p2 = (float(cur["end"][0]), float(cur["end"][1]))
            p3 = (float(nxt["start"][0]), float(nxt["start"][1]))
            p4 = (float(nxt["end"][0]), float(nxt["end"][1]))
            corner = _line_line_intersect(p1, p2, p3, p4)
            if corner is not None and _dist(p2, corner) <= distance_mm * 8.0:
                pt = [round(corner[0], 6), round(corner[1], 6)]
                cur["end"] = list(pt)
                nxt["start"] = list(pt)

    result_entities: list[dict[str, Any]] = list(offset_elems)
    if cap_ends and not is_closed and first_ep is not None and last_ep is not None:
        off_first_ep = _entity_endpoints(offset_elems[0])
        off_last_ep = _entity_endpoints(offset_elems[-1])
        if off_first_ep is not None and off_last_ep is not None:
            # Build continuous closed wall loop: original -> end_cap -> reversed(offset) -> start_cap
            rev_off: list[dict[str, Any]] = []
            for elem in reversed(offset_elems):
                if elem["type"] == "line":
                    rev_off.append({**elem, "start": list(elem["end"]), "end": list(elem["start"])})
                elif elem["type"] == "arc":
                    rev_off.append(
                        {
                            **elem,
                            "start_angle": elem["end_angle"],
                            "end_angle": elem["start_angle"],
                            "dir": -int(elem["dir"]),
                        }
                    )
            result_entities = [
                *copy.deepcopy(entities),
                {
                    "type": "line",
                    "name": "offset_cap_end",
                    "start": [round(last_ep[1][0], 6), round(last_ep[1][1], 6)],
                    "end": [round(off_last_ep[1][0], 6), round(off_last_ep[1][1], 6)],
                },
                *rev_off,
                {
                    "type": "line",
                    "name": "offset_cap_start",
                    "start": [round(off_first_ep[0][0], 6), round(off_first_ep[0][1], 6)],
                    "end": [round(first_ep[0][0], 6), round(first_ep[0][1], 6)],
                },
            ]

    receipt = {
        "distance_mm": distance_mm,
        "side": side,
        "closed_source": is_closed,
        "capped": bool(cap_ends and not is_closed),
        "collapsed_arcs": collapsed_arcs,
        "output_count": len(result_entities),
    }
    return result_entities, receipt
