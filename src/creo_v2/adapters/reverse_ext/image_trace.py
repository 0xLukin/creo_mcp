"""CPU-only orthographic cutting-mat rectification, parallax-free caliper tracing, and keyframe extraction.

Fine-grained lazy loading: cv2 / numpy / PIL are NEVER imported at module import time.
Missing optional dependencies raise CreoV2Error(ErrorCode.CAPABILITY_UNAVAILABLE) with exact pip install hints.
"""

from __future__ import annotations

import importlib
import math
import shutil
import subprocess
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.reverse import KeyframeHint

MAX_MEDIA_BYTES = 512 * 1024 * 1024  # 512 MB hard limit
_VISION_INSTALL_HINT = 'pip install opencv-python-headless pillow numpy  # 或 pip install -e ".[re]"'


@dataclass(frozen=True)
class VisionDeps:
    cv2: Any
    np: Any
    pil_image: Any


@dataclass(frozen=True)
class MatGridMetrics:
    tilt_deg: float
    grid_spacing_px: float | None
    corners_px: list[tuple[float, float]] | None
    horiz_line_count: int
    vert_line_count: int


@dataclass(frozen=True)
class ExtractedKeyframe:
    path: str
    timestamp_s: float
    sharpness: float
    tilt_deg: float
    part_id: str | None = None
    view: str | None = None


@dataclass
class TraceResult:
    sketch_yaml: str
    entities: list[dict[str, Any]]
    fitted_bbox_mm: tuple[float, float]
    bbox_error_mm: tuple[float, float] | None
    uncalibrated_bbox_mm: tuple[float, float] | None
    parallax_correction_pct: tuple[float, float] | None
    perspective_tilt_deg: float
    rectified: bool
    scale_source: str
    entity_counts: dict[str, int] = field(default_factory=dict)
    holes: list[dict[str, Any]] = field(default_factory=list)
    creo_ops: list[dict[str, Any]] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)


def _err(msg: str, fix_hint: str | None = None) -> CreoV2Error:
    return CreoV2Error(ErrorCode.VALIDATION_ERROR, msg, stage="reverse", fix_hint=fix_hint)


def _require_vision_deps() -> VisionDeps:
    """Lazily import cv2, numpy, and Pillow; raise CAPABILITY_UNAVAILABLE if any is missing."""
    missing: list[str] = []
    mods: dict[str, Any] = {}
    for label, mod_name in (("opencv-python-headless", "cv2"), ("numpy", "numpy"), ("pillow", "PIL.Image")):
        try:
            mods[mod_name] = importlib.import_module(mod_name)
        except Exception:
            missing.append(label)
    if missing:
        raise CreoV2Error(ErrorCode.CAPABILITY_UNAVAILABLE, f"缺少无 CUDA 图像逆向可选依赖: {', '.join(missing)}。", stage="reverse", fix_hint=_VISION_INSTALL_HINT)
    return VisionDeps(cv2=mods["cv2"], np=mods["numpy"], pil_image=mods["PIL.Image"])


def _read_image_bgr(deps: VisionDeps, path: Path) -> Any:
    if not path.is_file():
        raise _err(f"图像文件不存在: {path}", "检查 image_path 路径是否正确。")
    arr = deps.np.frombuffer(path.read_bytes(), dtype=deps.np.uint8)
    img = deps.cv2.imdecode(arr, deps.cv2.IMREAD_COLOR)
    if img is None:
        raise _err(f"无法解码图像文件: {path}", "请提供有效的 PNG / JPG 图像。")
    return img


def _write_image_png(deps: VisionDeps, path: Path, img_bgr: Any) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    ok, buf = deps.cv2.imencode(".png", img_bgr)
    if not ok:
        raise _err(f"无法编码关键帧图像到 {path}")
    path.write_bytes(buf.tobytes())
    return path


def _order_quad_corners(pts: list[tuple[float, float]]) -> list[tuple[float, float]]:
    if len(pts) != 4:
        raise _err(f"mat_corners_px 必须包含 4 个角点，当前为 {len(pts)}。")
    by_sum = sorted(pts, key=lambda p: p[0] + p[1])
    tl, br = by_sum[0], by_sum[-1]
    rem = [p for p in pts if p != tl and p != br]
    if len(rem) != 2:
        by_y = sorted(pts, key=lambda p: (p[1], p[0]))
        return [*sorted(by_y[:2]), *sorted(by_y[2:], reverse=True)]
    by_diff = sorted(rem, key=lambda p: p[1] - p[0])
    return [tl, by_diff[0], br, by_diff[1]]


def _intersect_lines(
    l1: tuple[float, float, float, float],
    l2: tuple[float, float, float, float],
) -> tuple[float, float] | None:
    x1, y1, x2, y2 = l1
    x3, y3, x4, y4 = l2
    denom = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
    if abs(denom) < 1e-6:
        return None
    d1, d2 = x1 * y2 - y1 * x2, x3 * y4 - y3 * x4
    return ((d1 * (x3 - x4) - (x1 - x2) * d2) / denom, (d1 * (y3 - y4) - (y1 - y2) * d2) / denom)


def _estimate_spacing(positions: list[float]) -> float | None:
    if not positions:
        return None
    ordered = sorted(positions)
    clusters: list[list[float]] = [[ordered[0]]]
    for val in ordered[1:]:
        if val - clusters[-1][-1] <= 6.0:
            clusters[-1].append(val)
        else:
            clusters.append([val])
    centers = [sum(c) / len(c) for c in clusters]
    if len(centers) < 3:
        return None
    diffs = sorted(b - a for a, b in zip(centers, centers[1:], strict=False) if (b - a) >= 10.0)
    if not diffs:
        return None
    med = diffs[len(diffs) // 2]
    inliers = [d for d in diffs if 0.7 * med <= d <= 1.35 * med]
    return sum(inliers) / len(inliers) if inliers else med


def estimate_mat_grid_and_tilt(deps: VisionDeps, img_bgr: Any) -> MatGridMetrics:
    """Detect cutting-mat grid lines, perspective tilt angle (deg), grid spacing, and outer quad."""
    cv2, np = deps.cv2, deps.np
    h, w = int(img_bgr.shape[0]), int(img_bgr.shape[1])
    edges = cv2.Canny(cv2.GaussianBlur(cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY), (3, 3), 0), 35, 110)
    min_len = max(24, int(min(h, w) * 0.14))
    raw_lines = cv2.HoughLinesP(edges, 1.0, math.pi / 180.0, max(35, int(min(h, w) * 0.08)), minLineLength=min_len, maxLineGap=max(10, int(min(h, w) * 0.025)))
    if raw_lines is None or len(raw_lines) == 0:
        return MatGridMetrics(90.0, None, None, 0, 0)

    horiz: list[tuple[float, float, float, float, float, float]] = []
    vert: list[tuple[float, float, float, float, float, float]] = []
    for seg in raw_lines.reshape(-1, 4):
        x1, y1, x2, y2 = float(seg[0]), float(seg[1]), float(seg[2]), float(seg[3])
        dx, dy = x2 - x1, y2 - y1
        if math.hypot(dx, dy) < min_len:
            continue
        if dx < 0 or (dx == 0 and dy < 0):
            x1, y1, x2, y2, dx, dy = x2, y2, x1, y1, -dx, -dy
        ang = math.degrees(math.atan2(dy, dx))
        if abs(ang) <= 32.0:
            horiz.append((x1, y1, x2, y2, ang, 0.5 * (y1 + y2)))
        elif abs(abs(ang) - 90.0) <= 32.0:
            v_dev = ang - 90.0 if ang >= 0.0 else ang + 90.0
            vert.append((x1, y1, x2, y2, v_dev, 0.5 * (x1 + x2)))

    if len(horiz) < 2 or len(vert) < 2:
        return MatGridMetrics(45.0, None, None, len(horiz), len(vert))

    non_ortho = abs(float(np.median([i[4] for i in horiz])) - float(np.median([i[4] for i in vert])))
    top_h = [i[4] for i in horiz if i[5] < h * 0.45]
    bot_h = [i[4] for i in horiz if i[5] > h * 0.55]
    conv_h = abs(float(np.median(top_h)) - float(np.median(bot_h))) if (top_h and bot_h) else 0.0
    left_v = [i[4] for i in vert if i[5] < w * 0.45]
    right_v = [i[4] for i in vert if i[5] > w * 0.55]
    conv_v = abs(float(np.median(left_v)) - float(np.median(right_v))) if (left_v and right_v) else 0.0
    tilt_deg = max(non_ortho, 1.8 * max(conv_h, conv_v))

    spacings = [s for s in (_estimate_spacing([i[5] for i in vert]), _estimate_spacing([i[5] for i in horiz])) if s]
    grid_spacing = sum(spacings) / len(spacings) if spacings else None

    corners: list[tuple[float, float]] | None = None
    tl = _intersect_lines(min(horiz, key=lambda i: i[5])[:4], min(vert, key=lambda i: i[5])[:4])
    tr = _intersect_lines(min(horiz, key=lambda i: i[5])[:4], max(vert, key=lambda i: i[5])[:4])
    br = _intersect_lines(max(horiz, key=lambda i: i[5])[:4], max(vert, key=lambda i: i[5])[:4])
    bl = _intersect_lines(max(horiz, key=lambda i: i[5])[:4], min(vert, key=lambda i: i[5])[:4])
    if tl and tr and br and bl:
        cand = [tl, tr, br, bl]
        in_b = all(-0.25 * w <= p[0] <= 1.25 * w and -0.25 * h <= p[1] <= 1.25 * h for p in cand)
        if in_b and float(cv2.contourArea(np.array(cand, dtype=np.float32))) >= 0.2 * float(w * h):
            corners = _order_quad_corners(cand)

    return MatGridMetrics(round(tilt_deg, 3), grid_spacing, corners, len(horiz), len(vert))


def _rectify_with_corners(
    deps: VisionDeps,
    img_bgr: Any,
    corners_px: list[tuple[float, float]],
    mat_size_mm: tuple[float, float] | None = None,
) -> tuple[Any, float | None]:
    cv2, np = deps.cv2, deps.np
    tl, tr, br, bl = _order_quad_corners(corners_px)
    out_w = max(64, int(round(max(math.hypot(tr[0] - tl[0], tr[1] - tl[1]), math.hypot(br[0] - bl[0], br[1] - bl[1])))))
    out_h = max(64, int(round(max(math.hypot(bl[0] - tl[0], bl[1] - tl[1]), math.hypot(br[0] - tr[0], br[1] - tr[1])))))
    px_per_mm: float | None = None
    if mat_size_mm is not None and mat_size_mm[0] > 0 and mat_size_mm[1] > 0:
        px_per_mm = max(out_w / mat_size_mm[0], out_h / mat_size_mm[1])
        out_w = max(64, int(round(mat_size_mm[0] * px_per_mm)))
        out_h = max(64, int(round(mat_size_mm[1] * px_per_mm)))

    src = np.array([tl, tr, br, bl], dtype=np.float32)
    dst = np.array(
        [[0.0, 0.0], [float(out_w - 1), 0.0], [float(out_w - 1), float(out_h - 1)], [0.0, float(out_h - 1)]],
        dtype=np.float32,
    )
    warped = cv2.warpPerspective(
        img_bgr, cv2.getPerspectiveTransform(src, dst), (out_w, out_h),
        flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE,
    )
    return warped, px_per_mm


def _extract_contours_with_holes_px(deps: VisionDeps, img_bgr: Any) -> tuple[Any, list[Any]]:
    """Extract primary outer part contour and direct inner hole contours via RETR_CCOMP."""
    cv2, np = deps.cv2, deps.np
    h, w = int(img_bgr.shape[0]), int(img_bgr.shape[1])
    lab = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
    b = max(6, int(min(h, w) * 0.05))
    border = np.concatenate(
        [lab[:b, :, :].reshape(-1, 3), lab[-b:, :, :].reshape(-1, 3), lab[:, :b, :].reshape(-1, 3), lab[:, -b:, :].reshape(-1, 3)],
        axis=0,
    )
    dist_u8 = np.clip(np.linalg.norm(lab - np.median(border, axis=0), axis=2) * 2.5, 0, 255).astype(np.uint8)
    # 5x5 median blur cleanly suppresses 1-2px cutting-mat grid lines while preserving part edges
    filtered = cv2.medianBlur(dist_u8, 5)
    otsu_t, _ = cv2.threshold(filtered, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    mask = (filtered >= max(24.0, float(otsu_t))).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))

    contours, hierarchy = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    img_area = float(h * w)
    hier = hierarchy[0] if (hierarchy is not None and len(hierarchy) > 0) else None
    candidates: list[tuple[float, int, Any]] = []
    for idx, cnt in enumerate(contours):
        if hier is not None and int(hier[idx][3]) != -1:
            continue  # Skip inner holes when choosing primary outer silhouette
        area = float(cv2.contourArea(cnt))
        _, _, bw, bh = cv2.boundingRect(cnt)
        if area >= max(50.0, img_area * 0.002) and not (bw >= w * 0.96 and bh >= h * 0.96):
            candidates.append((area, idx, cnt))
    if not candidates:
        raise _err("未检测到有效零件前景轮廓。", "确保零件与垫板存在明显色差且居中放置。")
    candidates.sort(key=lambda item: item[0], reverse=True)
    outer_area, outer_idx, outer_cnt = candidates[0]

    holes: list[Any] = []
    if hier is not None:
        min_hole_area = max(18.0, outer_area * 0.0015)
        for idx, cnt in enumerate(contours):
            if int(hier[idx][3]) == outer_idx:
                h_area = float(cv2.contourArea(cnt))
                if min_hole_area <= h_area < outer_area * 0.85:
                    holes.append(cnt)
        holes.sort(key=lambda c: float(cv2.contourArea(c)), reverse=True)
    return outer_cnt, holes


def _extract_primary_contour_px(deps: VisionDeps, img_bgr: Any) -> Any:
    outer_cnt, _ = _extract_contours_with_holes_px(deps, img_bgr)
    return outer_cnt


def _fit_circle_kasa(deps: VisionDeps, pts: list[tuple[float, float]]) -> tuple[float, float, float, float] | None:
    np = deps.np
    if len(pts) < 5:
        return None
    arr = np.asarray(pts, dtype=np.float64)
    xs, ys = arr[:, 0], arr[:, 1]
    sol, _, _, _ = np.linalg.lstsq(np.column_stack([2.0 * xs, 2.0 * ys, np.ones_like(xs)]), xs * xs + ys * ys, rcond=None)
    cx, cy, c_val = float(sol[0]), float(sol[1]), float(sol[2])
    r_sq = cx * cx + cy * cy + c_val
    if r_sq <= 1e-6:
        return None
    r = math.sqrt(r_sq)
    if not (0.25 <= r <= 500.0):
        return None
    return (cx, cy, r, float(np.max(np.abs(np.hypot(xs - cx, ys - cy) - r))))


def _point_line_max_dist(pts: list[tuple[float, float]], p0: tuple[float, float], p1: tuple[float, float]) -> float:
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    length = math.hypot(dx, dy)
    if length < 1e-9:
        return 0.0
    return max(abs(dy * x - dx * y + p1[0] * p0[1] - p1[1] * p0[0]) / length for x, y in pts)


def _check_arc_sweep(pts: list[tuple[float, float]], cx: float, cy: float) -> tuple[bool, bool] | None:
    angles = [math.atan2(y - cy, x - cx) for x, y in pts]
    deltas: list[float] = []
    for a0, a1 in zip(angles, angles[1:], strict=False):
        da = (a1 - a0 + math.pi) % (2.0 * math.pi) - math.pi
        deltas.append(da)
    total = sum(deltas)
    if not (12.0 <= abs(math.degrees(total)) <= 185.0):
        return None
    ccw = total > 0.0
    wrong = sum(abs(d) for d in deltas if (d < -0.05 if ccw else d > 0.05))
    if wrong > abs(total) * 0.15:
        return None
    a_s, a_m, a_e = angles[0], angles[len(angles) // 2], angles[-1]
    span = ((a_e - a_s) if ccw else (a_s - a_e)) % (2.0 * math.pi)
    mid_rel = ((a_m - a_s) if ccw else (a_s - a_m)) % (2.0 * math.pi)
    if span > math.radians(190.0) or not (0.0 <= mid_rel <= span + 0.15):
        return None
    return (True, ccw)


def _compute_entities_bbox(entities: list[dict[str, Any]]) -> tuple[float, float]:
    xs: list[float] = []
    ys: list[float] = []
    for ent in entities:
        et = ent["type"]
        if et == "line":
            xs.extend([float(ent["start"][0]), float(ent["end"][0])])
            ys.extend([float(ent["start"][1]), float(ent["end"][1])])
        elif et == "spline":
            for pt in ent["points"]:
                xs.append(float(pt[0]))
                ys.append(float(pt[1]))
        elif et == "arc":
            sx, sy = float(ent["start"][0]), float(ent["start"][1])
            ex, ey = float(ent["end"][0]), float(ent["end"][1])
            cx, cy, r, ccw = float(ent["center"][0]), float(ent["center"][1]), float(ent["radius_mm"]), bool(ent["ccw"])
            xs.extend([sx, ex])
            ys.extend([sy, ey])
            a_s, a_e = math.atan2(sy - cy, sx - cx), math.atan2(ey - cy, ex - cx)
            for card in (0.0, math.pi / 2.0, math.pi, -math.pi / 2.0):
                span = ((a_e - a_s) if ccw else (a_s - a_e)) % (2.0 * math.pi)
                rel = ((card - a_s) if ccw else (a_s - card)) % (2.0 * math.pi)
                if 0.0 <= rel <= span:
                    xs.append(cx + r * math.cos(card))
                    ys.append(cy + r * math.sin(card))
    return (round(max(xs) - min(xs), 4), round(max(ys) - min(ys), 4)) if (xs and ys) else (0.0, 0.0)


def _fit_contour_entities(
    deps: VisionDeps,
    pts_mm: list[tuple[float, float]],
    *,
    fit_tol_mm: float = 0.08,
) -> list[dict[str, Any]]:
    cv2, np = deps.cv2, deps.np
    arr = np.asarray(pts_mm, dtype=np.float32).reshape(-1, 1, 2)
    perim = float(cv2.arcLength(arr, True))
    approx = cv2.approxPolyDP(arr, max(0.03, min(fit_tol_mm * 0.75, perim * 0.0009)), True).reshape(-1, 2)
    poly_pts = [(float(p[0]), float(p[1])) for p in approx]
    if len(poly_pts) < 3:
        return [{"type": "spline", "points": [[round(p[0], 3), round(p[1], 3)] for p in pts_mm[:: max(1, len(pts_mm) // 16)]]}]

    arr_orig = np.asarray(pts_mm, dtype=np.float64)
    raw_w = float(np.max(arr_orig[:, 0]) - np.min(arr_orig[:, 0]))
    raw_h = float(np.max(arr_orig[:, 1]) - np.min(arr_orig[:, 1]))
    v_idx = [int(np.argmin((arr_orig[:, 0] - vx) ** 2 + (arr_orig[:, 1] - vy) ** 2)) for vx, vy in poly_pts]

    m = len(poly_pts)
    min_line = max(3.0, perim * 0.04)
    edges: list[tuple[bool, int, int, list[tuple[float, float]]]] = []
    for i in range(m):
        i0, i1 = v_idx[i], v_idx[(i + 1) % m]
        sub = pts_mm[i0 : i1 + 1] if i1 >= i0 else (pts_mm[i0:] + pts_mm[: i1 + 1])
        if len(sub) < 2:
            sub = [poly_pts[i], poly_pts[(i + 1) % m]]
        p0, p1 = poly_pts[i], poly_pts[(i + 1) % m]
        is_line = math.hypot(p1[0] - p0[0], p1[1] - p0[1]) >= min_line and _point_line_max_dist(sub, p0, p1) <= fit_tol_mm * 0.85
        edges.append((is_line, i, (i + 1) % m, sub))

    grouped: list[tuple[str, tuple[float, float], tuple[float, float], list[tuple[float, float]]]] = []
    idx = 0
    while idx < m:
        is_l, v0, v1, sub = edges[idx]
        if is_l:
            grouped.append(("line", poly_pts[v0], poly_pts[v1], sub))
            idx += 1
        else:
            s_pt, e_pt, c_pts = poly_pts[v0], poly_pts[v1], list(sub)
            idx += 1
            while idx < m and not edges[idx][0]:
                c_pts.extend(edges[idx][3][1:])
                e_pt = poly_pts[edges[idx][2]]
                idx += 1
            grouped.append(("curve", s_pt, e_pt, c_pts))
    if len(grouped) >= 2 and grouped[0][0] == "curve" and grouped[-1][0] == "curve":
        first, last = grouped.pop(0), grouped.pop()
        grouped.append(("curve", last[1], first[2], list(last[3]) + list(first[3][1:])))

    entities: list[dict[str, Any]] = []
    for kind, p_s, p_e, sub_pts in grouped:
        if kind == "line":
            entities.append({"type": "line", "start": [round(p_s[0], 3), round(p_s[1], 3)], "end": [round(p_e[0], 3), round(p_e[1], 3)]})
            continue
        circle = _fit_circle_kasa(deps, sub_pts)
        if circle is not None:
            cx, cy, r, max_err = circle
            arc_tol = max(fit_tol_mm * 1.5, r * 0.04)
            end_err = max(abs(math.hypot(p_s[0] - cx, p_s[1] - cy) - r), abs(math.hypot(p_e[0] - cx, p_e[1] - cy) - r))
            sweep = _check_arc_sweep(sub_pts, cx, cy)
            if max_err <= arc_tol and end_err <= arc_tol and sweep is not None:
                a_s_deg = round(math.degrees(math.atan2(p_s[1] - cy, p_s[0] - cx)), 4)
                a_e_deg = round(math.degrees(math.atan2(p_e[1] - cy, p_e[0] - cx)), 4)
                cand: dict[str, Any] = {
                    "type": "arc",
                    "start": [round(p_s[0], 3), round(p_s[1], 3)],
                    "end": [round(p_e[0], 3), round(p_e[1], 3)],
                    "center": [round(cx, 3), round(cy, 3)],
                    "radius": round(r, 3),
                    "radius_mm": round(r, 3),
                    "start_angle": a_s_deg,
                    "end_angle": a_e_deg,
                    "dir": 1 if sweep[1] else -1,
                    "ccw": sweep[1],
                }
                aw, ah = _compute_entities_bbox([cand])
                if aw <= raw_w + 0.08 and ah <= raw_h + 0.08:
                    entities.append(cand)
                    continue
        if math.hypot(p_e[0] - p_s[0], p_e[1] - p_s[1]) > 1e-3 and _point_line_max_dist(sub_pts, p_s, p_e) <= fit_tol_mm * 1.1:
            entities.append({"type": "line", "start": [round(p_s[0], 3), round(p_s[1], 3)], "end": [round(p_e[0], 3), round(p_e[1], 3)]})
        else:
            step = max(1, len(sub_pts) // 14)
            keep_idx = set(range(0, len(sub_pts), step)) | {
                0, len(sub_pts) - 1,
                min(range(len(sub_pts)), key=lambda k: sub_pts[k][0]),
                max(range(len(sub_pts)), key=lambda k: sub_pts[k][0]),
                min(range(len(sub_pts)), key=lambda k: sub_pts[k][1]),
                max(range(len(sub_pts)), key=lambda k: sub_pts[k][1]),
            }
            sampled = [sub_pts[k] for k in sorted(keep_idx)]
            entities.append({"type": "spline", "points": [[round(p[0], 3), round(p[1], 3)] for p in sampled]})

    # Merge nearly collinear adjacent lines & enforce strict closed-chain endpoint continuity
    merged: list[dict[str, Any]] = []
    for ent in entities:
        if merged and merged[-1]["type"] == "line" and ent["type"] == "line":
            p = merged[-1]
            v1x, v1y = p["end"][0] - p["start"][0], p["end"][1] - p["start"][1]
            v2x, v2y = ent["end"][0] - ent["start"][0], ent["end"][1] - ent["start"][1]
            n1, n2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
            if n1 > 1e-6 and n2 > 1e-6 and math.degrees(math.acos(max(-1.0, min(1.0, (v1x * v2x + v1y * v2y) / (n1 * n2))))) < 1.5:
                p["end"] = ent["end"]
                continue
        merged.append(ent)
    for i, cur in enumerate(merged):
        nxt = merged[(i + 1) % len(merged)]
        end_pt = cur["points"][-1] if cur["type"] == "spline" else cur["end"]
        if nxt["type"] == "spline":
            nxt["points"][0] = list(end_pt)
        else:
            nxt["start"] = list(end_pt)
            if nxt["type"] == "arc":
                cx_n, cy_n = float(nxt["center"][0]), float(nxt["center"][1])
                nxt["start_angle"] = round(math.degrees(math.atan2(float(end_pt[1]) - cy_n, float(end_pt[0]) - cx_n)), 4)
        cur["name"] = f"e_{cur['type']}_{i + 1}"
    return merged


def _fit_hole_entities(
    deps: VisionDeps, pts_mm: list[tuple[float, float]], *, hole_idx: int, fit_tol_mm: float
) -> list[dict[str, Any]]:
    circle = _fit_circle_kasa(deps, pts_mm)
    if circle is not None:
        cx, cy, r, max_err = circle
        if max_err <= max(fit_tol_mm * 1.6, r * 0.05):
            return [{
                "type": "circle",
                "name": f"hole{hole_idx}_circle",
                "center": [round(cx, 3), round(cy, 3)],
                "radius": round(r, 3),
                "radius_mm": round(r, 3),
            }]
    ents = _fit_contour_entities(deps, pts_mm, fit_tol_mm=fit_tol_mm)
    for j, ent in enumerate(ents):
        ent["name"] = f"hole{hole_idx}_{ent['type']}_{j + 1}"
    return ents


def trace_orthographic_image(
    image_path: str | Path, *, caliper_bbox_mm: tuple[float, float] | None = None,
    grid_spacing_mm: float = 10.0, mat_corners_px: list[tuple[float, float]] | None = None,
    mat_size_mm: tuple[float, float] | None = None, scale_px_per_mm: float | None = None,
    part_id: str | None = None, origin: str = "center", fit_tol_mm: float = 0.08,
) -> TraceResult:
    """Rectify an orthographic cutting-mat photo, anchor X/Y scale to caliper_bbox_mm, and fit YAML sketch."""
    deps = _require_vision_deps()
    if origin not in ("center", "bottom_left"):
        raise _err(f"origin 仅支持 'center' 或 'bottom_left'，当前为 {origin!r}。")
    if caliper_bbox_mm is not None and (caliper_bbox_mm[0] <= 0.1 or caliper_bbox_mm[1] <= 0.1):
        raise _err(f"caliper_bbox_mm 必须为正毫米宽高，当前为 {caliper_bbox_mm}。")

    img_bgr = _read_image_bgr(deps, Path(image_path))
    grid = estimate_mat_grid_and_tilt(deps, img_bgr)
    work_bgr, rectified, rect_ppm = img_bgr, False, None
    if mat_corners_px is not None:
        work_bgr, rect_ppm = _rectify_with_corners(deps, img_bgr, mat_corners_px, mat_size_mm)
        rectified = True
    elif grid.corners_px is not None and grid.tilt_deg >= 0.8:
        work_bgr, _ = _rectify_with_corners(deps, img_bgr, grid.corners_px, mat_size_mm)
        rectified = True
        grid = estimate_mat_grid_and_tilt(deps, work_bgr)

    outer_cnt, hole_cnts = _extract_contours_with_holes_px(deps, work_bgr)
    pts_px = outer_cnt.reshape(-1, 2).astype(deps.np.float64)
    x_min, x_max = float(deps.np.min(pts_px[:, 0])), float(deps.np.max(pts_px[:, 0]))
    y_min, y_max = float(deps.np.min(pts_px[:, 1])), float(deps.np.max(pts_px[:, 1]))
    w_px, h_px = x_max - x_min, y_max - y_min

    base_ppm = scale_px_per_mm or rect_ppm or (grid.grid_spacing_px / grid_spacing_mm if grid.grid_spacing_px and grid_spacing_mm > 0 else None)
    uncal_bbox = (round(w_px / base_ppm, 3), round(h_px / base_ppm, 3)) if (base_ppm and base_ppm > 0) else None
    warnings: list[str] = []
    parallax_pct: tuple[float, float] | None = None

    if caliper_bbox_mm is not None:
        sx, sy = caliper_bbox_mm[0] / w_px, caliper_bbox_mm[1] / h_px
        scale_src = "caliper_bbox_mm"
        if uncal_bbox is not None:
            parallax_pct = (
                round((uncal_bbox[0] - caliper_bbox_mm[0]) / caliper_bbox_mm[0] * 100.0, 2),
                round((uncal_bbox[1] - caliper_bbox_mm[1]) / caliper_bbox_mm[1] * 100.0, 2),
            )
    elif base_ppm is not None and base_ppm > 0:
        sx = sy = 1.0 / base_ppm
        scale_src = "cutting_mat_grid"
        warnings.append("未提供 caliper_bbox_mm，较高零件可能存在 10%~15% 高度视差放大。")
    else:
        raise _err("无法确定毫米比例尺：请传入 caliper_bbox_mm 或提供清晰方格垫板照片。")

    cx_px, cy_px = 0.5 * (x_min + x_max), 0.5 * (y_min + y_max)

    def _to_mm(arr_px: Any) -> list[tuple[float, float]]:
        return (
            [((float(px) - cx_px) * sx, (cy_px - float(py)) * sy) for px, py in arr_px]
            if origin == "center"
            else [((float(px) - x_min) * sx, (y_max - float(py)) * sy) for px, py in arr_px]
        )

    pts_mm = _to_mm(pts_px)
    entities = _fit_contour_entities(deps, pts_mm, fit_tol_mm=fit_tol_mm)
    fw, fh = _compute_entities_bbox(entities)
    bbox_err = (round(abs(fw - caliper_bbox_mm[0]), 4), round(abs(fh - caliper_bbox_mm[1]), 4)) if caliper_bbox_mm else None

    holes_out: list[dict[str, Any]] = []
    all_sketch_entities: list[dict[str, Any]] = list(entities)
    for h_idx, h_cnt in enumerate(hole_cnts, start=1):
        h_mm = _to_mm(h_cnt.reshape(-1, 2).astype(deps.np.float64))
        h_ents = _fit_hole_entities(deps, h_mm, hole_idx=h_idx, fit_tol_mm=fit_tol_mm)
        holes_out.append({"role": "inner_hole", "closed": True, "entities": h_ents})
        all_sketch_entities.extend(h_ents)

    counts: dict[str, int] = {"line": 0, "arc": 0, "spline": 0}
    for ent in all_sketch_entities:
        counts[str(ent["type"])] = counts.get(str(ent["type"]), 0) + 1

    sk_label = f"{part_id or 'traced'}_profile"
    creo_ops: list[dict[str, Any]] = [
        {
            "op": "sketch",
            "label": sk_label,
            "plane": "XY",
            "offset": 0.0,
            "dimensioning": "coordinates",
            "entities": all_sketch_entities,
        }
    ]
    profile: dict[str, Any] = {
        "units": "mm", "origin": origin, "closed": True,
        "bbox_mm": [round(fw, 3), round(fh, 3)], "entities": entities, "creo_ops": creo_ops,
    }
    if holes_out:
        profile["holes"] = holes_out
    if part_id:
        profile["part_id"] = part_id
    sketch_yaml = yaml.safe_dump({"sketch_profile": profile}, sort_keys=False, allow_unicode=True)

    return TraceResult(
        sketch_yaml=sketch_yaml, entities=entities, fitted_bbox_mm=(round(fw, 3), round(fh, 3)),
        bbox_error_mm=bbox_err, uncalibrated_bbox_mm=uncal_bbox, parallax_correction_pct=parallax_pct,
        perspective_tilt_deg=grid.tilt_deg, rectified=rectified, scale_source=scale_src,
        entity_counts=counts, holes=holes_out, creo_ops=creo_ops, warnings=warnings,
    )


def _laplacian_sharpness(deps: VisionDeps, img_bgr: Any) -> float:
    return float(deps.cv2.Laplacian(deps.cv2.cvtColor(img_bgr, deps.cv2.COLOR_BGR2GRAY), deps.cv2.CV_64F).var())


def extract_ortho_keyframes(
    video_path: str | Path, output_dir: str | Path, *, keyframe_hints: list[KeyframeHint] | None = None,
    max_frames: int = 6, min_sharpness: float = 30.0, max_tilt_deg: float = 5.0, sample_budget: int = 120,
) -> list[ExtractedKeyframe]:
    """Extract sharp, low-tilt (<5 deg) orthogonal keyframes from an orbit/teardown video."""
    deps = _require_vision_deps()
    vpath = Path(video_path)
    if not vpath.is_file():
        raise _err(f"视频文件不存在: {vpath}")
    cap = deps.cv2.VideoCapture(str(vpath))
    if not cap.isOpened():
        raise _err(f"OpenCV 无法打开视频文件: {vpath}")

    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    selected: list[ExtractedKeyframe] = []
    try:
        fps = float(cap.get(deps.cv2.CAP_PROP_FPS) or 25.0)
        fps = 25.0 if (fps <= 0.1 or math.isnan(fps)) else fps
        total_frames = int(cap.get(deps.cv2.CAP_PROP_FRAME_COUNT) or 0)

        def _read_at(f_idx: int) -> Any | None:
            cap.set(deps.cv2.CAP_PROP_POS_FRAMES, float(max(0, min(total_frames - 1, f_idx))))
            ok, frm = cap.read()
            return frm if ok else None

        if total_frames > 0 and keyframe_hints:
            for hint in keyframe_hints[:max_frames]:
                c_f = int(round(hint.timestamp_s * fps))
                hw = max(2, int(round(1.5 * fps)))
                s_f, e_f = max(0, c_f - hw), min(total_frames - 1, c_f + hw)
                best: tuple[float, float, float, float, Any] | None = None
                for f_idx in range(s_f, e_f + 1, max(1, (e_f - s_f + 1) // 12)):
                    frm = _read_at(f_idx)
                    if frm is None:
                        continue
                    sharp, tilt = _laplacian_sharpness(deps, frm), estimate_mat_grid_and_tilt(deps, frm).tilt_deg
                    if tilt < max_tilt_deg and sharp >= min_sharpness:
                        score = sharp / (1.0 + tilt)
                        if best is None or score > best[0]:
                            best = (score, f_idx / fps, sharp, tilt, frm)
                if best is not None:
                    _, ts, sharp, tilt_v, b_frm = best
                    saved = _write_image_png(deps, out_root / f"{vpath.stem}_{hint.part_id}_{hint.view}_t{int(ts * 1000)}ms.png", b_frm)
                    selected.append(ExtractedKeyframe(str(saved), ts, sharp, tilt_v, hint.part_id, hint.view))
            if selected:
                return selected

        sampled: list[tuple[float, Any]] = []
        if total_frames > 0:
            for f_idx in range(0, total_frames, max(1, total_frames // max(1, sample_budget))):
                frm = _read_at(f_idx)
                if frm is not None:
                    sampled.append((f_idx / fps, frm))
        else:
            idx = 0
            while len(sampled) < sample_budget:
                ok, frm = cap.read()
                if not ok:
                    break
                sampled.append((idx / fps, frm))
                idx += 1

        scored: list[tuple[float, float, float, float, Any]] = []
        for ts, frm in sampled:
            sharp, tilt = _laplacian_sharpness(deps, frm), estimate_mat_grid_and_tilt(deps, frm).tilt_deg
            if tilt < max_tilt_deg and sharp >= min_sharpness:
                scored.append((sharp / (1.0 + tilt), ts, sharp, tilt, frm))
        scored.sort(key=lambda item: item[0], reverse=True)
        used_ts: list[float] = []
        for _, ts, sharp, tilt, frm in scored:
            if any(abs(ts - p) < 0.4 for p in used_ts):
                continue
            saved = _write_image_png(deps, out_root / f"{vpath.stem}_ortho_{len(selected) + 1}_t{int(ts * 1000)}ms.png", frm)
            selected.append(ExtractedKeyframe(str(saved), ts, sharp, tilt))
            used_ts.append(ts)
            if len(selected) >= max_frames:
                break
        selected.sort(key=lambda k: k.timestamp_s)
        return selected
    finally:
        cap.release()


def ensure_media_within_size_limit(
    media_path: Path, *, max_bytes: int = MAX_MEDIA_BYTES, temp_dir: Path | None = None
) -> Path:
    """Validate media size <= 512MB; optionally compress via local ffmpeg if available, else error cleanly."""
    size = media_path.stat().st_size
    if size <= max_bytes:
        return media_path
    ffmpeg_exe = shutil.which("ffmpeg")
    if not ffmpeg_exe or temp_dir is None:
        raise _err(f"媒体文件 {media_path.name} 体积 {size / (1024 * 1024):.1f}MB 超过 512MB 上限。", "请降至 1080p/15fps 或安装 ffmpeg。")
    temp_dir.mkdir(parents=True, exist_ok=True)
    out = temp_dir / f"{media_path.stem}_compressed.mp4"
    cmd = [ffmpeg_exe, "-y", "-i", str(media_path), "-vf", "scale=-2:'min(1080,ih)'", "-r", "15", "-c:v", "libx264", "-crf", "28", "-c:a", "aac", "-b:a", "96k", str(out)]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=180, check=False)
    if proc.returncode != 0 or not out.exists() or out.stat().st_size > max_bytes:
        raise _err(f"ffmpeg 压缩超限视频失败 (exit={proc.returncode})。", "请手动压缩至 1080p 15fps 以内。")
    return out
