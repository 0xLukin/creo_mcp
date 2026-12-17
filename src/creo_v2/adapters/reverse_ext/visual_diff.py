"""Pure-CPU quantitative visual diff & self-inspection engine (OpenCV + NumPy, zero CUDA).

Lazy-loads cv2 and numpy inside compute_visual_diff so importing reverse_ext stays lightweight.
"""

from __future__ import annotations

from collections.abc import Mapping
from pathlib import Path
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field

from creo_v2.domain.errors import CreoV2Error, ErrorCode

VisualVerdict = Literal["MATCH", "MINOR_DRIFT", "MAJOR_DRIFT"]
SIX_VIEW_ORDER: tuple[str, ...] = ("front", "back", "left", "right", "top", "bottom")


class VisualDiffResult(BaseModel):
    """Quantitative silhouette/edge comparison metrics between a reference photo and CAD render."""

    model_config = ConfigDict(extra="forbid")

    iou: float
    chamfer_px: float
    chamfer_norm_pct: float
    aspect_ratio_ref: float
    aspect_ratio_rendered: float
    aspect_ratio_diff_pct: float
    registration_shift_px: tuple[float, float]
    registration_scale: float
    quadrant_diff_pct: dict[str, float] = Field(default_factory=dict)
    overlay_path: str | None = None
    overlay_size_bytes: int = 0
    verdict: VisualVerdict
    suggestions: list[str] = Field(default_factory=list)


def _segment_foreground(img_bgr: Any, cv2: Any, np: Any) -> Any:
    """Segment foreground object silhouette robustly against uniform or softly shaded backgrounds."""
    h, w = img_bgr.shape[:2]
    border = max(2, min(h, w) // 25)
    corners = np.concatenate(
        [
            img_bgr[:border, :border].reshape(-1, 3),
            img_bgr[:border, w - border :].reshape(-1, 3),
            img_bgr[h - border :, :border].reshape(-1, 3),
            img_bgr[h - border :, w - border :].reshape(-1, 3),
        ],
        axis=0,
    )
    bg_color = np.median(corners, axis=0).astype(np.float32)
    diff = np.linalg.norm(img_bgr.astype(np.float32) - bg_color[None, None, :], axis=2)
    diff_u8 = np.clip(diff, 0.0, 255.0).astype(np.uint8)

    otsu_thr, _ = cv2.threshold(diff_u8, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    eff_thr = max(14.0, min(float(otsu_thr), 55.0))
    mask = (diff_u8 >= eff_thr).astype(np.uint8) * 255

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

    # Fallback: if mask is empty or fills whole image, use adaptive gray threshold
    ratio = float(np.count_nonzero(mask)) / float(max(1, h * w))
    if ratio < 0.005 or ratio > 0.98:
        gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
        bg_luma = float(np.median(gray[:border, :border]))
        mode = cv2.THRESH_BINARY_INV if bg_luma > 127.0 else cv2.THRESH_BINARY
        _, mask = cv2.threshold(gray, 0, 255, mode + cv2.THRESH_OTSU)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def _mask_bbox(mask: Any, np: Any) -> tuple[int, int, int, int]:
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        h, w = mask.shape[:2]
        return (0, 0, w, h)
    x0, x1 = int(xs.min()), int(xs.max()) + 1
    y0, y1 = int(ys.min()), int(ys.max()) + 1
    return (x0, y0, max(1, x1 - x0), max(1, y1 - y0))


def _align_rendered_mask(ref_mask: Any, ren_mask: Any, cv2: Any, np: Any) -> tuple[Any, tuple[float, float], float]:
    """Align rendered silhouette onto reference silhouette via bbox centering + multi-scale IoU search."""
    h, w = ref_mask.shape[:2]
    rx, ry, rw, rh = _mask_bbox(ref_mask, np)
    mx, my, mw, mh = _mask_bbox(ren_mask, np)
    ref_cx, ref_cy = rx + 0.5 * rw, ry + 0.5 * rh
    ren_cx, ren_cy = mx + 0.5 * mw, my + 0.5 * mh

    base_scale = min(rw / max(1.0, float(mw)), rh / max(1.0, float(mh)))
    base_scale = max(0.25, min(4.0, base_scale))

    best_iou = -1.0
    best_mask = ren_mask
    best_shift = (0.0, 0.0)
    best_scale = 1.0

    ref_bool = ref_mask > 0
    # Include unscaled (1.0) plus multi-scale neighborhood around bbox scale
    scale_candidates = sorted({1.0, round(base_scale * 0.94, 3), round(base_scale, 3), round(base_scale * 1.06, 3)})
    for sc in scale_candidates:
        for dx_off in (-4, 0, 4):
            for dy_off in (-4, 0, 4):
                tx = ref_cx - sc * ren_cx + dx_off
                ty = ref_cy - sc * ren_cy + dy_off
                mat = np.array([[sc, 0.0, tx], [0.0, sc, ty]], dtype=np.float32)
                warped = cv2.warpAffine(ren_mask, mat, (w, h), flags=cv2.INTER_NEAREST, borderValue=0)
                w_bool = warped > 0
                union = int(np.count_nonzero(ref_bool | w_bool))
                iou = float(np.count_nonzero(ref_bool & w_bool)) / float(union) if union > 0 else 0.0
                if iou > best_iou:
                    best_iou = iou
                    best_mask = warped
                    best_shift = (round(tx, 2), round(ty, 2))
                    best_scale = round(sc, 4)

    return best_mask, best_shift, best_scale


def compute_visual_diff(
    ref_img_path: str | Path,
    rendered_img_path: str | Path,
    out_overlay_path: str | Path | None = None,
    *,
    max_overlay_kb: int = 150,
) -> VisualDiffResult:
    """Compute foreground IoU, symmetric Chamfer edge error, quadrant drift, and red/green diff overlay."""
    import cv2
    import numpy as np

    p_ref = Path(ref_img_path)
    p_ren = Path(rendered_img_path)
    if not p_ref.is_file():
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Reference image not found: {p_ref}", stage="visual_diff")
    if not p_ren.is_file():
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Rendered image not found: {p_ren}", stage="visual_diff")

    ref_bgr = cv2.imdecode(np.fromfile(str(p_ref), dtype=np.uint8), cv2.IMREAD_COLOR)
    ren_bgr = cv2.imdecode(np.fromfile(str(p_ren), dtype=np.uint8), cv2.IMREAD_COLOR)
    if ref_bgr is None or ren_bgr is None:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Failed to decode reference or rendered image.", stage="visual_diff")

    # Normalize working resolution (max side 640px for fast <50ms CPU diff)
    h0, w0 = ref_bgr.shape[:2]
    scale_work = min(1.0, 640.0 / float(max(h0, w0)))
    tw, th = max(32, int(round(w0 * scale_work))), max(32, int(round(h0 * scale_work)))
    ref_work = cv2.resize(ref_bgr, (tw, th), interpolation=cv2.INTER_AREA)
    ren_work = cv2.resize(ren_bgr, (tw, th), interpolation=cv2.INTER_AREA)

    ref_mask = _segment_foreground(ref_work, cv2, np)
    ren_mask_raw = _segment_foreground(ren_work, cv2, np)

    _, _, rw, rh = _mask_bbox(ref_mask, np)
    _, _, mw, mh = _mask_bbox(ren_mask_raw, np)
    ar_ref = rw / max(1.0, float(rh))
    ar_ren = mw / max(1.0, float(mh))
    ar_diff_pct = abs(ar_ren - ar_ref) / max(1e-6, ar_ref) * 100.0

    ren_mask, shift_px, reg_scale = _align_rendered_mask(ref_mask, ren_mask_raw, cv2, np)

    ref_b = ref_mask > 0
    ren_b = ren_mask > 0
    inter = int(np.count_nonzero(ref_b & ren_b))
    union = int(np.count_nonzero(ref_b | ren_b))
    iou = float(inter) / float(union) if union > 0 else 0.0

    # Symmetric Chamfer distance on silhouette Canny contours
    edge_ref = cv2.Canny(ref_mask, 50, 150)
    edge_ren = cv2.Canny(ren_mask, 50, 150)
    if np.count_nonzero(edge_ref) > 0 and np.count_nonzero(edge_ren) > 0:
        dt_ref = cv2.distanceTransform((edge_ref == 0).astype(np.uint8), cv2.DIST_L2, 3)
        dt_ren = cv2.distanceTransform((edge_ren == 0).astype(np.uint8), cv2.DIST_L2, 3)
        d_ref_to_ren = float(dt_ren[edge_ref > 0].mean())
        d_ren_to_ref = float(dt_ref[edge_ren > 0].mean())
        chamfer_px = 0.5 * (d_ref_to_ren + d_ren_to_ref)
    else:
        chamfer_px = float((tw * tw + th * th) ** 0.5)
    diag = max(1.0, float((tw * tw + th * th) ** 0.5))
    chamfer_norm_pct = (chamfer_px / diag) * 100.0

    # Four-quadrant local mismatch heat breakdown relative to union bounding box
    ux, uy, uw, uh = _mask_bbox((ref_b | ren_b).astype(np.uint8) * 255, np)
    mx_q = ux + uw // 2
    my_q = uy + uh // 2
    xor_mask = ref_b ^ ren_b
    union_mask = ref_b | ren_b
    quad_slices = {
        "top_left": (slice(uy, my_q), slice(ux, mx_q)),
        "top_right": (slice(uy, my_q), slice(mx_q, ux + uw)),
        "bottom_left": (slice(my_q, uy + uh), slice(ux, mx_q)),
        "bottom_right": (slice(my_q, uy + uh), slice(mx_q, ux + uw)),
    }
    quad_diff: dict[str, float] = {}
    for qname, (ys_q, xs_q) in quad_slices.items():
        q_u = int(np.count_nonzero(union_mask[ys_q, xs_q]))
        q_x = int(np.count_nonzero(xor_mask[ys_q, xs_q]))
        quad_diff[qname] = round(100.0 * q_x / max(1, q_u), 2)

    if iou >= 0.88 and chamfer_norm_pct <= 1.5 and ar_diff_pct <= 5.0:
        verdict: VisualVerdict = "MATCH"
    elif iou >= 0.72 and chamfer_norm_pct <= 4.0:
        verdict = "MINOR_DRIFT"
    else:
        verdict = "MAJOR_DRIFT"

    suggestions: list[str] = []
    if ar_diff_pct > 5.0:
        direction_hint = "偏宽/偏扁" if ar_ren > ar_ref else "偏瘦/偏高"
        suggestions.append(f"渲染轮廓宽高比 ({ar_ren:.2f}) 较参考图 ({ar_ref:.2f}) {direction_hint} {ar_diff_pct:.1f}%，建议校准主外包络宽/高驱动尺寸。")
    worst_q = max(quad_diff.items(), key=lambda kv: kv[1])
    if worst_q[1] > 12.0:
        q_slice = quad_slices[worst_q[0]]
        missing_px = int(np.count_nonzero((ref_b & ~ren_b)[q_slice]))
        excess_px = int(np.count_nonzero((ren_b & ~ref_b)[q_slice]))
        bias = "轮廓偏小/缺失（需外扩或检查切角）" if missing_px >= excess_px else "轮廓偏大/多肉（需收窄或补斜切/倒角）"
        suggestions.append(f"差异最集中区域在 {worst_q[0]}（局部偏差 {worst_q[1]:.1f}%）：渲染件{bias}。")
    if verdict == "MATCH" and not suggestions:
        suggestions.append(f"外轮廓高度吻合 (IoU={iou:.3f}, Chamfer={chamfer_norm_pct:.2f}%)，可进入下一步结构细化。")

    overlay_str: str | None = None
    overlay_bytes = 0
    if out_overlay_path is not None:
        out_p = Path(out_overlay_path)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        canvas = np.full((th, tw, 3), 245, dtype=np.uint8)
        # Green = matched overlap, Red = reference missing in render, Blue/Amber = extra in render
        canvas[ref_b & ren_b] = (90, 195, 95)
        canvas[ref_b & ~ren_b] = (60, 60, 235)
        canvas[~ref_b & ren_b] = (230, 145, 50)
        canvas[edge_ref > 0] = (0, 0, 190)
        canvas[edge_ren > 0] = (0, 140, 0)
        header = f"IoU={iou:.3f}  Chamfer={chamfer_norm_pct:.2f}%  AR_diff={ar_diff_pct:.1f}%  [{verdict}]"
        cv2.putText(canvas, header, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (25, 25, 25), 2, cv2.LINE_AA)
        cv2.putText(canvas, "Green=Match  Red=Missing  Blue=Excess", (10, th - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (45, 45, 45), 1, cv2.LINE_AA)

        # Compress cleanly under max_overlay_kb budget
        encoded = None
        for quality in (85, 72, 60, 45):
            ok_enc, buf = cv2.imencode(".jpg", canvas, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
            if ok_enc:
                encoded = buf
                if len(buf) <= max_overlay_kb * 1024:
                    break
        if encoded is not None:
            encoded.tofile(str(out_p))
            overlay_str = str(out_p)
            overlay_bytes = int(len(encoded))

    return VisualDiffResult(
        iou=round(iou, 4),
        chamfer_px=round(chamfer_px, 3),
        chamfer_norm_pct=round(chamfer_norm_pct, 3),
        aspect_ratio_ref=round(ar_ref, 4),
        aspect_ratio_rendered=round(ar_ren, 4),
        aspect_ratio_diff_pct=round(ar_diff_pct, 2),
        registration_shift_px=shift_px,
        registration_scale=reg_scale,
        quadrant_diff_pct=quad_diff,
        overlay_path=overlay_str,
        overlay_size_bytes=overlay_bytes,
        verdict=verdict,
        suggestions=suggestions,
    )


class SixViewVisualDiffResult(BaseModel):
    """Aggregated 6-direction orthographic visual diff report with 2x3 contact-sheet overlay."""

    model_config = ConfigDict(extra="forbid")

    views_compared: list[str]
    mean_iou: float
    min_iou: float
    mean_chamfer_norm_pct: float
    mean_aspect_ratio_diff_pct: float
    worst_view: str
    best_view: str
    verdict: VisualVerdict
    per_view: dict[str, VisualDiffResult] = Field(default_factory=dict)
    grid_overlay_path: str | None = None
    grid_size_bytes: int = 0
    summary_suggestions: list[str] = Field(default_factory=list)


def _encode_cv2_jpg_under_budget(canvas: Any, cv2: Any, max_bytes: int) -> Any | None:
    cur = canvas
    for _ in range(3):
        for quality in (84, 74, 64, 52, 42):
            ok_enc, buf = cv2.imencode(".jpg", cur, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
            if ok_enc and len(buf) <= max_bytes:
                return buf
        h, w = cur.shape[:2]
        cur = cv2.resize(cur, (max(360, int(w * 0.85)), max(240, int(h * 0.85))), interpolation=cv2.INTER_AREA)
    ok_enc, buf = cv2.imencode(".jpg", cur, [int(cv2.IMWRITE_JPEG_QUALITY), 38])
    return buf if ok_enc else None


def compute_six_view_visual_diff(
    ref_views: Mapping[str, str | Path],
    rendered_views: Mapping[str, str | Path],
    out_dir: str | Path | None = None,
    *,
    max_grid_kb: int = 150,
    save_per_view_overlays: bool = True,
) -> SixViewVisualDiffResult:
    """Compare up to 6 orthographic views (front/back/left/right/top/bottom) and build a <150KB 2x3 diff grid."""
    import cv2
    import numpy as np

    ref_norm = {k.strip().lower(): Path(v) for k, v in ref_views.items()}
    ren_norm = {k.strip().lower(): Path(v) for k, v in rendered_views.items()}
    common_set = set(ref_norm) & set(ren_norm)
    if not common_set:
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            f"No overlapping view names between ref_views ({sorted(ref_norm)}) and rendered_views ({sorted(ren_norm)}).",
            stage="visual_diff",
        )

    ordered_views = [v for v in SIX_VIEW_ORDER if v in common_set] + sorted(common_set - set(SIX_VIEW_ORDER))
    out_root = Path(out_dir) if out_dir is not None else None
    if out_root is not None:
        out_root.mkdir(parents=True, exist_ok=True)

    per_view: dict[str, VisualDiffResult] = {}
    tile_images: list[tuple[str, Any, VisualDiffResult]] = []

    for vname in ordered_views:
        ov_path: Path | None = (out_root / f"diff_{vname}.jpg") if (out_root is not None and save_per_view_overlays) else None
        res = compute_visual_diff(ref_norm[vname], ren_norm[vname], ov_path, max_overlay_kb=max_grid_kb)
        per_view[vname] = res
        if out_root is not None:
            if ov_path is not None and ov_path.is_file():
                tile_bgr = cv2.imdecode(np.fromfile(str(ov_path), dtype=np.uint8), cv2.IMREAD_COLOR)
            else:
                tmp_ov = out_root / f"_tmp_tile_{vname}.jpg"
                compute_visual_diff(ref_norm[vname], ren_norm[vname], tmp_ov, max_overlay_kb=max_grid_kb)
                tile_bgr = cv2.imdecode(np.fromfile(str(tmp_ov), dtype=np.uint8), cv2.IMREAD_COLOR)
                tmp_ov.unlink(missing_ok=True)
            if tile_bgr is not None:
                tile_images.append((vname, tile_bgr, res))

    ious = [per_view[v].iou for v in ordered_views]
    chamfers = [per_view[v].chamfer_norm_pct for v in ordered_views]
    ar_diffs = [per_view[v].aspect_ratio_diff_pct for v in ordered_views]
    mean_iou = sum(ious) / len(ious)
    min_iou = min(ious)
    mean_chamfer = sum(chamfers) / len(chamfers)
    mean_ar = sum(ar_diffs) / len(ar_diffs)
    worst_view = min(ordered_views, key=lambda v: (per_view[v].iou, -per_view[v].chamfer_norm_pct))
    best_view = max(ordered_views, key=lambda v: (per_view[v].iou, -per_view[v].chamfer_norm_pct))

    if mean_iou >= 0.88 and min_iou >= 0.80 and mean_chamfer <= 1.8:
        verdict: VisualVerdict = "MATCH"
    elif mean_iou >= 0.74 and mean_chamfer <= 4.0:
        verdict = "MINOR_DRIFT"
    else:
        verdict = "MAJOR_DRIFT"

    # Prioritize actionable suggestions from the weakest views first
    summary_suggestions: list[str] = []
    for vname in sorted(ordered_views, key=lambda v: per_view[v].iou):
        vr = per_view[vname]
        if vr.verdict != "MATCH" or vname == worst_view:
            for msg in vr.suggestions:
                summary_suggestions.append(f"[{vname.upper()} IoU={vr.iou:.3f}] {msg}")
    if not summary_suggestions:
        summary_suggestions.append(f"六视图全向轮廓高度吻合 (Mean IoU={mean_iou:.3f}, Min IoU={min_iou:.3f})。")

    grid_path_str: str | None = None
    grid_bytes = 0
    if out_root is not None and tile_images:
        tile_w, tile_h = 360, 270
        header_h = 44
        cols = 3
        rows = max(1, (len(tile_images) + cols - 1) // cols)
        grid = np.full((header_h + rows * tile_h, cols * tile_w, 3), 24, dtype=np.uint8)
        banner = (
            f"SIX-VIEW VISUAL DIFF | Mean IoU={mean_iou:.3f} | Min={min_iou:.3f} ({worst_view.upper()}) "
            f"| Mean Chamfer={mean_chamfer:.2f}% | [{verdict}]"
        )
        cv2.putText(grid, banner, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (240, 246, 252), 2, cv2.LINE_AA)

        for idx, (vname, tile_bgr, vr) in enumerate(tile_images):
            r_i, c_i = divmod(idx, cols)
            y0 = header_h + r_i * tile_h
            x0 = c_i * tile_w
            resized = cv2.resize(tile_bgr, (tile_w - 6, tile_h - 6), interpolation=cv2.INTER_AREA)
            grid[y0 + 3 : y0 + tile_h - 3, x0 + 3 : x0 + tile_w - 3] = resized
            tag = f"{vname.upper()} | IoU={vr.iou:.3f} AR={vr.aspect_ratio_diff_pct:.1f}%"
            tag_col = (55, 170, 65) if vr.verdict == "MATCH" else ((30, 165, 230) if vr.verdict == "MINOR_DRIFT" else (45, 55, 225))
            cv2.rectangle(grid, (x0 + 3, y0 + 3), (x0 + tile_w - 3, y0 + 27), tag_col, -1)
            cv2.putText(grid, tag, (x0 + 10, y0 + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1, cv2.LINE_AA)

        grid_out = out_root / "six_view_diff_grid.jpg"
        buf = _encode_cv2_jpg_under_budget(grid, cv2, max_grid_kb * 1024)
        if buf is not None:
            buf.tofile(str(grid_out))
            grid_path_str = str(grid_out)
            grid_bytes = int(len(buf))

    return SixViewVisualDiffResult(
        views_compared=ordered_views,
        mean_iou=round(mean_iou, 4),
        min_iou=round(min_iou, 4),
        mean_chamfer_norm_pct=round(mean_chamfer, 3),
        mean_aspect_ratio_diff_pct=round(mean_ar, 2),
        worst_view=worst_view,
        best_view=best_view,
        verdict=verdict,
        per_view=per_view,
        grid_overlay_path=grid_path_str,
        grid_size_bytes=grid_bytes,
        summary_suggestions=summary_suggestions[:10],
    )
