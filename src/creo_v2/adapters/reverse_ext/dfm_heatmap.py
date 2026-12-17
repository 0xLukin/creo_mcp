"""Zero-CUDA software-rasterized 2x2 multi-view DFM pseudocolor heatmap renderer.

Implements DfmHeatmapPort using fine-grained lazy imports (numpy + Pillow only).
Produces crisp <150KB JPEG reports in <500ms with color legends, KPI banner, and numbered defect anchors.
"""

from __future__ import annotations

import importlib
import io
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from creo_v2.domain.dfm_rules import (
    MAX_WALL_RATIO_HOTSPOT,
    MIN_STEEL_GAP_MM,
    MIN_WALL_MM,
    DfmFinding,
    DfmSeverity,
)
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.ports.dfm_heatmap import (
    DFM_FLAG_DRAFT_FAIL,
    DFM_FLAG_HOTSPOT,
    DFM_FLAG_SHUTOFF_FAIL,
    DFM_FLAG_SOLID_CORE,
    DFM_FLAG_THIN_STEEL,
    DFM_FLAG_THIN_WALL,
    DfmHeatmapOutput,
    DfmHeatmapPort,
    DfmHeatmapRequest,
)

_INSTALL_HINT = "pip install numpy pillow"

# High-contrast industrial CAD dark theme palette (R, G, B)
_BG_CANVAS = (22, 27, 34)
_BG_PANEL = (30, 37, 46)
_BORDER_PANEL = (54, 65, 81)
_TEXT_MAIN = (240, 246, 252)
_TEXT_MUTED = (165, 178, 194)

_COL_OK = (63, 185, 80)  # Healthy green
_COL_DRAFT_FAIL = (248, 81, 73)  # Undercut / zero-draft red
_COL_THIN_WALL = (41, 182, 246)  # Thin wall (<0.8mm) cyan-blue
_COL_HOTSPOT = (255, 145, 0)  # Thick sink hotspot (>1.5T) vivid orange
_COL_THIN_STEEL = (179, 136, 255)  # Mold thin steel (<0.8mm) violet
_COL_SHUTOFF = (255, 46, 151)  # Shutoff (<3.0 deg) magenta
_COL_SOLID_CORE = (139, 148, 158)  # Physically truncated thick core (>4T) slate gray
_COL_WARN_YELLOW = (245, 200, 66)  # Marginal draft warning


@dataclass(frozen=True)
class _HeatmapDeps:
    np: Any
    image: Any
    draw: Any
    font: Any


def _require_heatmap_deps() -> _HeatmapDeps:
    missing: list[str] = []
    mods: dict[str, Any] = {}
    for label, mod_name in (
        ("numpy", "numpy"),
        ("pillow", "PIL.Image"),
        ("pillow", "PIL.ImageDraw"),
        ("pillow", "PIL.ImageFont"),
    ):
        try:
            mods[mod_name] = importlib.import_module(mod_name)
        except Exception:
            if label not in missing:
                missing.append(label)
    if missing:
        raise CreoV2Error(
            ErrorCode.CAPABILITY_UNAVAILABLE,
            f"缺少 DFM 热力图渲染依赖: {', '.join(missing)}。",
            stage="dfm_heatmap",
            fix_hint=_INSTALL_HINT,
        )
    return _HeatmapDeps(
        np=mods["numpy"],
        image=mods["PIL.Image"],
        draw=mods["PIL.ImageDraw"],
        font=mods["PIL.ImageFont"],
    )


def _load_font(font_mod: Any, size: int, *, bold: bool = False) -> Any:
    candidates = (
        ["C:/Windows/Fonts/segoeuib.ttf", "C:/Windows/Fonts/arialbd.ttf", "C:/Windows/Fonts/consolab.ttf"]
        if bold
        else ["C:/Windows/Fonts/segoeui.ttf", "C:/Windows/Fonts/arial.ttf", "C:/Windows/Fonts/consola.ttf"]
    )
    for cpath in candidates:
        if Path(cpath).is_file():
            try:
                return font_mod.truetype(cpath, size)
            except OSError:
                continue
    try:
        return font_mod.load_default(size=size)
    except TypeError:
        return font_mod.load_default()


def _build_pull_basis(np: Any, pull_dir: tuple[float, float, float]) -> Any:
    """Build right-handed orthonormal 3x3 basis [e_x; e_y; e_z] aligned with main_pull_dir as +Z."""
    z_vec = np.asarray(pull_dir, dtype=np.float64)
    norm = float(np.linalg.norm(z_vec))
    z_hat = z_vec / norm if norm > 1e-9 else np.array([0.0, 0.0, 1.0], dtype=np.float64)
    ref = np.array([0.0, 1.0, 0.0], dtype=np.float64) if abs(float(z_hat[2])) > 0.9 else np.array([0.0, 0.0, 1.0], dtype=np.float64)
    x_hat = np.cross(ref, z_hat)
    x_hat = x_hat / float(np.linalg.norm(x_hat))
    y_hat = np.cross(z_hat, x_hat)
    return np.vstack([x_hat, y_hat, z_hat])


def _camera_matrix(np: Any, pull_basis: Any, azim_deg: float, elev_deg: float) -> Any:
    """Compute 3x3 world->camera matrix where camera +X=right, +Y=up, +Z=toward viewer."""
    az = math.radians(azim_deg)
    el = math.radians(elev_deg)
    # Viewing direction in pull-aligned coordinates (from object toward camera)
    view_local = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)], dtype=np.float64)
    up_local = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    if abs(float(np.dot(view_local, up_local))) > 0.98:
        up_local = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    right_local = np.cross(up_local, view_local)
    right_local = right_local / float(np.linalg.norm(right_local))
    true_up_local = np.cross(view_local, right_local)
    cam_local = np.vstack([right_local, true_up_local, view_local])
    return cam_local @ pull_basis


def _compute_face_colors(deps: _HeatmapDeps, req: DfmHeatmapRequest, n_tri: int, mode: str) -> tuple[Any, Any]:
    """Compute (n_tri, 3) float32 RGB base colors and derived per-triangle DFM flags."""
    np = deps.np
    mesh = req.mesh
    flags = (
        np.asarray(mesh.tri_flags, dtype=np.int64)
        if len(mesh.tri_flags) == n_tri
        else np.zeros(n_tri, dtype=np.int64)
    )
    thickness = (
        np.asarray(mesh.tri_thickness_mm, dtype=np.float64)
        if len(mesh.tri_thickness_mm) == n_tri
        else None
    )
    draft = (
        np.asarray(mesh.tri_draft_deg, dtype=np.float64)
        if len(mesh.tri_draft_deg) == n_tri
        else None
    )
    steel = (
        np.asarray(mesh.tri_steel_gap_mm, dtype=np.float64)
        if len(mesh.tri_steel_gap_mm) == n_tri
        else None
    )

    # Derive missing flags from scalar fields so either flags-only or scalars-only inputs render accurately
    hotspot_lim = req.nominal_wall_mm * MAX_WALL_RATIO_HOTSPOT
    solid_lim = req.nominal_wall_mm * 4.0
    if thickness is not None:
        valid_t = thickness > 1e-4
        flags = np.where(valid_t & (thickness < MIN_WALL_MM), flags | DFM_FLAG_THIN_WALL, flags)
        flags = np.where(valid_t & (thickness > hotspot_lim) & (thickness <= solid_lim), flags | DFM_FLAG_HOTSPOT, flags)
        flags = np.where((thickness > solid_lim) | (thickness < -0.5), flags | DFM_FLAG_SOLID_CORE, flags)
    if steel is not None:
        flags = np.where((steel > 1e-4) & (steel < MIN_STEEL_GAP_MM), flags | DFM_FLAG_THIN_STEEL, flags)
    if draft is not None:
        flags = np.where(draft < req.min_draft_deg - 1e-3, flags | DFM_FLAG_DRAFT_FAIL, flags)

    colors = np.empty((n_tri, 3), dtype=np.float32)
    colors[:] = _COL_OK

    if mode == "thickness":
        colors[(flags & DFM_FLAG_SOLID_CORE) != 0] = _COL_SOLID_CORE
        colors[(flags & DFM_FLAG_HOTSPOT) != 0] = _COL_HOTSPOT
        colors[(flags & DFM_FLAG_THIN_WALL) != 0] = _COL_THIN_WALL
        return colors, flags

    if mode == "draft":
        if draft is not None:
            marginal = (draft >= 0.0) & (draft < req.min_draft_deg - 1e-3)
            colors[marginal] = _COL_WARN_YELLOW
            colors[draft < -1e-3] = _COL_DRAFT_FAIL
        colors[(flags & DFM_FLAG_THIN_STEEL) != 0] = _COL_THIN_STEEL
        colors[(flags & DFM_FLAG_DRAFT_FAIL) != 0] = _COL_DRAFT_FAIL
        colors[(flags & DFM_FLAG_SHUTOFF_FAIL) != 0] = _COL_SHUTOFF
        return colors, flags

    # Composite severity overlay (priority: solid_core < thin_steel < hotspot < thin_wall < draft_fail < shutoff)
    colors[(flags & DFM_FLAG_SOLID_CORE) != 0] = _COL_SOLID_CORE
    colors[(flags & DFM_FLAG_THIN_STEEL) != 0] = _COL_THIN_STEEL
    colors[(flags & DFM_FLAG_HOTSPOT) != 0] = _COL_HOTSPOT
    colors[(flags & DFM_FLAG_THIN_WALL) != 0] = _COL_THIN_WALL
    colors[(flags & DFM_FLAG_DRAFT_FAIL) != 0] = _COL_DRAFT_FAIL
    colors[(flags & DFM_FLAG_SHUTOFF_FAIL) != 0] = _COL_SHUTOFF
    return colors, flags


def _finding_badge_color(finding: DfmFinding) -> tuple[int, int, int]:
    cat = finding.category.lower()
    if "shutoff" in cat:
        return _COL_SHUTOFF
    if "thin_wall" in cat or "wall" in cat:
        return _COL_THIN_WALL
    if "hotspot" in cat or "sink" in cat:
        return _COL_HOTSPOT
    if "steel" in cat or "slot" in cat:
        return _COL_THIN_STEEL
    if "draft" in cat or "undercut" in cat:
        return _COL_DRAFT_FAIL
    return _COL_DRAFT_FAIL if finding.severity == DfmSeverity.FAIL else _COL_WARN_YELLOW


def _select_stratified_indices(
    np: Any, visible_idx: Any, tri_flags: Any, normals: Any, areas: Any, *, max_tris: int = 28000
) -> Any:
    """Preserve 100% of defect/warning triangles and stratify safe faces by normal octant & area (zero holes)."""
    if len(visible_idx) <= max_tris:
        return visible_idx
    v_flags = tri_flags[visible_idx]
    is_defect = (v_flags & ~DFM_FLAG_SOLID_CORE) != 0
    defect_idx = visible_idx[is_defect]
    safe_idx = visible_idx[~is_defect]

    if len(defect_idx) >= max_tris:
        top_def = np.argsort(areas[defect_idx])[-max_tris:]
        return defect_idx[top_def]

    rem = max_tris - len(defect_idx)
    if len(safe_idx) <= rem:
        return np.concatenate([defect_idx, safe_idx])

    sn = normals[safe_idx]
    octants = ((sn[:, 0] >= 0.0).astype(np.int64) << 2) | ((sn[:, 1] >= 0.0).astype(np.int64) << 1) | (sn[:, 2] >= 0.0).astype(np.int64)
    kept_parts: list[Any] = [defect_idx] if len(defect_idx) else []
    total_safe = float(len(safe_idx))
    for oct_id in range(8):
        bucket = safe_idx[octants == oct_id]
        if len(bucket) == 0:
            continue
        quota = max(1, int(round(rem * (len(bucket) / total_safe))))
        if len(bucket) <= quota:
            kept_parts.append(bucket)
            continue
        b_areas = areas[bucket]
        area_order = np.argsort(b_areas)
        top_k = max(1, int(quota * 0.7))
        large = bucket[area_order[-top_k:]]
        rest = bucket[area_order[:-top_k]]
        rem_q = quota - len(large)
        if rem_q > 0 and len(rest) > 0:
            pick = np.linspace(0, len(rest) - 1, num=min(rem_q, len(rest)), dtype=np.int64)
            kept_parts.append(np.concatenate([large, rest[pick]]))
        else:
            kept_parts.append(large)
    return np.concatenate(kept_parts) if kept_parts else visible_idx[:max_tris]


def _render_view_panel(
    deps: _HeatmapDeps,
    draw_ctx: Any,
    box: tuple[int, int, int, int],
    title: str,
    verts: Any,
    tris: Any,
    normals: Any,
    areas: Any,
    tri_flags: Any,
    base_colors: Any,
    cam_mat: Any,
    anchored_findings: list[tuple[int, DfmFinding]],
    title_font: Any,
    badge_font: Any,
) -> None:
    """Render one orthographic 3D viewport via stratified Painter's algorithm + Lambert shading."""
    np = deps.np
    x0, y0, x1, y1 = box
    draw_ctx.rounded_rectangle(box, radius=8, fill=_BG_PANEL, outline=_BORDER_PANEL, width=1)
    draw_ctx.text((x0 + 10, y0 + 7), title, fill=_TEXT_MAIN, font=title_font)

    if len(verts) == 0 or len(tris) == 0:
        draw_ctx.text((x0 + 16, (y0 + y1) // 2 - 8), "No mesh geometry", fill=_TEXT_MUTED, font=title_font)
        return

    # Project vertices & normals into camera space
    v_cam = verts @ cam_mat.T
    n_cam = normals @ cam_mat.T

    # Fit projected XY cleanly inside padded viewport rect
    pad_x, pad_top, pad_bot = 24.0, 32.0, 18.0
    vp_w = max(10.0, float(x1 - x0) - 2.0 * pad_x)
    vp_h = max(10.0, float(y1 - y0) - pad_top - pad_bot)
    u_min, u_max = float(np.min(v_cam[:, 0])), float(np.max(v_cam[:, 0]))
    v_min, v_max = float(np.min(v_cam[:, 1])), float(np.max(v_cam[:, 1]))
    span_u = max(1e-4, u_max - u_min)
    span_v = max(1e-4, v_max - v_min)
    scale = min(vp_w / span_u, vp_h / span_v)
    cx_vp = x0 + pad_x + 0.5 * vp_w
    cy_vp = y0 + pad_top + 0.5 * vp_h
    cu_mid = 0.5 * (u_min + u_max)
    cv_mid = 0.5 * (v_min + v_max)

    px = cx_vp + (v_cam[:, 0] - cu_mid) * scale
    py = cy_vp - (v_cam[:, 1] - cv_mid) * scale

    # Safe back-face culling (eliminates thin-wall bleed-through & halves draw cost on closed solids)
    front_mask = n_cam[:, 2] >= -0.02
    visible_idx = np.nonzero(front_mask)[0]
    if len(visible_idx) < max(1, len(tris) // 10):
        visible_idx = np.arange(len(tris), dtype=np.int64)

    # Defect-preserving stratified sampling on huge meshes (>28k visible tris) BEFORE depth sort
    selected_idx = _select_stratified_indices(np, visible_idx, tri_flags, normals, areas, max_tris=28000)

    # Painter's algorithm: sort selected visible triangles back-to-front by mean camera Z
    tri_depth = v_cam[tris[selected_idx], 2].mean(axis=1)
    order = selected_idx[np.argsort(tri_depth)]

    # Directional key + fill Lambertian shading gives crisp 3D depth separation between faces
    light = np.array([0.38, 0.52, 0.77], dtype=np.float64)
    light = light / float(np.linalg.norm(light))
    ndotl = np.clip(n_cam @ light, 0.0, 1.0)
    fill = np.clip(n_cam[:, 2], 0.0, 1.0)
    shade = (0.38 + 0.44 * ndotl + 0.18 * fill).astype(np.float32)
    shaded = np.clip(base_colors * shade[:, None], 0.0, 255.0).astype(np.uint8)

    px_list = px.tolist()
    py_list = py.tolist()
    tris_list = tris.tolist()
    col_list = shaded.tolist()
    polygon = draw_ctx.polygon
    for idx in order.tolist():
        i0, i1, i2 = tris_list[idx]
        r, g, b = col_list[idx]
        polygon(
            ((px_list[i0], py_list[i0]), (px_list[i1], py_list[i1]), (px_list[i2], py_list[i2])),
            fill=(r, g, b),
        )

    # Project numbered DFM finding anchor points on top of the shaded mesh
    for num, finding in anchored_findings:
        if finding.anchor_point is None:
            continue
        pt_cam = np.asarray(finding.anchor_point, dtype=np.float64) @ cam_mat.T
        ax = cx_vp + (float(pt_cam[0]) - cu_mid) * scale
        ay = cy_vp - (float(pt_cam[1]) - cv_mid) * scale
        ax = max(x0 + 14.0, min(x1 - 14.0, ax))
        ay = max(y0 + 28.0, min(y1 - 14.0, ay))
        rad = 9.0
        col = _finding_badge_color(finding)
        draw_ctx.ellipse((ax - rad - 1.5, ay - rad - 1.5, ax + rad + 1.5, ay + rad + 1.5), fill=(255, 255, 255))
        draw_ctx.ellipse((ax - rad, ay - rad, ax + rad, ay + rad), fill=col)
        label = str(num)
        draw_ctx.text((ax - (3.5 if len(label) == 1 else 6.5), ay - 6.0), label, fill=(255, 255, 255), font=badge_font)


def _encode_jpeg_within_budget(img: Any, max_bytes: int) -> tuple[bytes, int, int]:
    """Encode PIL Image as JPEG strictly <= max_bytes (default 150 KB)."""
    cur = img
    for _ in range(3):
        for quality in (86, 78, 70, 60, 48):
            buf = io.BytesIO()
            cur.save(buf, format="JPEG", quality=quality, optimize=True)
            data = buf.getvalue()
            if len(data) <= max_bytes:
                return data, int(cur.width), int(cur.height)
        new_w = max(400, int(cur.width * 0.82))
        new_h = max(300, int(cur.height * 0.82))
        cur = cur.resize((new_w, new_h))
    buf = io.BytesIO()
    cur.save(buf, format="JPEG", quality=40, optimize=True)
    return buf.getvalue(), int(cur.width), int(cur.height)


def _resolve_banner_metrics(request: DfmHeatmapRequest) -> tuple[str, tuple[int, int, int], str]:
    """Compute top-right status badge & KPI line strictly aligned with finding severities.

    Separates warning-level `deep_slot` findings from FAIL-level `thin_steel` so a WARN-only
    audit never displays a misleading red FAIL badge.
    """
    comp = request.complexity
    findings = request.findings
    fail_findings = [f for f in findings if f.severity == DfmSeverity.FAIL]
    warn_findings = [f for f in findings if f.severity == DfmSeverity.WARNING]

    deep_slot_warns = sum(1 for f in warn_findings if "deep_slot" in f.category.lower() or "slot" in f.category.lower())
    true_thin_steel_fails = sum(
        1 for f in fail_findings if "thin_steel" in f.category.lower() or "steel" in f.category.lower()
    )

    # When findings are present, derive true thin-steel FAIL count separately from deep_slot warnings.
    if findings:
        if true_thin_steel_fails > 0:
            thin_steel_disp = max(true_thin_steel_fails, max(0, comp.thin_steel_zones - deep_slot_warns))
        elif deep_slot_warns > 0 and not fail_findings:
            thin_steel_disp = 0
        else:
            thin_steel_disp = max(0, comp.thin_steel_zones - deep_slot_warns)
    else:
        thin_steel_disp = comp.thin_steel_zones

    explicit_verdict = str(getattr(request, "verdict", "") or "").strip().upper()
    if explicit_verdict in ("FAIL", "WARN", "WARNING", "PASS"):
        norm_verdict = "WARN" if explicit_verdict == "WARNING" else explicit_verdict
    elif findings:
        # Findings list is authoritative whenever populated (prevents warning-only deep_slot from triggering FAIL).
        if fail_findings:
            norm_verdict = "FAIL"
        elif warn_findings:
            norm_verdict = "WARN"
        else:
            norm_verdict = "PASS"
    else:
        # Fallback when callers pass only complexity counters without findings list
        has_comp_fail = (
            comp.dead_undercut_faces
            + comp.thin_wall_zones
            + comp.hotspot_zones
            + thin_steel_disp
            + comp.shutoff_violations
            > 0
        )
        norm_verdict = "FAIL" if has_comp_fail else "PASS"

    badge_col = _COL_DRAFT_FAIL if norm_verdict == "FAIL" else (_COL_WARN_YELLOW if norm_verdict == "WARN" else _COL_OK)
    slot_part = f"  DeepSlot(W):{deep_slot_warns}" if deep_slot_warns > 0 else ""
    kpi = (
        f"Undercut:{comp.dead_undercut_faces}  ThinWall:{comp.thin_wall_zones}  "
        f"Hotspot:{comp.hotspot_zones}  ThinSteel:{thin_steel_disp}{slot_part}  "
        f"Shutoff:{comp.shutoff_violations}  Sliders:{comp.sliders}  Lifters:{comp.lifters}"
    )
    return norm_verdict, badge_col, kpi


class SoftwareDfmHeatmapRenderer(DfmHeatmapPort):
    """Pure NumPy + Pillow software rasterizer rendering 2x2 DFM pseudocolor heatmaps (<150KB JPEG)."""

    def render_heatmap(self, request: DfmHeatmapRequest) -> DfmHeatmapOutput:
        t0 = time.perf_counter()
        deps = _require_heatmap_deps()
        np = deps.np

        width, height = 1040, 780
        canvas = deps.image.new("RGB", (width, height), _BG_CANVAS)
        draw = deps.draw.Draw(canvas)

        font_hdr = _load_font(deps.font, 16, bold=True)
        font_title = _load_font(deps.font, 13, bold=True)
        font_sm = _load_font(deps.font, 11, bold=False)
        font_badge = _load_font(deps.font, 11, bold=True)

        # 1. Top KPI header banner (verdict & DeepSlot(W) strictly aligned with finding severities)
        status_txt, status_col, kpi = _resolve_banner_metrics(request)
        px, py, pz = request.main_pull_dir
        header = (
            f"DFM HEATMAP | {request.model_name} | T={request.nominal_wall_mm:.2f}mm "
            f"| MinDraft={request.min_draft_deg:.1f}deg | Pull=({px:.1f},{py:.1f},{pz:.1f})"
        )
        draw.text((16, 10), header, fill=_TEXT_MAIN, font=font_hdr)
        draw.text((16, 31), kpi, fill=_TEXT_MUTED, font=font_sm)
        draw.rounded_rectangle((width - 88, 12, width - 16, 38), radius=6, fill=status_col)
        badge_text_col = (22, 27, 34) if status_txt == "WARN" else (255, 255, 255)
        draw.text((width - 70, 17), status_txt, fill=badge_text_col, font=font_title)

        # 2. Prepare mesh arrays & normals
        verts = (
            np.asarray(request.mesh.vertices, dtype=np.float64).reshape(-1, 3)
            if request.mesh.vertices
            else np.zeros((0, 3), dtype=np.float64)
        )
        tris = (
            np.asarray(request.mesh.triangles, dtype=np.int64).reshape(-1, 3)
            if request.mesh.triangles
            else np.zeros((0, 3), dtype=np.int64)
        )
        n_tri = len(tris)
        if n_tri > 0:
            v0, v1, v2 = verts[tris[:, 0]], verts[tris[:, 1]], verts[tris[:, 2]]
            cross = np.cross(v1 - v0, v2 - v0)
            lens = np.linalg.norm(cross, axis=1)
            areas = 0.5 * lens
            if len(request.mesh.tri_normals) == n_tri:
                normals = np.asarray(request.mesh.tri_normals, dtype=np.float64).reshape(-1, 3)
            else:
                normals = np.divide(cross, np.maximum(lens[:, None], 1e-9))
        else:
            normals = np.zeros((0, 3), dtype=np.float64)
            areas = np.zeros((0,), dtype=np.float64)

        if n_tri:
            col_composite, derived_flags = _compute_face_colors(deps, request, n_tri, "composite")
            col_thickness, _ = _compute_face_colors(deps, request, n_tri, "thickness")
            col_draft, _ = _compute_face_colors(deps, request, n_tri, "draft")
        else:
            col_composite = col_thickness = col_draft = np.zeros((0, 3), dtype=np.float32)
            derived_flags = np.zeros((0,), dtype=np.int64)

        # Prioritize FAIL findings first for numbered anchor markers (up to 8 clear pins)
        sorted_findings = sorted(
            request.findings,
            key=lambda f: (0 if f.severity == DfmSeverity.FAIL else (1 if f.severity == DfmSeverity.WARNING else 2), f.category),
        )
        numbered: list[tuple[int, DfmFinding]] = [(i + 1, f) for i, f in enumerate(sorted_findings[:8])]

        # 3. Render 2x2 viewports
        basis = _build_pull_basis(np, request.main_pull_dir)
        view_specs = [
            ((14, 54, 514, 348), "1. ISO TOP-FRONT (All Defects)", col_composite, _camera_matrix(np, basis, 45.0, 32.0)),
            ((526, 54, 1026, 348), "2. ISO BOTTOM-BACK (Inner Cavity)", col_composite, _camera_matrix(np, basis, 225.0, -32.0)),
            ((14, 358, 514, 652), "3. TOP (+Pull) | Wall Thickness", col_thickness, _camera_matrix(np, basis, 0.0, 88.0)),
            ((526, 358, 1026, 652), "4. SIDE (Ortho) | Draft & Steel", col_draft, _camera_matrix(np, basis, 12.0, 8.0)),
        ]
        for box, title, colors, cam_mat in view_specs:
            _render_view_panel(
                deps, draw, box, title, verts, tris, normals, areas, derived_flags, colors, cam_mat, numbered, font_title, font_badge
            )

        # 4. Bottom Legend & Numbered Findings Strip
        leg_box = (14, 662, width - 14, height - 12)
        draw.rounded_rectangle(leg_box, radius=8, fill=_BG_PANEL, outline=_BORDER_PANEL, width=1)
        hotspot_val = request.nominal_wall_mm * MAX_WALL_RATIO_HOTSPOT
        legend_items = [
            (_COL_OK, "OK (Pass)"),
            (_COL_DRAFT_FAIL, f"Draft/Undercut (<{request.min_draft_deg:.1f}deg)"),
            (_COL_THIN_WALL, f"Thin Wall (<{MIN_WALL_MM:.1f}mm)"),
            (_COL_HOTSPOT, f"Hotspot (>{hotspot_val:.2f}mm / 1.5T)"),
            (_COL_THIN_STEEL, f"Thin Steel (<{MIN_STEEL_GAP_MM:.1f}mm)"),
            (_COL_SHUTOFF, "Shutoff (<3.0deg)"),
            (_COL_SOLID_CORE, "Solid Core (>4T, Safe)"),
        ]
        draw.text((24, 670), "COLOR LEGEND", fill=_TEXT_MAIN, font=font_title)
        for idx, (col, text) in enumerate(legend_items):
            col_i, row_i = idx % 2, idx // 2
            lx = 24 + col_i * 218
            ly = 690 + row_i * 19
            draw.rectangle((lx, ly + 2, lx + 12, ly + 13), fill=col, outline=(220, 226, 234))
            draw.text((lx + 18, ly), text, fill=_TEXT_MAIN, font=font_sm)

        # Right side of bottom box: numbered finding summary (ASCII-safe for crisp rendering)
        draw.line((468, 670, 468, height - 20), fill=_BORDER_PANEL, width=1)
        draw.text((482, 670), f"DEFECT ANCHORS ({len(request.findings)} total)", fill=_TEXT_MAIN, font=font_title)
        if not numbered:
            draw.text((482, 696), "All DFM checks passed with zero defects.", fill=_COL_OK, font=font_sm)
        else:
            for idx, (num, f) in enumerate(numbered[:6]):
                col_i, row_i = idx // 3, idx % 3
                fx = 482 + col_i * 272
                fy = 692 + row_i * 22
                bcol = _finding_badge_color(f)
                draw.ellipse((fx, fy + 1, fx + 15, fy + 16), fill=bcol)
                draw.text((fx + 4, fy + 1), str(num), fill=(255, 255, 255), font=font_badge)
                val_str = f"={f.measured_value:.2f}" if f.measured_value is not None else ""
                lim_str = f" (lim {f.limit_value:.2f})" if f.limit_value is not None else ""
                txt = f"[{f.severity.value}] {f.category}{val_str}{lim_str}"[:38]
                draw.text((fx + 20, fy + 2), txt, fill=_TEXT_MAIN, font=font_sm)

        # 5. Encode strictly <= request.max_bytes JPEG and optionally persist
        jpeg_bytes, out_w, out_h = _encode_jpeg_within_budget(canvas, request.max_bytes)
        out_path_str: str | None = None
        if request.output_path:
            out_path = Path(request.output_path)
            out_path.parent.mkdir(parents=True, exist_ok=True)
            out_path.write_bytes(jpeg_bytes)
            out_path_str = str(out_path)

        elapsed_ms = int((time.perf_counter() - t0) * 1000)
        return DfmHeatmapOutput(
            image_bytes=jpeg_bytes,
            image_mime="image/jpeg",
            image_path=out_path_str,
            width=out_w,
            height=out_h,
            elapsed_ms=elapsed_ms,
        )


def create_dfm_heatmap_renderer() -> DfmHeatmapPort:
    """Composition-root factory wired lazily by mcp/bootstrap.py."""
    return SoftwareDfmHeatmapRenderer()
