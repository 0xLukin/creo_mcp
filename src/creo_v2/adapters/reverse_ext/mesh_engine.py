"""Offline STL/OBJ/PLY mesh alignment and multi-height Z/X/Y slice fitting engine.

Fine-grained lazy loading: trimesh / scipy / numpy are NEVER imported at module import time.
Missing optional dependencies raise CreoV2Error(ErrorCode.CAPABILITY_UNAVAILABLE) with exact pip install hints.
"""

from __future__ import annotations

import importlib
import io
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

from creo_v2.domain.errors import CreoV2Error, ErrorCode

_MESH_EXTS = frozenset({".stl", ".obj", ".ply"})
_MESH_INSTALL_HINT = 'pip install trimesh scipy  # 或 pip install -e ".[re]"'


@dataclass(frozen=True)
class MeshDeps:
    trimesh: Any
    scipy_interp: Any
    np: Any


@dataclass(frozen=True)
class MeshAlignResult:
    aligned_path: str
    align_mode: str
    raw_bbox_mm: tuple[float, float, float]
    aligned_bbox_mm: tuple[float, float, float]
    scale_factors: tuple[float, float, float]
    watertight: bool
    vertices_count: int
    faces_count: int


@dataclass(frozen=True)
class MeshSliceResult:
    axis: str
    sketch_yaml: str
    slice_count: int
    loop_count: int
    max_fit_error_mm: float
    entity_counts: dict[str, int]
    small_precision_diameters_mm: list[float] = field(default_factory=list)
    creo_ops: list[dict[str, Any]] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)


def _err(msg: str, fix_hint: str | None = None) -> CreoV2Error:
    return CreoV2Error(ErrorCode.VALIDATION_ERROR, msg, stage="reverse", fix_hint=fix_hint)


def _require_mesh_deps() -> MeshDeps:
    missing: list[str] = []
    mods: dict[str, Any] = {}
    for label, mod_name in (("trimesh", "trimesh"), ("scipy", "scipy.interpolate"), ("numpy", "numpy")):
        try:
            mods[mod_name] = importlib.import_module(mod_name)
        except Exception:
            missing.append(label)
    if missing:
        raise CreoV2Error(
            ErrorCode.CAPABILITY_UNAVAILABLE,
            f"缺少网格逆向可选依赖: {', '.join(missing)}。",
            stage="reverse",
            fix_hint=_MESH_INSTALL_HINT,
        )
    return MeshDeps(trimesh=mods["trimesh"], scipy_interp=mods["scipy.interpolate"], np=mods["numpy"])


def _load_mesh(deps: MeshDeps, path: Path) -> Any:
    if not path.is_file():
        raise _err(f"网格文件不存在: {path}")
    ext = path.suffix.lower()
    if ext not in _MESH_EXTS:
        raise _err(f"不支持的网格后缀 {ext!r}，仅支持 STL / OBJ / PLY。")
    # Read via BytesIO to stay 100% safe on non-ASCII Windows paths
    mesh = deps.trimesh.load(file_obj=io.BytesIO(path.read_bytes()), file_type=ext.lstrip("."), force="mesh")
    if mesh is None or len(getattr(mesh, "vertices", ())) < 3:
        raise _err(f"无法加载有效三角网格: {path}")
    return mesh


def _apply_origin_alignment(deps: MeshDeps, mesh: Any, origin_mode: str) -> None:
    bounds = mesh.bounds
    if origin_mode == "center_xy_min_z":
        cxy = 0.5 * (bounds[0][:2] + bounds[1][:2])
        shift = [-float(cxy[0]), -float(cxy[1]), -float(bounds[0][2])]
    elif origin_mode == "center_xyz":
        c = 0.5 * (bounds[0] + bounds[1])
        shift = [-float(c[0]), -float(c[1]), -float(c[2])]
    elif origin_mode == "min_xyz":
        shift = [-float(bounds[0][0]), -float(bounds[0][1]), -float(bounds[0][2])]
    else:
        raise _err(f"未知 origin_mode: {origin_mode!r}（仅支持 center_xy_min_z | center_xyz | min_xyz）。")
    mesh.apply_translation(shift)


def _three_point_transform(
    deps: MeshDeps,
    plane_points: list[list[float]],
    *,
    x_axis_points: list[list[float]] | None = None,
    flip_normal: bool = False,
) -> Any:
    np = deps.np
    if len(plane_points) != 3 or any(len(p) != 3 for p in plane_points):
        raise _err("plane_points_mm 必须包含 3 个 3D 坐标点 [[x,y,z], ...]。")
    p0, p1, p2 = (np.asarray(p, dtype=np.float64) for p in plane_points)
    v1, v2 = p1 - p0, p2 - p0
    normal = np.cross(v1, v2)
    n_norm = float(np.linalg.norm(normal))
    if n_norm < 1e-6:
        raise _err("plane_points_mm 三点共线，无法定义校平基准面。")
    z_hat = (-normal if flip_normal else normal) / n_norm

    if x_axis_points is not None:
        if len(x_axis_points) != 2 or any(len(p) != 3 for p in x_axis_points):
            raise _err("x_axis_points_mm 必须包含 2 个 3D 点。")
        raw_x = np.asarray(x_axis_points[1], dtype=np.float64) - np.asarray(x_axis_points[0], dtype=np.float64)
    else:
        raw_x = v1
    # Project onto the plane perpendicular to z_hat
    x_proj = raw_x - float(np.dot(raw_x, z_hat)) * z_hat
    x_norm = float(np.linalg.norm(x_proj))
    if x_norm < 1e-6:
        raise _err("x 轴参考向量与基准面法向平行，无法建立正交坐标系。")
    x_hat = x_proj / x_norm
    y_hat = np.cross(z_hat, x_hat)

    tf = np.eye(4, dtype=np.float64)
    rot = np.vstack([x_hat, y_hat, z_hat])
    tf[:3, :3] = rot
    tf[:3, 3] = -rot @ p0
    return tf


def _pca_transform(deps: MeshDeps, mesh: Any) -> Any:
    np = deps.np
    verts = np.asarray(mesh.vertices, dtype=np.float64)
    center = np.mean(verts, axis=0)
    centered = verts - center
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    rot = vh.copy()
    if float(np.linalg.det(rot)) < 0.0:
        rot[2, :] *= -1.0
    tf = np.eye(4, dtype=np.float64)
    tf[:3, :3] = rot
    tf[:3, 3] = -rot @ center
    return tf


def align_mesh_to_skeleton(
    mesh_path: str | Path,
    output_path: str | Path,
    *,
    align_mode: str | None = None,
    plane_points_mm: list[list[float]] | None = None,
    x_axis_points_mm: list[list[float]] | None = None,
    flip_normal: bool = False,
    origin_mode: str = "center_xy_min_z",
    caliper_bbox_mm: tuple[float, float, float] | None = None,
    apply_shrinkage: bool = False,
) -> MeshAlignResult:
    """Align STL/OBJ/PLY scan via PCA principal axes, 3-point leveling, or bbox + 1:1 caliper scaling."""
    if apply_shrinkage:
        raise _err("严禁对逆向网格放大缩水率！网格对齐严格锁定 1:1 成品名义尺寸。")
    deps = _require_mesh_deps()
    mesh = _load_mesh(deps, Path(mesh_path))
    raw_ext = tuple(round(float(v), 4) for v in mesh.extents)
    mode = align_mode or ("three_point" if plane_points_mm is not None else "bbox")

    if mode in ("pca", "principal_axes"):
        mesh.apply_transform(_pca_transform(deps, mesh))
        _apply_origin_alignment(deps, mesh, origin_mode)
    elif mode == "three_point":
        if plane_points_mm is None:
            raise _err("align_mode='three_point' 必须提供 plane_points_mm (3 个 3D 点)。")
        mesh.apply_transform(
            _three_point_transform(deps, plane_points_mm, x_axis_points=x_axis_points_mm, flip_normal=flip_normal)
        )
        # Keep Z=0 strictly anchored on the 3-point datum plane while centering X/Y
        cxy = 0.5 * (mesh.bounds[0][:2] + mesh.bounds[1][:2])
        mesh.apply_translation([-float(cxy[0]), -float(cxy[1]), 0.0])
    elif mode == "bbox":
        _apply_origin_alignment(deps, mesh, origin_mode)
    else:
        raise _err(f"不支持的 align_mode: {mode!r}（仅支持 bbox | pca | principal_axes | three_point）。")

    scale_factors = (1.0, 1.0, 1.0)
    if caliper_bbox_mm is not None:
        if any(v <= 0.1 for v in caliper_bbox_mm):
            raise _err(f"caliper_bbox_mm 必须为正三轴毫米值，当前为 {caliper_bbox_mm}。")
        cur = [float(v) for v in mesh.extents]
        if any(v <= 1e-6 for v in cur):
            raise _err("网格存在退化零厚度轴，无法按 caliper_bbox_mm 缩放。")
        sf = (caliper_bbox_mm[0] / cur[0], caliper_bbox_mm[1] / cur[1], caliper_bbox_mm[2] / cur[2])
        mat = deps.np.diag([sf[0], sf[1], sf[2], 1.0])
        mesh.apply_transform(mat)
        if mode != "three_point":
            _apply_origin_alignment(deps, mesh, origin_mode)
        else:
            cxy = 0.5 * (mesh.bounds[0][:2] + mesh.bounds[1][:2])
            mesh.apply_translation([-float(cxy[0]), -float(cxy[1]), 0.0])
        scale_factors = (round(sf[0], 6), round(sf[1], 6), round(sf[2], 6))

    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    exported = mesh.export(file_type="stl")
    out.write_bytes(exported if isinstance(exported, bytes) else str(exported).encode("utf-8"))
    aligned_ext = tuple(round(float(v), 4) for v in mesh.extents)
    return MeshAlignResult(
        aligned_path=str(out),
        align_mode=mode,
        raw_bbox_mm=(raw_ext[0], raw_ext[1], raw_ext[2]),
        aligned_bbox_mm=(aligned_ext[0], aligned_ext[1], aligned_ext[2]),
        scale_factors=scale_factors,
        watertight=bool(mesh.is_watertight),
        vertices_count=int(len(mesh.vertices)),
        faces_count=int(len(mesh.faces)),
    )


def _chain_segments_2d(segs_uv: list[tuple[tuple[float, float], tuple[float, float]]], snap_tol: float = 1e-3) -> list[tuple[list[tuple[float, float]], bool]]:
    """Weld unordered 2D intersection segments into ordered open/closed vertex loops."""
    if not segs_uv:
        return []
    # Quantize endpoints onto snap grid to weld shared triangle intersection vertices
    inv = 1.0 / snap_tol
    node_coords: dict[tuple[int, int], tuple[float, float]] = {}
    edges: list[tuple[tuple[int, int], tuple[int, int]]] = []
    adj: dict[tuple[int, int], list[int]] = {}

    for p0, p1 in segs_uv:
        if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 1e-6:
            continue
        k0 = (int(round(p0[0] * inv)), int(round(p0[1] * inv)))
        k1 = (int(round(p1[0] * inv)), int(round(p1[1] * inv)))
        if k0 == k1:
            continue
        node_coords.setdefault(k0, p0)
        node_coords.setdefault(k1, p1)
        e_idx = len(edges)
        edges.append((k0, k1))
        adj.setdefault(k0, []).append(e_idx)
        adj.setdefault(k1, []).append(e_idx)

    used = [False] * len(edges)
    loops: list[tuple[list[tuple[float, float]], bool]] = []

    def _trace(start_edge: int) -> tuple[list[tuple[float, float]], bool]:
        used[start_edge] = True
        a, b = edges[start_edge]
        chain = [a, b]
        # Extend forward
        while True:
            cur = chain[-1]
            if cur == chain[0] and len(chain) >= 3:
                return ([node_coords[k] for k in chain[:-1]], True)
            nxt_e = next((ei for ei in adj.get(cur, ()) if not used[ei]), None)
            if nxt_e is None:
                break
            used[nxt_e] = True
            u, v = edges[nxt_e]
            chain.append(v if u == cur else u)
        # Extend backward if open
        while True:
            cur = chain[0]
            nxt_e = next((ei for ei in adj.get(cur, ()) if not used[ei]), None)
            if nxt_e is None:
                break
            used[nxt_e] = True
            u, v = edges[nxt_e]
            chain.insert(0, v if u == cur else u)
        closed = chain[0] == chain[-1] and len(chain) >= 4
        keys = chain[:-1] if closed else chain
        return ([node_coords[k] for k in keys], closed)

    for idx in range(len(edges)):
        if not used[idx]:
            pts, closed = _trace(idx)
            if len(pts) >= 3 or (not closed and len(pts) >= 2):
                loops.append((pts, closed))
    return loops


def _remove_collinear_vertices(pts: list[tuple[float, float]], closed: bool, tol: float = 2e-4) -> list[tuple[float, float]]:
    """Collapse redundant co-linear mesh-edge vertices while preserving corners and curves."""
    if len(pts) < 3:
        return pts
    res = list(pts)
    changed = True
    while changed and len(res) >= 3:
        changed = False
        kept: list[tuple[float, float]] = []
        n = len(res)
        for i in range(n):
            if not closed and (i == 0 or i == n - 1):
                kept.append(res[i])
                continue
            p_prev = res[(i - 1) % n]
            p_cur = res[i]
            p_next = res[(i + 1) % n]
            dx, dy = p_next[0] - p_prev[0], p_next[1] - p_prev[1]
            span = math.hypot(dx, dy)
            if span < 1e-9:
                changed = True
                continue
            dist = abs(dy * p_cur[0] - dx * p_cur[1] + p_next[0] * p_prev[1] - p_next[1] * p_prev[0]) / span
            dot = (p_cur[0] - p_prev[0]) * (p_next[0] - p_cur[0]) + (p_cur[1] - p_prev[1]) * (p_next[1] - p_cur[1])
            if dist <= tol and dot > 0.0:
                changed = True
                continue
            kept.append(p_cur)
        res = kept
    return res


def _fit_circle_kasa_np(np: Any, pts: list[tuple[float, float]]) -> tuple[float, float, float, float] | None:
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
    if not (0.2 <= r <= 1000.0):
        return None
    err = float(np.max(np.abs(np.hypot(xs - cx, ys - cy) - r)))
    return (cx, cy, r, err)


def _fit_bspline_segment(deps: MeshDeps, pts: list[tuple[float, float]], *, closed: bool, fit_tol_mm: float) -> tuple[dict[str, Any], float]:
    """Fit a smooth degree<=3 B-spline with scipy.interpolate.splprep and report exact max deviation."""
    np, interp = deps.np, deps.scipy_interp
    work = list(pts) + ([pts[0]] if closed else [])
    arr = np.asarray(work, dtype=np.float64)
    # Remove duplicate adjacent points that make splprep singular
    diffs = np.hypot(np.diff(arr[:, 0]), np.diff(arr[:, 1]))
    keep = np.concatenate([[True], diffs > 1e-5])
    arr = arr[keep]
    if closed and len(arr) >= 2 and math.hypot(arr[0, 0] - arr[-1, 0], arr[0, 1] - arr[-1, 1]) > 1e-5:
        arr = np.vstack([arr, arr[0]])

    k = min(3, len(arr) - 1)
    if k < 2:
        return ({"type": "polyline", "points": [[round(float(p[0]), 4), round(float(p[1]), 4)] for p in arr]}, 0.0)

    smooth = len(arr) * (fit_tol_mm * 0.35) ** 2
    best_tck: Any = None
    best_err = float("inf")
    # Use clamped non-periodic knots (per=0) so len(knots) == len(control_points) + degree + 1
    # matches Creo Pro2dBSplinedef (native/generic_internal.h:258) cleanly for both open and closed loops.
    for scale in (1.0, 0.2, 0.02, 0.0):
        try:
            tck, u_param = interp.splprep([arr[:, 0], arr[:, 1]], s=smooth * scale, k=k, per=0)
            ev_x, ev_y = interp.splev(u_param, tck)
            err = float(np.max(np.hypot(ev_x - arr[:, 0], ev_y - arr[:, 1])))
            best_tck, best_err = tck, err
            if err <= fit_tol_mm:
                break
        except Exception:
            continue

    if best_tck is None:
        return ({"type": "polyline", "points": [[round(float(p[0]), 4), round(float(p[1]), 4)] for p in arr], "closed": closed}, 0.0)

    knots, coeffs, deg = best_tck
    ctrl = [[round(float(x), 4), round(float(y), 4)] for x, y in zip(coeffs[0], coeffs[1], strict=True)]
    knot_list = [round(float(t), 5) for t in knots]
    if len(knot_list) != len(ctrl) + int(deg) + 1:
        return ({"type": "polyline", "points": [[round(float(p[0]), 4), round(float(p[1]), 4)] for p in arr], "closed": closed}, 0.0)
    ent: dict[str, Any] = {
        "type": "b_spline",
        "degree": int(deg),
        "closed": closed,
        "knots": knot_list,
        "control_points": ctrl,
    }
    return ent, round(best_err, 5)


def _fit_loop_entities(
    deps: MeshDeps,
    raw_pts: list[tuple[float, float]],
    *,
    closed: bool,
    fit_tol_mm: float,
) -> tuple[list[dict[str, Any]], float, list[float]]:
    """Fit a single 2D slice loop into clean polyline / arc / b_spline entities."""
    np = deps.np
    pts = _remove_collinear_vertices(raw_pts, closed, tol=2e-4)
    small_dias: list[float] = []

    # 1) Full closed circle check (cylinders, pins, screw holes)
    if closed and len(pts) >= 8:
        circle = _fit_circle_kasa_np(np, pts)
        if circle is not None and circle[3] <= fit_tol_mm:
            cx, cy, r, err = circle
            angles = sorted(math.atan2(y - cy, x - cx) for x, y in pts)
            max_gap = max(
                [((angles[(i + 1) % len(angles)] - angles[i]) % (2.0 * math.pi)) for i in range(len(angles))]
            )
            if max_gap < math.pi * 0.75:
                if 2.0 * r < 5.0:
                    small_dias.append(round(2.0 * r, 3))
                ent = {
                    "type": "arc",
                    "full_circle": True,
                    "center": [round(cx, 4), round(cy, 4)],
                    "radius": round(r, 4),
                    "radius_mm": round(r, 4),
                    "start": [round(cx + r, 4), round(cy, 4)],
                    "end": [round(cx + r, 4), round(cy, 4)],
                    "start_angle": 0.0,
                    "end_angle": 360.0,
                    "dir": 1,
                    "ccw": True,
                }
                return ([ent], round(err, 5), small_dias)

    # 2) Pure polygon with few crisp vertices (e.g. rectangle/polygon) -> clean polyline
    n = len(pts)
    edge_lens = [
        math.hypot(pts[(i + 1) % n][0] - pts[i][0], pts[(i + 1) % n][1] - pts[i][1])
        for i in range(n if closed else n - 1)
    ]
    perim = sum(edge_lens)
    long_thresh = max(1.0, perim * 0.03)
    is_straight = [elen >= long_thresh for elen in edge_lens]

    # Entirely smooth freeform closed loop (no long straight edges) -> closed B-spline
    if closed and not any(is_straight):
        ent, err = _fit_bspline_segment(deps, pts, closed=True, fit_tol_mm=fit_tol_mm)
        return ([ent], err, small_dias)

    # All edges are crisp straight edges -> compact polyline segments
    if all(is_straight):
        seq = [[round(p[0], 4), round(p[1], 4)] for p in pts]
        if closed:
            seq.append(seq[0])
        return ([{"type": "polyline", "points": seq}], 0.0, small_dias)

    # 3) Mixed straight edges + curved fillets / freeform segments
    m = len(edge_lens)
    grouped: list[tuple[str, list[tuple[float, float]]]] = []
    idx = 0
    while idx < m:
        if is_straight[idx]:
            grouped.append(("line", [pts[idx], pts[(idx + 1) % n]]))
            idx += 1
        else:
            chain = [pts[idx], pts[(idx + 1) % n]]
            idx += 1
            while idx < m and not is_straight[idx]:
                chain.append(pts[(idx + 1) % n])
                idx += 1
            grouped.append(("curve", chain))

    if closed and len(grouped) >= 2 and grouped[0][0] == "curve" and grouped[-1][0] == "curve":
        first, last = grouped.pop(0), grouped.pop()
        grouped.append(("curve", last[1] + first[1][1:]))

    entities: list[dict[str, Any]] = []
    max_err = 0.0
    for kind, chain in grouped:
        if kind == "line":
            if entities and entities[-1]["type"] == "polyline":
                entities[-1]["points"].append([round(chain[-1][0], 4), round(chain[-1][1], 4)])
            else:
                entities.append({"type": "polyline", "points": [[round(p[0], 4), round(p[1], 4)] for p in chain]})
            continue

        circle = _fit_circle_kasa_np(np, chain)
        if circle is not None and circle[3] <= fit_tol_mm:
            cx, cy, r, err = circle
            angles = [math.atan2(y - cy, x - cx) for x, y in chain]
            deltas = [(a1 - a0 + math.pi) % (2.0 * math.pi) - math.pi for a0, a1 in zip(angles, angles[1:], strict=False)]
            sweep = abs(math.degrees(sum(deltas)))
            if 10.0 <= sweep <= 185.0:
                if 2.0 * r < 5.0:
                    small_dias.append(round(2.0 * r, 3))
                ccw = sum(deltas) > 0.0
                a_s = round(math.degrees(math.atan2(chain[0][1] - cy, chain[0][0] - cx)), 4)
                a_e = round(math.degrees(math.atan2(chain[-1][1] - cy, chain[-1][0] - cx)), 4)
                entities.append(
                    {
                        "type": "arc",
                        "start": [round(chain[0][0], 4), round(chain[0][1], 4)],
                        "end": [round(chain[-1][0], 4), round(chain[-1][1], 4)],
                        "center": [round(cx, 4), round(cy, 4)],
                        "radius": round(r, 4),
                        "radius_mm": round(r, 4),
                        "start_angle": a_s,
                        "end_angle": a_e,
                        "dir": 1 if ccw else -1,
                        "ccw": ccw,
                    }
                )
                max_err = max(max_err, err)
                continue

        bsp, b_err = _fit_bspline_segment(deps, chain, closed=False, fit_tol_mm=fit_tol_mm)
        entities.append(bsp)
        max_err = max(max_err, b_err)

    return (entities, round(max_err, 5), small_dias)


def _loop_area_2d(pts: list[tuple[float, float]]) -> float:
    if len(pts) < 3:
        return 0.0
    area = 0.0
    for i in range(len(pts)):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % len(pts)]
        area += x0 * y1 - x1 * y0
    return abs(0.5 * area)


def slice_mesh_profiles(
    mesh_path: str | Path,
    *,
    axis: str = "z",
    heights_mm: list[float] | None = None,
    fit_tol_mm: float = 0.03,
    part_id: str | None = None,
) -> MeshSliceResult:
    """Slice an STL/OBJ/PLY mesh at one or more Z/X/Y offsets and fit polyline / arc / b_spline YAML."""
    deps = _require_mesh_deps()
    axis_l = axis.lower().strip()
    if axis_l not in ("x", "y", "z"):
        raise _err(f"axis 仅支持 'x' | 'y' | 'z'，当前为 {axis!r}。")
    if fit_tol_mm <= 0.0 or fit_tol_mm > 2.0:
        raise _err(f"fit_tol_mm 必须在 (0, 2.0] mm 内，当前为 {fit_tol_mm}。")

    mesh = _load_mesh(deps, Path(mesh_path))
    offsets = heights_mm if heights_mm else [round(float(0.5 * (mesh.bounds[0][2] + mesh.bounds[1][2])), 3)]

    axis_cfg: dict[str, tuple[list[float], tuple[int, int]]] = {
        "z": ([0.0, 0.0, 1.0], (0, 1)),
        "x": ([1.0, 0.0, 0.0], (1, 2)),
        "y": ([0.0, 1.0, 0.0], (0, 2)),
    }
    normal, (u_idx, v_idx) = axis_cfg[axis_l]
    origin_idx = {"x": 0, "y": 1, "z": 2}[axis_l]

    slices_out: list[dict[str, Any]] = []
    creo_ops: list[dict[str, Any]] = []
    entity_counts: dict[str, int] = {"polyline": 0, "arc": 0, "b_spline": 0}
    total_loops = 0
    worst_err = 0.0
    small_dias: list[float] = []
    plane_name = {"z": "XY", "x": "YZ", "y": "XZ"}[axis_l]
    pid_prefix = part_id or Path(mesh_path).stem

    for s_idx, h in enumerate(offsets, start=1):
        origin = [0.0, 0.0, 0.0]
        origin[origin_idx] = float(h)
        segs_3d = deps.trimesh.intersections.mesh_plane(mesh, plane_normal=normal, plane_origin=origin)
        if segs_3d is None or len(segs_3d) == 0:
            continue
        segs_uv = [
            ((float(s[0][u_idx]), float(s[0][v_idx])), (float(s[1][u_idx]), float(s[1][v_idx])))
            for s in segs_3d
        ]
        chained = _chain_segments_2d(segs_uv)
        if not chained:
            continue
        chained.sort(key=lambda item: _loop_area_2d(item[0]), reverse=True)

        loops_yaml: list[dict[str, Any]] = []
        creo_ents: list[dict[str, Any]] = []
        slice_err = 0.0
        for idx, (pts, closed) in enumerate(chained):
            ents, l_err, l_small = _fit_loop_entities(deps, pts, closed=closed, fit_tol_mm=fit_tol_mm)
            slice_err = max(slice_err, l_err)
            worst_err = max(worst_err, l_err)
            small_dias.extend(l_small)
            for e_idx, e in enumerate(ents, start=1):
                et = str(e["type"])
                e["name"] = f"s{s_idx}l{idx + 1}_{et}_{e_idx}"
                entity_counts[et] = entity_counts.get(et, 0) + 1
                if et == "arc" and e.get("full_circle") is True:
                    creo_ents.append({"type": "circle", "name": e["name"], "center": e["center"], "radius": e["radius"]})
                else:
                    creo_ents.append(dict(e))
            us, vs = [p[0] for p in pts], [p[1] for p in pts]
            loops_yaml.append(
                {
                    "role": "outer" if idx == 0 else "inner_hole",
                    "closed": closed,
                    "bbox_uv_mm": [round(max(us) - min(us), 3), round(max(vs) - min(vs), 3)],
                    "entities": ents,
                }
            )
            total_loops += 1

        slices_out.append(
            {
                "offset_mm": round(float(h), 3),
                "plane_normal": normal,
                "max_fit_error_mm": round(slice_err, 5),
                "loops": loops_yaml,
            }
        )
        creo_ops.append(
            {
                "op": "sketch",
                "label": f"{pid_prefix}_slice_{s_idx}",
                "plane": plane_name,
                "offset": round(-float(h) if plane_name == "XZ" else float(h), 3),
                "dimensioning": "coordinates",
                "entities": creo_ents,
            }
        )

    if not slices_out:
        raise _err(f"在 {axis_l}={offsets} mm 处未切到有效网格截面。", "请确认切片高度位于网格包围盒范围内。")

    doc: dict[str, Any] = {"units": "mm", "axis": axis_l, "slices": slices_out, "creo_ops": creo_ops}
    if part_id:
        doc["part_id"] = part_id
    sketch_yaml = yaml.safe_dump({"sketch_slices": doc}, sort_keys=False, allow_unicode=True)

    warnings: list[str] = []
    unique_small = sorted(set(small_dias))
    if unique_small:
        warnings.append(f"切片含 Ø<5mm 精密圆/孔 ({unique_small[:4]}mm)，须经 caliper_blueprint 卡尺覆盖核销。")

    return MeshSliceResult(
        axis=axis_l,
        sketch_yaml=sketch_yaml,
        slice_count=len(slices_out),
        loop_count=total_loops,
        max_fit_error_mm=round(worst_err, 5),
        entity_counts=entity_counts,
        small_precision_diameters_mm=unique_small,
        creo_ops=creo_ops,
        warnings=warnings,
    )
