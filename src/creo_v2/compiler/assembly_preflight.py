"""Offline millisecond 3D assembly zero-interference preflight and minimum-shift solver (zero I/O).

Supports static AABB estimation directly from modeling ops (XY/XZ/YZ aligned with Creo) or explicit
local bboxes, 4x4/Euler instance transforms, allowlisted press/moving fits, overlap volume and
minimum-penetration shift suggestions, plus ready-to-run macro:clearance_pocket recommendations.
"""

from __future__ import annotations

import math
import time
from collections.abc import Sequence
from typing import Any

from pydantic import BaseModel, ConfigDict, Field, model_validator

from creo_v2.domain.errors import CreoV2Error, ErrorCode

_CANON_PLANE: dict[str, str] = {
    "XY": "XY", "TOP": "XY", "XZ": "XZ", "FRONT": "XZ", "YZ": "YZ", "RIGHT": "YZ",
}


class Aabb3D(BaseModel):
    """Axis-aligned 3D bounding box in millimeters."""

    model_config = ConfigDict(extra="forbid")

    min: tuple[float, float, float]
    max: tuple[float, float, float]

    @model_validator(mode="after")
    def _check_order(self) -> Aabb3D:
        for i in range(3):
            if self.min[i] > self.max[i] + 1e-9:
                raise ValueError(f"Aabb3D min[{i}] ({self.min[i]}) > max[{i}] ({self.max[i]})")
        return self

    def size(self) -> tuple[float, float, float]:
        return (
            max(0.0, self.max[0] - self.min[0]),
            max(0.0, self.max[1] - self.min[1]),
            max(0.0, self.max[2] - self.min[2]),
        )

    def center(self) -> tuple[float, float, float]:
        return (
            0.5 * (self.min[0] + self.max[0]),
            0.5 * (self.min[1] + self.max[1]),
            0.5 * (self.min[2] + self.max[2]),
        )

    def volume_mm3(self) -> float:
        sx, sy, sz = self.size()
        return sx * sy * sz

    def transformed(self, mat4: list[list[float]]) -> Aabb3D:
        """Transform all 8 corners by a 4x4 affine matrix (row-major Creo or column-major)."""
        # Detect convention: Creo ProMatrix stores translation in row 3 (M[3][0..2]); standard OpenGL/math in col 3.
        row_t_norm = abs(mat4[3][0]) + abs(mat4[3][1]) + abs(mat4[3][2])
        col_t_norm = abs(mat4[0][3]) + abs(mat4[1][3]) + abs(mat4[2][3])
        is_row_major = row_t_norm >= col_t_norm

        xs = (self.min[0], self.max[0])
        ys = (self.min[1], self.max[1])
        zs = (self.min[2], self.max[2])
        lo = [math.inf, math.inf, math.inf]
        hi = [-math.inf, -math.inf, -math.inf]
        for x in xs:
            for y in ys:
                for z in zs:
                    if is_row_major:
                        wx = x * mat4[0][0] + y * mat4[1][0] + z * mat4[2][0] + mat4[3][0]
                        wy = x * mat4[0][1] + y * mat4[1][1] + z * mat4[2][1] + mat4[3][1]
                        wz = x * mat4[0][2] + y * mat4[1][2] + z * mat4[2][2] + mat4[3][2]
                    else:
                        wx = mat4[0][0] * x + mat4[0][1] * y + mat4[0][2] * z + mat4[0][3]
                        wy = mat4[1][0] * x + mat4[1][1] * y + mat4[1][2] * z + mat4[1][3]
                        wz = mat4[2][0] * x + mat4[2][1] * y + mat4[2][2] * z + mat4[2][3]
                    pt = (wx, wy, wz)
                    for k in range(3):
                        lo[k] = min(lo[k], pt[k])
                        hi[k] = max(hi[k], pt[k])
        return Aabb3D(
            min=(round(lo[0], 4), round(lo[1], 4), round(lo[2], 4)),
            max=(round(hi[0], 4), round(hi[1], 4), round(hi[2], 4)),
        )


def build_creo_transform_4x4(
    translation_mm: tuple[float, float, float] = (0.0, 0.0, 0.0),
    rotation_euler_deg: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> list[list[float]]:
    """Build a Creo row-major 4x4 transform matrix from XYZ Euler angles (deg) and translation (mm)."""
    rx, ry, rz = (math.radians(a) for a in rotation_euler_deg)
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    # R = Rz * Ry * Rx (column-vector); Creo row-major stores R^T in top-left 3x3 and translation in row 3.
    r00 = cz * cy
    r01 = cz * sy * sx - sz * cx
    r02 = cz * sy * cx + sz * sx
    r10 = sz * cy
    r11 = sz * sy * sx + cz * cx
    r12 = sz * sy * cx - cz * sx
    r20 = -sy
    r21 = cy * sx
    r22 = cy * cx
    tx, ty, tz = translation_mm
    return [
        [r00, r10, r20, 0.0],
        [r01, r11, r21, 0.0],
        [r02, r12, r22, 0.0],
        [tx, ty, tz, 1.0],
    ]


def _profile_uv_bounds(prof: dict[str, Any]) -> tuple[float, float, float, float] | None:
    ptype = str(prof.get("type", "")).lower()
    if ptype in ("rect", "rectangle"):
        w = float(prof.get("w", prof.get("width", prof.get("width_mm", 0.0))) or 0.0)
        h = float(prof.get("h", prof.get("height", prof.get("height_mm", 0.0))) or 0.0)
        ctr = prof.get("center")
        if isinstance(ctr, (list, tuple)) and len(ctr) == 2:
            cx, cy = float(ctr[0]), float(ctr[1])
        else:
            cx = float(prof.get("cx", prof.get("x", 0.0)) or 0.0)
            cy = float(prof.get("cy", prof.get("y", 0.0)) or 0.0)
        if w > 0.0 and h > 0.0:
            return (cx - 0.5 * w, cx + 0.5 * w, cy - 0.5 * h, cy + 0.5 * h)
    elif ptype == "circle":
        dia = prof.get("diameter_mm")
        r = float(dia) * 0.5 if isinstance(dia, (int, float)) else float(prof.get("r", prof.get("radius", 0.0)) or 0.0)
        ctr = prof.get("center")
        if isinstance(ctr, (list, tuple)) and len(ctr) == 2:
            cx, cy = float(ctr[0]), float(ctr[1])
        else:
            cx = float(prof.get("cx", prof.get("x", 0.0)) or 0.0)
            cy = float(prof.get("cy", prof.get("y", 0.0)) or 0.0)
        if r > 0.0:
            return (cx - r, cx + r, cy - r, cy + r)
    elif ptype == "ring":
        ro = float(prof.get("outer_r", float(prof.get("outer_diameter_mm", 0.0) or 0.0) * 0.5) or 0.0)
        ctr = prof.get("center") or [0.0, 0.0]
        cx, cy = float(ctr[0]), float(ctr[1])
        if ro > 0.0:
            return (cx - ro, cx + ro, cy - ro, cy + ro)
    elif ptype in ("polygon", "polyline") and isinstance(prof.get("points"), list) and prof["points"]:
        pts = [(float(p[0]), float(p[1])) for p in prof["points"] if isinstance(p, (list, tuple)) and len(p) >= 2]
        if pts:
            xs, ys = [p[0] for p in pts], [p[1] for p in pts]
            return (min(xs), max(xs), min(ys), max(ys))
    elif isinstance(prof.get("entities"), list):
        xs_e: list[float] = []
        ys_e: list[float] = []
        for ent in prof["entities"]:
            if not isinstance(ent, dict):
                continue
            for key in ("start", "end", "min", "max"):
                v = ent.get(key)
                if isinstance(v, (list, tuple)) and len(v) == 2:
                    xs_e.append(float(v[0]))
                    ys_e.append(float(v[1]))
            if isinstance(ent.get("points"), list):
                for pt in ent["points"]:
                    if isinstance(pt, (list, tuple)) and len(pt) == 2:
                        xs_e.append(float(pt[0]))
                        ys_e.append(float(pt[1]))
            if isinstance(ent.get("center"), (list, tuple)) and len(ent["center"]) == 2 and isinstance(ent.get("radius"), (int, float)):
                cx, cy, r = float(ent["center"][0]), float(ent["center"][1]), float(ent["radius"])
                xs_e.extend([cx - r, cx + r])
                ys_e.extend([cy - r, cy + r])
        if xs_e and ys_e:
            return (min(xs_e), max(xs_e), min(ys_e), max(ys_e))
    return None


def estimate_ops_local_bbox(ops: list[dict[str, Any]]) -> Aabb3D | None:
    """Estimate a conservative local 3D AABB from additive modeling ops offline (zero Creo RPC)."""
    lo = [math.inf, math.inf, math.inf]
    hi = [-math.inf, -math.inf, -math.inf]
    sketches: dict[str, dict[str, Any]] = {}

    def _expand(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> None:
        lo[0], hi[0] = min(lo[0], x0, x1), max(hi[0], x0, x1)
        lo[1], hi[1] = min(lo[1], y0, y1), max(hi[1], y0, y1)
        lo[2], hi[2] = min(lo[2], z0, z1), max(hi[2], z0, z1)

    for op in ops:
        kind = str(op.get("op", ""))
        lbl = op.get("label")
        if kind == "sketch" and isinstance(lbl, str):
            sketches[lbl] = op
            continue
        if kind == "extrude" and str(op.get("mode", "add")).lower() != "cut":
            plane = _CANON_PLANE.get(str(op.get("plane", "XY")).upper(), "XY")
            off = float(op.get("offset_mm", op.get("offset", 0.0)) or 0.0)
            depth = float(op.get("depth_mm", op.get("depth", 0.0)) or 0.0)
            direction = str(op.get("direction", "positive")).lower()
            prof = op.get("profile")
            uv = _profile_uv_bounds(prof) if isinstance(prof, dict) else None
            if uv is None and isinstance(op.get("sketch"), str):
                sk = sketches.get(str(op["sketch"]).lstrip("@"))
                if sk is not None:
                    plane = _CANON_PLANE.get(str(sk.get("plane", plane)).upper(), plane)
                    off = float(sk.get("offset", sk.get("offset_mm", off)) or 0.0)
                    uv = _profile_uv_bounds({"entities": sk.get("entities", [])})
            if uv is None or depth <= 0.0:
                continue
            u0, u1, v0, v1 = uv
            if direction == "symmetric":
                o0, o1 = off - 0.5 * depth, off + 0.5 * depth
            else:
                dir_sign = -1.0 if direction == "negative" else 1.0
                step_sign = -dir_sign if plane == "XZ" else dir_sign
                o0, o1 = off, off + step_sign * depth
            if plane == "YZ":
                _expand(o0, o1, u0, u1, v0, v1)
            elif plane == "XZ":
                _expand(u0, u1, o0, o1, v0, v1)
            else:
                _expand(u0, u1, v0, v1, o0, o1)
        elif kind == "revolve" and str(op.get("mode", "add")).lower() != "cut":
            sk_ref = str(op.get("sketch", "")).lstrip("@")
            sk = sketches.get(sk_ref)
            if sk is None:
                continue
            plane = _CANON_PLANE.get(str(sk.get("plane", "XZ")).upper(), "XZ")
            off = float(sk.get("offset", sk.get("offset_mm", 0.0)) or 0.0)
            uv = _profile_uv_bounds({"entities": sk.get("entities", [])})
            if uv is None:
                continue
            u0, u1, v0, v1 = uv
            r_max = max(abs(u0), abs(u1), 0.5 * (u1 - u0))
            if plane == "XZ":
                _expand(-r_max, r_max, off - r_max, off + r_max, v0, v1)
            else:
                _expand(u0, u1, -r_max, r_max, off - r_max, off + r_max)

    if not all(math.isfinite(x) for x in (*lo, *hi)):
        return None
    return Aabb3D(
        min=(round(lo[0], 4), round(lo[1], 4), round(lo[2], 4)),
        max=(round(hi[0], 4), round(hi[1], 4), round(hi[2], 4)),
    )


class AssemblyInstanceSpec(BaseModel):
    """Single placed component instance for offline 3D AABB interference preflight."""

    model_config = ConfigDict(extra="forbid")

    instance_id: str = Field(min_length=1)
    part_id: str = Field(min_length=1)
    local_bbox: Aabb3D | None = None
    ops: list[dict[str, Any]] | None = None
    transform_4x4: list[list[float]] | None = None
    translation_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rotation_euler_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)
    fixed: bool = False


class PreflightConflict(BaseModel):
    """Single detected AABB collision or low-clearance issue between two assembly instances."""

    model_config = ConfigDict(extra="forbid")

    instance_1: str
    part_1: str
    instance_2: str
    part_2: str
    kind: str  # "collision" | "low_clearance"
    overlap_volume_mm3: float = 0.0
    penetration_mm: float = 0.0
    clearance_mm: float = 0.0
    min_penetration_axis: str = "x"
    centroid_mm: tuple[float, float, float]
    overlap_bbox: Aabb3D | None = None
    suggested_target_instance: str
    suggested_shift_mm: tuple[float, float, float]


class AssemblyPreflightReport(BaseModel):
    """Offline 3D assembly preflight summary with shift vectors and clearance_pocket hints."""

    model_config = ConfigDict(extra="forbid")

    ok: bool
    instance_count: int
    checked_pairs: int
    allowed_count: int = 0
    collisions: list[PreflightConflict] = Field(default_factory=list)
    low_clearances: list[PreflightConflict] = Field(default_factory=list)
    suggested_shifts: dict[str, list[float]] = Field(default_factory=dict)
    clearance_pocket_suggestions: list[dict[str, Any]] = Field(default_factory=list)
    world_bboxes: dict[str, Aabb3D] = Field(default_factory=dict)
    elapsed_ms: float = 0.0
    summary: str = ""


def _pair_allowed(
    inst1: AssemblyInstanceSpec, inst2: AssemblyInstanceSpec, allow_set: set[frozenset[str]]
) -> bool:
    if not allow_set:
        return False
    return (
        frozenset({inst1.part_id.lower(), inst2.part_id.lower()}) in allow_set
        or frozenset({inst1.instance_id.lower(), inst2.instance_id.lower()}) in allow_set
    )


def preflight_assembly_interferences(
    instances: Sequence[AssemblyInstanceSpec | dict[str, Any]],
    *,
    clearance_min_mm: float = 0.05,
    allowlist: Sequence[Sequence[str]] | None = None,
    max_pairs: int = 200,
) -> AssemblyPreflightReport:
    """Run offline millisecond 3D AABB interference check and compute minimum separation shifts."""
    t0 = time.perf_counter()
    parsed: list[AssemblyInstanceSpec] = [
        item if isinstance(item, AssemblyInstanceSpec) else AssemblyInstanceSpec.model_validate(item)
        for item in instances
    ]

    allow_set: set[frozenset[str]] = set()
    for pair in allowlist or []:
        if len(pair) == 2:
            allow_set.add(frozenset({str(pair[0]).lower(), str(pair[1]).lower()}))

    world_boxes: dict[str, Aabb3D] = {}
    valid_items: list[tuple[AssemblyInstanceSpec, Aabb3D]] = []
    for inst in parsed:
        lbox = inst.local_bbox
        if lbox is None and inst.ops:
            lbox = estimate_ops_local_bbox(inst.ops)
        if lbox is None:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Instance '{inst.instance_id}' requires 'local_bbox' or additive 'ops' for offline preflight.",
                stage="assembly_preflight",
            )
        mat = (
            inst.transform_4x4
            if inst.transform_4x4 is not None
            else build_creo_transform_4x4(inst.translation_mm, inst.rotation_euler_deg)
        )
        wbox = lbox.transformed(mat)
        world_boxes[inst.instance_id] = wbox
        valid_items.append((inst, wbox))

    # Sort by min X for sweep-and-prune broadphase (fast even at 300-500 parts)
    valid_items.sort(key=lambda item: item[1].min[0])

    collisions: list[PreflightConflict] = []
    low_clearances: list[PreflightConflict] = []
    allowed_count = 0
    checked_pairs = 0
    axes = ("x", "y", "z")
    shift_acc: dict[str, list[float]] = {}
    pocket_hints: list[dict[str, Any]] = []

    n = len(valid_items)
    for i in range(n):
        inst_a, box_a = valid_items[i]
        for j in range(i + 1, n):
            inst_b, box_b = valid_items[j]
            if box_b.min[0] > box_a.max[0] + clearance_min_mm:
                break
            checked_pairs += 1
            if _pair_allowed(inst_a, inst_b, allow_set):
                allowed_count += 1
                continue

            ovs = [min(box_a.max[k], box_b.max[k]) - max(box_a.min[k], box_b.min[k]) for k in range(3)]
            if any(ov <= -clearance_min_mm + 1e-6 for ov in ovs):
                continue

            is_collision = all(ov > 1e-6 for ov in ovs)
            ca, cb = box_a.center(), box_b.center()

            if is_collision:
                ov_min = (max(box_a.min[0], box_b.min[0]), max(box_a.min[1], box_b.min[1]), max(box_a.min[2], box_b.min[2]))
                ov_max = (min(box_a.max[0], box_b.max[0]), min(box_a.max[1], box_b.max[1]), min(box_a.max[2], box_b.max[2]))
                ov_box = Aabb3D(
                    min=(round(ov_min[0], 4), round(ov_min[1], 4), round(ov_min[2], 4)),
                    max=(round(ov_max[0], 4), round(ov_max[1], 4), round(ov_max[2], 4)),
                )
                ov_vol = ovs[0] * ovs[1] * ovs[2]
                min_ax = min(range(3), key=lambda k: ovs[k])
                pen = ovs[min_ax]
                sep_mag = round(pen + clearance_min_mm, 4)

                # Prefer moving non-fixed or smaller-volume instance
                if inst_a.fixed and not inst_b.fixed:
                    mover, other = inst_b, inst_a
                    dir_sign = 1.0 if cb[min_ax] >= ca[min_ax] else -1.0
                elif inst_b.fixed and not inst_a.fixed:
                    mover, other = inst_a, inst_b
                    dir_sign = 1.0 if ca[min_ax] >= cb[min_ax] else -1.0
                elif box_b.volume_mm3() <= box_a.volume_mm3():
                    mover, other = inst_b, inst_a
                    dir_sign = 1.0 if cb[min_ax] >= ca[min_ax] else -1.0
                else:
                    mover, other = inst_a, inst_b
                    dir_sign = 1.0 if ca[min_ax] >= cb[min_ax] else -1.0

                shift_vec = [0.0, 0.0, 0.0]
                shift_vec[min_ax] = round(dir_sign * sep_mag, 4)
                acc = shift_acc.setdefault(mover.instance_id, [0.0, 0.0, 0.0])
                if abs(shift_vec[min_ax]) > abs(acc[min_ax]):
                    acc[min_ax] = shift_vec[min_ax]

                centroid = ov_box.center()
                conflict = PreflightConflict(
                    instance_1=inst_a.instance_id,
                    part_1=inst_a.part_id,
                    instance_2=inst_b.instance_id,
                    part_2=inst_b.part_id,
                    kind="collision",
                    overlap_volume_mm3=round(ov_vol, 3),
                    penetration_mm=round(pen, 4),
                    clearance_mm=0.0,
                    min_penetration_axis=axes[min_ax],
                    centroid_mm=(round(centroid[0], 3), round(centroid[1], 3), round(centroid[2], 3)),
                    overlap_bbox=ov_box,
                    suggested_target_instance=mover.instance_id,
                    suggested_shift_mm=(shift_vec[0], shift_vec[1], shift_vec[2]),
                )
                if len(collisions) < max_pairs:
                    collisions.append(conflict)
                    pocket_hints.append(
                        {
                            "target_part": other.part_id,
                            "op": "macro:clearance_pocket",
                            "label": f"clr_{other.part_id}_{mover.part_id}"[:28],
                            "collision_point": list(conflict.centroid_mm),
                            "bbox_mm": {"min": list(ov_box.min), "max": list(ov_box.max)},
                            "clearance_margin_mm": round(max(0.3, clearance_min_mm + 0.25), 3),
                        }
                    )
            else:
                # Positive gap < clearance_min_mm along separating axis
                sep_ax = min(range(3), key=lambda k: ovs[k])
                gap = max(0.0, -ovs[sep_ax])
                need = round(clearance_min_mm - gap, 4)
                mover = inst_b if (inst_a.fixed or box_b.volume_mm3() <= box_a.volume_mm3()) else inst_a
                dir_sign = 1.0 if (cb[sep_ax] >= ca[sep_ax] if mover is inst_b else ca[sep_ax] >= cb[sep_ax]) else -1.0
                shift_vec = [0.0, 0.0, 0.0]
                shift_vec[sep_ax] = round(dir_sign * need, 4)
                mid = (0.5 * (ca[0] + cb[0]), 0.5 * (ca[1] + cb[1]), 0.5 * (ca[2] + cb[2]))
                if len(low_clearances) < max_pairs:
                    low_clearances.append(
                        PreflightConflict(
                            instance_1=inst_a.instance_id,
                            part_1=inst_a.part_id,
                            instance_2=inst_b.instance_id,
                            part_2=inst_b.part_id,
                            kind="low_clearance",
                            overlap_volume_mm3=0.0,
                            penetration_mm=0.0,
                            clearance_mm=round(gap, 4),
                            min_penetration_axis=axes[sep_ax],
                            centroid_mm=(round(mid[0], 3), round(mid[1], 3), round(mid[2], 3)),
                            suggested_target_instance=mover.instance_id,
                            suggested_shift_mm=(shift_vec[0], shift_vec[1], shift_vec[2]),
                        )
                    )

    collisions.sort(key=lambda c: c.overlap_volume_mm3, reverse=True)
    elapsed = (time.perf_counter() - t0) * 1000.0
    ok = len(collisions) == 0
    summary = (
        f"离线 3D 装配预演完成 ({elapsed:.2f}ms): {n} 实例 / {checked_pairs} 对检测, "
        f"冲突 {len(collisions)} 处, 避空不足 {len(low_clearances)} 处, 豁免 {allowed_count} 处。"
    )
    return AssemblyPreflightReport(
        ok=ok,
        instance_count=n,
        checked_pairs=checked_pairs,
        allowed_count=allowed_count,
        collisions=collisions,
        low_clearances=low_clearances,
        suggested_shifts=shift_acc,
        clearance_pocket_suggestions=pocket_hints[:20],
        world_bboxes=world_boxes,
        elapsed_ms=round(elapsed, 3),
        summary=summary,
    )
