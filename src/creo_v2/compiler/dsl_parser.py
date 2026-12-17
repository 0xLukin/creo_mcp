"""Offline YAML/JSON DSL parser, op schema validation, forward-label check, and difflib typo correction."""

from __future__ import annotations

import difflib
import json
import math
import textwrap
from typing import Any

import yaml
from pydantic import BaseModel, ConfigDict, Field

from creo_v2.compiler.sketch_preflight import (
    validate_polygon_points,
    weld_and_validate_sketch_entities,
)
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.selector import parse_selector, verify_selector_revision

KNOWN_OPS: frozenset[str] = frozenset(
    {
        "datum_plane", "datum_axis", "datum_csys", "datum_point", "sketch",
        "extrude", "extrude_cut", "revolve", "revolve_cut", "sweep", "blend",
        "hole", "draft", "round", "fillet", "chamfer", "shell", "rib", "pattern",
        "mirror_feature", "split_body", "split_bodies", "remove_body", "mirror_part",
        "replace_surface", "import_geometry", "set_accuracy", "set_parameter",
        "suppress", "resume", "delete_feature", "modify_dim",
        "surface_offset", "surface_thicken", "thicken", "solidify",
        "surface_loft", "boundary_blend", "traj_rib", "helical_sweep", "var_section_sweep",
        "macro:boss", "macro:snap_fit", "macro:lip_groove", "macro:rib_network",
        "macro:pin_hole_pair", "macro:mating_half", "macro:hinge_joint",
        "macro:vent_array", "macro:clearance_pocket", "macro:panel_line",
        "macro:gear", "macro:ratchet_joint", "macro:dovetail_slider", "macro:magnet_pocket",
    }
)
OP_ALIASES: dict[str, str] = {"fillet": "round", "cut": "extrude_cut", "boundary_blend": "surface_loft"}
SELECTOR_PARAM_KEYS: frozenset[str] = frozenset(
    {
        "selector", "target_selector", "faces", "edges", "open_faces", "hinge_face",
        "pull_ref", "split_plane", "splitting_object", "surface", "plane", "plane_ref",
        "mirror_plane", "neutral_plane", "neutral_plane2", "to_surface_ref", "depth2_surface_ref",
        "replace_face", "target_face", "replaced_face", "face", "reference",
        "with_quilt", "replacement", "replacement_surface", "replacement_quilt", "quilt",
        "quilt_ref", "split_by", "split_surface", "split_geom", "neutral_surface", "references",
    }
)
_AXIS_TO_PLANE: dict[str, str] = {"z": "XY", "x": "YZ", "y": "XZ"}


class CompiledOp(BaseModel):
    """Validated, normalized single modeling operation."""

    model_config = ConfigDict(extra="forbid")

    index: int
    op: str
    label: str | None = None
    params: dict[str, Any] = Field(default_factory=dict)


def _clamped_uniform_knots(n_ctrl: int, degree: int) -> list[float]:
    spans = n_ctrl - degree
    knots = [0.0] * (degree + 1)
    for i in range(1, spans):
        knots.append(round(i / spans, 6))
    knots.extend([1.0] * (degree + 1))
    return knots


def _bspline_basis_row(degree: int, knots: list[float], t: float, n_ctrl: int) -> list[float]:
    """Evaluate all B-spline basis functions N_{i,p}(t) via Cox-de Boor (clamped end-safe)."""
    n_funcs = len(knots) - 1
    if t >= knots[n_ctrl] - 1e-12:
        row = [0.0] * n_ctrl
        row[-1] = 1.0
        return row
    if t <= knots[degree] + 1e-12:
        row = [0.0] * n_ctrl
        row[0] = 1.0
        return row
    basis = [1.0 if (knots[i] <= t < knots[i + 1]) else 0.0 for i in range(n_funcs)]
    for p in range(1, degree + 1):
        nxt = [0.0] * (n_funcs - p)
        for i in range(n_funcs - p):
            d1 = knots[i + p] - knots[i]
            d2 = knots[i + p + 1] - knots[i + 1]
            t1 = ((t - knots[i]) / d1) * basis[i] if d1 > 1e-15 else 0.0
            t2 = ((knots[i + p + 1] - t) / d2) * basis[i + 1] if d2 > 1e-15 else 0.0
            nxt[i] = t1 + t2
        basis = nxt
    return basis[:n_ctrl]


def _solve_linear_system(mat: list[list[float]], rhs: list[float]) -> list[float] | None:
    """Pure-Python Gaussian elimination with partial pivoting (zero third-party dependency)."""
    n = len(rhs)
    a = [row[:] for row in mat]
    b = rhs[:]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(a[r][col]))
        if abs(a[piv][col]) < 1e-12:
            return None
        if piv != col:
            a[col], a[piv] = a[piv], a[col]
            b[col], b[piv] = b[piv], b[col]
        diag = a[col][col]
        for r in range(col + 1, n):
            factor = a[r][col] / diag
            if abs(factor) <= 1e-15:
                continue
            for c in range(col, n):
                a[r][c] -= factor * a[col][c]
            b[r] -= factor * b[col]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        acc = b[r] - sum(a[r][c] * x[c] for c in range(r + 1, n))
        x[r] = acc / a[r][r]
    return x


def _fit_interpolating_clamped_bspline(
    raw_points: list[Any], *, closed: bool = False, requested_degree: int | None = None
) -> tuple[int, list[list[float]], list[float]]:
    """Convert interpolated spline points into an exact clamped B-spline (degree, control_points, knots)."""
    pts: list[tuple[float, float]] = []
    for p in raw_points:
        if isinstance(p, (list, tuple)) and len(p) == 2:
            pt = (float(p[0]), float(p[1]))
            if not pts or math.hypot(pt[0] - pts[-1][0], pt[1] - pts[-1][1]) > 1e-7:
                pts.append(pt)
    if closed and len(pts) >= 3 and math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) > 1e-7:
        pts.append(pts[0])
    if len(pts) < 2:
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            "Sketch spline/b_spline requires at least 2 distinct points.",
            stage="offline_compile",
            guide_topic="dsl_ops",
        )

    n = len(pts)
    deg = min(3, n - 1) if requested_degree is None else max(1, min(int(requested_degree), n - 1))

    # Centripetal chord-length parameterization (t in [0, 1]) avoids cusps & overshoot
    dists = [math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) ** 0.5 for i in range(n - 1)]
    total = sum(dists)
    if total <= 1e-12:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Sketch spline points are coincident.", stage="offline_compile")
    params = [0.0]
    acc = 0.0
    for d in dists:
        acc += d
        params.append(acc / total)
    params[-1] = 1.0

    # De Boor averaging interior knots (strictly clamped, length == n + deg + 1)
    knots: list[float] = [0.0] * (deg + 1)
    for j in range(1, n - deg):
        knots.append(round(sum(params[j : j + deg]) / deg, 6))
    knots.extend([1.0] * (deg + 1))

    # Solve exact global interpolation N * P = Q (falls back to control-polygon if singular)
    mat = [_bspline_basis_row(deg, knots, t, n) for t in params]
    cx = _solve_linear_system(mat, [p[0] for p in pts])
    cy = _solve_linear_system(mat, [p[1] for p in pts])
    if cx is not None and cy is not None:
        ctrl = [[round(cx[i], 6), round(cy[i], 6)] for i in range(n)]
        # Guarantee exact endpoint pinning so line/arc/b_spline joins stay watertight
        ctrl[0] = [round(pts[0][0], 6), round(pts[0][1], 6)]
        ctrl[-1] = [round(pts[-1][0], 6), round(pts[-1][1], 6)]
    else:
        ctrl = [[round(p[0], 6), round(p[1], 6)] for p in pts]
    return deg, ctrl, knots


def normalize_sketch_entities(entities: list[Any], *, prefix: str = "e") -> list[dict[str, Any]]:
    """Normalize sketch entities into C++ generic_sketch.cpp-compatible fields (name, arc, clamped b_spline)."""
    out: list[dict[str, Any]] = []
    for idx, raw in enumerate(entities):
        if not isinstance(raw, dict):
            continue
        ent = dict(raw)
        etype = str(ent.get("type", "")).strip().lower()
        name = str(ent.get("name") or f"{prefix}_{etype or 'ent'}_{idx + 1}")
        ent["name"] = name
        if etype in ("spline", "bspline", "b_spline"):
            # Creo coordinate-dimensioning rejects PRO_2D_SPLINE (`type="spline"`) but natively accepts
            # exact clamped `type="b_spline"` with control_points + degree + knots.
            raw_ctrl = ent.get("control_points")
            raw_pts = ent.get("points")
            req_deg = ent.get("degree")
            deg_opt = int(req_deg) if isinstance(req_deg, int) and not isinstance(req_deg, bool) else None
            if isinstance(raw_ctrl, list) and len(raw_ctrl) >= 2:
                ctrl = [[round(float(p[0]), 6), round(float(p[1]), 6)] for p in raw_ctrl if isinstance(p, (list, tuple)) and len(p) == 2]
                if len(ctrl) < 2:
                    raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"b_spline '{name}' requires >= 2 control_points.", stage="offline_compile")
                deg = min(3, len(ctrl) - 1) if deg_opt is None else max(1, min(deg_opt, len(ctrl) - 1))
                raw_knots = ent.get("knots")
                if isinstance(raw_knots, list) and len(raw_knots) == len(ctrl) + deg + 1:
                    knots = [round(float(k), 6) for k in raw_knots]
                else:
                    knots = _clamped_uniform_knots(len(ctrl), deg)
                b_ent: dict[str, Any] = {
                    "type": "b_spline",
                    "name": name,
                    "degree": deg,
                    "control_points": ctrl,
                    "knots": knots,
                }
                if isinstance(ent.get("weights"), list) and len(ent["weights"]) == len(ctrl):
                    b_ent["weights"] = [float(w) for w in ent["weights"]]
                out.append(b_ent)
                continue
            if isinstance(raw_pts, list) and len(raw_pts) >= 2:
                deg, ctrl, knots = _fit_interpolating_clamped_bspline(
                    raw_pts, closed=bool(ent.get("closed", False)), requested_degree=deg_opt
                )
                out.append(
                    {
                        "type": "b_spline",
                        "name": name,
                        "degree": deg,
                        "control_points": ctrl,
                        "knots": knots,
                    }
                )
                continue
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Sketch entity '{name}' (type='{etype}') requires 'control_points' (or 'points') with >= 2 [u,v] points.",
                stage="offline_compile",
                guide_topic="dsl_ops",
                fix_hint="Use {'type': 'b_spline', 'name': 'sp1', 'degree': 3, 'control_points': [[u0,v0], ...]} (knots auto-generated).",
            )
        if etype == "arc":
            center = ent.get("center")
            radius = ent.get("radius", ent.get("radius_mm"))
            if ent.get("full_circle") is True and center is not None and isinstance(radius, (int, float)):
                out.append({"type": "circle", "name": name, "center": [float(center[0]), float(center[1])], "radius": round(float(radius), 4)})
                continue
            if isinstance(radius, (int, float)):
                ent["radius"] = round(float(radius), 4)
            if "dir" not in ent:
                ccw = ent.get("ccw", True)
                ent["dir"] = 1 if ccw else -1
            if ("start_angle" not in ent or "end_angle" not in ent) and isinstance(center, (list, tuple)) and len(center) == 2:
                st, ed = ent.get("start"), ent.get("end")
                if isinstance(st, (list, tuple)) and isinstance(ed, (list, tuple)) and len(st) == 2 and len(ed) == 2:
                    cx, cy = float(center[0]), float(center[1])
                    ent.setdefault("start_angle", round(math.degrees(math.atan2(float(st[1]) - cy, float(st[0]) - cx)), 4))
                    ent.setdefault("end_angle", round(math.degrees(math.atan2(float(ed[1]) - cy, float(ed[0]) - cx)), 4))
        elif etype == "circle":
            if "radius" not in ent:
                if isinstance(ent.get("radius_mm"), (int, float)):
                    ent["radius"] = round(float(ent["radius_mm"]), 4)
                elif isinstance(ent.get("diameter_mm"), (int, float)):
                    ent["radius"] = round(float(ent["diameter_mm"]) * 0.5, 4)
        elif etype == "text":
            txt = str(ent.get("text") or ent.get("content") or ent.get("string") or ent.get("value") or "").strip()
            if not txt:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"Sketch text entity '{name}' requires non-empty 'text'.",
                    stage="offline_compile", guide_topic="dsl_ops",
                )
            ent["text"] = txt
            orig = ent.get("origin") or ent.get("position") or [0.0, 0.0]
            if isinstance(orig, (list, tuple)) and len(orig) == 2:
                ent["origin"] = [round(float(orig[0]), 4), round(float(orig[1]), 4)]
            h_raw = ent.get("height_mm", ent.get("height", 3.0))
            if isinstance(h_raw, (int, float)) and not isinstance(h_raw, bool) and float(h_raw) > 0:
                ent["height_mm"] = round(float(h_raw), 3)
            else:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Sketch text '{name}' height_mm must be positive.", stage="offline_compile")
            if "angle_deg" in ent and isinstance(ent["angle_deg"], (int, float)):
                ent["angle_deg"] = round(float(ent["angle_deg"]), 3)
        out.append(ent)
    return out


def _ops_from_sketch_profile(doc: dict[str, Any]) -> list[dict[str, Any]]:
    if isinstance(doc.get("creo_ops"), list) and doc["creo_ops"]:
        return [dict(item) for item in doc["creo_ops"] if isinstance(item, dict)]
    pid = str(doc.get("part_id") or "traced")
    raw_ents: list[Any] = list(doc.get("entities") or [])
    for h_idx, hole in enumerate(doc.get("holes") or []):
        if isinstance(hole, dict) and isinstance(hole.get("entities"), list):
            raw_ents.extend(normalize_sketch_entities(hole["entities"], prefix=f"h{h_idx + 1}"))
    ents = normalize_sketch_entities(raw_ents, prefix="outer")
    return [
        {
            "op": "sketch",
            "label": f"{pid}_profile",
            "plane": str(doc.get("plane", "XY")),
            "offset": float(doc.get("offset_mm", doc.get("offset", 0.0))),
            "dimensioning": "coordinates",
            "entities": ents,
        }
    ]


def _ops_from_sketch_slices(doc: dict[str, Any]) -> list[dict[str, Any]]:
    if isinstance(doc.get("creo_ops"), list) and doc["creo_ops"]:
        return [dict(item) for item in doc["creo_ops"] if isinstance(item, dict)]
    pid = str(doc.get("part_id") or "mesh")
    plane = _AXIS_TO_PLANE.get(str(doc.get("axis", "z")).lower(), "XY")
    ops_out: list[dict[str, Any]] = []
    for s_idx, sl in enumerate(doc.get("slices") or []):
        if not isinstance(sl, dict):
            continue
        ents: list[dict[str, Any]] = []
        for l_idx, loop in enumerate(sl.get("loops") or []):
            if isinstance(loop, dict) and isinstance(loop.get("entities"), list):
                ents.extend(normalize_sketch_entities(loop["entities"], prefix=f"s{s_idx + 1}l{l_idx + 1}"))
        if ents:
            ops_out.append(
                {
                    "op": "sketch",
                    "label": f"{pid}_slice_{s_idx + 1}",
                    "plane": plane,
                    "offset": float(sl.get("offset_mm", 0.0)),
                    "dimensioning": "coordinates",
                    "entities": ents,
                }
            )
    return ops_out


def parse_raw_ops(ops_input: list[dict[str, Any]] | str) -> list[dict[str, Any]]:
    """Parse ops supplied as a list of dicts, YAML/JSON DSL, or reverse sketch_profile/sketch_slices YAML."""
    if isinstance(ops_input, str):
        text = textwrap.dedent(ops_input).strip()
        if not text:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "DSL 'ops' string is empty.", stage="offline_compile", guide_topic="dsl_ops")
        try:
            parsed: Any = yaml.safe_load(text)
        except yaml.YAMLError as exc:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR, f"Failed to parse YAML/JSON DSL: {exc}",
                stage="offline_compile", guide_topic="dsl_ops",
                fix_hint="Check indentation, colons, and brackets in your YAML/JSON ops block.",
            ) from exc
        if isinstance(parsed, dict):
            if "ops" in parsed:
                parsed = parsed["ops"]
            elif "creo_ops" in parsed:
                parsed = parsed["creo_ops"]
            elif isinstance(parsed.get("sketch_profile"), dict):
                parsed = _ops_from_sketch_profile(parsed["sketch_profile"])
            elif isinstance(parsed.get("sketch_slices"), dict):
                parsed = _ops_from_sketch_slices(parsed["sketch_slices"])
        if not isinstance(parsed, list):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Parsed DSL must be a list of operations, got {type(parsed).__name__}.", stage="offline_compile", guide_topic="dsl_ops")
        raw_list = parsed
    elif isinstance(ops_input, list):
        raw_list = ops_input
    else:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Unsupported 'ops' type: {type(ops_input).__name__}.", stage="offline_compile", guide_topic="dsl_ops")

    if not raw_list:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "'ops' list cannot be empty.", stage="offline_compile", guide_topic="dsl_ops")
    if len(raw_list) > 250:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"'ops' count ({len(raw_list)}) exceeds single-transaction limit (250).", stage="offline_compile")

    out: list[dict[str, Any]] = []
    for idx, item in enumerate(raw_list):
        if not isinstance(item, dict):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Operation at index {idx} must be a mapping.", stage="offline_compile", op_index=idx, guide_topic="dsl_ops")
        out.append(item)
    return out


def _suggest_op(unknown_op: str) -> str:
    matches = difflib.get_close_matches(unknown_op, sorted(KNOWN_OPS), n=3, cutoff=0.5)
    return f"Did you mean: {', '.join(matches)}? See creo://guide/dsl_ops." if matches else "Check supported op names via creo_guide(topic='dsl_ops')."


def _validate_selectors_in_value(
    value: Any, *, op_index: int, op_label: str | None, current_revision: int | None,
    defined_labels: set[str], existing_features: set[str],
) -> None:
    if isinstance(value, list):
        for elem in value:
            _validate_selectors_in_value(
                elem, op_index=op_index, op_label=op_label, current_revision=current_revision,
                defined_labels=defined_labels, existing_features=existing_features,
            )
        return
    if not isinstance(value, dict) or ("select" not in value and "id" not in value):
        return
    try:
        selector = parse_selector(value)
        if current_revision is not None:
            verify_selector_revision(selector, current_revision)
    except CreoV2Error as exc:
        raise CreoV2Error(
            exc.error.code, exc.error.message, stage="offline_compile",
            op_index=op_index, op_label=op_label, fix_hint=exc.error.fix_hint, guide_topic="selector_v2",
        ) from exc

    where = getattr(selector, "where", None)
    feat_ref = getattr(where, "feature", None) if where is not None else None
    if isinstance(feat_ref, str) and feat_ref.startswith("@"):
        ref_name = feat_ref[1:]
        if ref_name not in defined_labels and ref_name not in existing_features:
            cands = difflib.get_close_matches(ref_name, sorted(defined_labels | existing_features), n=3, cutoff=0.5)
            hint = f"Did you mean '@{cands[0]}'?" if cands else "Define op 'label' before referencing '@label'."
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR, f"Forward or undefined label reference '@{ref_name}' in selector.",
                stage="offline_compile", op_index=op_index, op_label=op_label, fix_hint=hint, guide_topic="selector_v2",
            )


def _check_string_label_refs(
    params: dict[str, Any], *, op_index: int, op_label: str | None,
    defined_labels: set[str], all_batch_labels: set[str], existing_features: set[str],
) -> None:
    for key, val in params.items():
        if isinstance(val, str) and val.startswith("@"):
            ref_name = val[1:]
            if ref_name not in defined_labels and ref_name not in existing_features:
                is_fwd = ref_name in all_batch_labels
                cands = difflib.get_close_matches(ref_name, sorted(defined_labels | existing_features), n=3, cutoff=0.5)
                hint = f"Reorder ops so '{ref_name}' precedes op[{op_index}]." if is_fwd else (f"Did you mean '@{cands[0]}'?" if cands else "Declare 'label' earlier first.")
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"{'Forward' if is_fwd else 'Undefined'} label reference '@{ref_name}' in '{key}'.",
                    stage="offline_compile", op_index=op_index, op_label=op_label, fix_hint=hint, guide_topic="dsl_ops",
                )
        elif key in ("ref_feature", "target_feature", "parent_label") and isinstance(val, str):
            if val in all_batch_labels and val not in defined_labels:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"Forward label reference '{val}' in '{key}': define it before op[{op_index}].",
                    stage="offline_compile", op_index=op_index, op_label=op_label,
                    fix_hint=f"Move op with label='{val}' ahead of op[{op_index}].", guide_topic="dsl_ops",
                )


def _run_sketch_preflight_on_entities(
    entities: list[dict[str, Any]], *, idx: int, op_label: str | None, warnings_out: list[str] | None
) -> list[dict[str, Any]]:
    pre = weld_and_validate_sketch_entities(entities, auto_weld=True)
    if pre.degenerate_entities:
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            f"Degenerate sketch geometry at op[{idx}]: {'; '.join(pre.degenerate_entities[:3])}",
            stage="sketch_preflight", op_index=idx, op_label=op_label,
            fix_hint="Remove zero-length lines or zero-radius arcs before submitting to Creo.",
        )
    if pre.self_intersections:
        hit = pre.self_intersections[0]
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            f"Self-intersecting sketch contour between '{hit['entity_a']}' and '{hit['entity_b']}' at {hit['point_mm']}.",
            stage="sketch_preflight", op_index=idx, op_label=op_label,
            fix_hint="Split or reorder crossing segments so the sketch loop is simple and non-self-intersecting.",
        )
    if warnings_out is not None and pre.warnings:
        tag = op_label or f"op[{idx}]"
        warnings_out.extend(f"{tag}: {w}" for w in pre.warnings)
    return pre.entities


def _validate_op_specifics(
    canonical_op: str,
    params: dict[str, Any],
    idx: int,
    op_label: str | None,
    *,
    current_revision: int | None = None,
    defined_labels: set[str] | None = None,
    existing_features: set[str] | None = None,
    preflight_warnings: list[str] | None = None,
) -> None:
    if canonical_op == "sketch":
        if "offset_mm" in params and "offset" not in params:
            params["offset"] = params["offset_mm"]
        if isinstance(params.get("entities"), list):
            norm = normalize_sketch_entities(params["entities"], prefix=op_label or f"sk{idx + 1}")
            params["entities"] = _run_sketch_preflight_on_entities(
                norm, idx=idx, op_label=op_label, warnings_out=preflight_warnings
            )
    if canonical_op in ("extrude", "extrude_cut", "revolve", "revolve_cut"):
        prof = params.get("profile")
        if isinstance(prof, dict):
            if isinstance(prof.get("entities"), list):
                prof = dict(prof)
                norm = normalize_sketch_entities(prof["entities"], prefix=op_label or f"p{idx + 1}")
                prof["entities"] = _run_sketch_preflight_on_entities(
                    norm, idx=idx, op_label=op_label, warnings_out=preflight_warnings
                )
                params["profile"] = prof
            elif str(prof.get("type", "")).lower() == "text":
                txt = str(prof.get("text") or prof.get("content") or prof.get("string") or "").strip()
                if not txt:
                    raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Inline profile type='text' requires non-empty 'text'.", stage="offline_compile", op_index=idx, op_label=op_label)
                prof = dict(prof)
                prof["text"] = txt
                h_raw = prof.get("height_mm", prof.get("height", 3.0))
                if isinstance(h_raw, bool) or not isinstance(h_raw, (int, float)) or float(h_raw) <= 0:
                    raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Inline profile type='text' requires positive 'height_mm'.", stage="offline_compile", op_index=idx, op_label=op_label)
                prof["height_mm"] = round(float(h_raw), 3)
                params["profile"] = prof
            elif str(prof.get("type", "")).lower() == "polygon" and isinstance(prof.get("points"), list):
                poly_issues = validate_polygon_points(prof["points"], label=op_label or f"op[{idx}]")
                if poly_issues:
                    raise CreoV2Error(
                        ErrorCode.VALIDATION_ERROR,
                        f"Invalid polygon profile: {poly_issues[0]}",
                        stage="sketch_preflight", op_index=idx, op_label=op_label,
                        fix_hint="Ensure polygon vertices are distinct and edges do not cross.",
                    )
    if canonical_op == "macro:snap_fit" and params.get("molding_strategy") not in ("pass_through_hole", "lifter"):
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR, "macro:snap_fit requires molding_strategy='pass_through_hole' or 'lifter'.",
            stage="offline_compile", op_index=idx, op_label=op_label, guide_topic="toy_macros",
        )
    if canonical_op == "shell":
        thickness = params.get("thickness_mm")
        if thickness is None or isinstance(thickness, bool) or not isinstance(thickness, (int, float)) or thickness <= 0:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Op 'shell' requires positive 'thickness_mm'.", stage="offline_compile", op_index=idx, op_label=op_label, guide_topic="plastic_process")
        spec_list = params.get("spec_thicknesses")
        if isinstance(spec_list, list):
            for s_idx, item in enumerate(spec_list):
                if not isinstance(item, dict):
                    raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"shell.spec_thicknesses[{s_idx}] must be an object.", stage="offline_compile", op_index=idx, op_label=op_label)
                st = item.get("thickness_mm")
                if isinstance(st, bool) or not isinstance(st, (int, float)) or float(st) <= 0:
                    raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"shell.spec_thicknesses[{s_idx}] requires positive 'thickness_mm'.", stage="offline_compile", op_index=idx, op_label=op_label)
                if "face" in item:
                    _validate_selectors_in_value(
                        item["face"], op_index=idx, op_label=op_label, current_revision=current_revision,
                        defined_labels=defined_labels or set(), existing_features=existing_features or set(),
                    )
    if canonical_op == "round":
        var_radii = params.get("variable_radii")
        if isinstance(var_radii, list):
            if len(var_radii) < 2:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "round.variable_radii requires at least 2 control points.", stage="offline_compile", op_index=idx, op_label=op_label)
            for v_idx, pt in enumerate(var_radii):
                if not isinstance(pt, dict):
                    raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"round.variable_radii[{v_idx}] must be an object.", stage="offline_compile", op_index=idx, op_label=op_label)
                t_val = pt.get("t", pt.get("param"))
                r_val = pt.get("radius_mm")
                if isinstance(t_val, bool) or not isinstance(t_val, (int, float)) or not (0.0 <= float(t_val) <= 1.0):
                    raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"round.variable_radii[{v_idx}] requires 't' in [0.0, 1.0].", stage="offline_compile", op_index=idx, op_label=op_label)
                if isinstance(r_val, bool) or not isinstance(r_val, (int, float)) or float(r_val) <= 0.0:
                    raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"round.variable_radii[{v_idx}] requires positive 'radius_mm'.", stage="offline_compile", op_index=idx, op_label=op_label)
    if canonical_op == "surface_offset":
        off_v = params.get("offset_mm", params.get("distance_mm", params.get("distance")))
        if off_v is not None and (isinstance(off_v, bool) or not isinstance(off_v, (int, float)) or float(off_v) <= 0.0):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Op 'surface_offset' requires positive 'offset_mm'/'distance_mm'.", stage="offline_compile", op_index=idx, op_label=op_label)
    if canonical_op in ("surface_thicken", "thicken"):
        thk = params.get("thickness_mm", params.get("thickness"))
        if thk is not None and (isinstance(thk, bool) or not isinstance(thk, (int, float)) or float(thk) <= 0.0):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Op '{canonical_op}' requires positive 'thickness_mm'.", stage="offline_compile", op_index=idx, op_label=op_label)
    if canonical_op == "traj_rib":
        thk = params.get("thickness_mm", params.get("width_mm"))
        if thk is not None and (isinstance(thk, bool) or not isinstance(thk, (int, float)) or float(thk) <= 0.0):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Op 'traj_rib' requires positive 'thickness_mm'.", stage="offline_compile", op_index=idx, op_label=op_label)
    if canonical_op == "helical_sweep":
        pitch = params.get("pitch_mm", params.get("pitch"))
        if pitch is not None and (isinstance(pitch, bool) or not isinstance(pitch, (int, float)) or float(pitch) <= 0.0):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Op 'helical_sweep' requires positive 'pitch_mm'.", stage="offline_compile", op_index=idx, op_label=op_label)
    if canonical_op == "set_accuracy":
        acc = params.get("accuracy_mm", 0.001)
        if isinstance(acc, bool) or not isinstance(acc, (int, float)) or not (1e-5 <= float(acc) <= 0.1):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Op 'set_accuracy' requires accuracy_mm in [0.00001, 0.1].", stage="offline_compile", op_index=idx, op_label=op_label)
    if canonical_op == "mirror_part":
        if not isinstance(params.get("output_path"), str) or not str(params["output_path"]).strip():
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Op 'mirror_part' requires non-empty string 'output_path'.", stage="offline_compile", op_index=idx, op_label=op_label, guide_topic="dsl_ops")
        m_mode = params.get("mode", "shell_pair_mirror")
        if m_mode not in ("shell_pair_mirror", "pure_mirror"):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Invalid mirror_part mode '{m_mode}'. Allowed: shell_pair_mirror, pure_mirror.", stage="offline_compile", op_index=idx, op_label=op_label)
    if canonical_op == "split_bodies":
        if not isinstance(params.get("output_dir"), str) or not str(params["output_dir"]).strip():
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Op 'split_bodies' requires non-empty string 'output_dir'.", stage="offline_compile", op_index=idx, op_label=op_label, guide_topic="dsl_ops")
        s_mode = params.get("mode", "independent")
        if s_mode not in ("independent", "associative"):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Invalid split_bodies mode '{s_mode}'. Allowed: independent, associative.", stage="offline_compile", op_index=idx, op_label=op_label)
    if canonical_op == "split_body":
        if not any(params.get(k) is not None for k in ("split_plane", "plane", "surface", "splitting_object")):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Op 'split_body' requires 'split_plane'/'plane'/'surface'/'splitting_object'.", stage="offline_compile", op_index=idx, op_label=op_label, guide_topic="dsl_ops")
    if canonical_op == "import_geometry":
        if not isinstance(params.get("file_path"), str) or not str(params["file_path"]).strip():
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Op 'import_geometry' requires non-empty string 'file_path'.", stage="offline_compile", op_index=idx, op_label=op_label, guide_topic="dsl_ops")
    if canonical_op == "modify_dim":
        vals = params.get("values")
        if isinstance(vals, list):
            if not vals:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Op 'modify_dim' field 'values' must be non-empty.", stage="offline_compile", op_index=idx, op_label=op_label, guide_topic="dsl_ops")
        else:
            has_tgt = any(params.get(k) is not None for k in ("feature", "symbol", "id", "dim_id"))
            has_val = any(params.get(k) is not None for k in ("value", "value_mm", "new_value", "delta", "delta_mm"))
            if not (has_tgt and has_val):
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Op 'modify_dim' requires target ('feature'/'symbol'/'id') and ('value_mm'/'value'/'delta_mm'), or non-empty 'values' list.", stage="offline_compile", op_index=idx, op_label=op_label, guide_topic="dsl_ops")
    if canonical_op == "replace_surface":
        has_tgt = any(params.get(k) is not None for k in ("replace_face", "target_face", "replaced_face", "face", "selector"))
        has_rep = any(params.get(k) is not None for k in ("with_quilt", "replacement", "replacement_surface", "replacement_quilt", "quilt"))
        if not (has_tgt and has_rep):
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                "Op 'replace_surface' requires both target face ('target_face'/'replace_face') and replacement surface ('replacement'/'with_quilt').",
                stage="offline_compile", op_index=idx, op_label=op_label, guide_topic="dsl_ops",
            )
        if "target_face" not in params:
            for alias in ("replace_face", "replaced_face", "face", "selector"):
                if params.get(alias) is not None:
                    params["target_face"] = params[alias]
                    break
        if "replacement" not in params:
            for alias in ("with_quilt", "replacement_surface", "replacement_quilt", "quilt"):
                if params.get(alias) is not None:
                    params["replacement"] = params[alias]
                    break


def validate_and_normalize_ops(
    ops_input: list[dict[str, Any]] | str,
    *,
    current_revision: int | None = None,
    existing_features: set[str] | None = None,
    preflight_warnings: list[str] | None = None,
) -> list[CompiledOp]:
    """Parse DSL, check op names with difflib suggestions, validate selectors & forward labels."""
    raw_ops = parse_raw_ops(ops_input)
    existing = existing_features or set()

    all_batch_labels: set[str] = set()
    for idx, raw in enumerate(raw_ops):
        lbl = raw.get("label")
        if lbl is not None:
            if not isinstance(lbl, str) or not lbl.strip():
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Invalid empty 'label' at index {idx}.", stage="offline_compile", op_index=idx)
            if lbl in all_batch_labels:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Duplicate op label '{lbl}' at index {idx}.", stage="offline_compile", op_index=idx, op_label=lbl)
            all_batch_labels.add(lbl)

    compiled: list[CompiledOp] = []
    defined_labels: set[str] = set()
    for idx, raw in enumerate(raw_ops):
        op_name = raw.get("op")
        op_label = raw.get("label") if isinstance(raw.get("label"), str) else None
        if not isinstance(op_name, str) or not op_name.strip():
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Operation at index {idx} missing 'op'.", stage="offline_compile", op_index=idx, op_label=op_label, guide_topic="dsl_ops")
        op_clean = op_name.strip()
        if op_clean not in KNOWN_OPS:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR, f"Unknown operation '{op_clean}' at index {idx}.",
                stage="offline_compile", op_index=idx, op_label=op_label, fix_hint=_suggest_op(op_clean), guide_topic="dsl_ops",
            )
        canonical_op = OP_ALIASES.get(op_clean, op_clean)
        nested = raw.get("params")
        if nested is not None and not isinstance(nested, dict):
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Op '{op_clean}' field 'params' must be a dict.", stage="offline_compile", op_index=idx, op_label=op_label)
        params: dict[str, Any] = {**(nested or {}), **{k: v for k, v in raw.items() if k not in ("op", "label", "params")}}

        for k, v in params.items():
            if k in SELECTOR_PARAM_KEYS:
                _validate_selectors_in_value(
                    v, op_index=idx, op_label=op_label, current_revision=current_revision,
                    defined_labels=defined_labels, existing_features=existing,
                )
        _check_string_label_refs(
            params, op_index=idx, op_label=op_label, defined_labels=defined_labels,
            all_batch_labels=all_batch_labels, existing_features=existing,
        )
        _validate_op_specifics(
            canonical_op,
            params,
            idx,
            op_label,
            current_revision=current_revision,
            defined_labels=defined_labels,
            existing_features=existing,
            preflight_warnings=preflight_warnings,
        )

        compiled.append(CompiledOp(index=idx, op=canonical_op, label=op_label, params=params))
        if op_label:
            defined_labels.add(op_label)
    return compiled


def canonical_plan_json(payload: dict[str, Any]) -> str:
    """Deterministic canonical JSON serialization for request_sha256 hashing."""
    return json.dumps(payload, sort_keys=True, ensure_ascii=False, separators=(",", ":"))
