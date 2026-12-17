"""Tests for 100x Turbo Engine upgrades (Levers 1~4: offline preflight, Auto-DFM, project_spec, batch IPC, parallel export, C++ #124 guards)."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest

from creo_v2.adapters.native_pipe.daemon_client import NativePipeCreoEngine
from creo_v2.adapters.workspace.store import LocalWorkspaceStore
from creo_v2.application.assemble_service import AssembleService
from creo_v2.application.dfm_service import DfmService
from creo_v2.application.export_service import ExportService
from creo_v2.application.inspect_service import InspectService
from creo_v2.application.job_manager import JobManager
from creo_v2.application.model_tx_service import ModelTxService
from creo_v2.application.render_service import RenderService
from creo_v2.compiler import (
    Aabb3D,
    AssemblyInstanceSpec,
    ProjectAssemblySpec,
    ProjectPartSpec,
    ToyProjectSpec,
    build_creo_transform_4x4,
    compile_model_plan,
    compile_project_spec,
    estimate_ops_local_bbox,
    harden_ops_for_dfm,
    preflight_assembly_interferences,
)
from creo_v2.domain.errors import CreoV2Error
from creo_v2.domain.models import ModelRef
from tests.v2.fakes import FakeCreoEngine, FakeDfmHeatmapRenderer

REPO_ROOT = Path(__file__).resolve().parents[2]


# ---------------------------------------------------------------------------
# 1. Offline 3D Assembly Preflight & Auto-Shift Solver (assembly_preflight.py)
# ---------------------------------------------------------------------------


def test_assembly_preflight_bbox_estimation_collisions_shifts_and_scale() -> None:
    # Estimate local AABBs across XY/XZ/YZ planes and multiple profile/op types
    ops_xy = [
        {"op": "extrude", "plane": "XY", "offset_mm": 2.0, "profile": {"type": "rect", "center": [5.0, -3.0], "w": 20.0, "h": 10.0}, "depth_mm": 8.0},
        {"op": "extrude", "plane": "XZ", "offset_mm": 4.0, "profile": {"type": "circle", "center": [5.0, 6.0], "diameter_mm": 6.0}, "depth_mm": 5.0},
        {"op": "extrude", "plane": "YZ", "offset_mm": -2.0, "profile": {"type": "polygon", "points": [[0.0, 0.0], [8.0, 0.0], [4.0, 6.0]]}, "depth_mm": 4.0},
        {"op": "revolve", "plane": "XZ", "profile": {"type": "rect", "center": [4.0, 5.0], "w": 4.0, "h": 6.0}},
        {"op": "macro:boss", "plane": "XY", "center": [0.0, 0.0, 2.0], "outer_d_mm": 6.0, "height_mm": 8.0},
        {"op": "macro:gear", "module_mm": 1.0, "teeth": 12, "face_width_mm": 4.0},
    ]
    bb = estimate_ops_local_bbox(ops_xy)
    assert bb is not None
    assert (bb.max[0] - bb.min[0]) >= 14.0 and (bb.max[2] - bb.min[2]) >= 6.0
    assert estimate_ops_local_bbox([]) is None

    # Build 4x4 transform with translation + Euler rotation (and verify ops-based + 4x4 instance estimation)
    trf = build_creo_transform_4x4(translation_mm=(10.0, -5.0, 3.0), rotation_euler_deg=(15.0, 30.0, 90.0))
    assert len(trf) == 4 and trf[3][0] == pytest.approx(10.0) and trf[3][1] == pytest.approx(-5.0)
    rep_ops = preflight_assembly_interferences(
        [
            AssemblyInstanceSpec(instance_id="OPS_A", part_id="PA", ops=ops_xy[:2], fixed=True),
            AssemblyInstanceSpec(instance_id="OPS_B", part_id="PB", ops=ops_xy[:2], transform_4x4=trf),
        ],
        clearance_min_mm=0.1,
    )
    assert rep_ops.instance_count == 2 and len(rep_ops.world_bboxes) == 2

    # Collision + allowlist + low clearance + suggested_shifts -> re-run clears all collisions
    box_a = Aabb3D(min=(0.0, 0.0, 0.0), max=(10.0, 10.0, 10.0))
    box_b = Aabb3D(min=(0.0, 0.0, 0.0), max=(10.0, 10.0, 10.0))
    instances = [
        AssemblyInstanceSpec(instance_id="BASE", part_id="P_BASE", local_bbox=box_a, fixed=True),
        AssemblyInstanceSpec(instance_id="MOVER", part_id="P_MOVER", local_bbox=box_b, translation_mm=(8.0, 0.0, 0.0)),
        AssemblyInstanceSpec(instance_id="CLOSE", part_id="P_CLOSE", local_bbox=box_b, translation_mm=(0.0, 10.02, 0.0)),
        AssemblyInstanceSpec(instance_id="PIN_ALLOW", part_id="P_PIN", local_bbox=Aabb3D(min=(0, 0, 0), max=(2, 2, 2)), translation_mm=(1.0, 1.0, 1.0)),
    ]
    rep = preflight_assembly_interferences(
        instances,
        clearance_min_mm=0.10,
        allowlist=[("BASE", "PIN_ALLOW")],
    )
    assert rep.ok is False
    assert rep.allowed_count >= 1
    assert len(rep.collisions) == 1
    assert len(rep.low_clearances) >= 1
    assert "MOVER" in rep.suggested_shifts
    assert len(rep.clearance_pocket_suggestions) >= 1

    # Applying suggested shift eliminates collision cleanly
    dx, dy, dz = rep.suggested_shifts["MOVER"]
    shifted = [
        instances[0],
        AssemblyInstanceSpec(instance_id="MOVER", part_id="P_MOVER", local_bbox=box_b, translation_mm=(8.0 + dx, dy, dz)),
        AssemblyInstanceSpec(instance_id="PIN_ALLOW", part_id="P_PIN", local_bbox=Aabb3D(min=(0, 0, 0), max=(2, 2, 2)), translation_mm=(1.0, 1.0, 1.0)),
    ]
    rep2 = preflight_assembly_interferences(shifted, clearance_min_mm=0.10, allowlist=[("BASE", "PIN_ALLOW")])
    assert rep2.ok is True and len(rep2.collisions) == 0

    # Additional ops estimation (ring, entities, referenced @sketch, symmetric extrude, XZ/XY revolve)
    ops_extra = [
        {"op": "sketch", "label": "sk_ent", "plane": "XY", "offset_mm": 1.0, "entities": [
            {"type": "line", "start": [0.0, 0.0], "end": [12.0, 0.0]},
            {"type": "polyline", "points": [[12.0, 0.0], [12.0, 8.0], [0.0, 8.0]]},
            {"type": "circle", "center": [6.0, 4.0], "radius": 2.0},
        ]},
        {"op": "extrude", "sketch": "@sk_ent", "direction": "symmetric", "depth_mm": 6.0},
        {"op": "sketch", "label": "sk_rev_xz", "plane": "XZ", "entities": [{"type": "line", "start": [2.0, 0.0], "end": [6.0, 10.0]}]},
        {"op": "revolve", "sketch": "@sk_rev_xz"},
        {"op": "sketch", "label": "sk_rev_xy", "plane": "XY", "entities": [{"type": "line", "start": [1.0, 2.0], "end": [5.0, 6.0]}]},
        {"op": "revolve", "sketch": "@sk_rev_xy"},
        {"op": "extrude", "plane": "XY", "profile": {"type": "ring", "center": [2.0, 2.0], "outer_diameter_mm": 10.0}, "depth_mm": 4.0},
        {"op": "extrude", "plane": "XY", "direction": "negative", "profile": {"type": "circle", "cx": 2.0, "cy": 2.0, "radius": 4.0}, "depth_mm": 6.0},
        {"op": "extrude", "plane": "YZ", "direction": "negative", "profile": {"type": "polygon", "points": [[0, 0], [6, 0], [6, 6], [0, 6]]}, "depth_mm": 4.0},
    ]
    bb_ex = estimate_ops_local_bbox(ops_extra)
    assert bb_ex is not None and (bb_ex.max[0] - bb_ex.min[0]) >= 10.0
    rep_two_free = preflight_assembly_interferences(
        [
            {"instance_id": "FREE_1", "part_id": "P1", "local_bbox": {"min": [0, 0, 0], "max": [10, 10, 10]}},
            {"instance_id": "FREE_2", "part_id": "P2", "local_bbox": {"min": [0, 0, 0], "max": [10, 10, 10]}, "translation_mm": [0, 8, 0]},
            {"instance_id": "FREE_3", "part_id": "P3", "local_bbox": {"min": [0, 0, 0], "max": [10, 10, 10]}, "translation_mm": [0, 0, 8]},
        ],
        clearance_min_mm=0.1,
    )
    assert rep_two_free.ok is False and len(rep_two_free.suggested_shifts) >= 1

    # Sweep-and-prune performance check on 60 non-overlapping instances
    grid = [
        AssemblyInstanceSpec(
            instance_id=f"G_{i}",
            part_id=f"P_{i}",
            local_bbox=Aabb3D(min=(0.0, 0.0, 0.0), max=(5.0, 5.0, 5.0)),
            translation_mm=(float(i * 10), 0.0, 0.0),
        )
        for i in range(60)
    ]
    rep_grid = preflight_assembly_interferences(grid, clearance_min_mm=0.1)
    assert rep_grid.ok is True and rep_grid.instance_count == 60


# ---------------------------------------------------------------------------
# 2. Auto-DFM-Safe Offline Hardening Compiler (dfm_autofix.py)
# ---------------------------------------------------------------------------


def test_dfm_autofix_all_five_rules_and_compile_integration() -> None:
    raw_ops: list[dict[str, Any]] = [
        {"op": "extrude", "label": "main_shell", "plane": "XY", "profile": {"type": "rect", "w": 30.0, "h": 24.0}, "depth_mm": 12.0},
        {"op": "extrude", "label": "pos_draft_bad", "plane": "XY", "profile": {"type": "rect", "w": 8.0, "h": 8.0}, "depth_mm": 6.0, "draft_angle": 2.0},
        {"op": "round", "label": "r_out", "radius_mm": 0.8, "edges": [{"select": "edge", "where": {"role": "outer"}}]},
        {"op": "shell", "label": "sh", "thickness_mm": 0.5, "open_faces": [{"select": "face", "where": {"role": "bottom"}}]},
        {"op": "macro:boss", "label": "b1", "plane": "XY", "center": [0.0, 0.0, 2.0], "outer_d_mm": 8.0, "inner_d_mm": 2.0, "height_mm": 6.0},
        {"op": "macro:rib_network", "label": "r1", "plane": "XY", "rib_t_mm": 1.3, "draft_deg": 0.2, "height_mm": 4.0, "lines": [[[0.0, 0.0], [10.0, 0.0]]]},
    ]
    res = harden_ops_for_dfm(
        raw_ops,
        part_profile="thin_shell",
        material_profile="ABS",
        surface_finish="texture_fine",
        nominal_wall_mm=1.4,
        main_pull_dir=(0.0, 0.0, 1.0),
    )
    assert res.hardened_count >= 5
    # Draft injected as negative on main_shell and inverted to negative on pos_draft_bad
    assert float(res.ops[0]["draft_angle"]) < 0.0
    assert float(res.ops[1]["draft_angle"]) < 0.0
    # Shell lifted >= 0.8 and round lifted >= T + 0.3
    assert float(res.ops[3]["thickness_mm"]) >= 0.8
    assert float(res.ops[2]["radius_mm"]) >= float(res.ops[3]["thickness_mm"]) + 0.3 - 1e-6
    # Boss crater relief / thickness hardened & rib tightened
    assert res.hardened_count >= 5
    assert float(res.ops[5]["rib_t_mm"]) <= 1.4 * 0.65 + 1e-3
    assert float(res.ops[5]["draft_deg"]) >= 0.8

    # Thick unshelled block triggers hotspot warning & thin_shell strict=True raises or records blocked_issues
    thick_ops = [
        {"op": "extrude", "label": "brick", "plane": "XY", "profile": {"type": "rect", "w": 25.0, "h": 25.0}, "depth_mm": 20.0},
    ]
    res_thick = harden_ops_for_dfm(thick_ops, part_profile="thin_shell", nominal_wall_mm=1.4, strict=False)
    assert res_thick.warnings or res_thick.blocked_issues
    res_strict = harden_ops_for_dfm(thick_ops, part_profile="thin_shell", nominal_wall_mm=1.4, strict=True)
    assert res_strict.warnings or res_strict.blocked_issues or res_strict.hardened_count >= 1

    # compile_model_plan(auto_harden=True) integration
    plan = compile_model_plan(raw_ops[:4], part_profile="thin_shell", auto_harden=True, nominal_wall_mm=1.4)
    assert len(plan.hardening_actions) >= 2


# ---------------------------------------------------------------------------
# 3. Declarative Whole-Toy Project Spec Orchestrator (project_spec.py)
# ---------------------------------------------------------------------------


def test_project_spec_compile_topo_mirror_preflight_and_cycle_guard() -> None:
    spec = ToyProjectSpec(
        project_name="TURBO_MECH",
        work_dir="models",
        parts=[
            ProjectPartSpec(
                part_id="shell_r",
                target="models/shell_r.prt",
                mirror_from="shell_l",
                mirror_plane="RIGHT",
                local_bbox_override=Aabb3D(min=(-25.0, -10.0, 0.0), max=(-5.0, 10.0, 12.0)),
            ),
            ProjectPartSpec(
                part_id="shell_l",
                target="models/shell_l.prt",
                part_profile="thin_shell",
                auto_harden=True,
                ops=[
                    {"op": "extrude", "label": "b", "plane": "XY", "profile": {"type": "rect", "center": [15.0, 0.0], "w": 20.0, "h": 20.0}, "depth_mm": 12.0},
                    {"op": "round", "label": "r", "radius_mm": 2.0, "edges": [{"select": "edge", "where": {"role": "outer"}}]},
                    {"op": "shell", "label": "s", "thickness_mm": 1.4, "open_faces": [{"select": "face", "where": {"role": "bottom"}}]},
                ],
            ),
        ],
        assemblies=[
            ProjectAssemblySpec(
                assembly_id="car_asm",
                target="models/car_asm.asm",
                instances=[
                    {"instance_id": "L", "part_id": "shell_l", "fixed": True},
                    {"instance_id": "R", "part_id": "shell_r"},
                ],
            )
        ],
    )
    bundle = compile_project_spec(spec)
    assert bundle.ready_for_execution is True
    assert bundle.build_order.index("shell_l") < bundle.build_order.index("shell_r")
    assert len(bundle.batch_exec_payload["items"]) == 2
    assert len(bundle.batch_dfm_payload["items"]) == 2
    assert len(bundle.assemble_payloads) == 1
    assert bundle.factory_package_payload["mode"] == "factory_package"

    # Dependency cycle must raise CreoV2Error
    bad_cycle = ToyProjectSpec(
        project_name="BAD_CYCLE",
        parts=[
            ProjectPartSpec(part_id="a", target="a.prt", depends_on=["b"]),
            ProjectPartSpec(part_id="b", target="b.prt", depends_on=["a"]),
        ],
    )
    with pytest.raises(CreoV2Error):
        compile_project_spec(bad_cycle)

    # fail_on_collision=True blocks overlapping assembly offline
    bad_col = ToyProjectSpec(
        project_name="BAD_COL",
        parts=[
            ProjectPartSpec(part_id="p1", target="p1.prt", local_bbox_override=Aabb3D(min=(0, 0, 0), max=(10, 10, 10))),
            ProjectPartSpec(part_id="p2", target="p2.prt", local_bbox_override=Aabb3D(min=(0, 0, 0), max=(10, 10, 10))),
        ],
        assemblies=[
            ProjectAssemblySpec(
                assembly_id="hit",
                target="hit.asm",
                instances=[
                    {"instance_id": "i1", "part_id": "p1", "fixed": True},
                    {"instance_id": "i2", "part_id": "p2", "translation_mm": [2.0, 0.0, 0.0]},
                ],
            )
        ],
    )
    with pytest.raises(CreoV2Error):
        compile_project_spec(bad_col, fail_on_collision=True)


# ---------------------------------------------------------------------------
# 4. Daemon Client & All 5 Application Services Batch / Parallel Turbo Paths
# ---------------------------------------------------------------------------


def test_daemon_client_and_services_100x_batch_and_parallel_paths(tmp_path: Path) -> None:
    # A. NativePipeCreoEngine transport coverage for v2_batch_exec / v2_batch_dfm / v2_batch_inspect / memory_fast
    seen_cmds: list[str] = []

    def _mock_transport(
        _pipe: str, req: dict[str, Any], _connect_ms: int, _timeout_s: float
    ) -> dict[str, Any]:
        cmd = str(req.get("cmd") or req.get("action") or "")
        seen_cmds.append(cmd)
        if cmd == "v2_batch_exec":
            return {
                "ok": True,
                "data": {
                    "total": 2,
                    "succeeded": 2,
                    "failed": 0,
                    "stopped_early": False,
                    "verify_mode": "memory_fast",
                    "elapsed_ms": 42,
                    "results": [
                        {"index": 0, "target": "p1.prt", "cmd": "v2_exec_plan", "ok": True, "elapsed_ms": 20, "data": {"model": {"ref": "p1.prt", "state_hash": "h1"}, "summary": {"volume_mm3": 1200.0}}},
                        {"index": 1, "target": "p2.prt", "cmd": "v2_mirror_part", "ok": True, "elapsed_ms": 22, "data": {"model": {"ref": "p2.prt", "state_hash": "h2"}, "summary": {"volume_mm3": 1200.0}}},
                    ],
                },
            }
        if cmd == "v2_batch_dfm":
            return {
                "ok": True,
                "data": {
                    "total": 2,
                    "succeeded": 2,
                    "failed": 0,
                    "stopped_early": False,
                    "pass_count": 2,
                    "warn_count": 0,
                    "fail_count": 0,
                    "elapsed_ms": 35,
                    "results": [
                        {"index": 0, "target": "p1.prt", "ok": True, "elapsed_ms": 17, "pull_opt": {"recommended_pull_dir": [0, 0, 1]}, "data": {"verdict": "PASS", "defects": []}},
                        {"index": 1, "target": "p2.prt", "ok": True, "elapsed_ms": 18, "data": {"verdict": "PASS", "defects": []}},
                    ],
                },
            }
        if cmd == "v2_batch_inspect":
            return {
                "ok": True,
                "data": {
                    "total": 2,
                    "succeeded": 2,
                    "failed": 0,
                    "stopped_early": False,
                    "elapsed_ms": 12,
                    "results": [
                        {"index": 0, "target": "p1.prt", "level": "summary", "ok": True, "elapsed_ms": 6, "data": {"summary": {"features": 5}}},
                        {"index": 1, "target": "p2.prt", "level": "summary", "ok": True, "elapsed_ms": 6, "data": {"summary": {"features": 4}}},
                    ],
                },
            }
        return {"ok": True, "data": {"model": {"ref": "p1.prt", "state_hash": "h1"}, "summary": {"volume_mm3": 1000.0}, "verified": {"verify_mode": "memory_fast"}}}

    client = NativePipeCreoEngine(REPO_ROOT, transport=_mock_transport, auto_spawn=False)
    be = client.batch_exec(
        [{"target": "p1.prt", "create": True, "ops": []}, {"target": "p2.prt", "cmd": "v2_mirror_part", "output_path": "p2.prt"}],
        work_dir=str(tmp_path),
        verify_mode="memory_fast",
    )
    assert be.succeeded == 2 and be.verify_mode == "memory_fast"
    bd = client.batch_dfm([{"target": "p1.prt"}, {"target": "p2.prt"}], work_dir=str(tmp_path), auto_optimize_pull=True)
    assert bd.pass_count == 2
    bi = client.batch_inspect([{"target": "p1.prt"}, {"target": "p2.prt"}], level="summary", work_dir=str(tmp_path))
    assert bi.succeeded == 2
    ep = client.execute_plan(ModelRef.parse("p1.prt"), create=True, model_type="part", ops=[], verify_mode="memory_fast")
    assert ep.ok is True
    assert {"v2_batch_exec", "v2_batch_dfm", "v2_batch_inspect", "v2_exec_plan"} <= set(seen_cmds)

    # B. Service-level batch & parallel orchestration via FakeCreoEngine
    store = LocalWorkspaceStore(tmp_path)
    engine = FakeCreoEngine()
    jobs = JobManager()

    tx_svc = ModelTxService(engine, store, jobs)
    # Single memory_fast + auto_harden
    r_single = tx_svc.execute_model_tx(
        target="models/single_fast.prt",
        create=True,
        part_profile="thin_shell",
        verify_mode="memory_fast",
        auto_harden=True,
        ops=[
            {"op": "extrude", "label": "b", "plane": "XY", "profile": {"type": "rect", "w": 24.0, "h": 20.0}, "depth_mm": 10.0},
            {"op": "round", "label": "r", "radius_mm": 1.0, "edges": [{"select": "edge", "where": {"role": "outer"}}]},
            {"op": "shell", "label": "s", "thickness_mm": 1.4, "open_faces": [{"select": "face", "where": {"role": "bottom"}}]},
        ],
    )
    assert r_single["ok"] is True

    # Batch model build (2 parts + mirror_part + dry_run + verify dict + progress_cb + error isolation)
    prog_events: list[tuple[str, float]] = []
    r_dry_batch = tx_svc.execute_model_tx(
        batch=[
            {
                "target": "models/dry_b1.prt",
                "create": True,
                "part_profile": "raw",
                "ops": [{"op": "extrude", "label": "db1", "plane": "XY", "profile": {"type": "rect", "w": 12.0, "h": 10.0}, "depth_mm": 5.0}],
            }
        ],
        dry_run=True,
        verify={"verify_mode": "memory_fast", "auto_harden": True},
        progress_cb=lambda s, p: prog_events.append((s, p)),
    )
    assert r_dry_batch["ok"] is True and r_dry_batch.get("dry_run") is True

    with pytest.raises(CreoV2Error):
        tx_svc.execute_model_tx(batch=[])
    r_batch_m = tx_svc.execute_model_tx(
        batch=[
            {
                "target": "models/b_part_1.prt",
                "create": True,
                "part_profile": "raw",
                "ops": [{"op": "extrude", "label": "b1", "plane": "XY", "profile": {"type": "rect", "w": 16.0, "h": 12.0}, "depth_mm": 6.0}],
            },
            {
                "target": "models/b_part_2.prt",
                "create": True,
                "part_profile": "raw",
                "ops": [{"op": "extrude", "label": "b2", "plane": "XY", "profile": {"type": "rect", "w": 14.0, "h": 10.0}, "depth_mm": 6.0}],
            },
            {
                "target": "models/b_part_1.prt",
                "part_profile": "raw",
                "ops": [{"op": "mirror_part", "output_path": "models/b_part_1_r.prt", "mirror_plane": "RIGHT"}],
            },
            {
                "target": "models/b_part_1.prt",
                "part_profile": "raw",
                "ops": [{"op": "split_bodies", "output_dir": "models/splits"}],
            },
        ],
        verify_mode="memory_fast",
        progress_cb=lambda s, p: prog_events.append((s, p)),
    )
    assert r_batch_m["ok"] is True and r_batch_m["succeeded"] >= 3

    # Fallback path when engine's batch_* returns non-EngineBatch*Result (triggers graceful per-item fallback)
    class _NoBatchProxy:
        def __init__(self, inner: FakeCreoEngine) -> None:
            self._inner = inner

        def batch_exec(self, *args: Any, **kwargs: Any) -> Any:
            return None

        def batch_dfm(self, *args: Any, **kwargs: Any) -> Any:
            return None

        def batch_inspect(self, *args: Any, **kwargs: Any) -> Any:
            return None

        def __getattr__(self, name: str) -> Any:
            return getattr(self._inner, name)

    no_batch_eng: Any = _NoBatchProxy(engine)
    tx_fb = ModelTxService(no_batch_eng, store, jobs)
    r_fb_m = tx_fb.execute_model_tx(
        batch=[
            {
                "target": "models/fb_part_1.prt",
                "create": True,
                "part_profile": "raw",
                "ops": [{"op": "extrude", "label": "fb1", "plane": "XY", "profile": {"type": "rect", "w": 10.0, "h": 10.0}, "depth_mm": 5.0}],
            }
        ],
        verify_mode="memory_fast",
    )
    assert r_fb_m["ok"] is True and r_fb_m["succeeded"] == 1

    # Batch inspect (native + dict items + fallback + invalid empty)
    insp_svc = InspectService(engine, store)
    with pytest.raises(CreoV2Error):
        insp_svc.inspect(batch_targets=[])
    r_bi = insp_svc.inspect(
        batch_targets=[
            "models/b_part_1.prt",
            {"target": "models/b_part_2.prt", "level": "tree"},
            {"target": "models/b_part_2.prt", "level": "mass"},
            {"target": "models/b_part_2.prt", "level": "interference"},
        ],
        level="summary",
    )
    assert r_bi["ok"] is True and r_bi["succeeded"] == 4
    r_bi_fb = InspectService(no_batch_eng, store).inspect(
        batch_targets=["models/b_part_1.prt", {"target": "models/b_part_2.prt", "level": "tree"}],
        level="summary",
    )
    assert r_bi_fb["ok"] is True and r_bi_fb["succeeded"] == 2

    # Batch DFM with optimize_pull_dir + parallel heatmap rendering + FAIL part tracking + fallback
    dfm_svc = DfmService(engine, store, heatmap_renderer=FakeDfmHeatmapRenderer())
    with pytest.raises(CreoV2Error):
        dfm_svc.audit(batch_targets=[])
    r_bd = dfm_svc.audit(
        batch_targets=[
            "models/b_part_1.prt",
            {
                "target": "models/b_part_2.prt",
                "material": "POM",
                "surface_finish": "polish",
                "nominal_wall_mm": 1.5,
                "main_pull_dir": [1.0, 0.0, 0.0],
                "slider_dirs": [[0.0, 1.0, 0.0]],
            },
        ],
        optimize_pull_dir=True,
        render_heatmap=True,
        checks={"apply_recommended_sliders": True},
        progress_cb=lambda s, p: prog_events.append((s, p)),
    )
    assert r_bd.payload["ok"] is True and r_bd.payload["succeeded"] == 2

    # Cover batch DFM FAIL-part path + fallback FAIL path
    engine.force_dfm_fail = True
    try:
        r_bd_fail = dfm_svc.audit(
            batch_targets=["models/b_part_1.prt"],
            optimize_pull_dir=False,
            render_heatmap=False,
        )
        assert r_bd_fail.payload["fail_count"] >= 1
        r_bd_fb_fail = DfmService(no_batch_eng, store, heatmap_renderer=FakeDfmHeatmapRenderer()).audit(
            batch_targets=["models/b_part_1.prt"],
            optimize_pull_dir=False,
            render_heatmap=True,
        )
        assert r_bd_fb_fail.payload["fail_count"] >= 1
    finally:
        engine.force_dfm_fail = False

    # Cover batch_exec partial failure isolation + fallback error path
    engine.fail_next_exec = CreoV2Error(
        __import__("creo_v2.domain.errors", fromlist=["ErrorCode"]).ErrorCode.REGEN_FAILED,
        "forced batch item error",
        stage="exec_plan",
    )
    r_batch_err = tx_svc.execute_model_tx(
        batch=[
            {
                "target": "models/b_err_1.prt",
                "create": True,
                "part_profile": "raw",
                "ops": [{"op": "extrude", "label": "e1", "plane": "XY", "profile": {"type": "rect", "w": 10.0, "h": 10.0}, "depth_mm": 4.0}],
            },
            {
                "target": "models/b_ok_2.prt",
                "create": True,
                "part_profile": "raw",
                "ops": [{"op": "extrude", "label": "e2", "plane": "XY", "profile": {"type": "rect", "w": 10.0, "h": 10.0}, "depth_mm": 4.0}],
            },
        ],
        verify_mode="memory_fast",
    )
    assert r_batch_err["failed"] == 1 and r_batch_err["succeeded"] == 1

    r_bd_fb = DfmService(no_batch_eng, store, heatmap_renderer=FakeDfmHeatmapRenderer()).audit(
        batch_targets=["models/b_part_1.prt"],
        optimize_pull_dir=False,
        render_heatmap=True,
    )
    assert r_bd_fb.payload["ok"] is True and r_bd_fb.payload["succeeded"] == 1

    # AssembleService offline 0-Creo preflight dry_run & block_on_collision
    asm_svc = AssembleService(engine, store, jobs)
    pf_dry = asm_svc.execute_assemble(
        target="models/pf_asm.asm",
        create=True,
        preflight={
            "dry_run": True,
            "clearance_min_mm": 0.1,
            "instances": [
                {"instance_id": "A", "part_id": "P1", "local_bbox": {"min": [0, 0, 0], "max": [10, 10, 10]}, "fixed": True},
                {"instance_id": "B", "part_id": "P2", "local_bbox": {"min": [0, 0, 0], "max": [10, 10, 10]}, "translation_mm": [5, 0, 0]},
            ],
        },
    )
    assert pf_dry["ok"] is False and pf_dry.get("preflight_only") is True and pf_dry.get("collisions_count", 1) >= 1
    with pytest.raises(CreoV2Error):
        asm_svc.execute_assemble(
            target="models/pf_asm.asm",
            create=True,
            actions=[{"action": "place", "component": "models/b_part_1.prt", "instance_name": "A", "fixed": True}],
            preflight={
                "dry_run": False,
                "block_on_collision": True,
                "instances": [
                    {"instance_id": "A", "part_id": "P1", "local_bbox": {"min": [0, 0, 0], "max": [10, 10, 10]}, "fixed": True},
                    {"instance_id": "B", "part_id": "P2", "local_bbox": {"min": [0, 0, 0], "max": [10, 10, 10]}, "translation_mm": [2, 0, 0]},
                ],
            },
        )

    # Parallel factory_package using batch_dfm + ThreadPoolExecutor heatmaps AND non-batch fallback
    exp_svc = ExportService(engine, store, dfm_svc=dfm_svc, render_svc=RenderService(engine, store))
    pkg_dir = tmp_path / "turbo_pkg"
    pkg = exp_svc.export(
        target="top_turbo.asm",
        mode="factory_package",
        output_dir=str(pkg_dir),
        bom_metadata={"product_name": "TURBO_TEST", "include_drawings": False, "include_exploded_views": False},
    )
    assert pkg["ok"] is True

    # Non-batch fallback inside ExportService + daemon_client batch error-item parsing
    exp_fb = ExportService(no_batch_eng, store, dfm_svc=DfmService(no_batch_eng, store, heatmap_renderer=FakeDfmHeatmapRenderer()), render_svc=RenderService(no_batch_eng, store))
    pkg_fb = exp_fb.export(
        target="top_turbo.asm",
        mode="factory_package",
        output_dir=str(tmp_path / "turbo_pkg_fb"),
        bom_metadata={"product_name": "TURBO_FB", "include_drawings": False, "include_exploded_views": False},
    )
    assert pkg_fb["ok"] is True

    def _err_batch_transport(
        _pipe: str, req: dict[str, Any], _connect_ms: int, _timeout_s: float
    ) -> dict[str, Any]:
        cmd = str(req.get("cmd") or req.get("action") or "")
        if cmd == "v2_batch_exec":
            return {"ok": True, "data": {"total": 1, "succeeded": 0, "failed": 1, "stopped_early": True, "verify_mode": "reload", "elapsed_ms": 5, "results": [{"index": 0, "target": "bad.prt", "ok": False, "error": {"code": "REGEN_FAILED", "message": "boom"}}]}}
        if cmd == "v2_batch_dfm":
            return {"ok": True, "data": {"total": 1, "succeeded": 0, "failed": 1, "pass_count": 0, "warn_count": 0, "fail_count": 0, "elapsed_ms": 5, "results": [{"index": 0, "target": "bad.prt", "ok": False, "error": {"code": "REGEN_FAILED", "message": "boom"}}]}}
        if cmd == "v2_batch_inspect":
            return {"ok": True, "data": {"total": 1, "succeeded": 0, "failed": 1, "elapsed_ms": 5, "results": [{"index": 0, "target": "bad.prt", "level": "summary", "ok": False, "error": {"code": "NOT_FOUND", "message": "missing"}}]}}
        return {"ok": True, "data": {}}

    err_client = NativePipeCreoEngine(REPO_ROOT, transport=_err_batch_transport, auto_spawn=False)
    assert err_client.batch_exec([{"target": "bad.prt", "ops": []}], stop_on_error=True).failed == 1
    assert err_client.batch_dfm([{"target": "bad.prt"}], stop_on_error=True).failed == 1
    assert err_client.batch_inspect([{"target": "bad.prt"}], stop_on_error=True).failed == 1

    # Also exercise error rows returned from batch_dfm / batch_inspect inside services
    assert DfmService(err_client, store).audit(batch_targets=["bad.prt"]).payload["failed"] == 1
    assert InspectService(err_client, store).inspect(batch_targets=["bad.prt"])["failed"] == 1


# ---------------------------------------------------------------------------
# 5. C++ Static Guards for #124 P0 Fixes & 100x Batch Routes
# ---------------------------------------------------------------------------


def test_cpp_100x_batch_routes_and_p0_guards() -> None:
    export_cpp = (REPO_ROOT / "native" / "v2_export.cpp").read_text(encoding="utf-8")
    for route in ("v2_batch_exec", "v2_batch_dfm", "v2_batch_inspect"):
        assert route in export_cpp, f"{route} missing in v2_export.cpp"

    asm_h = (REPO_ROOT / "native" / "v2_asm_internal.h").read_text(encoding="utf-8")
    assert "compute_assembly_interference_exact_for_asm" in asm_h
    assert "is_drawing_window" in asm_h

    insp_cpp = (REPO_ROOT / "native" / "v2_inspect.cpp").read_text(encoding="utf-8")
    assert "compute_assembly_interference_exact_for_asm" in insp_cpp
    assert "owner_verified" in insp_cpp
    assert "ProFitGlobalinterferenceCompute(" not in insp_cpp

    exec_cpp = (REPO_ROOT / "native" / "v2_exec.cpp").read_text(encoding="utf-8")
    assert "memory_fast" in exec_cpp and "handle_v2_batch_exec" in exec_cpp

    dwg_cpp = (REPO_ROOT / "native" / "v2_drawing.cpp").read_text(encoding="utf-8")
    assert "ProWindowCurrentClose(" not in dwg_cpp, "ProWindowCurrentClose triggers uitools_sh AV in Creo 12.4"
    assert "find_non_drawing_window" in dwg_cpp
    assert "find_non_drawing_window" in asm_h

    dfm_cpp = (REPO_ROOT / "native" / "v2_dfm.cpp").read_text(encoding="utf-8")
    assert "owned_tess" not in dfm_cpp, "Never cache raw ProSurfaceTessellationData* across ProMdlErase (UAF crash)"
    assert "ProPartTessellationFree(" in dfm_cpp


def test_100x_batch_edge_branches_and_project_compiler_guards(tmp_path: Path) -> None:
    """Exercise remaining high-value validation & orchestration branches for 100x compiler & services."""
    # 1. project_spec validation & multi-plane mirror / macro / transform_sequence / collision block
    with pytest.raises(CreoV2Error):
        compile_project_spec(
            {
                "project_name": "dup_id",
                "parts": [
                    {"part_id": "a", "target": "a.prt", "part_profile": "raw", "ops": [{"op": "extrude", "plane": "XY", "profile": {"type": "rect", "w": 10, "h": 10}, "depth_mm": 5}]},
                    {"part_id": "a", "target": "a2.prt", "part_profile": "raw", "ops": [{"op": "extrude", "plane": "XY", "profile": {"type": "rect", "w": 10, "h": 10}, "depth_mm": 5}]},
                ],
            }
        )
    with pytest.raises(CreoV2Error):
        compile_project_spec(
            {
                "project_name": "bad_dep",
                "parts": [
                    {"part_id": "a", "target": "a.prt", "part_profile": "raw", "depends_on": ["ghost"], "ops": [{"op": "extrude", "plane": "XY", "profile": {"type": "rect", "w": 10, "h": 10}, "depth_mm": 5}]},
                ],
            }
        )
    with pytest.raises(CreoV2Error):
        compile_project_spec({"project_name": "empty_ops", "parts": [{"part_id": "a", "target": "a.prt", "part_profile": "raw", "ops": []}]})
    with pytest.raises(CreoV2Error):
        compile_project_spec(
            {
                "project_name": "undecl_asm_part",
                "parts": [{"part_id": "a", "target": "a.prt", "part_profile": "raw", "ops": [{"op": "extrude", "plane": "XY", "profile": {"type": "rect", "w": 10, "h": 10}, "depth_mm": 5}]}],
                "assemblies": [{"assembly_id": "top", "target": "top.asm", "instances": [{"part_id": "missing_p"}]}],
            }
        )

    bundle = compile_project_spec(
        {
            "project_name": "multi_mirror_macro",
            "work_dir": str(tmp_path),
            "parts": [
                {
                    "part_id": "base",
                    "target": "base.prt",
                    "part_profile": "thin_shell",
                    "auto_harden": True,
                    "local_bbox_override": {"min": [2.0, 2.0, 0.0], "max": [18.0, 14.0, 8.0]},
                    "ops": [
                        {"op": "extrude", "label": "b", "plane": "XY", "profile": {"type": "rect", "center": [10.0, 8.0], "w": 16.0, "h": 12.0}, "depth_mm": 8.0},
                        {"op": "round", "label": "r_out", "radius_mm": 1.0, "edges": [{"select": "edge", "where": {"role": "outer"}}]},
                        {"op": "shell", "label": "sh", "thickness_mm": 1.4, "open_faces": [{"select": "face", "where": {"role": "bottom"}}]},
                        {"op": "macro:boss", "label": "boss1", "plane": "XY", "center": [10.0, 8.0], "height_mm": 6.0, "screw_size": "M2.0"},
                    ],
                },
                {"part_id": "mir_f", "target": "mir_f.prt", "mirror_from": "base", "mirror_plane": "FRONT"},
                {"part_id": "mir_t", "target": "mir_t.prt", "mirror_from": "base", "mirror_plane": "TOP"},
            ],
            "assemblies": [
                {
                    "assembly_id": "full_asm",
                    "target": "full.asm",
                    "instances": [
                        {"part_id": "base", "instance_id": "B0", "translation_mm": [0.0, 0.0, 0.0], "fixed": True},
                        {"part_id": "mir_f", "instance_id": "MF", "translation_mm": [0.0, -30.0, 0.0]},
                        {"part_id": "mir_t", "instance_id": "MT", "local_bbox": {"min": [40.0, 0.0, 0.0], "max": [56.0, 12.0, 8.0]}},
                    ],
                    "transform_sequence": {"stages": [{"name": "fold", "joints": []}]},
                }
            ],
        },
        fail_on_collision=True,
    )
    assert bundle.ready_for_execution is True
    assert bundle.assemble_payloads[0]["transform_sequence"]["stages"][0]["name"] == "fold"
    assert len(bundle.batch_exec_payload["items"]) == 3

    with pytest.raises(CreoV2Error):
        compile_project_spec(
            {
                "project_name": "block_col",
                "parts": [
                    {"part_id": "p1", "target": "p1.prt", "part_profile": "raw", "local_bbox_override": {"min": [0, 0, 0], "max": [10, 10, 10]}, "ops": [{"op": "extrude", "plane": "XY", "profile": {"type": "rect", "w": 10, "h": 10}, "depth_mm": 10}]},
                    {"part_id": "p2", "target": "p2.prt", "part_profile": "raw", "local_bbox_override": {"min": [0, 0, 0], "max": [10, 10, 10]}, "ops": [{"op": "extrude", "plane": "XY", "profile": {"type": "rect", "w": 10, "h": 10}, "depth_mm": 10}]},
                ],
                "assemblies": [
                    {
                        "assembly_id": "col_asm",
                        "target": "col.asm",
                        "instances": [
                            {"part_id": "p1", "translation_mm": [0, 0, 0], "fixed": True},
                            {"part_id": "p2", "translation_mm": [2, 0, 0]},
                        ],
                    }
                ],
            },
            fail_on_collision=True,
        )

    # 2. InspectService & DfmService validation + multi-level batch_inspect branches
    store = LocalWorkspaceStore(tmp_path)
    engine = FakeCreoEngine()
    insp_svc = InspectService(engine, store)
    dfm_svc = DfmService(engine, store, heatmap_renderer=FakeDfmHeatmapRenderer())

    with pytest.raises(CreoV2Error):
        insp_svc.inspect()
    with pytest.raises(CreoV2Error):
        insp_svc.batch_inspect(targets=[])
    with pytest.raises(CreoV2Error):
        insp_svc.batch_inspect(targets=["a.prt"], level="invalid_level")
    with pytest.raises(CreoV2Error):
        insp_svc.batch_inspect(targets=[{"level": "summary"}])
    with pytest.raises(CreoV2Error):
        insp_svc.batch_inspect(targets=[{"target": "a.prt", "level": "bad_lvl"}])

    res_bi_levels = insp_svc.batch_inspect(
        targets=[
            {"target": "top_turbo.asm", "level": "interference"},
            {"target": "top_turbo.asm", "level": "mass"},
            {"target": "top_turbo.asm", "level": "tree"},
        ],
        level="summary",
    )
    assert res_bi_levels["ok"] is True and len(res_bi_levels["items"]) == 3
    assert "interference_count" in res_bi_levels["items"][0]
    assert res_bi_levels["items"][1]["level"] == "mass"
    assert res_bi_levels["items"][2]["level"] == "tree"

    with pytest.raises(CreoV2Error):
        dfm_svc.audit()
    with pytest.raises(CreoV2Error):
        dfm_svc.audit(target="p.prt", main_pull_dir=None, optimize_pull_dir=False)
    with pytest.raises(CreoV2Error):
        dfm_svc.audit(target="p.prt", main_pull_dir=[0, 0, 1], surface_finish="invalid_finish")  # type: ignore[arg-type]

    evts: list[tuple[str, float]] = []
    opt_out = dfm_svc.audit(
        target="models/opt_test.prt",
        optimize_pull_dir=True,
        checks={"candidate_dirs": [[0, 0, 1], [1, 0, 0]], "allow_sliders": True},
        render_heatmap=True,
        progress_cb=lambda s, p: evts.append((s, p)),
    )
    assert opt_out.payload["ok"] is True and opt_out.image_bytes is not None and len(evts) >= 2

    checks_batch = dfm_svc.audit(
        checks={
            "batch_targets": [
                {"target": "models/b1.prt", "main_pull_dir": [0, 0, 1], "slider_dirs": [[1, 0, 0]]},
                "models/b2.prt",
            ],
            "auto_optimize_pull": True,
            "apply_recommended_sliders": True,
        },
        render_heatmap=False,
    )
    assert checks_batch.payload["ok"] is True and checks_batch.payload["succeeded"] == 2


def test_dfm_heatmap_warn_badge_and_six_view_visual_diff(tmp_path: Path) -> None:
    """Verify #158 upgrades: WARN-only deep_slot renders amber WARN badge + 6-view visual diff grid."""
    import io

    from PIL import Image, ImageDraw

    from creo_v2.adapters.reverse_ext import (
        SoftwareDfmHeatmapRenderer,
        compute_six_view_visual_diff,
    )
    from creo_v2.adapters.reverse_ext.dfm_heatmap import _resolve_banner_metrics
    from creo_v2.domain.dfm_rules import DfmFinding, DfmSeverity, MoldComplexityEstimate
    from creo_v2.ports.dfm_heatmap import DfmHeatmapRequest, DfmMeshScalars

    mesh = DfmMeshScalars(
        vertices=[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]],
        triangles=[[0, 1, 2]],
        tri_normals=[[0.0, 0.0, 1.0]],
        tri_draft_deg=[2.0],
        tri_thickness_mm=[1.4],
        tri_steel_gap_mm=[1.2],
        tri_flags=[0],
    )
    warn_only_findings = [
        DfmFinding(
            category="deep_slot",
            severity=DfmSeverity.WARNING,
            message="Deep narrow slot warning",
            measured_value=5.4,
            limit_value=5.0,
            anchor_point=(2.0, 2.0, 0.0),
        )
        for _ in range(4)
    ]
    req_warn = DfmHeatmapRequest(
        model_name="TEST_WARN_SLOT",
        nominal_wall_mm=1.4,
        min_draft_deg=1.0,
        main_pull_dir=(0.0, 0.0, 1.0),
        mesh=mesh,
        findings=warn_only_findings,
        complexity=MoldComplexityEstimate(thin_steel_zones=4),
    )
    verdict, _col, kpi = _resolve_banner_metrics(req_warn)
    assert verdict == "WARN"
    assert "ThinSteel:0" in kpi and "DeepSlot(W):4" in kpi

    hm_out = SoftwareDfmHeatmapRenderer().render_heatmap(req_warn)
    assert 0 < len(hm_out.image_bytes) <= 150 * 1024
    img = Image.open(io.BytesIO(hm_out.image_bytes)).convert("RGB")
    # Top-right status badge around (width-78, 25) must be amber yellow, NOT red!
    px_val = img.getpixel((img.width - 78, 25))
    assert isinstance(px_val, tuple) and len(px_val) >= 3
    r, g, b = int(px_val[0]), int(px_val[1]), int(px_val[2])
    assert r > 200 and g > 170 and b < 120, f"Expected amber WARN badge, got RGB=({r},{g},{b})"

    # PASS (no findings, zero complexity) & FAIL (explicit thin_steel FAIL)
    req_pass = DfmHeatmapRequest(
        model_name="TEST_PASS",
        nominal_wall_mm=1.4,
        min_draft_deg=1.0,
        main_pull_dir=(0.0, 0.0, 1.0),
        mesh=mesh,
        findings=[],
        complexity=MoldComplexityEstimate(),
    )
    assert _resolve_banner_metrics(req_pass)[0] == "PASS"

    req_fail = DfmHeatmapRequest(
        model_name="TEST_FAIL",
        nominal_wall_mm=1.4,
        min_draft_deg=1.0,
        main_pull_dir=(0.0, 0.0, 1.0),
        mesh=mesh,
        findings=[
            DfmFinding(category="thin_steel", severity=DfmSeverity.FAIL, message="Blade < 0.8mm", measured_value=0.5, limit_value=0.8)
        ],
        complexity=MoldComplexityEstimate(thin_steel_zones=1),
    )
    fv, _, fkpi = _resolve_banner_metrics(req_fail)
    assert fv == "FAIL" and "ThinSteel:1" in fkpi

    # Six-view quantitative visual diff
    ref_dir = tmp_path / "ref_views"
    ren_dir = tmp_path / "ren_views"
    ref_dir.mkdir()
    ren_dir.mkdir()
    views = ("front", "back", "left", "right", "top", "bottom")
    ref_map: dict[str, Path] = {}
    ren_map: dict[str, Path] = {}
    for v in views:
        im_r = Image.new("RGB", (240, 180), (245, 245, 245))
        ImageDraw.Draw(im_r).rectangle((50, 40, 190, 140), fill=(60, 70, 90))
        rp = ref_dir / f"{v}.png"
        im_r.save(rp)
        ref_map[v] = rp

        im_c = Image.new("RGB", (240, 180), (245, 245, 245))
        if v == "back":
            # Intentionally distort 'back' view to verify worst_view pinpointing
            ImageDraw.Draw(im_c).rectangle((30, 20, 210, 160), fill=(80, 90, 110))
        else:
            ImageDraw.Draw(im_c).rectangle((52, 41, 188, 139), fill=(80, 90, 110))
        cp = ren_dir / f"{v}.png"
        im_c.save(cp)
        ren_map[v] = cp

    out_diff = tmp_path / "six_diff"
    sv = compute_six_view_visual_diff(ref_map, ren_map, out_dir=out_diff)
    assert sv.views_compared == list(views)
    assert sv.worst_view == "back"
    assert sv.mean_iou > 0.80 and sv.min_iou < sv.mean_iou
    assert sv.grid_overlay_path is not None and Path(sv.grid_overlay_path).is_file()
    assert 0 < sv.grid_size_bytes <= 150 * 1024
    assert len(sv.summary_suggestions) >= 1

    with pytest.raises(CreoV2Error):
        compute_six_view_visual_diff({"front": ref_map["front"]}, {"top": ren_map["top"]})
