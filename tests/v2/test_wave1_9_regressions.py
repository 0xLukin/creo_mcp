"""Wave 1~9 field-driven general regression tests (IT-001 through IT-030)."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest
from PIL import Image, ImageDraw

from creo_v2.adapters.native_pipe.daemon_client import NativePipeCreoEngine
from creo_v2.adapters.workspace.store import LocalWorkspaceStore
from creo_v2.application.assemble_service import AssembleService
from creo_v2.application.dfm_service import DfmService
from creo_v2.application.export_service import ExportService
from creo_v2.application.inspect_service import (
    MAX_SUMMARY_ENVELOPE_BYTES,
    InspectService,
    _json_bytes,
)
from creo_v2.application.job_manager import JobManager
from creo_v2.application.model_tx_service import ModelTxService
from creo_v2.application.recover_service import RecoverService
from creo_v2.application.render_service import RenderService, _tight_crop_uniform_bg
from creo_v2.compiler import compile_model_plan
from creo_v2.compiler.healing_compiler import plan_surgical_heal
from creo_v2.compiler.plastic_process import check_plastic_process
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.models import LockState, ModelIdentity, ModelRef, ModelSummary
from creo_v2.mcp.bootstrap import build_container
from creo_v2.ports.creo_engine import EngineInspectResult
from tests.v2.fakes import FakeCreoEngine, FakeDfmHeatmapRenderer

REPO_ROOT = Path(__file__).resolve().parents[2]


# ---------------------------------------------------------------------------
# IT-001: Separate external workspace_root from MCP installed repo_root
# ---------------------------------------------------------------------------


def test_it001_bootstrap_splits_workspace_and_repo_root(tmp_path: Path) -> None:
    ext_ws = tmp_path / "external_toy_project"
    ext_ws.mkdir()
    container = build_container(workspace_root=ext_ws, repo_root=REPO_ROOT)
    assert container.workspace_root == ext_ws.resolve()
    assert container.repo_root == REPO_ROOT.resolve()
    assert container.store.root_dir() == ext_ws.resolve()


# ---------------------------------------------------------------------------
# IT-003 & IT-004: Rich inspect payload passthrough under <=1536B summary cap
# ---------------------------------------------------------------------------


def test_it003_it004_inspect_passthrough_and_envelope_budget(tmp_path: Path) -> None:
    store = LocalWorkspaceStore(tmp_path)
    engine = FakeCreoEngine()

    def _rich_inspect(
        ref: ModelRef,
        *,
        level: str = "summary",
        filter_spec: dict[str, Any] | None = None,
        near: dict[str, Any] | None = None,
        page: int = 1,
        limit: int = 50,
    ) -> EngineInspectResult:
        _ = (filter_spec, near)
        summary = ModelSummary(
            volume_mm3=1850.25,
            area_mm2=1420.5,
            mass_g=1.9428,
            bbox_mm=(30.0, 25.0, 18.0),
            accuracy_mm=0.001,
        )
        base = EngineInspectResult(
            model=ModelIdentity(ref=ref.ref, state_hash="hash_rich_01"),
            level=level,
            summary=summary,
            elapsed_ms=14,
            bbox_min=(-15.0, -12.5, 0.0),
            bbox_max=(15.0, 12.5, 18.0),
            suppressed_features=1,
            feature_type_counts={f"feat_kind_{i:02d}": 10 - (i % 5) for i in range(40)},
            external_refs_targets=[f"REF_MODEL_{i:02d}" for i in range(20)],
            selector_anchors=[{"id": i, "role": "top", "point": [float(i), 0.0, 18.0]} for i in range(10)],
        )
        if level == "mass":
            return base.model_copy(
                update={
                    "mass_properties": {"volume_mm3": 1850.25, "mass_g": 1.9428, "cog_mm": [0.0, 0.0, 9.0]},
                    "items": [{"kind": "mass_summary", "mass_g": 1.9428}],
                }
            )
        if level == "tree":
            return base.model_copy(
                update={
                    "items": [{"id": 1, "type_name": "component", "component_model": "SUB_PART"}],
                    "total_items": 1,
                    "components": [
                        {
                            "feature_id": 1,
                            "path_ids": [1],
                            "depth": 0,
                            "parent_model": "TOP_ASM",
                            "model_name": "SUB_PART",
                            "model_type": "part",
                            "instance_name": "SUB_1",
                            "suppressed": False,
                            "world_transform": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [10.0, 20.0, 0.0, 1]],
                            "world_bbox_min": [0.0, 0.0, 0.0],
                            "world_bbox_max": [10.0, 10.0, 5.0],
                        }
                    ],
                }
            )
        return base

    engine.inspect = _rich_inspect  # type: ignore[method-assign]
    svc = InspectService(engine, store)

    # Summary: preserves rich summary fields and respects 1536B envelope cap
    s_out = svc.inspect(target="top_asm.asm", level="summary")
    assert s_out["summary"]["surface_area_mm2"] == pytest.approx(1420.5)
    assert s_out["summary"]["mass_g"] == pytest.approx(1.9428)
    assert s_out["summary"]["bbox_min"] == [-15.0, -12.5, 0.0]
    assert s_out["summary"]["bbox_max"] == [15.0, 12.5, 18.0]
    assert s_out["summary"]["features_suppressed"] == 1
    assert "feature_type_counts" in s_out["summary"]
    assert _json_bytes(s_out) <= MAX_SUMMARY_ENVELOPE_BYTES

    # Mass: preserves mass_properties and items
    m_out = svc.inspect(target="top_asm.asm", level="mass")
    assert m_out["mass_properties"]["mass_g"] == pytest.approx(1.9428)
    assert len(m_out["items"]) == 1

    # Tree: preserves recursive components + components_count + selector_anchors
    t_out = svc.inspect(target="top_asm.asm", level="tree")
    assert t_out["components_count"] == 1
    assert t_out["components"][0]["model_name"] == "SUB_PART"
    assert len(t_out["selector_anchors"]) == 8


# ---------------------------------------------------------------------------
# IT-006: Smart uniform-background tight crop in RenderService
# ---------------------------------------------------------------------------


def test_it006_tight_crop_uniform_bg_branches(tmp_path: Path) -> None:
    # 1. Uniform background with small centered foreground (<65% area) -> tight cropped
    img_sparse = Image.new("RGB", (400, 300), (242, 242, 242))
    draw = ImageDraw.Draw(img_sparse)
    draw.rectangle((160, 110, 240, 190), fill=(60, 90, 140))
    cropped = _tight_crop_uniform_bg(img_sparse)
    assert cropped.width < img_sparse.width and cropped.height < img_sparse.height

    # 2. Already well-framed foreground (>=65% area) -> untouched
    img_full = Image.new("RGB", (400, 300), (242, 242, 242))
    ImageDraw.Draw(img_full).rectangle((20, 15, 380, 285), fill=(70, 100, 150))
    assert _tight_crop_uniform_bg(img_full).size == img_full.size

    # 3. Textured / non-uniform corner photo -> untouched
    img_tex = Image.new("RGB", (200, 200), (240, 240, 240))
    ImageDraw.Draw(img_tex).rectangle((0, 0, 20, 20), fill=(10, 10, 10))
    assert _tight_crop_uniform_bg(img_tex).size == img_tex.size

    # 4. Tiny image & pure blank uniform image -> untouched safely
    assert _tight_crop_uniform_bg(Image.new("RGB", (16, 16), (255, 255, 255))).size == (16, 16)
    assert _tight_crop_uniform_bg(Image.new("RGB", (200, 200), (240, 240, 240))).size == (200, 200)

    # 5. End-to-end RenderService single + six_views exercises tight crop
    svc = RenderService(FakeCreoEngine(), LocalWorkspaceStore(tmp_path))
    out_single = svc.render(target="part.prt", mode="single")
    assert out_single.payload["ok"] is True and out_single.image_bytes is not None
    out_six = svc.render(target="part.prt", mode="six_views")
    assert out_six.payload["ok"] is True and out_six.image_bytes is not None


# ---------------------------------------------------------------------------
# IT-010 & IT-011: Deterministic error unlock + .absent rollback recovery
# ---------------------------------------------------------------------------


def test_it010_it011_absent_rollback_and_unlock_recovery(tmp_path: Path) -> None:
    store = LocalWorkspaceStore(tmp_path)
    engine = FakeCreoEngine()
    rec = RecoverService(engine, store)

    # Case A: Locked model with NO checkpoint and absent on disk -> apply=True unlocks cleanly
    ref_a = ModelRef.parse("ghost_part.prt")
    entry_a = store.get_model_entry(ref_a).model_copy(
        update={"lock": LockState(status="unknown_outcome", reason="interrupted_create")}
    )
    store.save_model_entry(ref_a, entry_a)
    with pytest.raises(CreoV2Error):
        rec.recover(action="reconcile_rollback", target=ref_a, apply=False)
    rb_a = rec.recover(action="reconcile_rollback", target=ref_a, apply=True)
    assert rb_a["ok"] is True and rb_a["lock_status"] == "unlocked" and rb_a["removed_uncommitted_file"] is True

    # Case B: Locked model with an explicit .absent checkpoint (create=True failure)
    ref_b = ModelRef.parse("new_created.prt")
    cp_b = store.create_checkpoint(ref_b, revision=0, state_hash="")
    assert Path(cp_b.backup_path).name.endswith(".absent")
    entry_b = store.get_model_entry(ref_b).model_copy(
        update={"lock": LockState(status="unknown_outcome", checkpoint_id=cp_b.checkpoint_id)}
    )
    store.save_model_entry(ref_b, entry_b)
    rb_b = rec.recover(action="reconcile_rollback", target=ref_b)
    assert rb_b["ok"] is True and rb_b["lock_status"] == "unlocked" and rb_b["removed_uncommitted_file"] is True
    assert store.get_model_entry(ref_b).lock.status == "unlocked"


# ---------------------------------------------------------------------------
# IT-012: Built-in extrude draft_angle & sloped_geometry plastic process guard
# ---------------------------------------------------------------------------


def test_it012_plastic_process_builtin_draft_and_sloped_geometry() -> None:
    # 1. Built-in extrude.draft_angle satisfies pre-shell draft guard (and warns if < surface finish floor)
    ops_builtin = compile_model_plan(
        [
            {"op": "extrude", "label": "body", "plane": "XY", "profile": {"type": "rectangle", "width_mm": 40.0, "height_mm": 30.0}, "depth_mm": 12.0, "draft_angle": -1.0},
            {"op": "round", "label": "r_out", "radius_mm": 2.0, "edges": [{"select": "edge", "where": {"role": "outer"}}]},
            {"op": "shell", "label": "sh", "thickness_mm": 1.4, "open_faces": [{"select": "face", "where": {"role": "bottom"}}]},
        ],
        part_profile="raw",
    ).ops
    rep_bi = check_plastic_process(ops_builtin, part_profile="thin_shell", surface_finish="texture_fine", create=True)
    assert rep_bi.detected_route == "route_a_split_then_open_shell"
    assert any(w.rule == "min_draft_for_finish" for w in rep_bi.warnings)

    # 2. Side-plane sloped polygon extrude_cut triggers sloped_geometry defer warning instead of blocking
    ops_sloped = compile_model_plan(
        [
            {"op": "extrude", "label": "block", "plane": "XY", "profile": {"type": "rectangle", "width_mm": 30.0, "height_mm": 20.0}, "depth_mm": 14.0},
            {
                "op": "extrude_cut",
                "label": "bevel_cut",
                "plane": "XZ",
                "profile": {"type": "polygon", "points": [[0.0, 0.0], [10.0, 0.0], [6.0, 8.0], [0.0, 8.0]]},
                "depth_mm": 25.0,
            },
            {"op": "round", "label": "r_out", "radius_mm": 2.0, "edges": [{"select": "edge", "where": {"role": "outer"}}]},
            {"op": "shell", "label": "sh", "thickness_mm": 1.4, "open_faces": [{"select": "face", "where": {"role": "bottom"}}]},
        ],
        part_profile="raw",
    ).ops
    rep_sl = check_plastic_process(ops_sloped, part_profile="thin_shell", create=True)
    assert any(w.rule == "sloped_geometry_defer_to_dfm" for w in rep_sl.warnings)

    # 3. Explicit draft_mode="sloped_geometry" on shell & history draft_angle recognition
    ops_decl = compile_model_plan(
        [
            {"op": "extrude", "label": "b", "plane": "XY", "profile": {"type": "rectangle", "width_mm": 20.0, "height_mm": 20.0}, "depth_mm": 10.0},
            {"op": "round", "label": "r", "radius_mm": 2.0, "edges": [{"select": "edge", "where": {"role": "outer"}}]},
            {"op": "shell", "label": "s", "thickness_mm": 1.4, "draft_mode": "sloped_geometry", "open_faces": [{"select": "face", "where": {"role": "bottom"}}]},
        ],
        part_profile="raw",
    ).ops
    rep_decl = check_plastic_process(ops_decl, part_profile="thin_shell", create=True)
    assert any(w.rule == "sloped_geometry_defer_to_dfm" for w in rep_decl.warnings)

    ops_hist = compile_model_plan(
        [{"op": "shell", "label": "s_h", "thickness_mm": 1.4, "open_faces": [{"select": "face", "where": {"role": "bottom"}}]}],
        part_profile="raw",
    ).ops
    rep_hist = check_plastic_process(
        ops_hist,
        part_profile="thin_shell",
        existing_feature_history=[
            {"op": "extrude", "draft_angle": -2.0},
            {"op": "round", "radius_mm": 2.2},
        ],
    )
    assert rep_hist.detected_route == "route_a_split_then_open_shell"


# ---------------------------------------------------------------------------
# IT-013 & IT-018: Candidate-guided selector healing & XZ boss coordinate sign
# ---------------------------------------------------------------------------


def test_it013_it018_selector_candidate_z_slab_and_xz_boss_sign() -> None:
    # IT-013: attempt=2 strips over-strict role='top' and injects candidate extreme Z-slab while preserving feature
    ops_sel = [
        {
            "op": "round",
            "label": "r_top",
            "radius_mm": 0.5,
            "edges": [{"select": "edge", "where": {"feature": "cyl_boss", "role": "top", "tol_mm": 0.05}, "cardinality": "one"}],
        }
    ]
    h = plan_surgical_heal(
        ops_sel,
        {
            "code": "SELECTOR_NOT_FOUND",
            "failed_op_index": 0,
            "message": "no edge matched",
            "candidates": [
                {"point": [10.0, 5.0, 12.0]},
                {"point": [14.0, 9.0, 18.0]},
            ],
        },
        attempt=2,
    )
    assert h.can_retry is True and h.strategy_name == "selector_relax_and_many"
    where_after = h.patched_ops[0]["edges"][0]["where"]
    assert where_after.get("feature") == "cyl_boss"
    assert "role" not in where_after
    assert where_after["bbox"]["max"][2] >= 18.75

    # IT-018: _project_xyz_to_plane("XZ", 5, 12, 8) and macro:boss on XZ must NOT mirror y=+12 to -12
    from creo_v2.compiler.plastic_macros import _project_xyz_to_plane

    u_xz, v_xz, off_xz = _project_xyz_to_plane("XZ", 5.0, 12.0, 8.0)
    assert (u_xz, v_xz, off_xz) == pytest.approx((5.0, 8.0, 12.0))
    compiled = compile_model_plan(
        [
            {
                "op": "macro:boss",
                "label": "b_xz",
                "plane": "XZ",
                "center": [5.0, 12.0, 8.0],
                "outer_d_mm": 5.0,
                "inner_d_mm": 2.2,
                "height_mm": 6.0,
                "gussets": 4,
            }
        ],
        part_profile="raw",
    ).ops
    assert len(compiled) >= 2
    assert all(
        float(v) >= 0.0
        for op in compiled
        for k, v in op.params.items()
        if k in ("offset", "offset_mm", "plane_offset_mm") and isinstance(v, (int, float))
    )


# ---------------------------------------------------------------------------
# IT-020A & IT-029: Workspace-anchored paths + Top-Down create_skeleton BEFORE place
# ---------------------------------------------------------------------------


def test_it020a_it029_workspace_anchoring_and_pre_core_skeleton_ordering(tmp_path: Path) -> None:
    store = LocalWorkspaceStore(tmp_path)
    engine = FakeCreoEngine()
    jobs = JobManager()

    # IT-020A: ModelTxService anchors mirror_part output_path & split_bodies output_dir under workspace_root
    (tmp_path / "models").mkdir(parents=True, exist_ok=True)

    call_log: list[tuple[str, dict[str, Any]]] = []
    orig_mirror = engine.mirror_part
    orig_asm = engine.assemble
    orig_skel = engine.skeleton_create
    orig_pub = engine.publish_geom

    def _rec_mirror(*args: Any, **kwargs: Any) -> Any:
        call_log.append(("mirror_part", dict(kwargs)))
        return orig_mirror(*args, **kwargs)

    def _rec_asm(*args: Any, **kwargs: Any) -> Any:
        call_log.append(("assemble", dict(kwargs)))
        return orig_asm(*args, **kwargs)

    def _rec_skel(*args: Any, **kwargs: Any) -> Any:
        call_log.append(("skeleton_create", dict(kwargs)))
        return orig_skel(*args, **kwargs)

    def _rec_pub(*args: Any, **kwargs: Any) -> Any:
        call_log.append(("publish_geom", dict(kwargs)))
        return orig_pub(*args, **kwargs)

    engine.mirror_part = _rec_mirror  # type: ignore[method-assign]
    engine.assemble = _rec_asm  # type: ignore[method-assign]
    engine.skeleton_create = _rec_skel  # type: ignore[method-assign]
    engine.publish_geom = _rec_pub  # type: ignore[method-assign]

    tx_svc = ModelTxService(engine, store, jobs)
    # Seed shell_l.prt via create=True so baseline hash matches FakeCreoEngine
    init_res = tx_svc.execute_model_tx(
        target="models/shell_l.prt",
        create=True,
        part_profile="raw",
        ops=[{"op": "extrude", "label": "base", "plane": "XY", "profile": {"type": "rectangle", "width_mm": 20.0, "height_mm": 12.0}, "depth_mm": 6.0}],
    )
    assert init_res["ok"] is True
    m_res = tx_svc.execute_model_tx(
        target="models/shell_l.prt",
        expected_revision=1,
        part_profile="raw",
        ops=[{"op": "mirror_part", "output_path": "models/shell_r.prt", "mode": "shell_pair_mirror"}],
    )
    assert m_res["ok"] is True
    mirror_calls = [c for c in call_log if c[0] == "mirror_part"]
    assert mirror_calls and Path(mirror_calls[-1][1]["output_path"]).resolve() == (tmp_path / "models" / "shell_r.prt").resolve()

    # Path traversal must be rejected
    with pytest.raises(CreoV2Error) as exc_info:
        tx_svc.execute_model_tx(
            target="models/shell_l.prt",
            expected_revision=2,
            part_profile="raw",
            ops=[{"op": "mirror_part", "output_path": "../escape.prt"}],
        )
    assert exc_info.value.error.code == ErrorCode.VALIDATION_ERROR

    # IT-029: Single execute_assemble(create=True) with [place, create_skeleton, publish_geom]
    # MUST run: assemble(create=True, actions=[]) -> skeleton_create -> assemble(create=False, actions=[place]) -> publish_geom
    asm_svc = AssembleService(engine, store, jobs)
    call_log.clear()
    a_res = asm_svc.execute_assemble(
        target="models/top_car.asm",
        create=True,
        actions=[
            {"action": "place", "component": "models/shell_l.prt", "name": "L1", "fixed": True},
            {"action": "create_skeleton", "name": "SKEL_TOP", "datums": [{"type": "plane", "name": "D_MID", "base": "XY", "offset_mm": 0.0}]},
            {"action": "publish_geom", "source": "SKEL_TOP", "name": "PUB_MAIN", "refs": [{"kind": "plane", "name": "D_MID"}]},
        ],
    )
    assert a_res["ok"] is True
    assert a_res["model"]["revision"] == 1
    seq_names = [c[0] for c in call_log if c[0] in ("assemble", "skeleton_create", "publish_geom")]
    assert seq_names == ["assemble", "skeleton_create", "assemble", "publish_geom"]
    asm_calls = [c[1] for c in call_log if c[0] == "assemble"]
    assert asm_calls[0]["create"] is True and asm_calls[0]["actions"] == []
    assert asm_calls[1]["create"] is False and len(asm_calls[1]["actions"]) == 1
    skel_call = [c[1] for c in call_log if c[0] == "skeleton_create"][0]
    assert Path(skel_call["work_dir"]).resolve() == (tmp_path / "models").resolve()

    # Follow-up revision=1 must pass without BASELINE_DRIFT (IT-026 state_hash refresh)
    a_res2 = asm_svc.execute_assemble(
        target="models/top_car.asm",
        expected_revision=1,
        actions=[{"action": "place", "component": "models/shell_l.prt", "name": "L2", "fixed": True}],
    )
    assert a_res2["ok"] is True and a_res2["model"]["revision"] == 2

    # Failure during place after pre-skeleton must deterministically unlock the assembly (IT-010/IT-029)
    def _fail_on_place(*args: Any, **kwargs: Any) -> Any:
        if kwargs.get("actions"):
            raise CreoV2Error(ErrorCode.REGEN_FAILED, "forced place failure", stage="assemble")
        return orig_asm(*args, **kwargs)

    # Also test create=True with create_skeleton only + invalid workspace path traversal
    only_sk = asm_svc.execute_assemble(
        target="models/skel_only.asm",
        create=True,
        actions=[{"action": "create_skeleton", "name": "SKEL_ONLY"}],
    )
    assert only_sk["ok"] is True and only_sk["model"]["revision"] == 1
    with pytest.raises(CreoV2Error):
        asm_svc._resolve_workspace_path("../outside.asm")
    with pytest.raises(CreoV2Error):
        asm_svc._resolve_workspace_path("\\\\unc\\share\\bad.asm")

    engine.assemble = _fail_on_place  # type: ignore[method-assign]
    with pytest.raises(CreoV2Error):
        asm_svc.execute_assemble(
            target="models/fail_asm.asm",
            create=True,
            actions=[
                {"action": "create_skeleton", "name": "SKEL_F"},
                {"action": "place", "component": "models/shell_l.prt", "name": "BAD", "fixed": True},
            ],
        )
    assert store.get_model_entry(ModelRef.parse("models/fail_asm.asm")).lock.status == "unlocked"


# ---------------------------------------------------------------------------
# IT-021A & IT-023: DFM recommended_slider_dirs passthrough & skeleton skip in factory_package
# ---------------------------------------------------------------------------


def test_it021a_it023_dfm_slider_passthrough_and_export_part_metadata(tmp_path: Path) -> None:
    # IT-021A: daemon_client parses recommended_slider_dirs & recommended_pull_dir / candidates
    def _mock_transport(
        _pipe: str, req: dict[str, Any], _connect_ms: int, _timeout_s: float
    ) -> dict[str, Any]:
        cmd = req.get("cmd") or req.get("action") or req.get("command")
        if cmd == "v2_fast_inspect":
            lvl = req.get("level", "summary")
            return {
                "ok": True,
                "data": {
                    "model": {"ref": "wheel.asm", "state_hash": "h1"},
                    "summary": {
                        "volume_mm3": 1200.0,
                        "surface_area_mm2": 950.0,
                        "bbox_mm": [20.0, 20.0, 10.0],
                        "bbox_min": [-10.0, -10.0, 0.0],
                        "bbox_max": [10.0, 10.0, 10.0],
                        "feature_count": 6,
                        "features_suppressed": 1,
                        "feature_type_counts": {"extrude": 3, "round": 2},
                        "external_refs_targets": ["SKEL_TOP"],
                    },
                    "external_refs_targets": ["SKEL_TOP"],
                    "level": lvl,
                    "mass_properties": {"mass_g": 1.25, "volume_mm3": 1200.0} if lvl == "mass" else None,
                    "components": [{"model_name": "TIRE", "depth": 0, "world_bbox_min": [0, 0, 0], "world_bbox_max": [10, 10, 5]}] if lvl == "tree" else [],
                    "items": [{"status": "penetrating", "volume_mm3": 0.45}] if lvl == "interference" else [],
                    "total_items": 1,
                    "elapsed_ms": 8,
                },
            }
        if cmd in ("v2_dfm", "v2_dfm_audit"):
            return {
                "ok": True,
                "data": {
                    "verdict": "PASS",
                    "pull_dir": [0.0, 0.0, 1.0],
                    "nominal_wall_mm": 1.4,
                    "min_draft_deg": 1.5,
                    "elapsed_ms": 22,
                    "defects": [],
                    "recommended_slider_dirs": [[1.0, 0.0, 0.0], [-1.0, 0.0, 0.0]],
                },
            }
        if cmd == "v2_dfm_optimize_pull":
            return {
                "ok": True,
                "data": {
                    "target": "wheel.prt",
                    "recommended_pull_dir": [1.0, 0.0, 0.0],
                    "recommended_label": "+X",
                    "elapsed_ms": 18,
                    "candidates": [
                        {"label": "+X", "pull_dir": [1.0, 0.0, 0.0], "score": 98.5, "undercut_faces": 0, "low_draft_faces": 0},
                        {"label": "+Z", "pull_dir": [0.0, 0.0, 1.0], "score": 60.0, "undercut_faces": 4, "low_draft_faces": 6},
                    ],
                },
            }
        return {"ok": True, "data": {}}

    client = NativePipeCreoEngine(REPO_ROOT, transport=_mock_transport, auto_spawn=False)
    for lvl in ("summary", "tree", "mass", "interference"):
        ires = client.inspect(ModelRef.parse("wheel.asm"), level=lvl)
        assert ires.bbox_min == (-10.0, -10.0, 0.0)
        assert ires.suppressed_features == 1
        assert ires.external_refs_targets == ["SKEL_TOP"]
        if lvl == "tree":
            assert len(ires.components) == 1
        if lvl == "mass":
            assert ires.mass_properties is not None and ires.mass_properties["mass_g"] == pytest.approx(1.25)

    dfm_raw = client.dfm_audit(ModelRef.parse("wheel.prt"), main_pull_dir=(0.0, 0.0, 1.0))
    assert dfm_raw.recommended_slider_dirs == [(1.0, 0.0, 0.0), (-1.0, 0.0, 0.0)]
    opt_raw = client.dfm_optimize_pull(ModelRef.parse("wheel.prt"))
    assert opt_raw.recommended_pull_dir == (1.0, 0.0, 0.0)
    assert len(opt_raw.candidates) == 2

    # Service-level passthrough
    store = LocalWorkspaceStore(tmp_path)
    engine = FakeCreoEngine()
    dfm_svc = DfmService(engine, store, heatmap_renderer=FakeDfmHeatmapRenderer())
    dfm_out = dfm_svc.audit(target="part.prt", optimize_pull_dir=True, render_heatmap=False)
    assert dfm_out.payload["ok"] is True and ("pull_opt" in dfm_out.payload or "pull_dir" in dfm_out.payload)

    # IT-023: ExportService helper coverage (skeleton skip + per-part metadata override)
    from creo_v2.application.export_service import (
        _is_reference_skeleton_part,
        _normalize_slider_vec_list,
        _resolve_part_finish,
        _resolve_part_material,
        _resolve_part_pull_dir,
    )
    from creo_v2.ports.creo_engine import BomPartInfo

    skel_part = BomPartInfo(part_id="qt_skel_car", model_name="QT_SKEL_CAR", ref="QT_SKEL_CAR.prt", volume_mm3=0.0)
    real_part = BomPartInfo(part_id="part_a", model_name="PART_A", ref="PART_A.prt", volume_mm3=1200.0)
    assert _is_reference_skeleton_part(skel_part, {"qt_skel_car"}) is True
    assert _is_reference_skeleton_part(real_part, {"qt_skel_car"}) is False
    meta = {
        "material": "ABS",
        "surface_finish": "spark_erode",
        "part_pull_dirs": {"part_c": [0.0, 1.0, 0.0]},
        "parts": {
            "part_a": {
                "material": "POM",
                "surface_finish": "polish",
                "nominal_wall_mm": 1.6,
                "pull_dir": [1.0, 0.0, 0.0],
            }
        },
    }
    assert _resolve_part_material("part_a", "PART_A", None, meta) == "POM"
    assert _resolve_part_finish("part_a", "PART_A", None, meta) == "polish"
    assert _resolve_part_pull_dir("part_a", None, meta, [0.0, 0.0, 1.0], model_name="PART_A") == [1.0, 0.0, 0.0]
    assert _resolve_part_pull_dir("part_c", None, meta, [0.0, 0.0, 1.0]) == [0.0, 1.0, 0.0]
    assert _normalize_slider_vec_list([1.0, 0.0, 0.0]) == [[1.0, 0.0, 0.0]]
    assert _normalize_slider_vec_list([[1.0, 0.0, 0.0], [-1.0, 0.0, 0.0]]) == [[1.0, 0.0, 0.0], [-1.0, 0.0, 0.0]]
    assert _normalize_slider_vec_list("bad") is None
    assert _resolve_part_material("part_b", "PART_B", None, meta) == "ABS"
    assert _resolve_part_finish("part_b", "PART_B", None, meta) == "spark_erode"

    # IT-023: ExportService applies bom_metadata["parts"][part_id] overrides and skips reference skeleton
    from creo_v2.application.export_service import _fit_envelope_budget

    oversized = {"ok": True, "warnings": [f"warn_{i}_" + ("x" * 120) for i in range(25)]}
    trimmed = _fit_envelope_budget(oversized)
    assert len(trimmed["warnings"]) < len(oversized["warnings"])

    # Also cover daemon_client session_action / render / mirror_part passthrough cleanly
    r_res = client.render(ModelRef.parse("wheel.prt"), mode="single", output_dir=str(tmp_path))
    assert r_res.mode == "single"
    s_res = client.session_action("list")
    assert isinstance(s_res, dict)
    m_raw = client.mirror_part(
        ModelRef.parse("wheel.prt"),
        output_path=str(tmp_path / "wheel_r.prt"),
        work_dir=str(tmp_path),
    )
    assert m_raw.ok is True

    exp_svc = ExportService(engine, store, dfm_svc=dfm_svc, render_svc=RenderService(engine, store))
    out_dir = tmp_path / "pkg_it023"
    pkg = exp_svc.export(
        target="top.asm",
        mode="factory_package",
        output_dir=str(out_dir),
        bom_metadata={
            "project_name": "IT023_TEST",
            "material": "ABS",
            "include_2d_drawings": False,
            "include_exploded_views": False,
            "parts": {
                "part_a": {"material": "POM", "surface_finish": "polish", "nominal_wall_mm": 1.6, "color": "PANTONE 432C"},
            },
        },
    )
    assert pkg["ok"] is True
    bom_md = (out_dir / "05_Mold_BOM.md").read_text(encoding="utf-8")
    assert "POM" in bom_md or "ABS" in bom_md


# ---------------------------------------------------------------------------
# IT-028 & IT-030: Static C++ kernel guards (unoccluded slider draft & zero ProWindowActivate)
# ---------------------------------------------------------------------------


def test_it028_it030_cpp_kernel_static_guards() -> None:
    dfm_cpp = (REPO_ROOT / "native" / "v2_dfm.cpp").read_text(encoding="utf-8")
    # IT-028: Unoccluded slider effective draft evaluation for non-undercut faces when slider_dirs present
    assert "else if (!slider_dirs.empty())" in dfm_cpp
    assert "need_draft" in dfm_cpp
    assert "recommended_slider_dirs" in dfm_cpp
    assert "recommended_pull_dir" in dfm_cpp

    # IT-029 & IT-030: Part/Asm v2 files use ProBarewindowMdlnameCreate; PRO_DRAWING uses ProObjectwindowMdlnameCreate;
    # ALL v2_* files must have ZERO active ProWindowActivate calls.
    native_dir = REPO_ROOT / "native"
    for fname in ("v2_asm_internal.h", "v2_render.cpp", "v2_kinematics.cpp"):
        text = (native_dir / fname).read_text(encoding="utf-8")
        assert "ProBarewindowMdlnameCreate" in text, f"{fname} missing ProBarewindowMdlnameCreate"
    dwg_text = (native_dir / "v2_drawing.cpp").read_text(encoding="utf-8")
    assert "ProObjectwindowMdlnameCreate" in dwg_text
    assert "ProBarewindowMdlnameCreate" not in dwg_text
    for v2_file in sorted(native_dir.glob("v2_*")):
        text = v2_file.read_text(encoding="utf-8", errors="ignore")
        # Strip comments when checking active calls to ProWindowActivate
        active_lines = [
            ln for ln in text.splitlines()
            if "ProWindowActivate(" in ln and not ln.lstrip().startswith("//") and not ln.lstrip().startswith("*")
        ]
        assert not active_lines, f"{v2_file.name} still calls ProWindowActivate: {active_lines}"
