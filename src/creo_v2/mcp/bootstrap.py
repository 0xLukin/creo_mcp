"""Composition root (DIP): the ONLY module wiring adapters into application services."""

from __future__ import annotations

import importlib
import os
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from creo_v2.adapters.native_pipe import NativePipeCreoEngine
from creo_v2.adapters.workspace import LocalWorkspaceStore
from creo_v2.application import (
    DEFAULT_BACKGROUND_TIMEOUT_SECONDS,
    DEFAULT_SYNC_BUDGET_SECONDS,
    AssembleService,
    DfmService,
    ExportService,
    InspectService,
    JobManager,
    ModelTxService,
    RecoverService,
    RenderService,
    ReverseService,
)
from creo_v2.ports import (
    CreoEnginePort,
    DfmHeatmapPort,
    ReverseEnginePort,
    VisualDiffPort,
    VisualDiffResult,
    WorkspaceStorePort,
)


@dataclass
class AppContainer:
    """Wired dependency container for the MCP v2 server."""

    workspace_root: Path
    store: WorkspaceStorePort
    engine: CreoEnginePort
    reverse_engine: ReverseEnginePort | None
    heatmap_renderer: DfmHeatmapPort | None
    visual_diff: VisualDiffPort | None
    jobs: JobManager
    inspect_svc: InspectService
    render_svc: RenderService
    model_tx_svc: ModelTxService
    assemble_svc: AssembleService
    dfm_svc: DfmService
    export_svc: ExportService
    recover_svc: RecoverService
    reverse_svc: ReverseService
    repo_root: Path | None = None


class _VisualDiffAdapter(VisualDiffPort):
    """Thin DIP bridge adapting adapters.reverse_ext.visual_diff.compute_visual_diff to VisualDiffPort."""

    def __init__(self, fn: Any) -> None:
        self._fn = fn

    def compare(
        self,
        ref_img_path: str,
        rendered_img_path: str,
        out_overlay_path: str,
        *,
        max_overlay_kb: int = 150,
    ) -> VisualDiffResult:
        t0 = time.monotonic()
        raw = self._fn(ref_img_path, rendered_img_path, out_overlay_path, max_overlay_kb=max_overlay_kb)
        data: dict[str, Any] = (
            raw.model_dump(mode="python")
            if hasattr(raw, "model_dump")
            else (dict(raw) if isinstance(raw, dict) else {})
        )
        overlay_path = data.get("overlay_path") or out_overlay_path
        overlay_bytes: bytes | None = None
        if isinstance(overlay_path, str) and Path(overlay_path).is_file():
            try:
                overlay_bytes = Path(overlay_path).read_bytes()
            except OSError:
                overlay_bytes = None
        raw_shift = data.get("registration_shift_px")
        shift_xy = (
            (float(raw_shift[0]), float(raw_shift[1]))
            if isinstance(raw_shift, (list, tuple)) and len(raw_shift) == 2
            else (0.0, 0.0)
        )
        return VisualDiffResult(
            iou=float(data.get("iou", 0.0)),
            chamfer_px=float(data.get("chamfer_px", 0.0)),
            chamfer_norm_pct=float(data.get("chamfer_norm_pct", 0.0)),
            aspect_ratio_ref=float(data.get("aspect_ratio_ref", 1.0)),
            aspect_ratio_rendered=float(data.get("aspect_ratio_rendered", 1.0)),
            aspect_ratio_diff_pct=float(data.get("aspect_ratio_diff_pct", 0.0)),
            registration_shift_px=shift_xy,
            registration_scale=float(data.get("registration_scale", 1.0)),
            quadrant_diff_pct=dict(data.get("quadrant_diff_pct") or {}),
            verdict=str(data.get("verdict", "PASS")),
            suggestions=list(data.get("suggestions") or []),
            overlay_path=str(overlay_path) if overlay_path else None,
            overlay_size_bytes=int(data.get("overlay_size_bytes", len(overlay_bytes or b""))),
            overlay_bytes=overlay_bytes,
            elapsed_ms=int((time.monotonic() - t0) * 1000),
            raw_metrics=data,
        )


def _try_load_reverse_engine(store: WorkspaceStorePort) -> ReverseEnginePort | None:
    """Lazily load optional adapters.reverse_ext without breaking core startup if absent."""
    try:
        mod: Any = importlib.import_module("creo_v2.adapters.reverse_ext")
    except ImportError:
        return None
    factory = getattr(mod, "create_reverse_engine", None)
    if callable(factory):
        instance: Any = factory(store)
        return instance if isinstance(instance, ReverseEnginePort) else None
    cls = getattr(mod, "ReverseExtEngine", None)
    if callable(cls):
        instance = cls(store)
        return instance if isinstance(instance, ReverseEnginePort) else None
    return None


def _try_load_heatmap_renderer() -> DfmHeatmapPort | None:
    """Lazily load optional zero-CUDA DFM heatmap renderer from adapters.reverse_ext."""
    for mod_name in ("creo_v2.adapters.reverse_ext", "creo_v2.adapters.reverse_ext.dfm_heatmap"):
        try:
            mod: Any = importlib.import_module(mod_name)
        except ImportError:
            continue
        factory = getattr(mod, "create_dfm_heatmap_renderer", None)
        if callable(factory):
            inst: Any = factory()
            if isinstance(inst, DfmHeatmapPort):
                return inst
    return None


def _try_load_visual_diff() -> VisualDiffPort | None:
    """Lazily load optional CPU OpenCV+NumPy visual_diff engine from adapters.reverse_ext."""
    try:
        mod: Any = importlib.import_module("creo_v2.adapters.reverse_ext.visual_diff")
    except ImportError:
        return None
    fn = getattr(mod, "compute_visual_diff", None)
    return _VisualDiffAdapter(fn) if callable(fn) else None


def _detect_installed_repo_root() -> Path:
    """Locate the creo_mcp installation root (holding config.json & build/creo_worker.exe)."""
    # src/creo_v2/mcp/bootstrap.py -> repo root is 3 parents above src/
    candidate = Path(__file__).resolve().parents[3]
    if (candidate / "pyproject.toml").is_file() or (candidate / "build/creo_worker.exe").is_file():
        return candidate.resolve()
    return Path.cwd().resolve()


def _default_repo_root() -> Path:
    env_root = os.environ.get("CREO_V2_WORKSPACE")
    if env_root:
        return Path(env_root).resolve()
    return _detect_installed_repo_root()


def build_container(
    workspace_root: Path | None = None,
    *,
    repo_root: Path | None = None,
    engine: CreoEnginePort | None = None,
    store: WorkspaceStorePort | None = None,
    reverse_engine: ReverseEnginePort | None = None,
    heatmap_renderer: DfmHeatmapPort | None = None,
    visual_diff: VisualDiffPort | None = None,
    sync_budget_s: float = DEFAULT_SYNC_BUDGET_SECONDS,
    native_timeout_s: float = DEFAULT_BACKGROUND_TIMEOUT_SECONDS,
    load_reverse_ext: bool = True,
) -> AppContainer:
    """Assemble all v2 layers using strict Dependency Inversion.

    Separates `workspace_root` (user project directory for .creo_v2/ persistence) from
    `repo_root` (MCP installation root locating config.json & build/creo_worker.exe).
    """
    installed_repo = (repo_root.resolve() if repo_root is not None else _detect_installed_repo_root())
    root = (workspace_root or _default_repo_root()).resolve()
    wired_store: WorkspaceStorePort = store or LocalWorkspaceStore(root)
    wired_engine: CreoEnginePort = engine or NativePipeCreoEngine(installed_repo)
    wired_reverse: ReverseEnginePort | None = (
        reverse_engine
        if reverse_engine is not None
        else (_try_load_reverse_engine(wired_store) if load_reverse_ext else None)
    )
    wired_heatmap: DfmHeatmapPort | None = (
        heatmap_renderer
        if heatmap_renderer is not None
        else (_try_load_heatmap_renderer() if load_reverse_ext else None)
    )
    wired_vdiff: VisualDiffPort | None = (
        visual_diff
        if visual_diff is not None
        else (_try_load_visual_diff() if load_reverse_ext else None)
    )
    jobs = JobManager(
        default_sync_budget_s=sync_budget_s,
        default_background_timeout_s=native_timeout_s,
    )
    render_svc = RenderService(wired_engine, wired_store, wired_vdiff)
    dfm_svc = DfmService(wired_engine, wired_store, wired_heatmap)
    return AppContainer(
        workspace_root=root,
        repo_root=installed_repo,
        store=wired_store,
        engine=wired_engine,
        reverse_engine=wired_reverse,
        heatmap_renderer=wired_heatmap,
        visual_diff=wired_vdiff,
        jobs=jobs,
        inspect_svc=InspectService(wired_engine, wired_store),
        render_svc=render_svc,
        model_tx_svc=ModelTxService(
            wired_engine, wired_store, jobs, sync_budget_s=sync_budget_s, native_timeout_s=native_timeout_s
        ),
        assemble_svc=AssembleService(
            wired_engine, wired_store, jobs, sync_budget_s=sync_budget_s, native_timeout_s=native_timeout_s
        ),
        dfm_svc=dfm_svc,
        export_svc=ExportService(wired_engine, wired_store, dfm_svc=dfm_svc, render_svc=render_svc),
        recover_svc=RecoverService(wired_engine, wired_store),
        reverse_svc=ReverseService(wired_reverse, jobs, sync_budget_s=sync_budget_s),
    )
