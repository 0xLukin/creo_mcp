"""Ultra-thin MCP 2.x server adapter (11 production tools + 2 MCP Resources, <=12,800 chars schema)."""

from __future__ import annotations

import asyncio
import base64
import json
import os
from collections.abc import Callable
from typing import Any

from mcp import types
from mcp.server.mcpserver import Context, MCPServer

from creo_v2.application import encode_preview_jpeg
from creo_v2.domain.errors import ActionableError, CreoV2Error, ErrorCode
from creo_v2.domain.models import MaterialProfile, ModelType, PartProfile, SurfaceFinish
from creo_v2.mcp.bootstrap import AppContainer, build_container
from creo_v2.mcp.guides import (
    format_guide_response,
    get_guide_text,
    serialize_session_snapshot_resource,
)
from creo_v2.ports.media import ProgressCallback


def _ok_result(
    payload: dict[str, Any], *, image_bytes: bytes | None = None, image_mime: str = "image/jpeg"
) -> types.CallToolResult:
    text = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
    blocks: list[types.ContentBlock] = [types.TextContent(type="text", text=text)]
    if image_bytes:
        b64 = base64.b64encode(image_bytes).decode("ascii")
        blocks.append(types.ImageContent(type="image", data=b64, mime_type=image_mime))
    return types.CallToolResult(content=blocks, structured_content=payload, is_error=False)


def _err_result(exc: Exception) -> types.CallToolResult:
    env = (
        exc.to_envelope()
        if isinstance(exc, CreoV2Error)
        else ActionableError(
            code=ErrorCode.UNKNOWN_OUTCOME, stage="mcp", message=str(exc) or exc.__class__.__name__
        ).to_envelope()
    )
    text = json.dumps(env, ensure_ascii=False, separators=(",", ":"))
    return types.CallToolResult(
        content=[types.TextContent(type="text", text=text)], structured_content=env, is_error=True
    )


async def _safe_report_progress(ctx: Context[Any, Any], progress: float, message: str) -> None:
    try:
        await ctx.report_progress(progress, 1.0, message)
    except Exception:
        pass


def _make_progress_bridge(
    ctx: Context[Any, Any] | None,
) -> tuple[ProgressCallback | None, list[asyncio.Task[None]]]:
    """Build a thread-safe ProgressCallback forwarding worker-thread updates to MCP ctx.report_progress."""
    tasks: list[asyncio.Task[None]] = []
    if ctx is None:
        return None, tasks
    try:
        loop = asyncio.get_running_loop()
    except RuntimeError:
        return None, tasks

    def _schedule(stage: str, prog: float) -> None:
        clamped = max(0.0, min(1.0, float(prog)))

        def _spawn() -> None:
            tasks.append(loop.create_task(_safe_report_progress(ctx, clamped, stage)))

        try:
            loop.call_soon_threadsafe(_spawn)
        except RuntimeError:
            pass

    return _schedule, tasks


async def _run_with_progress(
    ctx: Context[Any, Any] | None,
    fn: Callable[[ProgressCallback | None], Any],
) -> Any:
    """Execute sync service off the event loop while forwarding progress updates via MCP Context."""
    cb, tasks = _make_progress_bridge(ctx)
    try:
        return await asyncio.to_thread(fn, cb)
    finally:
        await asyncio.sleep(0)
        if tasks:
            await asyncio.gather(*tasks, return_exceptions=True)


def create_mcp_server(container: AppContainer | None = None) -> MCPServer:
    """Create the thin Creo-MCP v2 server with 11 production tools and 2 MCP Resources."""
    app = container or build_container()
    server = MCPServer(
        name="creo-mcp-v2",
        instructions=(
            "Creo 12.4 AI-Native plastic/transforming toy reverse-engineering & mold delivery MCP (11 tools + 2 Resources). "
            "Read creo://guide/{topic} or call creo_guide before writing DSL, assembly, DFM, or factory_package payloads."
        ),
    )

    @server.resource(
        "creo://guide/{topic}", name="creo_guide_resource",
        description="On-demand 25-year plastic/transforming-toy reverse CAD, 13-macro, skeleton DAG & mold SOP guides.", mime_type="text/markdown",
    )
    def guide_resource(topic: str) -> str:
        return get_guide_text(topic)

    @server.resource(
        "creo://session/snapshot", name="creo_session_snapshot",
        description="Lightweight Creo 12.4 session & daemon health snapshot.", mime_type="application/json",
    )
    def session_snapshot_resource() -> str:
        return serialize_session_snapshot_resource(app.inspect_svc.session_snapshot().model_dump(mode="json"))

    @server.tool(
        name="creo_session",
        description="Manage Creo 12.4 session & warm daemon (status|list|open|close|erase|purge|restart_daemon). Zero disk writes.",
        annotations=types.ToolAnnotations(idempotent_hint=True),
    )
    def creo_session(action: str = "status", target: str | None = None, work_dir: str | None = None) -> types.CallToolResult:
        try:
            return _ok_result(app.inspect_svc.session(action, target=target, work_dir=work_dir))
        except Exception as exc:
            return _err_result(exc)

    @server.tool(
        name="creo_inspect",
        description="Zero-disk-write single/batch inspection (summary|tree|topology|mass|interference) with state_hash & Selector v2.",
        annotations=types.ToolAnnotations(read_only_hint=True, idempotent_hint=True),
    )
    def creo_inspect(
        target: str = "", level: str = "summary", filter: dict[str, Any] | None = None,
        near: dict[str, Any] | None = None, page: int = 1, limit: int = 50,
        batch_targets: list[Any] | None = None,
    ) -> types.CallToolResult:
        try:
            return _ok_result(
                app.inspect_svc.inspect(
                    target=target, level=level, filter_spec=filter, near=near,
                    page=page, limit=limit, batch_targets=batch_targets,
                )
            )
        except Exception as exc:
            return _err_result(exc)

    @server.tool(
        name="creo_render",
        description="Render single, six_views, 3D section, exploded view, or quantitative IoU/Chamfer photo compare (<150KB ImageContent).",
        annotations=types.ToolAnnotations(read_only_hint=True, idempotent_hint=True),
    )
    def creo_render(
        target: str, mode: str = "single", section_planes: list[dict[str, Any]] | None = None,
        exclude_parts: list[str] | None = None, reference_image: str | None = None, inline_image: bool = True,
    ) -> types.CallToolResult:
        try:
            out = app.render_svc.render(
                target=target, mode=mode, section_planes=section_planes,
                exclude_parts=exclude_parts, reference_image=reference_image, inline_image=inline_image,
            )
            return _ok_result(out.payload, image_bytes=out.image_bytes, image_mime=out.image_mime)
        except Exception as exc:
            return _err_result(exc)

    @server.tool(
        name="creo_model",
        description="Atomic single/batch part tx, 13 macros, verify={verify_mode,auto_harden}, auto_heal & rollback.",
        annotations=types.ToolAnnotations(destructive_hint=False, idempotent_hint=False),
    )
    async def creo_model(
        target: str | None = None, ops: list[dict[str, Any]] | str | None = None, create: bool = False,
        model_type: ModelType | None = None, part_profile: str = "thin_shell",
        material_profile: str = "ABS", surface_finish: str = "spark_erode",
        expected_revision: int | None = None, idempotency_key: str | None = None,
        dry_run: bool = False, verify: dict[str, Any] | None = None,
        auto_heal: bool = True, batch: list[dict[str, Any]] | None = None,
        ctx: Context[Any, Any] | None = None,
    ) -> types.CallToolResult:
        try:
            p_prof: PartProfile = part_profile  # type: ignore[assignment]
            m_prof: MaterialProfile = material_profile  # type: ignore[assignment]
            s_fin: SurfaceFinish = surface_finish  # type: ignore[assignment]
            v_cfg = verify or {}
            v_mode = str(v_cfg.get("verify_mode", "memory_fast" if batch is not None else "reload"))
            a_harden = bool(v_cfg.get("auto_harden", False))
            res: dict[str, Any] = await _run_with_progress(
                ctx,
                lambda cb: app.model_tx_svc.execute_model_tx(
                    target=target, ops=ops, create=create, model_type=model_type, part_profile=p_prof,
                    material_profile=m_prof, surface_finish=s_fin,
                    expected_revision=expected_revision, idempotency_key=idempotency_key,
                    dry_run=dry_run, verify=verify, auto_heal=auto_heal, batch=batch,
                    verify_mode=v_mode, auto_harden=a_harden, progress_cb=cb,
                ),
            )
            img = encode_preview_jpeg(res["preview_path"]) if isinstance(res.get("preview_path"), str) else None
            return _ok_result(res, image_bytes=img)
        except Exception as exc:
            return _err_result(exc)

    @server.tool(
        name="creo_assemble",
        description="Multi-level assembly (pin|slider|cylinder|ball|planar), offline preflight, Top-Down skeleton & transform_sequence.",
        annotations=types.ToolAnnotations(destructive_hint=False, idempotent_hint=False),
    )
    async def creo_assemble(
        target: str, actions: list[dict[str, Any]] | None = None, create: bool = False,
        expected_revision: int | None = None, idempotency_key: str | None = None,
        check_interference: bool = True, interference_allowlist: list[dict[str, Any]] | None = None,
        verify_mating_pairs: list[str] | None = None, kinematic_sweep: dict[str, Any] | None = None,
        transform_sequence: dict[str, Any] | None = None, preflight: dict[str, Any] | None = None,
        ctx: Context[Any, Any] | None = None,
    ) -> types.CallToolResult:
        try:
            res: dict[str, Any] = await _run_with_progress(
                ctx,
                lambda cb: app.assemble_svc.execute_assemble(
                    target=target, actions=actions, create=create, expected_revision=expected_revision,
                    idempotency_key=idempotency_key, check_interference=check_interference,
                    interference_allowlist=interference_allowlist, verify_mating_pairs=verify_mating_pairs,
                    kinematic_sweep=kinematic_sweep, transform_sequence=transform_sequence,
                    preflight=preflight, progress_cb=cb,
                ),
            )
            return _ok_result(res)
        except Exception as exc:
            return _err_result(exc)

    @server.tool(
        name="creo_dfm",
        description="Single/batch BVH DFM audit, auto pull_dir, mold cost, 3D stackup/strength/EN71 & heatmap.",
        annotations=types.ToolAnnotations(read_only_hint=True, idempotent_hint=True),
    )
    async def creo_dfm(
        target: str = "", main_pull_dir: list[float] | None = None, slider_dirs: list[list[float]] | None = None,
        material: str = "ABS", nominal_wall_mm: float | None = None,
        surface_finish: str = "spark_erode", shutoff_check: bool = True,
        shutoff_selectors: list[dict[str, Any]] | None = None,
        interference_allowlist: list[dict[str, Any]] | None = None, render_heatmap: bool = False,
        optimize_pull_dir: bool = False, checks: dict[str, Any] | None = None,
        batch_targets: list[Any] | None = None,
        ctx: Context[Any, Any] | None = None,
    ) -> types.CallToolResult:
        try:
            mat_p: MaterialProfile = material  # type: ignore[assignment]
            fin_p: SurfaceFinish = surface_finish  # type: ignore[assignment]
            out = await _run_with_progress(
                ctx,
                lambda cb: app.dfm_svc.audit(
                    target=target, main_pull_dir=main_pull_dir, slider_dirs=slider_dirs,
                    material=mat_p, nominal_wall_mm=nominal_wall_mm, surface_finish=fin_p,
                    shutoff_check=shutoff_check, shutoff_selectors=shutoff_selectors,
                    interference_allowlist=interference_allowlist, render_heatmap=render_heatmap,
                    optimize_pull_dir=optimize_pull_dir, checks=checks, batch_targets=batch_targets,
                    progress_cb=cb,
                ),
            )
            return _ok_result(out.payload, image_bytes=out.image_bytes, image_mime=out.image_mime)
        except Exception as exc:
            return _err_result(exc)

    @server.tool(
        name="creo_guide",
        description="On-demand reference for dsl_ops|selector_v2|plastic_process|tolerance_table|toy_macros|error_recovery|sop|astra_prompt.",
        annotations=types.ToolAnnotations(read_only_hint=True, idempotent_hint=True),
    )
    def creo_guide(topic: str, op_name: str | None = None) -> types.CallToolResult:
        try:
            return _ok_result(format_guide_response(topic, op_name=op_name))
        except Exception as exc:
            return _err_result(exc)

    @server.tool(
        name="creo_reverse",
        description="Zero-Creo reverse engineering (video_ingest|image_trace|caliper_blueprint|mesh_align|mesh_slice|fit_feedback).",
        annotations=types.ToolAnnotations(idempotent_hint=False),
    )
    async def creo_reverse(
        mode: str, inputs: dict[str, Any], ctx: Context[Any, Any] | None = None
    ) -> types.CallToolResult:
        try:
            res: dict[str, Any] = await _run_with_progress(
                ctx,
                lambda cb: app.reverse_svc.run(mode=mode, inputs=inputs, progress_cb=cb),
            )
            return _ok_result(res)
        except Exception as exc:
            return _err_result(exc)

    @server.tool(
        name="creo_export",
        description="Export CAD (step|parasolid|stl|3mf|pdf|dxf) or mold-factory package (native/CAD/STL/DFM/BOM/2D/exploded/QA; hard-gated).",
        annotations=types.ToolAnnotations(idempotent_hint=True),
    )
    async def creo_export(
        target: str, output_dir: str, mode: str = "single", formats: list[str] | None = None,
        roundtrip_verify: bool = True, sla_preset: dict[str, Any] | None = None,
        bom_metadata: dict[str, Any] | None = None, bom_source_assembly: str | None = None,
        ctx: Context[Any, Any] | None = None,
    ) -> types.CallToolResult:
        try:
            res: dict[str, Any] = await _run_with_progress(
                ctx,
                lambda cb: app.export_svc.export(
                    target=target, output_dir=output_dir, mode=mode, formats=formats,
                    roundtrip_verify=roundtrip_verify, sla_preset=sla_preset,
                    bom_metadata=bom_metadata, bom_source_assembly=bom_source_assembly,
                    progress_cb=cb,
                ),
            )
            return _ok_result(res)
        except Exception as exc:
            return _err_result(exc)

    @server.tool(
        name="creo_job",
        description="Track async jobs promoted after 25s sync budget (action: status|wait|cancel).",
        annotations=types.ToolAnnotations(read_only_hint=True, idempotent_hint=True),
    )
    def creo_job(action: str, job_id: str) -> types.CallToolResult:
        try:
            if action == "status":
                res = app.jobs.get_status(job_id)
            elif action == "wait":
                res = app.jobs.wait_job(job_id)
            elif action == "cancel":
                res = app.jobs.cancel_job(job_id)
            else:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Invalid job action '{action}'. Allowed: status, wait, cancel.", stage="job")
            return _ok_result(res)
        except Exception as exc:
            return _err_result(exc)

    @server.tool(
        name="creo_recover",
        description="Recover UNKNOWN_OUTCOME locks & maintenance (inspect_lock|reconcile_accept|reconcile_rollback|rebuild_worker|setup_callback).",
        annotations=types.ToolAnnotations(destructive_hint=True),
    )
    def creo_recover(action: str, target: str | None = None, apply: bool = False) -> types.CallToolResult:
        try:
            return _ok_result(app.recover_svc.recover(action=action, target=target, apply=apply))
        except Exception as exc:
            return _err_result(exc)

    if os.environ.get("CREO_MCP_DEV", "").strip() == "1":

        @server.tool(
            name="creo_toolkit_raw",
            description="[DEV ONLY] Raw v2 daemon command passthrough (enabled only when CREO_MCP_DEV=1).",
            annotations=types.ToolAnnotations(destructive_hint=True),
        )
        def creo_toolkit_raw(
            cmd: str, params: dict[str, Any] | None = None, timeout_s: float = 30.0
        ) -> types.CallToolResult:
            try:
                return _ok_result({"ok": True, "cmd": cmd, "data": app.engine.raw_command(cmd, params or {}, timeout_s=timeout_s)})
            except Exception as exc:
                return _err_result(exc)

    return server
