"""CI Protocol Budget Gate: tool schema sizes, response envelopes, resources, and inline ImageContent."""

from __future__ import annotations

import asyncio
import base64
import io
import json
import re
from pathlib import Path
from typing import Any

from PIL import Image

from creo_v2.adapters.workspace import LocalWorkspaceStore
from creo_v2.application import MAX_INLINE_IMAGE_BYTES
from creo_v2.domain.errors import ErrorCode
from creo_v2.mcp import GUIDE_TOPICS, build_container, create_mcp_server
from tests.v2.fakes import FakeCreoEngine, FakeDfmHeatmapRenderer, FakeReverseEngine

MAX_TOTAL_SCHEMA_CHARS = 12_800
MAX_SINGLE_TOOL_CHARS = 1_800
MAX_DESCRIPTION_CHARS = 300
MAX_ENVELOPE_BYTES = 1_536
TICKET_RE = re.compile(r"\b(?:FEAT|BUG|DEV)-\d+\b")


def _make_server(tmp_path: Path, *, fallback: bool = False) -> tuple[Any, FakeCreoEngine]:
    engine = FakeCreoEngine()
    store = LocalWorkspaceStore(tmp_path)
    rev = FakeReverseEngine(fallback=fallback)
    container = build_container(
        tmp_path,
        engine=engine,
        store=store,
        reverse_engine=rev,
        heatmap_renderer=FakeDfmHeatmapRenderer(),
        load_reverse_ext=False,
    )
    return create_mcp_server(container), engine


def test_tool_schema_budgets_and_clean_descriptions(tmp_path: Path) -> None:
    server, _ = _make_server(tmp_path)
    tools = asyncio.run(server.list_tools())
    assert len(tools) == 11

    total_chars = 0
    for tool in tools:
        dumped = tool.model_dump(by_alias=True, exclude_none=True)
        serialized = json.dumps(dumped, ensure_ascii=False)
        size = len(serialized)
        total_chars += size
        assert size <= MAX_SINGLE_TOOL_CHARS, f"Tool '{tool.name}' schema {size} > {MAX_SINGLE_TOOL_CHARS}"
        desc = tool.description or ""
        assert len(desc) <= MAX_DESCRIPTION_CHARS, f"Tool '{tool.name}' description too long ({len(desc)})"
        assert not TICKET_RE.search(desc), f"Ticket ID leaked in '{tool.name}' description: {desc}"

    assert total_chars <= MAX_TOTAL_SCHEMA_CHARS, (
        f"Total MCP schema budget exceeded: {total_chars} > {MAX_TOTAL_SCHEMA_CHARS}"
    )


def test_mcp_resources_all_guide_topics_and_session_snapshot(tmp_path: Path) -> None:
    server, _ = _make_server(tmp_path)

    async def _run() -> None:
        for topic in GUIDE_TOPICS:
            contents = await server.read_resource(f"creo://guide/{topic}")
            assert contents and len(str(contents[0].content)) > 50
        snap_res = await server.read_resource("creo://session/snapshot")
        snap_data = json.loads(str(snap_res[0].content))
        assert snap_data["connected"] is True
        assert snap_data["daemon_state"] == "idle"

    asyncio.run(_run())


def test_success_and_error_envelopes_within_1536_bytes(tmp_path: Path) -> None:
    server, _ = _make_server(tmp_path)
    valid_ops = [
        {"op": "extrude", "label": "body_main", "depth_mm": 14.0},
        {"op": "draft", "label": "outer_draft", "angle_deg": 1.5},
        {"op": "round", "label": "outer_fillet", "radius_mm": 2.0},
        {
            "op": "shell",
            "label": "shell_main",
            "thickness_mm": 1.4,
            "open_faces": [{"select": "face", "where": {"feature": "@body_main", "role": "bottom"}}],
        },
    ]

    async def _run() -> None:
        # 1. creo_session
        r_sess = await server.call_tool("creo_session", {"action": "status"})
        assert not r_sess.is_error
        assert len(r_sess.content[0].text.encode("utf-8")) <= MAX_ENVELOPE_BYTES

        # 2. creo_inspect (strictly 0 KB disk write)
        r_insp = await server.call_tool("creo_inspect", {"target": "parts/shell_l.prt", "level": "summary"})
        assert not r_insp.is_error
        assert len(r_insp.content[0].text.encode("utf-8")) <= MAX_ENVELOPE_BYTES
        assert not (tmp_path / ".creo_v2").exists(), "Read-only inspect must write 0 KB to disk"

        # 3. creo_model success receipt
        r_mod = await server.call_tool(
            "creo_model",
            {"target": "parts/shell_l.prt", "create": True, "ops": valid_ops},
        )
        assert not r_mod.is_error
        assert len(r_mod.content[0].text.encode("utf-8")) <= MAX_ENVELOPE_BYTES
        assert r_mod.structured_content["model"]["revision"] == 1

        # 4. Actionable Error envelope (unknown op + difflib suggestion)
        r_err = await server.call_tool(
            "creo_model",
            {"target": "parts/shell_l.prt", "create": False, "expected_revision": 1, "ops": [{"op": "extrud"}]},
        )
        assert r_err.is_error is True
        assert len(r_err.content[0].text.encode("utf-8")) <= MAX_ENVELOPE_BYTES
        err_code = r_err.structured_content["error"]["code"]
        assert err_code == ErrorCode.VALIDATION_ERROR.value
        assert "extrude" in r_err.structured_content["error"]["fix_hint"]

        # 5. creo_guide + creo_reverse + creo_recover
        r_guide = await server.call_tool("creo_guide", {"topic": "toy_macros", "op_name": "macro:boss"})
        assert not r_guide.is_error
        r_rev = await server.call_tool("creo_reverse", {"mode": "caliper_blueprint", "inputs": {}})
        assert not r_rev.is_error
        assert len(r_rev.content[0].text.encode("utf-8")) <= MAX_ENVELOPE_BYTES
        r_rec = await server.call_tool("creo_recover", {"action": "inspect_lock"})
        assert not r_rec.is_error
        assert len(r_rec.content[0].text.encode("utf-8")) <= MAX_ENVELOPE_BYTES

        # 6. creo_recover(setup_callback) stays <= 1,536B with single requires_creo_restart (no bloated details)
        r_cb = await server.call_tool("creo_recover", {"action": "setup_callback", "apply": False})
        assert not r_cb.is_error
        assert len(r_cb.content[0].text.encode("utf-8")) <= MAX_ENVELOPE_BYTES
        cb_body = r_cb.structured_content
        assert "details" not in cb_body and "restart_creo_required" not in cb_body
        assert cb_body["requires_creo_restart"] is True

        # 7. creo_model optional verify.render_preview=True attaches <150KB JPEG ImageContent
        r_prev = await server.call_tool(
            "creo_model",
            {
                "target": "parts/shell_prev.prt",
                "create": True,
                "ops": valid_ops,
                "verify": {"render_preview": True},
            },
        )
        assert not r_prev.is_error
        assert len(r_prev.content) == 2
        assert len(r_prev.content[0].text.encode("utf-8")) <= MAX_ENVELOPE_BYTES
        assert r_prev.content[1].type == "image"
        prev_bytes = base64.b64decode(r_prev.content[1].data)
        assert 0 < len(prev_bytes) <= MAX_INLINE_IMAGE_BYTES

        # 8. creo_assemble compact envelope <= 1,536B
        r_asm = await server.call_tool(
            "creo_assemble",
            {
                "target": "asm/tank_pair.asm",
                "create": True,
                "actions": [
                    {"action": "place", "component": "parts/shell_l.prt", "constraints": [{"type": "default"}]},
                    {"action": "place", "component": "parts/shell_r.prt", "constraints": [{"type": "default"}]},
                ],
            },
        )
        assert not r_asm.is_error
        assert len(r_asm.content[0].text.encode("utf-8")) <= MAX_ENVELOPE_BYTES

        # 9. creo_dfm (11th tool) compact envelope <= 1,536B + inline <150KB heatmap ImageContent
        r_dfm = await server.call_tool(
            "creo_dfm",
            {
                "target": "parts/shell_l.prt",
                "main_pull_dir": [0.0, 0.0, 1.0],
                "surface_finish": "texture_fine",
                "render_heatmap": True,
            },
        )
        assert not r_dfm.is_error
        assert len(r_dfm.content) == 2
        assert len(r_dfm.content[0].text.encode("utf-8")) <= MAX_ENVELOPE_BYTES
        assert r_dfm.content[1].type == "image"
        hm_bytes = base64.b64decode(r_dfm.content[1].data)
        assert 0 < len(hm_bytes) <= MAX_INLINE_IMAGE_BYTES

    asyncio.run(_run())


def test_render_inline_six_views_and_compare_under_150kb(tmp_path: Path) -> None:
    server, _ = _make_server(tmp_path)
    ref_img = tmp_path / "ref_photo.png"
    Image.new("RGB", (800, 600), color=(220, 120, 80)).save(ref_img)

    async def _run() -> None:
        r_six = await server.call_tool(
            "creo_render",
            {"target": "parts/c_1.prt", "mode": "six_views", "inline_image": True},
        )
        assert not r_six.is_error
        assert len(r_six.content) == 2
        assert r_six.content[0].type == "text"
        assert len(r_six.content[0].text.encode("utf-8")) <= MAX_ENVELOPE_BYTES
        img_block = r_six.content[1]
        assert img_block.type == "image"
        assert img_block.mime_type == "image/jpeg"
        raw_jpeg = base64.b64decode(img_block.data)
        assert 0 < len(raw_jpeg) <= MAX_INLINE_IMAGE_BYTES
        with Image.open(io.BytesIO(raw_jpeg)) as parsed:
            assert parsed.format == "JPEG"
            assert parsed.width > 0 and parsed.height > 0

        r_cmp = await server.call_tool(
            "creo_render",
            {
                "target": "parts/c_1.prt",
                "mode": "compare",
                "reference_image": str(ref_img),
                "inline_image": True,
            },
        )
        assert not r_cmp.is_error
        assert len(r_cmp.content) == 2
        cmp_bytes = base64.b64decode(r_cmp.content[1].data)
        assert 0 < len(cmp_bytes) <= MAX_INLINE_IMAGE_BYTES

    asyncio.run(_run())
