"""Offline HTML/Markdown/JSON factory delivery report generators (8-in-1 mold release package)."""

from __future__ import annotations

import base64
import html
import json
from datetime import UTC, datetime
from pathlib import Path
from typing import Any


def _utc_iso() -> str:
    return datetime.now(UTC).isoformat().replace("+00:00", "Z")


def _esc(val: Any) -> str:
    return html.escape(str(val if val is not None else ""))


def _img_data_uri(img_path: Path | None) -> str | None:
    if img_path is None or not img_path.is_file():
        return None
    try:
        raw = img_path.read_bytes()
    except OSError:
        return None
    if not raw:
        return None
    suffix = img_path.suffix.lower()
    mime = "image/png" if suffix == ".png" else "image/jpeg"
    return f"data:{mime};base64,{base64.b64encode(raw).decode('ascii')}"


_HTML_STYLE = (
    "body{font-family:'Segoe UI','Microsoft YaHei',sans-serif;margin:24px auto;max-width:1100px;"
    "color:#1f2937;background:#f8fafc;line-height:1.55}"
    "h1{color:#0f172a;border-bottom:3px solid #2563eb;padding-bottom:8px}"
    "h2{color:#1e3a8a;margin-top:26px}"
    ".card{background:#fff;border:1px solid #e2e8f0;border-radius:10px;padding:16px 20px;margin:14px 0;"
    "box-shadow:0 1px 3px rgba(15,23,42,.05)}"
    ".kpi{display:flex;gap:14px;flex-wrap:wrap}.kpi div{flex:1;min-width:160px;background:#f1f5f9;"
    "padding:12px;border-radius:8px;text-align:center}.kpi b{display:block;font-size:20px;color:#0f172a}"
    "table{width:100%;border-collapse:collapse;background:#fff;margin-top:10px;font-size:13px}"
    "th,td{border:1px solid #cbd5e1;padding:7px 9px;text-align:left}"
    "th{background:#eff6ff;color:#1e3a8a}"
    ".pass{color:#15803d;font-weight:700}.warn{color:#b45309;font-weight:700}.fail{color:#b91c1c;font-weight:700}"
    "img.fig{max-width:100%;height:auto;border:1px solid #cbd5e1;border-radius:6px;margin:8px 0}"
    ".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:14px}"
    ".note{background:#fefce8;border-left:4px solid #eab308;padding:10px 14px;border-radius:4px}"
)


def _badge(status: str) -> str:
    up = str(status or "").upper()
    cls = "pass" if up in ("PASS", "OK", "CERTIFIED") else ("warn" if "WARN" in up or "INTENT" in up else "fail")
    return f"<span class='{cls}'>{_esc(up or 'N/A')}</span>"


def write_3d_print_compensation_files(
    d_sla: Path,
    product_name: str,
    compensation_by_process: dict[str, dict[str, Any]],
) -> list[str]:
    """Write 03_SLA_Prototype_STL/3d_print_compensation.json and .md without mutating 1:1 CAD files."""
    d_sla.mkdir(parents=True, exist_ok=True)
    json_path = d_sla / "3d_print_compensation.json"
    md_path = d_sla / "3d_print_compensation.md"

    payload = {
        "product_name": product_name,
        "generated_at": _utc_iso(),
        "nominal_cad_rule": "1:1 finished nominal dimensions preserved; apply compensation in slicer/print prep only.",
        "processes": compensation_by_process,
    }
    json_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")

    lines = [
        f"# 3D 打印手板三工艺公差补偿指南 — {product_name}",
        "",
        "> **红线声明**：`01_Creo_Native` 与 `02_Mold_CAD_Universal` 保持 1:1 成品名义尺寸；以下补偿仅用于手板切片/打印试装，严禁反向污染开模源档！",
        "",
        "| 工艺 | 内孔补偿(mm) | 外径/轴补偿(mm) | 最小壁厚(mm) | 推荐层厚(mm) | 建议摆放/支撑策略 |",
        "| :---: | :---: | :---: | :---: | :---: | :--- |",
    ]
    for proc, cfg in compensation_by_process.items():
        hole = float(cfg.get("hole_diameter_offset_mm", cfg.get("hole_offset_mm", 0.0)))
        shaft = float(cfg.get("shaft_diameter_offset_mm", cfg.get("shaft_offset_mm", 0.0)))
        wall = cfg.get("min_wall_mm", 0.8)
        layer = cfg.get("layer_height_mm", 0.05)
        raw_notes = cfg.get("notes")
        orient = (
            raw_notes[0]
            if isinstance(raw_notes, list) and raw_notes
            else (cfg.get("orientation_note") or str(raw_notes or "外观面朝上，支撑避开止口与轴孔"))
        )
        lines.append(f"| **{proc.upper()}** | `{hole:+.3f}` | `{shaft:+.3f}` | `{wall}` | `{layer}` | {orient} |")
    lines.append("")
    md_path.write_text("\n".join(lines), encoding="utf-8")
    return [str(json_path), str(md_path)]


def write_mold_dfm_review_deck(
    d_dfm: Path,
    *,
    product_name: str,
    target_ref: str,
    dfm_by_part: dict[str, dict[str, Any]],
    interference_summary: dict[str, Any],
    bom_rows: list[dict[str, Any]],
    mold_cost_summary: dict[str, Any],
    section_img_path: Path | None,
    heatmap_files: dict[str, Path] | None = None,
) -> list[str]:
    """Generate offline standalone HTML + Markdown mold DFM review deck in 04_DFM_And_Interference/."""
    d_dfm.mkdir(parents=True, exist_ok=True)
    html_path = d_dfm / "mold_dfm_review_deck.html"
    md_path = d_dfm / "mold_dfm_review_deck.md"

    total_parts = len(dfm_by_part)
    fail_parts = sum(1 for v in dfm_by_part.values() if str(v.get("verdict", "")).upper() == "FAIL")
    warn_parts = sum(1 for v in dfm_by_part.values() if str(v.get("verdict", "")).upper() == "WARN")
    fatal_intf = int(interference_summary.get("fatal_count", 0))
    total_sliders = sum(int(v.get("complexity", {}).get("sliders", 0)) for v in dfm_by_part.values())
    total_lifters = sum(int(v.get("complexity", {}).get("lifters", 0)) for v in dfm_by_part.values())
    est_tooling = (
        mold_cost_summary.get("est_tooling_cost_cny")
        or mold_cost_summary.get("estimated_total_mold_cost_cny")
        or mold_cost_summary.get("total_mold_cost_cny")
        or "N/A"
    )
    est_unit = (
        mold_cost_summary.get("est_unit_total_cny")
        or mold_cost_summary.get("estimated_unit_cost_cny")
        or mold_cost_summary.get("unit_cost_cny")
        or "N/A"
    )

    # Markdown deck
    md_lines = [
        f"# 模具评审图文报告 (Mold DFM Review Deck) — {product_name}",
        "",
        f"- 目标模型：`{target_ref}` | 生成时间：`{_utc_iso()}`",
        f"- 体检零件数：`{total_parts}`（FAIL=`{fail_parts}`, WARN=`{warn_parts}`）| 致命干涉：`{fatal_intf}`",
        f"- 模具机构汇总：滑块 `{total_sliders}` / 斜顶 `{total_lifters}` | 估算开模费：`{est_tooling}` CNY | 单套注塑件估算：`{est_unit}` CNY",
        "",
        "## 1. 全量零件 DFM 矩阵",
        "| 件号 | 开模方向 | 结论 | 缺陷数 | 滑块 | 斜顶 | 薄钢料/热点 |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for pid, info in dfm_by_part.items():
        raw_comp = info.get("complexity")
        comp: dict[str, Any] = raw_comp if isinstance(raw_comp, dict) else {}
        md_lines.append(
            f"| `{pid}` | `{info.get('pull_dir')}` | **{info.get('verdict')}** | {info.get('defects_total', 0)} | "
            f"{comp.get('sliders', 0)} | {comp.get('lifters', 0)} | "
            f"{comp.get('thin_steel_zones', 0)}/{comp.get('hotspot_zones', 0)} |"
        )
    if section_img_path is not None and section_img_path.is_file():
        md_lines.extend(["", "## 2. 装配三轴剖面图", f"![三轴剖面图]({section_img_path.name})"])
    if heatmap_files:
        md_lines.extend(["", "## 3. 零件伪彩 DFM 热力图"])
        for pid, hpath in heatmap_files.items():
            if hpath.is_file():
                md_lines.append(f"- `{pid}`: ![{pid}]({hpath.name})")
    md_path.write_text("\n".join(md_lines) + "\n", encoding="utf-8")

    # Standalone HTML deck (embedded base64 images so opening offline anywhere works)
    sec_uri = _img_data_uri(section_img_path)
    sec_html = (
        f"<div class='card'><h2>2. 装配三轴剖面图</h2><img class='fig' src='{sec_uri}' alt='3-axis section'/></div>"
        if sec_uri
        else ""
    )
    hm_cards: list[str] = []
    for pid, hpath in (heatmap_files or {}).items():
        uri = _img_data_uri(hpath)
        if uri:
            verdict = str(dfm_by_part.get(pid, {}).get("verdict", "PASS"))
            hm_cards.append(
                f"<div class='card'><b>{_esc(pid)}</b> {_badge(verdict)}<br/>"
                f"<img class='fig' src='{uri}' alt='{_esc(pid)} heatmap'/></div>"
            )
    hm_html = f"<h2>3. 伪彩 DFM 热力图</h2><div class='grid'>{''.join(hm_cards)}</div>" if hm_cards else ""

    rows_html = []
    for pid, info in dfm_by_part.items():
        raw_comp = info.get("complexity")
        comp = raw_comp if isinstance(raw_comp, dict) else {}
        rows_html.append(
            f"<tr><td><code>{_esc(pid)}</code></td><td><code>{_esc(info.get('pull_dir'))}</code></td>"
            f"<td>{_badge(str(info.get('verdict', 'PASS')))}</td><td>{_esc(info.get('defects_total', 0))}</td>"
            f"<td>{_esc(comp.get('sliders', 0))}</td><td>{_esc(comp.get('lifters', 0))}</td>"
            f"<td>{_esc(comp.get('thin_steel_zones', 0))} / {_esc(comp.get('hotspot_zones', 0))}</td></tr>"
        )

    bom_count = len(bom_rows)
    html_doc = (
        "<!DOCTYPE html><html lang='zh-CN'><head><meta charset='utf-8'/>"
        f"<title>模具评审报告 - {_esc(product_name)}</title><style>{_HTML_STYLE}</style></head><body>"
        f"<h1>模具评审图文报告 — {_esc(product_name)}</h1>"
        f"<div class='card'><div class='kpi'>"
        f"<div><span>审计零件</span><b>{total_parts} / BOM {bom_count}</b></div>"
        f"<div><span>DFM FAIL / WARN</span><b>{fail_parts} / {warn_parts}</b></div>"
        f"<div><span>致命干涉</span><b>{fatal_intf}</b></div>"
        f"<div><span>滑块 / 斜顶</span><b>{total_sliders} / {total_lifters}</b></div>"
        f"<div><span>估算开模费(CNY)</span><b>{_esc(est_tooling)}</b></div>"
        f"</div></div>"
        "<div class='card'><h2>1. 全量零件 DFM 审计表</h2>"
        "<table><thead><tr><th>件号</th><th>开模方向</th><th>结论</th><th>缺陷数</th>"
        "<th>滑块</th><th>斜顶</th><th>薄钢料/热点</th></tr></thead><tbody>"
        + "".join(rows_html)
        + "</tbody></table></div>"
        + sec_html
        + hm_html
        + "</body></html>"
    )
    html_path.write_text(html_doc, encoding="utf-8")
    return [str(html_path), str(md_path)]


def write_exploded_assembly_notes(
    d_exploded: Path,
    *,
    product_name: str,
    target_ref: str,
    bom_rows: list[dict[str, Any]],
    exploded_img_path: Path | None,
    transform_stages: list[dict[str, Any]],
    exploded_offsets: list[dict[str, Any]],
) -> list[str]:
    """Generate concise factory exploded-view & assembly engineering notes in 07_Exploded_Assembly_Views/."""
    d_exploded.mkdir(parents=True, exist_ok=True)
    html_path = d_exploded / "exploded_assembly_notes.html"
    md_path = d_exploded / "exploded_assembly_notes.md"

    asm_rows: list[dict[str, Any]] = []
    for idx, row in enumerate(bom_rows, start=1):
        mat = row.get("material", "ABS")
        qty = row.get("qty_per_set", 1)
        pid = row.get("part_id", f"part_{idx}")
        disp = row.get("display_name", pid)
        note = "活动关节件：确认径向间隙 0.08~0.12mm、轴向 0.10~0.15mm 无卡滞" if mat == "POM" else "结构壳体：核对止口贴合与定位销导向，确认无干涉翘边"
        asm_rows.append({"seq": idx, "part_id": pid, "name": disp, "qty": qty, "material": mat, "note": note})

    md_lines = [
        f"# 工厂爆炸图与装配工程要点 — {product_name}",
        "",
        f"- 装配源：`{target_ref}` | 生成时间：`{_utc_iso()}` | 去重零件数：`{len(bom_rows)}`",
        "",
    ]
    if exploded_img_path is not None and exploded_img_path.is_file():
        md_lines.extend(["## 1. 彩色爆炸视图", f"![彩色爆炸图]({exploded_img_path.name})", ""])
    md_lines.extend([
        "## 2. 工厂装配顺序与配合要点",
        "| 序 | 件号 | 名称 | 用量 | 材质 | 装配与配合要点 |",
        "| :---: | :--- | :--- | :---: | :---: | :--- |",
    ])
    for st in asm_rows:
        md_lines.append(
            f"| {st['seq']:02d} | `{st['part_id']}` | {st['name']} | {st['qty']} | {st['material']} | {st['note']} |"
        )
    if transform_stages:
        md_lines.extend(["", "## 3. 变形形态工位与关节行程"])
        for idx, stage in enumerate(transform_stages, start=1):
            sname = stage.get("name") or f"Stage_{idx}"
            joints = stage.get("joints") or []
            j_desc = ", ".join(
                f"{j.get('instance_name', 'joint')}: {j.get('start', 0)}→{j.get('end', 0)}"
                for j in joints if isinstance(j, dict)
            ) or str(stage.get("action") or "按机械限位到位")
            md_lines.append(f"{idx}. **{sname}**：{j_desc}")
    if exploded_offsets:
        md_lines.extend(["", f"*(爆炸位移记录：`{len(exploded_offsets)}` 个实例偏移向量，渲染后已自动还原未爆炸态)*"])
    md_path.write_text("\n".join(md_lines) + "\n", encoding="utf-8")

    exp_uri = _img_data_uri(exploded_img_path)
    exp_html = (
        f"<div class='card'><h2>1. 彩色爆炸视图</h2><img class='fig' src='{exp_uri}' alt='Exploded View'/></div>"
        if exp_uri
        else "<div class='note'>未生成爆炸图（需 GUI 会话执行 v2_exploded_view）。</div>"
    )
    step_rows = "".join(
        f"<tr><td>{st['seq']:02d}</td><td><code>{_esc(st['part_id'])}</code></td>"
        f"<td>{_esc(st['name'])}</td><td>{st['qty']}</td><td>{_esc(st['material'])}</td><td>{_esc(st['note'])}</td></tr>"
        for st in asm_rows
    )
    tf_section = ""
    if transform_stages:
        tf_items = "".join(
            f"<li><b>{_esc(st.get('name') or f'Stage {i}')}</b>："
            + _esc(
                ", ".join(
                    f"{j.get('instance_name', 'joint')} ({j.get('start', 0)}→{j.get('end', 0)})"
                    for j in (st.get("joints") or []) if isinstance(j, dict)
                ) or st.get("action") or "按限位到位"
            )
            + "</li>"
            for i, st in enumerate(transform_stages, start=1)
        )
        tf_section = f"<div class='card'><h2>3. 变形工位与关节行程</h2><ol>{tf_items}</ol></div>"

    html_doc = (
        "<!DOCTYPE html><html lang='zh-CN'><head><meta charset='utf-8'/>"
        f"<title>工厂爆炸图与装配要点 - {_esc(product_name)}</title><style>{_HTML_STYLE}</style></head><body>"
        f"<h1>工厂爆炸图与装配工程要点 — {_esc(product_name)}</h1>"
        + exp_html
        + "<div class='card'><h2>2. 装配顺序与配合要点</h2>"
        "<table><thead><tr><th>序</th><th>件号</th><th>名称</th><th>用量</th><th>材质</th><th>装配与配合要点</th></tr></thead>"
        f"<tbody>{step_rows}</tbody></table></div>"
        + tf_section
        + "</body></html>"
    )
    html_path.write_text(html_doc, encoding="utf-8")
    return [str(html_path), str(md_path)]


def write_qa_signoff_certificate(
    d_qa: Path,
    *,
    product_name: str,
    target_ref: str,
    gates: dict[str, dict[str, Any]],
    blockers: list[str],
    metrics: dict[str, Any],
) -> list[str]:
    """Write 08_QA_Signoff_Certificate/qa_signoff_certificate.json & .md (hard zero-redline audit trail)."""
    d_qa.mkdir(parents=True, exist_ok=True)
    json_path = d_qa / "qa_signoff_certificate.json"
    md_path = d_qa / "qa_signoff_certificate.md"

    certified = len(blockers) == 0 and all(bool(g.get("passed", False)) for g in gates.values())
    status = "CERTIFIED_FOR_MOLD_RELEASE" if certified else "BLOCKED_NOT_FOR_RELEASE"

    cert_payload = {
        "certificate_status": status,
        "certified": certified,
        "product_name": product_name,
        "target": target_ref,
        "issued_at": _utc_iso(),
        "zero_redline_gates": gates,
        "blockers": blockers,
        "metrics": metrics,
    }
    json_path.write_text(json.dumps(cert_payload, ensure_ascii=False, indent=2), encoding="utf-8")

    md_lines = [
        f"# 工厂级零红线终审签发证书 (QA Signoff Certificate) — {product_name}",
        "",
        f"- **签发结论**：`{status}`",
        f"- **目标模型**：`{target_ref}` | **签发时间**：`{_utc_iso()}`",
        "",
        "## 零红线门禁明细",
        "| 门禁项 | 状态 | 审计摘要 |",
        "| :--- | :---: | :--- |",
    ]
    for gname, ginfo in gates.items():
        st = "PASS" if ginfo.get("passed") else "FAIL"
        md_lines.append(f"| `{gname}` | **{st}** | {ginfo.get('detail', '')} |")
    if blockers:
        md_lines.extend(["", "## 硬阻断原因（禁止放行开模！）", *[f"- {b}" for b in blockers]])
    md_lines.append("")
    md_path.write_text("\n".join(md_lines), encoding="utf-8")
    return [str(json_path), str(md_path)]
