# creo-mcp

Native **PTC Creo Parametric** MCP engine for AI-driven parametric CAD, injection-molding DFM audits, and six-view visual comparison.

This repository is a standalone open-source release of the Creo-MCP v2 stack:
a long-running native C++ Pro/TOOLKIT worker plus a Python MCP server that speaks a typed parametric DSL.

## Architecture

```text
MCP Client (Claude / Cursor / custom)
        │  stdio MCP 2.x
        ▼
Python package `creo_v2`
  · DSL compiler & sketch preflight
  · application services (model / DFM / export / reverse)
  · session isolation & force erase
        │  Win32 Named Pipe (0x02 frames)
        ▼
native/creo_worker.exe
  · PTC Creo Parametric Pro/TOOLKIT
  · feature creation, DFM probes, render, assemble
```

```mermaid
flowchart LR
  Client[MCP Client] --> Server[Python creo_v2 Server]
  Server -->|Named Pipe| Worker[creo_worker.exe]
  Worker --> Creo[PTC Creo Parametric]
```

## Core capabilities

- **Parametric DSL** with clamped B-spline interpolation for reverse-engineered curves and surfaces
- **Sketch weld / closure preflight** before native feature creation
- **Injection-molding DFM audit** with native four-panel heatmaps (thin wall, hotspot, draft, undercut)
- **Six-view render + visual diff** (`compute_six_view_visual_diff`) for factory comparison loops
- **Session isolation** and `session_erase_force` for deterministic multi-job cleanup

## Requirements

| Component | Notes |
|-----------|-------|
| OS | Windows 10/11 x64 |
| CAD | PTC Creo Parametric **12.x** with Pro/TOOLKIT |
| Compiler | Visual Studio 2022 Build Tools (MSVC) |
| Python | **3.11+** (3.12 recommended) |

Offline unit tests for `creo_v2` do **not** require a live Creo license.

## Quick start (Python)

```powershell
git clone git@github.com:0xLukin/creo_mcp.git
cd creo_mcp
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -e ".[re,dev]"
pytest tests/v2
```

Entry points after install:

```powershell
creo-mcp          # stdio MCP server (python -m creo_v2)
python -m creo_v2
```

## MCP client configuration (example)

```json
{
  "mcpServers": {
    "creo-mcp": {
      "command": "F:/path/to/creo_mcp/.venv/Scripts/creo-mcp.exe",
      "args": [],
      "env": {
        "CREO_ROOT": "C:/Program Files/PTC/Creo 12.4.0.0",
        "CREO_MCP_SESSION_ID": "dev"
      }
    }
  }
}
```

Point `CREO_ROOT` at your local Creo installation. Keep `config.json` (gitignored) for machine-local paths.

## Building the native worker

Sources live under `native/` (`worker.cpp`, `v2_*.cpp`, feature helpers).

```powershell
# After VS 2022 + Creo Pro/TOOLKIT env are configured:
pwsh .\tools\build_worker.ps1
```

Successful builds produce `build\creo_worker.exe`. The Python MCP layer talks to that binary over a named pipe (`\\.\pipe\creo_mcp_worker_<digest>`).

Helper scripts:

- `tools/gen_feat_types.py` — regenerate `native/feat_types_generated.inc`
- `tools/generate_constants.py` — emit toolkit capability macros
- `tools/compiler_preflight.py` — MSVC / SDK preflight checks

## Repository layout

```text
src/creo_v2/     Python MCP server, DSL, services, adapters
native/          C++ Pro/TOOLKIT worker sources
tests/v2/        Offline pytest suite for creo_v2
tools/           build and codegen helpers
.github/workflows/ci.yml
pyproject.toml
LICENSE          MIT
```

## Development checks

```powershell
$env:PYTHONPATH = "src"
pytest tests/v2 --cov=creo_v2 --cov-fail-under=90
ruff check src/creo_v2 tests/v2
mypy --strict src/creo_v2
```

CI on `main` runs the same gates on `windows-latest`.

## License

MIT License. Copyright (c) 2026 0xLukin.

creo-mcp is an independent project and is **not** an official PTC product.
Using Creo Pro/TOOLKIT still requires a valid PTC license and unlocked toolkit application.
