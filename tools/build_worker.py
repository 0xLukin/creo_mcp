"""Standalone MSVC + PTC Creo Pro/TOOLKIT native worker builder for creo-mcp.

Compiles native/*.cpp (including auto-discovered v2_*.cpp translation units) into:
  - build/creo_worker.exe
  - build/creo_blend_sync.dll
  - build/creo_blend_loader.dll

Requires Visual Studio 2022 Build Tools (x64) and a local PTC Creo 12.x Pro/TOOLKIT SDK.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

BASE_TUS: tuple[str, ...] = (
    "geometry.cpp",
    "generic.cpp",
    "generic_inspection.cpp",
    "generic_refs.cpp",
    "generic_sketch.cpp",
    "generic_solid.cpp",
    "generic_hole.cpp",
    "generic_round.cpp",
    "generic_pattern.cpp",
    "generic_dispatch.cpp",
    "generic_verify.cpp",
    "generic_session.cpp",
    "generic_run.cpp",
    "geometry_selectors.cpp",
    "semantic_geom_resolver.cpp",
    "sketch_coordinates.cpp",
    "sketch_solver.cpp",
    "mirror_draft_sweep.cpp",
    "smt_wall_bend.cpp",
    "smt_flange.cpp",
    "assembly_constraints.cpp",
    "sheetmetal_candidates.cpp",
    "surfaces.cpp",
    "surface_trim.cpp",
    "surface_group.cpp",
    "surface_curvature.cpp",
    "surface_quality.cpp",
    "spatial_curve.cpp",
    "edge_nearest.cpp",
    "point_probe.cpp",
    "surface_loft.cpp",
    "surface_round.cpp",
    "surface_boundary_fill.cpp",
    "quilt_merge.cpp",
    "project_curve.cpp",
    "import_geometry.cpp",
    "udf.cpp",
    "loft_mode.cpp",
    "loft_seed.cpp",
    "blend_create.cpp",
    "sketch_edit.cpp",
    "planar_wall.cpp",
    "base_flange.cpp",
    "placement.cpp",
    "linear_pattern.cpp",
    "feature_state.cpp",
    "operation_guard.cpp",
    "worker_daemon.cpp",
    "v2_inspect.cpp",
    "v2_export.cpp",
    "v2_render.cpp",
    "v2_exec.cpp",
    "v2_phase2_part.cpp",
    "v2_assemble.cpp",
    "v2_kinematics.cpp",
    "v2_dfm.cpp",
    "drawing.cpp",
    "worker.cpp",
)

NATIVE_BUILD_FLAGS = (
    "/nologo /MD /EHsc /std:c++17 /utf-8 /bigobj /W3 /we4552 "
    "/DPRO_MACHINE=36 /DPRO_OS=4 /DPRO_USE_VAR_ARGS"
)

WIN_LIBS = (
    "bcrypt.lib kernel32.lib user32.lib wsock32.lib advapi32.lib mpr.lib "
    "winspool.lib netapi32.lib psapi.lib gdi32.lib shell32.lib comdlg32.lib "
    "ole32.lib ws2_32.lib"
)

DEFAULT_VCVARS_CANDIDATES: tuple[str, ...] = (
    r"C:\Program Files\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat",
    r"C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat",
    r"C:\Program Files\Microsoft Visual Studio\2022\Professional\VC\Auxiliary\Build\vcvars64.bat",
    r"C:\Program Files\Microsoft Visual Studio\2022\Enterprise\VC\Auxiliary\Build\vcvars64.bat",
)


def _normalize_lf(data: bytes) -> bytes:
    return data.replace(b"\r\n", b"\n")


def _load_config(repo_root: Path) -> dict[str, object]:
    cfg_path = repo_root / "config.json"
    if cfg_path.is_file():
        data = json.loads(cfg_path.read_text(encoding="utf-8-sig"))
        if isinstance(data, dict):
            return data
    return {}


def _resolve_creo_root(cfg: dict[str, object], cli_root: str | None) -> Path:
    raw = cli_root or os.environ.get("CREO_ROOT") or str(cfg.get("creo_root") or "")
    if not raw:
        raise RuntimeError(
            "CREO_ROOT is not set and config.json does not specify 'creo_root'. "
            "Copy examples/config.example.json to config.json first."
        )
    root = Path(raw)
    if not (root / "Common Files" / "protoolkit" / "includes" / "ProToolkit.h").is_file():
        raise RuntimeError(f"Pro/TOOLKIT SDK not found under creo_root={root}")
    return root


def _resolve_vcvars64(cfg: dict[str, object], cli_vcvars: str | None) -> Path:
    candidates: list[str] = []
    if cli_vcvars:
        candidates.append(cli_vcvars)
    if os.environ.get("VCVARS64"):
        candidates.append(os.environ["VCVARS64"])
    if cfg.get("vcvars64"):
        candidates.append(str(cfg["vcvars64"]))
    candidates.extend(DEFAULT_VCVARS_CANDIDATES)
    for item in candidates:
        p = Path(item)
        if p.is_file():
            return p
    raise RuntimeError(
        "Visual Studio 2022 vcvars64.bat not found. Install VS 2022 C++ Build Tools "
        "or set 'vcvars64' in config.json."
    )


def _discover_translation_units(native_dir: Path) -> list[str]:
    tus = list(BASE_TUS)
    existing = set(tus)
    extra_v2 = sorted(p.name for p in native_dir.glob("v2_*.cpp") if p.name not in existing)
    if extra_v2:
        insert_at = tus.index("worker.cpp") if "worker.cpp" in tus else len(tus)
        for idx, name in enumerate(extra_v2):
            tus.insert(insert_at + idx, name)
    return [name for name in tus if (native_dir / name).is_file()]


def _compute_source_digest(native_dir: Path, sdk_includes: Path) -> str:
    digest = hashlib.sha256()
    for p in sorted(
        p for p in native_dir.rglob("*") if p.suffix in (".cpp", ".h", ".hpp", ".inc")
    ):
        digest.update(_normalize_lf(p.read_bytes()))
    for p in sorted(sdk_includes.rglob("*.h")):
        rel = p.relative_to(sdk_includes).as_posix().encode()
        digest.update(b"\0SDK_HEADER\0" + rel + p.read_bytes())
    digest.update(b"\0NATIVE_BUILD_FLAGS\0" + NATIVE_BUILD_FLAGS.encode() + b"\0")
    return digest.hexdigest()


def _run_codegen(repo_root: Path, build_dir: Path) -> None:
    for script_name, log_name in (
        ("generate_constants.py", "generate_constants.log"),
        ("gen_feat_types.py", "gen_feat_types.log"),
    ):
        script = repo_root / "tools" / script_name
        if not script.is_file():
            continue
        with (build_dir / log_name).open("wb") as log_fp:
            proc = subprocess.run(
                [sys.executable, str(script)],
                cwd=repo_root,
                stdout=log_fp,
                stderr=subprocess.STDOUT,
                timeout=60,
            )
        if proc.returncode != 0:
            raise RuntimeError(f"{script_name} failed (exit={proc.returncode}); see {build_dir / log_name}")


def _verify_worker_binary(exe: Path, creo_root: Path, expected_digest: str) -> dict[str, object]:
    env = os.environ.copy()
    common = creo_root / "Common Files"
    dll_dirs = [
        str(d)
        for d in (
            common / "x86e_win64" / "lib",
            common / "x86e_win64" / "obj",
            common / "libs" / "dfor" / "lib",
        )
        if d.is_dir()
    ]
    if dll_dirs:
        env["PATH"] = ";".join(dll_dirs) + ";" + env.get("PATH", "")
    proc = subprocess.run(
        [str(exe), "build-info"],
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=20,
    )
    if proc.returncode != 0:
        raise RuntimeError(f"creo_worker.exe build-info failed (exit={proc.returncode}): {proc.stderr}")
    info = json.loads(proc.stdout)
    embedded = str(info.get("source_digest") or "").strip().lower()
    if embedded != expected_digest.lower():
        raise RuntimeError(
            f"Embedded source_digest mismatch: binary={embedded} != expected={expected_digest}"
        )
    return info


def build_worker(
    *,
    repo_root: Path,
    creo_root_arg: str | None = None,
    vcvars_arg: str | None = None,
    force: bool = False,
    check_env_only: bool = False,
) -> Path:
    cfg = _load_config(repo_root)
    creo_root = _resolve_creo_root(cfg, creo_root_arg)
    vcvars64 = _resolve_vcvars64(cfg, vcvars_arg)
    sdk = creo_root / "Common Files" / "protoolkit"
    sdk_includes = sdk / "includes"
    sdk_obj = sdk / "x86e_win64" / "obj"
    native_dir = repo_root / "native"
    build_dir = repo_root / "build"
    obj_dir = build_dir / "obj"
    build_dir.mkdir(parents=True, exist_ok=True)
    obj_dir.mkdir(parents=True, exist_ok=True)

    exe = build_dir / "creo_worker.exe"
    blend_dll = build_dir / "creo_blend_sync.dll"
    loader_dll = build_dir / "creo_blend_loader.dll"
    stamp = build_dir / "source.sha256"

    if check_env_only:
        print(f"[build_worker] CREO_ROOT : {creo_root}")
        print(f"[build_worker] SDK       : {sdk}")
        print(f"[build_worker] vcvars64  : {vcvars64}")
        print(f"[build_worker] Binary    : {'EXISTS ' + str(exe) if exe.is_file() else 'NOT BUILT YET'}")
        return exe

    print("[build_worker] Running SDK codegen (generate_constants.py, gen_feat_types.py)...")
    _run_codegen(repo_root, build_dir)

    fingerprint = _compute_source_digest(native_dir, sdk_includes)
    if (
        not force
        and exe.is_file()
        and stamp.is_file()
        and stamp.read_text(encoding="utf-8").strip().lower() == fingerprint.lower()
    ):
        print(f"[build_worker] Cache hit: {exe} (digest={fingerprint[:16]}...)")
        _verify_worker_binary(exe, creo_root, fingerprint)
        return exe

    tus = _discover_translation_units(native_dir)
    print(f"[build_worker] Compiling {len(tus)} translation units + PCH with MSVC x64...")

    sdk_flags = f'{NATIVE_BUILD_FLAGS} /I"{sdk_includes}"'
    pch_file = build_dir / "worker.pch"
    pch_obj = obj_dir / "pch.obj"
    worker_obj = obj_dir / "worker.obj"

    other_sources = [native_dir / name for name in tus if name != "worker.cpp"]
    rsp_file = build_dir / "sources.rsp"
    rsp_file.write_text("\n".join(f'"{p}"' for p in other_sources) + "\n", encoding="utf-8")

    objects = " ".join([f'"{pch_obj}"'] + [f'"{obj_dir / (Path(name).stem + ".obj")}"' for name in tus])
    worker_libs = " ".join(
        f'"{sdk_obj / lib}"' for lib in ("protkmd_NU.lib", "ptasyncmd.lib", "ucore.lib", "udata.lib")
    )
    dll_libs = " ".join(
        f'"{sdk_obj / lib}"' for lib in ("protk_dllmd_NU.lib", "ucore.lib", "udata.lib")
    )

    batch_lines = [
        "@echo off",
        "setlocal DisableDelayedExpansion",
        f'call "{vcvars64}"',
        "if errorlevel 1 exit /b 4",
        f'"{sys.executable}" "{repo_root / "tools" / "compiler_preflight.py"}"',
        "if errorlevel 1 exit /b 4",
        f'cl {sdk_flags} /c "{native_dir / "pch.cpp"}" /Yc"pch.h" /Fp"{pch_file}" /Fo"{pch_obj}"',
        "if errorlevel 1 exit /b 2",
        f'cl {sdk_flags} /MP /c @"{rsp_file}" /Yu"pch.h" /Fp"{pch_file}" /Fo"{obj_dir}\\\\"',
        "if errorlevel 1 exit /b 2",
        f'cl {sdk_flags} /DCREO_MCP_BUILD_SOURCE_DIGEST=\\"{fingerprint}\\" /c "{native_dir / "worker.cpp"}" /Yu"pch.h" /Fp"{pch_file}" /Fo"{worker_obj}"',
        "if errorlevel 1 exit /b 2",
        f'link /nologo /MACHINE:X64 /SUBSYSTEM:CONSOLE /OUT:"{exe}" {objects} {worker_libs} {WIN_LIBS}',
        "if errorlevel 1 exit /b 3",
        f'cl /nologo /MD /EHsc /std:c++17 /utf-8 /W3 /we4552 /DPRO_MACHINE=36 /DPRO_OS=4 /I"{sdk_includes}" /c "{native_dir / "blend_sync.cpp"}" /Fo"{build_dir / "blend_sync.obj"}"',
        "if errorlevel 1 exit /b 2",
        f'link /nologo /DLL /MACHINE:X64 /OUT:"{blend_dll}" "{build_dir / "blend_sync.obj"}" {WIN_LIBS}',
        "if errorlevel 1 exit /b 3",
        f'cl /nologo /MD /EHsc /std:c++17 /utf-8 /W3 /we4552 /DPRO_MACHINE=36 /DPRO_OS=4 /I"{sdk_includes}" /c "{native_dir / "blend_loader.cpp"}" /Fo"{build_dir / "blend_loader.obj"}"',
        "if errorlevel 1 exit /b 2",
        f'link /nologo /DLL /MACHINE:X64 /OUT:"{loader_dll}" "{build_dir / "blend_loader.obj"}" {dll_libs} {WIN_LIBS}',
        "if errorlevel 1 exit /b 3",
        "exit /b 0",
    ]
    cmd_script = build_dir / "build.cmd"
    cmd_script.write_text("\n".join(batch_lines) + "\n", encoding="utf-8")

    build_log = build_dir / "build.log"
    with build_log.open("wb") as log_fp:
        proc = subprocess.run(
            ["cmd.exe", "/d", "/c", str(cmd_script)],
            cwd=build_dir,
            stdout=log_fp,
            stderr=subprocess.STDOUT,
            timeout=600,
        )
    if proc.returncode != 0:
        tail = "\n".join(build_log.read_text(encoding="utf-8", errors="replace").splitlines()[-60:])
        raise RuntimeError(f"Native build failed (exit={proc.returncode}). Log tail:\n{tail}")

    stamp.write_text(fingerprint, encoding="utf-8")
    info = _verify_worker_binary(exe, creo_root, fingerprint)
    print(f"[build_worker] SUCCESS: {exe}")
    print(f"[build_worker] Verified source_digest: {fingerprint}")
    print(f"[build_worker] build-info features: {json.dumps(info.get('features', {}), ensure_ascii=False)}")
    return exe


def main() -> int:
    parser = argparse.ArgumentParser(description="Build Creo-MCP native Pro/TOOLKIT worker.")
    parser.add_argument("--creo-root", default=None, help="Override CREO_ROOT installation directory.")
    parser.add_argument("--vcvars64", default=None, help="Override path to VS 2022 vcvars64.bat.")
    parser.add_argument("--force", action="store_true", help="Force full rebuild even if digest matches.")
    parser.add_argument("--check-env", action="store_true", help="Only verify SDK and MSVC paths.")
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parents[1]
    build_worker(
        repo_root=repo_root,
        creo_root_arg=args.creo_root,
        vcvars_arg=args.vcvars64,
        force=args.force,
        check_env_only=args.check_env,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
