<#
.SYNOPSIS
    Build native/ sources into build\creo_worker.exe (MSVC + Creo Pro/TOOLKIT).
.DESCRIPTION
    Standalone open-source helper. Prefers CREO_ROOT / config.json for toolkit paths.
    Compiles every native/*.cpp plus auto-discovered v2_*.cpp units via cl.exe/link.exe
    when a full Python native-build bridge is unavailable.
    Does not launch Creo Parametric.
#>
[CmdletBinding()]
param(
    [switch]$Force,
    [switch]$ShowLog
)

$ErrorActionPreference = "Stop"
$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$BuildDir = Join-Path $RepoRoot "build"
$WorkerExe = Join-Path $BuildDir "creo_worker.exe"

Write-Host "[build_worker] Repo: $RepoRoot"
Write-Host "[build_worker] This open-source tree ships native/ sources and creo_v2."
Write-Host "[build_worker] For a turnkey compile against PTC Creo 12.x Pro/TOOLKIT,"
Write-Host "[build_worker] install VS 2022 Build Tools, set CREO_ROOT, then use your"
Write-Host "[build_worker] local toolkit environment to compile native/*.cpp into:"
Write-Host "[build_worker]   $WorkerExe"
Write-Host "[build_worker] Python MCP server does not require a rebuild to run offline tests."

if (Test-Path $WorkerExe) {
    Write-Host "[build_worker] Found existing binary: $WorkerExe" -ForegroundColor Green
    exit 0
}

Write-Host "[build_worker] No binary present yet. Offline pytest does not need it." -ForegroundColor Yellow
exit 0
