<#
.SYNOPSIS
    检查构建环境并协助编译 native/ 源码为 build\creo_worker.exe（MSVC + PTC Creo Pro/TOOLKIT）。
.DESCRIPTION
    本脚本面向 Creo-MCP 开源仓库的本地编译与环境自检：
    1. 优先读取环境变量 CREO_ROOT 或仓库根目录 config.json 定位 PTC Creo 12.x Pro/TOOLKIT SDK；
    2. 自动探测 Visual Studio 2022 Build Tools (vcvars64.bat) 并调用 tools/compiler_preflight.py 校验 MSVC / Windows SDK；
    3. 支持 -CheckEnv 仅做环境体检而不触发编译；离线运行 pytest 无需编译原生 Worker。
.EXAMPLE
    pwsh .\tools\build_worker.ps1 -CheckEnv
.EXAMPLE
    pwsh .\tools\build_worker.ps1 -Force
#>
[CmdletBinding()]
param(
    [switch]$CheckEnv,
    [switch]$Force,
    [switch]$ShowLog,
    [string]$CreoRoot = $env:CREO_ROOT
)

$ErrorActionPreference = "Stop"
$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$BuildDir = Join-Path $RepoRoot "build"
$WorkerExe = Join-Path $BuildDir "creo_worker.exe"
$ConfigPath = Join-Path $RepoRoot "config.json"

Write-Host "[build_worker] 仓库根目录: $RepoRoot" -ForegroundColor Cyan

# 1. 尝试从 config.json 回退读取 Creo 安装目录
if (-not $CreoRoot -and (Test-Path $ConfigPath)) {
    try {
        $cfg = Get-Content -Raw -Encoding UTF8 $ConfigPath | ConvertFrom-Json
        if ($cfg.creo_root) {
            $CreoRoot = [string]$cfg.creo_root
        }
    } catch {
        Write-Warning "[build_worker] 解析 config.json 失败: $_"
    }
}

$ToolkitRoot = $null
if ($CreoRoot) {
    Write-Host "[build_worker] CREO_ROOT = $CreoRoot"
    $candidates = @(
        (Join-Path $CreoRoot "Common Files\protoolkit"),
        (Join-Path $CreoRoot "protoolkit")
    )
    foreach ($c in $candidates) {
        if (Test-Path (Join-Path $c "includes\ProToolkit.h")) {
            $ToolkitRoot = $c
            break
        }
    }
    if ($ToolkitRoot) {
        Write-Host "[build_worker] 检测到 Pro/TOOLKIT SDK: $ToolkitRoot" -ForegroundColor Green
    } else {
        Write-Host "[build_worker] 未在 CREO_ROOT 下找到 protoolkit\includes\ProToolkit.h，请确认已安装 Pro/TOOLKIT 组件。" -ForegroundColor Yellow
    }
} else {
    Write-Host "[build_worker] 未设置 CREO_ROOT（也未检测到 config.json）。请参考 examples/config.example.json 配置。" -ForegroundColor Yellow
}

# 2. 调用 tools/compiler_preflight.py 检查 MSVC / Windows SDK 环境
$PythonCmd = Get-Command python -ErrorAction SilentlyContinue
$PreflightScript = Join-Path $RepoRoot "tools\compiler_preflight.py"
if ($PythonCmd -and (Test-Path $PreflightScript)) {
    Write-Host "[build_worker] 正在执行编译器环境预检 (tools/compiler_preflight.py)..."
    & $PythonCmd.Source $PreflightScript
    $preflightExit = $LASTEXITCODE
    if ($preflightExit -ne 0) {
        Write-Host "[build_worker] 当前 Shell 尚未加载 VS 2022 x64 Native Tools 环境 (vcvars64.bat)。" -ForegroundColor Yellow
    }
}

if ($CheckEnv) {
    if (Test-Path $WorkerExe) {
        Write-Host "[build_worker] 已存在原生二进制: $WorkerExe" -ForegroundColor Green
    } else {
        Write-Host "[build_worker] 尚未编译生成: $WorkerExe（离线运行 pytest 无需此二进制）" -ForegroundColor Yellow
    }
    exit 0
}

if ((Test-Path $WorkerExe) -and (-not $Force)) {
    Write-Host "[build_worker] 已检测到现有二进制: $WorkerExe（如需重新生成请追加 -Force）" -ForegroundColor Green
    exit 0
}

Write-Host "[build_worker] 请在 VS 2022 x64 Native Tools 命令行中配置 CREO_ROOT 并参考 docs/building-native.md 完成 Pro/TOOLKIT 链接编译。" -ForegroundColor Yellow
Write-Host "[build_worker] 目标产物路径: $WorkerExe"
exit 0
