<#
.SYNOPSIS
    一键检查环境并编译 native/ 源码为 build\creo_worker.exe（MSVC + PTC Creo Pro/TOOLKIT）。
.DESCRIPTION
    调用同目录 tools\build_worker.py：
    - 自动读取 CREO_ROOT / config.json 与 VS 2022 vcvars64.bat；
    - 运行 SDK 常量生成（generate_constants.py / gen_feat_types.py）与编译器预检；
    - 并行编译全部翻译单元（自动发现 v2_*.cpp）并输出 build\creo_worker.exe；
    - 离线执行 creo_worker.exe build-info 核验源码 SHA256 指纹。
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
$VenvPython = Join-Path $RepoRoot ".venv\Scripts\python.exe"
$PythonExe = if (Test-Path $VenvPython) { $VenvPython } else { (Get-Command python -ErrorAction Stop).Source }
$BuilderPy = Join-Path $PSScriptRoot "build_worker.py"

$cliArgs = @($BuilderPy)
if ($CheckEnv) { $cliArgs += "--check-env" }
if ($Force) { $cliArgs += "--force" }
if ($CreoRoot) { $cliArgs += @("--creo-root", $CreoRoot) }

& $PythonExe @cliArgs
$exitCode = $LASTEXITCODE

if ($ShowLog) {
    $BuildLog = Join-Path $RepoRoot "build\build.log"
    if (Test-Path $BuildLog) {
        Get-Content $BuildLog -Tail 120
    }
}

exit $exitCode
