# =============================================================================
# RoboMaster 轮腿步兵 · HPM6750 主控固件 —— 一键编译
#
# 全部依赖都在工程内，不需要 D:\sdk_env，也不需要设置任何环境变量：
#   .\build.ps1                     增量编译（flash_xip + Debug）
#   .\build.ps1 -Rebuild            删掉 build/ 重新配置
#   .\build.ps1 -Config Release     优化版
#   .\build.ps1 -BuildType ram      链接到片内 RAM（调试器里跑，掉电丢）
#   .\build.ps1 -Jobs 8             并行度（默认给 CPU 核数）
#   .\build.ps1 -Verbose            输出完整编译命令
# =============================================================================
param(
    [switch]$Rebuild,
    [ValidateSet("Debug", "Release")]
    [string]$Config = "Debug",
    [ValidateSet("flash_xip", "ram")]
    [string]$BuildType = "flash_xip",
    [switch]$Hil,
    [switch]$Fpu,
    [int]$Jobs = 0,
    [switch]$Verbose
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $Root

# ---------------------------------------------------------------------------
# 1. 工具链 / cmake / ninja / python 全部用工程内副本
# ---------------------------------------------------------------------------
$Toolchain = Join-Path $Root "tools\toolchain\rv32imac_zicsr_zifencei_multilib_b_ext-win"
$CMake     = Join-Path $Root "tools\cmake\bin\cmake.exe"
$NinjaDir  = Join-Path $Root "tools\ninja"
$PythonDir = Join-Path $Root "tools\python3"

foreach ($p in @($Toolchain, $CMake, $NinjaDir, $PythonDir)) {
    if (-not (Test-Path $p)) {
        throw "工程内缺少依赖: $p （请确认 tools/ 目录完整）"
    }
}

$env:GNURISCV_TOOLCHAIN_PATH = $Toolchain
$env:PATH = "$Toolchain\bin;$NinjaDir;$PythonDir;$(Split-Path $CMake -Parent);$env:PATH"

# 编译器/链接器中间文件也放进 build/，避免受系统 %TEMP% 权限影响
if ($Hil) {
    $Fpu = $true
    $BuildDir = Join-Path $Root "build_hil_$BuildType"
} elseif ($Fpu) { $BuildDir = Join-Path $Root "build_fpu" } else { $BuildDir = Join-Path $Root "build" }
$TmpDir   = Join-Path $BuildDir "tmp"
if (-not (Test-Path $TmpDir)) { New-Item -ItemType Directory -Force -Path $TmpDir | Out-Null }
$env:TMP  = $TmpDir
$env:TEMP = $TmpDir

# ---------------------------------------------------------------------------
# 2. 配置
# ---------------------------------------------------------------------------
Write-Host "==> cmake     : $CMake"
Write-Host "==> toolchain : $Toolchain"
Write-Host "==> build     : $BuildType / $Config -> $BuildDir"

if ($Rebuild -and (Test-Path $BuildDir)) {
    Write-Host "==> 清理 build/"
    Remove-Item $BuildDir -Recurse -Force
    New-Item -ItemType Directory -Force -Path $TmpDir | Out-Null
}

$fpuArg = if ($Fpu) { "-DHPM_FPU=ON" } else { "-DHPM_FPU=OFF" }
& $CMake -S $Root -B $BuildDir -G Ninja `
    "-DHPM_BUILD_TYPE=$BuildType" `
    "-DCMAKE_BUILD_TYPE=$Config" `
    "-DMPC_HIL=$($Hil.IsPresent)" $fpuArg
if ($LASTEXITCODE -ne 0) { throw "cmake 配置失败" }

# ---------------------------------------------------------------------------
# 3. 编译
# ---------------------------------------------------------------------------
$buildArgs = @("--build", $BuildDir)
if ($Jobs -gt 0) { $buildArgs += @("-j", "$Jobs") }
if ($Verbose)    { $buildArgs += "-v" }

& $CMake @buildArgs
if ($LASTEXITCODE -ne 0) { throw "编译失败" }

# ---------------------------------------------------------------------------
# 4. 结果
# ---------------------------------------------------------------------------
$outDir = Join-Path $BuildDir "output"
Write-Host ""
Write-Host "==> 产物:"
Get-ChildItem $outDir -File -ErrorAction SilentlyContinue |
    Sort-Object Name |
    ForEach-Object { Write-Host ("    {0,-46} {1,12:N0} bytes" -f $_.Name, $_.Length) }

Write-Host ""
if ($Hil) { return }
Write-Host "==> 烧写: .\tools\flash.ps1            (OpenOCD + 板载 DAP)"
Write-Host "==> 调试: .\tools\debug.ps1            (起 GDB Server，供 CLion/VSCode 连)"
