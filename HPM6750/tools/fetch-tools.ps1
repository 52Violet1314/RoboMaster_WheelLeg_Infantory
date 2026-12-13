# =============================================================================
# 还原工程内工具链（tools/ 下的大文件不入库，本脚本从本机 SDK 环境拷回来）
#
#   .\tools\fetch-tools.ps1                     默认从 D:\sdk_env 拷
#   .\tools\fetch-tools.ps1 -Source "E:\hpm_sdk_env"
#   .\tools\fetch-tools.ps1 -Force              已存在也覆盖
#
# 需要的来源（先楫官方 HPM SDK 安装器会生成这个布局）：
#   <Source>\toolchains\rv32imac_zicsr_zifencei_multilib_b_ext-win
#   <Source>\tools\cmake  |  ninja  |  python3  |  openocd
#
# 版本要求（本工程实测通过的组合）：
#   GCC 13.2.0 (riscv32-unknown-elf) / CMake 3.24 / Ninja 1.11 / Python 3.9 / OpenOCD 0.12
# =============================================================================
param(
    [string]$Source = "D:\sdk_env",
    [switch]$Force
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$ProjRoot = Split-Path -Parent $Root

if (-not (Test-Path $Source)) {
    throw "找不到来源目录 '$Source'。请用 -Source 指定 HPM SDK 安装目录（含 tools/ 与 toolchains/）。"
}

$jobs = @(
    @{ from = "$Source\toolchains\rv32imac_zicsr_zifencei_multilib_b_ext-win"; to = "$Root\toolchain\rv32imac_zicsr_zifencei_multilib_b_ext-win" },
    @{ from = "$Source\tools\cmake";   to = "$Root\cmake" },
    @{ from = "$Source\tools\ninja";   to = "$Root\ninja" },
    @{ from = "$Source\tools\python3"; to = "$Root\python3" },
    @{ from = "$Source\tools\openocd"; to = "$Root\openocd" }
)

foreach ($j in $jobs) {
    if (-not (Test-Path $j.from)) {
        Write-Host "!! 跳过（来源不存在）: $($j.from)"
        continue
    }
    if ((Test-Path $j.to) -and -not $Force) {
        Write-Host "== 已存在，跳过: $($j.to)   （-Force 可覆盖）"
        continue
    }
    Write-Host "==> 复制 $($j.from)  ->  $($j.to)"
    robocopy $j.from $j.to /E /NFL /NDL /NJH /NJS /R:1 /W:1 | Out-Null
    if ($LASTEXITCODE -ge 8) { throw "robocopy 失败: $($j.from)" }
}

Write-Host ""
Write-Host "==> 校验:"
$gcc = Join-Path $Root "toolchain\rv32imac_zicsr_zifencei_multilib_b_ext-win\bin\riscv32-unknown-elf-gcc.exe"
if (Test-Path $gcc) {
    & $gcc --version | Select-Object -First 1
} else {
    Write-Host "!! 工具链缺失: $gcc"
}
$ocd = Join-Path $Root "openocd\openocd.exe"
if (Test-Path $ocd) { & $ocd --version | Select-Object -First 1 } else { Write-Host "!! OpenOCD 缺失" }

Write-Host ""
Write-Host "==> 完成。现在可以直接运行: $ProjRoot\build.ps1"
