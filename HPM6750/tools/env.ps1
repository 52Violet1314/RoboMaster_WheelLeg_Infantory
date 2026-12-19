# =============================================================================
# 在“当前 PowerShell 窗口”里注入工程本地化的环境变量（dot-source 使用）
#
#   . .\tools\env.ps1          <- 注意前面有一个点
#
# 之后就可以直接敲 cmake / ninja / riscv32-unknown-elf-gcc / openocd，
# 不需要 D:\sdk_env，也不会污染系统环境变量。
# =============================================================================
$env:HPM_PROJECT_ROOT = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)

$tc = Join-Path $env:HPM_PROJECT_ROOT "tools\toolchain\rv32imac_zicsr_zifencei_multilib_b_ext-win"
$env:GNURISCV_TOOLCHAIN_PATH = $tc
$env:HPM_SDK_BASE = Join-Path $env:HPM_PROJECT_ROOT "hpm_sdk_localized_for_hpm6750"
$env:PATH = @(
    (Join-Path $tc "bin"),
    (Join-Path $env:HPM_PROJECT_ROOT "tools\ninja"),
    (Join-Path $env:HPM_PROJECT_ROOT "tools\python3"),
    (Join-Path $env:HPM_PROJECT_ROOT "tools\cmake\bin"),
    (Join-Path $env:HPM_PROJECT_ROOT "tools\openocd"),
    $env:PATH
) -join ";"

Write-Host "==> GNURISCV_TOOLCHAIN_PATH = $env:GNURISCV_TOOLCHAIN_PATH"
Write-Host "==> HPM_SDK_BASE            = $env:HPM_SDK_BASE"
Write-Host "==> cmake  : $((Get-Command cmake -ErrorAction SilentlyContinue).Source)"
Write-Host "==> ninja  : $((Get-Command ninja -ErrorAction SilentlyContinue).Source)"
Write-Host "==> gcc    : $((Get-Command riscv32-unknown-elf-gcc -ErrorAction SilentlyContinue).Source)"
Write-Host "==> openocd: $((Get-Command openocd -ErrorAction SilentlyContinue).Source)"
