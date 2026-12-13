# =============================================================================
# 调试（OpenOCD GDB Server + 工程内 GDB）
#
#   .\tools\debug.ps1                起 GDB Server，等 CLion / VSCode 连
#   .\tools\debug.ps1 -Gdb           起 GDB Server 并直接开一个 GDB 命令行
#   .\tools\debug.ps1 -Port 3333     指定端口（默认 3333）
#   .\tools\debug.ps1 -ProbeCfg jlink
#
# IDE 连接参数：
#   gdb server : 127.0.0.1:3333
#   gdb        : <工程>\tools\toolchain\rv32imac_...-win\bin\riscv32-unknown-elf-gdb.exe
#   elf        : <工程>\build\output\rm_hpm6750_mainctrl.elf
# =============================================================================
param(
    [switch]$Gdb,
    [int]$Port = 3333,
    [ValidateSet("cmsis_dap", "jlink", "ft2232", "ft232")]
    [string]$ProbeCfg = "cmsis_dap"
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
Set-Location $Root

$OpenOCD    = Join-Path $Root "tools\openocd\openocd.exe"
$OcdCfg     = Join-Path $Root "tools\openocd\wildfire_hpm6750.cfg"
$SdkScripts = Join-Path $Root "hpm_sdk_localized_for_hpm6750\boards\openocd"
$GdbExe     = Join-Path $Root "tools\toolchain\rv32imac_zicsr_zifencei_multilib_b_ext-win\bin\riscv32-unknown-elf-gdb.exe"
$Elf        = Join-Path $Root "build\output\rm_hpm6750_mainctrl.elf"

$TmpDir = Join-Path $Root "build\tmp"
if (-not (Test-Path $TmpDir)) { New-Item -ItemType Directory -Force -Path $TmpDir | Out-Null }
$env:TMP = $TmpDir
$env:TEMP = $TmpDir

$Cfg = Join-Path $TmpDir "debug_active.cfg"
$cfgText = Get-Content $OcdCfg -Raw
$cfgText = $cfgText -replace 'probes/cmsis_dap\.cfg', "probes/$ProbeCfg.cfg"
Set-Content -Path $Cfg -Value $cfgText -Encoding UTF8

if (-not (Test-Path $Elf)) {
    Write-Host "==> 还没有固件，先编译一次"
    & (Join-Path $Root "build.ps1")
}

Write-Host "==> OpenOCD GDB Server: 127.0.0.1:$Port  (探针 $ProbeCfg)"
Write-Host "==> IDE 里填 gdb server 即可；Ctrl+C 结束"
if ($Gdb) {
    $ocdArgs = @(
        "-s", $SdkScripts, "-s", (Join-Path $Root "tools\openocd"),
        "-f", $Cfg,
        "-c", "gdb_port $Port",
        "-c", "gdb_flash_program enable",
        "-c", "gdb_breakpoint_override hard"
    )
    Start-Process -FilePath $OpenOCD -ArgumentList $ocdArgs -WorkingDirectory $Root | Out-Null
    Start-Sleep -Seconds 2
    & $GdbExe -q -ex "target extended-remote 127.0.0.1:$Port" -ex "monitor reset halt" `
        -ex "load" -ex "monitor reset halt" -ex "thbreak main" -ex "continue" $Elf
} else {
    & $OpenOCD -s $SdkScripts -s (Join-Path $Root "tools\openocd") -f $Cfg `
        -c "gdb_port $Port" -c "gdb_flash_program enable" -c "gdb_breakpoint_override hard"
}
