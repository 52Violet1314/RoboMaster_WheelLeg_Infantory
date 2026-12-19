# =============================================================================
# 烧录 / 擦除 / 连接自检  —— 野火 HPM6750 开发板（板载 DAP + 工程内 OpenOCD）
#
#   .\tools\flash.ps1                 烧写 build\output\rm_hpm6750_mainctrl.elf
#   .\tools\flash.ps1 -Probe          只连一下，打印芯片 ID（不动 flash）
#   .\tools\flash.ps1 -Erase          整片擦除
#   .\tools\flash.ps1 -Elf xxx.elf    烧指定文件
#   .\tools\flash.ps1 -ProbeCfg jlink 换 J-Link 探针
#   .\tools\flash.ps1 -NoBuild        跳过编译（直接烧已有产物）
# =============================================================================
param(
    [string]$Elf = "",
    [switch]$Probe,
    [switch]$Erase,
    [switch]$NoBuild,
    [ValidateSet("cmsis_dap", "jlink", "ft2232", "ft232")]
    [string]$ProbeCfg = "cmsis_dap"
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
Set-Location $Root

$OpenOCD  = Join-Path $Root "tools\openocd\openocd.exe"
$OcdCfg   = Join-Path $Root "tools\openocd\wildfire_hpm6750.cfg"
$SdkScripts = Join-Path $Root "hpm_sdk_localized_for_hpm6750\boards\openocd"
$BuildDir = Join-Path $Root "build"
$TmpDir   = Join-Path $BuildDir "tmp"

foreach ($p in @($OpenOCD, $OcdCfg, $SdkScripts)) {
    if (-not (Test-Path $p)) { throw "缺少烧录依赖: $p" }
}
if (-not (Test-Path $TmpDir)) { New-Item -ItemType Directory -Force -Path $TmpDir | Out-Null }
$env:TMP = $TmpDir
$env:TEMP = $TmpDir

if ([string]::IsNullOrWhiteSpace($Elf)) {
    $Elf = Join-Path $BuildDir "output\rm_hpm6750_mainctrl.elf"
}

# 探针选择：替换 cfg 里的那一行
$Cfg = Join-Path $TmpDir "flash_active.cfg"
$cfgText = Get-Content $OcdCfg -Raw
$cfgText = $cfgText -replace 'probes/cmsis_dap\.cfg', "probes/$ProbeCfg.cfg"
Set-Content -Path $Cfg -Value $cfgText -Encoding UTF8

if ($Probe) {
    Write-Host "==> 连接自检（$ProbeCfg）"
    & $OpenOCD -s $SdkScripts -s (Join-Path $Root "tools\openocd") -f $Cfg `
        -c "init" -c "halt" -c "reg pc" -c "shutdown"
    $rc = $LASTEXITCODE
    if ($rc -eq 0) {
        Write-Host "==> 连接成功：JTAG tap 0x1000563d (HPM6750) 已识别"
    } else {
        Write-Host "==> 连接失败（$rc）：检查 USB 是否插 DAP 口 / 板子是否上电 / 探针型号是否匹配"
    }
    exit $rc
}

if (-not $NoBuild) {
    Write-Host "==> 先编译"
    & (Join-Path $Root "build.ps1")
    if ($LASTEXITCODE -ne 0) { throw "编译失败，已中止烧录" }
}

if (-not (Test-Path $Elf)) { throw "找不到固件: $Elf" }

$sizeKB = [math]::Round((Get-Item $Elf).Length / 1KB, 1)
Write-Host "==> 目标芯片 : HPM6750 (dual RISC-V, 816MHz)"
Write-Host "==> 固件     : $Elf ($sizeKB KB)"
Write-Host "==> 探针     : $ProbeCfg"
Write-Host ""

# 两个坑（都踩过）：
#  1) -c 后面的内容是 TCL，Windows 路径的 \U \D \r 会被当转义吃掉，必须用正斜杠；
#  2) program/erase 之前要先 init + halt，否则 XPI 时钟未开、flash probe 会超时。
$elfTcl = $Elf -replace '\\', '/'
$ocdArgs = @("-s", $SdkScripts, "-s", (Join-Path $Root "tools\openocd"), "-f", $Cfg,
             "-c", "init", "-c", "halt")
if ($Erase) {
    $ocdArgs += @("-c", "flash erase_sector 0 0 last", "-c", "shutdown")
} else {
    $ocdArgs += @("-c", "program {$elfTcl} verify reset exit")
}
& $OpenOCD @ocdArgs
$rc = $LASTEXITCODE

if ($rc -eq 0) {
    Write-Host ""
    Write-Host "==> 烧录完成，板子已复位。串口 (UART0, 115200 8N1) 应看到 banner。"
} else {
    Write-Host ""
    Write-Host "==> 失败（退出码 $rc）。排查顺序："
    Write-Host "    1. USB 线是否插在核心板 DEBUG 口，设备管理器是否出现 DAPLink/CMSIS-DAP"
    Write-Host "    2. 换探针: .\tools\flash.ps1 -ProbeCfg jlink"
    Write-Host "    3. 先 .\tools\flash.ps1 -Probe 看能否连上芯片"
}
exit $rc
