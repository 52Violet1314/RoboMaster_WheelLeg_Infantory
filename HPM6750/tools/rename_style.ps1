# =============================================================================
# app/ 层命名规范化 v2（对标 RoboMaster_InfantoryV2.1.4 团队风格）
#
#   app_control_step_1ms -> App_Control_Step_1ms      函数
#   app_state_t          -> App_State_t               类型（保留结尾小写 _t）
#   g_app / s_motors     -> g_App / s_Motors          全局/静态
#   roll_rad             -> Roll_rad                  结构成员
#   leg_err_l / dt       -> Leg_Err_L / Dt            局部变量
#
# v2 相比 v1 的修复：
#   1. 只替换“代码段”，字符串/字符字面量原样保留
#      （v1 把 "%d" 改成 "%D"、把 "leg" 命令名改成 "Leg"，属于功能性破坏）
#   2. 大小写比较一律用 -cne / -cmatch（PowerShell 默认不区分大小写，
#      只改大小写的对比会恒为 False，v1 就是被这个坑住的）
#
# 用法：
#   .\tools\rename_style.ps1 -DryRun
#   .\tools\rename_style.ps1
# =============================================================================
param([switch]$DryRun, [string]$MapJson = "")

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$AppDir = Join-Path $Root "app"

$KeepPatterns = @(
    '^bsp_', '^board_', '^can_', '^uart_', '^ioc_', '^hpm_', '^sdk_', '^intc_',
    '^mchtmr_', '^gpio_', '^dmamux_', '^usb_', '^spi_', '^i2c_', '^enet_',
    '^vTask', '^xTask', '^xQueue', '^xSemaphore', '^xEventGroup', '^xPort', '^xTimer',
    '^uxTask', '^pvPort', '^vApplication', '^port', '^config', '^task', '^pd',
    '^main$', '^printf$', '^vprintf$', '^snprintf$', '^vsnprintf$', '^memcpy$', '^memset$',
    '^memcmp$', '^strcmp$', '^strncmp$', '^strlen$', '^strcpy$', '^strtoul$', '^atoi$',
    '^atof$', '^fabsf$', '^sinf$', '^cosf$', '^atan2f$', '^sqrtf$', '^isnan$', '^isfinite$',
    '^va_start$', '^va_end$', '^va_list$', '^va_arg$',
    '^uint8_t$', '^uint16_t$', '^uint32_t$', '^uint64_t$', '^int8_t$', '^int16_t$',
    '^int32_t$', '^int64_t$', '^size_t$', '^bool$', '^float$', '^double$', '^char$',
    '^int$', '^void$', '^long$', '^short$', '^unsigned$', '^signed$', '^const$',
    '^static$', '^volatile$', '^struct$', '^union$', '^enum$', '^typedef$', '^extern$',
    '^return$', '^if$', '^else$', '^for$', '^while$', '^do$', '^switch$', '^case$',
    '^default$', '^break$', '^continue$', '^goto$', '^sizeof$', '^offsetof$',
    '^true$', '^false$', '^NULL$', '^BSP_', '^APP_', '^BOARD_', '^HPM_', '^IRQ', '^CAN_'
)

function Test-Keep([string]$N) {
    foreach ($pat in $KeepPatterns) { if ($N -cmatch $pat) { return $true } }
    return $false
}

function New-StyleName([string]$N) {
    $suffix = ''
    if ($N -cmatch '_t$') { $suffix = '_t'; $N = $N.Substring(0, $N.Length - 2) }
    $prefix = ''
    $rest = $N
    if ($N -cmatch '^([gsp])_') { $prefix = $Matches[1] + '_'; $rest = $N.Substring(2) }
    $parts = $rest -split '_'
    $out = foreach ($part in $parts) {
        if ($part -eq '') { '' }
        elseif ($part -match '^\d') { $part }
        elseif ($part -cmatch '^[a-z]') { $part.Substring(0,1).ToUpper() + $part.Substring(1) }
        else { $part }
    }
    return $prefix + ($out -join '_') + $suffix
}

# ---------------------------------------------------------------------------
# 收集候选标识符
# ---------------------------------------------------------------------------
$files = Get-ChildItem -Recurse $AppDir -Include *.c, *.h -File
$candidates = [System.Collections.Generic.HashSet[string]]::new()

foreach ($f in $files) {
    $text = Get-Content $f.FullName -Raw

    foreach ($m in [regex]::Matches($text, '\}\s*([a-z][A-Za-z0-9_]*_t)\s*;')) { [void]$candidates.Add($m.Groups[1].Value) }
    foreach ($m in [regex]::Matches($text, 'typedef\s+[A-Za-z_][\w\s\*]*\s+([a-z][A-Za-z0-9_]*_t)\s*;')) { [void]$candidates.Add($m.Groups[1].Value) }
    foreach ($m in [regex]::Matches($text, '(?m)^[ \t]*(?:static[ \t]+|inline[ \t]+|extern[ \t]+)*[A-Za-z_][A-Za-z0-9_ \t\*]*?[ \t\*]([a-z][A-Za-z0-9_]*)[ \t]*\([^;{]*\)[ \t]*;')) { [void]$candidates.Add($m.Groups[1].Value) }
    foreach ($m in [regex]::Matches($text, '(?m)^[ \t]*(?:static[ \t]+|inline[ \t]+|extern[ \t]+)*[A-Za-z_][A-Za-z0-9_ \t\*]*?[ \t\*]([a-z][A-Za-z0-9_]*)[ \t]*\([^;]*$')) { [void]$candidates.Add($m.Groups[1].Value) }
    foreach ($m in [regex]::Matches($text, '(?m)^[ \t]*(?:BSP_NONCACHE[ \t]+)?(?:static[ \t]+)?(?:volatile[ \t]+)?[A-Za-z_][A-Za-z0-9_]*[ \t\*]+([gs]_[a-z][A-Za-z0-9_]*)[ \t]*(?:\[|=|;)')) { [void]$candidates.Add($m.Groups[1].Value) }

    $lines = $text -split "`n"
    $depth = 0; $inStruct = $false
    foreach ($line in $lines) {
        if ($line -cmatch 'typedef\s+struct') { $inStruct = $true; $depth = 0; continue }
        if (-not $inStruct) { continue }
        $depth += ([regex]::Matches($line, '\{')).Count - ([regex]::Matches($line, '\}')).Count
        if ($depth -le 0 -and $line -cmatch '\}') { $inStruct = $false; continue }
        if ($line -match '^\s*(?:const\s+|volatile\s+)*(?:[A-Za-z_]\w*\s+|\w+\s*\*)[ \t\*]*([a-z][A-Za-z0-9_]*)\s*(?:\[[^\]]*\])?\s*;') { [void]$candidates.Add($Matches[1]) }
    }

    foreach ($m in [regex]::Matches($text, '(?m)^[ \t]*(?:const[ \t]+)?(?:volatile[ \t]+)?(?:struct[ \t]+[A-Za-z_]\w*[ \t]+)?(?:[A-Za-z_]\w*_t|[A-Za-z_]\w*)[ \t\*]+([a-z][A-Za-z0-9_]*)[ \t]*(?:=|;|\[|,)')) { [void]$candidates.Add($m.Groups[1].Value) }
    foreach ($m in [regex]::Matches($text, '(?m)for[ \t]*\([ \t]*(?:[A-Za-z_]\w*)[ \t]+([a-z][A-Za-z0-9_]*)[ \t]*=')) { [void]$candidates.Add($m.Groups[1].Value) }
}

$map = @{}
foreach ($name in $candidates) {
    if (Test-Keep $name) { continue }
    $new = New-StyleName $name
    if ($new -cne $name) { $map[$name] = $new }
}

Write-Host ("候选 {0} 个，改名 {1} 个" -f $candidates.Count, $map.Count)
if ($MapJson -ne "") { $map | ConvertTo-Json | Set-Content $MapJson -Encoding UTF8; Write-Host "map -> $MapJson"; exit 0 }
if ($DryRun) {
    $map.GetEnumerator() | Sort-Object Name | ForEach-Object { "  {0,-38} -> {1}" -f $_.Key, $_.Value }
    exit 0
}

# ---------------------------------------------------------------------------
# 替换（只动代码段，字符串/字符字面量原样保留）
# ---------------------------------------------------------------------------
$ordered = $map.GetEnumerator() | Sort-Object { $_.Key.Length } -Descending
$literals = [regex]'"(?:\\.|[^"\\])*"|''(?:\\.|[^''\\])*'''
$backup = Join-Path $Root ".rename_backup"
if (-not (Test-Path $backup)) { New-Item -ItemType Directory -Path $backup | Out-Null }

function Convert-CodeSeg([string]$seg) {
    foreach ($kv in $ordered) {
        $seg = [regex]::Replace($seg, ('(?<![A-Za-z0-9_])' + [regex]::Escape($kv.Key) + '(?![A-Za-z0-9_])'), $kv.Value)
    }
    return $seg
}

$changed = 0
foreach ($f in $files) {
    $orig = Get-Content $f.FullName -Raw
    $sb = New-Object System.Text.StringBuilder
    $pos = 0
    foreach ($m in $literals.Matches($orig)) {
        [void]$sb.Append((Convert-CodeSeg $orig.Substring($pos, $m.Index - $pos)))
        [void]$sb.Append($m.Value)
        $pos = $m.Index + $m.Length
    }
    [void]$sb.Append((Convert-CodeSeg $orig.Substring($pos)))
    $text = $sb.ToString()

    if ($text -cne $orig) {
        $rel = $f.FullName.Substring($Root.Length + 1)
        Copy-Item $f.FullName (Join-Path $backup ($rel.Replace('\','_'))) -Force
        Set-Content -Path $f.FullName -Value $text -NoNewline -Encoding UTF8
        $changed++
    }
}
Write-Host "已改 $changed 个文件"
