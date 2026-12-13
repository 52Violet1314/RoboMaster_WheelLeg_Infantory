# =============================================================================
# bsp/ 驱动层命名规范化（与 app/ 同风格）
#
#   只改 “bsp_ 前缀的对外 API + 驱动层内部静态变量”，规则：
#     bsp_can_attach      -> Bsp_Can_Attach
#     bsp_can_t           -> Bsp_Can_t
#     bsp_ringbuf_write   -> Bsp_Ringbuf_Write
#     s_uart_obj          -> s_Uart_Obj
#
# 不改的部分（有意为之，写进 docs/03 §5）：
#   - 驱动配置结构体成员（base/baudrate/parity/...）：它们是对齐 HPM SDK 的
#     can_config_t / uart_config_t 字段名，改了会两头打架；
#   - 宏（BSP_OK / BSP_CAN_F_FD ...）本来就是全大写；
#   - 函数体内的局部变量：避免与结构体成员同名（如 base）时误伤 `cfg->base`。
#
# 会把 app/ 里对 bsp API 的调用一起改名（同一张表，两个目录一起替换）。
# 用法： .\tools\rename_bsp.ps1 [-DryRun]
# =============================================================================
param([switch]$DryRun)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$Dirs = @((Join-Path $Root "bsp"), (Join-Path $Root "app"))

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
# 收集：bsp/ 里出现的 bsp_* / s_* 标识符
# ---------------------------------------------------------------------------
$map = @{}
$bspFiles = Get-ChildItem -Recurse (Join-Path $Root "bsp") -Include *.c,*.h -File
foreach ($f in $bspFiles) {
    $text = Get-Content $f.FullName -Raw
    foreach ($m in [regex]::Matches($text, '\b(bsp_[a-z0-9_]+)\b')) {
        $id = $m.Groups[1].Value
        if ($map.ContainsKey($id)) { continue }
        $new = New-StyleName $id
        if ($new -cne $id) { $map[$id] = $new }
    }
    foreach ($m in [regex]::Matches($text, '\b(s_[a-z][a-z0-9_]*)\b')) {
        $id = $m.Groups[1].Value
        if ($map.ContainsKey($id)) { continue }
        $new = New-StyleName $id
        if ($new -cne $id) { $map[$id] = $new }
    }
}
Write-Host ("bsp 标识符改名 {0} 个" -f $map.Count)
if ($DryRun) { $map.GetEnumerator() | Sort-Object Name | ForEach-Object { "  {0,-34} -> {1}" -f $_.Key, $_.Value }; exit 0 }

# ---------------------------------------------------------------------------
# 替换（代码段；字符串/字符字面量原样保留）
# ---------------------------------------------------------------------------
$ordered = $map.GetEnumerator() | Sort-Object { $_.Key.Length } -Descending
$literals = [regex]'"(?:\\.|[^"\\])*"|''(?:\\.|[^''\\])*'''
function Convert-CodeSeg([string]$seg) {
    foreach ($kv in $ordered) {
        $seg = [regex]::Replace($seg, ('(?<![A-Za-z0-9_])' + [regex]::Escape($kv.Key) + '(?![A-Za-z0-9_])'), $kv.Value)
    }
    return $seg
}

$backup = Join-Path $Root ".rename_backup"
if (-not (Test-Path $backup)) { New-Item -ItemType Directory -Path $backup | Out-Null }

$changed = 0
foreach ($dir in $Dirs) {
    $files = Get-ChildItem -Recurse $dir -Include *.c,*.h -File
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
            Set-Content $f.FullName -Value $text -NoNewline -Encoding UTF8
            $changed++
        }
    }
}
Write-Host "已改 $changed 个文件"
