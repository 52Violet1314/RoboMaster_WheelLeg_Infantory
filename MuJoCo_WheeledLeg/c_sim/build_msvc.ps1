param([string]$MujocoRoot)
$ErrorActionPreference = 'Stop'
if (!$MujocoRoot) {
    $MujocoRoot = Get-Item "$env:LOCALAPPDATA/Packages/Python*/LocalCache/local-packages/Python*/site-packages/mujoco/mujoco.dll" |
        Select-Object -First 1 -ExpandProperty DirectoryName
}
$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vs = & $vswhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
$vc = Join-Path $vs 'VC\Auxiliary\Build\vcvars64.bat'
function Invoke-VcBuild($line) {
    cmd.exe /d /c "call `"$vc`" >nul && $line"
    if ($LASTEXITCODE) { throw "Build failed: $line" }
}
$out = New-Item -Force -ItemType Directory "$PSScriptRoot/build_msvc"
$MujocoRoot = (Resolve-Path $MujocoRoot).Path
Push-Location $out.FullName
try {
    Copy-Item "$MujocoRoot/mujoco.dll" .
    # Python wheels ship the DLL without an MSVC import library.
    "LIBRARY mujoco.dll","EXPORTS" | Set-Content mujoco.def -Encoding ascii
    Invoke-VcBuild "dumpbin /exports mujoco.dll" | ForEach-Object {
        if ($_ -match '^\s+\d+\s+\w+\s+\w+\s+(\w+)') { $Matches[1] }
    } | Add-Content mujoco.def -Encoding ascii
    Invoke-VcBuild "lib /def:mujoco.def /machine:x64 /out:mujoco.lib"
    Invoke-VcBuild ('cl /nologo /O2 /std:c11 /I"REPLACE_ROOT\include" /I..\..\embedded_mpc ..\wheelleg_sim.c ..\ground_detection.c ..\..\embedded_mpc\explicit_mpc.c mujoco.lib opengl32.lib gdi32.lib user32.lib /Fe:wheelleg_c_sim.exe'.Replace('REPLACE_ROOT',$MujocoRoot))
} finally { Pop-Location }
