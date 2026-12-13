@echo off
rem ===========================================================================
rem  HPM6750 main-control firmware - build entry (works from cmd / double-click)
rem
rem  Why this wrapper: Windows PowerShell may refuse to run .ps1 files
rem  ("is not digitally signed"). -ExecutionPolicy Bypass avoids changing the
rem  system policy, and this .cmd also runs from cmd.exe.
rem
rem  Usage:
rem    build.cmd                  incremental build
rem    build.cmd -Rebuild         wipe build/ and reconfigure
rem    build.cmd -Config Release  optimized build
rem ===========================================================================
setlocal
set "PS=powershell"
where pwsh >nul 2>nul && set "PS=pwsh"
%PS% -NoProfile -ExecutionPolicy Bypass -File "%~dp0build.ps1" %*
exit /b %ERRORLEVEL%