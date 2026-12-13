@echo off
rem ===========================================================================
rem  Flash / erase / probe (HPM6750 + on-board DAP, bundled OpenOCD)
rem
rem    flash.cmd                  build + flash
rem    flash.cmd -NoBuild         flash existing elf
rem    flash.cmd -Probe           connect check only
rem    flash.cmd -Erase           full chip erase
rem    flash.cmd -ProbeCfg jlink  use J-Link probe
rem ===========================================================================
setlocal
set "PS=powershell"
where pwsh >nul 2>nul && set "PS=pwsh"
%PS% -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\flash.ps1" %*
exit /b %ERRORLEVEL%