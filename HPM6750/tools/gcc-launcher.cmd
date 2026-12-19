@echo off
rem ===========================================================================
rem  GCC launcher: makes every compile write its temp files inside the project.
rem
rem  Why: on some Windows setups (sandboxed shells, restricted %TEMP%), gcc fails
rem  with "Cannot create temporary file in C:\Users\...\Temp: Permission denied".
rem  CMake invokes this wrapper for every compile (CMAKE_C_COMPILER_LAUNCHER),
rem  so the build works no matter how it is started (ninja / IDE / cmake --build).
rem
rem  %* is the original compiler command line (compiler path + all arguments).
rem ===========================================================================
setlocal
set "HPM_TMP=%~dp0..\build\tmp"
if not exist "%HPM_TMP%" mkdir "%HPM_TMP%" >nul 2>nul
set "TMP=%HPM_TMP%"
set "TEMP=%HPM_TMP%"
set "TMPDIR=%HPM_TMP%"
%*
exit /b %ERRORLEVEL%