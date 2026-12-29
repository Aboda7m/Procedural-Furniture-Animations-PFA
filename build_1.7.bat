@echo off
rem Procedural Furniture Animations: builds the DLL for Skyrim 1.7.99 / 1.7.104 (build_1.7.ps1). For 1.6.1170: build.bat.
rem Needs the same as build.bat (docs\building.md). Does not need build.bat to have run, and changes nothing of its output.
rem   build_1.7.bat              build, then wait for a key
rem   build_1.7.bat --no-pause   for scripts
setlocal
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0build_1.7.ps1"
set "RESULT=%ERRORLEVEL%"
if /i not "%~1"=="--no-pause" pause
exit /b %RESULT%
