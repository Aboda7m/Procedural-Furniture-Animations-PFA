@echo off
rem Procedural Furniture Animations: downloads the pinned CommonLibSSE-NG (first run only) and builds the release DLL.
rem Needs Windows 10 1803 or newer, xmake 3.0.1 or newer, and Visual Studio 2022 or its Build Tools with C++ (see docs\building.md).
rem   build.bat               build, then wait for a key
rem   build.bat --no-pause    for scripts
setlocal EnableExtensions DisableDelayedExpansion
cd /d "%~dp0" || exit /b 1

rem Later revisions of CommonLibSSE-NG are GPL-3.0; this one is MIT. Do not change it without checking its licence.
set "COMMIT=539d4ce50969e8d23f4d507a7bc3dd955a4de93f"
set "URL=https://github.com/alandtse/CommonLibVR/archive/%COMMIT%.zip"
set "LIB=lib\commonlibsse-ng"
set "TMPDIR_=lib\.download"
set "HAVE="

where xmake >nul 2>nul || (echo xmake was not found on PATH. Get it from https://xmake.io & goto :failed)

if exist "%LIB%\.commit" set /p HAVE=<"%LIB%\.commit"
if /i "%HAVE%"=="%COMMIT%" goto :build
if exist "%LIB%\" (
    echo %LIB% is there, but not at the pinned revision, or its download was cut off.
    echo Delete that folder and run build.bat again.
    goto :failed
)

echo Downloading CommonLibSSE-NG %COMMIT%
if exist "%TMPDIR_%\" rmdir /s /q "%TMPDIR_%"
mkdir "%TMPDIR_%" || goto :failed
rem Windows' own curl and tar: a tar from Git or MSYS cannot read zip files
"%SystemRoot%\System32\curl.exe" -fL --retry 3 -o "%TMPDIR_%\commonlib.zip" "%URL%" || goto :failed
"%SystemRoot%\System32\tar.exe" -xf "%TMPDIR_%\commonlib.zip" -C "%TMPDIR_%" || goto :failed
set "TOP="
for /d %%D in (%TMPDIR_%\*-%COMMIT%) do set "TOP=%%D"
if not defined TOP (echo The archive does not hold the pinned revision. & goto :failed)
findstr /b /c:"MIT License" "%TOP%\LICENSE" >nul || (echo The library's licence is not MIT. & goto :failed)

mkdir "%LIB%" || goto :failed
for %%F in (include src xmake.lua xmake-rules.lua LICENSE README.md) do (
    move "%TOP%\%%F" "%LIB%\" >nul || goto :failed
)
>"%LIB%\.commit" echo %COMMIT%
rmdir /s /q "%TMPDIR_%"

:build
rem Never install into a mod manager or the game from here: the result goes to dist\ProceduralFurnitureAnimations.
set "XSE_TES5_MODS_PATH="
set "XSE_TES5_GAME_PATH="
rem "-P ." is required: without it xmake builds the outermost xmake.lua above this folder, if there is one.
xmake f -P . -y -p windows -a x64 -m release --skyrim_se=y --skyrim_ae=y --skyrim_vr=n || goto :failed
xmake build -P . -y ProceduralFurnitureAnimations || goto :failed
if not exist "build\windows\x64\release\ProceduralFurnitureAnimations.dll" goto :failed

echo.
echo DLL: build\windows\x64\release\ProceduralFurnitureAnimations.dll
echo Ready for a mod manager: dist\ProceduralFurnitureAnimations
if /i not "%~1"=="--no-pause" pause
exit /b 0

:failed
echo.
echo Stopped. The lines above say why.
if /i not "%~1"=="--no-pause" pause
exit /b 1
