# Procedural Furniture Animations: downloads the pinned CommonLibSSE-GG (first run only), corrects two mistakes in it, and builds
# the DLL for Skyrim 1.7.99 / 1.7.104. Started by build_1.7.bat. Uses build-1.7\build and dist\ProceduralFurnitureAnimations-1.7 only.
$ErrorActionPreference = "Stop"
$root = $PSScriptRoot
$dir  = Join-Path $root "build-1.7"
$dist = Join-Path $root "dist\ProceduralFurnitureAnimations-1.7"
$name = "ProceduralFurnitureAnimations"

function Stop-Build([string]$why) {
    Write-Host ""
    Write-Host "Stopped: $why" -ForegroundColor Red
    exit 1
}
trap { Stop-Build "$_" }

$xmake = Get-Command xmake -ErrorAction SilentlyContinue
if (-not $xmake) { Stop-Build "xmake was not found on PATH. Get it from https://xmake.io" }
$xmake = $xmake.Source

# ---- CommonLibSSE-GG, pinned. This revision is under the MIT license: check the license of another one before you change it.
$commit = "5507da62fef3853b15e6285f9a758b17c58f95b7"
$lib    = Join-Path $root "lib\commonlibsse-gg"
$stamp  = Join-Path $lib ".commit"
$have   = $(if (Test-Path -LiteralPath $stamp) { ([IO.File]::ReadAllText($stamp)).Trim() } else { "" })
if ($have -ne $commit) {
    if (Test-Path -LiteralPath $lib) { Stop-Build "lib\commonlibsse-gg is there, but not at the pinned revision, or its download was cut off. Delete that folder and run build_1.7.bat again." }
    Write-Host "Downloading CommonLibSSE-GG $commit"
    $tmp = Join-Path $root "lib\.download-gg"
    $zip = Join-Path $tmp "commonlib.zip"
    if (Test-Path -LiteralPath $tmp) { Remove-Item -LiteralPath $tmp -Recurse -Force }
    New-Item -ItemType Directory -Force -Path $tmp | Out-Null
    [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
    $ProgressPreference = "SilentlyContinue"
    Invoke-WebRequest -UseBasicParsing "https://github.com/eddoursul/CommonLibSSE-GG/archive/$commit.zip" -OutFile $zip
    Expand-Archive -LiteralPath $zip -DestinationPath $tmp
    $top = Join-Path $tmp "CommonLibSSE-GG-$commit"
    if (-not ([IO.File]::ReadAllText((Join-Path $top "LICENSE"))).Contains("MIT License")) { Stop-Build "The library's license is not MIT." }
    New-Item -ItemType Directory -Force -Path $lib | Out-Null
    foreach ($n in @("include", "src", "res", "xmake.lua", "LICENSE", "README.md")) {
        Move-Item -LiteralPath (Join-Path $top $n) -Destination $lib
    }
    [IO.File]::WriteAllText($stamp, $commit)
    Remove-Item -LiteralPath $tmp -Recurse -Force
}

# ---- first correction: TESObjectREFR declares a Skyrim VR virtual (Unk_8C) in SE / AE builds too, which moves every later
# virtual by one slot (IsDead, IsInCombat, ...). src\compat\Skyrim17.h refuses to compile without it.
$refr = Join-Path $lib "include\RE\T\TESObjectREFR.h"
$text = [IO.File]::ReadAllText($refr)
if (-not $text.Contains("PFA_FIXED_REFR_VTABLE")) {
    $hits = [regex]::Matches($text, "(?m)^[ \t]*SKYRIM_REL_VR_VIRTUAL void[ \t]+Unk_8C\(void\);[^\r\n]*")
    if ($hits.Count -ne 1) { Stop-Build "lib\commonlibsse-gg: Unk_8C not found exactly once in TESObjectREFR.h. Delete lib\commonlibsse-gg and run build_1.7.bat again." }
    $nl  = $(if ($text.Contains("`r`n")) { "`r`n" } else { "`n" })
    $new = "#define PFA_FIXED_REFR_VTABLE 1$nl#if defined(EXCLUSIVE_SKYRIM_VR)  // PFA: not a slot in SE / AE$nl" + $hits[0].Value + "$nl#endif"
    [IO.File]::WriteAllText($refr, $text.Substring(0, $hits[0].Index) + $new + $text.Substring($hits[0].Index + $hits[0].Length))
    Write-Host "lib\commonlibsse-gg: TESObjectREFR vtable corrected"
}

# ---- second correction: hkStringPtr::data() clears the flag bit with a 32-bit mask, which also clears the upper half of the
# pointer. The names of animation clips are read through it.
$hkstr = Join-Path $lib "src\RE\H\hkStringPtr.cpp"
$text  = [IO.File]::ReadAllText($hkstr)
$bad   = "reinterpret_cast<std::uintptr_t>(_data) & ~kManaged)"
$good  = "reinterpret_cast<std::uintptr_t>(_data) & ~static_cast<std::uintptr_t>(kManaged))"
if (-not $text.Contains($good)) {
    if ([regex]::Matches($text, [regex]::Escape($bad)).Count -ne 1) { Stop-Build "lib\commonlibsse-gg: the flag mask was not found exactly once in hkStringPtr.cpp. Delete lib\commonlibsse-gg and run build_1.7.bat again." }
    [IO.File]::WriteAllText($hkstr, $text.Replace($bad, $good))
    Write-Host "lib\commonlibsse-gg: hkStringPtr pointer mask corrected"
}

# ---- the version: xmake writes it into two generated files only when it configures, and does not notice that the main xmake.lua
# has a new one. They are made again when it changed.
$m = [regex]::Match([IO.File]::ReadAllText((Join-Path $root "xmake.lua")), "set_version\('(\d+\.\d+\.\d+)'\)")
if (-not $m.Success) { Stop-Build "no set_version('x.y.z') in xmake.lua" }
$version = $m.Groups[1].Value
$build   = Join-Path $dir "build"
$last    = Join-Path $build ".version"
$gens    = Join-Path $build ".gens\$name"
if ((Test-Path -LiteralPath $gens) -and (-not (Test-Path -LiteralPath $last) -or [IO.File]::ReadAllText($last) -ne $version)) {
    Remove-Item -LiteralPath $gens -Recurse -Force
}

# ---- build. Never into a mod manager or the game from here. An old DLL goes first, so a failed build leaves none behind.
$env:XSE_TES5_MODS_PATH = $null
$env:XSE_TES5_GAME_PATH = $null
$plugins = Join-Path $dist "SKSE\Plugins"
$dll     = Join-Path $plugins "$name.dll"
if (Test-Path -LiteralPath $dll) { Remove-Item -LiteralPath $dll -Force }
Write-Host "Building the Skyrim 1.7 DLL $version (the first build also compiles CommonLibSSE-GG: several minutes)"
$ErrorActionPreference = "Continue"   # a program that writes to stderr has not failed; its exit code says that
Push-Location $dir
& $xmake f -P $dir -o $build -y -p windows -a x64 -m release --skyrim_se=n --skyrim_ae=y --skyrim_vr=n
$code = $LASTEXITCODE
if ($code -eq 0) {
    & $xmake build -P $dir -y $name
    $code = $LASTEXITCODE
}
Pop-Location
$built = Join-Path $build "windows\x64\release\$name.dll"
if ($code -ne 0 -or -not (Test-Path -LiteralPath $built)) { Stop-Build "the DLL did not build. The lines above say why." }
$ErrorActionPreference = "Stop"
[IO.File]::WriteAllText($last, $version)

# the plugin rule fills dist only when the DLL was linked again
New-Item -ItemType Directory -Force -Path $plugins | Out-Null
Copy-Item -LiteralPath $built -Destination $dll -Force
Copy-Item -Path (Join-Path $root "config\*.ini") -Destination $plugins -Force

Write-Host ""
Write-Host "DLL for Skyrim 1.7: $dll" -ForegroundColor Green
Write-Host "Ready for a mod manager: $dist"
exit 0
