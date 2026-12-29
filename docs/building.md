# Building

Last checked against version 0.1.36.

## What you need

- Windows 10 1803 or newer (its own `curl` and `tar` are used)
- [xmake](https://xmake.io) 3.0.1 or newer, on `PATH`
- Visual Studio 2022 or its Build Tools, with "Desktop development with C++"

The code is compiled as C++23, so a much newer or older compiler may need changes.

## Build

Run `build.bat`. The first run

1. downloads [CommonLibSSE-NG](https://github.com/alandtse/CommonLibVR) at commit
   `539d4ce50969e8d23f4d507a7bc3dd955a4de93f` into `lib/commonlibsse-ng`,
2. lets xmake install the packages named in `xmake-requires.lock` (spdlog, DirectXMath, DirectXTK and their build tools),
3. builds the library and the plugin. The library takes several minutes; later builds only compile what changed.

| Result | |
|---|---|
| `build\windows\x64\release\ProceduralFurnitureAnimations.dll` | the plugin |
| `dist\ProceduralFurnitureAnimations\` | the plugin and the example [framework file](framework.md), in the `Data` layout |

`build.bat --no-pause` does not wait for a key at the end. The plugin writes its own INI with a comment for every setting when the game first
starts with it.

### For Skyrim 1.7

Run `build_1.7.bat`. It needs the same tools, does not need `build.bat` to have run, and leaves its output alone. The first run downloads
[CommonLibSSE-GG](https://github.com/eddoursul/CommonLibSSE-GG) at commit `5507da62fef3853b15e6285f9a758b17c58f95b7` (MIT) into
`lib/commonlibsse-gg`, corrects two mistakes in it (a virtual function too many in `TESObjectREFR`, and a pointer mask of 32 bits in
`hkStringPtr`), and builds. Use the script, not xmake alone: without the corrections the source refuses to compile.

The result is `dist\ProceduralFurnitureAnimations-1.7`. Both DLLs have the same name, because only one of them can be installed. The wrong
one does nothing in the game and says so in the log.

The sources are the same. What differs is in `src/compat/Skyrim17.h`, `src/plugin.h`, and one line of `src/game/Meshes.cpp`, all behind
`PFA_SKYRIM_17`. When only the 1.7 build stops at an unknown `RE::` name, that header is the place.

### Building into a mod folder

`build.bat` never installs into the game or a mod manager. To do that, run it once, set `XSE_TES5_MODS_PATH` to your mods folder
(or `XSE_TES5_GAME_PATH` to the game) and use xmake directly. The files **replace what is there**.

```bat
set XSE_TES5_MODS_PATH=C:\path\to\mods
xmake f -P . -m release
xmake build -P .
```

Keep the `-P .`: without it xmake builds the outermost `xmake.lua` it finds above the current folder.

## Tests

`xmake build -P . core_tests` and `xmake run -P . core_tests`, or without xmake and on any system `python tools/simulate/quick.py`
([simulation.md](simulation.md)).

## Dependencies

- **CommonLibSSE-NG is pinned on purpose.** This revision is under the MIT license; later ones are GPL-3.0. A new revision can also change
  structure layouts. To download it again, delete `lib\commonlibsse-ng`.
- **CommonLibSSE-GG** is pinned for the same reasons. To download it again, delete `lib\commonlibsse-gg`.
- The lock file fixes the package versions, not the compiler.

## A new version

The version is written in two places: `set_version` in `xmake.lua` and `VERSION` in `src/plugin.h`.
