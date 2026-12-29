-- Procedural Furniture Animations for Skyrim 1.7.99 / 1.7.104: the same sources as the main build (../src), compiled against
-- CommonLibSSE-GG (Address Library format 5, the layouts of 1.7) instead of CommonLibSSE-NG. Built with ..\build_1.7.bat, which
-- downloads and corrects the library. Nothing of the 1.6 build is used for output or changed.
--
-- PFA_SKYRIM_17=1 is the only switch: src/compat/Skyrim17.h, src/plugin.h (which game), one member in src/game/Meshes.cpp.
set_xmakever('3.0.1')

if not os.isfile(path.join(os.scriptdir(), '..', 'lib', 'commonlibsse-gg', 'xmake.lua')) then
    raise('lib/commonlibsse-gg is missing: run build_1.7.bat, it downloads the pinned revision')
end
includes('../lib/commonlibsse-gg')

set_project('ProceduralFurnitureAnimations')
set_license('GPL-3.0')
set_languages('c++23')
set_warnings('allextra')
add_rules('mode.debug', 'mode.releasedbg', 'mode.release')

-- 1.7.99 and 1.7.104 are AE runtimes in this library. No SE, no VR.
option('skyrim_se')
    set_default(false)
option_end()
option('skyrim_ae')
    set_default(true)
option_end()
option('skyrim_vr')
    set_default(false)
option_end()

-- the spdlog of the main build, so that it is downloaded once
add_requireconfs('spdlog', { version = 'v1.15.2', override = true })

target('ProceduralFurnitureAnimations')
    add_deps('commonlibsse-ng')  -- the target's name inside lib/commonlibsse-gg

    -- the version is the main build's set_version(), read here, never written twice
    on_load(function (target)
        local text    = io.readfile(path.join(target:scriptdir(), '..', 'xmake.lua')) or ''
        local version = text:match("set_version%('(%d+%.%d+%.%d+)'%)")
        if not version then
            raise("no set_version('x.y.z') found in the main xmake.lua")
        end
        target:set('version', version)
    end)

    -- As in the main xmake.lua: installs into XSE_TES5_MODS_PATH or XSE_TES5_GAME_PATH when set, else into the folder below.
    -- build_1.7.bat clears both.
    set_installdir(path.join(os.scriptdir(), '..', 'dist', 'ProceduralFurnitureAnimations-1.7'))
    add_rules('commonlibsse-ng.plugin', {
        name        = 'ProceduralFurnitureAnimations',
        author      = 'Aboda7m',
        description = 'Procedural Furniture Animations (Skyrim 1.7)'
    })

    add_files('../src/**.cpp')
    add_headerfiles('../src/**.h')
    add_includedirs('../src')
    set_pcxxheader('../src/pch.h')
    add_defines('ENABLE_SKYRIM_AE', 'PFA_SKYRIM_17=1')
target_end()
