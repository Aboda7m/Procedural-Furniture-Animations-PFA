-- Procedural Furniture Animations. Normally built with build.bat, which first downloads the pinned CommonLibSSE-NG into
-- lib/commonlibsse-ng.
set_xmakever('3.0.1')

if not os.isfile(path.join(os.scriptdir(), 'lib', 'commonlibsse-ng', 'xmake.lua')) then
    raise('lib/commonlibsse-ng is missing: run build.bat once, it downloads the pinned revision')
end
includes('lib/commonlibsse-ng')

set_project('ProceduralFurnitureAnimations')
set_version('0.1.36')  -- also in src/plugin.h
set_license('GPL-3.0')

set_languages('c++23')
set_warnings('allextra')
set_policy('package.requires_lock', true)  -- xmake-requires.lock

add_rules('mode.debug', 'mode.releasedbg', 'mode.release')

-- CommonLibSSE-NG switches Skyrim VR on by default. VR is not supported here, and needs headers that are not downloaded.
option('skyrim_se')
    set_default(true)
option_end()
option('skyrim_ae')
    set_default(true)
option_end()
option('skyrim_vr')
    set_default(false)
option_end()

target('ProceduralFurnitureAnimations')
    add_deps('commonlibsse-ng')

    -- After a build this rule installs into XSE_TES5_MODS_PATH\ProceduralFurnitureAnimations (or XSE_TES5_GAME_PATH\Data) when
    -- that environment variable is set, else into the folder below. build.bat clears both variables.
    set_installdir(path.join(os.scriptdir(), 'dist', 'ProceduralFurnitureAnimations'))
    add_rules('commonlibsse-ng.plugin', {
        name        = 'ProceduralFurnitureAnimations',
        author      = 'Aboda7m',
        description = 'Procedural Furniture Animations'
    })

    add_files('src/**.cpp')
    add_headerfiles('src/**.h')
    add_includedirs('src')
    set_pcxxheader('src/pch.h')
    add_defines('ENABLE_SKYRIM_SE', 'ENABLE_SKYRIM_AE')

    add_installfiles('config/*.ini', { prefixdir = 'SKSE/Plugins' })
target_end()

-- The game-independent half against made-up rooms and bodies:  xmake build -P . core_tests  then  xmake run -P . core_tests
target('core_tests')
    set_kind('binary')
    set_default(false)
    add_files('tests/core_tests.cpp', 'src/core/*.cpp')
    add_includedirs('src')
target_end()
