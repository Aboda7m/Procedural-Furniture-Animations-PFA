// Framework.h
// The names the plugin looks for in other mods: which plugin and faction mark an actor of a scene, which script runs the scene, who
// can tell where bodies are joined, and what a body's soft bones are called. None of them is in the source; they are read from
// Data/SKSE/Plugins/ProceduralFurnitureAnimations.framework.ini (docs/framework.md). No game types: tests/core_tests.cpp runs it.
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace PFA::Core
{
    struct Framework
    {
        // [Scene]
        std::string              plugin;             // file name of the framework's plugin
        std::uint32_t            faction = 0;        // local form ID of the faction its actors are in while they play
        std::vector<std::string> scripts;            // the scene's quest carries one of these scripts
        std::string              centreAlias;        // script property and alias that hold the scene's centre
        std::string              centreFunction;     // script function that moves the centre to a reference
        // [Joins]
        std::string              joinLibrary, joinExport;
        // [Bones]: parts of node names, any case
        std::vector<std::string> softBones, chestBones;

        [[nodiscard]] bool HasScene() const { return !plugin.empty() && faction != 0 && !scripts.empty(); }
        [[nodiscard]] bool HasJoins() const { return !joinLibrary.empty() && !joinExport.empty(); }
    };

    [[nodiscard]] Framework ParseFramework(std::string_view a_text);
}
