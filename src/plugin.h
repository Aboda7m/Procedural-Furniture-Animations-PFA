#pragma once

#include <string_view>
#include "REL/Version.h"

namespace Plugin
{
    inline constexpr std::string_view NAME = "ProceduralFurnitureAnimations";
    inline constexpr REL::Version VERSION{ 0, 1, 36, 0 };
    // Which game this DLL is for: the hooks are at places read from it.
#if PFA_SKYRIM_17
    inline constexpr std::string_view GAME = "1.7.99 or later";
    [[nodiscard]] inline bool ForThisGame(const REL::Version& a_game) { return a_game >= REL::Version(1, 7, 99, 0); }
#else
    inline constexpr std::string_view GAME = "1.6.1170";
    [[nodiscard]] inline bool ForThisGame(const REL::Version& a_game) { return a_game == REL::Version(1, 6, 1170, 0); }
#endif
}
