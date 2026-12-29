#pragma once

#include "core/Joins.h"

// The join source: a plugin that knows, from the bodies themselves, where the actors of a scene are joined (docs/framework.md).
// Nothing is linked at build time and nothing is needed at run time; without one every call here answers "nothing seen" and the
// distance rules in Core::JoinWatch stand alone.
namespace PFA::Game::JoinSource
{
    void Install();                     // once the game's data is loaded
    [[nodiscard]] bool Present();
    // What was reported for this actor since the last call: a_seen is indexed by Core::JoinPart. False: nothing.
    bool Take(RE::FormID a_actor, bool a_seen[4]);
}
