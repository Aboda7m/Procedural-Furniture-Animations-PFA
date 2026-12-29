// Director.h
// The main-thread side of the limb driver: which actors are watched (the player's surroundings, by the clips they
// play, or picked with a test key), the rays, one Core::Brain per watched actor, and the exchange with the solver in
// game/PoseHook. Ticks from PlayerCharacter::Update (vtable slot 0xAD).
#pragma once

#include "RE/Skyrim.h"

#include "core/Rig.h"

#include <vector>

namespace PFA::Game::Director
{
    // Scene mode: these actors are watched and driven whatever they play, as one scene (a hand resting on another
    // of them is left alone; poses near no template get the arms-only behaviour). Empty: none.
    void SetSceneActors(std::vector<RE::FormID> a_forms);
    // Where a watched actor's skeleton is and faces, from its last solved pose. False: not watched or no pose yet.
    bool BodyOf(RE::FormID a_form, Core::BodyFrame& a_out);
    // Scene mode's auto-walk: where the first actor's body should go to take what is just out of reach (world,
    // level, game units). False: nothing to go to.
    bool SceneAssist(RE::NiPoint3& a_move);

    void Install();                       // kDataLoaded, after PoseHook::Install
    void Reset(const char* a_why);        // load game, new game: everything is let go
}
