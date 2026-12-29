// SoftBody.h
// Walls, beds, floors and tables for the soft parts of the scene's actors, whoever moves those: HDT-SMP, CBPC, one for some parts
// and the other for the rest, or neither. Both are left alone. When both are done with a frame and before it is drawn, the soft
// bones are pushed so that the skin painted on them comes out of what it is in (core/SoftBody); before the next frame begins they
// are put back, so that the physics never sees it.
//
// The place: the game's frame function (Address Library 36564). CBPC does its work at its entry; HDT-SMP in a call inside it (at
// +0x9DC on 1.6.1170), and we in that same call, after it.
#pragma once

#include "RE/Skyrim.h"

#include <string>

namespace PFA::Game::SoftBody
{
    void Install();    // kDataLoaded, settings read
    void Restore();    // main thread, first thing in a frame: last frame's pushes are taken back
    // Once a frame for each actor of the scene.
    void Look(RE::FormID a_form, const std::string& a_name, RE::NiAVObject* a_root, RE::TESObjectCELL* a_cell);
    void Publish(float a_dt);   // after the last of them
    void Reset();
    // How far the spine may come to a wall for the chest to be well pressed and no more (units at scale 1); 0: not known.
    [[nodiscard]] float Chest(RE::FormID a_form);
}
