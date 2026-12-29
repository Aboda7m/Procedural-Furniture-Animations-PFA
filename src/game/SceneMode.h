// SceneMode.h
// The scene key (default "]"): takes the scene the player is in (or the nearest one), has the limb driver
// watch its actors whatever they play, and lets the player move the whole scene while it keeps playing: forward and
// back along the leading actor's facing, left and right to turn, until something solid is in the way. The framework's own
// move-scene key and function are not used or touched: they pause the scene.
//
// How the scene is moved:
//  - Every frame the scene's actors are set to "start position, carried by the scene's movement so far". They move as
//    one rigid group, so nobody comes apart whatever their size or speed.
//  - It is measured whether the actors stay where they were put. If something puts them back (some frameworks pin
//    them with a translation; not every framework does), the mode switches to moving through
//    the framework instead: the thread is asked to re-centre on a marker a few times a second (stepped, not smooth).
//  - When the movement stops, the thread is asked once to centre on the new place, so that a later stage change does
//    not put everyone back where the scene started.
// Main thread only (called from Director's tick).
#pragma once

#include "RE/Skyrim.h"

#include "core/Drive.h"
#include "core/Way.h"

namespace PFA::Game::SceneMode
{
    void Install();                  // kDataLoaded: the framework lookup, movement keys
    void Toggle();                   // the scene key
    void Tick(float a_delta);
    void Reset(const char* a_why);   // load game, new game
    [[nodiscard]] bool Active();
    [[nodiscard]] bool Travelling();   // the scene was carried within the last half second
    [[nodiscard]] bool Hurrying();     // the run control is held while the scene is moved: legs take longer strides and offer a higher pace
    // From the stepping legs, once a frame per scene actor: units a second that body can keep up with (0: it stands on
    // nothing). The scene is carried at the pace of the slowest that has one.
    // a_drag: that body rests on the ground with nothing to step with and is pulled no faster than this (0: not so).
    // a_weak: that pace is only a shuffle; it counts when no body has a better one.
    void OfferPace(float a_pace, float a_drag, bool a_weak);
    // From a body's back rest, once a frame: the scene may be carried no more than a_room units along a_toward (world,
    // unit, level) before that body's head or back meets what is behind it.
    // Once a frame, for each body of the scene that lies or sits on what the scene is on (Gait::Rests): the scene
    // stays on that. It is not taken up or down a step higher than fSceneRestStep (a bed's height is one).
    void OfferResting();
    // a_why (a string that lives on, or null): what holds the scene there, for the log.
    // a_kind: what kind of thing that is. The edge of what the scene is on is a way off it, the face of something may be
    // the side of a way onto it (core/Level); a hand's hold is neither.
    using RoomKind = Core::RoomKind;
    void OfferRoom(const RE::NiPoint3& a_toward, float a_room, const char* a_why = nullptr, RoomKind a_kind = RoomKind::kHold);
    // The scene is on its way off a bed or onto it: for that while a body stands on its own reference height, not on
    // whatever is under its hips.
    [[nodiscard]] bool Changing();
    // Once a frame, for each body of the scene: where it is and whether it rests, for the way off a bed and onto it.
    void OfferBody(const Core::LevelBody& a_body);
    // Its back or head is on its way to what lies that way: how near is the back rest's to say (OfferRoom).
    void OfferLean(RE::FormID a_form, const RE::NiPoint3& a_toward);
    // Once a frame, for a body whose hands are on a wall: they hold it off (0: it comes no nearer than they let it), or
    // have given way and it is against the wall (1). Not offered: the hands have no say.
    void OfferPress(RE::FormID a_form, int a_hands);
    // Its hands are on something that lies a_toward (world, level): the scene is carried a_units nearer by itself because its arms
    // can't keep it off, or away (less than 0) because they push it back. a_driven: 0 to 1, how far its arms have given way.
    void OfferArms(RE::FormID a_form, const RE::NiPoint3& a_toward, float a_units, float a_driven);
    // How hard this body of the scene is driven by the others (core/Drive).
    [[nodiscard]] Core::Drive DriveOf(RE::FormID a_form);
    // The furniture the scene is made for (0: none): its bodies may be in it.
    [[nodiscard]] RE::FormID OwnFurniture();
    // Where the player asks the scene to go this frame, and how fast (world, units a second); zero: nowhere. What
    // the scene is asked, not what it does: a hand that holds the scene back lets go when it is asked on.
    [[nodiscard]] RE::NiPoint3 Asked();
    // Units all its actors stand off the scene's own place now, bumped against something: no travel, nobody steps for it.
    [[nodiscard]] RE::NiPoint3 Bumped();
}
