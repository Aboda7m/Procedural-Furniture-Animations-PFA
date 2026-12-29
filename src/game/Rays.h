// Rays.h
// Havok ray queries with what was hit: the point, the surface normal, the collision layer and the object
// (reference). From an earlier plugin of the author's, where it runs in game. These are physics rays: they see an
// object's collision shape, which is often a box around something that is mostly air. game/Trace.h refines them with
// the object's drawn triangles.
#pragma once

#include "RE/Skyrim.h"

namespace PFA::Game
{
    struct RayHit
    {
        bool                hit = false;
        float               fraction = 1.0f;  // along from -> to
        RE::NiPoint3        point;
        RE::NiPoint3        normal;           // unit, pointing out of the surface
        RE::COL_LAYER       layer = RE::COL_LAYER::kUnidentified;
        RE::TESObjectREFR*  ref = nullptr;    // the object hit (null for some landscape / unowned collision)
    };

    // One ray through the cell's Havok world on a_layer's filter. No world: no hit.
    [[nodiscard]] RayHit CastRay(RE::TESObjectCELL* a_cell, const RE::NiPoint3& a_from, const RE::NiPoint3& a_to,
        RE::COL_LAYER a_layer = RE::COL_LAYER::kLOS);

    // What a hit means for a reaching arm.
    enum class HitKind
    {
        kNone,     // nothing, or something the arm passes (triggers, water, zones)
        kSolid,    // statics, stalls, crates, walls, furniture, containers, terrain: go round it / brace on it
        kClutter,  // loose havok items (food, plates, tools): the hand may brush past, never brace on it
        kActor,    // a character
    };
    [[nodiscard]] HitKind Classify(const RayHit& a_hit);
    [[nodiscard]] const char* ToString(HitKind a_kind);

    // The user's idea: follow one object only. Casts from -> to and, while the first hit is something other than
    // a_focus, starts again just past that hit (up to a_skips times). Returns the hit on a_focus, or no hit.
    [[nodiscard]] RayHit CastRayOn(RE::TESObjectCELL* a_cell, const RE::NiPoint3& a_from, const RE::NiPoint3& a_to,
        const RE::TESObjectREFR* a_focus, int a_skips = 3, RE::COL_LAYER a_layer = RE::COL_LAYER::kLOS);

    // "Name [FormID] (type)" of a hit object, for the log.
    [[nodiscard]] std::string Describe(const RE::TESObjectREFR* a_ref);
}
