// Trace.h
// The ray the limb driver uses: a physics ray first (cheap, finds the object), then that object's drawn triangles
// (game/Meshes). If the ray crosses the object's collision shape but none of its triangles, it went through air inside
// a boxy collision shape: the object is passed and the ray goes on to whatever is behind it. Characters and loose
// clutter are always passed: nothing to plant a hand on. Main thread only.
#pragma once

#include "RE/Skyrim.h"

namespace PFA::Game
{
    struct TraceHit
    {
        bool               hit = false;
        RE::NiPoint3       point, normal;
        float              dist = 0.0f;         // from the ray's start
        RE::TESObjectREFR* ref = nullptr;
        bool               fromMesh = false;    // point and normal are on the drawn triangles, not on the collision shape
        int                air = 0;             // objects whose collision was crossed in a place where nothing is drawn
        RE::TESObjectREFR* airRef = nullptr;    // the first of them
    };
    struct TraceCounters   // since the last Reset
    {
        std::uint32_t rays = 0, physicsHits = 0, onMesh = 0, air = 0, physicsOnly = 0;
    };
    [[nodiscard]] TraceHit Trace(RE::TESObjectCELL* a_cell, const RE::NiPoint3& a_from, const RE::NiPoint3& a_to, bool a_useMeshes = true);
    [[nodiscard]] TraceCounters& Counters();
}
