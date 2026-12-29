// Meshes.h
// Rays against what an object is drawn with. A physics ray (game/Rays) stops at an object's collision shape, and for
// much of the game's furniture and architecture that shape is a box or a hull around a mesh that is mostly air: bars,
// railings, shelves, a table on legs. Here the same ray is tested against the object's drawn triangles, so the caller
// can tell "solid here" from "collision here, air in the picture".
//
// Where the triangles come from: BSGeometry's rendererData (BSGraphics::TriShape) keeps a CPU copy of the vertex and
// index buffers (rawVertexData, rawIndexData). HIGGS reads the same block for the objects it grabs (math_utils.cpp,
// UpdateTriangles), Faster HDT-SMP and RaceMenu read it for skinned shapes. Only rigid shapes drawn with a lighting
// shader are read: no skinned or dynamic shapes, no effect planes. Every read is guarded and a shape that fails a
// check is left out and counted. Positions are copied once per object into a small tree (core/Bvh) in the shape's own
// space; the shape's current world transform is applied per ray, so doors and other moving pieces stay right.
//
// Not knowable from triangles: holes that are only in a texture (alpha). A flat quad painted as a grate is solid here.
// Main thread only.
#pragma once

#include "RE/Skyrim.h"

namespace PFA::Game::Meshes
{
    struct Result
    {
        bool         known = false;   // the object's drawn triangles could be read (false: trust the physics ray)
        bool         hit = false;
        float        t = 1.0f;        // along a_from -> a_to
        RE::NiPoint3 normal;          // unit, facing the ray's start
    };
    // The nearest crossing of a_from -> a_to with a_ref's drawn triangles at t >= a_tMin.
    [[nodiscard]] Result Cast(RE::TESObjectREFR* a_ref, const RE::NiPoint3& a_from, const RE::NiPoint3& a_to, float a_tMin);

    struct Stats
    {
        std::size_t objects = 0, shapes = 0, triangles = 0, bytes = 0;
        std::size_t unreadable = 0;   // shapes left out because a check failed
    };
    [[nodiscard]] Stats GetStats();
    // "3 shapes, 812 triangles (1 skipped: skinned)" for the log; reads the object if it was not read yet.
    [[nodiscard]] std::string Describe(RE::TESObjectREFR* a_ref);
    void Clear();   // load game, new game
}
