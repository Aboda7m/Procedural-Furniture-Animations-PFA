// Scan.h
// What is in front of an actor, from ray results alone: a fan of forward rays across the chest and a column of forward
// rays up the middle. Narrow hits with air between them are bars; hits all the way up are a wall; hits only low down
// are something with a top. The rays themselves are cast by the caller (game/Trace: physics ray, then the object's
// drawn triangles, so air inside a boxy collision shape counts as air). No game types here.
#pragma once

#include "core/Math.h"

#include <vector>

namespace PFA::Core
{
    struct RaySample
    {
        float offset = 0.0f;   // fan: sideways from the body's middle (+ = right). column: height above the floor
        bool  hit = false;
        float dist = 0.0f;     // from the ray's start, along the actor's forward
        Vec3  point, normal;   // world
    };

    enum class Ahead
    {
        kNone,
        kTop,    // something with a top below the shoulders: its height comes from a ray down (the caller casts it)
        kWall,
        kBars,
    };
    [[nodiscard]] const char* ToString(Ahead a_kind);

    struct Bar
    {
        float x = 0.0f;         // sideways from the body's middle
        Vec3  point;            // world, on the bar's near side
        float halfWidth = 2.0f;
    };

    struct ScanResult
    {
        Ahead            kind = Ahead::kNone;
        Vec3             facePoint, faceNormal;   // world; the normal is level and points back at the actor
        float            edgeDist = 0.0f;         // forward distance from the rays' start to the face
        std::vector<Bar> bars;
        float            topProbeZ = 0.0f;        // kTop: start the ray down from this height above the floor...
        float            topProbeDist = 0.0f;     // ...this far forward of the rays' start
    };

    struct ScanParams
    {
        float range = 75.0f;       // hits farther than this do not count
        float sameFace = 10.0f;    // hits this much behind the nearest one are behind the thing, not part of it
        float barWidth = 8.0f;     // a run of fan hits wider than this is not a bar
        float fanStep = 1.5f;      // spacing of the fan rays
    };

    // ── casting the rays ───────────────────────────────────────────────────────────────────────────────────────
    struct SurfaceHit
    {
        bool  hit = false;
        Vec3  point, normal;   // world
        float dist = 0.0f;
    };
    struct IWorld
    {
        virtual ~IWorld() = default;
        // The first solid thing from a_from along a_dir (unit) within a_dist. Air inside a boxy collision shape is air.
        virtual SurfaceHit Cast(const Vec3& a_from, const Vec3& a_dir, float a_dist) = 0;
    };

    struct Env   // what a look ahead found, in the world
    {
        Ahead            kind = Ahead::kNone;
        Vec3             facePoint, faceNormal;
        float            topZ = 0.0f;       // world height of the top (kTop)
        std::vector<Bar> bars;
        int              rays = 0, hits = 0;
    };

    // The whole look: fan and column from a_origin (world, on the floor under the chest's middle, a_back behind the
    // shoulders) along a_forward, classified, and the ray down for a top's height. Heights and offsets in the actor's
    // own units; a_scale turns them into world units.
    [[nodiscard]] Env Look(IWorld& a_world, const Vec3& a_origin, const Vec3& a_forward, float a_scale, float a_shoulderZ,
        const ScanParams& a_params = {});

    // a_forward: the actor's forward (unit, level), for a face whose own normal is unusable.
    [[nodiscard]] ScanResult Classify(const std::vector<RaySample>& a_fan, const std::vector<RaySample>& a_column, float a_shoulderZ,
        const Vec3& a_forward, const ScanParams& a_params = {});
}
