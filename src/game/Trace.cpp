#include "game/Trace.h"

#include "game/Meshes.h"
#include "game/Rays.h"

#include <array>

namespace PFA::Game
{
    namespace
    {
        // A drawn surface may sit a little in front of the collision shape's face; anything farther in front of it has
        // no collision behind it there (leaves, banners) and is not something to lean on.
        constexpr float kInFront = 12.0f;
        constexpr int   kMaxPasses = 12;
        TraceCounters   s_counters;
    }

    TraceCounters& Counters()
    {
        return s_counters;
    }

    TraceHit Trace(RE::TESObjectCELL* a_cell, const RE::NiPoint3& a_from, const RE::NiPoint3& a_to, bool a_useMeshes)
    {
        TraceHit    out;
        const auto  whole = a_to - a_from;
        const float length = whole.Length();
        ++s_counters.rays;
        if (length < 1e-3f) {
            return out;
        }
        const auto unit = whole / length;
        std::array<RE::TESObjectREFR*, 6> passed{};   // objects whose drawn triangles the ray misses
        int        passedCount = 0;
        auto       from = a_from;
        for (int pass = 0; pass < kMaxPasses; ++pass) {
            const auto h = CastRay(a_cell, from, a_to);
            if (!h.hit) {
                return out;
            }
            const auto beyond = [&] {
                from = h.point + unit * 2.0f;
                return (from - a_from).Length() < length;
            };
            const auto kind = Classify(h);
            bool       skip = kind != HitKind::kSolid;
            for (int i = 0; i < passedCount && !skip; ++i) {
                skip = passed[static_cast<std::size_t>(i)] == h.ref;
            }
            if (skip) {
                if (!beyond()) {
                    return out;
                }
                continue;
            }
            ++s_counters.physicsHits;
            const float along = (h.point - a_from).Length();
            if (a_useMeshes && h.ref) {
                const auto m = Meshes::Cast(h.ref, a_from, a_to, (along - kInFront) / length);
                if (m.known && !m.hit) {
                    // collision here, nothing drawn on the whole rest of the ray: air inside the shape
                    ++s_counters.air;
                    ++out.air;
                    if (!out.airRef) {
                        out.airRef = h.ref;
                    }
                    if (passedCount < static_cast<int>(passed.size())) {
                        passed[static_cast<std::size_t>(passedCount++)] = h.ref;
                    }
                    if (!beyond()) {
                        return out;
                    }
                    continue;
                }
                if (m.known) {
                    ++s_counters.onMesh;
                    out.hit      = true;
                    out.fromMesh = true;
                    out.dist     = m.t * length;
                    out.point    = a_from + whole * m.t;
                    out.normal   = m.normal;
                    out.ref      = h.ref;
                    return out;
                }
            }
            ++s_counters.physicsOnly;
            out.hit    = true;
            out.dist   = along;
            out.point  = h.point;
            out.normal = h.normal;
            out.ref    = h.ref;
            return out;
        }
        return out;
    }
}
