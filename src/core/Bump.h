// Bump.h
// How strongly the scene moves, felt by the whole scene when a body of it is up against something. The bodies of a scene move towards each other
// and apart; the speed lost when they meet carries all of them towards the wall or the furniture: the faster, the farther. There the
// nearest body is stopped, its soft parts give by as much as it was fast, and it comes back. Held on to, the
// controls add a steady push. A few units on top of where the scene is, given to every actor alike, so that nothing changes between
// them. No game types: tests/core_tests.cpp and tools/simulate/bump.cpp run it.
#pragma once

#include "core/Scan.h"
#include "core/Way.h"

namespace PFA::Core
{
    struct BumpGap   // from the skin of a body to what it is up against
    {
        bool  known = false;
        float room = 0.0f;   // units until it touches (less than 0: it is in it by so much)
        float give = 0.0f;   // units it may be pressed in there at most: soft tissue gives, a head does not
    };
    // The nearest of a body's parts. The body as it is without the bump. a_pad: how far soft tissue gives at most (units).
    [[nodiscard]] BumpGap GapTo(IWorld& a_world, const WayBody& a_body, const Vec3& a_toward, float a_pad, float a_stepUp);

    class Bump
    {
    public:
        struct Input
        {
            float       dt = 0.0f;
            Vec3        toward;               // the way to what it is up against (unit, level); zero: nothing
            const Vec3* hips = nullptr;       // of each of the scene's bodies, world. Only the motion between them counts
            int         count = 0;
            int         front = -1;           // which of them is up against it
            BumpGap     gap;
            bool        pushing = false;      // the controls push on
            float       strength = 1.0f;      // 0: off
            float       scale = 1.0f;
        };
        // Units towards it, on top of the scene's own place.
        float Update(const Input& a_in);
        void  Reset() { *this = {}; }
        [[nodiscard]] Vec3  By() const { return m_dir * m_at; }
        [[nodiscard]] float At() const { return m_at; }
        [[nodiscard]] float Closing() const { return m_peak; }      // units a second they close on each other at, lately
        [[nodiscard]] float HitAt() const { return m_hitAt; }       // units a second the last bump came at
        [[nodiscard]] int   Hits() const { return m_hits; }

    private:
        static constexpr int kMost = 8;
        Vec3  m_dir;
        float m_at = 0.0f, m_speed = 0.0f, m_slid = 0.0f;           // where it is; how far of that has been slid and is not swung back
        Vec3  m_last[kMost];
        float m_closing[kMost]{};
        int   m_count = 0, m_front = -1, m_hits = 0;
        float m_peak = 0.0f, m_hitAt = 0.0f;
        float m_room = 0.0f;
        bool  m_in = false, m_had = false;
    };
}
