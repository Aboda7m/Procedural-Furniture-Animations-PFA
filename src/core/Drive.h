// Drive.h
// How hard a body is driven by the other bodies of its scene: the speed their hips close on its own at, and which way that pushes it. Told
// by the hips alone, so it holds for any animation. How it is felt: core/Bump (the whole scene, at a wall), core/Brain (what its
// arms can still do). No game types.
#pragma once

#include "core/Math.h"

#include <algorithm>
#include <cmath>

namespace PFA::Core
{
    class Drive
    {
    public:
        // a_hips: of all bodies of the scene, world, as posed now; a_own: this one's place in it.
        void Update(float a_dt, const Vec3* a_hips, int a_count, int a_own, float a_scale)
        {
            const int count = (std::min)(a_count, kMost);
            if (a_dt <= 0.0f) {
                return;
            }
            float best = 0.0f;
            Vec3  way;
            const bool same = m_count == count && m_own == a_own && a_dt < 0.12f;
            for (int i = 0; i < count; ++i) {
                const float is = i == a_own || a_own < 0 || a_own >= count ? 0.0f : Len(a_hips[a_own] - a_hips[i]);
                // (a jump is a clip that begins again, or an actor put somewhere)
                if (same && i != a_own && is < 70.0f * a_scale && std::fabs(is - m_was[i]) < 15.0f * a_scale && is > 1.0f) {
                    if (const float v = (m_was[i] - is) / (a_dt * a_scale); v > best) {
                        best = (std::min)(v, 160.0f);
                        way  = (a_hips[a_own] - a_hips[i]) * (1.0f / is);
                    }
                }
                m_was[i] = is;
            }
            m_count = count;
            m_own   = a_own;
            m_hit   = (std::max)(m_now - best, 0.0f);
            m_now   = best;
            m_way   = best > 5.0f ? Lerp(m_way, way, (std::min)(a_dt * 6.0f, 1.0f)) : m_way;
            // The hardest of the last four to six seconds: swings that are hard and far apart are hard ones, not ones that ease off
            // after each. It rises within one or two of them, and goes down a second after the last of the hard ones is forgotten.
            m_hardest[m_slot] = (std::max)(m_hardest[m_slot], best);
            if ((m_slotFor += a_dt) > 2.0f) {
                m_slotFor         = 0.0f;
                m_slot            = (m_slot + 1) % 3;
                m_hardest[m_slot] = best;
            }
            const float lately = (std::max)({ m_hardest[0], m_hardest[1], m_hardest[2] });
            m_peak += (lately - m_peak) * (std::min)(a_dt * (lately > m_peak ? 14.0f : 1.5f), 1.0f);
        }
        void Reset() { *this = {}; }
        [[nodiscard]] float Speed() const { return m_peak; }   // units a second at scale 1, lately
        [[nodiscard]] float Hit() const { return m_hit; }      // speed lost since the last frame
        [[nodiscard]] Vec3  Way() const { return Len(m_way) > 0.1f ? Norm(m_way) : Vec3{}; }   // the way it is pushed (world)

    private:
        static constexpr int kMost = 8;
        float m_was[kMost]{};
        int   m_count = 0, m_own = -1;
        float m_hardest[3]{}, m_slotFor = 0.0f;
        int   m_slot = 0;
        float m_now = 0.0f, m_peak = 0.0f, m_hit = 0.0f;
        Vec3  m_way;
    };
}
