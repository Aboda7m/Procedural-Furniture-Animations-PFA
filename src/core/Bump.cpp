#include "core/Bump.h"

#include <algorithm>
#include <cmath>

namespace PFA::Core
{
    BumpGap GapTo(IWorld& a_world, const WayBody& a_body, const Vec3& a_toward, float a_pad, float a_stepUp)
    {
        constexpr float kBack = 25.0f, kSee = 45.0f;
        BumpGap         out;
        if (Len(a_toward) < 0.5f) {
            return out;
        }
        const float front = Len(a_body.forward) > 0.5f ? Dot(a_body.forward, a_toward) : 0.0f;
        for (int k = 0; k < 3; ++k) {
            // (a back or head that leans on it is where it should be: core/BackRest has brought it there)
            const float skin = TouchAt(a_body, k, a_toward) * a_body.scale, back = kBack * a_body.scale;
            const float give = k == 2 ? 1.0f : k == 1 ? (front > 0.5f ? 0.8f : 0.3f) * a_pad : (front < -0.5f ? 0.7f : 0.4f) * a_pad;
            Vec3        from = a_body.part[k] - a_toward * back;
            from.z           = (std::max)(from.z, a_body.baseZ + (a_stepUp + 2.0f) * a_body.scale);
            const auto h     = a_world.Cast(from, a_toward, back + skin + kSee);
            if (!h.hit || std::fabs(h.normal.z) > 0.6f || h.dist < 1.0f) {
                continue;
            }
            const float square = -Dot(Norm(Vec3{ h.normal.x, h.normal.y, 0.0f }), a_toward);
            if (square < 0.3f) {
                continue;
            }
            const float room = k > 0 && a_body.leans ? 0.0f : h.dist - back - skin / square;
            // (which part is stopped first: the one that has gone in as far as it can soonest)
            if (!out.known || room + give * a_body.scale < out.room + out.give) {
                out = { true, room, (k > 0 && a_body.leans ? 0.5f : give) * a_body.scale };
            }
        }
        return out;
    }

    float Bump::Update(const Input& a_in)
    {
        constexpr float kShare = 0.9f;                  // of the speed lost goes on into both
        constexpr float kSwing = 6.0f, kDamp = 0.45f;   // back to where they stood: legs and arms (radians a second; of critical)
        constexpr float kPad = 17.0f, kPadDamp = 0.35f;
        constexpr float kFarthest = 12.0f, kSlides = 14.0f, kSlid = 0.3f, kBack = 0.04f, kStands = 4.0f, kPush = 1.5f;   // (kPush: units into soft tissue that the controls hold it, pushed on)
        const float     dt = a_in.dt, size = (std::max)(a_in.scale, 0.1f);
        const bool      on = a_in.gap.known && Len(a_in.toward) > 0.5f && a_in.front >= 0 && a_in.front < (std::min)(a_in.count, kMost) && a_in.strength > 0.0f;
        if (dt <= 0.0f) {
            return m_at;
        }
        const int count = (std::min)(a_in.count, kMost);
        bool      same = on && m_count == count && m_front == a_in.front && Dot(m_dir, a_in.toward) > 0.7f && dt < 0.12f;
        if (on) {
            // (another way: what there was of it goes on along the new one as far as that is the same)
            const float is = (std::max)(Dot(m_dir, a_in.toward), 0.0f);
            m_at *= is;
            m_speed *= is;
            m_slid *= is;
            m_dir = a_in.toward;
        }
        // ── the motion between them ──
        float kick = 0.0f, closing = 0.0f;
        if (on) {
            const auto f = static_cast<std::size_t>(a_in.front);
            for (int i = 0; i < count; ++i) {
                const auto o = static_cast<std::size_t>(i);
                if (i == a_in.front) {
                    continue;
                }
                const Vec3  apart = a_in.hips[f] - a_in.hips[o], was = m_last[f] - m_last[o];
                const float side = Dot(apart, m_dir) >= 0.0f ? 1.0f : -1.0f;   // 1: the other is behind
                const float v    = same && Len(apart - was) < 15.0f * size ? -side * Dot(apart - was, m_dir) / dt : 0.0f;
                const float is   = std::clamp(v, 0.0f, 160.0f * size);
                if (Len(apart) < 70.0f * size) {
                    kick    = (std::max)(kick, m_closing[o] - is);   // speed lost since the last frame, while they close
                    closing = (std::max)(closing, is);
                }
                m_closing[o] = is;
            }
            for (int i = 0; i < count; ++i) {
                m_last[i] = a_in.hips[i];
            }
        }
        m_count = on ? count : 0;
        m_front = on ? a_in.front : -1;
        m_peak  = (std::max)(closing, m_peak * std::exp(-dt / 1.5f));
        m_speed += kick * kShare * a_in.strength;
        // ── both, on their legs and arms, and what is in front of them ──
        // Between two bumps they stand back from it, the farther the stronger they move: room to travel, and to be thrown back by it.
        const float stand = on ? -(std::min)(kBack * m_peak * a_in.strength, kStands * size) : 0.0f;
        // (it moves by itself as well: its animation rocks it)
        const float rocks = same && m_had ? std::clamp((a_in.gap.room - m_room) / dt, -150.0f * size, 150.0f * size) : 0.0f;
        m_room            = a_in.gap.room;
        m_had             = on;
        const float touch = on ? (std::min)(a_in.gap.room, kFarthest * size) : 0.0f, give = a_in.gap.give;
        const float push  = on && a_in.pushing ? kPush * size * (std::min)(a_in.strength, 1.0f) * (kSwing * kSwing + kPad * kPad) : 0.0f;
        const int   n     = (std::max)(1, static_cast<int>(std::ceil(dt * 240.0f)));
        const float h     = dt / static_cast<float>(n);
        for (int i = 0; i < n; ++i) {
            const float before = m_at;
            float       a = -kSwing * kSwing * (m_at - m_slid - stand) + push - 2.0f * kDamp * kSwing * m_speed;
            const float in = m_at - (std::max)(touch, 0.0f);
            if (on && in > 0.0f) {
                if (const float at = m_speed - rocks; !m_in && at > 6.0f * size) {
                    ++m_hits;
                    m_hitAt = at;
                }
                m_in = true;
                a -= kPad * kPad * in + 2.0f * kPadDamp * kPad * (m_speed - rocks);
            } else if (in < -0.3f * size) {
                m_in = false;
            }
            m_speed += a * h;
            m_at += m_speed * h;
            const float farthest = on ? (std::max)((std::min)((std::max)(touch, 0.0f) + (touch < 0.0f ? (std::max)(give + touch, 0.0f) : give), kFarthest * size), 0.0f) : kFarthest * size;
            if (m_at > farthest) {
                // (what it was let to go may have become less in a frame: brought back quickly, not at once)
                m_at    = (std::max)(farthest, (std::min)(m_at, before) - 200.0f * size * h);
                m_speed = (std::min)(m_speed, 0.0f);
            }
            if (m_at < -6.0f * size) {
                m_at    = -6.0f * size;
                m_speed = (std::max)(m_speed, 0.0f);
            }
            // Hit hard they do not swing all the way back: the feet have slid. Left alone they find their place again.
            if (m_at > before && m_speed > kSlides * size) {
                m_slid += (m_at - before) * kSlid;
            }
            m_slid = std::clamp(m_slid - (on ? 1.5f : 8.0f) * size * h, 0.0f, (std::max)((std::min)(touch, kFarthest * size), 0.0f));
        }
        if (!on && std::fabs(m_at) < 0.02f && std::fabs(m_speed) < 0.1f) {
            m_at = m_speed = m_slid = 0.0f;
        }
        return m_at;
    }
}
