#include "core/Level.h"

#include <algorithm>
#include <cmath>

namespace PFA::Core
{
    namespace
    {
        constexpr float kAskOff = 0.35f, kAskOn = 1.0f, kAskOffer = 0.2f, kAskBack = 0.25f;   // seconds of asking before it goes off, onto, or back
        constexpr float kOut = 55.0f, kFarther = 30.0f;                     // units a second, level: out or in; farther out because a back is still over the corner
        constexpr float kFall = 1.1f;                                       // seconds the whole height takes at the least
        constexpr float kClear = 10.0f;                                     // hips that rest are this far out past the side before they go down
        constexpr float kFar = 220.0f, kLook = 160.0f, kStep = 4.0f;        // units: the farthest it goes; how far ahead a floor or a top is looked for
        constexpr float kStall = 1.2f;                                      // seconds without getting anywhere
        constexpr float kPush = 0.15f;                                      // seconds longer than that, and knees and feet have no say
        constexpr float kFree = 0.15f;                                      // seconds it may go free in between and still be asked on against the same thing
        constexpr float kRimWide = 24.0f, kRimHigh = 24.0f;                 // a frame or a rail round a top, no wider and no higher over it than this, is gone over
        constexpr float kDeep = 40.0f;                                      // a top is lain on when it goes on level this far

        float Below(IWorld& a_world, const Vec3& a_at, float a_from, float a_to)
        {
            const auto h = a_world.Cast({ a_at.x, a_at.y, a_from }, Vec3{ 0, 0, -1 }, a_from - a_to);
            return h.hit ? h.point.z : -1e9f;
        }
    }

    // The top the scene is on, and the floor beyond its edge the way it is asked.
    bool Level::FindOff(const Input& in)
    {
        const float k = in.scale;
        const LevelBody* who = nullptr;
        for (int i = 0; i < in.count; ++i) {
            if (!who || (in.bodies[i].rests && !who->rests)) {
                who = &in.bodies[i];
            }
        }
        if (!who) {
            return false;
        }
        const float under = Below(*in.world, who->pelvis, who->baseZ + 20.0f * k, who->baseZ - in.least * k);
        m_top             = under > -1e8f ? under : who->baseZ;
        for (float d = 0.0f; d <= kLook; d += kStep) {
            const float g = Below(*in.world, who->pelvis + m_dir * (d * k), m_top + 20.0f * k, m_top - (in.most + 4.0f) * k);
            if (g < m_top - in.least * k) {
                if (g < m_top - in.most * k) {
                    return false;   // too deep to be let down
                }
                // nothing on the way there that stands up from the top (the board at the end of a bed)
                const auto h = in.world->Cast({ who->pelvis.x, who->pelvis.y, m_top + 10.0f * k }, m_dir, (std::max)(d * k, 1.0f));
                if (h.hit && std::fabs(h.normal.z) < 0.5f) {
                    return false;
                }
                m_floor  = g;
                m_height = (m_top - m_floor) / k;
                return true;
            }
        }
        return false;
    }

    // The floor the scene is on, and a top beside it the way it is asked.
    bool Level::FindOn(const Input& in)
    {
        const float k = in.scale;
        const LevelBody* who = nullptr;
        for (int i = 0; i < in.count; ++i) {
            who = !who && in.bodies[i].rests ? &in.bodies[i] : who;
        }
        if (!who) {
            m_refused = "nobody of the scene lies or sits";
            return false;
        }
        m_refused         = "nothing to lie on was found that way";
        const float under = Below(*in.world, who->pelvis, who->baseZ + 20.0f * k, who->baseZ - in.least * k);
        m_floor           = under > -1e8f ? under : who->baseZ;
        const auto  up    = [&](float d) { return Below(*in.world, who->pelvis + m_dir * (d * k), m_floor + (in.most + kRimHigh + 5.0f) * k, m_floor - 20.0f * k); };
        for (float d = 0.0f; d <= kLook * 0.75f; d += kStep) {
            if (up(d) <= m_floor + in.least * k) {
                continue;
            }
            float high = -1e9f;
            for (float in_ = 0.0f; in_ <= kRimWide; in_ += kStep) {   // past the frame, when there is one
                const float g = up(d + in_);
                high          = (std::max)(high, g);
                bool lies     = g > m_floor + in.least * k;
                for (float deep = 10.0f; deep <= kDeep && lies; deep += 10.0f) {   // something to lie on, not a rail or the back of a chair
                    lies = std::fabs(up(d + in_ + deep) - g) <= 6.0f * k;
                }
                if (!lies) {
                    continue;
                }
                m_top    = g;
                m_height = (m_top - m_floor) / k;
                m_rim    = high - g > 6.0f * k ? high - g + 2.0f * k : 0.0f;
                if (m_height > in.most || m_rim > kRimHigh * k) {
                    m_refused = m_height > in.most ? "it is higher than fSceneOffTopMost" : "a board or a rail stands too high over it on this side";
                    return false;
                }
                m_refused = nullptr;
                return true;
            }
            m_refused = "what is there is too narrow or too uneven to lie on";
            return false;
        }
        return false;
    }

    float Level::Room(const Input& in, const Vec3& a_dir, Vec3* a_face) const
    {
        constexpr float kReach = 38.0f, kSkin = 5.0f, kAlong = 0.15f;
        float           room = 1e6f;
        bool            rests = false;
        for (int i = 0; i < in.count; ++i) {
            rests = rests || in.bodies[i].rests;
        }
        if (!in.world || !rests || Active()) {
            return room;
        }
        const float k = in.scale;
        for (int i = 0; i < in.count; ++i) {
            const LevelBody& b = in.bodies[i];
            const Vec3       parts[] = { b.pelvis, b.shoulder[0], b.shoulder[1], b.head, b.knee[0], b.knee[1], b.foot[0], b.foot[1] };
            const int        count = m_pressed > m_ask + kPush ? 4 : 8;
            for (int j = 0; j < count; ++j) {
                const Vec3& p   = parts[j];
                const float low = b.baseZ + in.least * k + 1.0f;   // (what is lower than this is a step)
                if (p.z > b.baseZ + 40.0f * k) {
                    continue;   // the mover's own rays see to that
                }
                const auto h = in.world->Cast({ p.x, p.y, (std::max)(p.z, low) }, a_dir, kReach * k);
                if (h.hit && Dot(h.normal, a_dir) < -kAlong) {   // (the skin is kept square to the face)
                    if (h.dist < kSkin * k && in.world->Cast({ p.x, p.y, (std::max)(p.z, low) }, a_dir * -1.0f, kSkin * 1.5f * k).hit) {
                        continue;   // in something already: it cannot be kept out of it, and must not hold the scene there
                    }
                    if (const float may = (std::max)(h.dist + kSkin * k / (std::min)(Dot(h.normal, a_dir), -kAlong), 0.0f); may < room) {
                        room = may;
                        if (a_face) {
                            *a_face = Norm(Vec3{ h.normal.x, h.normal.y, 0.0f });
                        }
                    }
                }
            }
        }
        return room;
    }

    void Level::Went(float a_share)
    {
        const float went = Len(m_last) * std::clamp(a_share, 0.0f, 1.0f);
        m_gone += m_phase == Phase::kUndo ? -went : went;
        if (Len(m_last) > 1e-4f && went > 0.2f * Len(m_last)) {
            m_stall = 0.0f;
        }
        m_last = {};
    }

    Vec3 Level::Update(const Input& in)
    {
        m_last = {};
        if (!in.world || !in.bodies || in.count <= 0 || in.dt <= 0.0f) {
            return {};
        }
        const float k     = in.scale;
        Vec3        asked = in.asked;
        asked.z           = 0.0f;
        const bool wants  = Len(asked) > 1e-3f;
        asked             = wants ? Norm(asked) : Vec3{};
        if (m_phase == Phase::kNone) {
            m_letGo = m_letGo || !wants;
            m_low   = false;
            m_ask   = kAskOn;
            const bool offered = m_offers;
            m_offers           = false;
            m_refused          = nullptr;
            for (int i = 0; i < in.count; ++i) {
                m_ask = in.bodies[i].leans ? (std::max)(in.leant, kAskOffer) : m_ask;
            }
            if (!wants || Dot(asked, m_pressDir) < 0.7f) {
                m_pressed = 0.0f;
            }
            m_pressDir = asked;
            m_pressed += in.face ? in.dt : 0.0f;
            m_free  = in.edge || in.face ? 0.0f : m_free + in.dt;
            m_for   = wants && (in.edge || in.face || (m_for > 0.0f && m_free < kFree)) && m_letGo && (m_for <= 0.0f || Dot(asked, m_dir) > 0.7f) ? m_for + in.dt : 0.0f;
            if (m_for <= 0.0f) {
                m_dir = asked;
                return {};
            }
            if (m_for >= kAskOffer && !in.edge && (in.face || offered)) {
                m_offers = offered || FindOn(in);
                m_refused = nullptr;
            }
            if (m_for < kAskOff) {
                return {};
            }
            m_dir     = asked;
            m_wasOn   = false;
            if (!in.edge && !in.face) {
                return {};
            }
            if (in.edge && FindOff(in)) {
                m_offers = false;
                m_rim    = 0.0f;
                m_phase  = Phase::kOff;
            } else if (m_for >= m_ask) {
                m_for = 0.0f;
                if (!FindOn(in)) {
                    return {};
                }
                m_offers = false;
                m_phase  = Phase::kOn;
            } else {
                return {};
            }
            m_for = m_against = m_stall = m_gone = m_moved = 0.0f;
            m_letGo = false;
        }

        const float height = m_height * k;
        const float fall   = height / kFall * in.dt;
        const auto  finish = [&] { m_phase = Phase::kNone; };
        m_against          = wants && Dot(asked, m_dir) < -0.5f ? m_against + in.dt : 0.0f;
        m_stall += in.dt;
        if (m_phase != Phase::kUndo && (m_stall > kStall || m_gone > kFar * k || (m_against > kAskBack && !(m_phase == Phase::kOff && m_moved > 0.5f * height)))) {
            // On the way out with no room to go on: when all that is left over the top is legs, it goes down all the same.
            // (A bed and a wall less than a body's length apart, as in most rooms: every way off was taken back.)
            const auto off = [&](const Vec3& p) { return Below(*in.world, p, m_top + 20.0f * k, m_floor - 20.0f * k) < m_top - in.least * k; };
            bool       legs = m_phase == Phase::kOff && m_stall > kStall && !m_low;
            for (int i = 0; i < in.count && legs; ++i) {
                const LevelBody& b = in.bodies[i];
                // (or it is most of the way down, held up by the corner of something low)
                legs = off(b.pelvis) && (m_moved > 0.6f * height || (off(b.shoulder[0]) && off(b.shoulder[1]) && off(b.head)));
            }
            if (legs) {
                m_low   = true;
                m_stall = 0.0f;
            } else {
                m_wasOn = m_phase == Phase::kOn;
                m_phase = Phase::kUndo;
            }
        }

        if (m_phase == Phase::kUndo) {   // the way it came: the last part of it first
            const float in_ = kOut * k * in.dt;
            if (m_wasOn ? m_gone <= 0.0f : m_moved > 0.0f) {
                const float d = (std::min)(fall, m_moved);
                m_moved -= d;
                if (m_wasOn && m_moved <= 0.0f) {
                    finish();
                }
                return Vec3{ 0, 0, m_wasOn ? -d : d };
            }
            if (m_gone <= 0.01f) {
                finish();
                return {};
            }
            m_last = m_dir * -(std::min)(in_, m_gone);
            if (m_stall > 4.0f) {   // something has come into the way back: it stays where it is
                finish();
            }
            return m_last;
        }

        const auto below = [&](const Vec3& p) { return Below(*in.world, p, m_top + 20.0f * k, m_floor - 20.0f * k); };
        const auto over  = [&](const Vec3& p) { return below(p) > m_top - in.least * k; };   // the top is under this point

        if (m_phase == Phase::kOff) {
            bool  clear = true;
            float drop  = 1e6f;
            for (int i = 0; i < in.count && !m_low; ++i) {
                const LevelBody& b = in.bodies[i];
                clear              = clear && !over(b.pelvis) && (!b.rests || !over(b.pelvis - m_dir * (kClear * k)));
                for (int s = 0; s < 2 && clear; ++s) {   // a leg that would come down on the top, or into it
                    if (!b.down[s]) {
                        const float left = height - m_moved;
                        clear            = !(over(b.knee[s]) && b.knee[s].z - left < m_top + 2.0f * k) && !(over(b.foot[s]) && b.foot[s].z - left < m_top + 2.0f * k);
                    }
                }
                drop = (std::min)(drop, b.drop);
            }
            if (!clear) {
                m_last = m_dir * (kOut * k * in.dt);
                return m_last;
            }
            const float d = (std::min)({ fall, (std::max)(drop, 0.0f), height - m_moved });
            if (d > 0.1f * fall || m_moved + d >= height) {
                m_moved += d;
                m_stall = 0.0f;
                if (m_moved >= height - 0.01f) {
                    finish();
                }
                return Vec3{ 0, 0, -d };
            }
            m_last = m_dir * (kFarther * k * in.dt);   // a back is still over the corner and rises no more: farther out it clears it
            return m_last;
        }

        // onto the top: up beside it, then in
        if (m_gone <= 0.0f && m_moved < height + m_rim) {
            const float d = (std::min)(fall, height + m_rim - m_moved);
            m_moved += d;
            m_stall = 0.0f;
            return Vec3{ 0, 0, d };
        }
        bool there = true, past = false;
        for (int i = 0; i < in.count; ++i) {
            const LevelBody& b = in.bodies[i];
            if (!b.rests) {
                continue;
            }
            there = there && over(b.pelvis - m_dir * (12.0f * k)) && over(b.pelvis);
            for (const Vec3& p : { b.shoulder[0], b.shoulder[1], b.head }) {
                there = there && (over(p) || p.z > m_top + 14.0f * k + (m_moved - height));
            }
            // its hips or its head have come to the far side: no further
            past = past || (over(b.pelvis) && !over(b.pelvis + m_dir * (6.0f * k))) || (over(b.head) && !over(b.head + m_dir * (6.0f * k)) && over(b.pelvis));
        }
        if (there || past) {
            if (m_moved > height) {   // over the frame: down onto it
                const float d = (std::min)(fall, m_moved - height);
                m_moved -= d;
                m_stall = 0.0f;
                return Vec3{ 0, 0, -d };
            }
            finish();
            return {};
        }
        m_last = m_dir * (kOut * k * in.dt);
        return m_last;
    }
}
