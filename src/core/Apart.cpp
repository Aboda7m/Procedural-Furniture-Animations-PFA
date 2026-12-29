#include "core/Apart.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace PFA::Core
{
    namespace
    {
        constexpr float kTrunkSkin = 8.0f, kLimbSkin = 3.0f;   // units kept from a hip, chest or head bone, and from a knee or an ankle
        constexpr float kLow = 12.0f;                          // what is no higher than this over the ground a body stands on is not looked at
        constexpr float kLimbSpeed = 240.0f;                   // units a second a held hand or foot goes to where another surface has it
        constexpr float kUpright = 0.6f;                       // a surface whose normal is steeper than this is a floor or a top

        struct Part
        {
            Vec3  at;
            float skin = 0.0f;
        };
        std::vector<Part> PartsOf(const LevelBody* a_bodies, int a_count, float k)
        {
            std::vector<Part> out;
            for (int i = 0; i < a_count; ++i) {
                const LevelBody& b    = a_bodies[i];
                const float      low  = b.baseZ + kLow * k;
                const Vec3       mid  = (b.shoulder[0] + b.shoulder[1]) * 0.5f;
                const float      skin = (b.leans ? kLimbSkin : kTrunkSkin) * k;   // (a back that rests on something is as near as it is meant to be)
                for (const Vec3& p : { b.pelvis, mid, b.head }) {
                    out.push_back({ { p.x, p.y, (std::max)(p.z, low) }, &p == &b.pelvis ? kTrunkSkin * k : skin });
                }
                for (const Vec3& p : { b.shoulder[0], b.shoulder[1], b.knee[0], b.knee[1], b.foot[0], b.foot[1] }) {
                    out.push_back({ { p.x, p.y, (std::max)(p.z, low) }, kLimbSkin * k });
                }
            }
            return out;
        }
        // The first upright surface between two points; the level way out of it.
        bool Straight(IWorld& a_world, const Vec3& a_from, const Vec3& a_to, SurfaceHit& a_hit, Vec3& a_out)
        {
            const Vec3  v = a_to - a_from;
            const float l = Len(v);
            if (l < 1.0f) {
                return false;
            }
            a_hit = a_world.Cast(a_from, v * (1.0f / l), l);
            if (!a_hit.hit || std::fabs(a_hit.normal.z) > kUpright) {
                return false;
            }
            a_out = Norm(Vec3{ a_hit.normal.x, a_hit.normal.y, 0.0f });
            return Dot(a_out, v) < 0.0f;
        }
        // The same, and at the height of the second point as well: straight down onto a part that is in the side of a bed there is
        // only the bed's top in the way.
        bool Between(IWorld& a_world, const Vec3& a_from, const Vec3& a_to, SurfaceHit& a_hit, Vec3& a_out)
        {
            if (Straight(a_world, a_from, a_to, a_hit, a_out)) {
                return true;
            }
            return a_from.z > a_to.z + 4.0f && Straight(a_world, { a_from.x, a_from.y, a_to.z }, a_to, a_hit, a_out);
        }
        // How far each part is past something, or too near it, with the scene shifted by a_by: the worst of them and its way out.
        struct Worst
        {
            float need = 0.0f, deep = 0.0f;
            Vec3  way;
            int   parts = 0;
        };
        Worst Look(IWorld& a_world, const std::vector<Part>& a_parts, std::size_t a_eye, const Vec3& a_by)
        {
            Worst out;
            const auto worse = [&](float a_need, const Vec3& a_way) {
                if (a_need > out.need) {
                    out.need = a_need;
                    out.way  = a_way;
                }
            };
            const Vec3 eye = a_parts[a_eye].at + a_by;
            for (std::size_t i = 0; i < a_parts.size(); ++i) {
                const Vec3 p = a_parts[i].at + a_by;
                SurfaceHit h;
                Vec3       n;
                if (i != a_eye && Between(a_world, eye, p, h, n)) {
                    const float past = Dot(h.point - p, n);
                    if (past > 0.0f) {
                        ++out.parts;
                        out.deep = (std::max)(out.deep, past);
                    }
                    worse(past + a_parts[i].skin, n);
                    continue;
                }
                for (int d = 0; d < 8; ++d) {
                    const float a = static_cast<float>(d) * kPi * 0.25f;
                    const Vec3  dir{ std::cos(a), std::sin(a), 0.0f };
                    const auto  close = a_world.Cast(p, dir, a_parts[i].skin);
                    if (close.hit && std::fabs(close.normal.z) < kUpright && Dot(close.normal, dir) < -0.3f) {
                        const Vec3 m = Norm(Vec3{ close.normal.x, close.normal.y, 0.0f });
                        worse(a_parts[i].skin + Dot(close.point - p, m), m);
                    }
                }
            }
            return out;
        }
        float Under(IWorld& a_world, const Vec3& a_at, float k)
        {
            const auto h = a_world.Cast(a_at + Vec3{ 0, 0, 5.0f * k }, Vec3{ 0, 0, -1 }, 80.0f * k);
            return h.hit ? h.point.z : -1e9f;
        }
    }

    OutOf FindWayOut(IWorld& a_world, const LevelBody* a_bodies, int a_count, float a_scale, float a_most)
    {
        OutOf      out;
        const auto parts = PartsOf(a_bodies, a_count, a_scale);
        if (parts.empty()) {
            return out;
        }
        // the part that sees the most of the others is on the right side
        std::size_t eye = 0;
        int         most = -1000;
        for (std::size_t i = 0; i < parts.size(); ++i) {
            if (i % (parts.size() / static_cast<std::size_t>(a_count)) > 2) {
                continue;   // hips, chests and heads only: a hand or a foot is the first through a wall
            }
            int sees = 0;
            for (std::size_t j = 0; j < parts.size(); ++j) {
                SurfaceHit h;
                Vec3       n;
                sees += i != j && !Between(a_world, parts[i].at, parts[j].at, h, n) && !Between(a_world, parts[j].at, parts[i].at, h, n) ? 1 : 0;
            }
            // (one in the side of a bed sees all the others in there: rays do not meet a thing they start in)
            const float over = 60.0f * a_scale;
            if (const auto down = a_world.Cast(parts[i].at + Vec3{ 0, 0, over }, Vec3{ 0, 0, -1 }, over - 4.0f * a_scale); down.hit && down.normal.z > kUpright) {
                sees -= static_cast<int>(parts.size());
            }
            if (sees > most) {
                most = sees;
                eye  = i;
            }
        }
        const Worst first = Look(a_world, parts, eye, {});
        out.parts         = first.parts;
        out.deep          = first.deep;
        out.left          = first.deep;
        if (first.need <= 0.5f * a_scale) {
            return out;
        }
        Vec3  by, best;
        float bestNeed = first.need;
        Worst now      = first;
        for (int i = 0; i < 12 && now.need > 0.25f * a_scale; ++i) {
            by = by + now.way * (now.need + 0.1f * a_scale);
            if (Len(by) > a_most * a_scale) {
                break;
            }
            // the way there is free for the part that is on the right side
            if (const float l = Len(by); l > 0.1f && a_world.Cast(parts[eye].at, by * (1.0f / l), l).hit) {
                break;
            }
            now = Look(a_world, parts, eye, by);
            if (now.need < bestNeed) {
                bestNeed = now.need;
                best     = by;
                out.left = now.deep;
            }
        }
        // (between two walls nearer each other than the bodies are long: half the way is not worth going)
        if (bestNeed > 0.6f * first.need) {
            out.left = first.deep;
            return out;
        }
        for (int i = 0; i < a_count; ++i) {   // nobody who lies on something is taken off it
            const LevelBody& b = a_bodies[i];
            if (b.rests && std::fabs(Under(a_world, b.pelvis + best, a_scale) - Under(a_world, b.pelvis, a_scale)) > 16.0f * a_scale) {
                out.left = first.deep;
                return out;
            }
        }
        out.by = best;
        return out;
    }

    Vec3 GiveToTurn(IWorld& a_world, const LevelBody* a_bodies, int a_count, const Vec3& a_pivot, float a_turn, float a_scale)
    {
        Vec3        give;
        const float c = std::cos(a_turn), n = std::sin(a_turn);
        for (const Part& p : PartsOf(a_bodies, a_count, a_scale)) {
            const Vec3  r = p.at - a_pivot, to{ r.x * c - r.y * n, r.x * n + r.y * c, r.z };
            const Vec3  go = to - r;
            const float l  = Len(go);
            if (l < 1e-4f) {
                continue;
            }
            const Vec3 dir = go * (1.0f / l);
            const auto h   = a_world.Cast(p.at, dir, l + p.skin * 4.0f);
            if (!h.hit || std::fabs(h.normal.z) > kUpright) {
                continue;
            }
            const Vec3  m      = Norm(Vec3{ h.normal.x, h.normal.y, 0.0f });
            const float square = -Dot(m, dir);
            if (square < 0.1f) {
                continue;
            }
            const float need = p.skin - (h.dist - l) * square;
            if (need > 0.0f && need < p.skin + l + 1.0f) {
                give = give + m * (std::max)(need - Dot(give, m), 0.0f);
            }
        }
        return give;
    }

    // a_at: where the limb's end may be. False: nothing in the way.
    bool Limbs::Hold(int i, IWorld& a_world, Vec3 a_root, Vec3 a_from, const Vec3& a_end, float a_low, float a_skin, float a_dt, Vec3& a_at)
    {
        // (looked for no lower than what is stepped over: a kerb, a rug's edge or a stair does not hold a foot)
        Vec3 a_to = a_end;
        a_root.z  = (std::max)(a_root.z, a_low);
        a_from.z  = (std::max)(a_from.z, a_low);
        a_to.z    = (std::max)(a_to.z, a_low);
        const Vec3  v = a_to - a_from;
        const float l = Len(v);
        a_at          = a_end;
        if (l < 1.0f) {
            return false;
        }
        // (a shoulder or a knee that is itself in the wall sees nothing of it: from the middle of the body it is seen)
        const Vec3  r  = a_from - a_root;
        const float rl = Len(r);
        SurfaceHit  h;
        if (rl > 1.0f) {
            h = a_world.Cast(a_root, r * (1.0f / rl), rl);
        }
        if (!h.hit || std::fabs(h.normal.z) >= kUpright || Dot(h.normal, r) >= 0.0f || Dot(h.normal, a_to - h.point) >= a_skin) {
            h = a_world.Cast(a_from, v * (1.0f / l), l + a_skin);
        } else {
            m_point[i]  = h.point;
            m_normal[i] = Norm(h.normal);
            m_age[i]    = 0.0f;
        }
        if (h.hit && std::fabs(h.normal.z) < kUpright && Dot(h.normal, a_to - h.point) < a_skin) {
            m_point[i]  = h.point;
            m_normal[i] = Norm(h.normal);
            m_age[i]    = 0.0f;
        } else {
            m_age[i] += a_dt;
            // (kept a moment: the ray passes a slat or a corner as the clip rocks the limb)
            if (!m_on[i] || m_age[i] > 0.25f) {
                m_on[i] = false;
                return false;
            }
        }
        const bool  was  = m_on[i];
        const float past = Dot(m_point[i] - a_to, m_normal[i]) + a_skin;
        m_on[i]          = past > (m_on[i] ? -2.0f : 0.5f);
        if (!m_on[i]) {
            return false;
        }
        // (from one surface to another, a corner or the edge of a bed, it goes and does not jump)
        const Vec3 give = m_normal[i] * (std::max)(past, 0.0f), by = give - m_give[i];
        const float dist = Len(by), most = kLimbSpeed * a_dt;
        m_give[i]        = !was || dist <= most ? give : m_give[i] + by * (most / dist);
        a_at             = a_end + m_give[i];
        return true;
    }

    void Limbs::Update(const Input& in, Command& a_cmd)
    {
        if (!in.feedback || in.feedback->frames == 0 || !in.world) {
            Reset();
            return;
        }
        const Feedback& fb = *in.feedback;
        const float     k  = fb.body.scale, low = in.hasFloor ? in.floorZ + kLow * k : -1e9f;
        for (int s = 0; s < 2; ++s) {
            HandCommand& hc = a_cmd.hand[s];
            if (in.handBusy[s] || hc.drive) {
                m_on[s] = false;
            } else {
                const Vec3 moved = fb.shoulder[s] - fb.clipShoulder[s];   // the trunk may have been raised or turned
                const Vec3 from  = fb.body.ToWorld(fb.shoulder[s]), hand = fb.clipHand[s] + moved, elbow = fb.clipElbow[s] + moved;
                Vec3       at;
                if (Hold(s, *in.world, fb.body.ToWorld((fb.shoulder[0] + fb.shoulder[1]) * 0.5f), from, fb.body.ToWorld(hand), low, kLimbSkin * k, in.dt, at)) {
                    hc              = {};
                    hc.drive        = true;
                    hc.target       = at;
                    hc.most         = 0.975f;
                    const Vec3 line = hand - fb.shoulder[s];
                    const Vec3 out  = elbow - (fb.shoulder[s] + line * std::clamp(Dot(elbow - fb.shoulder[s], line) / (std::max)(Dot(line, line), 1e-4f), 0.0f, 1.0f));
                    hc.pole         = Len(out) > 1.0f ? Norm(out) : Vec3{ s == 0 ? -1.0f : 1.0f, -0.4f, -0.3f };
                    a_cmd.active    = true;
                }
            }
            LegCommand& lc = a_cmd.leg[s];
            if (lc.drive) {
                m_on[2 + s] = false;
                continue;
            }
            // the foot, seen from the knee; when the knee is through it as well the scene has to give way, not the leg
            Vec3 at;
            if (Hold(2 + s, *in.world, fb.body.ToWorld(fb.pelvis), fb.body.ToWorld(fb.knee[s]), fb.body.ToWorld(fb.foot[s]), low, kLimbSkin * k, in.dt, at)) {
                lc        = {};
                lc.drive  = true;
                lc.target = at;
            }
        }
    }
}
