#include "core/BackRest.h"

#include <algorithm>
#include <cmath>

namespace PFA::Core
{
    namespace
    {
        constexpr float kShoulder = 6.0f;                // from a shoulder joint to its skin
        constexpr float kBack = 7.0f, kHeadHalf = 8.0f;      // from the shoulders' line to the skin of the back; the head's half width
        constexpr float kAhead = 8.0f;                   // units of sinking the raise over a corner is asked ahead of
        constexpr float kMostRaise = 80.0f;              // degrees above level
        constexpr float kLeast = 6.0f;                   // a raise smaller than this is not worth making
        constexpr float kClear = 14.0f;                  // the raised trunk keeps this far from a partner's hips, chest and head
        constexpr float kNear = 12.0f, kTouch = 9.0f;    // and, to where they are posed now, no nearer than this as it rises; than this once it is up
        constexpr float kMostGiven = 72.0f, kUpright = 100.0f;   // degrees a partner's trunk is asked to rise at most; and how steep it may end
        constexpr float kLookEvery = 0.1f;               // seconds between looks while nothing is near; every frame once a face is
        constexpr float kKeep = 1.0f;                    // seconds a body goes on counting as on its back after it last plainly was
        constexpr float kEven = 0.5f;                    // seconds over which a partner's place is evened out
        constexpr float kNudge = 12.0f, kMore = 24.0f;   // degrees a second, and degrees at most, asked of a partner over the reckoning while the back waits for it
        constexpr float kNeckMost = 50.0f;               // degrees a head is brought toward the chest at most, the clip's own bend counted
        constexpr float kLumbar = 12.0f;                 // degrees a body on its back folds past where a hip is stopped: the small of the back rounds
        constexpr float kSettle = 6.0f;                  // degrees (and units) a second what is asked of a partner is let fall: its clip moves in and out of the way
    }

    namespace
    {
        // how near two segments come to each other
        float Between(const Vec3& p1, const Vec3& q1, const Vec3& p2, const Vec3& q2)
        {
            const Vec3  d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
            const float a = Dot(d1, d1), e = Dot(d2, d2), f = Dot(d2, r);
            float       s = 0.0f, t = 0.0f;
            if (a > 1e-6f && e > 1e-6f) {
                const float b = Dot(d1, d2), c = Dot(d1, r), den = a * e - b * b;
                s             = den > 1e-6f ? std::clamp((b * f - c * e) / den, 0.0f, 1.0f) : 0.0f;
                t             = (b * s + f) / e;
                if (t < 0.0f) {
                    t = 0.0f;
                    s = std::clamp(-c / a, 0.0f, 1.0f);
                } else if (t > 1.0f) {
                    t = 1.0f;
                    s = std::clamp((b - c) / a, 0.0f, 1.0f);
                }
            } else if (a > 1e-6f) {
                s = std::clamp(-Dot(d1, r) / a, 0.0f, 1.0f);
            } else if (e > 1e-6f) {
                t = std::clamp(f / e, 0.0f, 1.0f);
            }
            return Len(p1 + d1 * s - (p2 + d2 * t));
        }
    }

    float BackRest::Find(const Input& in)
    {
        const Feedback& fb = *in.feedback;
        m_away             = 0.0f;
        m_room             = 1e6f;
        m_drop             = 1e6f;
        m_held             = false;
        m_waits            = false;
        m_blocker          = -1;
        const float before = m_allowed, owed = m_short;
        m_allowed          = 0.0f;
        m_short            = 0.0f;
        for (auto& y : m_found) {
            y = {};
        }
        const Vec3 hips = fb.clipPelvis, mid = (fb.clipShoulder[0] + fb.clipShoulder[1]) * 0.5f;
        const Vec3 trunk = mid - hips;
        const float len  = Len(trunk);
        m_why            = Why::kNotOnBack;
        m_hits           = 0;
        m_spread         = 0.0f;
        m_onBack         = false;
        if (len < 10.0f) {
            return 0.0f;
        }
        const Vec3  chest = Cross(trunk * (1.0f / len), fb.clipShoulder[1] - fb.clipShoulder[0]);
        const float level = std::sqrt(trunk.x * trunk.x + trunk.y * trunk.y);
        const float now   = Deg(std::atan2(trunk.z, level));   // the trunk's elevation as the clip has it
        // On its back, not yet sitting up, hips on what it lies on. A clip that rocks the body in and out of that
        // (hips thrown up, a roll to one side) does not turn the rest on and off with every beat: once it lies so, a
        // looser reading keeps it for a second.
        const float up = Len(chest) < 1e-3f ? 0.0f : chest.z / Len(chest), high = hips.z - fb.shift.z;
        bool onBack = true;
        if (up >= 0.5f && now <= 40.0f && high <= 26.0f && level >= len * 0.5f) {
            m_lies = kKeep;
        } else if (m_lies <= 0.0f || up < 0.25f || now > 55.0f || high > 38.0f || level < len * 0.35f) {
            onBack = false;
        }
        // Not on its back: there is no face to rest on, but a trunk that leans over the top of something its hips
        // are let down beside (a partner bent forward over the one on the bed) has the corner to clear all the same.
        if (!onBack && level < len * 0.3f) {
            return 0.0f;   // upright: nothing of it reaches over anything
        }
        const Vec3  back{ trunk.x / level, trunk.y / level, 0.0f };   // level, from the hips toward the head
        const float toHead = Len(fb.clipHead - hips) + 6.0f;          // hips to the top of the head
        // the face behind the head: rays from over the hips, at six heights (the lowest find the head of a low bed; a
        // bed's side may be a rail with air under it: two of them must meet it)
        const Vec3  dir = Norm(fb.body.DirToWorld(back));
        m_behind        = dir;
        m_reach         = toHead;
        m_onBack        = onBack;
        const float range = (toHead + 30.0f) * fb.body.scale;
        float       nearest = 1e9f, farthest = 0.0f;
        int         hits = 0;
        for (float z : { 6.0f, 12.0f, 18.0f, 24.0f, 31.0f, 38.0f }) {
            const auto h = in.world->Cast(fb.body.ToWorld({ hips.x, hips.y, z }), dir, range);
            if (h.hit && Dot(h.normal, dir) < -0.5f) {
                nearest  = (std::min)(nearest, h.dist / fb.body.scale);
                farthest = (std::max)(farthest, h.dist / fb.body.scale);
                ++hits;
            }
        }
        m_hits   = hits;
        m_spread = hits > 0 ? farthest - nearest : 0.0f;
        m_why    = onBack ? Why::kNothing : Why::kNotOnBack;
        const bool face = onBack && hits >= 2 && farthest - nearest <= 12.0f;
        // A corner: the hips are out past the edge of something and lower than they would lie on it, the trunk still
        // over its top (a body let down from a bed onto the floor beside it, or lifted back). The trunk has to pass
        // over the corner, the back's thickness clear of it: flat while the hips are level with the top, steeper as
        // they sink, sitting up against the side once they are down.
        // The raise is asked a little ahead of the sinking (as if the hips were 8 units lower already), and Drop() says
        // how far the hips may still be let down before the back, as it is now, meets the corner. Not ahead while the
        // hips are at the edge and level with the top: such a body lies on the top, and is asked nothing however its
        // clip rocks its hips over the edge and back. The 8 units come in as the hips go out (from 2 units past the
        // edge to 5) or down (over the first 2).
        float overCorner = 0.0f, toSide = 0.0f;
        m_drop           = 1e6f;
        const Vec3 midNow = (fb.shoulder[0] + fb.shoulder[1]) * 0.5f;
        // (what is under the far end of the trunk: the shoulders or the head, whichever reaches farther)
        const float over = (std::max)({ 14.0f, Dot(mid - hips, back), Dot(fb.clipHead - hips, back) });
        if (const auto top = in.world->Cast(fb.body.ToWorld({ hips.x + back.x * over, hips.y + back.y * over, hips.z + 60.0f }), Vec3{ 0, 0, -1 }, 120.0f * fb.body.scale); top.hit) {
            const float topZ = fb.body.ToBody(top.point).z;
            const auto  side = in.world->Cast(fb.body.ToWorld({ hips.x, hips.y, topZ - 4.0f }), dir, (over + 4.0f) * fb.body.scale);
            if (side.hit && Dot(side.normal, dir) < -0.5f) {   // (hips still in over the top: the ray starts inside it and finds no side)
                toSide     = side.dist / fb.body.scale;
                const float ahead = kAhead * std::clamp((std::max)(topZ / 2.0f, (toSide - 2.0f) / 3.0f), 0.0f, 1.0f);
                overCorner        = (std::max)(Deg(std::atan2(topZ + kBack + ahead - hips.z, (std::max)(toSide - 1.0f, 1.0f))), 0.0f);
                const float reach = Dot(midNow - fb.pelvis, back);   // how far toward the thing the trunk goes, as it is posed
                if (reach > toSide - 1.0f) {
                    m_drop = fb.pelvis.z + (midNow.z - fb.pelvis.z) * (toSide - 1.0f) / reach - kBack - topZ;
                }
                if (const float span = Dot(fb.head - fb.pelvis, back); span > toSide - 1.0f) {   // and the head
                    m_drop = (std::min)(m_drop, fb.pelvis.z + (fb.head.z - fb.pelvis.z) * (toSide - 1.0f) / span - kHeadHalf - topZ);
                }
            }
        }
        m_corner = overCorner > 0.0f;
        if (!face && overCorner <= 0.0f) {
            // A body that lies any other way up (on its side, face down) has no move to make at a face its head is
            // carried to, but the scene stops there all the same: Room().
            if (!onBack && hits >= 2 && farthest - nearest <= 12.0f && high <= 26.0f && level >= len * 0.5f) {
                m_toward = dir;
                m_away   = nearest;
                m_room   = nearest - (std::max)({ Dot(midNow - fb.pelvis, back) + kBack, Dot(fb.head - fb.pelvis, back) + kHeadHalf, Dot(fb.shoulder[0] - fb.pelvis, back) + kShoulder,
                                         Dot(fb.shoulder[1] - fb.pelvis, back) + kShoulder });
            }
            return 0.0f;   // nothing there, or nothing like a face
        }
        m_why    = onBack ? Why::kFar : Why::kNotOnBack;
        m_away   = face ? nearest : toSide;
        m_toward = dir;
        // how far the head and the back, as the solver last left them, are from the face
        m_room            = !onBack ? 1e6f : face ? nearest - (std::max)({ Dot(midNow - fb.pelvis, back) + kBack, Dot(fb.head - fb.pelvis, back) + kHeadHalf,
                                              Dot(fb.shoulder[0] - fb.pelvis, back) + kShoulder, Dot(fb.shoulder[1] - fb.pelvis, back) + kShoulder })   // (a body rolled to one side: that shoulder leads)
                                 : toSide - kBack - 1.0f;
        // The upper back lies on the face when the trunk, raised, reaches no farther than the face is away; the head
        // likewise. The steeper of the two, and of what the corner asks.
        const float forBack = face ? (nearest - kBack) / len : 2.0f, forHead = face ? (nearest - kHeadHalf) / toHead : 2.0f;
        const float want    = (std::max)({ forBack < 1.0f ? Deg(std::acos((std::max)(forBack, 0.0f))) : 0.0f, forHead < 1.0f ? Deg(std::acos((std::max)(forHead, 0.0f))) : 0.0f, overCorner });
        float       raise   = (std::min)(want, kMostRaise) - now;
        const float whole   = raise;
        // A partner in the way gives way: its hips move down toward the lap (if they are free to), its trunk rises
        // until chest and head are clear of this body's raised line. The raise is taken back only as far as some
        // partner cannot give way.
        // This body raised: the chest and the head as the clip has them, turned about the hips (a head held forward
        // of the trunk's line stays forward of it).
        struct Raised
        {
            Vec3 hips, low, chest, head, top, front, side;
            // How near a partner's trunk and neck (hips, chest, head) come to this trunk and neck. Joined hips are
            // where they are, in the lap: of such a partner only what is above the waist counts.
            [[nodiscard]] float Gap(const Vec3& h, const Vec3& c, const Vec3& d, bool a_hips) const
            {
                const Vec3 from = a_hips ? h : h + (c - h) * 0.4f;
                return (std::min)({ Between(low, chest, from, c), Between(chest, top, from, c), Between(low, chest, c, d), Between(chest, top, c, d) });
            }
            [[nodiscard]] bool Front(const Vec3& p) const { return Dot(p - hips, front) > 0.0f; }
            // Out of the way is in front of the raised trunk as well as off it: a partner lying forward over the body
            // would else be found "clear" behind its back, between it and the face. Not asked of one beside it, nor
            // (a_front false) of one the clip itself has under this body.
            [[nodiscard]] bool Out(const Vec3& h, const Vec3& c, const Vec3& d, bool a_hips, float a_clear, bool a_frontChest, bool a_frontHead) const
            {
                const auto front = [&](const Vec3& p, bool a_was) { return !a_was || std::fabs(Dot(p - hips, side)) > 14.0f || Front(p); };
                return Gap(h, c, d, a_hips) >= a_clear && front(c, a_frontChest) && front(d, a_frontHead);
            }
        };
        const auto raisedBy = [&](float a_raise) {
            const auto lifted = [&](const Vec3& p) {
                const Vec3  d     = p - hips;
                const float along = Dot(d, back), r = std::sqrt(along * along + d.z * d.z), ang = std::atan2(d.z, along) + Rad(a_raise);
                return hips + (d - back * along - Vec3{ 0, 0, d.z }) + back * (r * std::cos(ang)) + Vec3{ 0, 0, r * std::sin(ang) };
            };
            Raised r;
            r.hips           = hips;
            r.chest          = lifted(mid);
            r.head           = lifted(fb.clipHead);
            r.top            = r.head + Norm(r.head - r.chest) * 6.0f;
            r.low            = hips + (r.chest - hips) * 0.3f;
            const Vec3  up1  = r.chest - hips;
            const float run  = Dot(up1, back), span = (std::max)(std::sqrt(run * run + up1.z * up1.z), 1e-3f);
            r.front          = back * (-up1.z / span) + Vec3{ 0, 0, run / span };
            r.side           = Cross(back, Vec3{ 0, 0, 1 });
            return r;
        };
        const int count = in.partners && onBack ? (std::min)(in.partnerCount, kPartners) : 0;   // (a partner gives way to a body on its back only)
        Yield     give[kPartners];
        const Raised lying = raisedBy(0.0f);
        for (; raise > kLeast; raise -= 4.0f) {
            const Raised body  = raisedBy(raise);
            bool         clear = true;
            for (int i = 0; i < count && clear; ++i) {
                const Partner& pt = in.partners[i];
                const Vec3     ph = fb.body.ToBody(pt.hips), pc = fb.body.ToBody(pt.chest), pd = fb.body.ToBody(pt.head);
                give[i]           = {};
                const bool     fc = lying.Front(pc), fd = lying.Front(pd);   // over this body as the clip has them, not under it
                if (body.Out(ph, pc, pd, pt.hipsFree, kClear, fc, fd)) {
                    continue;   // not in the way
                }
                clear = false;
                // One past the head (kneeling or standing over it) has nowhere to go but the face itself.
                if (!pt.free || Dot(ph - hips, back) > toHead - 8.0f) {
                    break;
                }
                // the partner's trunk, seen from its own hips: which way it leans, how long, how steep
                Vec3 lean = pc - ph;
                lean.z    = 0.0f;
                lean      = Len(lean) > 4.0f ? Norm(lean) : back;   // upright: raised means leaning away from the face
                const auto polar = [&](const Vec3& p, float& r, float& ang) {
                    const Vec3 d = p - ph;
                    r            = std::sqrt(Dot(d, lean) * Dot(d, lean) + d.z * d.z);
                    ang          = std::atan2(d.z, Dot(d, lean));
                };
                float rc, ac, rh, ah;
                polar(pc, rc, ac);
                polar(pd, rh, ah);
                // the least of it: a degree of rising counts as a unit of sliding down
                float least = 1e9f;
                for (float down = 0.0f; down <= (pt.hipsFree ? 48.0f : 0.0f) && down < least; down += 4.0f) {
                    const Vec3 h2 = ph - back * down;   // toward the lap
                    for (float up = 0.0f; up <= kMostGiven && down + up < least; up += 4.0f) {
                        const float u = Rad(up);
                        if (up > 0.0f && Deg(ac + u) > kUpright) {
                            break;   // upright is as far as it goes: nobody is bent over backwards
                        }
                        if (body.Out(h2, h2 + (lean * std::cos(ac + u) + Vec3{ 0, 0, std::sin(ac + u) }) * rc, h2 + (lean * std::cos(ah + u) + Vec3{ 0, 0, std::sin(ah + u) }) * rh, pt.hipsFree,
                                kClear, fc, fd)) {
                            give[i] = { up, Norm(fb.body.DirToWorld(lean * -std::sin(ac) + Vec3{ 0, 0, std::cos(ac) })), fb.body.DirToWorld(back * -down) * fb.body.scale };
                            m_upTo[i] = (std::max)(up, (std::min)(kMostGiven, kUpright - Deg(ac)));
                            least   = down + up;
                            clear   = true;
                            break;
                        }
                    }
                }
            }
            if (clear) {
                break;
            }
            m_held = true;
        }
        for (int i = 0; i < kPartners; ++i) {
            m_found[i] = raise > kLeast ? give[i] : Yield{};
        }
        // What a partner that cannot give way takes off the raise comes back slowly: its clip carries it in and out
        // of the way, and a back that dropped with every beat would dip into the face it has been carried up to.
        m_short = (std::max)(whole > kLeast ? whole - (std::max)(raise, 0.0f) : 0.0f, owed - kSettle * in.dt);
        raise   = (std::min)(raise, whole - m_short);
        if (raise <= kLeast) {
            m_why = whole > kLeast ? Why::kPartner : m_why;
            return 0.0f;
        }
        m_why = Why::kUp;
        // A partner takes its time to give way, and may not get as far as asked (its hips and its spine have their
        // limits): the back goes up no further than the partners, as they are posed now, let it. It follows them up,
        // a step at a time from where it is, so it never passes through one. Where they are is taken evened out over
        // the beat of their clip, and once up the back comes down again only for a partner that is nearer still: one
        // that moves with its clip does not set the back bobbing against the face.
        // (The trunk does not rise stiff as reckoned: the spine bends and the head nods. How far the chest and the
        // head, as the solver last left them, are from the reckoning is carried over to the raise being tried.)
        const Vec3   rose    = midNow - fb.pelvis;
        const Raised asIs    = raisedBy(Deg(std::atan2(rose.z, Dot(rose, back))) - now);
        const Vec3   offChest = midNow - asIs.chest, offHead = fb.head - asIs.head;
        int          who      = -1;
        const auto   gapAt    = [&](float a_raise) {
            Raised body = raisedBy(a_raise);
            body.chest  = body.chest + offChest;
            body.head   = body.head + offHead;
            body.top    = body.head + Norm(body.head - body.chest) * 6.0f;
            float        d    = 1e9f;
            for (int i = 0; i < count; ++i) {
                if (in.partners[i].posed && m_seenOn[i]) {
                    const float mine = body.Gap(m_seen[i][0], m_seen[i][1], m_seen[i][2], in.partners[i].hipsFree);
                    if (mine < d) {
                        d   = mine;
                        who = i;
                    }
                }
            }
            return d;
        };
        float r = (std::min)(before, raise), d = gapAt(r);
        if (d < kTouch) {
            for (float lower; r > 0.0f && d < kTouch && (lower = gapAt((std::max)(r - 2.0f, 0.0f))) > d; d = lower) {
                r = (std::max)(r - 2.0f, 0.0f);
            }
        } else {
            for (float next, higher; r < raise && ((higher = gapAt(next = (std::min)(r + 2.0f, raise))) >= kNear || higher >= d - 0.01f); d = higher) {
                r = next;
            }
        }
        m_allowed = r;
        m_waits   = r < raise - 1.0f;
        if (m_waits) {   // who it is waiting for
            gapAt((std::min)(r + 2.0f, raise));
            m_blocker = who;
        }
        return r;
    }

    void BackRest::GiveWay(const Yield& a_yield, const Feedback& fb, Command& a_cmd)
    {
        const bool shift = Len(a_yield.shift) > 0.5f;
        if (a_yield.raise > 0.5f && a_cmd.raiseGoal && !a_cmd.shoulderGoal) {
            a_cmd.raise = (std::max)(a_cmd.raise, a_yield.raise);   // it rises for a corner of its own already: the more of the two
        }
        const bool raise = a_yield.raise > 0.5f && !a_cmd.shoulderGoal && !a_cmd.raiseGoal;
        if (!raise && !shift) {
            return;
        }
        a_cmd.active = true;
        if (raise) {
            a_cmd.limits    = { fb.posture.raiseRoom, fb.posture.foldRoom, fb.posture.spineFlex };
            a_cmd.raiseGoal = true;
            a_cmd.raise     = a_yield.raise;
            a_cmd.raiseDir  = a_yield.toward;
        }
        if (shift) {
            a_cmd.shift = a_cmd.shift + fb.body.DirToBody(a_yield.shift) * (1.0f / fb.body.scale);
        }
    }

    void BackRest::Update(const Input& in, Command& a_cmd)
    {
        if (!in.feedback || in.feedback->frames == 0 || !in.world) {
            Reset();
            return;
        }
        if (a_cmd.shoulderGoal || a_cmd.hand[0].drive || a_cmd.hand[1].drive) {
            m_raise = m_asked = m_steady = m_neck = 0.0f;   // the brain has the body
            m_why   = Why::kNotLooked;
            m_was   = false;
            for (auto& y : m_yield) {
                y = {};
            }
            return;
        }
        // where the partners are posed, in this body's frame (which goes with the scene), evened out
        for (int i = 0; i < kPartners; ++i) {
            if (!in.partners || i >= in.partnerCount || !in.partners[i].posed) {
                m_seenOn[i] = false;
                continue;
            }
            const Vec3  at[3] = { in.feedback->body.ToBody(in.partners[i].nowHips), in.feedback->body.ToBody(in.partners[i].nowChest), in.feedback->body.ToBody(in.partners[i].nowHead) };
            const bool  jump  = !m_seenOn[i] || Len(at[0] - m_seen[i][0]) > 40.0f;
            const float k     = jump ? 1.0f : 1.0f - std::exp(-in.dt / kEven);
            for (int j = 0; j < 3; ++j) {
                m_seen[i][j] = m_seen[i][j] + (at[j] - m_seen[i][j]) * k;
            }
            m_seenOn[i] = true;
        }
        m_look -= in.dt;
        m_lies -= in.dt;
        m_gone += in.dt;
        if (m_look <= 0.0f) {
            // A face that was leant on and is not found is kept for a moment: behind bars the rays pass between them
            // as the clip rocks the body, and the back went down and up again with every beat (the log of the second
            // game test of 0.1.23: twelve times in nine seconds, the gaps a tenth to a quarter of a second).
            const float found = Find(in);
            if (found > 0.5f) {
                m_asked = found;
                m_gone  = 0.0f;
            } else if (!(m_asked > 0.5f && m_steady >= kSteady && m_gone < kKeepFace)) {
                m_asked = 0.0f;
            }
            m_look = m_away > 0.0f || m_asked > 0.5f ? 0.0f : kLookEvery;
        }
        m_raise  = m_asked;
        m_steady = m_asked > 0.5f ? m_steady + in.dt : 0.0f;
        // only the room to the face is of use; or the face has not been there long enough to lean on (a corner the
        // body is let down beside is cleared at once: the back may not wait a quarter of a second for that)
        if (in.trunkHeld || (m_steady < kSteady && !m_corner)) {
            m_why   = m_why == Why::kUp ? (in.trunkHeld ? Why::kJoined : Why::kMoment) : m_why;
            m_raise = m_allowed = m_short = 0.0f;
            m_held = m_waits = false;
            for (auto& y : m_found) {
                y = {};
            }
        }
        // What is asked of a partner rises at once and falls slowly: its clip carries it in and out of the way with
        // every beat of the loop, and it should not bob with that.
        for (int i = 0; i < kPartners; ++i) {
            Yield& y = m_yield[i];
            Yield  f = m_found[i];
            // The reckoning above is of stiff trunks; the bodies bend. While the back still waits for this partner,
            // a little more is asked of it, for as long as it has more to give.
            const bool more = m_waits && m_blocker == i && Len(f.toward) > 0.5f;
            m_more[i]       = std::clamp(m_more[i] + (more ? kNudge : -kSettle) * in.dt, 0.0f, kMore);
            if (Len(f.toward) > 0.5f) {
                f.raise = (std::min)(f.raise + m_more[i], (std::max)(f.raise, m_upTo[i]));
            }
            const float fall = kSettle * in.dt, was = Len(y.shift), is = Len(f.shift);
            if (f.raise >= y.raise - fall) {
                y.raise  = f.raise;
                y.toward = f.raise > 0.5f ? f.toward : y.toward;
            } else {
                y.raise -= fall;
            }
            y.shift = is >= was - fall * in.feedback->body.scale ? f.shift : y.shift * ((was - fall * in.feedback->body.scale) / was);
        }
        m_neck = 0.0f;
        if (m_raise <= 0.5f) {
            m_was = false;
            return;
        }
        if (!m_was) {   // the room the hips and the spine have, read once as the raise begins
            m_was    = true;
            m_limits = { in.feedback->posture.raiseRoom, in.feedback->posture.foldRoom + (m_onBack ? kLumbar : 0.0f), in.feedback->posture.spineFlex };
            ++m_seq;
        }
        a_cmd.active    = true;
        a_cmd.limits    = m_limits;
        a_cmd.tableSeq  = m_seq;
        a_cmd.raiseGoal = true;
        a_cmd.raise     = m_raise;
        // A body whose knees are drawn up over it has little left to fold: asked for 45 degrees, its trunk gave 12, and its
        // head lay as flat as before. What the trunk cannot give the head does, chin toward the chest; and it goes up with
        // the trunk (the solver holds a head back by a share of the pitch, which is for a body on its hands).
        if (m_onBack) {
            const Feedback& fb   = *in.feedback;
            const Vec3      mid  = (fb.clipShoulder[0] + fb.clipShoulder[1]) * 0.5f;
            const Vec3      line = Norm(mid - fb.clipPelvis), side = Norm(fb.clipShoulder[1] - fb.clipShoulder[0]), chest = Norm(Cross(line, side)), up = fb.clipHead - mid;
            const float     bent = Deg(std::atan2(Dot(up, chest), Dot(up, line)));   // the clip's own: how far the head is forward of the trunk's line
            const float     can  = (std::min)(m_raise, m_limits.foldRoom + (std::max)(0.0f, K::kMaxFold - m_limits.spineFlex));
            m_neck               = std::clamp(0.45f * can + 0.8f * (m_raise - can), 0.0f, (std::max)(kNeckMost - (std::max)(bent, 0.0f), 0.0f));
            a_cmd.tuck           = m_neck;
        }
    }
}
