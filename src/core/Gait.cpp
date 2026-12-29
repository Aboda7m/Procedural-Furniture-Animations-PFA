#include "core/Gait.h"

namespace PFA::Core
{
    namespace
    {
        constexpr float kStrideFoot = 11.0f, kStrideKnee = 7.0f;   // the body goes this far past a planted foot / knee before it steps
        constexpr float kLiftFoot = 5.0f, kLiftKnee = 1.5f;
        constexpr float kKneeDown = 10.0f, kFootDown = 22.0f;      // a knee / an ankle below this height stands on the ground
        constexpr float kSettled = 1.5f;
        constexpr float kStepUpMost = 40.0f, kStepDownMost = 50.0f;   // ground farther than this from the actor's own is not stepped onto
        constexpr float kShuffleStride = 2.0f;                        // a knee that cannot step this far is not stepped: it glides
        constexpr float kPaceDrag = 20.0f;                            // a body pulled along the ground goes no faster
        constexpr float kAvoid = 11.0f;                               // a drawn-up knee keeps this far from a partner's hips, chest and head
        constexpr float kPushBend = 0.6f, kStridePush = 6.0f, kLiftPush = 3.0f;   // a heel is drawn up to this share of the leg's length from the hip
        constexpr float kPaceWalk = 60.0f, kPaceKnees = 33.0f, kPaceLying = 15.0f; // units a second a body can keep up with
        constexpr float kRiseTo = 0.9f;                               // a risen thigh comes down to its knee over this share of its length
        constexpr float kOffTop = 10.0f;                              // ground this far below the body's own is not what it is on
        constexpr float kReach = 0.985f, kBentMost = 0.72f;           // a leg stands on ground this share of its length from the hip at most; at least (deeper, the knee goes into what it left)
        constexpr float kHeelMost = 4.5f, kBall = 9.0f;               // units a raised heel adds to the reach; from the ankle to the ball of the foot
        constexpr float kSitBend = 0.8f, kSitNear = 10.0f;            // a leg hung over the edge by a body that lies on the thing: foot this share of the leg's length from the hip; hips within this of the edge
        constexpr float kStraight = 0.995f, kSqueezed = 0.975f;       // a leg that goes out over the corner is this straight (a knee that bends sags into the corner: 3 units at 0.995, 7 at 0.975)
        constexpr float kOverCorner = 6.0f;                           // a leg that goes out over the corner of the thing passes this far above it
        constexpr float kThighRoom = 5.0f;                            // a hip this far out past the side of what the body is on: its thigh hangs clear of it
        constexpr float kPlantedStill = 12.0f;                        // a foot stood down stays on its spot while the hips go this far with the clip
        constexpr float kToeRoom = 9.0f;                              // an ankle stands this far out from the side of what the knee left: the toes point at it
        constexpr float kLook = 40.0f, kLookStep = 4.0f;              // an edge is looked for this far ahead
        // ... and, from a point that is already off, this far back. (12 until 0.1.25: a head that a new stage had
        // laid 12 to 16 units past a bed's end was held and let go by turns, and from 17 on the body was free to
        // be carried on over the floor at the bed's height.)
        constexpr float kLookBack = 48.0f, kLedge = 8.0f;
        constexpr float kSlit = 18.0f;                                // a gap in the ground narrower than this is not an edge (the planks of a bridge, a grate)
        constexpr float kOutrun = 2.0f, kOutrunOff = 1.6f;            // carried this many times faster than a lying body's own pace, its heels and hands are left to the clip
        constexpr float kFlipped = 0.35f, kFlippedOff = 0.2f;         // a leg whose foot is this share of its length toward the head from its hip is folded back over the body
        constexpr float kStrideHand = 8.0f, kLiftHand = 2.5f, kHandDown = 9.0f;   // a hand that lies on the ground walks: stride, lift; a wrist below this height lies on it
        constexpr float kHandStill = 8.0f, kHandStillOn = 16.0f;      // ... and it lies there: the clip moves it no faster than this (units a second; once it walks, this)
        constexpr float kHandCalm = 0.4f, kHandWait = 1.0f;           // ... for this long before it walks; a hand the clip took up is left alone this long
        constexpr float kArmNear = 0.47f, kArmFar = 0.94f;            // a walking hand stays between these shares of the arm's length from the shoulder (nearer, the elbow would flip; farther, the arm is straight)
        constexpr float kArmLandNear = 0.52f, kArmLandFar = 0.9f;     // ... and lands between these
        constexpr float kSwayMost = 3.0f, kSwayEvery = 14.0f;         // the back works from side to side: degrees; with no hand free, once every so many units
        constexpr float kPaceRun = 140.0f, kHurryKnees = 1.5f, kHurryLying = 1.4f;   // hurried along: on its feet a body keeps up with this; knees and heels take that much more
        constexpr float kStrideRun = 2.0f;                            // ... and a foot's stride may be this many times a walking one
    }

    void Gait::Reset()
    {
        m_leg[0] = m_leg[1] = {};
        m_next   = 0;
        m_still  = 0.0f;
        m_pace   = 0.0f;
        m_drag   = 0.0f;
        m_weak   = false;
        m_shift  = {};
        m_room   = 1e6f;
        m_probe  = 0.0f;
        m_rests  = false;
        m_toward = {};
        m_face[0] = m_face[1] = {};
        m_arm[0] = m_arm[1] = {};
        m_nextArm = 0;
        m_sway    = 0.0f;
        m_gone    = 0.0f;
        m_flipped[0] = m_flipped[1] = false;
        m_lies[0] = m_lies[1] = {};
        m_legless = 0.0f;
        m_outrun  = false;
        m_roomOf  = "";
    }

    void Gait::Upper(Command& a_cmd) const
    {
        bool any = false;
        for (int s = 0; s < 2; ++s) {
            if (m_arm[s].mode != Mode::kOff && !a_cmd.hand[s].drive) {
                a_cmd.hand[s]        = {};
                a_cmd.hand[s].drive  = true;
                a_cmd.hand[s].target = m_arm[s].at;
                a_cmd.hand[s].pole   = m_arm[s].pole;
                any                  = true;
            }
        }
        if (any || std::fabs(m_sway) > 0.01f) {
            a_cmd.active = true;   // (the arms are written by the driver's weight)
            if (!a_cmd.shoulderGoal) {
                a_cmd.yaw += m_sway;
            }
        }
    }

    bool Gait::LowestGround(float& a_z) const
    {
        bool any = false;
        for (const auto& leg : m_leg) {
            if (leg.usable && leg.groundAge < 1.0f) {
                a_z = any ? (std::min)(a_z, leg.ground) : leg.ground;
                any = true;
            }
        }
        return any;
    }

    void Gait::Update(const Input& in, LegCommand a_out[2])
    {
        a_out[0] = a_out[1] = {};
        if (!in.feedback || in.feedback->frames == 0) {
            Reset();
            return;
        }
        const Feedback& fb    = *in.feedback;
        const float     scale = fb.body.scale;
        m_still               = in.travelling ? 0.0f : m_still + in.dt;
        Vec3 dir{ in.velocity.x, in.velocity.y, 0.0f };
        const float speed = Len(dir);
        // Carried faster than a lying body's heels and hands can go, in a scene that runs: they are left to the clip.
        // (Only when hurried: at a walk a lying body pulled along by a partner on its feet steps as it did before.)
        m_outrun = in.hurry && speed > (m_outrun ? kOutrunOff : kOutrun) * kPaceLying * kHurryLying * scale;
        dir               = speed > 1.0f ? dir * (1.0f / speed) : Vec3{};

        // the ground under a spot: a ray down from above knee height. Ground too far above or below the actor's own is
        // a wall or a pit, not somewhere to put a foot: the actor's own level is used instead.
        const auto groundAt = [&](const Vec3& p) {
            if (!in.world) {
                return in.baseZ;
            }
            const float top = kStepUpMost * scale + 5.0f * scale;
            const auto  h   = in.world->Cast({ p.x, p.y, in.baseZ + top }, Vec3{ 0, 0, -1 }, top + kStepDownMost * scale);
            return h.hit && h.point.z - in.baseZ < kStepUpMost * scale ? h.point.z : in.baseZ;
        };

        // The ground under a spot whatever its height (the floor beyond the edge of a bed or a table top); a pit when
        // there is none within 140 units.
        const bool edges = in.edges && in.world;
        const auto below = [&](const Vec3& p) {
            const float top = 20.0f * scale;
            const auto  h   = in.world->Cast({ p.x, p.y, in.baseZ + top }, Vec3{ 0, 0, -1 }, top + 140.0f * scale);
            return h.hit ? h.point.z : -1e9f;
        };
        // The side of the thing the body is on: the nearest upright face around a point that is out over its edge, a
        // little under the top. Looked for again every half second.
        const auto findFace = [&](int s, const Vec3& from) {
            if (m_face[s].known && m_face[s].age <= 0.5f) {
                return;
            }
            Face  face;
            float nearest = 1e9f;
            for (int i = 0; i < 8; ++i) {
                const float a = static_cast<float>(i) * kPi / 4.0f;
                const auto  h = in.world->Cast({ from.x, from.y, in.baseZ - 6.0f * scale }, Vec3{ std::cos(a), std::sin(a), 0.0f }, 60.0f * scale);
                if (h.hit && std::fabs(h.normal.z) < 0.5f && h.dist < nearest) {
                    nearest = h.dist;
                    face    = { true, 0.0f, h.point, Norm(Vec3{ h.normal.x, h.normal.y, 0.0f }) };
                }
            }
            if (face.known || !m_face[s].known) {
                m_face[s] = face;
            }
            m_face[s].age = 0.0f;
        };
        // An ankle is kept out from the side of what its knee left.
        const auto clearOfFace = [&](int s, Vec3 p) {
            if (m_face[s].known) {
                const float out = Dot(p - m_face[s].at, m_face[s].out);
                if (out < kToeRoom * scale) {
                    p = p + m_face[s].out * (kToeRoom * scale - out);
                }
            }
            return p;
        };

        // The clip's own hips, knees and ankles: the feedback has them where the body is now, the hips' shift included.
        const Vec3 sh = fb.shift;
        const Vec3 hip0[2] = { fb.hip[0] - sh, fb.hip[1] - sh }, knee0[2] = { fb.knee[0] - sh, fb.knee[1] - sh }, foot0[2] = { fb.foot[0] - sh, fb.foot[1] - sh };
        // How the body is held. Lying: the trunk is nearer level than upright, unless it is a body on its knees bent
        // forward. On its back: the chest faces up.
        Vec3 trunk = (fb.clipShoulder[0] + fb.clipShoulder[1]) * 0.5f - fb.clipPelvis;
        trunk      = Len(trunk) > 1e-3f ? Norm(trunk) : Vec3{ 0, 0, 1 };
        const Vec3 chest = Cross(trunk, fb.clipShoulder[1] - fb.clipShoulder[0]);
        const bool lying = trunk.z < 0.5f && !(knee0[0].z < kKneeDown && knee0[1].z < kKneeDown && fb.clipPelvis.z - sh.z > 20.0f);
        const bool onBack = lying && Len(chest) > 1e-3f && chest.z / Len(chest) > 0.5f;

        Vec3  natural[2], grounded[2];
        bool  usable[2], knee[2], push[2], down[2] = { false, false }, inAir[2] = { false, false }, kneels[2] = { false, false };
        float height[2], room[2], kneeStride[2];
        bool  capable[2], weak[2], left[2];   // a knee that could step; one that only shuffles; one left behind by a faster scene
        Vec3  footStart[2];
        for (int s = 0; s < 2; ++s) {
            Leg& leg   = m_leg[s];
            // What this leg stands on, if anything.
            //   knee  the thigh comes down to it from a hip above, on a body that is not lying. How far it can step is
            //         what the thigh has room for: the stretch of travel over which the knee keeps its spot within 3
            //         units of its height. A thigh nearly level has none (the knee is pinned a thigh's length from
            //         the hip) and is left to the clip, unless the body may rise onto its knees.
            //   foot  the shin rises from it (not the heel of a leg lying flat).
            //   push  a leg lying flat on a body on its back: the heel is drawn up toward the hips, planted, and the
            //         leg straightens as the body goes on.
            // A leg already stepping keeps its kind through small changes of the clip.
            const bool  on     = leg.mode != Mode::kOff;
            const float thigh = Len(knee0[s] - hip0[s]), shin = Len(foot0[s] - knee0[s]);
            const float under0 = std::clamp(hip0[s].z - knee0[s].z, 0.0f, thigh);   // the knee under the hip, by height
            const float under  = std::clamp(under0 + sh.z, 0.0f, thigh * 0.999f);   // ... with the hips where they are now
            const float lo = (std::max)(under - 3.0f, 0.0f), hi = (std::min)(under + 3.0f, thigh);
            room[s]            = std::sqrt((std::max)(thigh * thigh - lo * lo, 0.0f)) - std::sqrt((std::max)(thigh * thigh - hi * hi, 0.0f));
            // How far the hips can go past a knee that stays on its spot depends on which way they go. The knee must
            // stay between two distances from under the hip (those the height allows). Straight along the thigh
            // that is a short stretch; across it (knees spread wide, or a step to the side) a long one.
            {
                const float rMax = std::sqrt((std::max)(thigh * thigh - lo * lo, 0.0f)), rMin = std::sqrt((std::max)(thigh * thigh - hi * hi, 0.0f));
                Vec3 k    = knee0[s] - hip0[s];
                k.z       = 0.0f;
                const float a = std::sqrt((std::max)(thigh * thigh - under * under, 0.0f));
                k         = Len(k) > 1e-3f ? Norm(k) * a : Vec3{ 0, a, 0 };
                float along = room[s] * 0.35f;
                if (speed > 1.0f) {
                    const Vec3  d  = fb.body.DirToBody(dir);
                    const float kd = Dot(k, d), across2 = (std::max)(a * a - kd * kd, 0.0f);
                    const float reach = std::sqrt((std::max)(rMax * rMax - across2, 0.0f));
                    float       back = kd - reach, front = kd + reach;   // the hips may be from here to here past the spot
                    if (across2 < rMin * rMin) {
                        const float in = std::sqrt(rMin * rMin - across2);
                        if (kd > 0.0f) {
                            front = (std::min)(front, kd - in);
                        } else {
                            back = (std::max)(back, kd + in);
                        }
                    }
                    along      = 0.7f * (std::min)((std::max)(front, 0.0f), (std::max)(-back, 0.0f) / 0.8f);   // it lands 0.8 of a stride ahead
                    leg.stride = along;
                } else if (on && leg.knee && leg.stride > 0.0f) {
                    along = leg.stride;
                }
                kneeStride[s] = std::clamp(along, 0.0f, kStrideKnee);
            }
            Vec3 along         = foot0[s] - hip0[s];
            along.z            = 0.0f;
            const float reach  = Len(along);
            // A leg folded back over the body (its foot on the head's side of its hip: legs over the head, a pretzel)
            // is nothing to stand or to push on, whatever of it touches the ground.
            {
                Vec3 toHead = trunk;
                toHead.z    = 0.0f;
                const float share = lying && Len(toHead) > 0.3f ? Dot(along, Norm(toHead)) / (thigh + shin) : 0.0f;
                m_flipped[s]      = share > (m_flipped[s] ? kFlippedOff : kFlipped);
            }
            const bool flipped = m_flipped[s];
            const bool wasFoot = on && !leg.knee && !leg.push;
            const bool footNow = !flipped && !(lying && m_outrun) && foot0[s].z < (wasFoot ? 25.0f : kFootDown) && knee0[s].z - foot0[s].z > (wasFoot ? 5.0f : 8.0f);
            // A knee that can only take very short steps is weak: it shuffles when the scene goes at its own pace, and
            // is left to the clip (it glides) when something faster carries the scene, a walking partner for one.
            const float kneePace = (std::min)(kPaceKnees, kPaceKnees * kneeStride[s] / 6.0f);
            const bool  keepsUp  = speed <= 1.0f || kneePace * scale >= (on && leg.knee ? 0.45f : 0.6f) * speed;
            capable[s]           = !lying && knee0[s].z < (on && leg.knee ? 13.0f : kKneeDown) && under0 > (on && leg.knee ? 4.0f : 6.0f) &&
                                   (kneeStride[s] > 0.8f || in.mayRise);
            weak[s]              = capable[s] && kneeStride[s] < kShuffleStride && !in.mayRise;
            left[s]              = capable[s] && !keepsUp && !in.mayRise;
            const bool kneeNow   = capable[s] && !left[s];
            knee[s]            = kneeNow && !(wasFoot && footNow);
            // A leg stretched out along the ground is a push leg even when its shin rises a little from the heel: kept
            // as a foot it could stay on its spot for a few units only before the leg ran out of length.
            const bool wasPush = on && leg.push;
            push[s]            = !knee[s] && !flipped && !m_outrun && onBack && hip0[s].z < (wasPush ? 30.0f : 24.0f) && foot0[s].z < (wasPush ? 24.0f : 16.0f) &&
                                 std::fabs(knee0[s].z - hip0[s].z) < (wasPush ? 20.0f : 14.0f) && reach > (thigh + shin) * (wasPush ? 0.4f : footNow ? 0.82f : 0.7f);
            Vec3 spot          = fb.foot[s];
            if (push[s]) {
                // not when the drawn-up knee would rise into a partner
                const Vec3  heel = hip0[s] + along * (kPushBend * (thigh + shin) / reach) + Vec3{ 0, 0, (std::min)(foot0[s].z, 6.0f) - hip0[s].z };
                const Vec3  mid  = (hip0[s] + heel) * 0.5f;
                const float half = Len(heel - hip0[s]) * 0.5f;
                const Vec3  apex = mid + Vec3{ 0, 0, std::sqrt((std::max)(thigh * thigh - half * half, 0.0f)) };
                const Vec3  from = hip0[s] + (apex - hip0[s]) * 0.75f, to = apex + (heel - apex) * 0.5f;   // the knee and what is next to it
                const auto  apart = [](const Vec3& p, const Vec3& a, const Vec3& b) {   // a point from a stretch of leg
                    const Vec3  ab = b - a;
                    const float t  = std::clamp(Dot(p - a, ab) / (std::max)(Dot(ab, ab), 1e-4f), 0.0f, 1.0f);
                    return Len(p - (a + ab * t));
                };
                for (int i = 0; i < in.otherCount && in.others; ++i) {
                    const Vec3 p = fb.body.ToBody(in.others[i]);
                    if ((std::min)(apart(p, from, apex), apart(p, apex, to)) < (wasPush ? kAvoid * 0.7f : kAvoid)) {
                        push[s] = false;
                        break;
                    }
                }
            }
            usable[s]          = knee[s] || footNow || push[s];
            if (knee[s]) {
                // under the hips as they are now, as far out as the thigh reaches down to the ground the clip's knee is on
                Vec3 out  = knee0[s] - hip0[s];
                out.z     = 0.0f;
                out       = Len(out) > 1e-3f ? Norm(out) : Vec3{ 0, 1, 0 };
                spot      = fb.hip[s] + out * std::sqrt((std::max)(thigh * thigh - under * under, 0.0f));
                spot.z    = knee0[s].z;
            } else if (push[s]) {
                spot   = hip0[s] + along * (kPushBend * (thigh + shin) / reach);
                spot.z = (std::min)(foot0[s].z, 6.0f);
            }
            footStart[s] = fb.body.ToWorld(fb.foot[s]);
            natural[s]   = fb.body.ToWorld(spot);
            height[s]  = natural[s].z - in.baseZ;   // how high the clip holds it above the ground it stands on
            // A kneeling leg at the edge of what the body is on (a bed, a table top) gets off it, when there is ground
            // below within the leg's reach.
            //   The hip is out over the edge (a body that backs to it upright has its knees well in on the top then):
            //   the foot stands on the ground below, under the hip and clear of the side of the thing; the heel comes
            //   up if the ground is a little too far; not if it is so near that the knee would be driven back into
            //   the thing.
            //   The knee is over the edge and the hip is not yet (a body leaning forward over its partner has its
            //   knees behind its hips): the leg goes out straight over the corner toward the ground, as legs do that
            //   slide off a bed, and stands once the hips are near enough the edge for the foot to arrive.
            // One leg at a time. The knee and the toes point the way the hips face.
            const bool  wasDown = on && leg.down && !leg.sit, wasSat = on && leg.down && leg.sit;
            const float legLen  = (thigh + shin) * scale;
            const Vec3  hipW    = fb.body.ToWorld(fb.hip[s]);
            Vec3        facing  = hip0[1] - hip0[0];   // body frame: the way the hips face
            facing.z            = 0.0f;
            facing              = Cross(Vec3{ 0, 0, 1 }, facing);
            facing              = Len(facing) > 1e-3f ? Norm(facing) : Vec3{ 0, 1, 0 };
            const Vec3  faceW   = Norm(fb.body.DirToWorld(facing));
            m_face[s].age += in.dt;
            // (a leg that has got off stays so through what the clip does: knees a little higher, the trunk a little lower)
            // (a body bent level over its knees, hips up, kneels too)
            kneels[s] = !push[s] && (wasDown ? knee0[s].z < 18.0f && under0 > 2.0f : (!lying || fb.clipPelvis.z - sh.z > 20.0f) && knee0[s].z < 13.0f && under0 > 4.0f);
            if (edges && kneels[s]) {
                const Vec3  kneeW  = fb.body.ToWorld(fb.knee[s]);
                const float offBy  = (wasDown ? 4.0f : kOffTop) * scale;
                const bool  hipOff = below(hipW) < in.baseZ - offBy, kneeOff = below(kneeW) < in.baseZ - offBy;
                if (hipOff || kneeOff) {
                    findFace(s, hipOff ? hipW : kneeW);
                    // how far out past the side the hip is (negative: still in over the top); no side found: a top on legs
                    const float out = m_face[s].known ? Dot(hipW - m_face[s].at, m_face[s].out) : hipOff ? 1e6f : -1e6f;
                    Vec3        stand;
                    float       floor = -1e9f, heel = 0.0f;
                    bool        fits = false, reaches = false, straight = false;
                    if (out >= (wasDown ? 2.0f : kThighRoom) * scale) {
                        stand = clearOfFace(s, hipW);
                        floor = below(stand);
                        if (floor > -1e8f && floor < in.baseZ - 4.0f * scale) {
                            stand.z    = floor + K::kAnkle * scale;
                            // A bent knee points the way the hips face: toward the thing, for a body that faces it. The
                            // foot stands farther out, as far as it takes for the knee to hang clear of the side.
                            if (m_face[s].known && Dot(faceW, m_face[s].out) < -0.2f) {
                                const float l1 = thigh * scale, l2 = shin * scale;
                                for (int i = 0; i < 12; ++i) {
                                    const Vec3  line = stand - hipW;
                                    const float d    = (std::min)(Len(line), (l1 + l2) * 0.999f);
                                    const float x    = (l1 * l1 - l2 * l2 + d * d) / (2.0f * d);
                                    Vec3        bend = faceW - Norm(line) * Dot(faceW, Norm(line));
                                    bend             = Len(bend) > 1e-3f ? Norm(bend) : Vec3{};
                                    const Vec3  kn   = hipW + Norm(line) * x + bend * std::sqrt((std::max)(l1 * l1 - x * x, 0.0f));
                                    if (Dot(kn - m_face[s].at, m_face[s].out) >= kThighRoom * scale || Len(line) >= kReach * legLen) {
                                        break;
                                    }
                                    stand = stand + m_face[s].out * (2.0f * scale);
                                }
                            }
                            float need = Len(hipW - stand);
                            if (need > kReach * legLen && need - kReach * legLen <= kHeelMost * scale) {
                                const float lift = need - kReach * legLen;
                                heel             = (std::min)(Deg(std::asin(std::clamp(lift / (kBall * scale), 0.0f, 1.0f))) * 1.3f, 55.0f);
                                stand.z += lift;
                                need = Len(hipW - stand);
                            }
                            // (once down it stays down through what the clip does to the hips: the foot does what it can)
                            fits = wasDown || (need <= kReach * legLen + 0.5f * scale && hipW.z - (floor + K::kAnkle * scale) >= kBentMost * legLen);
                        }
                    } else if (kneeOff && m_face[s].known) {
                        const Vec3  o     = m_face[s].out;
                        const float clear = in.baseZ + kOverCorner * scale, high = hipW.z - clear;
                        floor             = below(hipW + o * (kToeRoom * scale - out));
                        if (high > 1.0f * scale && floor > -1e8f && floor < in.baseZ - 4.0f * scale) {
                            // where the line from the hip over the corner comes down to an ankle's height
                            const float ankleZ = floor + K::kAnkle * scale;
                            const float lands  = 2.0f * scale + (2.0f * scale - out) * (clear - ankleZ) / high;
                            // ... and no nearer than a straight leg puts it: a bent knee would sag into the corner
                            const float drop   = hipW.z - ankleZ, most = kStraight * legLen;
                            const float full   = drop < most ? out + std::sqrt(most * most - drop * drop) : 0.0f;
                            stand              = hipW + o * ((std::max)({ kToeRoom * scale, lands, full }) - out);
                            stand.z            = ankleZ;
                            fits               = true;
                            straight           = true;
                            if (Len(hipW - stand) > (kStraight + 0.002f) * legLen) {
                                // not there yet: straight out over the corner as far as the leg goes, toes down
                                Vec3 corner = hipW + o * (2.0f * scale - out);
                                corner.z    = clear;
                                stand       = hipW + Norm(corner - hipW) * (kStraight * legLen);
                                reaches     = true;
                                heel        = 25.0f;
                            }
                        }
                    }
                    if (fits && (wasDown || !(m_leg[1 - s].down && m_leg[1 - s].mode == Mode::kSwing))) {
                        down[s]    = true;
                        inAir[s]   = reaches;
                        knee[s]    = false;
                        usable[s]  = true;
                        capable[s] = weak[s] = left[s] = false;
                        natural[s] = stand;
                        height[s]  = reaches ? 0.0f : stand.z - floor;
                        leg.ground = reaches ? stand.z : floor;
                        leg.groundAge = 0.0f;
                        leg.heel   = heel;
                        leg.reach  = reaches;
                        leg.straight = straight;
                        leg.sit    = false;
                        leg.pole   = facing;
                        leg.toes   = facing;
                    }
                }
            } else if (edges && !knee[s] && (footNow || push[s]) && fb.clipPelvis.z - sh.z < 24.0f) {
                // A leg that stands on its foot, or pushes with its heel, on a body that lies or sits on the thing, the
                // foot come out over the edge: once the hips are near the edge it hangs over it as legs do on the side
                // of a bed: the thigh out over the corner, the shin down, the foot on the ground below. Until then it
                // is the clip's own leg.
                const Vec3 footW = natural[s];
                if (below(footW) < in.baseZ - (wasSat ? 4.0f : kOffTop) * scale) {
                    findFace(s, footW);
                    usable[s] = false;
                    push[s]   = false;
                    if (m_face[s].known) {
                        const Vec3  o     = m_face[s].out;
                        const float out   = Dot(hipW - m_face[s].at, o), floor = below(hipW + o * ((std::max)(kToeRoom * scale, 20.0f * scale) - (std::min)(out, 0.0f)));
                        const float ankleZ = floor + K::kAnkle * scale, drop = hipW.z - ankleZ, sat = kSitBend * legLen;
                        if (out >= -(wasSat ? kSitNear + 4.0f : kSitNear) * scale && floor > -1e8f && floor < in.baseZ - 4.0f * scale && drop < kReach * legLen &&
                            (wasSat || !(m_leg[1 - s].down && m_leg[1 - s].mode == Mode::kSwing))) {
                            const float span = std::sqrt((std::max)((drop < sat ? sat * sat : kReach * legLen * kReach * legLen * 0.97f) - drop * drop, 0.0f));
                            Vec3 stand       = hipW + o * (std::max)(span, kToeRoom * scale - out);
                            stand.z          = ankleZ;
                            down[s]    = true;
                            usable[s]  = true;
                            natural[s] = stand;
                            height[s]  = stand.z - floor;
                            leg.ground = floor;
                            leg.groundAge = 0.0f;
                            leg.heel   = 0.0f;
                            leg.reach  = false;
                            leg.straight = false;
                            leg.sit    = true;
                            leg.pole   = { 0, 0, 1 };                     // the knee stays up: the thigh lies out over the corner
                            leg.toes   = fb.body.DirToBody(o);            // toes away from the thing
                        }
                    }
                }
            }
            leg.usable = usable[s];
            leg.groundAge += in.dt;
            if (!down[s] && usable[s] && (leg.groundAge > 0.1f || leg.mode != Mode::kOff)) {
                leg.ground    = groundAt(natural[s]);
                leg.groundAge = 0.0f;
                // Ground well below, under a foot: stepped down onto only if the leg reaches it. A lying body's leg
                // that does not is the clip's again; a standing one stays up, and the body goes no further.
                if (edges && !knee[s] && !push[s] && leg.ground < in.baseZ - kOffTop * scale &&
                    Len(hipW - Vec3{ natural[s].x, natural[s].y, leg.ground + height[s] }) > kReach * legLen) {
                    leg.ground = in.baseZ;
                    if (lying) {
                        usable[s] = leg.usable = false;
                    }
                } else if (edges && knee[s] && leg.ground < in.baseZ - 6.0f * scale) {
                    leg.ground = in.baseZ;   // a knee is never let down a drop
                }
            }
            grounded[s]   = natural[s];
            grounded[s].z = down[s] ? natural[s].z : (usable[s] ? leg.ground : in.baseZ) + height[s];
            if (leg.mode != Mode::kOff && (!usable[s] || knee[s] != leg.knee || push[s] != leg.push || down[s] != leg.down || Len(natural[s] - leg.at) > 70.0f * scale)) {
                const float ground = leg.ground, age = leg.groundAge, heel = leg.heel;
                const Vec3  pole = leg.pole, toes = leg.toes;
                const bool  reach = leg.reach, straight = leg.straight, sit = leg.sit;
                leg           = {};   // the pose changed under it, or the actor was put somewhere else
                leg.usable    = usable[s];
                leg.ground    = ground;
                leg.groundAge = age;
                leg.heel      = heel;
                leg.pole      = pole;
                leg.toes      = toes;
                leg.reach     = reach && down[s];
                leg.straight  = straight && down[s];
                leg.sit       = sit && down[s];
            }
            const bool uneven = usable[s] && std::fabs(grounded[s].z - natural[s].z) > 2.0f * scale;
            if (leg.mode == Mode::kOff && usable[s] && (in.travelling || uneven || Len(sh) > 0.5f || down[s])) {
                leg.mode = Mode::kPlanted;
                leg.knee = knee[s];
                leg.push = push[s];
                leg.down = down[s];
                leg.at   = natural[s];
                if (push[s] || down[s]) {   // the heel is drawn up (the foot let down) from where the clip has it, not put there
                    leg.mode = Mode::kSwing;
                    leg.from = leg.at = footStart[s];
                    leg.t    = 0.0f;
                    leg.dur  = down[s] ? 0.35f : 0.3f;
                }
            }
        }
        for (int k = 0; k < 2; ++k) {
            const int s   = k == 0 ? m_next : 1 - m_next;
            Leg&      leg = m_leg[s];
            if (leg.mode == Mode::kOff) {
                continue;
            }
            if (leg.down && (inAir[s] || (leg.straight && in.travelling))) {
                // A leg still on its way off the top goes with the body: out over the corner with no ground under its
                // foot yet, or, the hips still in over the top, its foot sliding on the ground below. Planted there it
                // would bend as the hips came on, and its knee would sag into the corner.
                if (leg.mode == Mode::kSwing && (leg.t += in.dt) < leg.dur) {
                    leg.at = Lerp(leg.from, natural[s], Smooth(leg.t / leg.dur));
                } else {
                    leg.mode = Mode::kPlanted;
                    leg.at   = natural[s];
                }
                continue;
            }
            // a faster walk takes longer steps (a foot: 8 to 14 units past the body before it steps)
            // a knee's stride is what its thigh has room for
            const bool  runs   = in.hurry && !leg.knee && !leg.push && !leg.down && !lying;   // hurried on its feet: longer strides, and a foot may leave before the other is down
            const float stride = (leg.knee ? kneeStride[s] : leg.push ? kStridePush : lying ? kStrideFoot * 0.75f : std::clamp(speed / scale * 0.2f, kStrideFoot * 0.75f, kStrideFoot * (runs ? kStrideRun : 1.3f))) * scale;
            if (leg.mode == Mode::kPlanted) {
                Vec3 e        = natural[s] - leg.at;
                e.z           = 0.0f;
                const float d = Len(e);
                const bool  otherSwings = m_leg[1 - s].mode == Mode::kSwing;
                const float offLevel    = std::fabs(leg.at.z - grounded[s].z);   // not on the ground that is under the clip's spot
                const bool  level       = std::fabs(grounded[s].z - natural[s].z) <= kSettled * scale;
                if (!leg.down && !in.travelling && m_still > 0.15f && d <= kSettled * scale && offLevel <= kSettled * scale && level && !otherSwings && Len(sh) < 0.5f) {
                    const float ground = leg.ground, age = leg.groundAge;
                    leg           = {};   // back under the body on level ground: the clip's leg again
                    leg.usable    = true;
                    leg.ground    = ground;
                    leg.groundAge = age;
                    continue;
                }
                // Two feet planted side by side would both come due at the same moment and step one straight after the
                // other, then stand for a long time: the leg whose turn it is leaves early, so the two fall half a
                // cycle apart and stay there.
                Vec3 eo = natural[1 - s] - m_leg[1 - s].at;
                eo.z    = 0.0f;
                const bool together = m_leg[1 - s].mode == Mode::kPlanted && std::fabs(Len(eo) - d) < stride * 0.3f;
                // a leg at the end of its reach steps whatever the stride says
                const Vec3  hipToSpot = fb.body.ToBody(leg.at) - fb.hip[s];
                const float legLen    = Len(fb.knee[s] - fb.hip[s]) + Len(fb.foot[s] - fb.knee[s]);
                bool        stretched = !leg.knee && Len(hipToSpot) > legLen * 0.96f && d > stride * 0.3f;
                if (leg.knee) {
                    // a planted knee far from under the hip leaves the ground (the thigh is only so long), one nearer
                    // than the clip has it goes into it: it steps before either shows
                    const float thigh = Len(fb.knee[s] - fb.hip[s]);
                    const auto  drop  = [&](const Vec3& spot) {   // how far under the hip the thigh puts a knee at this spot
                        const float a = (std::min)(std::sqrt((spot.x - fb.hip[s].x) * (spot.x - fb.hip[s].x) + (spot.y - fb.hip[s].y) * (spot.y - fb.hip[s].y)), thigh * 0.98f);
                        return std::sqrt(thigh * thigh - a * a);
                    };
                    const float change = drop(fb.body.ToBody(leg.at)) - drop(fb.knee[s]);   // + into the ground, - off it
                    stretched          = (change > 1.5f || change < -2.5f) && d > stride * 0.3f;
                }
                // (a foot stood down from an edge stays where it is while the hips only move with the clip; one whose leg
                // goes out over the corner steps out again when the clip brings the hips so near that the knee would sag)
                const bool  squeezed = leg.down && leg.straight && Len(fb.body.ToWorld(fb.hip[s]) - leg.at) < kSqueezed * legLen * scale;
                const bool  due = in.travelling ? (d > stride || (together && s == m_next && d > stride * 0.4f) || stretched)
                                                : (m_still > 0.15f && (d > (leg.down ? kPlantedStill : kSettled) * scale || (!leg.down && offLevel > kSettled * scale) || squeezed));
                if ((due && (!otherSwings || (runs && in.travelling)) && (s == m_next || m_leg[1 - s].mode == Mode::kOff || !in.travelling || stretched)) || d > stride * 2.4f) {
                    leg.mode = Mode::kSwing;
                    leg.from = leg.at;
                    leg.t    = 0.0f;
                    leg.dur  = std::clamp(0.4f * stride * 1.8f / (std::max)(speed, 1.0f), 0.1f, 0.2f);
                    m_next   = 1 - s;
                    ++m_steps;
                }
            }
            if (leg.mode == Mode::kSwing) {
                leg.t += in.dt;
                const float u = std::clamp(leg.t / leg.dur, 0.0f, 1.0f);
                // it lands ahead of where the clip has it, so the body passes over it before it must step again, and
                // on the ground that is under that spot
                Vec3 land = natural[s] + (in.travelling ? dir * (stride * 0.8f) : Vec3{});
                if (leg.down) {
                    // on the ground below, never back in under (or onto) what the knee left
                    land             = clearOfFace(s, land);
                    const float floor = in.travelling ? below(land) : leg.ground;
                    land.z           = (floor > -1e8f && floor < in.baseZ - 4.0f * scale ? floor : leg.ground) + height[s];
                } else {
                    float ground = in.travelling ? groundAt(land) : leg.ground;
                    // (a body that lies or sits on the thing lets a leg down only at the edge, as above)
                    if (edges && ground < in.baseZ - (leg.knee ? 6.0f : kOffTop) * scale &&
                        (leg.knee || fb.clipPelvis.z - sh.z < 24.0f || Len(fb.body.ToWorld(fb.hip[s]) - Vec3{ land.x, land.y, ground + height[s] }) > kReach * (Len(fb.knee[s] - fb.hip[s]) + Len(fb.foot[s] - fb.knee[s])) * scale)) {
                        ground = in.baseZ;   // nothing in reach under the new spot: it stays level (the body should not have come this far)
                    }
                    land.z = ground + height[s];
                }
                const float rise = land.z - leg.from.z;
                // going up, the foot is at its new height early (over the stair's edge before it goes forward); going
                // down it stays high and drops late
                const float uz = rise >= 0.0f ? Smooth(std::clamp(u * 1.7f, 0.0f, 1.0f)) : Smooth(std::clamp((u - 0.4f) / 0.6f, 0.0f, 1.0f));
                // a high step goes up first and forward after, so the foot does not pass through the face of the step
                const float hold = std::clamp(std::fabs(rise) / (60.0f * scale), 0.0f, 0.45f);
                const float us   = rise >= 0.0f ? Smooth(std::clamp((u - hold) / (1.0f - hold), 0.0f, 1.0f)) : Smooth(std::clamp(u / (1.0f - hold), 0.0f, 1.0f));
                leg.at         = { leg.from.x + (land.x - leg.from.x) * us, leg.from.y + (land.y - leg.from.y) * us, leg.from.z + rise * uz };
                leg.at.z += ((leg.knee ? (std::min)(kLiftKnee, stride / scale * 0.5f) : leg.push ? kLiftPush : kLiftFoot) * scale + 0.25f * std::fabs(rise)) * std::sin(kPi * u);
                if (u >= 1.0f) {
                    leg.mode = Mode::kPlanted;
                    leg.at   = land;
                }
            }
        }
        for (int s = 0; s < 2; ++s) {
            a_out[s].drive  = m_leg[s].mode != Mode::kOff;
            a_out[s].knee   = m_leg[s].knee;
            a_out[s].target = m_leg[s].at;
            a_out[s].hasPole = m_leg[s].push || m_leg[s].down;
            a_out[s].pole   = m_leg[s].down ? m_leg[s].pole : Vec3{ 0, 0, 1 };
            a_out[s].flat   = m_leg[s].down;
            a_out[s].heel   = m_leg[s].down ? m_leg[s].heel : 0.0f;
            a_out[s].straight = m_leg[s].down && m_leg[s].straight;
            a_out[s].toes   = m_leg[s].down ? m_leg[s].toes : Vec3{};
        }
        // The pace this body's legs can keep up with: the slowest of what it stands on. Nothing to stand on: none.
        m_pace = 0.0f;
        m_weak = false;
        bool strong = false, behind = false;
        for (int s = 0; s < 2; ++s) {
            if (usable[s] || left[s]) {
                const float pace = (knee[s] || left[s]) ? (std::min)(kPaceKnees, kPaceKnees * kneeStride[s] / 6.0f) * (in.hurry ? kHurryKnees : 1.0f)
                                 : (push[s] || lying) ? kPaceLying * (in.hurry ? kHurryLying : 1.0f) : in.hurry ? kPaceRun : kPaceWalk;
                m_pace           = m_pace > 0.0f ? (std::min)(m_pace, pace) : pace;
                strong           = strong || !weak[s];
                behind           = behind || left[s];
            }
        }
        m_weak = m_pace > 0.0f && !strong;
        // A lying body with no leg to use goes on its hands: each hand that lies on the ground and is free stays on its
        // spot while the body goes on, then reaches ahead, one at a time, and the back works from side to side with
        // them (with no hand free, by itself). The clip's arms return when the travel stops.
        {
            // (for a third of a second at least: a leg the clip lifts for a beat is still its leg)
            m_legless         = lying && !usable[0] && !usable[1] && m_leg[0].mode == Mode::kOff && m_leg[1].mode == Mode::kOff ? m_legless + in.dt : 0.0f;
            const bool crawls = m_legless > 0.3f && !m_outrun;
            bool       any    = false;
            float      sway   = 0.0f;
            for (int k = 0; k < 2; ++k) {
                const int  s      = k == 0 ? m_nextArm : 1 - m_nextArm;
                Arm&       arm    = m_arm[s];
                const Vec3 spot   = fb.clipHand[s];
                // It walks only if it lies on the ground and lies still there (a hand the clip moves about, or that
                // a partner has now and then, is the clip's), and has done so for a moment.
                Lies&      lies   = m_lies[s];
                const Vec3 rel    = spot - sh;
                if (lies.seen && in.dt > 1e-4f) {
                    lies.speed += (Len(rel - lies.last) / in.dt - lies.speed) * (std::min)(in.dt / 0.25f, 1.0f);
                }
                lies.last         = rel;
                lies.seen         = true;
                lies.wait         = (std::max)(lies.wait - in.dt, 0.0f);
                // (how far a spot is from the shoulder, as a share of the arm's length)
                const auto share  = [&](const Vec3& a_world) { return Len(fb.body.ToBody(a_world) - fb.clipShoulder[s]) / (std::max)(fb.armLength[s], 1.0f); };
                const float here  = share(fb.body.ToWorld(spot));
                const bool inArm  = arm.mode != Mode::kOff ? here > kArmNear && here < kArmFar : here > kArmLandNear && here < kArmLandFar;   // where the clip has it, the arm has room both ways
                const bool still  = crawls && in.handFree[s] && rel.z < kHandDown && fb.armLength[s] > 1.0f && inArm && lies.speed < (arm.mode != Mode::kOff ? kHandStillOn : kHandStill);
                lies.calm         = still ? lies.calm + in.dt : 0.0f;
                if (!still && arm.mode != Mode::kOff) {
                    lies.wait = kHandWait;
                }
                const bool onIt   = still && lies.calm > kHandCalm && lies.wait <= 0.0f;
                if (!onIt) {
                    arm = {};
                    continue;
                }
                const Vec3  natural = fb.body.ToWorld(spot);
                const float stride  = kStrideHand * scale;
                if (arm.mode == Mode::kOff) {
                    if (!in.travelling) {
                        continue;
                    }
                    arm.mode = Mode::kPlanted;
                    arm.at   = natural;
                }
                // the elbow keeps pointing the way the clip has it
                {
                    const Vec3  a = fb.clipShoulder[s], b = spot, e = fb.clipElbow[s];
                    const Vec3  ab = b - a;
                    const Vec3  out = e - (a + ab * std::clamp(Dot(e - a, ab) / (std::max)(Dot(ab, ab), 1e-4f), 0.0f, 1.0f));
                    arm.pole        = Len(out) > 1.0f ? Norm(out) : Vec3{ s == 0 ? -1.0f : 1.0f, 0.0f, 0.3f };
                }
                const bool otherSwings = m_arm[1 - s].mode == Mode::kSwing;
                if (arm.mode == Mode::kPlanted) {
                    Vec3 e        = natural - arm.at;
                    e.z           = 0.0f;
                    const float d = Len(e);
                    if (!in.travelling && m_still > 0.15f && d <= kSettled * scale && !otherSwings) {
                        arm = {};   // back where the clip has it
                        continue;
                    }
                    const float now      = share(arm.at);
                    const bool stretched = (now > kArmFar || now < kArmNear) && d > 1.0f * scale;   // the arm is at its length, or folded as far as it goes: it reaches again
                    Vec3       eo        = fb.body.ToWorld(fb.clipHand[1 - s]) - m_arm[1 - s].at;
                    eo.z                 = 0.0f;
                    const bool together  = m_arm[1 - s].mode == Mode::kPlanted && std::fabs(Len(eo) - d) < stride * 0.3f;
                    const float behind   = Dot(e, dir);   // how far the body has gone on past the hand
                    const bool due       = in.travelling ? (behind > stride || d > 2.0f * stride || (together && s == m_nextArm && behind > stride * 0.4f) || stretched) : (m_still > 0.15f && d > kSettled * scale);
                    if (due && !otherSwings && (s == m_nextArm || m_arm[1 - s].mode == Mode::kOff || !in.travelling || stretched)) {
                        arm.mode  = Mode::kSwing;
                        arm.from  = arm.at;
                        arm.t     = 0.0f;
                        arm.dur   = std::clamp(2.5f * scale / (std::max)(speed, 1.0f), 0.12f, 0.22f);   // (the body goes 2.5 units while it reaches)
                        m_nextArm = 1 - s;
                    }
                }
                if (arm.mode == Mode::kSwing) {
                    arm.t += in.dt;
                    const float u = std::clamp(arm.t / arm.dur, 0.0f, 1.0f);
                    // ahead of where the clip has it, as far as the arm reaches comfortably
                    Vec3 land = natural;
                    if (in.travelling) {
                        for (float f = 0.8f; f > 0.05f; f -= 0.2f) {
                            land = natural + dir * (stride * f);
                            if (const float there = share(land); there > kArmLandNear && there < kArmLandFar) {
                                break;
                            }
                            land = natural;
                        }
                    }
                    const float us = Smooth(u);
                    arm.at         = arm.from + (land - arm.from) * us;
                    arm.at.z       = arm.from.z + (land.z - arm.from.z) * us + kLiftHand * scale * std::sin(kPi * u);
                    sway           = s == 0 ? kSwayMost : -kSwayMost;   // the back turns to the hand that reaches
                    if (u >= 1.0f) {
                        arm.mode = Mode::kPlanted;
                        arm.at   = land;
                    }
                }
                any = true;
            }
            if (crawls && in.travelling) {
                m_gone += speed / scale * in.dt;
                if (!any) {
                    sway = kSwayMost * std::sin(2.0f * kPi * m_gone / kSwayEvery);
                }
                if (m_pace <= 0.0f && any) {
                    m_pace = kPaceLying * (in.hurry ? kHurryLying : 1.0f);   // it keeps up on its hands
                }
            } else if (!crawls) {
                m_gone = 0.0f;
            }
            m_sway = crawls && in.travelling ? sway : 0.0f;
        }
        // A body on the ground that is not stepping can only be pulled along
        m_drag = (m_pace <= 0.0f || behind) && ((std::min)(knee0[0].z, knee0[1].z) < kKneeDown || fb.clipPelvis.z - sh.z < 16.0f) ? kPaceDrag * (in.hurry ? kHurryLying : 1.0f) : 0.0f;
        // A body alone on low knees rises onto them to walk and settles back when it stops: the hips go up until the
        // thighs have room, and forward as far as that brings the knees in under them.
        Vec3 shift;
        if (in.mayRise && knee[0] && knee[1] && (in.travelling || m_still < 0.3f)) {
            const float thigh = 0.5f * (Len(knee0[0] - hip0[0]) + Len(knee0[1] - hip0[1]));
            const float under = 0.5f * (hip0[0].z - knee0[0].z + hip0[1].z - knee0[1].z);
            const float up    = kRiseTo * thigh - under;
            Vec3        v     = (knee0[0] - hip0[0] + knee0[1] - hip0[1]) * 0.5f;
            v.z               = 0.0f;
            if (up > 0.5f && (std::min)(room[0], room[1]) < 12.0f + (Len(sh) > 0.5f ? 6.0f : 0.0f)) {
                const float a = Len(v), a1 = thigh * std::sqrt(1.0f - kRiseTo * kRiseTo);
                shift         = (a > a1 ? v * ((a - a1) / a) : Vec3{}) + Vec3{ 0, 0, up };
            }
        }
        m_shift = shift;

        // How far the body may still go: what must stay on what it is on, against the edge ahead of it.
        const float pelvisUp = fb.clipPelvis.z - sh.z;
        // (low on its knees is kneeling, not sitting; hips that the clip lifts a little off the ground now and then still rest)
        m_rests              = pelvisUp < (m_rests ? 24.0f : 20.0f) && !(kneels[0] && kneels[1]);
        if (!edges || !in.travelling || speed <= 1.0f) {
            m_room  = 1e6f;
            m_probe = 0.0f;
        } else {
            m_probe -= in.dt;
            if (m_room < 1e5f) {
                m_room -= speed * in.dt;
            }
            if (m_probe <= 0.0f || Dot(dir, m_toward) < 0.9f) {
                m_probe  = 0.1f;
                m_toward = dir;
                // from a point that is on the thing, the way the body goes: how far to the first spot with nothing under
                // it (units at scale 1), and how high the ground is there
                // (a gap narrower than a hand's width is not an edge: the planks of a walkway, a grate)
                const auto gone = [&](const Vec3& q) { return below(q) < in.baseZ - kOffTop * scale; };
                const auto drop = [&](const Vec3& q) {
                    return gone(q) && gone(q + dir * (kSlit / 3.0f * scale)) && gone(q + dir * (kSlit * 2.0f / 3.0f * scale)) && gone(q + dir * (kSlit * scale));
                };
                const auto edge = [&](const Vec3& p, float& a_floor) {
                    if (drop(p)) {
                        // Not on it now. If the thing is just behind, the clip (or a late look) has carried this
                        // point past the edge: no further. Else it never was on it, and there is nothing to keep.
                        // Further back than 12 units only where the ground steps up to the body's own height (a
                        // bed's side, a ledge): on a slope that falls away under it the body lies on the ground, not
                        // past an edge.
                        float lower = below(p);
                        for (float d = 2.0f; d <= kLookBack; d += d < 12.0f ? 2.0f : 4.0f) {
                            const float g = below(p - dir * (d * scale));
                            if (g >= in.baseZ - kOffTop * scale) {
                                if (d > 12.0f && g - lower < kLedge * scale) {
                                    return 1e6f;
                                }
                                a_floor = below(p);
                                return -d;
                            }
                            lower = g;
                        }
                        return 1e6f;
                    }
                    for (float d = kLookStep; d <= kLook; d += kLookStep) {
                        if (drop(p + dir * (d * scale))) {
                            float lo = d - kLookStep, hi = d;
                            for (int i = 0; i < 4; ++i) {
                                const float mid = (lo + hi) * 0.5f;
                                (drop(p + dir * (mid * scale)) ? hi : lo) = mid;
                            }
                            a_floor = below(p + dir * ((hi + kToeRoom) * scale));
                            return lo;
                        }
                    }
                    return 1e6f;
                };
                float room = 1e6f, floor = 0.0f;
                m_roomOf   = "";
                const auto least = [&](float a_room, const char* a_of) {
                    if (a_room < room) {
                        room     = a_room;
                        m_roomOf = a_of;
                    }
                };
                if (m_rests) {
                    least(edge(fb.body.ToWorld(fb.clipPelvis), floor) - 1.0f, "its hips");   // the hips come to the very edge
                    for (int i = 0; i < 2; ++i) {   // each shoulder that lies on it (a body on its side has one up)
                        if (fb.shoulder[i].z < 14.0f) {
                            least(edge(fb.body.ToWorld(fb.shoulder[i]), floor) - 4.0f, "a shoulder");
                        }
                    }
                    if (fb.head.z < 14.0f) {
                        least(edge(fb.body.ToWorld(fb.head), floor) - 4.0f, "its head");
                    }
                }
                // A kneeling leg that has no ground below to get off onto stays on the top: it rests on its shin, so it
                // is the end of the shin that comes last (the knee of a body that backs toward the edge, the foot of
                // one that faces it) that must stay.
                // Not a body on its feet (0.1.20 to 0.1.23 held its feet too): where it may walk is the mover's to say,
                // which reads the ground under the scene and takes steps and drops as they come. In the game the feet
                // were held at "edges" on a plank bridge that the mover walks across.
                for (int s = 0; s < 2; ++s) {
                    if (kneels[s] && !down[s]) {
                        const Vec3  hip = fb.body.ToWorld(fb.hip[s]), kn = fb.body.ToWorld(fb.knee[s]), ft = fb.body.ToWorld(fb.foot[s]);
                        const Vec3  last = Dot(ft - kn, dir) < 0.0f ? ft : kn;
                        const float d    = edge(last, floor);
                        if (d < 1e5f) {
                            const float legLen = (Len(fb.knee[s] - fb.hip[s]) + Len(fb.foot[s] - fb.knee[s])) * scale;
                            const float drop   = hip.z - floor - K::kAnkle * scale;
                            const bool  fits   = floor > -1e8f && drop <= kReach * legLen + kHeelMost * scale && drop >= kBentMost * legLen;
                            if (!fits) {
                                least(d - 2.0f, "a kneeling leg");
                            }
                        }
                    }
                }
                room = room < 1e5f ? room * scale : room;
                m_room = room;
            }
        }
    }
}
