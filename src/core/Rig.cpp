#include "core/Rig.h"

#include <cctype>

namespace PFA::Core
{
    namespace
    {
        constexpr const char* kNames[kFinger] = {
            "NPC Root [Root]", "NPC COM [COM ]", "NPC Pelvis [Pelv]",
            "NPC L Thigh [LThg]", "NPC R Thigh [RThg]", "NPC L Calf [LClf]", "NPC R Calf [RClf]", "NPC L Foot [Lft ]", "NPC R Foot [Rft ]",
            "NPC Spine [Spn0]", "NPC Spine1 [Spn1]", "NPC Spine2 [Spn2]", "NPC Neck [Neck]", "NPC Head [Head]",
            "NPC L Clavicle [LClv]", "NPC R Clavicle [RClv]", "NPC L UpperArm [LUar]", "NPC R UpperArm [RUar]",
            "NPC L Forearm [LLar]", "NPC R Forearm [RLar]", "NPC L Hand [LHnd]", "NPC R Hand [RHnd]",
            "NPC L ForearmTwist1 [LLt1]", "NPC R ForearmTwist1 [RLt1]", "NPC L ForearmTwist2 [LLt2]", "NPC R ForearmTwist2 [RLt2]",
        };

        bool SameName(std::string_view a, std::string_view b)
        {
            if (a.size() != b.size()) {
                return false;
            }
            for (std::size_t i = 0; i < a.size(); ++i) {
                if (std::tolower(static_cast<unsigned char>(a[i])) != std::tolower(static_cast<unsigned char>(b[i]))) {
                    return false;
                }
            }
            return true;
        }

        float Sagittal(const Vec3& v) { return Deg(std::atan2(v.y, v.z)); }  // from straight up, forwards positive

        void RotateAt(const Skeleton& sk, Pose& pose, const World& w, const Frame& frame, int a_bone, const Quat& a_turn)
        {
            const int   b = sk.id[static_cast<std::size_t>(a_bone)];
            const int   p = sk.parent[static_cast<std::size_t>(b)];
            const Quat& P = p < 0 ? frame.q : w.r[static_cast<std::size_t>(p)];
            pose.r[static_cast<std::size_t>(b)] = QNorm(QMul(QMul(QMul(QConj(P), a_turn), P), pose.r[static_cast<std::size_t>(b)]));
        }

        struct Limits
        {
            float raise, fold, spLo, spHi;
            float pelvisShare = K::kPelvisShare;
        };
        Limits MakeLimits(const PostureLimits& p)
        {
            // the spine's limits are on its total bend: what the clip already has counts
            return { p.raiseRoom, p.foldRoom, (std::min)(0.0f, -(K::kMaxFold - p.spineFlex)), (std::max)(0.0f, K::kMaxArch + p.spineFlex) };
        }

        // The hip hinge, then the spine in thirds, then the neck. a_pitch > 0 raises the shoulders.
        void PoseTrunk(const Skeleton& sk, Pose& pose, const Frame& frame, World& w, const Limits& lim, float a_pitch, float a_yaw,
            float a_roll, float a_tuck)
        {
            const float hinge = std::clamp(a_pitch, -lim.fold, lim.raise);
            const float bend  = std::clamp(a_pitch - hinge, lim.spLo, lim.spHi);
            if (std::fabs(hinge) > 1e-5f) {
                Fk(sk, pose, frame, w);
                const Quat thigh[2] = { w.r[static_cast<std::size_t>(sk.id[kThigh])], w.r[static_cast<std::size_t>(sk.id[kThighR])] };
                RotateAt(sk, pose, w, frame, kSpine0, PitchQ(-hinge));
                if (lim.pelvisShare > 0.0f) {
                    RotateAt(sk, pose, w, frame, kPelvis, PitchQ(-hinge * lim.pelvisShare));
                }
                Fk(sk, pose, frame, w);
                for (int s = 0; s < 2; ++s) {  // the hip sockets sit on the pelvis's side axis: only the rotation to undo
                    const auto th = static_cast<std::size_t>(sk.id[kThigh + s]);
                    const int  p  = sk.parent[th];
                    pose.r[th]    = QNorm(QMul(QConj(p < 0 ? frame.q : w.r[static_cast<std::size_t>(p)]), thigh[s]));
                }
            }
            if (std::fabs(bend) > 1e-5f || std::fabs(a_yaw) > 1e-5f || std::fabs(a_roll) > 1e-5f) {
                const Quat third = QMul(YawQ(a_yaw / 3.0f), QMul(QAxis({ 0, 1, 0 }, Rad(a_roll / 3.0f)), PitchQ(-bend / 3.0f)));
                for (int b : { kSpine0, kSpine1, kSpine2 }) {
                    Fk(sk, pose, frame, w);
                    RotateAt(sk, pose, w, frame, b, third);
                }
            }
            const float nod = a_pitch * 0.45f + a_tuck;  // eyes stay ahead
            if (std::fabs(nod) > 1e-5f || std::fabs(a_yaw) > 1e-5f) {
                Fk(sk, pose, frame, w);
                RotateAt(sk, pose, w, frame, kNeck, QMul(YawQ(-a_yaw * 0.6f), PitchQ(nod)));
            }
        }

        struct Template
        {
            PostureKind kind;
            float       hips, line, hipFlex, shoulders, chestUp;
        };
        // RUNTIME_BONES.md, "Template values" (the six tested reference clips)
        constexpr Template kTemplates[] = {
            { PostureKind::kHeld, 58.8f, 106.0f, -23.0f, 39.7f, -0.97f },  { PostureKind::kCrawl, 33.3f, 56.0f, 32.0f, 42.3f, -0.96f },
            { PostureKind::kStand, 64.8f, -9.0f, 10.0f, 90.4f, -0.48f },   { PostureKind::kSit, 39.0f, -35.0f, 44.0f, 73.5f, 0.13f },
            { PostureKind::kOnFront, 8.0f, 82.0f, -4.0f, 27.2f, -0.86f },  { PostureKind::kOnBack, 34.7f, -121.0f, 62.0f, 24.0f, 0.89f },
        };
        constexpr float kMatchLimit = 1.6f;

        Quat HandFacing(const SolverState& st, int s, const Vec3& a_normal, const Vec3& a_forward)
        {
            const Quat q1 = QFromTo(st.palmNormal[s], a_normal);
            const Quat q2 = QFromTo(QRot(q1, st.fingerDir[s]), a_forward);
            return QNorm(QMul(q2, q1));
        }

        struct Scratch
        {
            World w0, w;
            Pose  trial;
        };
    }

    std::string BoneName(int a_bone)
    {
        if (a_bone < 0 || a_bone >= kBoneCount) {
            return {};
        }
        if (a_bone < kFinger) {
            return kNames[a_bone];
        }
        const int  k    = a_bone - kFinger;
        const char side = k / 15 == 0 ? 'L' : 'R';
        const int  d = (k % 15) / 3, j = k % 3;
        std::string n = "NPC ";
        n += side;
        n += " Finger";
        n += static_cast<char>('0' + d);
        n += static_cast<char>('0' + j);
        n += " [";
        n += side;
        n += 'F';
        n += static_cast<char>('0' + d);
        n += static_cast<char>('0' + j);
        n += ']';
        return n;
    }

    const char* ToString(PostureKind a_kind)
    {
        switch (a_kind) {
        case PostureKind::kHeld:
            return "held";
        case PostureKind::kCrawl:
            return "crawl";
        case PostureKind::kStand:
            return "stand";
        case PostureKind::kSit:
            return "sit";
        case PostureKind::kOnFront:
            return "on front";
        case PostureKind::kOnBack:
            return "on back";
        case PostureKind::kKneel:
            return "kneel";
        default:
            return "none";
        }
    }

    bool BuildSkeleton(Skeleton& a_out, int a_count, const std::int16_t* a_parents, const std::function<std::string_view(int)>& a_name)
    {
        a_out = {};
        if (a_count <= 0 || a_count > kMaxBones) {
            a_out.problem = "bone count out of range";
            return false;
        }
        a_out.count = a_count;
        a_out.id.fill(-1);
        a_out.parent.fill(-1);
        for (int i = 0; i < a_count; ++i) {
            if (a_parents[i] >= i || a_parents[i] < -1) {
                a_out.problem = "the skeleton's parents are not in order";
                return false;
            }
            a_out.parent[static_cast<std::size_t>(i)] = a_parents[i];
        }
        for (int b = 0; b < kBoneCount; ++b) {
            const std::string want = BoneName(b);
            for (int i = 0; i < a_count; ++i) {
                if (SameName(a_name(i), want) || (b == kCOM && SameName(a_name(i), "NPC COM [COM]"))) {
                    a_out.id[static_cast<std::size_t>(b)] = static_cast<std::int16_t>(i);
                    break;
                }
            }
            if (b < kRequired && a_out.id[static_cast<std::size_t>(b)] < 0) {
                a_out.problem = "no bone '" + want + "' (not a humanoid skeleton)";
                return false;
            }
        }
        a_out.fingers = true;
        for (int b = kFinger; b < kBoneCount; ++b) {
            a_out.fingers = a_out.fingers && a_out.id[static_cast<std::size_t>(b)] >= 0;
        }
        a_out.twist = true;
        for (int b = kForeTwist1; b < kFinger; ++b) {
            a_out.twist = a_out.twist && a_out.id[static_cast<std::size_t>(b)] >= 0;
        }
        std::array<bool, kMaxBones> used{};
        for (int b = 0; b < kBoneCount; ++b) {
            for (int i = a_out.id[static_cast<std::size_t>(b)]; i >= 0 && !used[static_cast<std::size_t>(i)]; i = a_out.parent[static_cast<std::size_t>(i)]) {
                used[static_cast<std::size_t>(i)] = true;
            }
        }
        for (int i = 0; i < a_count; ++i) {
            if (used[static_cast<std::size_t>(i)]) {
                a_out.order.push_back(static_cast<std::int16_t>(i));
                a_out.needed = i + 1;
            }
        }
        a_out.ok = true;
        return true;
    }

    void Fk(const Skeleton& a_skeleton, const Pose& a_pose, const Frame& a_frame, World& a_out)
    {
        for (const std::int16_t bone : a_skeleton.order) {
            const auto i = static_cast<std::size_t>(bone);
            const int  p = a_skeleton.parent[i];
            const Quat& pr = p < 0 ? a_frame.q : a_out.r[static_cast<std::size_t>(p)];
            const Vec3& pp = p < 0 ? a_frame.t : a_out.p[static_cast<std::size_t>(p)];
            a_out.p[i] = pp + QRot(pr, a_pose.t[i]);
            a_out.r[i] = QNorm(QMul(pr, a_pose.r[i]));
        }
    }

    namespace
    {
        // Stepping legs, on top of the finished pose. The foot (or knee) is held a_state.legOffset from where the pose
        // has it: two-bone IK for a foot, a swing of the thigh for a knee. Blended in by how far that is, so a leg
        // whose target is back at the clip's own place is exactly the clip's leg.
        void SolveLegs(const Skeleton& sk, Pose& a_pose, const Frame& frame, World& w, const BodyFrame& body, const Command& cmd, SolverState& st,
            Feedback& fb, float dt)
        {
            const auto I = [&](int b) { return static_cast<std::size_t>(sk.id[static_cast<std::size_t>(b)]); };
            Fk(sk, a_pose, frame, w);
            for (int s = 0; s < 2; ++s) {
                const auto th = I(kThigh + s), cf = I(kCalf + s), ft = I(kFoot + s);
                const Vec3 H = w.p[th], K0 = w.p[cf], F0 = w.p[ft];
                fb.hip[s]     = H;
                fb.knee[s]    = K0;
                fb.foot[s]    = F0;
                fb.legMiss[s] = 0.0f;
                st.legOn[s]   = false;
                const LegCommand& lc = cmd.leg[s];
                if (lc.drive) {
                    const Vec3 goal = body.ToBody(lc.target);
                    if (Finite(goal)) {
                        st.legKnee[s]   = lc.knee;
                        st.legHasPole[s] = lc.hasPole && !lc.knee && Finite(lc.pole) && Len(lc.pole) > 0.5f;
                        st.legPole[s]   = lc.pole;
                        st.legHeel[s]   = lc.flat ? std::clamp(lc.heel, 0.0f, 60.0f) : st.legHeel[s];
                        st.legStraight[s] = lc.straight && !lc.knee;
                        st.legToes[s]   = Finite(lc.toes) && Len(lc.toes) > 0.5f ? lc.toes : lc.pole;
                        Vec3 off        = goal - (lc.knee ? K0 : F0);
                        const float len = Len(off);
                        // never a leg dragged far behind; a heel drawn up from a leg lying flat comes a long way by design
                        // (and a leg that slides off a bed goes from a shin folded up behind to a foot far out)
                        const float most = lc.straight && !lc.knee ? 120.0f : st.legHasPole[s] ? 70.0f : 38.0f;
                        st.legOffset[s]  = len > most ? off * (most / len) : off;
                    }
                } else {
                    st.legOffset[s] = st.legOffset[s] * (std::max)(0.0f, 1.0f - dt / (st.legHasPole[s] ? 0.4f : 0.15f));
                }
                // Held fully for as long as the gait drives it (a foot at the clip's own spot in mid-stride must stay
                // planted, not slip back to the clip), eased in and out over a few frames at the ends.
                // (a heel that was drawn up lets its leg down slowly)
                st.legWeight[s] += std::clamp((lc.drive ? 1.0f : 0.0f) - st.legWeight[s], -dt / (st.legHasPole[s] ? 0.4f : 0.15f), dt / 0.1f);
                st.legFlat[s] += std::clamp((lc.drive && lc.flat && st.legHasPole[s] ? 1.0f : 0.0f) - st.legFlat[s], -dt / 0.3f, dt / 0.25f);
                if (st.legWeight[s] <= 0.0f) {
                    st.legOffset[s] = {};
                    st.legFlat[s]   = 0.0f;
                    continue;
                }
                const float off = Len(st.legOffset[s]);
                const float L1 = Len(K0 - H), L2 = Len(F0 - K0);
                if (L1 < 1e-3f || L2 < 1e-3f) {
                    continue;
                }
                Quat Ru, Rf;
                if (!st.legKnee[s]) {
                    const Vec3  line = F0 - H;
                    const float ll   = Dot(line, line);
                    Vec3        pole = K0 - (H + line * (ll > 1e-4f ? Dot(K0 - H, line) / ll : 0.0f));   // the way the knee points now
                    if (st.legHasPole[s]) {
                        pole = st.legPole[s];
                    } else if (Len(pole) < 0.5f) {
                        pole = { 0, 1, 0 };
                    }
                    // A leg pulled out straight snaps its knee: the last tenth of its length is given up gradually
                    // (the foot comes a little short of a far target) unless the clip's own leg is that straight.
                    Vec3        goal = F0 + st.legOffset[s];
                    const float L = L1 + L2, e = Len(goal - H) / L, base = (std::max)(0.9f, (std::min)(Len(F0 - H) / L, 0.999f));
                    if (e > base && !st.legStraight[s]) {
                        const float soft = base + (1.0f - base) * (1.0f - std::exp(-(e - base) / (std::max)(1.0f - base, 1e-3f)));
                        goal             = H + (goal - H) * (soft / e);
                    }
                    const auto tb = SolveTwoBone(H, goal, pole, L1, L2, 0.2f, 0.999f);
                    const Quat dU = QFromTo(K0 - H, tb.elbow - H);
                    Ru            = QNorm(QMul(dU, w.r[th]));
                    Rf            = QNorm(QMul(QFromTo(QRot(dU, F0 - K0), tb.wrist - tb.elbow), QMul(dU, w.r[cf])));
                } else {
                    // A knee on the ground. The thigh is a fixed length and the hip does not move, so the knee cannot
                    // stay on its spot and at its height both: it keeps its spot (no sliding) and takes the height the
                    // thigh gives it, a little off the ground when the spot is far from under the hip. The shin turns
                    // so the ankle stays at its own height: knee up, toes still down, as a trailing leg does.
                    const Vec3  T = K0 + st.legOffset[s];
                    // ... but by no more than 3 units either way: past that it gives way on its spot instead.
                    const float a  = std::sqrt((T.x - H.x) * (T.x - H.x) + (T.y - H.y) * (T.y - H.y));
                    const float a0 = (std::min)(std::sqrt((K0.x - H.x) * (K0.x - H.x) + (K0.y - H.y) * (K0.y - H.y)), L1 * 0.98f);
                    const float d0 = std::sqrt(L1 * L1 - a0 * a0);   // how far under the hip the clip's own knee is
                    // (hips raised above the clip's: the knee is that much farther under them)
                    const float dr = std::clamp(d0 + st.shift.z, L1 * 0.05f, L1 * 0.999f);
                    const float dz = std::clamp(std::sqrt(L1 * L1 - (std::min)(a, L1 * 0.98f) * (std::min)(a, L1 * 0.98f)), dr - 3.0f, (std::min)(dr + 3.0f, L1));
                    const float ar = std::sqrt((std::max)(L1 * L1 - dz * dz, 0.0f));   // the distance from under the hip that height allows
                    const Vec3  out = a > 1e-3f ? Vec3{ (T.x - H.x) / a, (T.y - H.y) / a, 0.0f } : Vec3{ 0, -1, 0 };
                    const Vec3  knee = Vec3{ H.x, H.y, H.z - dz } + out * (std::min)(a, ar);
                    const Quat dU = QFromTo(K0 - H, knee - H);
                    Ru            = QNorm(QMul(dU, w.r[th]));
                    const Vec3  v0 = F0 - K0;
                    const float vz = std::clamp(F0.z + st.legOffset[s].z - knee.z, -L2 * 0.95f, L2 * 0.95f);
                    Vec3        flat{ v0.x, v0.y, 0.0f };
                    flat          = Len(flat) > 1e-3f ? Norm(flat) : Vec3{ 0, -1, 0 };
                    const Vec3 v  = flat * std::sqrt(L2 * L2 - vz * vz) + Vec3{ 0, 0, vz };
                    Rf            = QNorm(QMul(QFromTo(v0, v), w.r[cf]));
                }
                const int   up  = sk.parent[th];
                const Quat  P   = up < 0 ? frame.q : w.r[static_cast<std::size_t>(up)];
                const float wgt = Smooth(std::clamp(st.legWeight[s], 0.0f, 1.0f));
                (void)off;
                Quat        foot = w.r[ft];
                Vec3        toes = st.legToes[s];
                toes.z           = 0.0f;
                if (st.legFlat[s] > 0.0f && Len(toes) > 0.1f) {
                    // flat on the ground, toes the way the knee points; the heel raised turns it about the ball's axis
                    toes            = Norm(toes);
                    const Quat q1   = QFromTo(K::kToeLocal, toes);
                    const Vec3 up1  = QRot(q1, K::kSoleUpLocal);
                    const Quat q2   = Dot(up1, Vec3{ 0, 0, 1 }) < -0.999f ? QAxis(toes, kPi) : QFromTo(up1, Vec3{ 0, 0, 1 });
                    const Quat flat = QNorm(QMul(QAxis(Cross(Vec3{ 0, 0, 1 }, toes), Rad(st.legHeel[s])), QMul(q2, q1)));
                    foot            = QNorm(QSlerp(foot, flat, Smooth(std::clamp(st.legFlat[s], 0.0f, 1.0f))));
                }
                a_pose.r[th] = QNorm(QSlerp(a_pose.r[th], QNorm(QMul(QConj(P), Ru)), wgt));
                a_pose.r[cf] = QNorm(QSlerp(a_pose.r[cf], QNorm(QMul(QConj(Ru), Rf)), wgt));
                a_pose.r[ft] = QNorm(QSlerp(a_pose.r[ft], QNorm(QMul(QConj(Rf), foot)), wgt));   // the foot stays turned as it was
                st.legOn[s]  = true;
                // where it ended, against where it was asked (the thigh's own children only: nothing else moved)
                const Quat thW = QNorm(QMul(P, a_pose.r[th]));
                const Vec3 kn  = H + QRot(thW, a_pose.t[cf]);
                const Vec3 an  = kn + QRot(QNorm(QMul(thW, a_pose.r[cf])), a_pose.t[ft]);
                // a knee is measured on the level only: its height is the thigh's to give
                const Vec3 kd  = kn - (K0 + st.legOffset[s]);
                fb.legMiss[s]  = !lc.drive ? 0.0f : st.legKnee[s] ? std::sqrt(kd.x * kd.x + kd.y * kd.y) : Len(an - (F0 + st.legOffset[s]));
            }
        }
    }

    bool Writes(const SolverState& st)
    {
        return st.weight > 0.0f || st.legOn[0] || st.legOn[1] || WritesShift(st);
    }

    bool WritesShift(const SolverState& st)
    {
        return Dot(st.shift, st.shift) > 1e-6f;
    }

    bool Writes(const SolverState& st, int a_bone)
    {
        if (a_bone == kRoot || a_bone == kCOM || a_bone == kHead) {
            return false;   // never turned
        }
        if (a_bone >= kThigh && a_bone <= kFootR) {
            if (st.legOn[(a_bone - kThigh) % 2]) {
                return true;   // a stepping leg: thigh, calf and foot
            }
            return (a_bone == kThigh || a_bone == kThighR) && st.weight > 0.0f;   // the hip hinge turns the thighs back
        }
        return st.weight > 0.0f;
    }

    Posture ReadPosture(const Skeleton& sk, const World& w)
    {
        const auto P = [&](int b) -> const Vec3& { return w.p[static_cast<std::size_t>(sk.id[static_cast<std::size_t>(b)])]; };
        Posture po;
        po.line = Sagittal(QRot(w.r[static_cast<std::size_t>(sk.id[kPelvis])], K::kTorsoLocal));
        for (int s = 0; s < 2; ++s) {
            const Vec3 d  = P(kCalf + s) - P(kThigh + s);
            po.hipFlex[s] = Wrap180(po.line + Deg(std::atan2(d.y, -d.z)));
        }
        const Vec3 trunk  = Norm(P(kSpine2) - P(kPelvis));
        po.spineFlex      = Wrap180(Sagittal(P(kSpine2) - P(kPelvis)) - po.line);
        po.chestUp        = Norm(Cross(trunk, P(kUpperArmR) - P(kUpperArm))).z;  // +1 chest to the sky, -1 to the floor
        po.knees          = P(kCalf).z < 9.0f && P(kCalfR).z < 9.0f;
        po.feet           = P(kFoot).z < 14.0f && P(kFootR).z < 14.0f;
        po.hands          = P(kHand).z < 10.0f && P(kHandR).z < 10.0f;
        po.hips           = P(kPelvis).z;
        po.shoulders      = (P(kUpperArm).z + P(kUpperArmR).z) * 0.5f;
        const float lo = (std::min)(po.hipFlex[0], po.hipFlex[1]), hi = (std::max)(po.hipFlex[0], po.hipFlex[1]);
        po.raiseRoom      = std::clamp(lo + K::kHipExtMax, 0.0f, K::kHingeCap);
        po.foldRoom       = std::clamp(K::kHipFlexMax - hi, 0.0f, K::kHingeCap);
        const bool flat   = trunk.z < 0.5f;  // less than 30 degrees above level: lying, not reclining
        if (po.chestUp > 0.6f && flat) {
            po.rule = PostureKind::kOnBack;
        } else if (po.hips < 20.0f && po.chestUp < -0.6f && flat) {
            po.rule = PostureKind::kOnFront;
        } else if (po.knees) {
            po.rule = po.hands ? PostureKind::kCrawl : PostureKind::kKneel;
        } else if (po.feet) {
            po.rule = po.hips > 52.0f ? PostureKind::kStand : PostureKind::kSit;
        } else {
            po.rule = PostureKind::kHeld;
        }
        const float flex = (po.hipFlex[0] + po.hipFlex[1]) * 0.5f;
        for (const auto& t : kTemplates) {
            const float a = (po.hips - t.hips) / 15.0f, b = (po.line - t.line) / 35.0f, c = (flex - t.hipFlex) / 35.0f,
                        d = (po.shoulders - t.shoulders) / 20.0f, e = (po.chestUp - t.chestUp) / 1.2f;
            const float dist = std::sqrt(a * a + b * b + c * c + d * d + e * e);
            if (dist < po.distance) {
                po.distance = dist;
                po.kind     = t.kind;
            }
        }
        if (po.distance > kMatchLimit) {
            po.kind = PostureKind::kNone;
        }
        return po;
    }

    void Solve(const Skeleton& sk, Pose& a_pose, const Command& cmd, SolverState& st, Feedback& fb, float a_dt)
    {
        thread_local Scratch scratch;
        World&      w0 = scratch.w0;
        World&      w  = scratch.w;
        const float dt = std::clamp(a_dt, 0.0f, 0.1f);
        const auto  I  = [&](int b) { return static_cast<std::size_t>(sk.id[static_cast<std::size_t>(b)]); };

        // ── the body frame: floor under the root bone, the root bone's forward, level ──
        Vec3  rootPos{};
        Quat  rootRot{};
        {
            // the root bone and its ancestors only
            std::array<std::int16_t, 16> chain{};
            int n = 0;
            for (int i = sk.id[kRoot]; i >= 0 && n < 16; i = sk.parent[static_cast<std::size_t>(i)]) {
                chain[static_cast<std::size_t>(n++)] = static_cast<std::int16_t>(i);
            }
            while (n > 0) {
                const auto i = static_cast<std::size_t>(chain[static_cast<std::size_t>(--n)]);
                rootPos      = rootPos + QRot(rootRot, a_pose.t[i]);
                rootRot      = QNorm(QMul(rootRot, a_pose.r[i]));
            }
        }
        const Xf& mw   = cmd.modelToWorld;
        Vec3      fwd  = QRot(mw.q, QRot(rootRot, Vec3{ 0, 1, 0 }));
        fwd.z          = 0.0f;
        if (Len(fwd) < 0.2f) {
            fwd   = QRot(mw.q, Vec3{ 0, 1, 0 });
            fwd.z = 0.0f;
        }
        fwd = Len(fwd) > 1e-4f ? Norm(fwd) : Vec3{ 0, 1, 0 };
        // The body's forward is the root bone's, unless the clip has turned the body on its root: two actor clips in
        // five of the scene library face more than 45 degrees off it, most of them backwards. Everything below (the
        // posture, the hip hinge, where "in front" is) is worked out in the body frame, so for those it was worked out
        // for a body facing the wrong way: a back asked to rise went down. So: the way the hips face (the line through
        // the hip joints, turned a quarter), evened out over a second, when it is well off the root's forward: nothing
        // of it under 15 degrees (a body that twists as it moves keeps the root's forward), all of it from 30, and
        // smoothly between, so the frame never jumps. A body on its side (that line more upright than level) keeps
        // what it had.
        if (!cmd.faceHips) {
            st.facingInit = false;
            st.facing     = 0.0f;
        } else {
            const auto place = [&](int a_bone) {   // in the space bone 0 hangs in
                std::array<std::int16_t, 32> chain{};
                int n = 0;
                for (int i = sk.id[static_cast<std::size_t>(a_bone)]; i >= 0 && n < 32; i = sk.parent[static_cast<std::size_t>(i)]) {
                    chain[static_cast<std::size_t>(n++)] = static_cast<std::int16_t>(i);
                }
                Vec3 p{};
                Quat q{};
                while (n > 0) {
                    const auto i = static_cast<std::size_t>(chain[static_cast<std::size_t>(--n)]);
                    p            = p + QRot(q, a_pose.t[i]);
                    q            = QNorm(QMul(q, a_pose.r[i]));
                }
                return p;
            };
            const Vec3  across = place(kThighR) - place(kThigh);
            const Vec3  f0 = QRot(rootRot, Vec3{ 0, 1, 0 }), r0 = QRot(rootRot, Vec3{ 1, 0, 0 });
            const float flat = std::sqrt(across.x * across.x + across.y * across.y);
            if (flat > 0.5f * Len(across) && flat > 1e-3f) {
                const float now = std::atan2(across.x * f0.x + across.y * f0.y, across.x * r0.x + across.y * r0.y);
                float       d   = now - st.facing;
                d               = d > kPi ? d - 2.0f * kPi : d < -kPi ? d + 2.0f * kPi : d;
                st.facing       = !st.facingInit || std::fabs(d) > Rad(75.0f) ? now : st.facing + d * (1.0f - std::exp(-dt / 1.0f));
                st.facing       = st.facing > kPi ? st.facing - 2.0f * kPi : st.facing < -kPi ? st.facing + 2.0f * kPi : st.facing;
                st.facingInit   = true;
            }
            const float u    = std::clamp((std::fabs(st.facing) - Rad(15.0f)) / Rad(15.0f), 0.0f, 1.0f);
            const float turn = st.facing * u * u * (3.0f - 2.0f * u);
            if (std::fabs(turn) > 1e-4f) {
                const float c = std::cos(turn), s = std::sin(turn);
                fwd           = Norm(Vec3{ fwd.x * c - fwd.y * s, fwd.x * s + fwd.y * c, 0.0f });
            }
        }
        BodyFrame body;
        body.forward = fwd;
        body.scale   = mw.s > 1e-4f ? mw.s : 1.0f;
        body.origin  = QRot(mw.q, rootPos) * body.scale + mw.t;
        if (cmd.hasFloor) {
            body.origin.z = cmd.floorZ;
        }
        const Quat  qb = QFromBasis(body.Right(), body.forward, Vec3{ 0, 0, 1 });
        const Frame frame{ QNorm(QMul(QConj(qb), mw.q)), QRot(QConj(qb), (mw.t - body.origin) * (1.0f / body.scale)) };

        // ── the clip's own pose ──
        Fk(sk, a_pose, frame, w0);
        fb.body    = body;
        fb.posture = ReadPosture(sk, w0);
        fb.clipPelvis = w0.p[I(kPelvis)];
        fb.clipHead   = w0.p[I(kHead)];
        fb.clipHipFront  = w0.p[I(kPelvis)] + QRot(w0.r[I(kPelvis)], kHipFrontOffset);
        fb.clipFace  = w0.p[I(kHead)] + QRot(w0.r[I(kHead)], kFaceOffset);
        for (int s = 0; s < 2; ++s) {
            fb.clipHand[s]     = w0.p[I(kHand + s)];
            fb.clipShoulder[s] = w0.p[I(kUpperArm + s)];
            fb.clipElbow[s]    = w0.p[I(kForearm + s)];
            fb.armLength[s]    = Len(w0.p[I(kForearm + s)] - w0.p[I(kUpperArm + s)]) + Len(w0.p[I(kHand + s)] - w0.p[I(kForearm + s)]);
        }
        // ── the hips moved from the clip's place (a low kneel risen to walk): the whole body goes along. The posture
        // above is the clip's own; everything from here on, the clip's hands and shoulders included, is the moved body.
        {
            const Vec3  want = Finite(cmd.shift) ? cmd.shift : Vec3{};
            const Vec3  d    = want - st.shift;
            const float l = Len(d), step = 30.0f * dt;
            st.shift      = l <= step ? want : st.shift + d * (step / l);
            fb.shift      = st.shift;
            if (WritesShift(st) && sk.id[kCOM] >= 0) {
                const auto com = I(kCOM);
                const int  up  = sk.parent[com];
                a_pose.t[com]  = a_pose.t[com] + QRot(QConj(up < 0 ? frame.q : w0.r[static_cast<std::size_t>(up)]), st.shift);
                Fk(sk, a_pose, frame, w0);
                fb.clipPelvis = w0.p[I(kPelvis)];
                fb.clipHead   = w0.p[I(kHead)];
                fb.clipHipFront  = w0.p[I(kPelvis)] + QRot(w0.r[I(kPelvis)], kHipFrontOffset);
                fb.clipFace  = w0.p[I(kHead)] + QRot(w0.r[I(kHead)], kFaceOffset);
                for (int s = 0; s < 2; ++s) {
                    fb.clipHand[s]     = w0.p[I(kHand + s)];
                    fb.clipShoulder[s] = w0.p[I(kUpperArm + s)];
                    fb.clipElbow[s]    = w0.p[I(kForearm + s)];
                }
            }
        }
        if (!st.palmInit) {
            // palm side and finger direction in hand space, from the hand's own shape; the sign from the vanilla
            // skeleton's hand (palm on local -Y, measured on the vanilla skeleton)
            for (int s = 0; s < 2; ++s) {
                st.palmNormal[s] = { 0, -1, 0 };
                st.fingerDir[s]  = { 0, 0, 1 };
                if (sk.fingers) {
                    const Vec3 h = w0.p[I(kHand + s)];
                    Vec3       n = Norm(Cross(w0.p[I(Finger(s, 1, 0))] - h, w0.p[I(Finger(s, 4, 0))] - h));
                    const Quat inv = QConj(w0.r[I(kHand + s)]);
                    if (Len(n) > 0.5f) {
                        Vec3 nl = QRot(inv, n);
                        if (nl.y > 0.0f) {
                            nl = nl * -1.0f;
                            n  = n * -1.0f;
                        }
                        Vec3 d = w0.p[I(Finger(s, 2, 0))] - h;
                        d      = Norm(d - n * Dot(d, n));
                        if (Len(d) > 0.5f) {
                            st.palmNormal[s] = nl;
                            st.fingerDir[s]  = QRot(inv, d);
                        }
                    }
                }
            }
            st.palmInit = true;
        }

        const float wantWeight = cmd.active ? 1.0f : 0.0f;
        st.weight += std::clamp(wantWeight - st.weight, -dt / 0.33f, dt / 0.33f);
        fb.weight = st.weight;
        Limits lim      = MakeLimits(cmd.limits);
        lim.pelvisShare = cmd.pelvisJoined ? 0.0f : K::kPelvisShare;
        const float  rawLo = -lim.fold + lim.spLo, rawHi = lim.raise + lim.spHi;

        // ── the lean table: shoulder height and chest clearance over the whole pitch range (asked for by the brain) ──
        if (cmd.tableSeq != st.tableSeq) {
            st.tableSeq = cmd.tableSeq;
            float bestZ = -1e9f;
            int   best  = 0;
            for (int i = 0; i < K::kLeanSamples; ++i) {
                const float a = rawLo + static_cast<float>(i) * (rawHi - rawLo) / static_cast<float>(K::kLeanSamples - 1);
                scratch.trial = a_pose;
                PoseTrunk(sk, scratch.trial, frame, w, lim, a, 0.0f, 0.0f, 0.0f);
                Fk(sk, scratch.trial, frame, w);
                const float level = std::fabs(std::sin(Rad(Sagittal(w.p[I(kSpine2)] - w.p[I(kPelvis)]))));  // 1 lying, 0 upright
                fb.table[static_cast<std::size_t>(i)] = { w.p[I(kUpperArm)].z, a, K::kLeanClearUp + (K::kLeanClear - K::kLeanClearUp) * level };
                if (w.p[I(kUpperArm)].z > bestZ) {
                    bestZ = w.p[I(kUpperArm)].z;
                    best  = i;
                }
            }
            fb.tableCount = best + 1;  // past upright more pitch lowers the shoulders again: stop at the top
            fb.tableSeq   = cmd.tableSeq;
            st.pitchLo    = rawLo;
            st.pitchHi    = fb.table[static_cast<std::size_t>(best)].pitch;
        }

        const bool idle = st.weight <= 0.0f && !cmd.active;
        if (idle) {
            // nothing is written; the next start begins from rest
            st.pitch = st.yaw = st.roll = st.tuck = {};
            st.armInit[0] = st.armInit[1] = false;
            st.armWeight[0] = st.armWeight[1] = 0.0f;
            st.curl[0] = st.curl[1] = 0.0f;
            st.twist[0] = st.twist[1] = 0.0f;
            for (int s = 0; s < 2; ++s) {
                fb.shoulder[s] = fb.clipShoulder[s];
                fb.hand[s]     = fb.clipHand[s];
                fb.clamped[s]  = false;
            }
            fb.head   = w0.p[I(kHead)];
            fb.com    = w0.p[I(kCOM)];
            fb.pelvis = w0.p[I(kPelvis)];
            fb.pitch  = 0.0f;
            SolveLegs(sk, a_pose, frame, w, body, cmd, st, fb, dt);
            ++fb.frames;
            return;
        }

        // the clip's local rotations of everything that may be written, for the blend at the end
        std::array<Quat, kBoneCount> clip{};
        for (int b = 0; b < kBoneCount; ++b) {
            if (sk.id[static_cast<std::size_t>(b)] >= 0) {
                clip[static_cast<std::size_t>(b)] = a_pose.r[I(b)];
            }
        }

        // ── trunk ──
        float target = 0.0f;
        if (cmd.shoulderGoal) {
            float lo = st.pitchLo, hi = st.pitchHi;
            for (int i = 0; i < 12; ++i) {
                const float mid = (lo + hi) * 0.5f;
                scratch.trial   = a_pose;
                PoseTrunk(sk, scratch.trial, frame, w, lim, mid, 0.0f, 0.0f, 0.0f);
                Fk(sk, scratch.trial, frame, w);
                (w.p[I(kUpperArm)].z < cmd.shoulderZ ? lo : hi) = mid;
            }
            target = (lo + hi) * 0.5f + cmd.shake;
        } else if (cmd.raiseGoal) {
            // which way the hinge lifts the shoulders depends on how the body lies: a trial tells
            scratch.trial = a_pose;
            PoseTrunk(sk, scratch.trial, frame, w, lim, 4.0f, 0.0f, 0.0f, 0.0f);
            Fk(sk, scratch.trial, frame, w);
            const Vec3  went = w.p[I(kUpperArm)] + w.p[I(kUpperArmR)] - w0.p[I(kUpperArm)] - w0.p[I(kUpperArmR)];
            const Vec3  want = Finite(cmd.raiseDir) && Len(cmd.raiseDir) > 0.5f ? body.DirToBody(cmd.raiseDir) : Vec3{ 0, 0, 1 };
            // ... and the other way too: a way that has no room left moves nothing, which is not the same as down
            scratch.trial = a_pose;
            PoseTrunk(sk, scratch.trial, frame, w, lim, -4.0f, 0.0f, 0.0f, 0.0f);
            Fk(sk, scratch.trial, frame, w);
            const Vec3  back = w.p[I(kUpperArm)] + w.p[I(kUpperArmR)] - w0.p[I(kUpperArm)] - w0.p[I(kUpperArmR)];
            const float a = Dot(went, want), b = Dot(back, want);
            target        = (std::max)(a, b) <= 0.05f ? 0.0f : std::clamp(a >= b ? cmd.raise : -cmd.raise, rawLo, rawHi);   // (neither raises it: it stays)
        }
        const float pitch = st.pitch.Step(target, dt, cmd.pitchSpeed);
        const float yaw   = st.yaw.Step(cmd.yaw, dt, 10.0f);
        const float roll  = st.roll.Step(cmd.roll, dt, 10.0f);
        const float tuck  = st.tuck.Step(cmd.tuck, dt, 8.0f);
        PoseTrunk(sk, a_pose, frame, w, lim, pitch, yaw, roll, tuck);
        Fk(sk, a_pose, frame, w);
        for (int s = 0; s < 2; ++s) {
            fb.shoulder[s] = w.p[I(kUpperArm + s)];
        }
        fb.head   = w.p[I(kHead)];
        fb.com    = w.p[I(kCOM)];
        fb.pelvis = w.p[I(kPelvis)];
        fb.pitch  = pitch;

        // ── arms ──
        constexpr float kWall = 0.5f;        // the wall down the middle of the chest: a wrist and an elbow keep this far on their own side of it
        constexpr float kElbowSwing = 420.0f, kArmRoll = 300.0f, kFadeTurn = 260.0f, kFadeMost = 540.0f, kArmSwing = 450.0f, kArmSwingOn = 620.0f;   // degrees a second, at most
        constexpr float kWristMost = 85.0f;  // degrees a hand turned to a surface is bent from its forearm (more only where the clip bends it more)
        const Vec3      chestMid = (fb.shoulder[0] + fb.shoulder[1]) * 0.5f, chestLine = Norm(fb.shoulder[1] - fb.shoulder[0]);
        for (int s = 0; s < 2; ++s) {
            const HandCommand& hc = cmd.hand[s];
            const Vec3         own = chestLine * (s == 0 ? -1.0f : 1.0f);   // from the middle of the chest out to this arm
            // out in 0.3 s, longer for a hand far from where the clip has it (no faster than 150 units a second)
            const float apart = st.armInit[s] ? Len(body.ToBody(st.armGoal[s]) - w0.p[I(kHand + s)]) : 0.0f;
            // ... and longer for an arm that is turned far from the clip's: no faster than kFadeTurn
            float away = 0.0f;
            if (st.armInit[s]) {
                for (int k = 0; k < 2; ++k) {
                    const Quat &a = st.armTurn[s][k], &b = w.r[I(k == 0 ? kUpperArm + s : kForearm + s)];
                    away        = (std::max)(away, 2.0f * std::acos(std::clamp(std::fabs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w), 0.0f, 1.0f)));
                }
            }
            const float fade = (std::max)({ 0.3f, apart / 150.0f, away / Rad(kFadeTurn) });
            st.armWeight[s] += std::clamp((hc.drive ? 1.0f : 0.0f) - st.armWeight[s], -dt / fade, dt / (std::min)(fade, 0.6f));
            st.curl[s] += std::clamp((hc.drive ? hc.curl : 0.0f) - st.curl[s], -dt / 0.25f, dt / 0.25f);
            fb.clamped[s] = false;
            if (st.armWeight[s] <= 0.0f) {
                st.armInit[s] = false;
                st.twist[s]   = 0.0f;
                continue;
            }
            const auto ua = I(kUpperArm + s), fa = I(kForearm + s), hd = I(kHand + s);
            // A hand that lets go eases back from where it was. The command no longer says where that is (a let-go
            // command has no target), so the last one asked for is kept: without it the arm aimed at the world's
            // origin for the length of the fade.
            if (hc.drive && Finite(hc.target)) {
                st.armGoal[s] = hc.target;
                st.armOwn[s]  = hc.ownSide;
                st.armMost[s] = hc.most;
            }
            Vec3 goal = body.ToBody(st.armGoal[s]);
            if (!Finite(goal)) {
                continue;
            }
            if (st.armOwn[s]) {
                goal = goal + own * (std::max)(kWall - Dot(goal - chestMid, own), 0.0f);
            }
            const float L1 = Len(w.p[fa] - w.p[ua]), L2 = Len(w.p[hd] - w.p[fa]);
            if (L1 < 1e-3f || L2 < 1e-3f) {
                continue;
            }
            {   // the collarbone follows a far or high reach
                const Vec3  d     = goal - w.p[ua];
                const float shrug = std::clamp((Len(d) / (L1 + L2) - 0.8f) * 60.0f, 0.0f, 15.0f);   // (no shoulder goes further, however far off the spot is)
                const Vec3  c     = Norm(w.p[ua] - w.p[I(kClavicle + s)]);
                if (shrug > 0.01f && Len(c) > 0.5f) {
                    RotateAt(sk, a_pose, w, frame, kClavicle + s, QFromTo(c, c + Norm(d) * Rad(shrug)));
                    Fk(sk, a_pose, frame, w);
                }
            }
            if (!st.armInit[s]) {
                st.pole[s] = hc.pole;
            }
            if (hc.drive) {
                st.pole[s] = Lerp(st.pole[s], hc.pole, EaseShare(0.12f, dt));  // the elbow direction changes gradually
            }
            const Vec3 S = w.p[ua], E0 = w.p[fa], H0 = w.p[hd];
            if (st.armOwn[s]) {
                // A goal nearer than an arm folds is passed by the wrist, straight on from the shoulder: not over the
                // middle of the chest. There it goes past along the wall instead.
                const float r = 0.45f * (L1 + L2), least = kWall - Dot(S - chestMid, own);
                const Vec3  v = goal - S;
                if (const float l = Len(v); l < r && (l < 1e-3f || Dot(v, own) * (r / l) < least)) {
                    const float n = std::clamp((std::max)(Dot(v, own), least), -r * 0.99f, r * 0.99f);
                    Vec3        t = v - own * Dot(v, own);
                    t             = Len(t) > 0.5f ? Norm(t) : Norm(Vec3{ 0, 1, 0 } - own * own.y);
                    goal          = S + own * n + t * std::sqrt(r * r - n * n);
                }
            }
            // No arm swings about its shoulder faster than an arm does: a hand that goes to another spot close by the shoulder, or a
            // body thrown about by its animation, would have it on the other side in a frame. (A hand on its spot has more.)
            if (st.armInit[s]) {
                const Vec3  v = goal - S, was = Norm(st.armReach[s]);
                const float l = Len(v), by = l > 1e-3f ? std::acos(std::clamp(Dot(v, was) / l, -1.0f, 1.0f)) : 0.0f, most = Rad(hc.drive && !hc.free ? kArmSwingOn : kArmSwing) * dt;
                if (const Vec3 axis = Cross(was, v); by > most && Len(axis) > 1e-3f) {
                    goal = S + QRot(QAxis(Norm(axis), most), was) * l;
                    // (never over the middle of the chest for it: that wall stands whatever the speed)
                    goal = st.armOwn[s] ? goal + own * (std::max)(kWall - Dot(goal - chestMid, own), 0.0f) : goal;
                }
            }
            auto tb = SolveTwoBone(S, goal, st.pole[s], L1, L2, 0.45f, st.armMost[s]);
            const auto keepOwn = [&](const Vec3& a_pole) {
                if (!st.armOwn[s] || Dot(tb.elbow - chestMid, own) >= kWall) {
                    return;
                }
                // the elbow swings on a circle about the line from the shoulder to the wrist, both of them on this side:
                // it is turned outward along it, just far enough
                float lo = 0.0f, hi = 1.0f;
                for (int i = 0; i < 10; ++i) {
                    const float mid = (lo + hi) * 0.5f;
                    const auto  at  = SolveTwoBone(S, goal, Lerp(Norm(a_pole), own, mid), L1, L2, 0.45f, st.armMost[s]);
                    (Dot(at.elbow - chestMid, own) < kWall ? lo : hi) = mid;
                }
                tb = SolveTwoBone(S, goal, Lerp(Norm(a_pole), own, hi), L1, L2, 0.45f, st.armMost[s]);
            };
            keepOwn(st.pole[s]);
            // The elbow swings round the line from the shoulder to the hand no faster than an elbow does. Asked to bend out the way
            // that line itself goes, "out" is any way at all, and from one frame to the next it was the other side.
            const Vec3 reachTo = Norm(tb.wrist - S);
            const auto aside   = [&](const Vec3& v) { return v - reachTo * Dot(v, reachTo); };
            if (const Vec3 is = aside(tb.elbow - S), was = aside(st.armSide[s]); st.armInit[s] && Len(is) > 0.05f && Len(was) > 0.2f) {
                const Vec3  a = Norm(was), b = Norm(is);
                const float by = std::atan2(Dot(Cross(a, b), reachTo), Dot(a, b)), most = Rad(kElbowSwing) * dt;
                if (std::fabs(by) > most) {
                    const Vec3 held = QRot(QAxis(reachTo, by > 0.0f ? most : -most), a);
                    tb              = SolveTwoBone(S, goal, held, L1, L2, 0.45f, st.armMost[s]);
                    keepOwn(held);
                }
            }
            if (const Vec3 is = aside(tb.elbow - S); Len(is) > 0.05f) {
                st.armSide[s] = Norm(is);
            }
            st.armReach[s] = tb.wrist - S;
            fb.clamped[s] = tb.clamped && Len(goal - S) > L1 + L2;
            const Quat dU   = QFromTo(E0 - S, tb.elbow - S);
            Quat       RuN  = QNorm(QMul(dU, w.r[ua]));
            const Quat RfA  = QNorm(QMul(dU, w.r[fa]));
            Quat       RfN  = QNorm(QMul(QFromTo(QRot(dU, H0 - E0), tb.wrist - tb.elbow), RfA));
            // How they are rolled about their own length comes from the clip's arm by the shortest turn. Where the clip's arm points
            // the opposite way there is no shortest one, and it flipped by half a turn: the roll follows at a limited rate.
            for (int k = 0; k < 2; ++k) {
                Quat&      turn = k == 0 ? RuN : RfN;
                const Vec3 dir  = Norm(k == 0 ? tb.elbow - S : tb.wrist - tb.elbow);
                if (st.armInit[s]) {
                    const Quat  on   = QMul(QFromTo(st.armDir[s][k], dir), st.armTurn[s][k]);   // last frame's, brought along
                    const Quat  d    = QMul(turn, QConj(on));
                    float       roll = 2.0f * std::atan2(d.x * dir.x + d.y * dir.y + d.z * dir.z, d.w);
                    roll             = roll > kPi ? roll - 2.0f * kPi : roll < -kPi ? roll + 2.0f * kPi : roll;
                    if (const float most = Rad(kArmRoll) * dt; std::fabs(roll) > most) {
                        turn = QNorm(QMul(QAxis(dir, roll > 0.0f ? most : -most), on));
                    }
                }
                st.armDir[s][k]  = dir;
                st.armTurn[s][k] = turn;
            }
            const int  up   = sk.parent[ua];
            a_pose.r[ua]    = QNorm(QMul(QConj(up < 0 ? frame.q : w.r[static_cast<std::size_t>(up)]), RuN));
            a_pose.r[fa]    = QNorm(QMul(QConj(RuN), RfN));
            // the hand: the clip's own world rotation, or turned to the surface; eased from its own previous value
            const Quat flat = w0.r[hd];
            Quat       want = flat;
            if (hc.rot == HandRot::kFacing) {
                want = QSlerp(flat, HandFacing(st, s, Norm(body.DirToBody(hc.palm)), Norm(body.DirToBody(hc.fingers))), std::clamp(hc.rotBlend, 0.0f, 1.0f));
            }
            st.handRot[s] = st.armInit[s] ? QNorm(QSlerp(st.handRot[s], want, EaseShare(0.3f, dt))) : want;
            st.armInit[s] = true;
            Quat turned   = st.handRot[s];
            if (st.armOwn[s]) {   // no wrist bends back on itself: the palm gives way first
                const Vec3  along = Norm(tb.wrist - tb.elbow), was = Norm(w0.p[hd] - w0.p[fa]);
                const Vec3  points = Norm(QRot(turned, st.fingerDir[s])), clipPoints = Norm(QRot(w0.r[hd], st.fingerDir[s]));
                const float bend = std::acos(std::clamp(Dot(along, points), -1.0f, 1.0f));
                const float most = (std::max)(Rad(kWristMost), std::acos(std::clamp(Dot(was, clipPoints), -1.0f, 1.0f)));
                if (const Vec3 axis = Cross(points, along); bend > most && Len(axis) > 1e-3f) {
                    turned = QNorm(QMul(QAxis(Norm(axis), bend - most), turned));
                }
            }
            a_pose.r[hd]  = QNorm(QMul(QConj(RfN), turned));
            // forearm twist bones take part of a changed wrist roll (not in the prototypes: see RUNTIME_BONES.md)
            if (cmd.twist && sk.twist) {
                const Vec3 axis = Norm(a_pose.t[hd]);  // the forearm's length, in forearm space
                const Quat d    = QMul(a_pose.r[hd], QConj(clip[static_cast<std::size_t>(kHand + s)]));
                const float along = d.x * axis.x + d.y * axis.y + d.z * axis.z;
                float       angle = 2.0f * std::atan2(along, d.w);
                while (angle - st.twist[s] > kPi) {   // the same turn as last frame's, not its mirror past half a turn
                    angle -= 2.0f * kPi;
                }
                while (angle - st.twist[s] < -kPi) {
                    angle += 2.0f * kPi;
                }
                // the split into swing and roll jumps when the hand is turned far from the clip's: follow it at a
                // limited rate (half a turn a second) and never past 150 degrees
                angle       = std::clamp(angle, -Rad(150.0f), Rad(150.0f));
                st.twist[s] += std::clamp(angle - st.twist[s], -kPi * dt, kPi * dt);
                angle       = st.twist[s];
                const auto t1 = I(kForeTwist1 + s), t2 = I(kForeTwist2 + s);
                const bool firstNearWrist = Len(a_pose.t[t1]) > Len(a_pose.t[t2]);
                a_pose.r[t1] = QNorm(QMul(QAxis(axis, angle * (firstNearWrist ? 2.0f / 3.0f : 1.0f / 3.0f)), clip[static_cast<std::size_t>(kForeTwist1 + s)]));
                a_pose.r[t2] = QNorm(QMul(QAxis(axis, angle * (firstNearWrist ? 1.0f / 3.0f : 2.0f / 3.0f)), clip[static_cast<std::size_t>(kForeTwist2 + s)]));
            }
            // a closed hand: every joint of a finger turns about that finger's one hinge line, towards the palm
            if (st.curl[s] > 0.0f && sk.fingers) {
                const float c = Smooth(st.curl[s]);
                Fk(sk, a_pose, frame, w);
                const Vec3 n = QRot(w.r[hd], st.palmNormal[s]);
                for (int d = 0; d < 5; ++d) {
                    const Vec3 axis = Cross(Norm(w.p[I(Finger(s, d, 2))] - w.p[I(Finger(s, d, 0))]), n);
                    if (Len(axis) < 1e-4f) {
                        continue;
                    }
                    for (int j = 0; j < 3; ++j) {
                        constexpr float kThumb[3] = { 18.0f, 30.0f, 30.0f }, kFingerDeg[3] = { 80.0f, 30.0f, 20.0f };
                        Fk(sk, a_pose, frame, w);
                        RotateAt(sk, a_pose, w, frame, Finger(s, d, j), QAxis(Norm(axis), Rad((d == 0 ? kThumb : kFingerDeg)[j] * c)));
                    }
                }
            }
            Fk(sk, a_pose, frame, w);
        }

        // ── blend with the clip: the trunk by the driver's weight, each arm by its own as well ──
        const auto blend = [&](int b, float a_weight) {
            if (sk.id[static_cast<std::size_t>(b)] < 0) {
                return;
            }
            a_pose.r[I(b)] = a_weight >= 0.9999f ? a_pose.r[I(b)] : QNorm(QSlerp(clip[static_cast<std::size_t>(b)], a_pose.r[I(b)], (std::max)(a_weight, 0.0f)));
        };
        for (int b : { kPelvis, kThigh, kThighR, kSpine0, kSpine1, kSpine2, kNeck }) {
            blend(b, st.weight);
        }
        for (int s = 0; s < 2; ++s) {
            const float aw = st.weight * st.armWeight[s];
            // Between two turns nearly opposite each other the shorter way round is one way now and the other a frame later, and an arm
            // on its way back flipped half round in the middle of it. How far it is off the clip's changes no faster than an arm moves.
            int  n = 0;
            const bool fades = aw > 0.0f && aw < 0.9999f && st.armOffHad[s];
            for (int b : { kClavicle + s, kUpperArm + s, kForearm + s, kHand + s }) {
                Quat& off = st.armOff[s][n++];
                if (sk.id[static_cast<std::size_t>(b)] < 0) {
                    continue;
                }
                blend(b, aw);
                const Quat own = QConj(clip[static_cast<std::size_t>(b)]);
                Quat       is  = QNorm(QMul(own, a_pose.r[I(b)]));
                if (fades) {
                    const float by = 2.0f * std::acos(std::clamp(std::fabs(is.x * off.x + is.y * off.y + is.z * off.z + is.w * off.w), 0.0f, 1.0f)), most = Rad(kFadeMost) * dt;
                    if (by > most) {
                        is             = QNorm(QSlerp(off, is, most / by));
                        a_pose.r[I(b)] = QNorm(QMul(clip[static_cast<std::size_t>(b)], is));
                    }
                }
                off = is;
            }
            st.armOffHad[s] = aw > 0.0f;
            for (int b : { kForeTwist1 + s, kForeTwist2 + s }) {
                blend(b, aw);
            }
            for (int k = 0; k < 15; ++k) {
                blend(kFinger + s * 15 + k, aw);
            }
        }
        Fk(sk, a_pose, frame, w);
        for (int s = 0; s < 2; ++s) {
            fb.hand[s] = w.p[I(kHand + s)];
        }
        SolveLegs(sk, a_pose, frame, w, body, cmd, st, fb, dt);
        ++fb.frames;
    }
}
