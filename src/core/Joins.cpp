#include "core/Joins.h"

#include <algorithm>

namespace PFA::Core
{
    void Hold(Command& a_cmd, const Joins& a_joins)
    {
        a_cmd.pelvisJoined = a_joins.hips;
        if (a_joins.head || a_joins.hand[0] || a_joins.hand[1]) {
            a_cmd.shoulderGoal = false;
            a_cmd.raiseGoal    = false;
            a_cmd.shake = a_cmd.yaw = a_cmd.roll = a_cmd.tuck = 0.0f;
        }
        for (int s = 0; s < 2; ++s) {
            if (a_joins.hand[s]) {
                a_cmd.hand[s] = {};
            }
        }
    }

    JoinPoints JoinPointsOf(const Feedback& a_fb)
    {
        return { a_fb.body.ToWorld(a_fb.clipPelvis), a_fb.body.ToWorld(a_fb.clipHead), a_fb.body.ToWorld(a_fb.clipHipFront), a_fb.body.ToWorld(a_fb.clipFace),
            a_fb.body.scale };
    }

    JoinPoints JoinPointsOf(const Skeleton& a_sk, const World& a_world)
    {
        const auto pelvis = static_cast<std::size_t>(a_sk.id[kPelvis]), head = static_cast<std::size_t>(a_sk.id[kHead]);
        return { a_world.p[pelvis], a_world.p[head], a_world.p[pelvis] + QRot(a_world.r[pelvis], kHipFrontOffset),
            a_world.p[head] + QRot(a_world.r[head], kFaceOffset), 1.0f };
    }

    void JoinWatch::Update(const JoinPoints& a_self, const JoinPoints* a_others, int a_count, float a_dt)
    {
        for (float& t : m_left) {
            t = (std::max)(t - a_dt, 0.0f);
        }
        for (int i = 0; i < a_count; ++i) {
            const JoinPoints& o = a_others[i];
            const float       k = 0.5f * (a_self.scale + o.scale);
            const bool        faceOnMe = Len(a_self.hipFront - o.face) < kFaceToHipFront * k || Len(a_self.pelvis - o.head) < kHeadToHips * k;
            const bool        myFace   = Len(a_self.face - o.hipFront) < kFaceToHipFront * k || Len(a_self.head - o.pelvis) < kHeadToHips * k;
            if (Len(a_self.pelvis - o.pelvis) < kHipsToHips * k || faceOnMe) {
                Report(JoinPart::kHips);
            }
            if (myFace || Len(a_self.face - o.face) < kFaceToFace * k) {
                Report(JoinPart::kHead);
            }
        }
    }
}
