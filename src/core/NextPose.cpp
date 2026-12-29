#include "core/NextPose.h"

namespace PFA::Core
{
    namespace
    {
        constexpr float kReach = 0.97f;   // of the arm's length

        Vec3 ToWorld(const Xf& a_xf, const Vec3& a_point)
        {
            return QRot(a_xf.q, a_point) * a_xf.s + a_xf.t;
        }
        Vec3 ToModel(const Xf& a_xf, const Vec3& a_point)
        {
            return QRot(QConj(a_xf.q), a_point - a_xf.t) * (1.0f / (a_xf.s > 1e-4f ? a_xf.s : 1.0f));
        }
    }

    void PoseSummary::Add(const Feedback& a_fb, const Xf& a_modelToWorld)
    {
        if (count >= kSamples) {
            return;
        }
        oneKind = oneKind && (count == 0 || a_fb.posture.kind == kind);
        kind    = count == 0 ? a_fb.posture.kind : kind;
        for (int s = 0; s < 2; ++s) {
            shoulder[count][s] = ToModel(a_modelToWorld, a_fb.body.ToWorld(a_fb.clipShoulder[s]));
        }
        ++count;
    }

    bool KeepsHold(const PoseSummary& a_next, const Xf& a_modelToWorld, PostureKind a_now, const bool a_held[2], const Vec3 a_target[2], const float a_armLength[2])
    {
        if (a_next.count == 0 || !a_next.oneKind || a_next.kind != a_now || !(a_held[0] || a_held[1])) {
            return false;
        }
        for (int k = 0; k < a_next.count; ++k) {
            for (int s = 0; s < 2; ++s) {
                if (a_held[s] && Len(a_target[s] - ToWorld(a_modelToWorld, a_next.shoulder[k][s])) >= kReach * a_armLength[s] * a_modelToWorld.s) {
                    return false;
                }
            }
        }
        return true;
    }
}
