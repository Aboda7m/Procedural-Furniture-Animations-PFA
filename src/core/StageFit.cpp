#include "core/StageFit.h"

#include <algorithm>

namespace PFA::Core
{
    void BodySummary::Add(const Feedback& fb, const Xf& mw)
    {
        if (count >= kSamples) {
            return;
        }
        const Vec3 mid   = (fb.clipShoulder[0] + fb.clipShoulder[1]) * 0.5f;
        Vec3       trunk = mid - fb.clipPelvis;
        trunk            = Len(trunk) > 1e-3f ? Norm(trunk) : Vec3{ 0, 0, 1 };
        Vec3 chest       = Cross(trunk, fb.clipShoulder[1] - fb.clipShoulder[0]);
        chest            = Len(chest) > 1e-3f ? Norm(chest) : Vec3{ 0, 1, 0 };
        const Vec3 body[kPoints] = { fb.clipPelvis, fb.clipHead, fb.clipShoulder[0], fb.clipShoulder[1], fb.clipHand[0], fb.clipHand[1], fb.knee[0] - fb.shift,
            fb.knee[1] - fb.shift, fb.foot[0] - fb.shift, fb.foot[1] - fb.shift, mid - chest * 7.0f };
        const float s = mw.s > 1e-4f ? mw.s : 1.0f;
        for (int i = 0; i < kPoints; ++i) {
            point[count][i] = QRot(QConj(mw.q), fb.body.ToWorld(body[i]) - mw.t) * (1.0f / s);
        }
        ++count;
    }

    StageFit FitToWall(const BodySummary* a_bodies, const Xf* a_placement, int a_count, const Vec3& a_wallPoint, const Vec3& a_wallNormal, float a_toward)
    {
        StageFit best;
        if (a_count <= 0 || a_bodies[0].count == 0) {
            return best;
        }
        const auto world = [&](int b, int k, int i) {
            const Xf& mw = a_placement[b];
            return QRot(mw.q, a_bodies[b].point[k][i]) * mw.s + mw.t;
        };
        Vec3 pivot;
        for (int b = 0; b < a_count; ++b) {
            pivot = pivot + world(b, 0, 0) * (1.0f / static_cast<float>(a_count));
        }
        StageFit fit[2];
        float    lead[2] = { 0.0f, 0.0f };
        for (int c = 0; c < 2; ++c) {
            StageFit& f = fit[c];
            f.turn      = c == 1;
            f.pivot     = pivot;
            // Nobody may be inside the wall: every point counts. Who is at the wall is judged by trunks alone (hips,
            // head, shoulders, back): legs wrapped round a partner reach past it without their owner being nearer.
            float nearestAll = 1e9f, nearestFirst = 1e9f, nearestRest = 1e9f;
            for (int b = 0; b < a_count; ++b) {
                for (int k = 0; k < a_bodies[b].count; ++k) {
                    for (int i = 0; i < BodySummary::kPoints; ++i) {
                        const float gap = Dot(f.Apply(world(b, k, i)) - a_wallPoint, a_wallNormal) - BodySummary::kRadius[i] * a_placement[b].s;
                        nearestAll      = (std::min)(nearestAll, gap);
                        if (i <= 3 || i == 10) {
                            (b == 0 ? nearestFirst : nearestRest) = (std::min)(b == 0 ? nearestFirst : nearestRest, gap);
                        }
                    }
                }
            }
            f.deepest        = (std::max)(-nearestAll, 0.0f);
            const float move = (std::max)(-nearestAll, -a_toward);   // the nearest body comes to rest on the wall
            f.shift          = a_wallNormal * move;
            f.firstAtWall = nearestFirst <= nearestRest + 4.0f;
            lead[c]          = nearestRest - nearestFirst;   // how much nearer the first body's trunk is than anyone else's
        }
        // as the stage has it, if that leaves the first body at the wall; else turned, if that does; else whichever is nearer to it
        best         = fit[0].firstAtWall ? fit[0] : fit[1].firstAtWall ? fit[1] : lead[0] >= lead[1] ? fit[0] : fit[1];
        best.deepest = fit[0].deepest;
        return best;
    }
}
