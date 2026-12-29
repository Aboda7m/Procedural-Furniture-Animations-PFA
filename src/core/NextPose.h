#pragma once

#include "core/Rig.h"

// Looking a stage ahead. A scene changes stage by swapping every actor's clip, and a hand the driver has put on a
// wall or a table may have no business there in the next pose. Told in time, the hand comes off before the change
// and nothing snaps; a hold the next pose can keep is simply kept.
//
// What is known of the next clip is a summary of its loop: the kind of posture and where the shoulders are, a few
// times around. It is filled from the solver's feedback, either ahead of time from the clip's file (tools/simulate)
// or in the game the first time that clip plays.
namespace PFA::Core
{
    struct PoseSummary
    {
        static constexpr int kSamples = 8;
        int         count = 0;
        PostureKind kind = PostureKind::kNone;
        bool        oneKind = true;          // every sample was of the same kind
        Vec3        shoulder[kSamples][2];   // model space: the space the actor's bone 0 hangs in

        // One pose of the clip's loop, as the solver read it. a_modelToWorld: what the solver was given for that pose.
        void Add(const Feedback& a_feedback, const Xf& a_modelToWorld);
    };

    // Can a body go into a_next and keep its hands where they are? a_modelToWorld: where the actor will be placed
    // for that stage. a_now: the kind of posture it holds with. A hold is kept when the next posture is of the same
    // kind all through its loop and every held spot stays within the arm's reach of its shoulder.
    [[nodiscard]] bool KeepsHold(const PoseSummary& a_next, const Xf& a_modelToWorld, PostureKind a_now, const bool a_held[2], const Vec3 a_target[2],
        const float a_armLength[2]);
}
