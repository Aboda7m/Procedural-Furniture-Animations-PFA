#pragma once

#include "core/Rig.h"

// Fitting a new stage to the wall the scene stands at. A scene carried to a wall and then changed to its next stage
// keeps its place, but the new clips arrange the bodies their own way: the partner may now stand where the wall is.
// The fit moves the whole scene (never a body by itself) so that nobody is inside the wall and the first actor,
// the one the wall was taken for, is still the one at it: by a half turn of the scene if the new arrangement has the
// two the other way round, and by a step toward or away from the wall.
namespace PFA::Core
{
    struct BodySummary
    {
        static constexpr int kSamples = 8, kPoints = 11;
        // pelvis, head, shoulders, hands, knees, feet, and the back (on the skin between the shoulder blades)
        static constexpr float kRadius[kPoints] = { 9.0f, 8.0f, 7.0f, 7.0f, 4.0f, 4.0f, 5.0f, 5.0f, 4.0f, 4.0f, 2.0f };
        int  count = 0;
        Vec3 point[kSamples][kPoints];   // model space

        // One pose of the clip's loop, as the solver read it. a_modelToWorld: what the solver was given for that pose.
        void Add(const Feedback& a_feedback, const Xf& a_modelToWorld);
    };

    struct StageFit
    {
        bool  turn = false;        // the scene makes a half turn about a_pivot
        Vec3  pivot;               // world: between the bodies' hips
        Vec3  shift;               // world: then it moves by this
        float deepest = 0.0f;      // how far inside the wall a body would have been without the fit (0: nobody)
        bool  firstAtWall = false;   // after the fit the first body is the nearest to the wall
        // where the fit puts a point that the stage's own placement has at a_point
        [[nodiscard]] Vec3 Apply(const Vec3& a_point) const
        {
            return (turn ? Vec3{ 2.0f * pivot.x - a_point.x, 2.0f * pivot.y - a_point.y, a_point.z } : a_point) + shift;
        }
    };

    // a_bodies[0] is the first actor. a_placement: where the stage puts each body. The wall: a point on its face
    // and the unit normal out of it into the room. a_toward: the farthest the scene is brought toward the wall.
    [[nodiscard]] StageFit FitToWall(const BodySummary* a_bodies, const Xf* a_placement, int a_count, const Vec3& a_wallPoint, const Vec3& a_wallNormal,
        float a_toward = 40.0f);
}
