// SoftBody.h
// Soft parts and what is solid. A body's own physics (HDT-SMP or CBPC, it does not matter which) has moved its soft bones and
// knows nothing of walls, beds or tables. Here is how far those bones have to be pushed so that the skin that is painted on them
// comes out of such a thing: the smallest pushes that do it. The physics itself is left alone; what is asked of it next frame is
// what would have been asked without us. No game types: tests/core_tests.cpp and tools/simulate/soft_demo.cpp run it.
//
// Why the skin and not the bones: on a real body mesh a chest bone has at most a third of the weight of any point of the skin,
// a hip or thigh bone a quarter. Moving such a bone by four units moves the skin by one.
#pragma once

#include "core/Math.h"
#include "core/Rig.h"
#include "core/Scan.h"

#include <vector>

namespace PFA::Core
{
    struct SkinPoint   // a point of the skin that hangs on soft bones to some part
    {
        int   bone[4] = { -1, -1, -1, -1 };   // of the body's list of bones
        Vec3  at[4];                          // where the point is for each of them (the bone's own space, its scale not in it)
        float weight[4]{};
        int   pad = -1;                     // the soft bone that has the most of it (of the soft bones)
    };
    struct SoftBone
    {
        float reach = 6.0f;                   // units: the farthest point it has a real part of
        bool  touches = false;
        Vec3  point, normal;                  // of the surface it is at (world); the normal points at the body
    };
    struct SoftLimits
    {
        float give = 5.0f;      // units the skin is pressed in at most: past that it goes into the surface, not flat
        float most = 28.0f;       // units a bone is pushed at most (a hip bone moves the skin by a quarter of that)
        float full = 0.22f;       // skin with this much of its weight on soft bones gives way as soft tissue; with less, by the square of it
        float skin = 0.3f;        // units the skin is kept off the surface
        float soft = 0.01f;       // how little a point's weight counts: points that hardly hang on soft tissue do not ask for the impossible
        float speed = 500.0f;     // units a second a push may grow or shrink by
    };

    // The surface a soft bone is at. a_root, a_end: the line inside the body the soft tissue hangs on (the trunk, a thigh).
    [[nodiscard]] bool TouchOf(IWorld& a_world, const Vec3& a_root, const Vec3& a_end, const Vec3& a_bone, float a_reach, Vec3& a_point, Vec3& a_normal);

    class SoftPress
    {
    public:
        // a_bones: where every bone of the list is now, before any push. a_of: which soft bone each of them goes with (-1: none; what
        // hangs on a soft bone goes with it). The pushes: Push(i), world units, one for each soft bone.
        void Update(const std::vector<Xf>& a_bones, const std::vector<int>& a_of, const std::vector<SkinPoint>& a_skin, const std::vector<SoftBone>& a_pad, const SoftLimits& a_limits, float a_dt);
        void Reset() { *this = {}; }
        [[nodiscard]] const Vec3& Push(std::size_t a_i) const { return m_push[a_i]; }
        [[nodiscard]] std::size_t Count() const { return m_push.size(); }
        [[nodiscard]] float Deepest() const { return m_deepest; }   // units the skin was past the surface
        [[nodiscard]] float Left() const { return m_left; }         // ... and is after the pushes
        [[nodiscard]] int   Points() const { return static_cast<int>(m_rows.size()); }

    private:
        struct Row
        {
            float past = 0.0f, lacks = 0.0f, by = 0.0f, size = 0.0f;
            int   count = 0;
            int   pad[4]{};
            float weight[4]{};
            Vec3  normal;
        };
        std::vector<Vec3> m_push, m_want;
        std::vector<Row>  m_rows;
        float             m_deepest = 0.0f, m_left = 0.0f;
    };
}
