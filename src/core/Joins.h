#pragma once

#include "core/Rig.h"

// Where a body is joined to a partner, and what the driver leaves alone because of it.
//
// A scene is a loop made for bodies that meet at one place: by the hips, the head or a
// hand. That place is the one thing the driver may never move. Everything else on the body is free to take
// what the world offers. Three grades:
//   hips  the pelvis is not turned (the trunk hinges at the base of the spine instead), legs still step
//   head  the trunk stays the clip's: turning any part of the spine would carry the head away
//   hand  that hand stays the clip's, and so does the trunk that carries its arm (until a held hand can follow its
//         partner by re-solving the arm; then only the hand is kept)
// A hand that only rests on a partner is not a join: Brain's holdsPartner covers it, and the trunk stays free.
//
// A loop moves, so a join is kept for a while after the bodies were last seen together (kLatch): a join
// that is there for part of every loop is there for all of it.
namespace PFA::Core
{
    struct Joins
    {
        bool hips = false, head = false, hand[2]{};
        [[nodiscard]] bool Any() const { return hips || head || hand[0] || hand[1]; }
    };

    // Takes out of a command what the joins forbid. Call it after the brain and the gait have written the command.
    void Hold(Command& a_cmd, const Joins& a_joins);

    enum class JoinPart { kHips, kHead, kHandL, kHandR };

    struct JoinPoints
    {
        Vec3  pelvis, head, hipFront, face;   // world, as the clip has them
        float scale = 1.0f;
    };
    [[nodiscard]] JoinPoints JoinPointsOf(const Feedback& a_fb);
    [[nodiscard]] JoinPoints JoinPointsOf(const Skeleton& a_sk, const World& a_world);

    class JoinWatch
    {
    public:
        static constexpr float kLatch = 4.0f;          // seconds a join is kept after it was last seen
        static constexpr float kHipsToHips = 18.0f;    // units at scale 1, pelvis bone to pelvis bone
        static constexpr float kHeadToHips = 14.0f;    // head bone to a partner's pelvis bone
        static constexpr float kFaceToHipFront = 10.0f;  // face to the front of a partner's hips
        static constexpr float kFaceToFace = 6.0f;

        void Reset() { *this = {}; }
        // once a frame: this body against each partner in the scene
        void Update(const JoinPoints& a_self, const JoinPoints* a_others, int a_count, float a_dt);
        // from something that knows better than distances (the join source): seen now
        void Report(JoinPart a_part) { m_left[static_cast<int>(a_part)] = kLatch; }
        [[nodiscard]] Joins Get() const { return { m_left[0] > 0.0f, m_left[1] > 0.0f, { m_left[2] > 0.0f, m_left[3] > 0.0f } }; }

    private:
        float m_left[4]{};
    };
}
