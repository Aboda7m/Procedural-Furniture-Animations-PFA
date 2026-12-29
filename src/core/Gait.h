// Gait.h
// Stepping legs for an actor that is carried along while its clip keeps playing (scene mode). The clip has the feet
// standing still under the body, so a carried actor glides. Here each foot stays planted on its spot in the world
// while the body goes on, and when the body has gone far enough it swings to a new spot ahead: one leg at a time.
// Kneeling, the knees do the same in a shorter shuffle; a body on its back draws its heels up and pushes (not with
// legs folded back over it: such a body, and any lying body with no leg to use, pulls itself along on the hands that
// lie on the ground, and its back works from side to side); a body alone on low knees rises onto them. On a bed or a table top the body knows the edge: a kneeling leg whose knee comes over
// it stands down on the floor below when that is within the leg's reach, and what must stay on the top (a lying
// body's hips, shoulders and head; a knee or a foot with nothing in reach below) says how far the body may still go
// (Room). A foot lands on the ground that is really under its new spot
// (a ray down), so it goes up a stair before the body does and stays on it; when the travel stops the feet step back
// under the body, and on level ground the clip's own legs return. No game types; tests/core_tests.cpp and
// tools/simulate run it.
#pragma once

#include "core/Rig.h"
#include "core/Scan.h"

namespace PFA::Core
{
    class Gait
    {
    public:
        struct Input
        {
            const Feedback* feedback = nullptr;
            float           dt = 0.0f;
            Vec3            velocity;          // world, units a second: the actor's travel
            bool            travelling = false;
            IWorld*         world = nullptr;   // for the ground under a foot; none: the ground is level with the actor
            float           baseZ = 0.0f;      // world height the actor's clip stands on (its reference position)
            bool            mayRise = false;   // nothing joins this body to another: on low knees it may rise onto them to walk
            const Vec3*     others = nullptr;  // world: hips, chest and head of the other bodies in the scene, so a drawn-up knee does not rise into one
            int             otherCount = 0;
            bool            edges = true;      // false: the edge of what the body is on is not looked for (as before 0.1.20)
            bool            hurry = false;     // the scene is hurried along: feet take longer strides and may both be off the ground; Pace() is higher
            bool            handFree[2] = { true, true };   // false: this hand holds a partner, or something else has it
        };
        void Reset();
        void Update(const Input& a_in, LegCommand a_out[2]);
        [[nodiscard]] int  Steps() const { return m_steps; }
        [[nodiscard]] bool Swinging(int a_side) const { return m_leg[a_side].mode == Mode::kSwing; }
        [[nodiscard]] bool On(int a_side) const { return m_leg[a_side].mode != Mode::kOff; }
        [[nodiscard]] bool Knee(int a_side) const { return m_leg[a_side].knee; }
        [[nodiscard]] bool Push(int a_side) const { return m_leg[a_side].push; }
        // A lying body with no leg to use goes on its hands. This puts it in the command: the hands that walk get
        // their places (a hand something else drives already is left to it), and the trunk the yaw of the back's work
        // (Sway, degrees). Call it after whatever else writes hands or the trunk.
        void               Upper(Command& a_cmd) const;
        [[nodiscard]] bool Paddling(int a_side) const { return m_arm[a_side].mode != Mode::kOff; }
        [[nodiscard]] bool HandSwings(int a_side) const { return m_arm[a_side].mode == Mode::kSwing; }
        // This leg is folded back over the body (its foot on the head's side of its hip): it is left to the clip.
        [[nodiscard]] bool Flipped(int a_side) const { return m_flipped[a_side]; }
        [[nodiscard]] float Sway() const { return m_sway; }
        // A kneeling leg that stands on its foot on the ground below the edge of what the body is on.
        [[nodiscard]] bool Down(int a_side) const { return m_leg[a_side].down; }
        // ... and is still on its way there: out over the corner, its foot in the air.
        [[nodiscard]] bool Reaching(int a_side) const { return m_leg[a_side].down && m_leg[a_side].reach; }
        // Units this body may still be carried the way it is going (Toward) before something of it that must stay on
        // what it is on comes to the edge: the hips, shoulders or head of a body that lies or sits on it, a knee or a
        // foot that has nothing in reach below. 1e6: no edge within 40 units. Whatever carries the scene stops there.
        [[nodiscard]] float Room() const { return m_room; }
        // What of it is nearest the edge (for the log): "its hips", "a shoulder", "its head", "a kneeling leg".
        [[nodiscard]] const char* RoomOf() const { return m_roomOf; }
        [[nodiscard]] Vec3  Toward() const { return m_toward; }
        // Its hips rest on what it is on: the scene keeps this height for as long as it does.
        [[nodiscard]] bool Rests() const { return m_rests; }
        // Units a second this body's legs can keep up with (the slowest of what it stands on); 0: it stands on nothing
        // and can only be carried or pulled. The scene goes at the pace of its slowest member that has one.
        [[nodiscard]] float Pace() const { return m_pace; }
        // This body rests on the ground and has nothing to step with: it can only be pulled along, and no faster than
        // this (0: it is not such a body).
        [[nodiscard]] float Drag() const { return m_drag; }
        // Its pace is a shuffle on knees that can only take very short steps. A scene goes at a weak pace only when no
        // body in it has a better one; otherwise weak knees are left to the clip and the body is pulled (Drag).
        [[nodiscard]] bool Weak() const { return m_weak; }
        // Where the hips should go from the clip's (body frame): give it to Command::shift.
        [[nodiscard]] Vec3 Shift() const { return m_shift; }
        [[nodiscard]] Vec3 Spot(int a_side) const { return m_leg[a_side].at; }
        // The lowest ground under this actor's feet (or knees), world height. False: neither leg stands on the ground.
        [[nodiscard]] bool LowestGround(float& a_z) const;

    private:
        enum class Mode : std::uint8_t
        {
            kOff, kPlanted, kSwing
        };
        struct Leg
        {
            Mode  mode = Mode::kOff;
            bool  knee = false, push = false, down = false, reach = false, straight = false;
            bool  sit = false;   // down: hung over the edge by a body that lies or sits on the thing (not a kneeling leg that got off)
            float heel = 0.0f;   // down: degrees its heel is raised (ground a little out of a flat foot's reach)
            Vec3  pole, toes;    // down: body frame, the way its knee points, and its toes
            float stride = 0.0f;   // a knee: the stride it had when the body last travelled
            Vec3  at, from;   // world
            float t = 0.0f, dur = 0.15f;
            bool  usable = false;
            float ground = 0.0f, groundAge = 99.0f;   // the ground under where the clip has this foot, and how old that reading is
        };
        struct Arm
        {
            Mode  mode = Mode::kOff;
            Vec3  at, from, pole;   // world; world; body frame (the way its elbow points, as the clip has it)
            float t = 0.0f, dur = 0.2f;
        };
        struct Lies   // whether a hand lies still on the ground in the clip: where it was, how fast it moves there, for how long it has lain
        {
            Vec3  last;
            bool  seen = false;
            float speed = 0.0f, calm = 0.0f, wait = 0.0f;
        };
        Lies  m_lies[2];
        Leg   m_leg[2];
        Arm   m_arm[2];
        int   m_nextArm = 0;
        float m_sway = 0.0f, m_gone = 0.0f;   // (m_gone: units travelled on the back, for the back's work when no hand is free)
        float m_legless = 0.0f;               // seconds it has lain with no leg to use
        bool  m_outrun = false;               // carried faster than a lying body's heels and hands can go: they are left to the clip
        const char* m_roomOf = "";
        bool  m_flipped[2] = { false, false };
        int   m_next = 0, m_steps = 0;
        float m_still = 0.0f, m_pace = 0.0f, m_drag = 0.0f, m_room = 1e6f, m_probe = 0.0f;
        bool  m_weak = false, m_rests = false;
        Vec3  m_toward;
        struct Face   // the side of what a knee left: a point on it and the way out of it, level (world)
        {
            bool  known = false;
            float age = 99.0f;
            Vec3  at, out;
        };
        Face m_face[2];
        Vec3  m_shift;
    };
}
