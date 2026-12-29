// Rig.h
// The part of the limb driver that runs on the pose itself: the skeleton's bones by name, forward kinematics, reading
// the posture from a live pose, and the solver that turns a Command (where the shoulders and hands should be) into
// bone rotations on top of whatever the animation produced. No game types: tests/core_tests.cpp runs it outside the game.
//
// Same bones, same order and same limits as the offline prototypes this began as. Only rotations are written; Root, COM and toes are never written. Thighs, calves and feet are
// written only for a leg that is stepping (LegCommand, from core/Gait).
//
// Spaces. The pose is local (each bone in its parent's space), as the animation graph outputs it. The solver works in
// the "body frame": origin on the floor under the actor's root bone, +Y the root bone's forward (level), +Z up, +X right,
// in the skeleton's own units (the actor's scale is divided out), so every number from the prototypes applies as it is.
#pragma once

#include "core/Math.h"

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace PFA::Core
{
    inline constexpr int kMaxBones = 256;

    // ── constants ──────────────────────────────────────────────────────
    namespace K
    {
        inline constexpr float kHipFlexMax = 120.0f, kHipExtMax = 15.0f, kHingeCap = 85.0f, kPelvisShare = 0.5f;
        inline constexpr float kMaxArch = 30.0f, kMaxFold = 45.0f;
        inline constexpr float kLeanClear = 13.0f, kLeanClearUp = 6.0f;
        inline constexpr Vec3  kTorsoLocal{ -0.0071f, -0.244f, 0.9698f };  // where a straight spine points, in pelvis space
        inline constexpr int   kLeanSamples = 41;
        // Foot bone space, measured over the 757 standing actors of the animation library (both feet alike, spread 0.02):
        // where the toes point when the foot stands flat, and what is up then. The bone's x is the body's left.
        inline constexpr Vec3  kToeLocal{ 0.0f, 0.57f, 0.82f }, kSoleUpLocal{ 0.0f, 0.82f, -0.57f };
        inline constexpr float kAnkle = 6.0f;   // the foot bone's height over the ground then
    }

    // ── bones ────────────────────────────────────────────────────────────────────────────────────────────────────
    enum Bone : int
    {
        kRoot, kCOM, kPelvis,
        kThigh, kThighR, kCalf, kCalfR, kFoot, kFootR,           // left, then right
        kSpine0, kSpine1, kSpine2, kNeck, kHead,
        kClavicle, kClavicleR, kUpperArm, kUpperArmR, kForearm, kForearmR, kHand, kHandR,
        kRequired,                                               // everything above must exist
        kForeTwist1 = kRequired, kForeTwist1R, kForeTwist2, kForeTwist2R,
        kFinger,                                                 // + side * 15 + finger * 3 + joint
        kBoneCount = kFinger + 30
    };
    [[nodiscard]] inline int Finger(int a_side, int a_finger, int a_joint) { return kFinger + a_side * 15 + a_finger * 3 + a_joint; }
    [[nodiscard]] std::string BoneName(int a_bone);

    struct Skeleton
    {
        int                                  count = 0;
        std::array<std::int16_t, kMaxBones>  parent{};
        std::array<std::int16_t, kBoneCount> id{};    // index in the skeleton, -1 = not there
        std::vector<std::int16_t>            order;   // the bones forward kinematics walks (ours and their ancestors), parents first
        int                                  needed = 0;      // a pose with fewer bones than this cannot be driven
        bool                                 ok = false, fingers = false, twist = false;
        std::string                          problem;
    };
    // a_name(i): the skeleton's name of bone i. False (a_out.problem says why) when a required bone is missing or the
    // parents are not in order.
    bool BuildSkeleton(Skeleton& a_out, int a_count, const std::int16_t* a_parents, const std::function<std::string_view(int)>& a_name);

    struct Pose
    {
        std::array<Vec3, kMaxBones> t;
        std::array<Quat, kMaxBones> r;
    };
    struct World
    {
        std::array<Vec3, kMaxBones> p;
        std::array<Quat, kMaxBones> r;
    };
    struct Frame   // the space bone 0 hangs in, seen from the space the result should be in
    {
        Quat q;
        Vec3 t;
    };
    void Fk(const Skeleton& a_skeleton, const Pose& a_pose, const Frame& a_frame, World& a_out);

    // ── posture ──────────────────────────────────────────────────────────────────────────────────────────────────
    enum class PostureKind : std::uint8_t
    {
        kNone, kHeld, kCrawl, kStand, kSit, kOnFront, kOnBack, kKneel
    };
    [[nodiscard]] const char* ToString(PostureKind a_kind);

    struct Posture
    {
        PostureKind kind = PostureKind::kNone;   // the nearest tested template, kNone when none is near
        PostureKind rule = PostureKind::kNone;   // the label by fixed thresholds (for the log)
        float       distance = 99.0f;            // to that template, in "steps" (1.6 = the limit)
        float       hips = 0, line = 0, hipFlex[2]{}, spineFlex = 0, chestUp = 0, shoulders = 0;
        float       raiseRoom = 0, foldRoom = 0;
        bool        knees = false, feet = false, hands = false;
    };
    // a_world: body frame (heights above the floor).
    [[nodiscard]] Posture ReadPosture(const Skeleton& a_skeleton, const World& a_world);

    // ── the solver's input and output ────────────────────────────────────────────────────────────────────────────
    struct Xf   // world <- model: p_world = q * p_model * s + t
    {
        Quat  q;
        Vec3  t;
        float s = 1.0f;
    };

    struct BodyFrame
    {
        Vec3  origin;              // world
        Vec3  forward{ 0, 1, 0 };  // world, unit, level
        float scale = 1.0f;
        [[nodiscard]] Vec3 Right() const { return { forward.y, -forward.x, 0.0f }; }
        [[nodiscard]] Vec3 DirToBody(const Vec3& d) const { return { Dot(d, Right()), Dot(d, forward), d.z }; }
        [[nodiscard]] Vec3 DirToWorld(const Vec3& d) const { return Right() * d.x + forward * d.y + Vec3{ 0, 0, d.z }; }
        [[nodiscard]] Vec3 ToBody(const Vec3& p) const { return DirToBody(p - origin) * (1.0f / scale); }
        [[nodiscard]] Vec3 ToWorld(const Vec3& p) const { return origin + DirToWorld(p) * scale; }
    };

    enum class HandRot : std::uint8_t
    {
        kClip,     // keep the hand as the clip has it in the world (the prototypes' "flat" hand)
        kFacing,   // palm towards `palm`, fingers along `fingers`
    };
    struct HandCommand
    {
        bool  free = false;               // on its way to another spot: it need not be anywhere just now
        bool    drive = false;
        Vec3    target;                 // world: where the wrist bone goes
        HandRot rot = HandRot::kClip;
        Vec3    palm{ 0, 0, -1 };       // world, unit: the way the palm faces
        Vec3    fingers{ 0, 1, 0 };     // world, unit
        float   rotBlend = 1.0f;        // 0 = the clip's hand, 1 = fully turned
        float   curl = 0.0f;            // 0 open .. 1 closed around a bar
        Vec3    pole{ 1, -0.7f, -0.25f };  // body frame: the way the elbow points
        // A wall stands down the middle of the chest, across the line of the shoulders, and goes with it: neither the
        // wrist nor the elbow of this arm is put on the other side of it. The clip's own arm is not touched.
        bool    ownSide = false;
        float   most = 0.999f;          // the arm is drawn out to no more than this share of its length
    };
    // A leg that steps while the actor is carried along: where its foot (or, kneeling, its knee) should be. The
    // clip's own leg comes back as the target returns to where the clip has it.
    struct LegCommand
    {
        bool drive = false;
        bool knee = false;   // the knee is what stands on the ground: the thigh swings, the shin goes along
        Vec3 target;         // world: the foot bone (ankle), or the calf bone (knee)
        bool hasPole = false;   // a foot only: the knee points this way (a leg lying flat has no way of its own)
        Vec3 pole;              // body frame, unit
        // A foot with a pole only: set flat on the ground, toes the way the knee points, whatever the clip has the foot
        // doing (a kneeling leg that stands down from an edge has its instep on the ground). heel: degrees the heel is
        // raised from that, for ground a little out of a flat foot's reach.
        bool  flat = false;
        float heel = 0.0f;
        bool  straight = false;   // a foot only: the leg may be pulled out straight (no give kept in the knee)
        Vec3  toes;               // body frame, level: where a flat foot's toes point (zero: the way the knee does)
    };
    struct PostureLimits
    {
        float raiseRoom = 0.0f, foldRoom = 0.0f, spineFlex = 0.0f;
    };
    // bone space (x right, y forward, z up on both bones): from the pelvis bone to the front of the hips, from the head bone to the face
    inline constexpr Vec3 kHipFrontOffset{ 0.0f, 7.0f, -6.0f }, kFaceOffset{ 0.0f, 7.5f, 1.5f };

    struct Command
    {
        bool          active = false;       // false: fade out, the clip's own pose comes back
        Xf            modelToWorld;         // the space bone 0 hangs in
        bool          hasFloor = false;
        float         floorZ = 0.0f;        // world height of the surface the actor is on
        // The body's forward: the way the hips face where a clip has turned the body on its root bone (scene clips do:
        // a third of them, most by half a turn). False: the root bone's forward, whatever the hips do (an actor on its
        // own, whose stance may twist the hips against the way it is going).
        bool          faceHips = true;
        PostureLimits limits;               // read when the driver took this actor
        bool          shoulderGoal = false; // false: the trunk stays the clip's
        float         shoulderZ = 0.0f;     // body frame: wanted shoulder height
        float         pitchSpeed = 9.0f;
        // The trunk raised by so many degrees from where the clip has it, whichever way the body faces (a body on its
        // back sitting up against what is behind it). Used when shoulderGoal is false.
        bool          raiseGoal = false;
        float         raise = 0.0f;
        Vec3          raiseDir;             // world: the way the shoulders should go by it (zero: up)
        float         shake = 0.0f;         // degrees added to the pitch (straining against a wall)
        float         yaw = 0.0f, roll = 0.0f, tuck = 0.0f;
        HandCommand   hand[2];              // left, right
        LegCommand    leg[2];               // left, right
        // The hips are where this body joins a partner: the pelvis is not turned (the hip hinge is taken at the
        // base of the spine instead), so what hangs on the pelvis stays exactly where the clip has it.
        bool          pelvisJoined = false;
        // Where the hips go from where the clip has them (body frame: x right, y forward, z up; units at scale 1):
        // a body kneeling low rises onto its knees to walk. The whole body goes with them; legs that stand on
        // the ground are kept there by the gait.
        Vec3          shift;
        std::uint32_t tableSeq = 0;         // change it to have the lean table measured again
        bool          twist = true;         // spread a changed wrist roll over the forearm twist bones
    };

    struct LeanSample
    {
        float shoulderZ = 0, pitch = 0, clearance = 0;
    };
    struct Feedback
    {
        std::uint32_t frames = 0;           // poses solved so far
        BodyFrame     body;
        Posture       posture;              // of the clip's own pose, this frame
        Vec3          clipHand[2], clipShoulder[2];   // body frame, the clip's own pose
        Vec3          clipElbow[2];                   // body frame, the clip's own pose (the forearm bones)
        Vec3          clipPelvis, clipHead, clipHipFront, clipFace;   // body frame, the clip's own pose: where a partner meets this body
        Vec3          shoulder[2], head, com, pelvis; // body frame, after the trunk was posed
        Vec3          hand[2];              // body frame, the pose that was written
        Vec3          hip[2], knee[2], foot[2];       // body frame, before any stepping (thigh, calf and foot bones)
        Vec3          shift;                          // body frame: how far the hips are from the clip's this frame (Command::shift, eased)
        float         legMiss[2]{};                   // how far a stepping foot or knee ended from where it was asked (0 = not stepping)
        float         armLength[2]{};
        std::uint32_t tableSeq = 0xFFFFFFFFu;
        int           tableCount = 0;
        std::array<LeanSample, K::kLeanSamples> table{};
        float         weight = 0.0f, pitch = 0.0f;
        bool          clamped[2]{};         // the hand's target was out of the arm's reach
    };

    struct SolverState
    {
        Spring        pitch, yaw, roll, tuck;
        Vec3          pole[2];
        Vec3          armGoal[2];                    // world: where the hand was last asked to be (kept while it lets go)
        Quat          handRot[2];
        bool          armInit[2]{};
        Vec3          armReach[2];                   // body frame: from the shoulder to the hand, as last posed
        Quat          armOff[2][4];                  // how far collarbone, upper arm, forearm and hand were turned from the clip's (own space)
        bool          armOffHad[2]{};
        Vec3          armSide[2];                    // body frame: the way the elbow was last bent out to
        Vec3          armDir[2][2];                  // body frame: where the upper arm and the forearm last pointed, and how they were turned
        Quat          armTurn[2][2];
        bool          armOwn[2]{};                   // the last HandCommand's ownSide and most, kept while the hand lets go
        float         armMost[2]{ 0.999f, 0.999f };
        float         weight = 0.0f, armWeight[2]{}, curl[2]{};
        float         twist[2]{};                    // last wrist roll given to the twist bones, radians
        std::uint32_t tableSeq = 0xFFFFFFFFu;
        float         pitchLo = 0.0f, pitchHi = 0.0f;
        Vec3          palmNormal[2], fingerDir[2];   // hand space
        Vec3          legOffset[2];                  // body frame: how far the foot or knee is held from the clip's
        bool          legKnee[2]{};
        bool          legHasPole[2]{};
        bool          legStraight[2]{};
        Vec3          legToes[2];
        float         legFlat[2]{}, legHeel[2]{};     // how far the foot is turned flat (0 to 1), and its heel raised (degrees)
        Vec3          legPole[2];
        Vec3          shift;                         // body frame, eased toward the command's
        float         legWeight[2]{};                // eased in while a leg steps, out when the gait lets it go
        bool          legOn[2]{};                    // this leg's thigh, calf and foot were written this frame
        bool          palmInit = false;
        float         facing = 0.0f;                 // radians about up from the root bone's forward to the way the hips face, evened out
        bool          facingInit = false;
    };

    // One frame. a_pose: the animation's local pose, changed in place. Call it every frame for a driven actor, also
    // while a_command.active is false (it then fades out and only reports).
    void Solve(const Skeleton& a_skeleton, Pose& a_pose, const Command& a_command, SolverState& a_state, Feedback& a_feedback, float a_dt);

    // The hips were moved this frame: the COM bone's translation goes back to the game as well as rotations.
    [[nodiscard]] bool WritesShift(const SolverState& a_state);

    // Which bones of the solved pose go back to the game, after Solve. The game side (PoseHook) and the offline tests
    // both go through these, so a bone the solver turned but nobody writes back shows up in the tests. (In 0.1.11 the
    // hook wrote nothing for an actor whose arms were not driven and never wrote calves or feet: the stepping legs
    // passed every test and did nothing in game.)
    [[nodiscard]] bool Writes(const SolverState& a_state);               // anything at all
    [[nodiscard]] bool Writes(const SolverState& a_state, int a_bone);   // this bone (a Bone value)
}
