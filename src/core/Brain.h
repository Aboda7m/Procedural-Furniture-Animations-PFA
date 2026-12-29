// Brain.h
// The deciding half of the limb driver, one per driven actor: which behaviour fits what is ahead, the state machine,
// where each hand is planted and when it steps. It reads last frame's Feedback from the solver and writes the next
// Command. Main thread in game (it casts rays through IWorld); no game types here, so tests/core_tests.cpp runs it
// against made-up rooms.
//
// Postures whose hands carry weight (held, crawl, on front): walk -> climb -> lean, walk -> reach -> press -> hold. Standing and sitting
// actors put their hands out to a wall, bars or a top they walk into (idle -> reach -> press -> hold, trunk untouched),
// letting go again, and hands that refuse to brace on air.
#pragma once

#include "core/Rig.h"
#include "core/Scan.h"

#include <string>
#include <vector>

namespace PFA::Core
{
    enum class State : std::uint8_t
    {
        kOff, kIdle, kWalk, kClimb, kLean, kReach, kPress, kHold
    };
    enum class Behaviour : std::uint8_t
    {
        kIgnore, kLean, kBrace, kGrip, kProp
    };
    [[nodiscard]] const char* ToString(State a_state);
    [[nodiscard]] const char* ToString(Behaviour a_behaviour);

    struct BrainParams
    {
        bool  carry = true;            // drive postures whose hands carry weight (held, crawl, on front)
        bool  freeHands = true;        // drive standing and sitting actors' hands toward what they walk into
        bool  requireApproach = true;  // free hands only go out while the actor moves toward the thing
        float approachSpeed = 4.0f;    // units a second
        bool  twist = true;
        // A pose near none of the tested templates still gets the free-hands behaviour (arms only, trunk untouched).
        bool  anyPose = false;
        // Free hands that are on something hold the body there: Room() says how far it may still be carried, and
        // they let go once it is asked on against that (Input::wanted), before the arm is drawn out straight.
        bool  holdOn = false;
        // Pushed on against a wall the arms give way and the body comes against it (Pressed()), instead of the hands
        // letting go. Only with holdOn.
        bool  press = true;
        // How hard it is driven (Input::drive), units a second: up to the first its arms hold it off, from the second on they
        // can't; between them they give by so much. armsHard 0: the arms do not mind.
        float armsSoft = 18.0f, armsHard = 48.0f;
    };

    class Brain
    {
    public:
        struct Input
        {
            const Feedback* feedback = nullptr;
            const Env*      env = nullptr;
            float           dt = 0.0f;
            Vec3            velocity;        // world, units a second
            bool            eligible = false;
            Xf              modelToWorld;
            bool            hasFloor = false;
            float           floorZ = 0.0f;
            bool            holdsPartner[2]{};   // this hand rests on another actor: it is not driven
            float           drive = -1.0f;       // how hard it is driven, units a second (core/Drive); less than 0: not known
            float           hit = 0.0f;          // ... speed of that lost since the last frame: it was hit
            Vec3            driveWay;            // ... and which way that pushes it (world, unit)
            Vec3            bumped;              // world: units the body stands off its scene's own place just now (core/Bump): it comes back from that
            Vec3            wanted;              // world, units a second: where the body is asked to go (a scene that is carried); zero: nowhere
        };
        void Reset();
        void Update(const Input& a_in, IWorld& a_world, const BrainParams& a_params, Command& a_out);

        [[nodiscard]] State       GetState() const { return m_state; }
        [[nodiscard]] Behaviour   GetBehaviour() const { return m_behaviour; }
        [[nodiscard]] PostureKind GetPosture() const { return m_posture; }
        [[nodiscard]] bool        Carry() const { return m_carry; }
        [[nodiscard]] bool        Untemplated() const { return m_any; }
        [[nodiscard]] bool        Changed() { const bool c = m_changed; m_changed = false; return c; }
        [[nodiscard]] int         Steps() const { return m_steps; }
        [[nodiscard]] int         AirRefusals() const { return m_air; }     // hand targets refused: nothing solid there
        [[nodiscard]] float       Top() const { return m_top; }
        // for the log: distance from the shoulders to the thing's near edge, the range it is taken within, and how squarely it faces the actor (-1 = square on)
        [[nodiscard]] float       Gap() const { return m_gap; }
        [[nodiscard]] float       Probe() const { return m_probe; }
        [[nodiscard]] float       Facing() const { return m_facing; }
        // Why a hand is where it is, for the log.
        [[nodiscard]] bool        OnIt(int a_side) const { return m_onWall[a_side] && !m_noSolid[a_side]; }
        [[nodiscard]] bool        Waits(int a_side) const { return m_waits[a_side]; }       // its place is not within this arm's comfortable reach now, or lies across the chest
        [[nodiscard]] bool        NoSolid(int a_side) const { return m_noSolid[a_side]; }   // nothing solid where its palm would go
        // Where the body should go by itself to take what is just out of reach: body frame, x sideways (+ right) and y
        // forward, units; zero when there is nothing to take or it is taken. Sideways only to stand evenly before a
        // pair of bars, forward only until the hands are on.
        [[nodiscard]] Vec3        Assist() const { return m_assist; }
        [[nodiscard]] bool        Planted(int a_side, Vec3& a_world) const;  // a hand resting on its spot (not stepping)
        // A free hand that holds on (BrainParams::holdOn): the body may be carried no more than a_room units along
        // a_toward (world, unit, level) before that arm is as long as it comfortably gets.
        [[nodiscard]] bool        Room(int a_side, Vec3& a_toward, float& a_room) const;
        // The same the other way: how far it may be carried toward what a hand is on before that arm is folded shorter
        // than an arm is comfortably folded. Asked on against it the hand takes another spot, further off, or lets go.
        [[nodiscard]] bool        RoomIn(int a_side, Vec3& a_toward, float& a_room) const;
        // Pushed against a wall its hands are on, in stages: they hold the body off at nearly an arm's length; pushed on, the
        // arms give way; pushed on still, it is against the wall, the hands flat beside its shoulders, and stays so until it
        // is taken away from it.
        enum class Press : std::uint8_t
        {
            kNone, kHoldsOff, kGives, kPinned
        };
        [[nodiscard]] Press       Pressed() const { return m_press; }
        // What its hands are on lies this way (world, level, unit), and how far the body should be carried by itself: nearer
        // (more than 0) because its arms can't keep it off, or away (less than 0) because they push it back. False: on nothing.
        [[nodiscard]] bool        Drift(Vec3& a_toward, float& a_units) const;
        [[nodiscard]] float       Driven() const { return m_driven; }   // 0: its arms do what they want; 1: they can't any more
        [[nodiscard]] float       Sag() const { return m_sag; }         // units its chest is down between its arms
        [[nodiscard]] bool        LetGoAsked() { const bool p = m_pulled; m_pulled = false; return p; }   // once: the hands let go because the body was asked on

    private:
        struct Step
        {
            bool  on = false;
            float t0 = 0, dur = 0;
            Vec3  a, b;   // world
        };
        void Enter(State a_state);
        void Release(State a_to);
        void StartStep(int s, const Vec3& a_targetBody, const BodyFrame& a_body, bool a_slow);
        Vec3 HandPos(int s, const BodyFrame& a_body, float a_edge, bool a_haveShoulder);

        State         m_state = State::kOff;
        Behaviour     m_behaviour = Behaviour::kIgnore;
        PostureKind   m_posture = PostureKind::kNone;
        bool          m_carry = false, m_changed = false, m_any = false;   // m_any: taken without a template (arms only)
        PostureLimits m_limits;
        std::uint32_t m_tableSeq = 0;
        float         m_time = 0, m_stateT = 0, m_mismatch = 0, m_ignoreUntil = 0;
        float         m_sideX[2]{}, m_clipDrop = 30.0f, m_walkSh = 30.0f, m_top = 0.0f;
        Vec3          m_plant[2];        // world
        Step          m_step[2];
        bool          m_onWall[2]{}, m_noSolid[2]{}, m_gripOk[2]{};
        Vec3          m_assist;
        bool          m_assistSide = false;
        float         m_shaken = 0.0f;    // how often lately its animation has torn its hands off what they were on
        float         m_outOf[2]{};      // seconds the ground has been out of this hand's reach
        bool          m_waits[2]{};      // this hand was busy on a partner when the other took its place: its own place is kept for it
        float         m_retry[2]{};
        Vec3          m_palm[2], m_fingers[2];   // world, for a hand on a face
        int           m_gripI[2]{ -1, -1 };      // the bar (of m_env.bars) each hand has, or is going to
        float         m_gripR = 2.0f;
        Env           m_env;             // what is ahead; kept as it was once engaged
        Vec3          m_lastShoulder[2];
        bool          m_haveShoulder = false;
        int           m_steps = 0, m_air = 0;
        int           m_turn = 0;         // the hand whose turn it is to step: the one that did not step last
        float         m_speed = 0.0f;   // the body's travel, units a second (any direction)
        Vec3          m_ahead{};        // which way the actor's space points, and how fast it is being turned (radians a second)
        float         m_turning = 0.0f;
        float         m_farFor = 0.0f, m_goneFor = 0.0f, m_gap = 0.0f, m_probe = 0.0f, m_facing = 0.0f;
        bool          m_roomOn[2]{}, m_pulled = false;
        Vec3          m_roomToward[2];
        float         m_room[2]{}, m_pullFor = 0.0f;
        Press         m_press = Press::kNone;
        float         m_driven = 0.0f, m_eased = 0.0f, m_sag = 0.0f, m_dip = 0.0f, m_dipSpeed = 0.0f, m_drift = 0.0f, m_off = 0.0f;
        int           m_offOn = 0;
        bool          m_driftOn = false, m_drifting = false;
        Vec3          m_driftToward;
        float         m_against = 0.0f;   // seconds it has been pushed on against its hands
        bool          m_inOn[2]{};
        Vec3          m_inToward[2];
        float         m_in[2]{}, m_strain[2]{}, m_ownWas[2]{ 1e6f, 1e6f }, m_pressFor = 0.0f, m_emptyFor = 0.0f;
    };
}
