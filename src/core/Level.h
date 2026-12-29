// Level.h
// Off a bed or a table top and back onto it, for a scene that cannot take that as a step (somebody lies or sits on the
// top, or kneels with no floor in reach). The mover stops such a scene at the edge; asked on against that for a moment
// it goes off: out at the top's height until nobody has hips or legs left over the top, then down to the floor, no
// faster than a back that still reaches over the corner clears it (BackRest::Drop). Asked on against the side of a top
// for longer (a little longer while a back or a head rests against it) it goes on: up beside it, then in until who lies on it is on it.
// What cannot be finished (a wall in the way, nowhere to come down) is taken back the way it came, and asking the
// other way does the same. Only says where the scene should go; the mover carries it and says how far it got.
// No game types: tests/core_tests.cpp and tools/simulate/offbed.cpp run it.
#pragma once

#include "core/Math.h"
#include "core/Scan.h"

namespace PFA::Core
{
    struct LevelBody
    {
        bool  rests = false;             // it lies or sits on what the scene is on (Gait::Rests)
        float baseZ = 0.0f;              // world height its clip stands on
        Vec3  pelvis, shoulder[2], head, knee[2], foot[2];   // world, as posed now
        bool  leans = false;             // its back or head rests on what is behind it: it may be meant to stay there
        bool  down[2] = { false, false };   // this leg stands on the floor beside the top already (Gait::Down)
        float drop = 1e6f;               // world units it may still be let down before its back meets the corner (BackRest::Drop)
    };

    class Level
    {
    public:
        enum class Phase : std::uint8_t
        {
            kNone, kOff, kOn, kUndo
        };
        struct Input
        {
            float            dt = 0.0f;
            IWorld*          world = nullptr;    // what holds bodies up: collision, not the drawn mesh
            const LevelBody* bodies = nullptr;
            int              count = 0;
            Vec3             asked;              // world, level: the way the player asks the scene to go (any length; zero: nowhere)
            bool             edge = false;       // the mover stops it there for an edge or a drop
            bool             face = false;       // ... for the side of something: what a back rests on, a step too high (only a way onto a top is looked for)
            float            scale = 1.0f;
            float            most = 70.0f;       // the highest top there is a way off and onto (units)
            float            least = 16.0f;      // what is lower the mover takes by itself
            float            leant = 1.2f;       // seconds of asking on before it goes onto what a back or a head rests against
        };
        void Reset() { *this = {}; }
        // World units the scene should go this frame (level and up or down). Nothing while not Active().
        Vec3 Update(const Input& a_in);
        // While not Active(): world units a scene with somebody lying in it may go along a_dir (unit, level) before a body
        // part that low meets the side of something too high to be a step. The mover's own rays for what is solid pass
        // over all that a walking scene could step over, and a lying body went into the side of a bed.
        // Knees and feet have a say only at first: asked on against them for longer than it takes to go up onto the thing,
        // the scene goes, and they go into it (in a narrow room there would be no way on).
        [[nodiscard]] float Room(const Input& a_in, const Vec3& a_dir, Vec3* a_face = nullptr) const;   // a_face: which way what is there faces
        // What the mover made of it: the share of the level part it could go (something solid may be in the way).
        void Went(float a_share);
        [[nodiscard]] bool  Active() const { return m_phase != Phase::kNone; }
        [[nodiscard]] Phase Now() const { return m_phase; }
        [[nodiscard]] bool  Undoing() const { return m_phase == Phase::kUndo; }
        [[nodiscard]] bool  Low() const { return m_low; }         // on its way down with legs left over the top: a wall leaves no room to get them clear
        [[nodiscard]] float Height() const { return m_height; }   // of the top over the floor, units
        [[nodiscard]] Vec3  Toward() const { return m_dir; }
        // Not Active(), and asked on against something it could go onto: it will, when the asking goes on.
        [[nodiscard]] bool        Offers() const { return m_offers; }
        // Asked on for long enough and it does not go: why (null: nothing to say).
        [[nodiscard]] const char* Refused() const { return m_refused; }

    private:
        bool FindOff(const Input& a_in);
        bool FindOn(const Input& a_in);
        Phase m_phase = Phase::kNone;
        bool  m_offers = false;
        const char* m_refused = nullptr;
        float m_rim = 0.0f;              // world units: how much higher than the top what is round it stands (a bed's frame): it goes over that
        bool  m_wasOn = false;           // undoing: what is undone was a way onto the top
        bool  m_low = false;
        float m_free = 0.0f;             // seconds since it was last stopped: a beat of the clip or a late look lets it go for a frame or two
        float m_ask = 1.0f;              // seconds of asking on before it goes onto a top, as things are
        float m_pressed = 0.0f;          // seconds it has been asked on against the side of something
        Vec3  m_pressDir;
        bool  m_letGo = true;            // the control has been let go since the last one: a new one may begin
        Vec3  m_dir;                     // world, unit, level
        Vec3  m_last;                    // the level part of the last step asked for
        float m_top = 0.0f, m_floor = 0.0f, m_height = 0.0f;   // world heights; units
        float m_for = 0.0f, m_against = 0.0f, m_stall = 0.0f;
        float m_gone = 0.0f, m_moved = 0.0f;   // world units: out or in so far; up or down so far
    };
}
