// Way.h
// Where a carried scene may go: how near its bodies may come to what is solid, round it when it is met at a slant, and
// what height a body stands on. The game's mover (game/SceneMode) and the offline runs (tools/simulate/room.cpp) both go
// by this. No game types.
#pragma once

#include "core/Level.h"
#include "core/Math.h"
#include "core/Scan.h"

#include <algorithm>
#include <cmath>

namespace PFA::Core
{
    struct WayBody
    {
        Vec3  part[3];              // world: hips, chest, head, as posed now
        float baseZ = 0.0f;         // world height its clip stands on
        float scale = 1.0f;
        // Its back or head is on its way to what lies this way (BackRest::Toward), which says itself how near they come
        // (BackRest::Room). A head kept as far off as any other part never came near enough for the back to rise: the
        // rest wants it about 14 units from the wall, and that is where it was stopped (0.1.28 in the game).
        bool  leans = false;
        Vec3  toward;
        Vec3  forward;              // world, unit, level: the way its front faces (zero: not known)
        float press = 0.0f;         // 0: the margin is kept; 1: pushed on for long enough, it touches
        float chest = 13.0f;        // units from the spine to the front of its chest
    };
    // From a part (0 hips, 1 chest, 2 head) to its skin on the side that faces a_dir (units at scale 1).
    [[nodiscard]] float TouchAt(const WayBody& a_body, int a_part, const Vec3& a_dir);
    // Pushed on against something: when a body gives up the margin it is kept from it. One a body.
    class Pushing
    {
    public:
        // a_stops: this body is what stops the scene, on the way asked; a_asked: that way (unit, level; zero: nowhere).
        // a_hands: its hands hold it off (0), it is against the wall (1), or they have no say (-1).
        void Update(float a_dt, bool a_stops, const Vec3& a_asked, int a_hands)
        {
            const bool asks = Len(a_asked) > 0.5f;
            if (asks && Dot(a_asked, m_dir) < -0.2f) {
                *this = {};   // taken away from it
            }
            if (a_hands == 0) {
                m_dir = asks && a_stops ? a_asked : m_dir;
                m_for = m_amount = 0.0f;
            } else if (a_hands > 0) {
                m_dir    = asks && a_stops ? a_asked : m_dir;
                m_amount = (std::min)(m_amount + a_dt / 0.6f, 1.0f);
            } else if (asks) {
                m_free = a_stops ? 0.0f : m_free + a_dt;
                m_for  = m_free > 0.5f ? 0.0f : m_for + (a_stops ? a_dt : 0.0f);
                m_dir  = a_stops ? a_asked : m_dir;
                if (m_for > 0.8f) {
                    m_amount = (std::min)(m_amount + a_dt / 0.8f, 1.0f);
                } else if (m_free > 0.5f) {
                    m_amount = (std::max)(m_amount - a_dt / 0.4f, 0.0f);
                }
            }
        }
        // Its hands are on something that way, whether anybody pushes on or not.
        void Face(const Vec3& a_toward) { m_dir = a_toward; }
        void Reset() { *this = {}; }
        [[nodiscard]] float Amount() const { return m_amount; }
        [[nodiscard]] Vec3  Toward() const { return m_dir; }   // the way it was last stopped by something; zero: taken away since

    private:
        float m_for = 0.0f, m_free = 0.0f, m_amount = 0.0f;
        Vec3  m_dir;
    };
    // How fast a scene is carried by itself, units a second: nearer (a_units more than 0) by whoever drives it, faster the harder, or
    // away by the arms that push it back. The last of it slowly.
    [[nodiscard]] inline float DriftSpeed(float a_units, float a_driven) { return (std::min)(a_units > 0.0f ? 8.0f + 16.0f * a_driven : 9.0f, 2.0f + 4.0f * std::fabs(a_units)); }
    // A body that its animation throws into something gives way at once, but not from nothing to full speed in a frame; and once it has,
    // the scene is not brought back in for a while: its farthest reach is what has to find room, not where it is in between.
    class GiveWay
    {
    public:
        // a_need: units it has to give (KeepOff). The units of that it gives now.
        float Update(float a_dt, float a_need, float a_scale)
        {
            const float want = (std::min)(a_need * 14.0f, 120.0f * a_scale);
            m_speed          = want > m_speed ? (std::min)(want, m_speed + 900.0f * a_scale * a_dt) : want;
            m_since          = a_need > 0.05f * a_scale ? 0.0f : m_since + a_dt;
            return (std::min)(m_speed * a_dt, a_need);
        }
        [[nodiscard]] bool Lately() const { return m_since < 4.0f; }
        void Reset() { *this = {}; }

    private:
        float m_speed = 0.0f, m_since = 99.0f;
    };
    struct WayStop
    {
        float allowed = 0.0f;       // world units
        int   body = -1, part = -1; // who stops it (-1: nobody)
        float dist = 0.0f;          // ... that far from what is there
        Vec3  face;                 // ... whose face points this way (unit, level; zero: not known)
        int   inside = 0;           // parts that are in something already and have no say
    };
    // How far the bodies may go along a_dir (unit, level) before a head, chest or hip comes within a_margin of something
    // solid. a_stepUp: what is no higher than this is stepped over (units at scale 1).
    [[nodiscard]] WayStop Clear(IWorld& a_world, const WayBody* a_bodies, int a_count, const Vec3& a_dir, float a_want, float a_margin, float a_stepUp);

    // A body that has come up to something and is rocked into it by its animation: how far the scene has to give way (world,
    // level). a_toward: the way it came up to it. a_gives: units it may be in it. Not a chest or head that leans on what is there.
    [[nodiscard]] Vec3 KeepOff(IWorld& a_world, const WayBody& a_body, const Vec3& a_toward, float a_stepUp, float a_gives = 2.0f);

    // The height a scene's body stands on: what is under its hips, but only when that is about where its clip stands. Hips
    // out past the edge of a bed have the room's floor under them, and the body is still on the bed. (0.1.28 in the game:
    // it was then read as a body 36 units up in the air, neither lying nor on its back, and the scene fell off the bed.)
    [[nodiscard]] inline float StandsOn(bool a_hit, float a_under, float a_baseZ, float a_most)
    {
        return a_hit && std::fabs(a_under - a_baseZ) <= a_most ? a_under : a_baseZ;
    }

    // The way round: when a_probe(a_dir, a_step) lets the scene go hardly at all, the nearest direction beside a_dir that is
    // open. a_probe(direction, units) says how many units it may go. a_side (kept by the caller): the side last taken.
    // Pushed straight at something flat it goes nowhere; the more it is met at a slant the faster it goes along it.
    struct WayRound
    {
        Vec3  dir;
        float step = 0.0f;
        float turned = 0.0f;        // degrees off the way asked
    };
    template <class Probe>
    [[nodiscard]] WayRound Round(const Vec3& a_dir, float a_step, int& a_side, Probe&& a_probe)
    {
        for (const float deg : { 20.0f, 40.0f, 60.0f, 75.0f }) {
            for (const int side : { a_side >= 0 ? 1 : -1, a_side >= 0 ? -1 : 1 }) {
                const float a = Rad(deg) * static_cast<float>(side), c = std::cos(a), n = std::sin(a);
                const Vec3  d{ a_dir.x * c + a_dir.y * n, -a_dir.x * n + a_dir.y * c, 0.0f };
                const float want = a_step * std::cos(a);
                if (const float can = a_probe(d, want); can >= 0.8f * want) {
                    a_side = side;
                    return { d, can, deg };
                }
            }
        }
        return { a_dir, 0.0f, 0.0f };
    }

    // ── one step of the mover ───────────────────────────────────────────────────────────────────────────────────
    enum class RoomKind : std::uint8_t
    {
        kHold,   // a hand holds on to something
        kEdge,   // the edge of what the scene is on: a way off it
        kFace    // the face of something: may be the side of a way onto it
    };
    struct WayRoom   // no further than a_room units along `toward` (world, unit, level)
    {
        Vec3        toward;
        float       room = 0.0f;
        const char* why = nullptr;
        RoomKind    kind = RoomKind::kHold;
    };
    struct WayInput
    {
        IWorld*          seen = nullptr;     // what stops a head, a chest or a hip
        IWorld*          ground = nullptr;   // what holds bodies up: collision only
        const WayBody*   bodies = nullptr;
        int              count = 0;
        const LevelBody* lie = nullptr;      // the same bodies for Level::Room; null: the sides of low things are not looked for
        int              lieCount = 0;
        const WayRoom*   rooms = nullptr;
        int              roomCount = 0;
        Vec3             middle;             // world: the scene's middle, at the height of the ground it stands on
        bool             haveGround = false;
        bool             resting = false;    // a body of the scene lies on what the scene is on
        float            scale = 1.0f, margin = 14.0f, stepUp = 36.0f, stepDown = 48.0f, restStep = 16.0f;
        bool             round = true;       // go round what is met at a slant
    };
    enum class WayWhy : std::uint8_t
    {
        kOpen, kSolid, kSide, kRoom, kNoGround, kUp, kDown
    };
    struct WayAnswer
    {
        Vec3    dir;                  // the way it goes (not the way asked, when it goes round something)
        float   step = 0.0f;          // units it may go
        float   turned = 0.0f;        // degrees off the way asked
        WayWhy  why = WayWhy::kOpen;  // what stops it on the way asked
        WayStop solid;                // kSolid: who, and how far from it
        int     room = -1;            // kRoom: which
        float   height = 0.0f;        // kUp, kDown: units
        bool    edge = false, face = false;   // stopped by the edge of what it is on; by the side of something
        bool    groundKnown = false;
        float   groundThere = 0.0f;   // the ground under the middle after the step
    };
    [[nodiscard]] WayAnswer Step(const WayInput& a_in, const Level& a_level, const Vec3& a_dir, float a_step, int& a_side);
}
