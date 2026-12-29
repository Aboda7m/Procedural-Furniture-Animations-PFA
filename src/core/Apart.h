// Apart.h
// Bodies and solid things kept apart: a scene that begins (or is given a new stage) with a body through a wall is shifted out
// of it, turning a scene does not swing a body into anything, and an arm or a leg that the animation puts through a wall
// ends at it. No game types: tests/core_tests.cpp and tools/simulate/apart.cpp run it.
#pragma once

#include "core/Level.h"
#include "core/Rig.h"
#include "core/Scan.h"

namespace PFA::Core
{
    struct OutOf
    {
        Vec3  by;                 // world, level: the way the whole scene has to go
        int   parts = 0;          // hips, chests, heads, knees and feet that were through something
        float deep = 0.0f;        // units the deepest of them was past the surface
        float left = 0.0f;        // ... and is after that
    };
    // The level shift that takes every body out of what it is through. The side most of the parts can see each other on is
    // taken for the right one. Nothing when there is no such shift within a_most units, or it would take a body that lies on
    // something off it.
    [[nodiscard]] OutOf FindWayOut(IWorld& a_world, const LevelBody* a_bodies, int a_count, float a_scale, float a_most = 90.0f);

    // The scene turned by a_turn (radians, counter-clockwise from above) about a_pivot: how far it has to give way at the same
    // time so that no part comes into what is beside it. Zero: it turns freely.
    [[nodiscard]] Vec3 GiveToTurn(IWorld& a_world, const LevelBody* a_bodies, int a_count, const Vec3& a_pivot, float a_turn, float a_scale);

    // The arms and legs of one body, after everything else has had its say: those nothing else drives.
    class Limbs
    {
    public:
        struct Input
        {
            const Feedback* feedback = nullptr;
            IWorld*         world = nullptr;
            float           dt = 0.0f;
            bool            handBusy[2] = { false, false };   // it holds, or is joined to, a partner
            bool            hasFloor = false;
            float           floorZ = 0.0f;                    // world height of what the body stands on
        };
        void Reset() { *this = {}; }
        void Update(const Input& a_in, Command& a_cmd);
        [[nodiscard]] bool Arm(int a_side) const { return m_on[a_side]; }
        [[nodiscard]] bool Leg(int a_side) const { return m_on[2 + a_side]; }

    private:
        bool Hold(int a_limb, IWorld& a_world, Vec3 a_root, Vec3 a_from, const Vec3& a_end, float a_low, float a_skin, float a_dt, Vec3& a_at);
        bool  m_on[4] = {};
        Vec3  m_point[4], m_normal[4];   // the surface each was last stopped by
        Vec3  m_give[4];                 // how far each is held from where the animation has it
        float m_age[4] = {};
    };
}
