// Math.h
// Small vector / quaternion maths for the limb driver. No game types: tests/core_tests.cpp runs it outside the game.
// Conventions (the same as the offline prototypes): the body frame has +X to the
// actor's right, +Y forward, +Z up; angles in degrees unless a name says otherwise; quaternions rotate column vectors.
#pragma once

#include <algorithm>
#include <cmath>

namespace PFA::Core
{
    inline constexpr float kPi = 3.14159265358979f;
    [[nodiscard]] inline float Rad(float a_deg) { return a_deg * kPi / 180.0f; }
    [[nodiscard]] inline float Deg(float a_rad) { return a_rad * 180.0f / kPi; }

    struct Vec3
    {
        float x = 0.0f, y = 0.0f, z = 0.0f;
    };
    [[nodiscard]] inline Vec3  operator+(const Vec3& a, const Vec3& b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
    [[nodiscard]] inline Vec3  operator-(const Vec3& a, const Vec3& b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
    [[nodiscard]] inline Vec3  operator*(const Vec3& a, float s) { return { a.x * s, a.y * s, a.z * s }; }
    [[nodiscard]] inline float Dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
    [[nodiscard]] inline Vec3  Cross(const Vec3& a, const Vec3& b) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
    [[nodiscard]] inline float Len(const Vec3& a) { return std::sqrt(Dot(a, a)); }
    [[nodiscard]] inline Vec3  Norm(const Vec3& a)
    {
        const float l = Len(a);
        return l > 1e-8f ? a * (1.0f / l) : Vec3{};
    }
    [[nodiscard]] inline Vec3 Lerp(const Vec3& a, const Vec3& b, float t) { return a + (b - a) * t; }
    [[nodiscard]] inline bool Finite(const Vec3& a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }

    struct Quat
    {
        float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f;
    };
    [[nodiscard]] inline Quat QMul(const Quat& a, const Quat& b)
    {
        return { a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z };
    }
    [[nodiscard]] inline Quat QConj(const Quat& q) { return { -q.x, -q.y, -q.z, q.w }; }
    [[nodiscard]] inline Quat QNorm(const Quat& q)
    {
        const float l = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        return l > 1e-8f ? Quat{ q.x / l, q.y / l, q.z / l, q.w / l } : Quat{};
    }
    [[nodiscard]] inline Vec3 QRot(const Quat& q, const Vec3& v)
    {
        const Vec3 u{ q.x, q.y, q.z };
        const Vec3 t = Cross(u, v) * 2.0f;
        return v + t * q.w + Cross(u, t);
    }
    [[nodiscard]] inline Quat QAxis(const Vec3& a_axis, float a_radians)
    {
        const Vec3  n = Norm(a_axis);
        const float s = std::sin(a_radians * 0.5f);
        return { n.x * s, n.y * s, n.z * s, std::cos(a_radians * 0.5f) };
    }
    // shortest rotation taking a_from to a_to
    [[nodiscard]] inline Quat QFromTo(const Vec3& a_from, const Vec3& a_to)
    {
        const Vec3  a = Norm(a_from), b = Norm(a_to);
        const float d = Dot(a, b);
        if (d > 0.999999f) {
            return {};
        }
        if (d < -0.999999f) {
            Vec3 axis = Cross(Vec3{ 1, 0, 0 }, a);
            if (Len(axis) < 1e-4f) {
                axis = Cross(Vec3{ 0, 1, 0 }, a);
            }
            return QAxis(axis, kPi);
        }
        const Vec3 c = Cross(a, b);
        return QNorm({ c.x, c.y, c.z, 1.0f + d });
    }
    [[nodiscard]] inline Quat QSlerp(const Quat& a, const Quat& b0, float t)
    {
        Quat  b = b0;
        float d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
        if (d < 0.0f) {
            b = { -b.x, -b.y, -b.z, -b.w };
            d = -d;
        }
        if (d > 0.9995f) {
            return QNorm({ a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t });
        }
        const float th = std::acos(std::clamp(d, -1.0f, 1.0f));
        const float s  = std::sin(th);
        const float wa = std::sin((1.0f - t) * th) / s, wb = std::sin(t * th) / s;
        return { a.x * wa + b.x * wb, a.y * wa + b.y * wb, a.z * wa + b.z * wb, a.w * wa + b.w * wb };
    }
    // radians between two rotations
    [[nodiscard]] inline float QAngle(const Quat& a, const Quat& b)
    {
        const float d = std::fabs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w);
        return 2.0f * std::acos(std::clamp(d, 0.0f, 1.0f));
    }
    // row-major 3x3 (NiMatrix3::entry) <-> quaternion
    [[nodiscard]] inline Quat QFromRows(const float m[3][3])
    {
        const float tr = m[0][0] + m[1][1] + m[2][2];
        Quat        q;
        if (tr > 0.0f) {
            const float s = std::sqrt(tr + 1.0f) * 2.0f;
            q = { (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, 0.25f * s };
        } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
            const float s = std::sqrt(1.0f + m[0][0] - m[1][1] - m[2][2]) * 2.0f;
            q = { 0.25f * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s };
        } else if (m[1][1] > m[2][2]) {
            const float s = std::sqrt(1.0f + m[1][1] - m[0][0] - m[2][2]) * 2.0f;
            q = { (m[0][1] + m[1][0]) / s, 0.25f * s, (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s };
        } else {
            const float s = std::sqrt(1.0f + m[2][2] - m[0][0] - m[1][1]) * 2.0f;
            q = { (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25f * s, (m[1][0] - m[0][1]) / s };
        }
        return QNorm(q);
    }
    // the rotation whose columns are the unit vectors x, y, z
    [[nodiscard]] inline Quat QFromBasis(const Vec3& x, const Vec3& y, const Vec3& z)
    {
        const float m[3][3] = { { x.x, y.x, z.x }, { x.y, y.y, z.y }, { x.z, y.z, z.z } };
        return QFromRows(m);
    }

    // The prototypes' helpers: pitch = forward bend (head towards +Y), yaw about +Z.
    [[nodiscard]] inline Quat PitchQ(float a_deg) { return QAxis({ 1, 0, 0 }, -Rad(a_deg)); }
    [[nodiscard]] inline Quat YawQ(float a_deg) { return QAxis({ 0, 0, 1 }, Rad(a_deg)); }
    [[nodiscard]] inline float Smooth(float t)
    {
        t = std::clamp(t, 0.0f, 1.0f);
        return t * t * (3.0f - 2.0f * t);
    }
    // share of the way to go this frame for an ease that covers a_perFrame30 of the gap per 1/30 s
    [[nodiscard]] inline float EaseShare(float a_perFrame30, float a_dt)
    {
        return 1.0f - std::pow(1.0f - std::clamp(a_perFrame30, 0.0f, 0.999f), a_dt * 30.0f);
    }
    [[nodiscard]] inline float Wrap180(float a_deg)
    {
        a_deg = std::fmod(a_deg + 180.0f, 360.0f);
        return (a_deg < 0.0f ? a_deg + 360.0f : a_deg) - 180.0f;
    }

    // Critically damped follow (exact step), so nothing snaps.
    struct Spring
    {
        float x = 0.0f, v = 0.0f;
        float Step(float a_target, float a_dt, float a_speed)
        {
            const float d = x - a_target;
            const float e = std::exp(-a_speed * a_dt);
            const float t = (v + d * a_speed) * a_dt;
            v             = (v - t * a_speed) * e;
            x             = a_target + (d + t) * e;
            return x;
        }
    };

    // Two-bone IK: joint positions for shoulder -> elbow -> wrist. The wrist stops short when the target is beyond
    // a_maxShare of the limb, and never comes closer than a_minShare of it (that is where elbows flip).
    struct TwoBone
    {
        Vec3 elbow, wrist;
        bool clamped = false;
    };
    [[nodiscard]] inline TwoBone SolveTwoBone(const Vec3& a_shoulder, const Vec3& a_target, const Vec3& a_pole, float a_l1, float a_l2,
        float a_minShare = 0.45f, float a_maxShare = 0.999f)
    {
        TwoBone     r;
        const Vec3  a   = a_target - a_shoulder;
        const float d0  = Len(a);
        const Vec3  dir = d0 > 1e-4f ? a * (1.0f / d0) : Vec3{ 0, 1, 0 };
        const float L   = a_l1 + a_l2;
        const float d   = std::clamp(d0, (std::max)(a_minShare * L, std::fabs(a_l1 - a_l2) + 1e-3f), a_maxShare * L);
        r.clamped       = std::fabs(d - d0) > 0.01f;
        const float along = (a_l1 * a_l1 - a_l2 * a_l2 + d * d) / (2.0f * d);
        const float h     = std::sqrt((std::max)(0.0f, a_l1 * a_l1 - along * along));
        Vec3        p     = a_pole - dir * Dot(a_pole, dir);
        if (Len(p) < 1e-4f) {
            p = Vec3{ 0, 0, -1 } - dir * (-dir.z);
            if (Len(p) < 1e-4f) {
                p = Cross(dir, Vec3{ 1, 0, 0 });
            }
        }
        p       = Norm(p);
        r.elbow = a_shoulder + dir * along + p * h;
        r.wrist = a_shoulder + dir * d;
        return r;
    }
}
