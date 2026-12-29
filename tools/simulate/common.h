// common.h
// Shared by all of them: a clip made by make_demo_clips.py or export_clip.py, and a world of boxes for rays.
#pragma once

#include "core/Brain.h"
#include "core/Gait.h"
#include "core/Rig.h"
#include "core/Scan.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace PFA::Core;

struct Clip
{
    int                       bones = 0, frames = 0;
    float                     duration = 0.0f;
    std::vector<std::int16_t> parents;
    std::vector<std::string>  names;
    std::vector<float>        data;   // frames * bones * 7
};

inline bool Load(const char* a_path, Clip& c)
{
    std::ifstream in(a_path, std::ios::binary);
    std::string   line, tag;
    int           version = 0;
    if (!std::getline(in, line)) {
        return false;
    }
    std::istringstream head(line);
    head >> tag >> version >> c.bones >> c.frames >> c.duration;
    const bool binary = tag == "PFA_CLIPB";   // the same, with the frames as raw 32-bit floats after the names
    if ((tag != "PFA_CLIP" && !binary) || c.bones <= 0 || c.bones > kMaxBones || c.frames <= 0) {
        return false;
    }
    for (int i = 0; i < c.bones; ++i) {
        std::getline(in, line);
        const auto sp = line.find(' ');
        c.parents.push_back(static_cast<std::int16_t>(std::stoi(line.substr(0, sp))));
        c.names.push_back(line.substr(sp + 1));
    }
    c.data.resize(static_cast<std::size_t>(c.frames) * static_cast<std::size_t>(c.bones) * 7);
    if (binary) {
        in.read(reinterpret_cast<char*>(c.data.data()), static_cast<std::streamsize>(c.data.size() * sizeof(float)));
        return in.gcount() == static_cast<std::streamsize>(c.data.size() * sizeof(float));
    }
    for (auto& v : c.data) {
        in >> v;
    }
    return static_cast<bool>(in);
}

inline void Sample(const Clip& c, float a_time, Pose& a_out)
{
    const float f  = std::fmod(a_time, c.duration) / c.duration * static_cast<float>(c.frames - 1);
    const int   i0 = static_cast<int>(f), i1 = (std::min)(i0 + 1, c.frames - 1);
    const float u  = f - static_cast<float>(i0);
    for (int b = 0; b < c.bones; ++b) {
        const float* p = &c.data[(static_cast<std::size_t>(i0) * static_cast<std::size_t>(c.bones) + static_cast<std::size_t>(b)) * 7];
        const float* q = &c.data[(static_cast<std::size_t>(i1) * static_cast<std::size_t>(c.bones) + static_cast<std::size_t>(b)) * 7];
        a_out.t[static_cast<std::size_t>(b)] = Lerp(Vec3{ p[0], p[1], p[2] }, Vec3{ q[0], q[1], q[2] }, u);
        a_out.r[static_cast<std::size_t>(b)] = QNorm(QSlerp(Quat{ p[3], p[4], p[5], p[6] }, Quat{ q[3], q[4], q[5], q[6] }, u));
    }
}

struct Box
{
    Vec3 lo, hi;
};
struct BoxWorld : IWorld
{
    std::vector<Box> boxes{ { { -5000, -5000, -50 }, { 5000, 5000, 0 } } };
    SurfaceHit Cast(const Vec3& from, const Vec3& dir, float dist) override
    {
        SurfaceHit best;
        best.dist = dist;
        for (const auto& b : boxes) {
            float       t0 = 0.0f, t1 = best.dist;
            int         axis = -1;
            bool        miss = false;
            const float o[3] = { from.x, from.y, from.z }, d[3] = { dir.x, dir.y, dir.z };
            const float lo[3] = { b.lo.x, b.lo.y, b.lo.z }, hi[3] = { b.hi.x, b.hi.y, b.hi.z };
            for (int a = 0; a < 3 && !miss; ++a) {
                if (std::fabs(d[a]) < 1e-9f) {
                    miss = o[a] < lo[a] || o[a] > hi[a];
                    continue;
                }
                float n = (lo[a] - o[a]) / d[a], f = (hi[a] - o[a]) / d[a];
                if (n > f) {
                    std::swap(n, f);
                }
                if (n > t0) {
                    t0   = n;
                    axis = a;
                }
                t1   = (std::min)(t1, f);
                miss = t0 > t1;
            }
            if (miss || axis < 0) {
                continue;
            }
            best.hit    = true;
            best.dist   = t0;
            best.point  = from + dir * t0;
            best.normal = {};
            (axis == 0 ? best.normal.x : axis == 1 ? best.normal.y : best.normal.z) = d[axis] > 0 ? -1.0f : 1.0f;
        }
        return best;
    }
    float Ground(const Vec3& at)
    {
        const auto h = Cast(at + Vec3{ 0, 0, 60 }, Vec3{ 0, 0, -1 }, 400.0f);
        return h.hit ? h.point.z : at.z;
    }
};

