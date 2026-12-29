// bump.cpp
// How strongly a scene moves and what that does at a wall (core/Bump), asked of the whole library: every stage with two bodies or
// more is brought up to a wall with its first body's front, back and (lying) head, as core/Way does it, and left there. The
// same run gives what it was without the bump: the scene stays where KeepOff has left it.
//
//   g++ -std=c++20 -O2 -I src -I tools/simulate tools/simulate/bump.cpp src/core/*.cpp -o bump
//   ./bump <list.txt> <rows.csv>      PFA_FPS=60; PFA_STRENGTH=1; PFA_DUMP=<file>: every frame of it
//
// id,wall (front, back, head),lying,fastest they close on each other in any direction,and towards the wall (units a second, middle of
// the peaks of each second),closings a second,travel of the scene towards the wall: before, after (units, to and fro),bumps a second,
// speed of them,skin in the wall at most: before, after,with the controls pushing on: travel, skin,most it may give,largest change of
// speed in a frame (units a second),travel after it stopped going (units after 3 seconds)
#include "common.h"
#include <array>
#include "core/Bump.h"

struct Actor
{
    Clip     clip;
    Skeleton sk;
    Vec3     offT;
    Quat     offQ;
};

static float Middle(std::vector<float> v)
{
    if (v.empty()) {
        return 0.0f;
    }
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
}

int main(int argc, char** argv)
{
    if (argc < 3) {
        std::printf("usage: bump <list.txt> <rows.csv>\n");
        return 2;
    }
    const auto    env = [](const char* n, float d) { return std::getenv(n) ? static_cast<float>(std::atof(std::getenv(n))) : d; };
    const float   fps = env("PFA_FPS", 60.0f), dt = 1.0f / fps, strength = env("PFA_STRENGTH", 1.0f), pad = 5.0f;
    std::FILE*    dump = std::getenv("PFA_DUMP") ? std::fopen(std::getenv("PFA_DUMP"), "w") : nullptr;
    std::ifstream list(argv[1]);
    std::FILE*    out = std::fopen(argv[2], "w");
    std::string   line;
    while (std::getline(list, line)) {
        std::vector<std::string> parts;
        std::istringstream       ss(line);
        for (std::string p; std::getline(ss, p, '|');) {
            parts.push_back(p);
        }
        if (parts.size() < 3) {
            continue;
        }
        std::vector<Actor> actors(parts.size() - 1);
        bool               ok = true;
        for (std::size_t i = 0; i < actors.size() && ok; ++i) {
            if (const auto at = parts[i + 1].rfind('@'); at != std::string::npos) {
                float side = 0, forward = 0, up = 0, turn = 0;
                if (std::sscanf(parts[i + 1].c_str() + at + 1, "%f,%f,%f,%f", &side, &forward, &up, &turn) == 4) {
                    actors[i].offT = { side, forward, up };
                    actors[i].offQ = QAxis({ 0, 0, 1 }, -Rad(turn));
                }
                parts[i + 1].resize(at);
            }
            auto& c = actors[i].clip;
            ok      = Load(parts[i + 1].c_str(), c) && BuildSkeleton(actors[i].sk, c.bones, c.parents.data(), [&](int k) { return std::string_view(c.names[static_cast<std::size_t>(k)]); });
        }
        if (!ok) {
            continue;
        }
        // where the bodies are, every frame of the run, in the scene's own space
        const int                      frames = static_cast<int>(fps * 18.0f);
        const Actor&                   A = actors[0];
        std::vector<Vec3>              hips(actors.size() * static_cast<std::size_t>(frames));
        std::vector<std::array<Vec3, 3>> part(static_cast<std::size_t>(frames));
        const auto                     I = [&](const Actor& a, int b) { return static_cast<std::size_t>(a.sk.id[static_cast<std::size_t>(b)]); };
        thread_local Pose              pose;
        thread_local World             w;
        Vec3                           across, up;
        for (int f = 0; f < frames; ++f) {
            for (std::size_t i = 0; i < actors.size(); ++i) {
                Sample(actors[i].clip, static_cast<float>(f) * dt, pose);
                Fk(actors[i].sk, pose, Frame{ actors[i].offQ, actors[i].offT }, w);
                hips[static_cast<std::size_t>(f) * actors.size() + i] = w.p[I(actors[i], kPelvis)];
                if (i == 0) {
                    part[static_cast<std::size_t>(f)] = { w.p[I(A, kPelvis)], w.p[I(A, kSpine2)], w.p[I(A, kHead)] };
                    across = across + (w.p[I(A, kUpperArmR)] - w.p[I(A, kUpperArm)]) * (1.0f / static_cast<float>(frames));
                    up     = up + (w.p[I(A, kHead)] - w.p[I(A, kPelvis)]) * (1.0f / static_cast<float>(frames));
                }
            }
        }
        const Vec3 front = Norm(Cross(up, across));   // (Skyrim: x to the right, y ahead, z up)
        const bool lying = std::fabs(up.z) < 0.5f * Len(up);
        Vec3       level{ front.x, front.y, 0 };
        const bool faces = Len(level) > 0.35f;
        level            = faces ? Norm(level) : Vec3{};
        struct Way { const char* name; Vec3 dir; };
        std::vector<Way> ways;
        if (faces) {
            ways.push_back({ "front", level });
            ways.push_back({ "back", level * -1.0f });
        }
        if (lying) {
            ways.push_back({ "head", Norm(Vec3{ up.x, up.y, 0 }) });
        }
        for (const Way& way : ways) {
            // (the world turned instead of the scene: a wall whose free side looks back along the way)
            struct Wall final : IWorld
            {
                Vec3  n;
                float at = 0.0f;   // along -n
                SurfaceHit Cast(const Vec3& a_from, const Vec3& a_dir, float a_dist) override
                {
                    SurfaceHit  h;
                    const float to = -Dot(a_dir, n), gap = at + Dot(a_from, n);
                    if (to > 1e-4f && gap >= 0.0f && gap / to <= a_dist) {
                        h.hit    = true;
                        h.dist   = gap / to;
                        h.point  = a_from + a_dir * h.dist;
                        h.normal = n;
                    }
                    return h;
                }
            } wall;
            wall.n = way.dir * -1.0f;
            float far0 = -1e9f;
            for (const auto& p : part) {
                for (const auto& q : p) {
                    far0 = (std::max)(far0, Dot(q, way.dir));
                }
            }
            wall.at = far0 + 40.0f;
            Bump  bump;
            Vec3  pos, old;   // the scene with the bump, and as it was before there was one
            float oldAt = 0;
            float beforeIn = 0, afterIn = 0, beforeGo = 0, afterGo = 0, pushIn = 0, pushGo = 0, most = 0, jerk = 0, lastV = 0, lastAt = 0, hitSum = 0, rest = 0, low = 99, high = -99;
            int   hits0 = 0, hits = 0, closings = 0, lastHits = 0;
            bool  stood = false, over = false;
            float since = 0;
            std::vector<float> any, along;
            float topAny = 0, topAlong = 0, second = 0;
            for (int f = 0; f < frames; ++f) {
                const float t = static_cast<float>(f) * dt;
                const auto  F = static_cast<std::size_t>(f);
                WayBody     b, was;
                b.forward = was.forward = faces ? level : Vec3{};
                b.press = was.press = 1.0f;
                b.baseZ = was.baseZ = -1000.0f;   // (nothing here is stepped over)
                const auto stand = [&](WayBody& a_b, Vec3& a_pos, float a_gives) {
                    const auto put = [&] {
                        for (int k = 0; k < 3; ++k) {
                            a_b.part[k] = part[F][static_cast<std::size_t>(k)] + a_pos;
                        }
                    };
                    put();
                    const Vec3 off = KeepOff(wall, a_b, way.dir, 36.0f, a_gives);
                    if (t < 6.0f) {
                        a_pos = a_pos + way.dir * Clear(wall, &a_b, 1, way.dir, 60.0f * dt, 14.0f, 36.0f).allowed;
                    }
                    const float ol = Len(off);
                    a_pos          = a_pos + (ol > 120.0f * dt ? off * (120.0f * dt / ol) : off);
                    put();
                };
                stand(was, old, 2.0f);
                stand(b, pos, 0.3f);
                const float oldRoom = GapTo(wall, was, way.dir, pad, 36.0f).room;
                Bump::Input in;
                std::vector<Vec3> now(actors.size());
                for (std::size_t i = 0; i < actors.size(); ++i) {
                    now[i] = hips[(t < 15.0f ? F : static_cast<std::size_t>(15.0f * fps)) * actors.size() + i] + pos;
                }
                in.dt       = dt;
                in.toward   = way.dir;
                in.hips     = now.data();
                in.count    = static_cast<int>(now.size());
                in.front    = 0;
                in.gap      = GapTo(wall, b, way.dir, pad, 36.0f);
                in.pushing  = t > 12.0f && t < 15.0f;
                in.strength = strength;
                const float at = bump.Update(in);
                if (dump) {
                    std::fprintf(dump, "%s,%s,%.4f,%.3f,%.3f,%.3f,%.3f,%.2f\n", parts[0].c_str(), way.name, t, oldRoom, in.gap.room, in.gap.give, at, bump.Closing());
                }
                if (f > 0 && t < 15.0f) {   // what they do, measured apart from core/Bump
                    float vAny = 0, vAlong = 0;
                    for (std::size_t i = 1; i < actors.size(); ++i) {
                        const Vec3 a1 = hips[F * actors.size()] - hips[F * actors.size() + i], a0 = hips[(F - 1) * actors.size()] - hips[(F - 1) * actors.size() + i], v = (a1 - a0) * fps;
                        if (Len(a1 - a0) < 15.0f && Len(a1) < 70.0f) {
                            vAny   = (std::max)(vAny, Len(v));
                            vAlong = (std::max)(vAlong, -(Dot(a1, way.dir) >= 0 ? 1.0f : -1.0f) * Dot(v, way.dir));
                        }
                    }
                    topAny   = (std::max)(topAny, vAny);
                    topAlong = (std::max)(topAlong, vAlong);
                    over     = vAlong > 8.0f ? true : over;
                    if (over && vAlong < 0.0f) {
                        over = false;
                        ++closings;
                    }
                    if ((second += dt) > 1.0f) {
                        any.push_back(topAny);
                        along.push_back(topAlong);
                        topAny = topAlong = second = 0.0f;
                    }
                }
                const float v = (at - lastAt) / dt;
                if (t > 6.0f) {
                    if (!stood) {
                        stood  = true;
                        hits0  = bump.Hits();
                        oldAt  = Dot(old, way.dir);
                    }
                    jerk = (std::max)(jerk, std::fabs(v - lastV));
                    most = (std::max)(most, in.gap.give);
                    if (t < 12.0f) {
                        beforeIn = (std::max)(beforeIn, -oldRoom);
                        afterIn  = (std::max)(afterIn, at - in.gap.room);
                        beforeGo = (std::max)(beforeGo, std::fabs(Dot(old, way.dir) - oldAt));
                        low      = (std::min)(low, at);
                        high     = (std::max)(high, at);
                        afterGo  = high - low;
                        hits     = bump.Hits() - hits0;
                        if (bump.Hits() != lastHits) {
                            hitSum += bump.HitAt();
                        }
                        since += dt;
                    } else if (t < 15.0f) {
                        pushIn = (std::max)(pushIn, at - in.gap.room);
                        pushGo = (std::max)(pushGo, at);
                    }
                    rest = at;
                }
                lastHits = bump.Hits();
                lastV    = v;
                lastAt   = at;
            }
            std::fprintf(out, "%s,%s,%d,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.2f\n", parts[0].c_str(), way.name, lying ? 1 : 0, Middle(any), Middle(along), static_cast<float>(closings) / 15.0f, beforeGo, afterGo,
                static_cast<float>(hits) / 6.0f, hits ? hitSum / static_cast<float>(hits) : 0.0f, beforeIn, afterIn, pushGo, pushIn, most, jerk, rest);
        }
    }
    std::fclose(out);
}
