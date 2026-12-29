// offbed.cpp
// Off a bed and back onto it, asked of the whole library: every stage with somebody lying or sitting on the ground is
// put in the middle of a bed (110 by 170, 37 high unless said otherwise) and asked to go on, each of four ways, the way
// a player does. The mover is scene mode's in short: no further than the rooms the bodies offer, no drop under the
// scene's middle of more than 16 while somebody rests. core/Level takes it from there. Once down it is carried 40 units
// on, and then asked back until it is on the bed again. One row per stage and way.
//
//   g++ -std=c++20 -O1 -I src -I tools/simulate tools/simulate/offbed.cpp src/core/*.cpp -o offbed
//   ./offbed <list.txt> <rows.csv> [bed height]      PFA_WALL=<units>: a wall that far from the bed on every side
//
// id,actors,way,off (1 down, 2 taken back, 0 nothing),seconds,gone,trunk in the bed on the way,leg in it once down,
// lowest foot or hip under the floor,on (1 back on it, 2 taken back, 0 nothing),seconds,trunk in it going up,hips over it at the end,fastest up or down,hips in the air (s)
#include "common.h"
#include "core/BackRest.h"
#include "core/Gait.h"
#include "core/Joins.h"
#include "core/Level.h"

namespace
{
    constexpr float kDt = 1.0f / 60.0f;

    struct Actor
    {
        Clip        clip;
        Vec3        offT;
        Quat        offQ;
        Skeleton    sk;
        SolverState st;
        Feedback    fb;
        Command     cmd;
        Gait        gait;
        BackRest    rest;
        BackRest::Yield yield;
        Joins       joins;
        World       world, clipWorld;
    };
    struct Result
    {
        bool  rested = false;
        int   off = 0, on = 0;
        float offTime = 0, onTime = 0, gone = 0, trunkIn = 0, legIn = 0, trunkUp = 0, under = 0, fast = 0, air = 0;
        bool  hipsOn = false;
    };

    Result Run(std::vector<Actor> actors, float a_top, int a_way, float a_wall)
    {
        const auto I = [](const Actor& A, int b) { return static_cast<std::size_t>(A.sk.id[static_cast<std::size_t>(b)]); };
        Result     res;
        Quat       turn;
        Vec3       mid, along;
        float      n = 0.0f;
        for (auto& A : actors) {   // the middle of the bodies on the middle of the bed, the first one's trunk along it
            thread_local Pose pose;
            World             w;
            Sample(A.clip, 0.0f, pose);
            Fk(A.sk, pose, Frame{ A.offQ, A.offT }, w);
            for (int b : { kPelvis, kSpine2, kCalf, kCalfR }) {
                mid = mid + w.p[I(A, b)];
                n += 1.0f;
            }
            if (&A == &actors[0]) {
                along = w.p[I(A, kSpine2)] - w.p[I(A, kPelvis)];
            }
        }
        mid  = mid * (1.0f / n);
        turn = QAxis({ 0, 0, 1 }, std::atan2(along.x, along.y));
        BoxWorld world;
        world.boxes.clear();
        world.boxes.push_back({ { -5000, -5000, -a_top - 50 }, { 5000, 5000, -a_top } });
        const float X = 55.0f, Y = 85.0f;
        world.boxes.push_back({ { -X, -Y, -a_top }, { X, Y, 0 } });
        if (a_wall > 0.0f) {
            world.boxes.push_back({ { -X - a_wall - 20, -600, -a_top }, { -X - a_wall, 600, 250 } });
            world.boxes.push_back({ { X + a_wall, -600, -a_top }, { X + a_wall + 20, 600, 250 } });
            world.boxes.push_back({ { -600, -Y - a_wall - 20, -a_top }, { 600, -Y - a_wall, 250 } });
            world.boxes.push_back({ { -600, Y + a_wall, -a_top }, { 600, Y + a_wall + 20, 250 } });
        }
        const Vec3 ways[4] = { { 0, 1, 0 }, { 0, -1, 0 }, { 1, 0, 0 }, { -1, 0, 0 } };
        const Vec3 way     = ways[a_way];
        const auto inBed   = [&](const Vec3& p) { return p.z < 0.0f ? (std::max)(0.0f, (std::min)({ X - std::fabs(p.x), Y - std::fabs(p.y), -p.z })) : 0.0f; };
        const auto overBed = [&](const Vec3& p) { return std::fabs(p.x) < X && std::fabs(p.y) < Y; };
        if (actors.size() > 1) {
            std::vector<JoinWatch>  watch(actors.size());
            std::vector<JoinPoints> at(actors.size());
            float                   length = 0.0f;
            for (const auto& A : actors) {
                length = (std::max)(length, A.clip.duration);
            }
            for (float t = 0.0f; t < (std::min)(length, JoinWatch::kLatch - 0.1f); t += 1.0f / 30.0f) {
                for (std::size_t a = 0; a < actors.size(); ++a) {
                    thread_local Pose pose;
                    World             w;
                    Sample(actors[a].clip, t, pose);
                    Fk(actors[a].sk, pose, Frame{ actors[a].offQ, actors[a].offT }, w);
                    at[a] = JoinPointsOf(actors[a].sk, w);
                }
                for (std::size_t a = 0; a < actors.size(); ++a) {
                    std::vector<JoinPoints> others;
                    for (std::size_t o = 0; o < actors.size(); ++o) {
                        if (o != a) {
                            others.push_back(at[o]);
                        }
                    }
                    watch[a].Update(at[a], others.data(), static_cast<int>(others.size()), 0.0f);
                }
            }
            for (std::size_t a = 0; a < actors.size(); ++a) {
                actors[a].joins = watch[a].Get();
            }
        }
        Vec3  pos = QRot(turn, mid) * -1.0f, velocity, middle;
        pos.z = 0.0f;
        float sinceMoved = 99.0f, carried = 0.0f, phaseTime = 0.0f, settled = 0.0f;
        Level level;
        int   phase = 0;   // 0 asked off, 1 carried on along the floor, 2 left, 3 asked back, 4 done
        bool  was = false;
        for (float time = 0.0f; time < 60.0f && phase != 4; time += kDt) {
            for (auto& A : actors) {
                Frame f;
                f.q = QNorm(QMul(turn, A.offQ));
                f.t = QRot(turn, A.offT) + pos;
                Xf mw;
                mw.q               = f.q;
                mw.t               = f.t;
                A.cmd.modelToWorld = mw;
                A.cmd.hasFloor     = true;
                A.cmd.floorZ       = pos.z;
                thread_local Pose pose, clipPose;
                Sample(A.clip, time, clipPose);
                pose = clipPose;
                Solve(A.sk, pose, A.cmd, A.st, A.fb, kDt);
                Pose game = clipPose;
                if (Writes(A.st)) {
                    for (int b = 0; b < kBoneCount; ++b) {
                        const int i = A.sk.id[static_cast<std::size_t>(b)];
                        if (i >= 0 && Writes(A.st, b)) {
                            game.r[static_cast<std::size_t>(i)] = pose.r[static_cast<std::size_t>(i)];
                        }
                    }
                    if (WritesShift(A.st)) {
                        game.t[I(A, kCOM)] = pose.t[I(A, kCOM)];
                    }
                }
                Fk(A.sk, game, f, A.world);
                Fk(A.sk, clipPose, f, A.clipWorld);
            }
            bool anyRests = false;
            for (auto& A : actors) {
                anyRests = anyRests || A.gait.Rests();
            }
            res.rested = res.rested || (time < 0.5f && anyRests);
            if (time > 0.5f && !res.rested) {
                return res;
            }
            // ── what is seen ──
            float hang = 0.0f;
            for (auto& A : actors) {
                for (int b : { kPelvis, kSpine2, kUpperArm, kUpperArmR, kHead }) {
                    float& deepest = phase >= 3 ? res.trunkUp : res.trunkIn;
                    deepest        = (std::max)(deepest, inBed(A.world.p[I(A, b)]));
                }
                if (phase == 2 && settled > 0.8f) {
                    for (int b : { kCalf, kCalfR, kFoot, kFootR }) {
                        res.legIn = (std::max)(res.legIn, inBed(A.world.p[I(A, b)]));
                    }
                    for (int b : { kPelvis, kFoot, kFootR, kCalf, kCalfR }) {
                        res.under = (std::max)(res.under, -a_top - A.world.p[I(A, b)].z);
                    }
                }
                const Vec3 p = A.world.p[I(A, kPelvis)];
                hang         = A.gait.Rests() && !overBed(p) && p.z > -a_top + 30.0f ? 1.0f : hang;
            }
            res.air += phase == 0 ? hang * kDt : 0.0f;
            // ── the player ──
            Vec3 asked;
            if (time > 0.6f && phase == 0) {
                asked = way * 45.0f;
            } else if (phase == 1) {
                asked = way * 45.0f;
            } else if (phase == 3) {
                asked = way * -45.0f;
            }
            // ── the mover ──
            std::vector<LevelBody> bodies;
            middle = {};
            for (auto& A : actors) {
                LevelBody b;
                b.rests    = A.gait.Rests();
                b.baseZ    = pos.z + A.offT.z;
                b.pelvis   = A.world.p[I(A, kPelvis)];
                b.head     = A.world.p[I(A, kHead)];
                for (int s = 0; s < 2; ++s) {
                    b.shoulder[s] = A.world.p[I(A, kUpperArm + s)];
                    b.knee[s]     = A.world.p[I(A, kCalf + s)];
                    b.foot[s]     = A.world.p[I(A, kFoot + s)];
                    b.down[s]     = A.gait.Down(s) && !A.gait.Reaching(s);
                }
                b.drop = A.rest.Drop();
                bodies.push_back(b);
                middle = middle + pos + QRot(turn, A.offT);
            }
            middle              = middle * (1.0f / static_cast<float>(actors.size()));
            const float sp      = Len(asked);
            const Vec3  dir     = sp > 0.0f ? asked * (1.0f / sp) : Vec3{};
            float       step    = (std::min)(sp, 30.0f) * kDt;
            bool        edge = false, face = false;
            const auto  solid   = [&](const Vec3& d, float want) {   // SceneMode::Clear in short
                for (auto& A : actors) {
                    for (int b : { kPelvis, kSpine2, kHead }) {
                        Vec3 from    = A.world.p[I(A, b)];
                        from.z       = (std::max)(from.z, pos.z + 38.0f);
                        const auto h = world.Cast(from, d, want + 14.0f);
                        want         = h.hit ? (std::min)(want, (std::max)(0.0f, h.dist - 14.0f)) : want;
                    }
                }
                return want;
            };
            Level::Input in;
            in.dt     = kDt;
            in.world  = &world;
            in.bodies = bodies.data();
            in.count  = static_cast<int>(bodies.size());
            in.asked  = asked;
            if (step > 0.0f && !level.Active()) {
                step = solid(dir, step);
                if (const float side = level.Room(in, dir); side < step) {
                    step = side;
                    face = step < 0.1f;
                }
                for (auto& A : actors) {
                    if (A.gait.Room() < 1e5f && Dot(dir, A.gait.Toward()) > 0.1f && A.gait.Room() < step) {
                        step = (std::max)(A.gait.Room(), 0.0f);
                        edge = step < 0.1f;
                    }
                    if (A.rest.Room() < 1e5f && Dot(dir, A.rest.Toward()) > 0.1f && A.rest.Room() < step) {
                        step = (std::max)(A.rest.Room(), 0.0f);
                        face = step < 0.1f;
                    }
                }
                const auto  g    = world.Cast({ middle.x + dir.x * step, middle.y + dir.y * step, pos.z + 90.0f }, Vec3{ 0, 0, -1 }, 200.0f);
                const float to   = g.hit ? g.point.z - pos.z : -1e6f;
                if (std::fabs(to) > (anyRests ? 16.0f : 48.0f)) {
                    step = 0.0f;
                    (to < 0.0f ? edge : face) = true;
                } else if (std::fabs(to) > 0.5f) {
                    pos.z += std::clamp(to, -70.0f * kDt, 70.0f * kDt);   // (nobody rests on it now: a step, as for any scene)
                }
            }
            in.edge = edge;
            in.face = face;
            const Vec3 by = level.Update(in);
            Vec3       go = dir * step;
            if (level.Active() || Len(by) > 0.0f) {
                Vec3        flat{ by.x, by.y, 0.0f };
                const float want = Len(flat);
                const float can  = want > 1e-5f ? solid(flat * (1.0f / want), want) / want : 1.0f;
                level.Went(can);
                go = flat * can + Vec3{ 0, 0, by.z };
                res.fast = (std::max)(res.fast, std::fabs(by.z) / kDt);
                res.gone += phase == 0 ? Len(flat * can) : 0.0f;
            }
            phaseTime += kDt;
            if (phase == 0) {
                res.offTime += was || level.Active() ? kDt : 0.0f;
                const bool down = pos.z + go.z < -a_top + 1.0f;
                if ((was && !level.Active()) || (down && !level.Active())) {
                    res.off   = down ? 1 : 2;
                    phase     = down ? 1 : 4;
                    phaseTime = 0.0f;
                } else if (phaseTime > 25.0f) {
                    phase = 4;
                }
            } else if (phase == 1) {
                carried += Len(go);
                if (carried > 40.0f || phaseTime > 4.0f) {
                    phase     = 2;
                    phaseTime = 0.0f;
                }
            } else if (phase == 2) {
                settled += kDt;
                if (settled > 1.2f) {
                    phase     = 3;
                    phaseTime = 0.0f;
                }
            } else if (phase == 3) {
                res.onTime += level.Active() ? kDt : 0.0f;
                const bool up = pos.z + go.z > -1.0f;
                if ((was && !level.Active()) || (up && !level.Active() && phaseTime > 0.5f)) {
                    res.on     = up ? 1 : 2;
                    res.hipsOn = true;
                    for (const auto& b : bodies) {
                        res.hipsOn = res.hipsOn && (!b.rests || overBed(b.pelvis));
                    }
                    phase = 4;
                } else if (phaseTime > 25.0f) {
                    phase = 4;
                }
            }
            was = level.Active();
            const bool move = Len(go) > 1e-5f;
            velocity        = move ? Vec3{ go.x, go.y, 0.0f } * (1.0f / kDt) : Vec3{};
            pos             = pos + go;
            sinceMoved      = move ? 0.0f : sinceMoved + kDt;
            std::vector<Command> cmds(actors.size());
            for (auto& A : actors) {
                A.yield = {};
            }
            for (std::size_t a = 0; a < actors.size(); ++a) {
                Actor&   A   = actors[a];
                Command& cmd = cmds[a];
                cmd.modelToWorld = A.cmd.modelToWorld;
                cmd.hasFloor     = true;
                cmd.floorZ       = pos.z;
                std::vector<Vec3>              others;
                std::vector<BackRest::Partner> partners;
                std::vector<std::size_t>       index;
                for (std::size_t o = 0; o < actors.size(); ++o) {
                    if (o != a) {
                        const Actor& O = actors[o];
                        for (int b : { kPelvis, kSpine2, kHead }) {
                            others.push_back(O.world.p[I(O, b)]);
                        }
                        partners.push_back({ O.clipWorld.p[I(O, kPelvis)], (O.clipWorld.p[I(O, kUpperArm)] + O.clipWorld.p[I(O, kUpperArmR)]) * 0.5f, O.clipWorld.p[I(O, kHead)],
                            !(O.joins.head || O.joins.hand[0] || O.joins.hand[1]), !O.joins.hips, O.fb.frames > 0, O.world.p[I(O, kPelvis)], (O.world.p[I(O, kUpperArm)] + O.world.p[I(O, kUpperArmR)]) * 0.5f,
                            O.world.p[I(O, kHead)] });
                        index.push_back(o);
                    }
                }
                if (A.fb.frames > 0) {
                    A.gait.Update({ &A.fb, kDt, velocity, sinceMoved < 0.5f, &world, pos.z, actors.size() == 1, others.data(), static_cast<int>(others.size()), true }, cmd.leg);
                    cmd.shift = A.gait.Shift();
                    if (true) {   // the back rest: the side of the top is what a body let down beside it sits against
                        A.rest.Update({ &A.fb, kDt, &world, partners.data(), static_cast<int>(partners.size()), A.joins.head || A.joins.hand[0] || A.joins.hand[1] }, cmd);
                        for (std::size_t i = 0; i < index.size() && i < BackRest::kPartners; ++i) {
                            const auto y = A.rest.YieldOf(static_cast<int>(i));
                            if (y.raise > actors[index[i]].yield.raise || Len(y.shift) > Len(actors[index[i]].yield.shift)) {
                                actors[index[i]].yield = y;
                            }
                        }
                    }
                }
            }
            for (std::size_t a = 0; a < actors.size(); ++a) {
                Actor& A = actors[a];
                if (A.fb.frames > 0) {
                    BackRest::GiveWay(A.yield, A.fb, cmds[a]);
                }
                Hold(cmds[a], A.joins);
                A.cmd = cmds[a];
            }
        }
        return res;
    }
}

int main(int argc, char** argv)
{
    if (argc < 3) {
        std::printf("usage: offbed <list.txt> <rows.csv> [bed height]\n");
        return 2;
    }
    const float   top   = argc > 3 ? static_cast<float>(std::atof(argv[3])) : 37.0f;
    const float   wall  = std::getenv("PFA_WALL") ? static_cast<float>(std::atof(std::getenv("PFA_WALL"))) : 0.0f;
    const int     every = std::getenv("PFA_EVERY") ? std::atoi(std::getenv("PFA_EVERY")) : 1;
    std::ifstream list(argv[1]);
    std::FILE*    out = std::fopen(argv[2], "a");
    std::string   line;
    int           n = 0;
    while (std::getline(list, line)) {
        if (n++ % every) {
            continue;
        }
        std::vector<std::string> parts;
        std::istringstream       ss(line);
        for (std::string p; std::getline(ss, p, '|');) {
            parts.push_back(p);
        }
        std::vector<Actor> actors(parts.size() > 1 ? parts.size() - 1 : 0);
        bool               ok = !actors.empty();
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
        for (int way = 0; way < 4 && ok; ++way) {
            const Result r = Run(actors, top, way, wall);
            if (!r.rested) {
                break;
            }
            std::fprintf(out, "%s,%zu,%d,%d,%.1f,%.0f,%.1f,%.1f,%.1f,%d,%.1f,%.1f,%d,%.0f,%.1f\n", parts[0].c_str(), actors.size(), way, r.off, r.offTime, r.gone, r.trunkIn, r.legIn, r.under, r.on, r.onTime, r.trunkUp, r.hipsOn ? 1 : 0,
                r.fast, r.air);
        }
    }
    std::fclose(out);
}
