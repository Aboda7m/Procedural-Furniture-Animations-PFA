// room.cpp
// A tour of a small bedroom, asked of every stage with somebody on its back: from the bed, head first to its board; off
// its narrow side; along the wall and into the room at a slant; up beside the bed; then the head turned to a wall, and
// to the bed's side. The steps are the game mover's own (core/Way, core/Level), and what each body stands on is read as
// game/Director reads it. (0.1.28 was tested without that reading, and fell off the bed in the game.)
//
//   g++ -std=c++20 -O1 -I src -I tools/simulate tools/simulate/room.cpp src/core/*.cpp -o room
//   ./room <list.txt> <rows.csv>
//
// id,actors,down,by core/Level,fell without it (units in 1/4 s),deepest in something,seconds not taken for lying,floor
// covered x,y, then for each of the eight legs: units asked, gone, gone that way, head above the clip's, degrees raised
#include "common.h"
#include "core/BackRest.h"
#include "core/Gait.h"
#include "core/Joins.h"
#include "core/Level.h"
#include "core/Way.h"

#ifdef PFA_OLD_WAY   // the rules of 0.1.28 on its own core: build with that core before this one's on the include path
#define PFA_LOW(l) ""
#define PFA_NECK(r) 0.0f
#define PFA_WHY(r) 0
#else
#define PFA_LOW(l) ((l).Low() ? " low" : "")
#define PFA_NECK(r) (r).Neck()
#define PFA_WHY(r) static_cast<int>((r).Reason())
#endif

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
    struct Leg   // of the tour: what is asked, and for how long
    {
        const char* name;
        Vec3        ask;          // world, as the camera would have it (zero with a turn: the scene is only turned)
        float       turnTo = -1;  // degrees: the lying body's head is turned to point this way (0: +y, 90: +x) first
        float       time = 0;
    };
    struct Result
    {
        bool  rested = false, byLevel = false, down = false;
        float fell = 0;                    // most the scene went down in a quarter of a second without core/Level
        float in = 0;                      // deepest a hip, chest or head was in something
        float asked[8]{}, gone[8]{}, along[8]{}, lift[8]{}, near_[8]{}, raise[8]{};
        float lostRest = 0;                // seconds the body that lies was not taken for lying
        float x0 = 1e9f, x1 = -1e9f, y0 = 1e9f, y1 = -1e9f;
    };
    constexpr float kTop = 36.0f;

    Result Run(std::vector<Actor> actors, bool a_log)
    {
        const auto I = [](const Actor& A, int b) { return static_cast<std::size_t>(A.sk.id[static_cast<std::size_t>(b)]); };
        Result     res;
        Quat       turn;
        Vec3       mid, along;
        float      n = 0.0f;
        int        who = -1;
        for (std::size_t i = 0; i < actors.size(); ++i) {
            Actor& A = actors[i];
            thread_local Pose pose;
            World             w;
            Sample(A.clip, 0.0f, pose);
            Fk(A.sk, pose, Frame{ A.offQ, A.offT }, w);
            for (int b : { kPelvis, kSpine2, kCalf, kCalfR }) {
                mid = mid + w.p[I(A, b)];
                n += 1.0f;
            }
            const Vec3 t = w.p[I(A, kSpine2)] - w.p[I(A, kPelvis)], chest = Norm(Cross(Norm(t), w.p[I(A, kUpperArmR)] - w.p[I(A, kUpperArm)]));
            if (who < 0 && w.p[I(A, kPelvis)].z < 20.0f && chest.z > 0.6f && std::fabs(t.z) < 0.6f * Len(t)) {   // on its back
                who   = static_cast<int>(i);
                along = t;
            }
        }
        if (who < 0) {
            return res;
        }
        res.rested = true;
        mid        = mid * (1.0f / n);
        const float home = std::atan2(along.x, along.y);   // turned by this the head points +y
        float       yaw  = home;
        BoxWorld    world;
        world.boxes.clear();
        // A small bedroom, as measured in the game: a double bed 36 high, a wall 87 from its left side
        world.boxes.push_back({ { -5000, -5000, -kTop - 50 }, { 5000, 5000, -kTop } });
        world.boxes.push_back({ { -70, -85, -kTop }, { 70, 85, 0 } });              // the bed
        world.boxes.push_back({ { -70, 85, -kTop }, { 70, 91, 28 } });              // the board at its head
        world.boxes.push_back({ { -600, 93, -kTop }, { 600, 110, 200 } });          // walls
        world.boxes.push_back({ { -177, -600, -kTop }, { -157, 600, 200 } });
        world.boxes.push_back({ { 290, -600, -kTop }, { 310, 600, 200 } });
        world.boxes.push_back({ { -600, -265, -kTop }, { 600, -245, 200 } });
        world.boxes.push_back({ { 250, 20, -kTop }, { 290, 80, 14 } });             // a dresser
        world.boxes.push_back({ { -157, 60, -kTop }, { -125, 93, -kTop + 34 } });   // an end table
        const auto deep = [&](const Vec3& p) {
            float d = 0.0f;
            for (std::size_t i = 1; i < world.boxes.size(); ++i) {
                const auto& b = world.boxes[i];
                d             = (std::max)(d, (std::min)({ p.x - b.lo.x, b.hi.x - p.x, p.y - b.lo.y, b.hi.y - p.y, b.hi.z - p.z }));
            }
            return d;
        };
        const Leg legs[] = {
            { "head to the board", { 0, 45, 0 }, 0, 3.0f },
            { "off the narrow side", { -45, 0, 0 }, -1, 4.0f },
            { "along the wall, at a slant", { -20, -40, 0 }, -1, 3.5f },
            { "into the room", { 45, -10, 0 }, -1, 6.0f },
            { "up beside the bed, at a slant", { -12, 43, 0 }, -1, 4.0f },
            { "head to the wall", { 45, 0, 0 }, 90, 6.0f },
            { "head to the bed's side", { -45, 0, 0 }, 270, 0.0f },   // until its back is up, then let go
            { "at rest", { 0, 0, 0 }, -1, 1.0f },
        };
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
        turn      = QAxis({ 0, 0, 1 }, yaw);
        Vec3  pos = QRot(turn, mid) * -1.0f, velocity, middle;
        pos.z = 0.0f;
        float sinceMoved = 99.0f;
        Level level;
        int   leg = 0, side = 1;
        float legTime = 0.0f, turning = 0.0f, restFor = 0.0f, floorTimer = 0.0f;
        std::vector<float> floors(actors.size(), 0.0f);
        std::vector<float> fallen;
        float groundZ = 0.0f;
        bool  haveGround = true;
        for (float time = 0.0f; time < 60.0f && leg < 8; time += kDt) {
            for (auto& A : actors) {
                Frame f;
                f.q = QNorm(QMul(turn, A.offQ));
                f.t = QRot(turn, A.offT) + pos;
                Xf mw;
                mw.q               = f.q;
                mw.t               = f.t;
                A.cmd.modelToWorld = mw;
                A.cmd.hasFloor     = true;
                A.cmd.floorZ       = floors[static_cast<std::size_t>(&A - actors.data())];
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
            // what each stands on, as game/Director reads it four times a second
            if ((floorTimer -= kDt) <= 0.0f || level.Active()) {
                floorTimer = 0.25f;
                for (std::size_t i = 0; i < actors.size(); ++i) {
                    const Vec3 hip  = actors[i].world.p[I(actors[i], kPelvis)];
                    const auto h    = world.Cast(hip + Vec3{ 0, 0, 5 }, Vec3{ 0, 0, -1 }, 160.0f);
                    const float own = pos.z + actors[i].offT.z;
#ifdef PFA_OLD_WAY
                    floors[i] = level.Active() ? own : h.hit ? h.point.z : floors[i];
#else
                    floors[i] = level.Active() ? own : StandsOn(h.hit, h.point.z, own, 16.0f);
#endif
                }
            }
            bool anyRests = false;
            for (auto& A : actors) {
                anyRests = anyRests || A.gait.Rests();
            }
            res.lostRest += time > 0.5f && !anyRests ? kDt : 0.0f;
#ifdef PFA_OLD_WAY
            restFor = anyRests ? 1e-3f : 0.0f;
#else
            restFor = anyRests ? 1.0f : (std::max)(restFor - kDt, 0.0f);
#endif
            Actor&      L    = actors[static_cast<std::size_t>(who)];
            const Leg&  now  = legs[leg];
            const Vec3  head = L.world.p[I(L, kHead)];
            for (auto& A : actors) {
                for (int b : { kPelvis, kSpine2, kHead }) {
                    res.in = (std::max)(res.in, time > 0.5f ? deep(A.world.p[I(A, b)]) : 0.0f);
                }
            }
            res.lift[leg]  = (std::max)(res.lift[leg], head.z - L.clipWorld.p[I(L, kHead)].z);
            res.raise[leg] = (std::max)(res.raise[leg], L.rest.Raise());
            // ── the player ──
            Vec3 asked;
            legTime += time > 0.6f ? kDt : 0.0f;
            if (now.turnTo >= 0.0f && turning >= 0.0f) {   // Q or E first
                const float want = home - Rad(now.turnTo);
                float       off  = std::remainder(want - yaw, 6.2831853f);
                const float by   = std::clamp(off, -Rad(45.0f) * kDt, Rad(45.0f) * kDt);
                if (std::fabs(off) > 0.01f && !level.Active()) {
                    // about the middle of the actors, as the mover turns the scene
                    Vec3 c;
                    for (auto& A : actors) {
                        c = c + pos + QRot(turn, A.offT);
                    }
                    c   = c * (1.0f / static_cast<float>(actors.size()));
                    yaw += by;
                    const Quat to = QAxis({ 0, 0, 1 }, yaw);
                    pos           = c + QRot(QAxis({ 0, 0, 1 }, by), pos - c);
                    turn          = to;
                    legTime       = 0.0f;
                } else {
                    turning = -1.0f;
                }
            } else if (time > 0.6f) {
                asked = now.ask;
            }
            const float last = leg == 6 ? (L.rest.Raise() > 30.0f || legTime > 8.0f ? 0.0f : 99.0f) : now.time;
            if (legTime > last && !level.Active()) {
                ++leg;
                legTime = 0.0f;
                turning = 0.0f;
                if (leg >= 8) {
                    break;
                }
                asked = {};
            }
            // ── the mover (game/SceneMode in short, by core/Way and core/Level) ──
            std::vector<LevelBody> bodies;
            std::vector<WayBody>   way;
            std::vector<WayRoom>   rooms;
            middle = {};
            for (auto& A : actors) {
                LevelBody b;
                b.rests    = A.gait.Rests();
                b.baseZ    = pos.z + A.offT.z;
                b.pelvis   = A.world.p[I(A, kPelvis)];
                b.head     = A.world.p[I(A, kHead)];
#ifndef PFA_OLD_WAY
                b.leans = A.rest.On();
#endif
                for (int s = 0; s < 2; ++s) {
                    b.shoulder[s] = A.world.p[I(A, kUpperArm + s)];
                    b.knee[s]     = A.world.p[I(A, kCalf + s)];
                    b.foot[s]     = A.world.p[I(A, kFoot + s)];
                    b.down[s]     = A.gait.Down(s) && !A.gait.Reaching(s);
                }
                b.drop = A.rest.Drop();
                bodies.push_back(b);
                WayBody wb{ { b.pelvis, A.world.p[I(A, kSpine2)], b.head }, b.baseZ, 1.0f, false, {} };
                if (A.gait.Room() < 1e5f) {
                    rooms.push_back({ A.gait.Toward(), A.gait.Room(), nullptr, RoomKind::kEdge });
                }
                if (A.rest.Room() < 1e5f) {
                    rooms.push_back({ A.rest.Toward(), A.rest.Room(), nullptr, RoomKind::kFace });
#ifndef PFA_OLD_WAY
                    wb.leans  = true;
                    wb.toward = A.rest.Toward();
#endif
                }
                way.push_back(wb);
                middle = middle + pos + QRot(turn, A.offT);
            }
            middle           = middle * (1.0f / static_cast<float>(actors.size()));
            const float sp   = Len(asked);
            const Vec3  dir  = sp > 0.0f ? asked * (1.0f / sp) : Vec3{};
            const float want = (std::min)(sp, 45.0f) * kDt;
            WayInput    wi;
            wi.seen = wi.ground = &world;
            wi.bodies     = way.data();
            wi.count      = static_cast<int>(way.size());
            wi.lie        = bodies.data();
            wi.lieCount   = static_cast<int>(bodies.size());
            wi.rooms      = rooms.data();
            wi.roomCount  = static_cast<int>(rooms.size());
            if (!haveGround) {
                const auto h = world.Cast(Vec3{ middle.x, middle.y, pos.z + 40 }, Vec3{ 0, 0, -1 }, 120.0f);
                haveGround   = h.hit;
                groundZ      = restFor > 0.0f ? StandsOn(h.hit, h.point.z, pos.z, 16.0f) : h.point.z;
            }
            wi.middle     = { middle.x, middle.y, groundZ };
            wi.haveGround = haveGround;
            wi.resting    = restFor > 0.0f;
#ifdef PFA_OLD_WAY
            wi.round = false;
#endif
            WayAnswer go;
            Vec3      by;
            if (want > 0.0f && !level.Active()) {
                go = Step(wi, level, dir, want, side);
                by = go.dir * go.step;
                if (go.groundKnown) {
                    groundZ = go.groundThere;
                }
            }
            Level::Input in;
            in.dt     = kDt;
            in.world  = &world;
            in.bodies = bodies.data();
            in.count  = static_cast<int>(bodies.size());
            in.asked  = asked;
            in.edge   = go.edge;
            in.face   = go.face;
            const bool was  = level.Active();
            const Vec3 lift = level.Update(in);
            if (was || level.Active()) {
                Vec3        flat{ lift.x, lift.y, 0.0f };
                const float f   = Len(flat);
                const float can = f > 1e-5f ? Clear(world, way.data(), static_cast<int>(way.size()), flat * (1.0f / f), f, 14.0f, 36.0f).allowed / f : 1.0f;
                level.Went(can);
                by           = flat * can + Vec3{ 0, 0, lift.z };
                res.byLevel  = res.byLevel || lift.z < 0.0f;
                haveGround   = false;
            } else {
                const float dz = groundZ - pos.z;
                by.z           = std::clamp(dz, -70.0f * kDt, 70.0f * kDt);
                fallen.push_back(by.z);
                float sum = 0.0f;
                for (std::size_t i = fallen.size() > 15 ? fallen.size() - 15 : 0; i < fallen.size(); ++i) {
                    sum -= fallen[i];
                }
                res.fell = (std::max)(res.fell, sum);
            }
            const Vec3 go2 = by;
            res.asked[leg] += want;
            res.gone[leg] += std::sqrt(go2.x * go2.x + go2.y * go2.y);
            res.along[leg] += Dot(go2, dir);
            const bool move = Len(go2) > 1e-5f;
            velocity        = Lerp(velocity, move ? Vec3{ go2.x, go2.y, 0.0f } * (1.0f / kDt) : Vec3{}, EaseShare(0.3f, kDt));   // as game/Director measures it
            pos             = pos + go2;
            res.down        = res.down || pos.z < -kTop + 2.0f;
            if (pos.z < -kTop + 2.0f) {
                res.x0 = (std::min)(res.x0, middle.x);
                res.x1 = (std::max)(res.x1, middle.x);
                res.y0 = (std::min)(res.y0, middle.y);
                res.y1 = (std::max)(res.y1, middle.y);
            }
            sinceMoved = move ? 0.0f : sinceMoved + kDt;
            if (a_log && std::fmod(time, 0.5f) < kDt) {
                std::printf("  t %4.1f %-30s middle (%4.0f %4.0f %4.0f) head (%4.0f %4.0f %4.0f) hips (%4.0f %4.0f) | asked %.2f went %.2f turned %.0f why %d%s%s | level %d%s | rests %d raise %.0f neck %.0f pitch %.0f why %d room %.0f\n", time, now.name,
                    middle.x, middle.y, pos.z, head.x, head.y, head.z, L.world.p[I(L, kPelvis)].x, L.world.p[I(L, kPelvis)].y, want, Len(go2), go.turned, static_cast<int>(go.why), go.edge ? " edge" : "", go.face ? " face" : "",
                    static_cast<int>(level.Now()), PFA_LOW(level), anyRests ? 1 : 0, L.rest.Raise(), PFA_NECK(L.rest), std::fabs(L.fb.pitch), PFA_WHY(L.rest), (std::min)(L.rest.Room(), 999.0f));
            }
            std::vector<Command> cmds(actors.size());
            for (auto& A : actors) {
                A.yield = {};
            }
            for (std::size_t a = 0; a < actors.size(); ++a) {
                Actor&   A   = actors[a];
                Command& cmd = cmds[a];
                cmd.modelToWorld = A.cmd.modelToWorld;
                cmd.hasFloor     = true;
                cmd.floorZ       = floors[a];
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
                    A.gait.Update({ &A.fb, kDt, velocity, sinceMoved < 0.5f, &world, pos.z + A.offT.z, actors.size() == 1, others.data(), static_cast<int>(others.size()), true }, cmd.leg);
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
        std::printf("usage: room <list.txt> <rows.csv>      PFA_LOG=1: what happens, twice a second\n");
        return 2;
    }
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
                float sideways = 0, forward = 0, up = 0, turn = 0;
                if (std::sscanf(parts[i + 1].c_str() + at + 1, "%f,%f,%f,%f", &sideways, &forward, &up, &turn) == 4) {
                    actors[i].offT = { sideways, forward, up };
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
        const Result r = Run(actors, std::getenv("PFA_LOG") != nullptr);
        if (!r.rested) {
            continue;
        }
        std::fprintf(out, "%s,%zu,%d,%d,%.1f,%.1f,%.2f,%.0f,%.0f", parts[0].c_str(), actors.size(), r.down ? 1 : 0, r.byLevel ? 1 : 0, r.fell, r.in, r.lostRest, r.x1 - r.x0, r.y1 - r.y0);
        for (int i = 0; i < 8; ++i) {
            std::fprintf(out, ",%.0f,%.0f,%.0f,%.1f,%.0f", r.asked[i], r.gone[i], r.along[i], r.lift[i], r.raise[i]);
        }
        std::fprintf(out, "\n");
    }
    std::fclose(out);
}
