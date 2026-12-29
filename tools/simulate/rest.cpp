// rest.cpp: a body on its back carried against a wall behind its head. Arithmetic only.
//
//   rest <list.txt> <rows.csv>      list line: <id>|<clip>[@side,forward,up,turn]|...   (docs/simulation.md)
//
// The first actor of the stage that lies on its back gets a wall behind its head, out of reach. The scene is then
// carried toward it at a lying body's pace until the hips are 0.6 of the trunk's length from it or the back rest says
// the body can come no nearer, and stays 1.5 seconds. core/BackRest raises the trunk as the wall comes near; legs step and push (core/Gait); what joins the
// bodies is held (core/Joins). Three times: without the back rest (the clip carried into the wall as it is), with it,
// and with it but partners not giving way (the raise then stops short of them).
// Measured: how deep the head or shoulders get into the wall, how far the back ends from it, whether joined hips
// were turned, how near the raised trunk comes to a partner, and how far a hand that lay on a partner ends from it.
#include "common.h"
#include "core/BackRest.h"
#include "core/Gait.h"
#include "core/Joins.h"

#include <cstdio>
#include <cstdlib>
#include <fstream>

namespace
{
    constexpr float kDt = 1.0f / 60.0f, kPace = 15.0f;
    constexpr int   kTrunk[] = { kPelvis, kSpine2, kHead };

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
        Joins       joins;
        World       world, clipWorld;
        BackRest::Yield yield;   // what a partner's back rest asks of this body
        float       gaveRaise = 0, gaveShift = 0;
    };
    std::FILE* g_dump = nullptr;   // PFA_DUMP=<file>, PFA_DUMP_MODE=0 (without the back rest) or 1 (with): frames for compare.py
    int        g_dumpMode = 1;

    struct Result
    {
        int   who = -1;
        float trunk = 0, start = 0;          // the trunk's length; its elevation in the clip
        float raised = 0, asked = 0;         // degrees it ended above the clip's; degrees asked
        float inWall = 0, gap = 0;           // deepest the head or shoulders got into the wall; the back's distance from it at the end
        float pelvisTurn = 0, partner = 1e9f, handDrift = 0;
        float trunks = 1e9f;                 // nearest this body's chest or head comes to a partner's chest or head, once it has risen
        bool  held = false;
        float gaveRaise = 0, gaveShift = 0;   // most a partner's trunk was raised, and its hips moved, to give way
        Joins joins;
    };

    Result Run(std::vector<Actor> actors, bool a_rest, bool a_yield)
    {
        const auto I = [](const Actor& A, int b) { return static_cast<std::size_t>(A.sk.id[static_cast<std::size_t>(b)]); };
        Result     res;
        BoxWorld   world;
        // who lies on its back, and which way its head points
        Quat turn;
        Vec3 hips0, back;
        for (std::size_t a = 0; a < actors.size() && res.who < 0; ++a) {
            thread_local Pose pose;
            World             w;
            Sample(actors[a].clip, 0.0f, pose);
            Fk(actors[a].sk, pose, Frame{ actors[a].offQ, actors[a].offT }, w);
            const Vec3 mid = (w.p[I(actors[a], kUpperArm)] + w.p[I(actors[a], kUpperArmR)]) * 0.5f, t = mid - w.p[I(actors[a], kPelvis)];
            const Vec3 chest = Cross(Norm(t), w.p[I(actors[a], kUpperArmR)] - w.p[I(actors[a], kUpperArm)]);
            const float level = std::sqrt(t.x * t.x + t.y * t.y);
            if (Len(chest) > 1e-3f && chest.z / Len(chest) > 0.5f && Deg(std::atan2(t.z, level)) < 40.0f && w.p[I(actors[a], kPelvis)].z < 26.0f && level > Len(t) * 0.5f) {
                res.who   = static_cast<int>(a);
                res.trunk = Len(t);
                res.start = Deg(std::atan2(t.z, level));
                turn      = QAxis({ 0, 0, 1 }, std::atan2(t.x, t.y));   // the head toward +y
                hips0     = QRot(turn, w.p[I(actors[a], kPelvis)]);
                back      = { 0, 1, 0 };
                (void)back;
                res.asked = Len(QRot(turn, w.p[I(actors[a], kHead)]) - hips0) + 6.0f;   // (hips to the top of the head, for the wall's place)
            }
        }
        if (res.who < 0) {
            return res;
        }
        const float toHead = res.asked, stop = 0.6f * res.trunk, far = toHead + 45.0f;
        res.asked          = 0.0f;
        const float wallY  = hips0.y + far;
        // PFA_REST_BOARD=<height>: not a wall but the head of a bed, that high over a top 37 units above the floor
        const float board = std::getenv("PFA_REST_BOARD") ? static_cast<float>(std::atof(std::getenv("PFA_REST_BOARD"))) : 0.0f;
        if (board > 0.0f) {
            world.boxes.clear();
            world.boxes.push_back({ { -5000, -5000, -87 }, { 5000, 5000, -37 } });
            world.boxes.push_back({ { -400, wallY - 600, -37 }, { 400, wallY, 0 } });
            world.boxes.push_back({ { -400, wallY, -37 }, { 400, wallY + 8, board } });
        } else {
            world.boxes.push_back({ { -400, wallY, 0 }, { 400, wallY + 60, 240 } });
        }
        // where the bodies join, over one loop of the clips as they are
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
        res.joins = actors[static_cast<std::size_t>(res.who)].joins;
        Actor& W  = actors[static_cast<std::size_t>(res.who)];
        Vec3   pos, velocity;
        float  stillFor = 0.0f, sinceMoved = 99.0f, handAt[2] = { -1.0f, -1.0f };
        bool   dumped = false;
        int    frame = 0;
        const auto nearPartner = [&](const Vec3& p) {
            float d = 1e9f;
            for (std::size_t o = 0; o < actors.size(); ++o) {
                if (static_cast<int>(o) != res.who) {
                    for (int b : { kPelvis, kSpine2, kHead, kUpperArm, kUpperArmR, kThigh, kThighR, kCalf, kCalfR }) {
                        d = (std::min)(d, Len(p - actors[o].world.p[I(actors[o], b)]));
                    }
                }
            }
            return d;
        };
        for (float time = 0.0f; time < 30.0f && stillFor < 1.5f; time += kDt, ++frame) {
            for (auto& A : actors) {
                Frame f;
                f.q = QNorm(QMul(turn, A.offQ));
                f.t = QRot(turn, A.offT) + pos;
                Xf mw;
                mw.q               = f.q;
                mw.t               = f.t;
                A.cmd.modelToWorld = mw;
                A.cmd.hasFloor     = true;
                A.cmd.floorZ       = 0.0f;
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
                if (&A == &W) {
                    res.pelvisTurn = (std::max)(res.pelvisTurn, Deg(QAngle(game.r[I(A, kPelvis)], clipPose.r[I(A, kPelvis)])));
                }
            }
            // measures on the body at the wall
            const Vec3  hips = W.world.p[I(W, kPelvis)], mid = (W.world.p[I(W, kUpperArm)] + W.world.p[I(W, kUpperArmR)]) * 0.5f;
            const float away = wallY - hips.y;
            for (int b : { kHead, kUpperArm, kUpperArmR, kSpine2 }) {
                if (board <= 0.0f || W.world.p[I(W, b)].z < board) {   // (over the head of a bed is not in it)
                    res.inWall = (std::max)(res.inWall, W.world.p[I(W, b)].y + (b == kHead ? 6.0f : 5.0f) - wallY);
                }
            }
            if (actors.size() > 1 && time > 0.3f) {
                for (int b : kTrunk) {
                    res.partner = (std::min)(res.partner, nearPartner(W.world.p[I(W, b)]) + (b == kPelvis ? 1e6f : 0.0f));   // the hips are where they are
                }
                if (stillFor > 0.5f) {
                    for (std::size_t o = 0; o < actors.size(); ++o) {
                        for (int mine : { kSpine2, kHead }) {
                            for (int theirs : { kSpine2, kHead }) {
                                if (static_cast<int>(o) != res.who) {
                                    res.trunks = (std::min)(res.trunks, Len(W.world.p[I(W, mine)] - actors[o].world.p[I(actors[o], theirs)]));
                                }
                            }
                        }
                    }
                }
                for (int s = 0; s < 2; ++s) {   // a hand that lay on the partner at the start
                    const float d = nearPartner(W.world.p[I(W, kHand + s)]);
                    if (time < 0.5f) {
                        handAt[s] = d < 13.0f ? d : -1.0f;
                    } else if (handAt[s] >= 0.0f) {
                        res.handDrift = (std::max)(res.handDrift, d - handAt[s]);
                    }
                }
            }
            if (g_dump && (a_rest ? 1 : 0) == g_dumpMode) {
                if (!dumped) {
                    dumped = true;
                    std::fprintf(g_dump, "frame,seg,time,actor,pace,travelled,legL,legR,kindL,kindR,caption,handL,handR");
                    for (const auto& n : W.clip.names) {
                        std::fprintf(g_dump, ",%s.x,%s.y,%s.z", n.c_str(), n.c_str(), n.c_str());
                    }
                    std::fprintf(g_dump, "\n");
                    if (std::FILE* wall = std::fopen((std::string(std::getenv("PFA_DUMP")) + ".wall").c_str(), "w")) {
                        std::fprintf(wall, "%.2f\n", wallY);
                        std::fclose(wall);
                    }
                }
                float askedRise = 0.0f, askedSlide = 0.0f;
                for (const auto& A : actors) {
                    askedRise  = (std::max)(askedRise, A.yield.raise);
                    askedSlide = (std::max)(askedSlide, Len(A.yield.shift));
                }
                char partner[96] = "";
                if (askedRise > 0.5f || askedSlide > 0.5f) {
                    std::snprintf(partner, sizeof partner, "; partner asked to rise %.0f degrees%s", askedRise, askedSlide > 0.5f ? " and slide to the lap" : "");
                } else if (W.rest.Held()) {
                    std::snprintf(partner, sizeof partner, "; held back by the partner");
                }
                for (std::size_t o = 0; o < actors.size(); ++o) {
                    const Actor& A = actors[o];
                    std::fprintf(g_dump, "%d,0,%.3f,%zu,0,0,%d,%d,0,0,hips %.0f from the wall: back raised %.0f degrees%s,0,0", frame, time, o, A.gait.Swinging(0) ? 2 : A.gait.On(0) ? 1 : 0,
                        A.gait.Swinging(1) ? 2 : A.gait.On(1) ? 1 : 0, away, W.rest.Raise(), partner);
                    for (int i = 0; i < A.clip.bones; ++i) {
                        std::fprintf(g_dump, ",%.2f,%.2f,%.2f", A.world.p[static_cast<std::size_t>(i)].x, A.world.p[static_cast<std::size_t>(i)].y, A.world.p[static_cast<std::size_t>(i)].z);
                    }
                    std::fprintf(g_dump, "\n");
                }
            }
            // the mover: toward the wall until the hips are near enough, then still
            const bool move = time > 0.5f && away > stop && (!a_rest || W.rest.Room() > 0.5f);   // the back rest says how near the body may come
            velocity        = move ? Vec3{ 0, kPace, 0 } : Vec3{};
            pos             = pos + velocity * kDt;
            sinceMoved      = move ? 0.0f : sinceMoved + kDt;
            stillFor        = move || time <= 0.5f ? 0.0f : stillFor + kDt;
            // the main-thread side: every body's own command, then what partners ask of each other, then the joins
            std::vector<Command> cmds(actors.size());
            for (auto& A : actors) {
                A.yield = {};
            }
            for (std::size_t a = 0; a < actors.size(); ++a) {
                Actor&   A   = actors[a];
                Command& cmd = cmds[a];
                cmd.modelToWorld = A.cmd.modelToWorld;
                cmd.hasFloor     = true;
                std::vector<Vec3>              others;
                std::vector<BackRest::Partner> partners;
                std::vector<std::size_t>       index;
                for (std::size_t o = 0; o < actors.size(); ++o) {
                    if (o != a) {
                        const Actor& O = actors[o];
                        for (int b : kTrunk) {
                            others.push_back(O.world.p[I(O, b)]);
                        }
                        // (a_yield false: as if no partner could give way, so the raise stops short of them)
                        // as the clip has the partner, not as it has already given way: else it would be let back at once
                        partners.push_back({ O.clipWorld.p[I(O, kPelvis)], (O.clipWorld.p[I(O, kUpperArm)] + O.clipWorld.p[I(O, kUpperArmR)]) * 0.5f, O.clipWorld.p[I(O, kHead)],
                            a_yield && !(O.joins.head || O.joins.hand[0] || O.joins.hand[1]), a_yield && !O.joins.hips, O.fb.frames > 0, O.world.p[I(O, kPelvis)],
                            (O.world.p[I(O, kUpperArm)] + O.world.p[I(O, kUpperArmR)]) * 0.5f, O.world.p[I(O, kHead)] });
                        index.push_back(o);
                    }
                }
                if (A.fb.frames > 0) {
                    A.gait.Update({ &A.fb, kDt, velocity, sinceMoved < 0.5f, &world, 0.0f, actors.size() == 1, others.data(), static_cast<int>(others.size()) }, cmd.leg);
                    cmd.shift = A.gait.Shift();
                    if (a_rest) {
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
                    A.gaveRaise = (std::max)(A.gaveRaise, cmds[a].raiseGoal && !A.rest.On() ? cmds[a].raise : 0.0f);
                    A.gaveShift = (std::max)(A.gaveShift, Len(A.yield.shift));
                }
                Hold(cmds[a], A.joins);
                A.cmd = cmds[a];
            }
            res.asked = (std::max)(res.asked, W.rest.Raise());
            if (std::getenv("PFA_REST_DEBUG") && a_rest && a_yield && frame % (std::getenv("PFA_REST_EVERY") ? std::atoi(std::getenv("PFA_REST_EVERY")) : 30) == 0) {
                for (std::size_t a = 0; a < actors.size(); ++a) {
                    const Actor& A = actors[a];
                    std::printf("  t %.1f actor %zu%s: rest %.0f held %d waits %d room %.1f away %.0f inwall %.1f | told raise %d %.0f shift %.0f | pitch %.0f | joins h%d m%d a%d%d | x %.0f %.0f hips %.0f %.0f chest %.0f %.0f head %.0f %.0f | clip chest %.0f %.0f head %.0f %.0f\n", time, a,
                        static_cast<int>(a) == res.who ? "*" : "", A.rest.Raise(), A.rest.Held() ? 1 : 0, A.rest.Waits() ? 1 : 0, (std::min)(A.rest.Room(), 999.0f), A.rest.Away(), res.inWall, cmds[a].raiseGoal ? 1 : 0, cmds[a].raise, Len(cmds[a].shift), A.fb.pitch, A.joins.hips ? 1 : 0,
                        A.joins.head ? 1 : 0, A.joins.hand[0] ? 1 : 0, A.joins.hand[1] ? 1 : 0, A.world.p[I(A, kSpine2)].x, A.world.p[I(A, kHead)].x, A.world.p[I(A, kPelvis)].y - pos.y, A.world.p[I(A, kPelvis)].z, A.world.p[I(A, kSpine2)].y - pos.y, A.world.p[I(A, kSpine2)].z, A.world.p[I(A, kHead)].y - pos.y, A.world.p[I(A, kHead)].z,
                        A.clipWorld.p[I(A, kSpine2)].y - pos.y, A.clipWorld.p[I(A, kSpine2)].z, A.clipWorld.p[I(A, kHead)].y - pos.y, A.clipWorld.p[I(A, kHead)].z);
                }
            }
            res.held  = res.held || W.rest.Held();
            for (const auto& A : actors) {
                res.gaveRaise = (std::max)(res.gaveRaise, A.gaveRaise);
                res.gaveShift = (std::max)(res.gaveShift, A.gaveShift);
            }
            const Vec3 t = mid - hips;
            res.raised   = Deg(std::atan2(t.z, std::sqrt(t.x * t.x + t.y * t.y))) - res.start;
            // the back's skin: behind the shoulders' line, away from the chest
            const Vec3 chest = Norm(Cross(Norm(t), W.world.p[I(W, kUpperArmR)] - W.world.p[I(W, kUpperArm)]));
            res.gap          = wallY - (mid - chest * 7.0f).y;
        }
        return res;
    }
}

int main(int argc, char** argv)
{
    if (argc < 3) {
        std::printf("usage: rest <list.txt> <rows.csv>\n");
        return 2;
    }
    std::ifstream list(argv[1]);
    if (const char* dump = std::getenv("PFA_DUMP")) {
        g_dump     = std::fopen(dump, "w");
        g_dumpMode = std::getenv("PFA_DUMP_MODE") ? std::atoi(std::getenv("PFA_DUMP_MODE")) : 1;
    }
    std::FILE*  out = std::fopen(argv[2], "a");
    std::string line;
    int         done = 0;
    while (std::getline(list, line)) {
        std::vector<std::string> parts;
        std::size_t              a = 0;
        for (std::size_t b; (b = line.find('|', a)) != std::string::npos; a = b + 1) {
            parts.push_back(line.substr(a, b - a));
        }
        parts.push_back(line.substr(a));
        if (parts.size() < 2) {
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
            ok      = Load(parts[i + 1].c_str(), c) &&
                 BuildSkeleton(actors[i].sk, c.bones, c.parents.data(), [&](int k) { return std::string_view(c.names[static_cast<std::size_t>(k)]); });
        }
        if (!ok) {
            continue;
        }
        const Result plain = Run(actors, false, false);
        if (plain.who < 0) {
            continue;   // nobody on its back
        }
        const bool   dumpStops = std::getenv("PFA_DUMP_MODE") && std::atoi(std::getenv("PFA_DUMP_MODE")) == 2;   // 2: the raise that stops short of a partner
        std::FILE*   keep = g_dump;
        g_dump            = dumpStops ? nullptr : keep;
        const Result rest = Run(actors, true, true);
        g_dump            = dumpStops ? keep : nullptr;
        g_dumpMode        = dumpStops ? 1 : g_dumpMode;
        const Result stops = Run(actors, true, false);   // the partner does not give way: the raise stops short of it
        g_dump            = keep;
        std::fprintf(out, "%s,%zu,%d,%d,%d,%.0f,%.0f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%.1f,%.1f,%.1f,%.1f,%d,%.1f,%.1f,%.1f,%.1f\n", parts[0].c_str(), actors.size(), rest.who + 1, rest.joins.hips ? 1 : 0,
            rest.joins.head ? 1 : 0, rest.trunk, rest.start, rest.asked, rest.raised, plain.inWall, rest.inWall, rest.gap, rest.pelvisTurn, rest.partner > 1e5f ? -1.0f : rest.partner,
            plain.partner > 1e5f ? -1.0f : plain.partner, rest.held ? 1 : 0, rest.handDrift, rest.gaveRaise, rest.gaveShift, stops.raised, stops.held ? 1 : 0,
            stops.partner > 1e5f ? -1.0f : stops.partner, rest.trunks > 1e5f ? -1.0f : rest.trunks, stops.trunks > 1e5f ? -1.0f : stops.trunks, plain.trunks > 1e5f ? -1.0f : plain.trunks);
        ++done;
    }
    std::fclose(out);
    std::printf("%d stages with a body on its back\n", done);
    return 0;
}
