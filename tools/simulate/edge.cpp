// edge.cpp: a scene on a bed or a table top carried to its edge. Arithmetic only.
//
//   edge <list.txt> <rows.csv> [top height, default 37]      list line: <id>|<clip>[@side,forward,up,turn]|...
//
// The first actor of the stage whose hips rest on the ground is the body on the top. The top ends 60 units past its
// hips, on the side its feet point to (PFA_EDGE_HEAD=1: on the side of its head), and the floor is the top's height
// below. The scene is carried toward the edge at a lying body's pace until core/Gait says some body may go no further
// (Room), stays 1.5 seconds, is carried 45 units back and stays a second. Legs step, push and stand down
// (core/Gait); what joins the bodies is held (core/Joins).
// Measured: where the body on the top stopped against the edge; which kneeling legs stood down on the floor and how
// (reach, heel, how far the leg ended from where it was asked, how deep it is in the side of the top); knees and
// feet left over the edge with nothing under them; legs still down after the way back.
// PFA_EDGE_OFF=1: Gait's edges off (the scene is carried the same distance as with them): the "before".
// PFA_EDGE_DOWN=1: from the stop at the edge the scene is let down onto the floor beside the top and carried 30 units
// away (rows of their own). With PFA_EDGE_UP=1 as well it then comes back: carried to the side again until the back
// is on it (BackRest::Room) or the hips are 10 units clear, lifted to the top's height, carried in over the edge to
// where it had stopped, and left to settle.
#include "common.h"
#include "core/BackRest.h"
#include "core/Gait.h"
#include "core/Joins.h"

#include <cstdio>
#include <cstdlib>
#include <fstream>

namespace
{
    constexpr float kDt = 1.0f / 60.0f, kPace = 15.0f, kAhead = 60.0f, kBack = 45.0f;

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
    std::FILE* g_dump = nullptr;   // PFA_DUMP=<file>: frames for compare.py (heights from the floor)
    bool       g_up   = false;     // PFA_EDGE_UP=1: after the way down, back up onto the top

    struct Result
    {
        int   who = -1;
        bool  stopped = false;                 // some body said stop before the scene had gone 60 units past the edge
        float travelled = 0;
        float hipsGap = 0;                     // how far inside the edge the resting hips ended (negative: past it)
        float restPast = 0;                    // the most a resting hip, shoulder or head was past the edge
        int   kneeling = 0, down = 0;          // legs of the other bodies that kneel in the clip; that stood down
        float kneeAirMost = 0, footAirMost = 0;   // how far past the edge a knee / a standing foot is left with nothing under it
        float inBox = 0, miss = 0, ankleOff = 0, heel = 0, bend = 1;   // of legs that stood down
        int   stillDown = 0;                   // legs still down after the way back, their hips well in over the top again
        int   kneelDown = 0;                   // legs down that kneel in the clip (a partner that got off), not a lying body's own
        int   reaching = 0;                    // legs left out over the corner at the stop, the foot not on the floor
        float pelvisTurn = 0;
        float room = 1e6f;
        // PFA_EDGE_DOWN: let down from the edge onto the floor beside the top
        float trunkInBox = 0, legInBox = 0;    // deepest a trunk (on the way down and after) / a leg (once down) is in the top
        float sideRaise = 0, sideGap = 0;      // sitting against the side: degrees the resting body's trunk is above the clip's; its hips from the side
        int   downsFloor = 0;                  // legs that still think they stand below an edge, on the floor
        float awayRaise = 0;                   // ... and carried 30 units away from the side
        int   refused = 0;                     // 1: a partner still stands on the top; 2: the back could not rise for the corner (let down part of the way, taken back up)
        float downTime = 0;                    // seconds the way down took
        float extraOut = 0;                    // units farther out than the hips' own clearance it had to go
        // PFA_EDGE_UP: from the floor back onto the top
        int   upDone = 0;                      // 1: back on the top, where it had stopped
        float upTrunkInBox = 0, upLegInBox = 0;   // deepest a trunk is in the top on the way up and in / a leg once back on it
        int   upStillDown = 0;                 // legs still down below the edge once back, their hips well in over the top
        float upTime = 0, liftGap = 0;         // seconds from the floor to settled on the top; the hips' distance from the side when lifted
        float liftRaise = 0, endRaise = 0;     // degrees the resting trunk is above the clip's when lifted; once settled on the top
        float upHipsOff = 0;                   // how far the resting hips ended from where they had stopped at the edge
    };

    Result Run(std::vector<Actor> actors, float a_top, bool a_edges, bool a_headFirst, float a_carry, bool a_down = false)
    {
        const auto I = [](const Actor& A, int b) { return static_cast<std::size_t>(A.sk.id[static_cast<std::size_t>(b)]); };
        Result     res;
        BoxWorld   world;
        Quat       turn;
        Vec3       hips0;
        for (std::size_t a = 0; a < actors.size() && res.who < 0; ++a) {
            thread_local Pose pose;
            World             w;
            // its hips on the ground through the loop, and not low on both knees (that is kneeling)
            bool rests = std::fabs(actors[a].offT.z) < 5.0f;
            for (int i = 0; i < 8 && rests; ++i) {
                Sample(actors[a].clip, actors[a].clip.duration * static_cast<float>(i) / 8.0f, pose);
                Fk(actors[a].sk, pose, Frame{ actors[a].offQ, actors[a].offT }, w);
                const auto kneelsOn = [&](int s) { return w.p[I(actors[a], kCalf + s)].z < 13.0f && w.p[I(actors[a], kThigh + s)].z - w.p[I(actors[a], kCalf + s)].z > 4.0f; };
                const Vec3 trunk = Norm((w.p[I(actors[a], kUpperArm)] + w.p[I(actors[a], kUpperArmR)]) * 0.5f - w.p[I(actors[a], kPelvis)]);
                rests = w.p[I(actors[a], kPelvis)].z < 20.0f && (trunk.z < 0.5f || !(kneelsOn(0) && kneelsOn(1)));
            }
            Sample(actors[a].clip, 0.0f, pose);
            Fk(actors[a].sk, pose, Frame{ actors[a].offQ, actors[a].offT }, w);
            if (rests) {
                Vec3 t = (w.p[I(actors[a], kUpperArm)] + w.p[I(actors[a], kUpperArmR)]) * 0.5f - w.p[I(actors[a], kPelvis)];
                if (std::sqrt(t.x * t.x + t.y * t.y) < 0.5f * Len(t)) {   // sitting up: its feet are the way it faces
                    const Vec3 across = w.p[I(actors[a], kThighR)] - w.p[I(actors[a], kThigh)];
                    t                 = Cross(Vec3{ 0, 0, 1 }, across) * -1.0f;
                }
                res.who = static_cast<int>(a);
                turn    = QAxis({ 0, 0, 1 }, std::atan2(t.x, t.y));   // the head toward +y
                hips0   = QRot(turn, w.p[I(actors[a], kPelvis)]);
            }
        }
        if (res.who < 0) {
            return res;
        }
        // the top: from the edge on, away from where the scene is carried; the floor below it
        // (at least 60 units past the resting hips, and 25 past whatever of anybody is nearest it: every body starts on the top)
        const float way   = a_headFirst ? 1.0f : -1.0f;
        float       ahead = kAhead;
        for (const auto& A : actors) {
            thread_local Pose pose;
            World             w;
            Sample(A.clip, 0.0f, pose);
            Fk(A.sk, pose, Frame{ QNorm(QMul(turn, A.offQ)), QRot(turn, A.offT) }, w);
            for (int b : { kPelvis, kCalf, kCalfR, kFoot, kFootR, kHead, kHand, kHandR }) {
                if (w.p[I(A, b)].z < 40.0f) {
                    ahead = (std::max)(ahead, (w.p[I(A, b)].y - hips0.y) * way + 25.0f);
                }
            }
        }
        const float edgeY = hips0.y + way * ahead;
        world.boxes.clear();
        world.boxes.push_back({ { -5000, -5000, -a_top - 50 }, { 5000, 5000, -a_top } });
        world.boxes.push_back(a_headFirst ? Box{ { -400, edgeY - 700, -a_top }, { 400, edgeY, 0 } } : Box{ { -400, edgeY, -a_top }, { 400, edgeY + 700, 0 } });
        const auto past = [&](const Vec3& p) { return (edgeY - p.y) * -way; };   // how far a point is past the edge (negative: still on the top)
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
        Vec3  pos, velocity;
        float still = 0.0f, sinceMoved = 99.0f, backGone = 0.0f;
        int   phase = 0;   // 0 toward the edge, 1 stopped there, 2 back, 3 stopped again; a_down: 5 let down, 6 sitting at the side, 7 carried away, 8 stopped
        float downOut = 0.0f, outDone = 0.0f, extraOut = 0.0f, sunk = 0.0f, awayGone = 0.0f, startElev = 0.0f;
        bool  dumped = false;
        int   frame = 0;
        float stopPast = 0.0f, liftStall = 0.0f, settled = 0.0f, above = 0.0f;   // (above: the resting trunk over the clip's, as the clip is now)
        for (float time = 0.0f; time < (g_up ? 90.0f : 40.0f) && phase != 4; time += kDt, ++frame) {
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
                res.pelvisTurn = (std::max)(res.pelvisTurn, A.joins.hips ? Deg(QAngle(game.r[I(A, kPelvis)], clipPose.r[I(A, kPelvis)])) : 0.0f);
            }
            // measures, once the scene stands at the edge
            if (phase == 1 && still > 0.6f) {
                const Actor& W = actors[static_cast<std::size_t>(res.who)];
                res.hipsGap    = -past(W.world.p[I(W, kPelvis)]);
                res.down = res.kneeling = res.reaching = res.kneelDown = 0;
                for (const auto& A : actors) {
                    const auto kneelsOn = [&](int s) { return A.clipWorld.p[I(A, kCalf + s)].z < 13.0f && A.clipWorld.p[I(A, kThigh + s)].z - A.clipWorld.p[I(A, kCalf + s)].z > 4.0f; };
                    const Vec3 trunk    = Norm((A.clipWorld.p[I(A, kUpperArm)] + A.clipWorld.p[I(A, kUpperArmR)]) * 0.5f - A.clipWorld.p[I(A, kPelvis)]);
                    // (low on both knees with the trunk up is kneeling, not sitting)
                    const bool rests    = A.clipWorld.p[I(A, kPelvis)].z < 20.0f && (trunk.z < 0.5f || !(kneelsOn(0) && kneelsOn(1)));
                    if (rests) {
                        res.restPast = (std::max)(res.restPast, past(A.world.p[I(A, kPelvis)]));
                        for (int b : { kUpperArm, kUpperArmR, kHead }) {
                            if (A.world.p[I(A, b)].z < 14.0f) {
                                res.restPast = (std::max)(res.restPast, past(A.world.p[I(A, b)]));
                            }
                        }
                    }
                    for (int s = 0; s < 2; ++s) {
                        const Vec3 hip = A.world.p[I(A, kThigh + s)], knee = A.world.p[I(A, kCalf + s)], foot = A.world.p[I(A, kFoot + s)];
                        const Vec3 knee0 = A.clipWorld.p[I(A, kCalf + s)], foot0 = A.clipWorld.p[I(A, kFoot + s)], hip0 = A.clipWorld.p[I(A, kThigh + s)];
                        res.kneeling += !rests && knee0.z < 13.0f && hip0.z - knee0.z > 4.0f ? 1 : 0;
                        res.down += A.gait.Down(s) ? 1 : 0;
                        res.kneelDown += A.gait.Down(s) && !rests ? 1 : 0;
                        res.reaching += A.gait.Reaching(s) ? 1 : 0;
                        if (A.gait.Down(s) && (A.gait.Swinging(s) || A.gait.Reaching(s))) {
                            continue;
                        }
                        if (A.gait.Down(s)) {
                            // inside the top: the leg's two bones, sampled
                            for (int i = 0; i <= 8; ++i) {
                                const float u = static_cast<float>(i) / 8.0f;
                                for (const Vec3& p : { hip + (knee - hip) * u, knee + (foot - knee) * u }) {
                                    if (past(p) < 0.0f && p.z < 0.0f) {
                                        res.inBox = (std::max)(res.inBox, (std::min)(-past(p), -p.z));
                                    }
                                }
                            }
                            res.miss     = (std::max)(res.miss, A.fb.legMiss[s]);
                            res.ankleOff = (std::max)(res.ankleOff, std::fabs(foot.z - (-a_top + K::kAnkle)) - (A.cmd.leg[s].heel > 0.0f ? 5.0f : 0.0f));
                            res.heel     = (std::max)(res.heel, A.cmd.leg[s].heel);
                            res.bend     = (std::min)(res.bend, Len(foot - hip) / (Len(knee - hip) + Len(foot - knee)));
                        } else if (!rests && knee0.z < 13.0f && hip0.z - knee0.z > 4.0f) {
                            // a kneeling leg rests on its shin: nothing is under it when both its ends are past the edge
                            if ((std::min)(past(knee), past(foot)) > 1.0f && knee.z < 13.0f) {
                                res.kneeAirMost = (std::max)(res.kneeAirMost, (std::min)(past(knee), past(foot)));
                            }
                        } else if (!rests && foot0.z < 12.0f && knee0.z - foot0.z > 8.0f && hip0.z > 40.0f) {
                            if (past(foot) > 1.0f && foot.z < 14.0f) {
                                res.footAirMost = (std::max)(res.footAirMost, past(foot));
                            }
                        }
                    }
                }
            }
            if (phase >= 5) {
                const Actor& W = actors[static_cast<std::size_t>(res.who)];
                const Vec3   t = (W.world.p[I(W, kUpperArm)] + W.world.p[I(W, kUpperArmR)]) * 0.5f - W.world.p[I(W, kPelvis)];
                const float  elev = Deg(std::atan2(t.z, std::sqrt(t.x * t.x + t.y * t.y)));
                for (const auto& A : actors) {
                    for (int b : { kPelvis, kSpine2, kUpperArm, kUpperArmR, kHead }) {
                        const Vec3 p = A.world.p[I(A, b)];
                        if (past(p) < 0.0f && p.z < 0.0f) {
                            float& deepest = phase >= 10 ? res.upTrunkInBox : res.trunkInBox;
                            deepest        = (std::max)(deepest, (std::min)(-past(p), -p.z));
                        }
                    }
                    if (phase == 13 && settled > 0.5f) {
                        for (int b : { kCalf, kCalfR, kFoot, kFootR }) {
                            const Vec3 p = A.world.p[I(A, b)];
                            if (past(p) < 0.0f && p.z < 0.0f) {
                                res.upLegInBox = (std::max)(res.upLegInBox, (std::min)(-past(p), -p.z));
                            }
                        }
                    }
                    if (phase == 6 && still > 0.8f) {
                        for (int b : { kCalf, kCalfR, kFoot, kFootR }) {
                            const Vec3 p = A.world.p[I(A, b)];
                            if (past(p) < 0.0f && p.z < 0.0f) {
                                res.legInBox = (std::max)(res.legInBox, (std::min)(-past(p), -p.z));
                            }
                        }
                    }
                }
                if (phase == 6 && still > 0.8f) {
                    res.sideRaise  = elev - startElev;
                    res.sideGap    = past(W.world.p[I(W, kPelvis)]);
                    res.downsFloor = 0;
                    for (const auto& A : actors) {
                        res.downsFloor += (A.gait.Down(0) ? 1 : 0) + (A.gait.Down(1) ? 1 : 0);
                    }
                }
                if (phase == 8) {
                    res.awayRaise = elev - startElev;
                }
                {
                    const Vec3 c = (W.clipWorld.p[I(W, kUpperArm)] + W.clipWorld.p[I(W, kUpperArmR)]) * 0.5f - W.clipWorld.p[I(W, kPelvis)];
                    above        = elev - Deg(std::atan2(c.z, std::sqrt(c.x * c.x + c.y * c.y)));
                }
                if (phase == 11 && sunk >= a_top - 0.01f) {
                    res.liftRaise = above;
                }
                if (phase == 13) {
                    res.endRaise  = above;
                    res.upHipsOff = std::fabs(past(W.world.p[I(W, kPelvis)]) - stopPast);
                }
                res.extraOut = extraOut;
            } else if (frame == 0) {
                const Actor& W = actors[static_cast<std::size_t>(res.who)];
                const Vec3   t = (W.clipWorld.p[I(W, kUpperArm)] + W.clipWorld.p[I(W, kUpperArmR)]) * 0.5f - W.clipWorld.p[I(W, kPelvis)];
                startElev      = Deg(std::atan2(t.z, std::sqrt(t.x * t.x + t.y * t.y)));
            }
            if (g_dump) {
                if (!dumped) {
                    dumped = true;
                    std::fprintf(g_dump, "frame,seg,time,actor,pace,travelled,legL,legR,kindL,kindR,caption,handL,handR");
                    for (const auto& n : actors[0].clip.names) {
                        std::fprintf(g_dump, ",%s.x,%s.y,%s.z", n.c_str(), n.c_str(), n.c_str());
                    }
                    std::fprintf(g_dump, "\n");
                    if (std::FILE* top = std::fopen((std::string(std::getenv("PFA_DUMP")) + ".top").c_str(), "w")) {
                        std::fprintf(top, "%.2f %.2f %d\n", edgeY, a_top, a_headFirst ? -1 : 1);
                        std::fclose(top);
                    }
                }
                int downs = 0, reaching = 0;
                for (const auto& A : actors) {
                    for (int s = 0; s < 2; ++s) {
                        downs += A.gait.Down(s) && !A.gait.Reaching(s) && !A.gait.Swinging(s) ? 1 : 0;
                        reaching += A.gait.Reaching(s) || (A.gait.Down(s) && A.gait.Swinging(s)) ? 1 : 0;
                    }
                }
                const Actor& W = actors[static_cast<std::size_t>(res.who)];
                char         caption[160];
                std::snprintf(caption, sizeof caption, "%s: hips %.0f %s the edge%s",
                    phase == 0 ? "carried to the edge" : phase == 1 ? "stopped" : phase == 2 ? "carried back" : phase == 3 ? "back on the top" : phase == 5 ? "let down to the floor" : phase == 6 ? "on the floor, against the side" : phase == 9 ? "the back cannot rise: taken back up" : phase == 10 ? "carried back to the bed" : phase == 11 ? "lifted" : phase == 12 ? "in over the edge" : phase == 13 ? "back on the bed" : "carried away from the bed",
                    std::fabs(past(W.world.p[I(W, kPelvis)])), past(W.world.p[I(W, kPelvis)]) > 0.0f ? "past" : "inside",
                    downs >= 4 ? "; four feet on the floor" : downs == 3 ? "; three feet on the floor" : downs == 2 ? "; two feet on the floor" : downs == 1 ? "; one foot on the floor" : reaching > 0 ? "; legs going over the edge" : "");
                for (std::size_t o = 0; o < actors.size(); ++o) {
                    const Actor& A = actors[o];
                    std::fprintf(g_dump, "%d,0,%.3f,%zu,0,%.1f,%d,%d,0,0,%s,0,0", frame, time, o, res.travelled, A.gait.Swinging(0) ? 2 : A.gait.On(0) ? 1 : 0, A.gait.Swinging(1) ? 2 : A.gait.On(1) ? 1 : 0, caption);
                    for (int i = 0; i < A.clip.bones; ++i) {
                        std::fprintf(g_dump, ",%.2f,%.2f,%.2f", A.world.p[static_cast<std::size_t>(i)].x, A.world.p[static_cast<std::size_t>(i)].y, A.world.p[static_cast<std::size_t>(i)].z + a_top);
                    }
                    std::fprintf(g_dump, "\n");
                }
            }
            if (std::getenv("PFA_EDGE_DEBUG") && frame % 20 == 0) {
                for (std::size_t o = 0; o < actors.size(); ++o) {
                    const Actor& A = actors[o];
                    const Vec3 tr = (A.world.p[I(A, kUpperArm)] + A.world.p[I(A, kUpperArmR)]) * 0.5f - A.world.p[I(A, kPelvis)], tc = (A.clipWorld.p[I(A, kUpperArm)] + A.clipWorld.p[I(A, kUpperArmR)]) * 0.5f - A.clipWorld.p[I(A, kPelvis)];
                    std::printf("  [trunk up %.0f, clip %.0f; drop %.1f]", Deg(std::atan2(tr.z, std::sqrt(tr.x * tr.x + tr.y * tr.y))), Deg(std::atan2(tc.z, std::sqrt(tc.x * tc.x + tc.y * tc.y))), (std::min)(A.rest.Drop(), 999.0f));
                    std::printf("  t %.1f ph %d actor %zu%s room %.1f rest %.0f%s%s joins h%d m%d a%d%d pitch %.0f | pelvis past %.0f z %.0f |", time, phase, o, static_cast<int>(o) == res.who ? "*" : "", (std::min)(A.gait.Room(), 999.0f),
                        A.rest.Raise(), A.rest.Held() ? " held" : "", A.rest.Waits() ? " waits" : "", A.joins.hips ? 1 : 0, A.joins.head ? 1 : 0, A.joins.hand[0] ? 1 : 0, A.joins.hand[1] ? 1 : 0, A.fb.pitch,
                        past(A.world.p[I(A, kPelvis)]), A.world.p[I(A, kPelvis)].z);
                    for (int s = 0; s < 2; ++s) {
                        std::printf(" leg%d %s%s hip %.0f/%.0f knee %.0f/%.0f foot %.0f/%.0f miss %.1f |", s, A.gait.Down(s) ? (A.gait.Reaching(s) ? "REACH" : "DOWN") : A.gait.Knee(s) ? "knee" : A.gait.Push(s) ? "push" : A.gait.On(s) ? "foot" : "clip",
                            A.gait.Swinging(s) ? "~" : "", past(A.world.p[I(A, kThigh + s)]), A.world.p[I(A, kThigh + s)].z, past(A.world.p[I(A, kCalf + s)]), A.world.p[I(A, kCalf + s)].z,
                            past(A.world.p[I(A, kFoot + s)]), A.world.p[I(A, kFoot + s)].z, A.fb.legMiss[s]);
                    }
                    std::printf("\n");
                }
            }
            // the mover: toward the edge until a body says stop, then back
            float room = 1e6f;
            for (const auto& A : actors) {
                room = (std::min)(room, A.gait.Room());
            }
            Vec3 step;
            if (time > 0.5f && phase == 0) {
                const bool go = a_edges ? room > 0.5f && res.travelled < ahead + 60.0f : res.travelled < a_carry;
                if (go) {
                    step = Vec3{ 0, way * (std::min)(kPace * kDt, a_edges ? (std::max)(room, 0.0f) : 1e6f), 0 };
                } else {
                    res.stopped = a_edges ? room <= 0.5f : true;
                    res.room    = room;
                    phase       = 1;
                    still       = 0.0f;
                }
            } else if (phase == 1 && a_down && (still += kDt) > 1.0f) {
                // let down: out until the hips are 10 units clear of the side, then down to the floor
                phase    = 5;
                stopPast = past(actors[static_cast<std::size_t>(res.who)].world.p[I(actors[static_cast<std::size_t>(res.who)], kPelvis)]);
                downOut  = 10.0f - past(actors[static_cast<std::size_t>(res.who)].world.p[I(actors[static_cast<std::size_t>(res.who)], kPelvis)]);
                for (std::size_t a = 0; a < actors.size(); ++a) {   // everybody else stands on the floor already
                    const Actor& A = actors[a];
                    const bool   rests = A.clipWorld.p[I(A, kPelvis)].z - pos.z < 20.0f;
                    // (... and nobody's hips would still be in over the top once the scene has moved out)
                    if (static_cast<int>(a) != res.who && ((!rests && !(A.gait.Down(0) && A.gait.Down(1) && !A.gait.Reaching(0) && !A.gait.Reaching(1))) || past(A.world.p[I(A, kPelvis)]) + downOut < 4.0f)) {
                        res.refused = 1;
                        phase       = 4;
                    }
                }
            } else if (phase == 5) {
                // Out until the hips are clear of the side, then down, no faster than the backs rise for the corner
                // (BackRest::Drop). A back that can rise no more: farther out instead, where a lower back clears the
                // corner too (it ends reclining against the edge, or flat on the floor), 50 units at most. No way on
                // for a second and a half: back up, it cannot be done.
                float drop = 1e6f;
                for (const auto& A : actors) {
                    drop = (std::min)(drop, A.rest.Drop());
                }
                bool progress = false;
                if (outDone < downOut) {
                    const float d = (std::min)(downOut / 0.8f * kDt, downOut - outDone);
                    step.y        = way * d;
                    outDone += d;
                    progress = true;
                }
                if (outDone >= 0.5f * downOut && sunk < a_top) {
                    const float d = (std::min)({ a_top / 1.2f * kDt, (std::max)(drop, 0.0f), a_top - sunk });
                    if (d > 0.02f) {
                        step.z = -d;
                        sunk += d;
                        progress = true;
                    } else if (outDone >= downOut && extraOut < 50.0f) {
                        step.y = way * kPace * kDt;
                        extraOut += kPace * kDt;
                        progress = true;
                    }
                }
                still = progress ? 0.0f : still + kDt;
                res.downTime += kDt;
                if (still > 1.5f) {
                    res.refused = 2;
                    phase       = 9;
                } else if (sunk >= a_top - 0.01f) {
                    phase = 6;
                    still = 0.0f;
                }
            } else if (phase == 9) {   // taken back up, then back in
                if (sunk > 0.0f) {
                    const float d = (std::min)(a_top / 1.2f * kDt, sunk);
                    step.z        = d;
                    sunk -= d;
                } else if (outDone + extraOut > 0.0f) {
                    const float d = (std::min)(2.0f * kPace * kDt, outDone + extraOut);
                    step.y        = -way * d;
                    (extraOut > 0.0f ? extraOut : outDone) -= (std::min)(d, extraOut > 0.0f ? extraOut : outDone);
                } else {
                    phase = 4;
                }
            } else if (phase == 6 && (still += kDt) > 1.5f) {
                phase = 7;
            } else if (phase == 7) {
                if (awayGone < 30.0f) {
                    step = Vec3{ 0, way * kPace * kDt, 0 };
                    awayGone += kPace * kDt;
                } else {
                    phase = 8;
                    still = 0.0f;
                }
            } else if (phase == 8 && (still += kDt) > 1.0f) {
                phase     = g_up ? 10 : 4;
                liftStall = 0.0f;
            } else if (phase == 10) {
                // Back to the side, on the floor, head first: until the hips are 10 units clear of it again, or a back
                // is on it and rises no further (no way on for a second).
                const Actor& W   = actors[static_cast<std::size_t>(res.who)];
                const float  gap = past(W.world.p[I(W, kPelvis)]);
                float        back = 1e6f;
                for (const auto& A : actors) {
                    back = (std::min)(back, A.rest.Room());
                }
                res.upTime += kDt;
                if (gap > 10.01f && back > 0.5f) {
                    step      = Vec3{ 0, -way * (std::min)({ kPace * kDt, back, gap - 10.0f }), 0 };
                    liftStall = 0.0f;
                } else if (gap <= 10.01f || (liftStall += kDt) > 1.0f) {
                    phase       = 11;
                    res.liftGap = gap;
                }
            } else if (phase == 11) {   // lifted, as it is, to the top's height
                res.upTime += kDt;
                if (sunk > 0.0f) {
                    const float d = (std::min)(a_top / 1.2f * kDt, sunk);
                    step.z        = d;
                    sunk -= d;
                } else {
                    phase = 12;
                }
            } else if (phase == 12) {   // in over the edge, to where it had stopped
                const Actor& W   = actors[static_cast<std::size_t>(res.who)];
                const float  gap = past(W.world.p[I(W, kPelvis)]) - stopPast;
                res.upTime += kDt;
                if (gap > 0.05f) {
                    step = Vec3{ 0, -way * (std::min)(kPace * kDt, gap), 0 };
                } else {
                    phase   = 13;
                    still   = 0.0f;
                    settled = 0.0f;
                }
            } else if (phase == 13) {   // left to settle: the back down again, the legs the clip's
                still += kDt;
                const bool raised = std::fabs(above) > 4.0f;   // (a partner that stands beside the top bent over it keeps its own raise: the corner)
                settled           = raised ? 0.0f : settled + kDt;
                res.upTime += raised ? kDt : 0.0f;
                if (settled > 1.5f || still > 14.0f) {
                    for (const auto& A : actors) {
                        for (int s = 0; s < 2; ++s) {
                            res.upStillDown += A.gait.Down(s) && past(A.world.p[I(A, kThigh + s)]) < -14.0f ? 1 : 0;
                        }
                    }
                    res.upDone = settled > 1.5f ? 1 : 2;
                    phase      = 4;
                }
            } else if (phase == 1 && (still += kDt) > 1.5f) {
                phase = 2;
            } else if (phase == 2) {
                if (backGone < kBack) {
                    step = Vec3{ 0, -way * kPace * kDt, 0 };
                    backGone += kPace * kDt;
                } else {
                    phase = 3;
                    still = 0.0f;
                }
            } else if (phase == 3 && (still += kDt) > 1.0f) {
                for (const auto& A : actors) {   // down with its hip well back in over the top: it should be the clip's leg again
                    for (int s = 0; s < 2; ++s) {
                        res.stillDown += A.gait.Down(s) && past(A.world.p[I(A, kThigh + s)]) < -14.0f ? 1 : 0;
                    }
                }
                phase = 4;
            }
            const bool move = Len(step) > 1e-5f;
            velocity        = move ? Vec3{ step.x, step.y, 0.0f } * (1.0f / kDt) : Vec3{};
            pos             = pos + step;
            res.travelled += phase == 0 ? Len(step) : 0.0f;
            sinceMoved = move ? 0.0f : sinceMoved + kDt;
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
                    A.gait.Update({ &A.fb, kDt, velocity, sinceMoved < 0.5f, &world, pos.z, actors.size() == 1, others.data(), static_cast<int>(others.size()), a_edges }, cmd.leg);
                    cmd.shift = A.gait.Shift();
                    if (a_down) {   // the back rest: the side of the top is what a body let down beside it sits against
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
                if (A.fb.frames > 0 && a_down) {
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
        std::printf("usage: edge <list.txt> <rows.csv> [top height]\n");
        return 2;
    }
    const float top       = argc > 3 ? static_cast<float>(std::atof(argv[3])) : 37.0f;
    const bool  headFirst = std::getenv("PFA_EDGE_HEAD") && std::atoi(std::getenv("PFA_EDGE_HEAD")) != 0;
    const bool  off       = std::getenv("PFA_EDGE_OFF") && std::atoi(std::getenv("PFA_EDGE_OFF")) != 0;
    const bool  down      = std::getenv("PFA_EDGE_DOWN") && std::atoi(std::getenv("PFA_EDGE_DOWN")) != 0;
    g_up                  = down && std::getenv("PFA_EDGE_UP") && std::atoi(std::getenv("PFA_EDGE_UP")) != 0;
    std::ifstream list(argv[1]);
    std::FILE*    out = std::fopen(argv[2], "a");
    std::string   line;
    int           done = 0;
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
        std::FILE* keep = g_dump;
        if (const char* dump = std::getenv("PFA_DUMP"); dump && !keep) {
            keep = std::fopen(dump, "w");
        }
        if (down) {   // to the edge, down onto the floor beside the top, away: rows of their own
            g_dump         = keep;
            const Result r = Run(actors, top, true, false, 0.0f, true);
            if (r.who >= 0) {
                std::fprintf(out, "%s,%zu,%d,%.0f,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%.1f,%.1f,%d,%.1f,%.1f", parts[0].c_str(), actors.size(), r.who + 1, top, r.stopped ? 1 : 0, r.hipsGap, r.trunkInBox, r.legInBox, r.sideRaise, r.sideGap,
                    r.downsFloor, r.awayRaise, r.pelvisTurn, r.refused, r.downTime, r.extraOut);
                if (g_up) {
                    std::fprintf(out, ",%d,%.1f,%.1f,%d,%.1f,%.1f,%.1f,%.1f,%.1f", r.upDone, r.upTrunkInBox, r.upLegInBox, r.upStillDown, r.upTime, r.liftGap, r.liftRaise, r.endRaise, r.upHipsOff);
                }
                std::fprintf(out, "\n");
                ++done;
            }
            continue;
        }
        // with the edges first: how far it went is how far the run without them is carried
        g_dump             = off ? nullptr : keep;
        const Result with  = Run(actors, top, true, headFirst, 0.0f);
        if (with.who < 0) {
            g_dump = keep;
            continue;   // nobody rests on the ground
        }
        g_dump             = off ? keep : nullptr;
        const Result plain = Run(actors, top, false, headFirst, with.stopped ? with.travelled : 80.0f);
        g_dump             = keep;
        std::fprintf(out, "%s,%zu,%d,%.0f,%d,%.1f,%.1f,%.1f,%d,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%d,%.1f,%.1f,%.1f,%.1f,%d,%d\n", parts[0].c_str(), actors.size(), with.who + 1, top, with.stopped ? 1 : 0, with.travelled,
            with.hipsGap, with.restPast, with.kneeling, with.down, with.kneeAirMost, with.footAirMost, with.inBox, with.miss, with.ankleOff, with.heel, with.bend, with.stillDown, plain.restPast, plain.kneeAirMost, plain.footAirMost, with.pelvisTurn, with.reaching, with.kneelDown);
        ++done;
    }
    std::fclose(out);
    std::printf("%d stages with a body resting on the top\n", done);
    return 0;
}
