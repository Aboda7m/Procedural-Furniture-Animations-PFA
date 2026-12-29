// survey.cpp
// "What happens if the player tries to move this scene?", asked of many scenes at once. Each line of the list is one
// stage of one scene with one clip per actor; the stage is carried forward, back and sideways on flat ground at the
// pace its bodies allow, with the plugin's own code (limb driver for actor 1, stepping legs for all), and one row per
// actor is written: how the body is held, what it rests on, whether its legs took part and how well, what its arms
// did, and what of it is near a partner. The list: docs/simulation.md.
//
//   g++ -std=c++20 -O1 -I src -I tools/simulate tools/simulate/survey.cpp src/core/*.cpp -o survey
//   ./survey <list.txt> <rows.csv>        list line: id|a1.clip|a2.clip|...
#include "common.h"
#include "core/Joins.h"

#include <cstdlib>

static const int kJoints[] = { kPelvis, kSpine2, kHead, kThigh, kThighR, kCalf, kCalfR, kFoot, kFootR, kUpperArm, kUpperArmR, kForearm, kForearmR, kHand, kHandR };

struct Leg
{
    int   asKnee = 0, asFoot = 0, steps = 0, planted = 0, flips = 0;
    float slide = 0, travel = 0, miss = 0, turn = 0, zLo = 1e9f, zHi = -1e9f;
    int   sincePlant = 0;
    bool  wasSwing = false;
    Vec3  last;
};
struct Actor
{
    Clip        clip;
    Skeleton    sk;
    SolverState st;
    Feedback    fb;
    Command     cmd;
    Gait        gait;
    Brain       brain;
    Env         env;
    float       look = 0;
    World       world;
    Vec3        offT;                                  // the framework's own placement of this actor in the stage: side, forward, up
    Quat        offQ;                                  // ... and its turn
    float       rise = 0;                              // most the hips were raised above the clip's
    int         pushFrames = 0;                        // frames a heel pushed
    int         paddleFrames = 0, flippedFrames = 0;   // frames a hand walked on the ground; a leg was folded back over the body
    float       paddleSlide[2]{}, paddleTravel[2]{};
    Vec3        lastPaddle[2];
    int         paddlePlanted[2]{};
    bool        handHeld[2]{};                         // a hand on a partner (as the driver reads it: 0.6 s of one reading before it changes)
    float       handVote[2]{};
    Pose        lastPose, lastClip;
    bool        haveLast = false;
    Leg         leg[2];
    std::string states, rule, means;
    float       trunkUp = 0, chestUp = 0, hips = 0;
    int         feet = 0, knees = 0, hands = 0, hipsDown = 0, shouldersDown = 0, headDown = 0;
    bool        lying = false;
    int         glide = 0, moving = 0;                 // frames travelling with neither leg taking part / frames travelling
    int         armDriven[2]{}, armStraight[2]{}, handPlanted[2]{};
    float       handSlide[2]{}, handTravel[2]{};
    Vec3        lastHand[2];
    float       headNear = 1e9f, chestNear = 1e9f, pelvisNear = 1e9f, handNear[2]{ 1e9f, 1e9f };   // nearest partner joint, least over the run
    float       heldUpper = 1e9f, heldLegs = 1e9f;     // a partner's hand nearest this actor's upper body / legs
    Joins       joins;                                 // where it joins a partner, over the whole loop
    float       headShift = 0;                         // most the driver moved its head from the clip's, units
    float       pelvisTurn = 0;                        // most the driver turned its pelvis from the clip's, degrees
    World       first;
};

struct Segment
{
    float amount, forward, strafe;
};

static std::FILE* g_dump = nullptr;   // PFA_DUMP=<file>: every frame's joints, for compare.py (one stage in the list)
static bool       g_hurry = false;    // PFA_HURRY=1: the scene is hurried along (Gait::Input::hurry)
static float      g_runFloor = 0.0f;  // PFA_RUN_FLOOR=90: ... and never goes slower than this (fSceneRunFloor)

static void Run(const std::string& id, std::vector<Actor>& actors, std::FILE* out)
{
    BoxWorld    world;
    const float dt = 1.0f / 60.0f;
    const auto  I  = [](const Actor& A, int b) { return static_cast<std::size_t>(A.sk.id[static_cast<std::size_t>(b)]); };
    // ── how each body is held, from the clip's first frames (no travel, nothing driven) ──
    for (auto& A : actors) {
        thread_local Pose pose;
        Sample(A.clip, 0.0f, pose);
        Command c;
        c.hasFloor = true;
        Solve(A.sk, pose, c, A.st, A.fb, dt);
        A.st = {};
        World w;
        Fk(A.sk, pose, Frame{ A.offQ, A.offT }, w);
        const Vec3 trunk  = Norm(w.p[I(A, kSpine2)] - w.p[I(A, kPelvis)]);
        const Vec3 chest  = Norm(Cross(trunk, w.p[I(A, kUpperArmR)] - w.p[I(A, kUpperArm)]));
        A.trunkUp         = trunk.z;
        A.chestUp         = chest.z;
        A.hips            = w.p[I(A, kPelvis)].z;
        A.feet            = (w.p[I(A, kFoot)].z < 14.0f) + (w.p[I(A, kFootR)].z < 14.0f);
        A.knees           = (w.p[I(A, kCalf)].z < 9.0f) + (w.p[I(A, kCalfR)].z < 9.0f);
        A.hands           = (w.p[I(A, kHand)].z < 10.0f) + (w.p[I(A, kHandR)].z < 10.0f);
        A.hipsDown        = A.hips < 14.0f;
        A.shouldersDown   = (std::min)(w.p[I(A, kUpperArm)].z, w.p[I(A, kUpperArmR)].z) < 12.0f;
        A.headDown        = w.p[I(A, kHead)].z < 12.0f;
        A.lying           = A.trunkUp < 0.5f && !(A.knees == 2 && A.hips > 20.0f);
        A.rule            = A.lying ? (A.chestUp > 0.6f ? "on back" : A.chestUp < -0.6f ? "on front" : "on side") : ToString(A.fb.posture.rule);
        // knees that cannot keep a spot (the thigh nearly level: sat back on the heels) carry nobody anywhere
        bool roomy = false;
        for (int s = 0; s < 2; ++s) {
            const float thigh = Len(w.p[I(A, kCalf + s)] - w.p[I(A, kThigh + s)]);
            const float under = std::clamp(w.p[I(A, kThigh + s)].z - w.p[I(A, kCalf + s)].z, 0.0f, thigh);
            const float lo = (std::max)(under - 3.0f, 0.0f), hi = (std::min)(under + 3.0f, thigh);
            roomy = roomy || std::sqrt((std::max)(thigh * thigh - lo * lo, 0.0f)) - std::sqrt((std::max)(thigh * thigh - hi * hi, 0.0f)) > 8.0f;
        }
        A.first           = w;
        A.means           = A.lying ? (A.feet ? "lying: feet down" : A.hands ? "lying: hands down" : "lying: nothing down")
                            : A.knees == 2 && !roomy ? "knees: sat low" : A.knees == 2 ? (A.hands == 2 ? "knees and hands" : "knees") : (A.feet >= 1 && A.knees == 0) ? "feet" : A.knees == 1 ? "one knee" : "carried";
        A.fb = {};
    }
    // ── where the bodies join, over one whole loop of the clips as they are (a loop goes in and out) ──
    if (actors.size() > 1 && std::getenv("PFA_NO_JOINS") == nullptr) {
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
    bool anyLying = false, anyKnees = false;
    for (auto& A : actors) {
        anyLying = anyLying || A.lying;
        anyLying = anyLying || A.means == "knees: sat low";
        anyKnees = anyKnees || A.means == "knees" || A.means == "knees and hands" || A.means == "one knee";
    }
    float pace = anyLying ? 15.0f : anyKnees ? 33.0f : 60.0f;   // until the gaits say (the slowest body that has legs to step with)
    float moveTime = 0, stuck = 0;
    bool  gaveUp = false;

    const Segment script[] = { { 0.4f, 0, 0 }, { 90, 1, 0 }, { 0.8f, 0, 0 }, { 60, -1, 0 }, { 0.5f, 0, 0 }, { 60, 0, 1 }, { 1.0f, 0, 0 } };
    Vec3  pos, velocity;
    float time = 0, sinceMoved = 99, travelled = 0;
    int   frameNo = 0;
    for (const auto& seg : script) {
        const bool move = seg.forward != 0 || seg.strafe != 0;
        float      left = move ? seg.amount : 0;
        // a slow scene is given 5 seconds a leg of the script, not the whole distance
        for (float t = 0; !gaveUp && (move ? left > 0 && t < 5.0f : t < seg.amount); t += dt, time += dt) {
            const float speed = Len(velocity);
            for (std::size_t a = 0; a < actors.size(); ++a) {
                auto& A = actors[a];
                Xf    mw;
                mw.t               = pos + A.offT;
                mw.q               = A.offQ;
                A.cmd.modelToWorld = mw;
                A.cmd.hasFloor     = true;
                A.cmd.floorZ       = 0;
                thread_local Pose pose, clipPose;
                Sample(A.clip, time, clipPose);
                pose = clipPose;
                Solve(A.sk, pose, A.cmd, A.st, A.fb, dt);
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
                A.rise = (std::max)(A.rise, A.fb.shift.z);
                A.pushFrames += speed > 1.0f && (A.gait.Push(0) || A.gait.Push(1));
                A.paddleFrames += speed > 1.0f && (A.gait.Paddling(0) || A.gait.Paddling(1));
                A.flippedFrames += speed > 1.0f && (A.gait.Flipped(0) || A.gait.Flipped(1));
                for (int s = 0; s < 2; ++s) {   // a hand that walks stays on its spot between its steps
                    const Vec3 hand    = A.world.p[I(A, kHand + s)];
                    A.paddlePlanted[s] = A.gait.Paddling(s) && !A.gait.HandSwings(s) ? A.paddlePlanted[s] + 1 : 0;
                    if (A.paddlePlanted[s] > 2 && speed > 5.0f) {
                        const Vec3 d = hand - A.lastPaddle[s];
                        A.paddleSlide[s] += std::sqrt(d.x * d.x + d.y * d.y);
                        A.paddleTravel[s] += speed * dt;
                    }
                    A.lastPaddle[s] = hand;
                }
                const int kindL = A.gait.Knee(0) ? 1 : A.gait.Push(0) ? 2 : 0, kindR = A.gait.Knee(1) ? 1 : A.gait.Push(1) ? 2 : 0;
                Frame f;
                f.t = pos + A.offT;
                f.q = A.offQ;
                Fk(A.sk, game, f, A.world);
                if (g_dump) {
                    if (frameNo == 0 && a == 0) {
                        std::fprintf(g_dump, "frame,seg,time,actor,pace,travelled,legL,legR,kindL,kindR");
                        for (const auto& n : A.clip.names) {
                            std::fprintf(g_dump, ",%s.x,%s.y,%s.z", n.c_str(), n.c_str(), n.c_str());
                        }
                        std::fprintf(g_dump, "\n");
                    }
                    std::fprintf(g_dump, "%d,%d,%.3f,%zu,%.1f,%.1f,%d,%d,%d,%d", frameNo, static_cast<int>(&seg - script), time, a, pace, travelled,
                        A.gait.Swinging(0) ? 2 : A.gait.On(0) ? 1 : 0, A.gait.Swinging(1) ? 2 : A.gait.On(1) ? 1 : 0, kindL, kindR);
                    for (int i = 0; i < A.clip.bones; ++i) {
                        const Vec3& p = A.world.p[static_cast<std::size_t>(i)];
                        std::fprintf(g_dump, ",%.2f,%.2f,%.2f", p.x, p.y, p.z);
                    }
                    std::fprintf(g_dump, "\n");
                }
                thread_local World clipWorld;
                Fk(A.sk, clipPose, f, clipWorld);
                A.pelvisTurn = (std::max)(A.pelvisTurn, Deg(QAngle(game.r[I(A, kPelvis)], clipPose.r[I(A, kPelvis)])));
                A.headShift  = (std::max)(A.headShift, Len(A.world.p[I(A, kHead)] - clipWorld.p[I(A, kHead)]));
                A.moving += speed > 5.0f;
                A.glide += speed > 5.0f && !A.gait.On(0) && !A.gait.On(1);
                for (int s = 0; s < 2; ++s) {
                    auto&      L     = A.leg[s];
                    const bool knee  = A.gait.Knee(s);
                    const Vec3 at    = A.world.p[I(A, (knee ? kCalf : kFoot) + s)];
                    const bool swing = A.gait.Swinging(s);
                    L.steps += swing && !L.wasSwing;
                    L.asKnee += A.gait.On(s) && knee;
                    L.asFoot += A.gait.On(s) && !knee;
                    L.sincePlant = A.gait.On(s) && !swing ? L.sincePlant + 1 : 0;
                    if (L.sincePlant > 2 && speed > 5.0f) {
                        const Vec3 d = at - L.last;
                        L.slide += std::sqrt(d.x * d.x + d.y * d.y);
                        L.travel += speed * dt;
                        L.zLo = (std::min)(L.zLo, at.z);
                        L.zHi = (std::max)(L.zHi, at.z);
                        ++L.planted;
                    }
                    L.miss = (std::max)(L.miss, A.fb.legMiss[s]);
                    const auto bend = [](const Vec3& h, const Vec3& k, const Vec3& f2) {
                        const Vec3 line = f2 - h;
                        return k - (h + line * (Dot(k - h, line) / (std::max)(Dot(line, line), 1e-4f)));
                    };
                    const Vec3 b1 = bend(A.world.p[I(A, kThigh + s)], A.world.p[I(A, kCalf + s)], A.world.p[I(A, kFoot + s)]);
                    const Vec3 b0 = bend(clipWorld.p[I(A, kThigh + s)], clipWorld.p[I(A, kCalf + s)], clipWorld.p[I(A, kFoot + s)]);
                    L.flips += A.st.legOn[s] && !knee && Len(b0) > 2.0f && Len(b1) > 2.0f && Dot(Norm(b0), Norm(b1)) < 0.0f;
                    if (A.haveLast) {
                        for (int b : { kThigh + s, kCalf + s, kFoot + s }) {
                            L.turn = (std::max)(L.turn, Deg(QAngle(A.lastPose.r[I(A, b)], game.r[I(A, b)])) - Deg(QAngle(A.lastClip.r[I(A, b)], clipPose.r[I(A, b)])));
                        }
                    }
                    L.last     = at;
                    L.wasSwing = swing;
                    if (a == 0) {   // the arms of the first actor
                        const Vec3 hand = A.world.p[I(A, kHand + s)];
                        if (A.cmd.hand[s].drive) {
                            ++A.armDriven[s];
                            A.armStraight[s] += Len(hand - A.world.p[I(A, kUpperArm + s)]) / (std::max)(A.fb.armLength[s], 1.0f) > 0.985f;
                        }
                        Vec3 plant;
                        if (A.brain.Planted(s, plant) && A.fb.weight > 0.999f && speed > 5.0f) {
                            A.handSlide[s] += Len(hand - A.lastHand[s]);
                            A.handTravel[s] += speed * dt;
                            ++A.handPlanted[s];
                        }
                        A.lastHand[s] = hand;
                    }
                }
                A.lastPose = game;
                A.lastClip = clipPose;
                A.haveLast = true;
            }
            // what of each body is near a partner (the clip's own pose: from the world just made, hands included)
            for (std::size_t a = 0; a < actors.size(); ++a) {
                auto& A = actors[a];
                for (std::size_t o = 0; o < actors.size(); ++o) {
                    if (o == a) {
                        continue;
                    }
                    const auto& O = actors[o];
                    for (int b : kJoints) {
                        const Vec3& q = O.world.p[I(O, b)];
                        A.headNear    = (std::min)(A.headNear, Len(A.world.p[I(A, kHead)] - q));
                        A.chestNear   = (std::min)(A.chestNear, Len(A.world.p[I(A, kSpine2)] - q));
                        for (int s = 0; s < 2; ++s) {
                            A.handNear[s] = (std::min)(A.handNear[s], Len(A.world.p[I(A, kHand + s)] - q));
                        }
                    }
                    A.pelvisNear = (std::min)(A.pelvisNear, Len(A.world.p[I(A, kPelvis)] - O.world.p[I(O, kPelvis)]));
                    for (int s = 0; s < 2; ++s) {
                        const Vec3& h = O.world.p[I(O, kHand + s)];
                        for (int b : { kHead, kSpine2, kUpperArm, kUpperArmR, kForearm, kForearmR }) {
                            A.heldUpper = (std::min)(A.heldUpper, Len(A.world.p[I(A, b)] - h));
                        }
                        for (int b : { kThigh, kThighR, kCalf, kCalfR, kFoot, kFootR }) {
                            A.heldLegs = (std::min)(A.heldLegs, Len(A.world.p[I(A, b)] - h));
                        }
                    }
                }
            }
            // the mover
            velocity = {};
            if (move) {
                // the slowest body with a real pace; with none, the slowest of those that can only shuffle
                float slowest = 0.0f, shuffle = 0.0f;
                bool  known   = false;
                for (const auto& A : actors) {
                    known = known || A.fb.frames > 1;
                    if (A.fb.frames > 1 && A.gait.Pace() > 0.0f) {
                        float& of = A.gait.Weak() ? shuffle : slowest;
                        of        = of > 0.0f ? (std::min)(of, A.gait.Pace()) : A.gait.Pace();
                    }
                }
                slowest = slowest > 0.0f ? slowest : shuffle;
                if (known) {
                    pace = slowest;
                    for (const auto& A : actors) {   // a body pulled along the ground holds the scene back
                        if (pace > 0.0f && A.gait.Drag() > 0.0f) {
                            pace = (std::min)(pace, A.gait.Drag());
                        }
                    }
                }
                if (g_hurry && g_runFloor > 0.0f && known) {   // as the plugin's mover: a scene that runs never goes slower than this
                    pace = (std::max)(pace, g_runFloor);
                }
                stuck  = pace < 0.5f ? stuck + dt : 0.0f;
                gaveUp = stuck > 0.5f;   // nobody has anything to step with: the scene stays where it is
                const Vec3 dir = Norm(Vec3{ seg.strafe, seg.forward, 0 });
                velocity       = dir * pace;
                pos            = pos + velocity * dt;
                left -= pace * dt;
                travelled += pace * dt;
                moveTime += pace > 0.5f ? dt : 0.0f;
            }
            sinceMoved = move ? 0.0f : sinceMoved + dt;
            ++frameNo;
            // the main-thread side
            for (std::size_t a = 0; a < actors.size(); ++a) {
                auto& A = actors[a];
                Xf    mw;
                mw.t = pos + A.offT;
                mw.q = A.offQ;
                Command cmd;
                cmd.modelToWorld = mw;
                cmd.hasFloor     = true;
                if (a == 0 && A.fb.frames > 0) {
                    A.look -= dt;
                    const auto state = A.brain.GetState();
                    if (A.look <= 0.0f && (state == State::kWalk || state == State::kIdle || state == State::kOff)) {
                        A.look          = 0.15f;
                        const float shZ = (A.fb.clipShoulder[0].z + A.fb.clipShoulder[1].z) * 0.5f;
                        A.env           = Look(world, A.fb.body.ToWorld({ 0, (std::min)(A.fb.clipShoulder[0].y, A.fb.shoulder[0].y) - 6.0f, 0 }), A.fb.body.forward, 1.0f, shZ);
                    }
                    Brain::Input in;
                    in.feedback     = &A.fb;
                    in.env          = &A.env;
                    in.dt           = dt;
                    in.velocity     = velocity;
                    in.eligible     = true;
                    in.modelToWorld = mw;
                    in.hasFloor     = true;
                    for (int s = 0; s < 2; ++s) {
                        const Vec3 hand = A.fb.body.ToWorld(A.fb.clipHand[s]);
                        for (std::size_t o = 1; o < actors.size(); ++o) {
                            for (int b : kJoints) {
                                in.holdsPartner[s] = in.holdsPartner[s] || Len(hand - actors[o].world.p[I(actors[o], b)]) < 13.0f;
                            }
                        }
                    }
                    BrainParams params;
                    params.anyPose = true;
                    A.brain.Update(in, world, params, cmd);
                    if (A.brain.Changed() && A.states.size() < 80) {
                        A.states += std::string(A.states.empty() ? "" : " ") + ToString(A.brain.GetState());
                    }
                }
                if (A.fb.frames > 0) {
                    std::vector<Vec3> others;   // the partners' joints, as they were a frame ago
                    for (std::size_t o = 0; o < actors.size(); ++o) {
                        if (o != a && actors[o].fb.frames > 0) {
                            for (int b : { kPelvis, kSpine2, kHead }) {
                                others.push_back(actors[o].world.p[I(actors[o], b)]);
                            }
                        }
                    }
                    Gait::Input gin{ &A.fb, dt, velocity, sinceMoved < 0.5f, &world, pos.z, actors.size() == 1, others.data(), static_cast<int>(others.size()) };
                    gin.hurry = g_hurry;
                    for (int s = 0; s < 2; ++s) {   // a hand on a partner is not free to walk
                        const Vec3 hand = A.fb.body.ToWorld(A.fb.clipHand[s]);
                        bool       held = A.joins.hand[s];
                        for (std::size_t o = 0; o < actors.size() && !held; ++o) {
                            for (int b : kJoints) {
                                held = held || (o != a && Len(hand - actors[o].world.p[I(actors[o], b)]) < 13.0f);
                            }
                        }
                        A.handVote[s]   = held != A.handHeld[s] ? A.handVote[s] + dt : 0.0f;
                        if (A.handVote[s] > 0.6f || A.fb.frames < 3) {
                            A.handHeld[s] = held;
                            A.handVote[s] = 0.0f;
                        }
                        gin.handFree[s] = !A.handHeld[s] && !cmd.hand[s].drive;   // (nor one the brain has)
                    }
                    A.gait.Update(gin, cmd.leg);
                    cmd.shift = A.gait.Shift();
                    // a lying body with no leg to use goes on its hands, its back working with them (the brain's hands first)
                    A.gait.Upper(cmd);
                }
                Hold(cmd, A.joins);
                A.cmd = cmd;
            }
        }
    }
    for (std::size_t a = 0; a < actors.size(); ++a) {
        const auto& A = actors[a];
        std::fprintf(out, "%s,%zu,%zu,%s,%s,%.2f,%.2f,%.0f,%d,%d,%d,%d,%d,%d,%.0f,%.0f,%d,%d", id.c_str(), a + 1, actors.size(), A.rule.c_str(), A.means.c_str(), A.trunkUp, A.chestUp,
            A.hips, A.feet, A.knees, A.hands, A.hipsDown, A.shouldersDown, A.headDown, moveTime > 0 ? travelled / moveTime : 0.0f, travelled, A.moving, A.glide);
        for (int s = 0; s < 2; ++s) {
            const auto& L = A.leg[s];
            std::fprintf(out, ",%d,%d,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.0f,%d", L.asKnee, L.asFoot, L.steps, L.travel > 0 ? 100.0f * L.slide / L.travel : 0.0f, L.planted ? L.zLo : 0.0f,
                L.planted ? L.zHi : 0.0f, L.miss, 0.0f, L.turn, L.flips);
        }
        std::fprintf(out, ",%s,%d,%d,%d,%d,%.1f,%.1f", A.states.c_str(), A.armDriven[0], A.armDriven[1], A.armStraight[0], A.armStraight[1],
            A.handTravel[0] > 0 ? 100.0f * A.handSlide[0] / A.handTravel[0] : 0.0f, A.handTravel[1] > 0 ? 100.0f * A.handSlide[1] / A.handTravel[1] : 0.0f);
        const auto near = [](float v) { return v > 1e8f ? -1.0f : v; };
        std::fprintf(out, ",%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%d,%d,%.1f,%.1f,%.1f,%d", near(A.headNear), near(A.chestNear), near(A.pelvisNear), near(A.handNear[0]), near(A.handNear[1]),
            near(A.heldUpper), near(A.heldLegs), A.joins.hips ? 1 : 0, A.joins.head ? 1 : 0, A.pelvisTurn, A.headShift, A.rise, A.pushFrames);
        std::fprintf(out, ",%d,%.1f,%.1f,%d\n", A.paddleFrames, A.paddleTravel[0] > 0 ? 100.0f * A.paddleSlide[0] / A.paddleTravel[0] : 0.0f,
            A.paddleTravel[1] > 0 ? 100.0f * A.paddleSlide[1] / A.paddleTravel[1] : 0.0f, A.flippedFrames);
    }
}

int main(int argc, char** argv)
{
    if (argc < 3) {
        std::printf("usage: survey <list.txt> <rows.csv>\n");
        return 2;
    }
    std::ifstream list(argv[1]);
    g_hurry = std::getenv("PFA_HURRY") && std::atoi(std::getenv("PFA_HURRY")) != 0;
    g_runFloor = std::getenv("PFA_RUN_FLOOR") ? static_cast<float>(std::atof(std::getenv("PFA_RUN_FLOOR"))) : 0.0f;
    if (const char* dump = std::getenv("PFA_DUMP")) {
        g_dump = std::fopen(dump, "w");
    }
    std::FILE*    out = std::fopen(argv[2], "a");
    std::string   line;
    int           done = 0, failed = 0;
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
            auto& c = actors[i].clip;
            // "<clip>@side,forward,up,turn": where the framework's own data puts this actor in the stage (units, degrees clockwise)
            if (const auto at = parts[i + 1].rfind('@'); at != std::string::npos) {
                float side = 0, forward = 0, up = 0, turn = 0;
                if (std::sscanf(parts[i + 1].c_str() + at + 1, "%f,%f,%f,%f", &side, &forward, &up, &turn) == 4) {
                    actors[i].offT = { side, forward, up };
                    actors[i].offQ = QAxis({ 0, 0, 1 }, -Rad(turn));
                }
                parts[i + 1].resize(at);
            }
            ok      = Load(parts[i + 1].c_str(), c) &&
                 BuildSkeleton(actors[i].sk, c.bones, c.parents.data(), [&](int k) { return std::string_view(c.names[static_cast<std::size_t>(k)]); });
        }
        if (!ok) {
            ++failed;
            continue;
        }
        Run(parts[0], actors, out);
        ++done;
    }
    std::fclose(out);
    std::printf("%d stages run, %d could not be read\n", done, failed);
    return 0;
}
