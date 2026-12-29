// preview.cpp
// The limb driver, the stepping legs and a stand-in for scene mode's mover, run outside the game on a real skeleton
// and real scene clips (exported by export_clip.py), in made-up surroundings of boxes. It writes every frame's joints
// to a CSV that render.py draws, and prints what can be measured: does a planted foot stay on its spot, does the leg
// reach where it was asked, does anything snap. The pose goes through Core::Writes, as the game's hook does.
//
//   g++ -std=c++20 -O1 -I src tools/simulate/preview.cpp src/core/*.cpp -o preview
//   ./preview <a1.clip> <a2.clip> <scenario> <out.csv>      scenarios: walk, table, bars, stairs, kerb
//
// Not the game: no scene framework, no engine, no real collision. What it shows is the animation the plugin's own code makes.
#include "common.h"

static const int kDraw[] = { kPelvis, kSpine2, kHead, kThigh, kThighR, kCalf, kCalfR, kFoot, kFootR, kUpperArm, kUpperArmR, kForearm, kForearmR, kHand, kHandR };

struct LegStat
{
    int   steps = 0, planted = 0, flips = 0;
    float slide = 0.0f, slideWorst = 0.0f, travel = 0.0f, missWorst = 0.0f, turnWorst = 0.0f, under = 0.0f;
    int   sincePlant = 0;
    bool  wasSwing = false;
    Vec3  last;
    std::string turnWhere;
    int   asKnee = 0, asFoot = 0, resets = 0;
    float zLo = 1e9f, zHi = -1e9f;
    bool  wasOn = false;
    float kneeLo = 1e9f, kneeHi = -1e9f, footLo = 1e9f, footHi = -1e9f;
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
    float       look = 0.0f;
    bool        driven = false;
    World       world;      // the pose as written, in the world
    Pose        lastPose, lastClip;
    bool        haveLast = false;
    LegStat     leg[2];
    float       armWorst[2]{}, handSlide[2]{}, handTravel[2]{};
    int         armStraight[2]{}, handPlanted[2]{};
    Vec3        lastHand[2];
    std::string states;
};

struct Segment
{
    float amount, forward, strafe;   // seconds when standing; units of travel when moving
};

int main(int argc, char** argv)
{
    if (argc < 5) {
        std::printf("usage: preview <a1.clip> <a2.clip> <walk|table|bars|stairs|kerb> <out.csv> [speed]\n");
        return 2;
    }
    Actor actors[2];
    for (int a = 0; a < 2; ++a) {
        if (!Load(argv[1 + a], actors[a].clip)) {
            std::printf("cannot read %s\n", argv[1 + a]);
            return 2;
        }
        auto& c = actors[a].clip;
        if (!BuildSkeleton(actors[a].sk, c.bones, c.parents.data(), [&](int i) { return std::string_view(c.names[static_cast<std::size_t>(i)]); })) {
            std::printf("skeleton: %s\n", actors[a].sk.problem.c_str());
            return 2;
        }
    }
    actors[0].driven = true;   // the first actor: arms driven; the other only steps
    const std::string scenario = argv[3];
    const float       walkSpeed = argc > 5 ? static_cast<float>(std::atof(argv[5])) : 80.0f;

    BoxWorld             world;
    std::vector<Segment> script;
    // how far to walk so the first actor's shoulders end 25 units beyond its hands' range from something at y = 260
    float approach = 150.0f;
    {
        Pose p;
        Sample(actors[0].clip, 0.0f, p);
        Command  c;
        Feedback f;
        SolverState st;
        Solve(actors[0].sk, p, c, st, f, 1.0f / 60.0f);
        const float shY = (std::max)(f.clipShoulder[0].y, f.clipShoulder[1].y), reach = f.armLength[0];
        approach        = 258.0f - shY - reach * 0.9f - 25.0f;
        std::printf("the first actor's shoulders are %.0f ahead of the scene's origin, arm %.0f: it is walked %.0f units, to 25 beyond its hands' range\n", shY, reach, approach);
    }
    if (scenario == "walk") {
        script = { { 0.5f, 0, 0 }, { 200, 1, 0 }, { 1.0f, 0, 0 }, { 120, -1, 0 }, { 0.6f, 0, 0 }, { 120, 0, 1 }, { 1.0f, 0, 0 }, { 60, 0.5f, 0 }, { 1.0f, 0, 0 } };
    } else if (scenario == "table") {   // walk up, let go 40 short of reach: the auto-walk takes it; then back away
        world.boxes.push_back({ { -100, 260, 0 }, { 100, 330, 76 } });
        script = { { 0.5f, 0, 0 }, { approach, 1, 0 }, { 4.0f, 0, 0 }, { 90, -1, 0 }, { 1.0f, 0, 0 } };
    } else if (scenario == "bars") {
        for (int k = -4; k <= 4; ++k) {
            world.boxes.push_back({ { 5.0f + 22.0f * static_cast<float>(k) - 2, 258, 0 }, { 5.0f + 22.0f * static_cast<float>(k) + 2, 262, 200 } });
        }
        script = { { 0.5f, 0, 0 }, { approach, 1, 0 }, { 5.0f, 0, 0 }, { 90, -1, 0 }, { 1.0f, 0, 0 } };
    } else if (scenario == "stairs") {   // twelve steps of 10 up and 20 deep, then a landing
        for (int k = 0; k < 12; ++k) {
            world.boxes.push_back({ { -200, 100.0f + 20.0f * static_cast<float>(k), 0 }, { 200, 600, 10.0f * static_cast<float>(k + 1) } });
        }
        script = { { 0.5f, 0, 0 }, { 330, 1, 0 }, { 1.5f, 0, 0 }, { 200, -1, 0 }, { 1.5f, 0, 0 } };
    } else if (scenario == "kerb") {   // a kerb 31 high
        world.boxes.push_back({ { -200, 160, 0 }, { 200, 600, 31 } });
        script = { { 0.5f, 0, 0 }, { 230, 1, 0 }, { 1.0f, 0, 0 }, { 120, -1, 0 }, { 1.0f, 0, 0 } };
    } else {
        std::printf("unknown scenario %s\n", scenario.c_str());
        return 2;
    }

    std::FILE* out = std::fopen(argv[4], "w");
    if (!out) {
        return 2;
    }
    std::fprintf(out, "frame,time,actor,state,legL,legR");
    for (int b : kDraw) {
        const auto n = BoneName(b);
        std::fprintf(out, ",%s.x,%s.y,%s.z", n.c_str(), n.c_str(), n.c_str());
    }
    std::fprintf(out, "\n");
    std::FILE* boxes = std::fopen((std::string(argv[4]) + ".boxes").c_str(), "w");
    for (std::size_t i = 1; boxes && i < world.boxes.size(); ++i) {
        const auto& b = world.boxes[i];
        std::fprintf(boxes, "%g %g %g %g %g %g\n", b.lo.x, b.lo.y, b.lo.z, b.hi.x, b.hi.y, b.hi.z);
    }
    if (boxes) {
        std::fclose(boxes);
    }

    const float dt = 1.0f / 60.0f, stepUp = 36.0f;
    Vec3        pos{ 0, 0, 0 };
    float       sinceInput = 0.0f, sinceMoved = 99.0f, assistUsed = 0.0f, travelled = 0.0f, autoWalked = 0.0f;
    bool        blocked = false;
    float       time = 0.0f;
    int         frame = 0;
    Vec3        velocity;
    for (const auto& seg : script) {
        const bool  moving  = seg.forward != 0.0f || seg.strafe != 0.0f;
        float       left    = moving ? seg.amount : 0.0f;   // units still to travel in this part
        for (float t = 0.0f; moving ? left > 0.0f && t < 30.0f : t < seg.amount; t += dt, time += dt, ++frame) {
            // ── the pose each actor gets this frame, as the game's hook would hand it on ──
            for (int a = 0; a < 2; ++a) {
                auto& A = actors[a];
                Xf    mw;
                mw.t = pos;
                A.cmd.modelToWorld = mw;
                A.cmd.hasFloor     = true;
                A.cmd.floorZ       = world.Ground(pos);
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
                }
                Frame f;
                f.t = pos;
                Fk(A.sk, game, f, A.world);
                thread_local World clipWorld;
                Fk(A.sk, clipPose, f, clipWorld);
                const auto I = [&](int b) { return static_cast<std::size_t>(A.sk.id[static_cast<std::size_t>(b)]); };
                std::fprintf(out, "%d,%.4f,%d,%s,%d,%d", frame, time, a, a == 0 ? ToString(A.brain.GetState()) : "-",
                    A.gait.On(0) ? (A.gait.Swinging(0) ? 2 : 1) : 0, A.gait.On(1) ? (A.gait.Swinging(1) ? 2 : 1) : 0);
                for (int b : kDraw) {
                    const Vec3& p = A.world.p[I(b)];
                    std::fprintf(out, ",%.2f,%.2f,%.2f", p.x, p.y, p.z);
                }
                std::fprintf(out, "\n");
                // ── measurements ──
                const float speed = Len(velocity);
                for (int s = 0; s < 2; ++s) {
                    auto&      L     = A.leg[s];
                    const bool knee  = A.cmd.leg[s].knee;
                    const Vec3 at    = A.world.p[I((knee ? kCalf : kFoot) + s)];
                    const bool swing = A.gait.Swinging(s);
                    if (swing && !L.wasSwing) {
                        ++L.steps;
                    }
                    L.sincePlant = A.gait.On(s) && !swing ? L.sincePlant + 1 : 0;
                    if (L.sincePlant > 2 && speed > 5.0f) {
                        const Vec3  dv = at - L.last;
                        const float d  = std::sqrt(dv.x * dv.x + dv.y * dv.y);   // on the level: height is reported apart
                        L.zLo = (std::min)(L.zLo, at.z - world.Ground(at));
                        L.zHi = (std::max)(L.zHi, at.z - world.Ground(at));
                        L.slide += d;
                        L.slideWorst = (std::max)(L.slideWorst, d);
                        L.travel += speed * dt;
                        ++L.planted;
                    }
                    L.missWorst = (std::max)(L.missWorst, A.fb.legMiss[s]);
                    L.asKnee += A.gait.On(s) && A.gait.Knee(s) ? 1 : 0;
                    L.asFoot += A.gait.On(s) && !A.gait.Knee(s) ? 1 : 0;
                    L.resets += L.wasOn && !A.gait.On(s) && speed > 5.0f ? 1 : 0;   // let go in the middle of travel
                    L.wasOn  = A.gait.On(s);
                    L.kneeLo = (std::min)(L.kneeLo, A.fb.knee[s].z);
                    L.kneeHi = (std::max)(L.kneeHi, A.fb.knee[s].z);
                    L.footLo = (std::min)(L.footLo, A.fb.foot[s].z);
                    L.footHi = (std::max)(L.footHi, A.fb.foot[s].z);
                    L.under     = (std::min)(L.under, A.world.p[I(kFoot + s)].z - world.Ground(A.world.p[I(kFoot + s)]) - 3.0f);
                    // the knee still bends the way the clip's does
                    const Vec3 hip = A.world.p[I(kThigh + s)], kn = A.world.p[I(kCalf + s)], an = A.world.p[I(kFoot + s)];
                    const Vec3 hip0 = clipWorld.p[I(kThigh + s)], kn0 = clipWorld.p[I(kCalf + s)], an0 = clipWorld.p[I(kFoot + s)];
                    const auto bend = [](const Vec3& h, const Vec3& k, const Vec3& f2) {
                        const Vec3 line = f2 - h;
                        return k - (h + line * (Dot(k - h, line) / (std::max)(Dot(line, line), 1e-4f)));
                    };
                    const Vec3 b1 = bend(hip, kn, an), b0 = bend(hip0, kn0, an0);
                    if (A.st.legOn[s] && Len(b0) > 2.0f && Len(b1) > 2.0f && Dot(Norm(b0), Norm(b1)) < 0.0f) {
                        ++L.flips;
                    }
                    if (A.haveLast) {
                        for (int b : { kThigh + s, kCalf + s, kFoot + s }) {
                            // the turn this frame beyond what the clip itself turned
                            const float turn = Deg(QAngle(A.lastPose.r[I(b)], game.r[I(b)])) - Deg(QAngle(A.lastClip.r[I(b)], clipPose.r[I(b)]));
                            if (turn > L.turnWorst) {
                                L.turnWorst = turn;
                                L.turnWhere = BoneName(b) + " at " + std::to_string(time).substr(0, 5) + " s (" + (swing ? "swinging" : A.gait.On(s) ? "planted" : "let go") + ")";
                            }
                        }
                    }
                    L.last     = at;
                    L.wasSwing = swing;
                }
                if (a == 0 && std::getenv("PFA_TRUNK") && frame % 60 == 30) {
                    std::printf("    [trunk %.1f s] state %s | shoulders: clip %.0f, now %.0f, asked %.0f (%s) | pitch %.0f in [%.0f, %.0f] | limits raise %.0f fold %.0f spine %.0f | hands: clip %.0f/%.0f, now %.0f/%.0f | arm %.0f\n",
                        time, ToString(A.brain.GetState()), A.fb.clipShoulder[0].z, A.fb.shoulder[0].z, A.cmd.shoulderZ, A.cmd.shoulderGoal ? "goal" : "no goal", A.fb.pitch,
                        A.st.pitchLo, A.st.pitchHi, A.cmd.limits.raiseRoom, A.cmd.limits.foldRoom, A.cmd.limits.spineFlex, A.fb.clipHand[0].z, A.fb.clipHand[1].z,
                        A.fb.hand[0].z, A.fb.hand[1].z, A.fb.armLength[0]);
                }
                // the arms: how straight they get, and whether a planted hand stays on its spot
                for (int s = 0; s < 2 && a == 0; ++s) {
                    const Vec3  hand = A.world.p[I(kHand + s)];
                    const float ext  = Len(hand - A.world.p[I(kUpperArm + s)]) / (std::max)(A.fb.armLength[s], 1.0f);
                    A.armWorst[s]    = (std::max)(A.armWorst[s], ext);
                    A.armStraight[s] += ext > 0.985f ? 1 : 0;
                    Vec3 plant;
                    if (A.brain.Planted(s, plant) && A.fb.weight > 0.999f && speed > 5.0f) {
                        A.handSlide[s] += Len(hand - A.lastHand[s]);
                        A.handTravel[s] += speed * dt;
                        ++A.handPlanted[s];
                    }
                    A.lastHand[s] = hand;
                }
                A.lastPose = game;
                A.lastClip = clipPose;
                A.haveLast = true;
            }
            // ── scene mode's mover, in short: input or the auto-walk, a step of ground at most 36 up ──
            const bool input = seg.forward != 0.0f || seg.strafe != 0.0f;
            sinceInput       = input ? 0.0f : sinceInput + dt;
            if (input) {
                assistUsed = 0.0f;
            }
            Vec3  dir{ seg.strafe, seg.forward, 0 };
            // on its knees a scene goes at a crawl's pace, not a walk's
            const bool onKnees = actors[0].gait.Knee(0) || actors[0].gait.Knee(1) || actors[1].gait.Knee(0) || actors[1].gait.Knee(1) ||
                                 actors[0].fb.knee[0].z < 10.0f || actors[1].fb.knee[0].z < 10.0f;
            float speed = walkSpeed * (onKnees ? 0.55f : 1.0f) * (std::min)(1.0f, Len(dir));
            const Vec3 assist = actors[0].fb.body.DirToWorld({ actors[0].brain.Assist().x, actors[0].brain.Assist().y, 0.0f });
            bool  assisted = false;
            if (!input && Len(assist) > 0.5f && sinceInput > 0.5f && assistUsed < 35.0f) {
                dir      = assist;
                speed    = 14.0f;
                assisted = true;
            }
            velocity = {};
            blocked  = false;
            if (Len(dir) > 1e-3f) {
                dir             = Norm(dir);
                const Vec3 next = pos + dir * (speed * dt);
                const float g   = world.Ground(next + Vec3{ 0, 0, stepUp });
                if (g - world.Ground(pos) > stepUp) {
                    blocked = true;
                    left    = 0.0f;
                } else {
                    velocity = dir * speed;
                    pos      = next;
                    left -= assisted ? 0.0f : speed * dt;
                    travelled += speed * dt;
                    if (assisted) {
                        assistUsed += speed * dt;
                        autoWalked += speed * dt;
                    }
                }
            }
            // The scene stands as low as its lowest foot needs (legs can bend, they cannot grow), but no more than a
            // knee's worth under the ground at its middle.
            float gz = world.Ground(pos + Vec3{ 0, 0, stepUp });
            {
                float lowest = gz, z = 0.0f;
                for (auto& A : actors) {
                    if (A.gait.LowestGround(z)) {
                        lowest = (std::min)(lowest, z);
                    }
                }
                gz = (std::max)(lowest, gz - 16.0f);
            }
            pos.z += std::clamp(gz - pos.z, -120.0f * dt, 120.0f * dt);   // the height eases to the ground
            sinceMoved = Len(velocity) > 0.0f ? 0.0f : sinceMoved + dt;

            // ── the main-thread side: the brain for the first actor, the gait for both ──
            for (int a = 0; a < 2; ++a) {
                auto& A = actors[a];
                Xf    mw;
                mw.t = pos;
                Command cmd;
                cmd.modelToWorld = mw;
                cmd.hasFloor     = true;
                cmd.floorZ       = world.Ground(pos);
                if (A.driven && A.fb.frames > 0) {
                    A.look -= dt;
                    const auto state = A.brain.GetState();
                    if (A.look <= 0.0f && (state == State::kWalk || state == State::kIdle || state == State::kOff)) {
                        A.look          = 0.15f;
                        const float shZ = (A.fb.clipShoulder[0].z + A.fb.clipShoulder[1].z) * 0.5f;
                        const Vec3  o   = A.fb.body.ToWorld({ 0, (std::min)(A.fb.clipShoulder[0].y, A.fb.shoulder[0].y) - 6.0f, 0 });
                        A.env           = Look(world, o, A.fb.body.forward, A.fb.body.scale, shZ);
                    }
                    Brain::Input in;
                    in.feedback     = &A.fb;
                    in.env          = &A.env;
                    in.dt           = dt;
                    in.velocity     = velocity;
                    in.eligible     = true;
                    in.modelToWorld = mw;
                    in.hasFloor     = true;
                    in.floorZ       = cmd.floorZ;
                    // a hand resting on the partner is left alone (13 units from one of its joints)
                    const auto& O = actors[1 - a];
                    for (int s = 0; s < 2; ++s) {
                        const Vec3 hand = A.fb.body.ToWorld(A.fb.clipHand[s]);
                        for (int b : kDraw) {
                            in.holdsPartner[s] = in.holdsPartner[s] || Len(hand - O.world.p[static_cast<std::size_t>(O.sk.id[static_cast<std::size_t>(b)])]) < 13.0f;
                        }
                    }
                    BrainParams params;
                    params.anyPose = true;
                    A.brain.Update(in, world, params, cmd);
                    if (A.brain.Changed()) {
                        A.states += std::string(A.states.empty() ? "" : " ") + ToString(A.brain.GetState());
                    }
                }
                if (A.fb.frames > 0) {
                    A.gait.Update({ &A.fb, dt, velocity, sinceMoved < 0.5f, &world, pos.z }, cmd.leg);
                }
                // hips that join a partner's are not turned by the driver
                cmd.shift = A.gait.Shift();
                cmd.pelvisJoined = A.fb.frames > 1 && Len(A.world.p[static_cast<std::size_t>(A.sk.id[kPelvis])] - actors[1 - a].world.p[static_cast<std::size_t>(actors[1 - a].sk.id[kPelvis])]) < 18.0f;
                A.cmd = cmd;
            }
        }
    }
    std::fclose(out);

    std::printf("%s at %.0f units/s: travelled %.0f (%.0f of it by the auto-walk)%s, ended at (%.0f, %.0f, %.0f)\n", scenario.c_str(), walkSpeed, travelled,
        autoWalked, blocked ? ", blocked at the end" : "", pos.x, pos.y, pos.z);
    for (int a = 0; a < 2; ++a) {
        const auto& A = actors[a];
        std::printf("  actor %d (%s): posture %s (rule %s, %.2f from a template)%s%s\n", a + 1, a == 0 ? "first, arms driven" : "legs only",
            ToString(A.fb.posture.kind), ToString(A.fb.posture.rule), A.fb.posture.distance, a == 0 ? " | states: " : "", a == 0 ? A.states.c_str() : "");
        for (int s = 0; s < 2 && a == 0; ++s) {
            std::printf("    %s arm: straightest %.0f%% of its length, dead straight on %d frames | planted hand while travelling: slid %.1f of %.0f units (%.0f%%), %d hand steps in all\n",
                s == 0 ? "left" : "right", 100.0f * A.armWorst[s], A.armStraight[s], A.handSlide[s], A.handTravel[s],
                A.handTravel[s] > 0 ? 100.0f * A.handSlide[s] / A.handTravel[s] : 0.0f, A.brain.Steps());
        }
        for (int s = 0; s < 2; ++s) {
            const auto& L = A.leg[s];
            std::printf("    %s leg: on its knee %d frames, on its foot %d, let go mid-travel %d times; the clip has its knee %.0f to %.0f and its ankle %.0f to %.0f above the floor\n",
                s == 0 ? "left" : "right", L.asKnee, L.asFoot, L.resets, L.kneeLo, L.kneeHi, L.footLo, L.footHi);
            std::printf("    %s leg (%s): %d steps | planted and travelling %d frames: slid %.1f of %.0f units travelled (%.0f%%), worst %.2f a frame; while planted it was %.1f to %.1f above the ground | "
                        "missed its target by at most %.1f | knee bent the other way on %d frames | worst turn %.0f deg a frame beyond the clip's own, %s | deepest under the floor %.1f\n",
                s == 0 ? "left" : "right", A.cmd.leg[s].knee ? "knee" : "foot", L.steps, L.planted, L.slide, L.travel, L.travel > 0 ? 100.0f * L.slide / L.travel : 0.0f,
                L.slideWorst, L.planted ? L.zLo : 0.0f, L.planted ? L.zHi : 0.0f, L.missWorst, L.flips, L.turnWorst, L.turnWhere.c_str(), -L.under);
        }
    }
    return 0;
}
