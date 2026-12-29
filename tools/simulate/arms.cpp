// arms.cpp
// "What do the arms do when the scene is forced?", asked of the whole library. Every stage's first actor is walked
// up to a wall, a pair of bars or one bar in its middle until its hands are on it, and then forced: on toward the
// thing, sideways, away, turned on the spot, and sideways at a run. The mover is scene mode's (it goes where it is
// asked, no further than the rooms the hands offer, and stops the head and the chest 14 units short of the thing).
// One row per stage, thing and force: how far a driven wrist or elbow got over the middle of the chest, how short and
// how long the arm got, how far a planted hand was off its spot, how far the wrist was bent past what the clip bends
// it, how fast the hand and the elbow went, and how long the hands were on the thing at all.
//
//   g++ -std=c++20 -O1 -I src -I tools/simulate tools/simulate/arms.cpp src/core/*.cpp -o arms
//   ./arms <list.txt> <rows.csv>            (docs/simulation.md)     -DPFA_OLD_CORE: against a core before 0.1.28
#include "common.h"
#include "core/Joins.h"

static const int kJoints[] = { kPelvis, kSpine2, kHead, kThigh, kThighR, kCalf, kCalfR, kFoot, kFootR, kUpperArm, kUpperArmR, kForearm, kForearmR };

struct Actor
{
    Clip     clip;
    Skeleton sk;
    Vec3     offT;
    Quat     offQ;
};
struct Row
{
    bool  planted = false;
    int   driven = 0, crossed = 0, squeezed = 0, straight = 0, bent = 0, onIt = 0, offN = 0, letGo = 0;
    float crossMost = 0, elbowCross = 0, least = 9, most = 0, offSum = 0, offMost = 0, bendMost = 0, handFast = 0, elbowFast = 0, went = 0;
};

static Row Run(const std::vector<Actor>& actors, int a_thing, int a_force)
{
    const Actor& A  = actors[0];
    const float  dt = 1.0f / 30.0f;
    const auto   I  = [&](int b) { return static_cast<std::size_t>(A.sk.id[static_cast<std::size_t>(b)]); };
    Row          r;
    BoxWorld     world;
    const float  face = 200.0f;
    if (a_thing == 0) {
        world.boxes.push_back({ { -2000, face, 0 }, { 2000, face + 20, 300 } });
    } else if (a_thing == 1) {
        for (int k = -20; k <= 20; ++k) {
            const float x = 11.0f + 22.0f * static_cast<float>(k);
            world.boxes.push_back({ { x - 2, face - 2, 0 }, { x + 2, face + 2, 220 } });
        }
    } else {
        world.boxes.push_back({ { -2, face - 2, 0 }, { 2, face + 2, 220 } });
    }
    SolverState st;
    Feedback    fb;
    Command     cmd;
    Brain       brain;
    Env         env;
    BrainParams params;
    params.anyPose = params.holdOn = true;
    Quat  face0;
    Vec3  pos, asked, lastT;
    bool  placed = false;
    float yaw = 0, look = 0, forced = -1, since = 0;
    Vec3  lastHand[2], lastElbow[2];
    bool  holds[2] = { false, false };
    float votes[2] = { 0, 0 };
    bool  have = false;
    {   // turned so that the body faces +y
        Pose pose;
        Sample(A.clip, 0.0f, pose);
        Command     c;
        SolverState s0;
        c.modelToWorld.q = A.offQ;
        c.modelToWorld.t = A.offT;
        c.hasFloor       = true;
        Solve(A.sk, pose, c, s0, fb, dt);
        face0 = QAxis({ 0, 0, 1 }, std::atan2(fb.body.forward.x, fb.body.forward.y));
        const float ahead = (std::max)(fb.clipShoulder[0].y, fb.clipShoulder[1].y);
        const Vec3  at    = QRot(face0, fb.body.origin);
        pos               = Vec3{ -at.x, face - 75.0f - ahead - at.y, 0 };
        fb                = {};
    }
    for (int f = 0; f < 420; ++f) {
        const float t = static_cast<float>(f) * dt;
        const Quat  turn = QMul(QAxis({ 0, 0, 1 }, yaw), face0);
        Xf          mw;
        mw.q             = QMul(turn, A.offQ);
        mw.t             = pos + QRot(turn, A.offT);
        cmd.modelToWorld = mw;
        cmd.hasFloor     = true;
        thread_local Pose pose, clip;
        Sample(A.clip, t, clip);
        pose = clip;
        Solve(A.sk, pose, cmd, st, fb, dt);
        Pose game = clip;
        if (Writes(st)) {
            for (int b = 0; b < kBoneCount; ++b) {
                const int i = A.sk.id[static_cast<std::size_t>(b)];
                if (i >= 0 && Writes(st, b)) {
                    game.r[static_cast<std::size_t>(i)] = pose.r[static_cast<std::size_t>(i)];
                }
            }
        }
        thread_local World w, wc;
        const Frame fr{ mw.q, mw.t };
        Fk(A.sk, game, fr, w);
        Fk(A.sk, clip, fr, wc);
        // ── what is seen ──
        const Vec3 sL = w.p[I(kUpperArm)], sR = w.p[I(kUpperArmR)], mid = (sL + sR) * 0.5f;
        Vec3       side = sR - sL;
        side            = Norm(side);
        for (int s = 0; s < 2; ++s) {
            const float sign = s == 0 ? -1.0f : 1.0f;
            const Vec3  S = w.p[I(kUpperArm + s)], E = w.p[I(kForearm + s)], H = w.p[I(kHand + s)];
            const bool  on = cmd.active && cmd.hand[s].drive && st.weight * st.armWeight[s] > 0.95f;
            if (forced >= 0.0f && on) {
                ++r.driven;
                const float over = -sign * Dot(H - mid, side), eover = -sign * Dot(E - mid, side);
                r.crossMost  = (std::max)(r.crossMost, over);
                r.elbowCross = (std::max)(r.elbowCross, eover);
                r.crossed += over > 0.5f || eover > 0.5f;
                const float share = Len(H - S) / (std::max)(fb.armLength[s], 1.0f);
                r.least = (std::min)(r.least, share);
                r.most  = (std::max)(r.most, share);
                r.squeezed += share < 0.47f;
                r.straight += share > 0.985f;
                const Vec3  hand = QRot(w.r[I(kHand + s)], st.fingerDir[s]), hc = QRot(wc.r[I(kHand + s)], st.fingerDir[s]);
                const float bend = Deg(std::acos(std::clamp(Dot(Norm(H - E), hand), -1.0f, 1.0f)));
                const float was  = Deg(std::acos(std::clamp(Dot(Norm(wc.p[I(kHand + s)] - wc.p[I(kForearm + s)]), hc), -1.0f, 1.0f)));
                const float past = bend - (std::max)(was, 85.0f);
                r.bendMost = (std::max)(r.bendMost, past);
                r.bent += past > 3.0f;
            }
            Vec3 plant;
            if (forced >= 0.0f && on && brain.Planted(s, plant)) {
                const float e = Len(H - plant);
                r.offSum += e;
                r.offMost = (std::max)(r.offMost, e);
                ++r.offN;
                ++r.onIt;
            }
            const Vec3 hb = fb.body.ToBody(H), eb = fb.body.ToBody(E), hcb = fb.body.ToBody(wc.p[I(kHand + s)]);
            (void)hcb;
            if (have && forced >= 0.0f && st.weight * st.armWeight[s] > 0.01f) {
                r.handFast  = (std::max)(r.handFast, Len(hb - lastHand[s]) / dt);
                r.elbowFast = (std::max)(r.elbowFast, Len(eb - lastElbow[s]) / dt);
            }
            lastHand[s]  = hb;
            lastElbow[s] = eb;
        }
        have = true;
        // ── the look, the brain ──
        look -= dt;
        const State state = brain.GetState();
        if (fb.frames > 0 && look <= 0.0f && (state == State::kWalk || state == State::kIdle || state == State::kOff)) {
            look = 0.15f;
            env  = Look(world, fb.body.ToWorld({ 0, (std::min)(fb.clipShoulder[0].y, fb.shoulder[0].y) - 6.0f, 0 }), fb.body.forward, 1.0f, (fb.clipShoulder[0].z + fb.clipShoulder[1].z) * 0.5f);
        }
        // ── the mover ──
        Vec3 a, b;
        const bool on0 = brain.Planted(0, a) && cmd.hand[0].drive, on1 = brain.Planted(1, b) && cmd.hand[1].drive;
        if (forced < 0.0f) {
            since = (on0 || on1) && (state == State::kPress || state == State::kHold || (state == State::kReach && since > 0.0f)) ? since + dt : 0.0f;
            if (since > 0.6f) {
                forced    = 0.0f;
                r.planted = true;
            } else if (t > 6.5f) {
                return r;
            }
        } else if ((forced += dt) > 2.5f) {
            break;
        }
        asked      = {};
        float spin = 0;
        if (forced < 0.0f) {
            asked = since > 0.0f ? Vec3{} : Vec3{ 0, 26.0f, 0 };
        } else {
            switch (a_force) {
            case 0: asked = { 0, 45, 0 }; break;
            case 1: asked = { 45, 0, 0 }; break;
            case 2: asked = { 0, -45, 0 }; break;
            case 3: spin = Rad(45.0f); break;
            case 4: spin = -Rad(45.0f); break;
            default: asked = { -140, 0, 0 }; break;
            }
        }
        const float sp   = Len(asked);
        float       step = sp * dt;
        const Vec3  dir  = sp > 0.0f ? asked * (1.0f / sp) : Vec3{};
        for (int b2 : { kPelvis, kSpine2, kHead }) {   // SceneMode::Clear, for the thing ahead
            if (dir.y > 0.5f && step > 0.0f) {
                const auto h = world.Cast(w.p[I(b2)], dir, step + 14.0f);
                step         = h.hit ? (std::min)(step, (std::max)(0.0f, h.dist - 14.0f)) : step;
            }
        }
        for (int s = 0; s < 2 && step > 0.0f; ++s) {
            Vec3  toward;
            float room = 0;
            for (int in = 0; in < 2; ++in) {
#ifdef PFA_OLD_CORE
                const bool got = in == 0 && brain.Room(s, toward, room);
#else
                const bool got = in == 0 ? brain.Room(s, toward, room) : brain.RoomIn(s, toward, room);
#endif
                if (const float along = got ? Dot(dir, toward) : 0.0f; along > 0.1f) {
                    step = (std::min)(step, room / along);
                }
            }
        }
        Command next;
        if (fb.frames > 0) {
            Brain::Input in;
            in.feedback     = &fb;
            in.env          = &env;
            in.dt           = dt;
            in.velocity     = placed ? (mw.t - lastT) * (1.0f / dt) : Vec3{};   // as Director measures it
            lastT           = mw.t;
            placed          = true;
            in.eligible     = true;
            in.modelToWorld = mw;
            in.hasFloor     = true;
            in.wanted       = forced >= 0.0f ? asked : Vec3{};
            for (std::size_t o = 1; o < actors.size(); ++o) {
                thread_local Pose  op;
                thread_local World ow;
                const Actor&       O = actors[o];
                Sample(O.clip, t, op);
                Fk(O.sk, op, Frame{ QMul(turn, O.offQ), pos + QRot(turn, O.offT) }, ow);
                for (int s = 0; s < 2; ++s) {
                    const Vec3 hand = fb.body.ToWorld(fb.clipHand[s]);
                    for (int j : kJoints) {
                        in.holdsPartner[s] = in.holdsPartner[s] || Len(hand - ow.p[static_cast<std::size_t>(O.sk.id[static_cast<std::size_t>(j)])]) < 13.0f;
                    }
                }
            }
            for (int s = 0; s < 2; ++s) {   // as the driver reads it: 0.6 s of one reading before it changes
                votes[s] = in.holdsPartner[s] != holds[s] ? votes[s] + dt : 0.0f;
                if (votes[s] > 0.6f || f < 3) {
                    holds[s] = in.holdsPartner[s];
                    votes[s] = 0.0f;
                }
                in.holdsPartner[s] = holds[s];
            }
            brain.Update(in, world, params, next);
            r.letGo += brain.LetGoAsked() ? 1 : 0;
        }
        cmd = next;
        pos = pos + dir * step;
        r.went += forced >= 0.0f ? step : 0.0f;
        yaw += forced >= 0.0f ? spin * dt : 0.0f;
        if (spin != 0.0f && forced >= 0.0f) {   // about where the body stands
            const Vec3 at = fb.body.origin, d = pos - at;
            pos           = at + QRot(QAxis({ 0, 0, 1 }, spin * dt), d);
            pos.z         = 0;
        }
    }
    return r;
}

int main(int argc, char** argv)
{
    if (argc < 3) {
        std::printf("usage: arms <list.txt> <rows.csv>\n");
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
        for (int thing = 0; thing < 3; ++thing) {
            for (int force = 0; force < 6; ++force) {
                const Row r = Run(actors, thing, force);
                if (!r.planted) {
                    break;   // its hands never go to this thing
                }
                std::fprintf(out, "%s,%d,%d,%d,%d,%.1f,%.1f,%.2f,%.2f,%d,%d,%.1f,%.1f,%d,%.0f,%d,%.0f,%.0f,%d,%.0f\n", parts[0].c_str(), thing, force, r.driven, r.crossed, r.crossMost, r.elbowCross, r.driven ? r.least : 0.0f,
                    r.most, r.squeezed, r.straight, r.offN ? r.offSum / static_cast<float>(r.offN) : 0.0f, r.offMost, r.onIt, r.bendMost, r.bent, r.handFast, r.elbowFast, r.letGo, r.went);
            }
        }
    }
    std::fclose(out);
}
