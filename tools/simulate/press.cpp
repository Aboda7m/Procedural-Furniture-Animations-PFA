// press.cpp
// Pushed against a wall, asked of the whole library: every stage's first actor is walked up to a wall until its hands
// are on it, pushed on for five seconds, left for two, and taken away. The hands and the stages are core/Brain's, the steps
// core/Way's, as in the game.
//
//   g++ -std=c++20 -O1 -I src -I tools/simulate tools/simulate/press.cpp src/core/*.cpp -o press
//   ./press <list.txt> <rows.csv>            PFA_LOG=1: what happens, four times a second; PFA_BUMP=1: with core/Bump
//
// id,upright,stage (3 against the wall),seconds until it is held off / gives / is against it,shoulders from the wall in each,
// chest, head, hips from it at the end,frames against it,hands on it then (two a frame),driven,crossed,squeezed,deepest a hand or
// elbow in the wall,planted hand off its spot,most,seconds until it is free when taken away,fastest hand
#include "common.h"
#include "core/Bump.h"
#include "core/Joins.h"
#include "core/Way.h"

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
    bool  planted = false, upright = false;
    int   stage = 0;                       // the furthest it came (Brain::Press)
    float at[4] = { -1, -1, -1, -1 };      // seconds of pushing until each stage
    float gap[4] = { 0, 0, 0, 0 };         // from the shoulders to the wall at the end of each stage
    float chest = 0, head = 0, hips = 0;   // from the wall, pushed on for five seconds
    int   pinnedFrames = 0, handsOn = 0, driven = 0, crossed = 0, squeezed = 0, offN = 0;
    float in = 0, offSum = 0, offMost = 0, left = -1, handFast = 0, gave = 0;   // deepest a hand or elbow was in the wall; until it is free of the wall when taken away
};

static Row Run(const std::vector<Actor>& actors, bool a_look)
{
    const Actor& A  = actors[0];
    const float  dt = 1.0f / 30.0f;
    const auto   I  = [&](int b) { return static_cast<std::size_t>(A.sk.id[static_cast<std::size_t>(b)]); };
    Row          r;
    BoxWorld     world;
    const float  face = 200.0f;
    world.boxes.push_back({ { -2000, face, 0 }, { 2000, face + 20, 300 } });
    Pushing pushing;
    Bump    bump;
    Vec3    bumped;
    const float strength = std::getenv("PFA_BUMP") ? static_cast<float>(std::atof(std::getenv("PFA_BUMP"))) : 0.0f;
    Level   level;
    int     side = 1;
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
    const float yaw = 0;
    float look = 0, forced = -1, since = 0;
    Vec3  lastHand[2];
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
    for (int f = 0; f < 560; ++f) {
        const float t = static_cast<float>(f) * dt;
        const Quat  turn = QMul(QAxis({ 0, 0, 1 }, yaw), face0);
        Xf          mw;
        mw.q             = QMul(turn, A.offQ);
        mw.t             = pos + bumped + QRot(turn, A.offT);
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
        const auto  P   = [&](int b) { return w.p[I(b)]; };
        const Vec3  mid = (P(kUpperArm) + P(kUpperArmR)) * 0.5f, line = Norm(P(kUpperArmR) - P(kUpperArm)), trunk = mid - P(kPelvis);
        r.upright       = trunk.z > 0.6f * Len(trunk) && !brain.Carry();
        const bool pushed = forced >= 0.0f && forced < 5.0f;
        if (pushed) {
            const int stage = static_cast<int>(brain.Pressed());
            r.stage         = (std::max)(r.stage, stage);
            r.at[stage]     = r.at[stage] < 0.0f ? forced : r.at[stage];
            r.gap[stage]    = face - mid.y;
            r.chest = face - P(kSpine2).y;
            r.head  = face - P(kHead).y;
            r.hips  = face - P(kPelvis).y;
            r.pinnedFrames += stage == 3 && forced > r.at[3] + 1.0f ? 1 : 0;
        }
        for (int s = 0; s < 2; ++s) {
            const float sign = s == 0 ? -1.0f : 1.0f;
            const Vec3  S = P(kUpperArm + s), E = P(kForearm + s), H = P(kHand + s);
            const bool  on = cmd.active && cmd.hand[s].drive && st.weight * st.armWeight[s] > 0.95f;
            Vec3        plant;
            if (pushed && on) {
                ++r.driven;
                r.crossed += -sign * Dot(H - mid, line) > 0.5f || -sign * Dot(E - mid, line) > 0.5f;
                r.squeezed += Len(H - S) / (std::max)(fb.armLength[s], 1.0f) < 0.47f;
                r.in = (std::max)({ r.in, H.y - face, E.y - face });
                if (a_look && (H.y > face + 2.0f || E.y > face + 2.0f)) {
                    std::printf("  in: side %d hand %.1f elbow %.1f shoulder %.1f arm %.2f stage %d on %d target %.1f\n", s, H.y - face, E.y - face, S.y - face, Len(H - S) / fb.armLength[s], static_cast<int>(brain.Pressed()), brain.OnIt(s), cmd.hand[s].target.y - face);
                }
                if (brain.Planted(s, plant)) {
                    const float e = Len(H - plant);
                    r.offSum += e;
                    r.offMost = (std::max)(r.offMost, e);
                    ++r.offN;
                    r.handsOn += r.at[3] >= 0.0f && forced > r.at[3] + 1.0f ? 1 : 0;
                }
            }
            const Vec3 hb = fb.body.ToBody(H);
            if (have && forced >= 0.0f && st.weight * st.armWeight[s] > 0.01f) {
                r.handFast = (std::max)(r.handFast, Len(hb - lastHand[s]) / dt);
            }
            lastHand[s] = hb;
        }
        have = true;
        if (forced > 7.0f && r.left < 0.0f && face - mid.y > 45.0f && !cmd.hand[0].drive && !cmd.hand[1].drive) {
            r.left = forced - 7.0f;
        }
        if (a_look && f % 8 == 0) {
            std::printf("t %5.2f forced %5.2f stage %d state %s | from the wall: shoulders %.0f chest %.0f head %.0f hips %.0f | hands %.0f %.0f high %.0f %.0f wide %.0f %.0f on %d %d | press %.2f\n", t, forced, static_cast<int>(brain.Pressed()), ToString(brain.GetState()),
                face - mid.y, face - P(kSpine2).y, face - P(kHead).y, face - P(kPelvis).y, face - P(kHand).y, face - P(kHandR).y, P(kHand).z - P(kUpperArm).z, P(kHandR).z - P(kUpperArmR).z,
                -Dot(P(kHand) - P(kUpperArm), line), Dot(P(kHandR) - P(kUpperArmR), line), brain.OnIt(0), brain.OnIt(1), pushing.Amount());
        }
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
        } else if ((forced += dt) > 9.5f) {
            break;
        }
        asked = forced < 0.0f ? (since > 0.0f ? Vec3{} : Vec3{ 0, 26, 0 }) : forced < 5.0f ? Vec3{ 0, 45, 0 } : forced < 7.0f ? Vec3{} : Vec3{ 0, -45, 0 };
        std::vector<WayRoom> rooms;
        for (int s = 0; s < 2; ++s) {
            Vec3  toward;
            float room = 0;
            if (brain.Room(s, toward, room)) {
                rooms.push_back({ toward, room });
            }
            if (brain.RoomIn(s, toward, room)) {
                rooms.push_back({ toward, room });
            }
        }
        WayBody body{ { w.p[I(kPelvis)] - bumped, w.p[I(kSpine2)] - bumped, w.p[I(kHead)] - bumped }, pos.z, 1.0f, false, {}, fb.body.forward, pushing.Amount() };
        WayInput wi;
        wi.seen = wi.ground = &world;
        wi.bodies    = &body;
        wi.count     = 1;
        wi.rooms     = rooms.data();
        wi.roomCount = static_cast<int>(rooms.size());
        const float sp   = Len(asked);
        WayAnswer   go;
        if (sp > 0.0f) {
            go = Step(wi, level, asked * (1.0f / sp), sp * dt, side);
        }
        const auto stage = brain.Pressed();
        pushing.Update(dt, go.why == WayWhy::kSolid && go.turned < 45.0f, sp > 0.0f ? asked * (1.0f / sp) : Vec3{}, stage == Brain::Press::kPinned ? 1 : stage == Brain::Press::kNone ? -1 : 0);
        const Vec3  dir  = go.dir;
        const float step = go.step;
        const Vec3 off   = KeepOff(world, body, pushing.Toward(), 36.0f, strength > 0.0f ? 0.3f : 2.0f);
        const Vec3 bumpedWas = bumped;
        if (strength > 0.0f) {
            std::vector<Vec3> hips{ body.part[0] };
            for (std::size_t o = 1; o < actors.size(); ++o) {
                thread_local Pose  op;
                thread_local World ow;
                Sample(actors[o].clip, t, op);
                Fk(actors[o].sk, op, Frame{ QMul(turn, actors[o].offQ), pos + QRot(turn, actors[o].offT) }, ow);
                hips.push_back(ow.p[static_cast<std::size_t>(actors[o].sk.id[static_cast<std::size_t>(kPelvis)])]);
            }
            Bump::Input bi;
            bi.dt       = dt;
            bi.toward   = pushing.Toward();
            bi.hips     = hips.data();
            bi.count    = static_cast<int>(hips.size());
            bi.front    = 0;
            bi.gap      = GapTo(world, body, pushing.Toward(), 5.0f, 36.0f);
            bi.pushing  = go.why == WayWhy::kSolid && sp > 0.0f;
            bi.strength = strength;
            bump.Update(bi);
            bumped = bump.By();
        }
        const float ol   = Len(off);
        pos              = pos + (ol > 120.0f * dt ? off * (120.0f * dt / ol) : off);   // (as game/SceneMode)
        Command next;
        if (fb.frames > 0) {
            Brain::Input in;
            in.feedback     = &fb;
            in.env          = &env;
            in.dt           = dt;
            in.velocity     = placed ? (mw.t - bumpedWas - lastT) * (1.0f / dt) : Vec3{};   // as Director measures it
            lastT           = mw.t - bumpedWas;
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
        }
        cmd = next;
        pos = pos + dir * step;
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
        const Row r = Run(actors, std::getenv("PFA_LOG") != nullptr);
        if (!r.planted) {
            continue;   // its hands never go to a wall
        }
        std::fprintf(out, "%s,%d,%d,%.2f,%.2f,%.2f,%.0f,%.0f,%.0f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d,%.1f,%.2f,%.1f,%.2f,%.0f\n", parts[0].c_str(), r.upright ? 1 : 0, r.stage, r.at[1], r.at[2], r.at[3], r.gap[1], r.gap[2], r.gap[3], r.chest, r.head, r.hips,
            r.pinnedFrames, r.handsOn, r.driven, r.crossed, r.squeezed, r.in, r.offN ? r.offSum / static_cast<float>(r.offN) : 0.0f, r.offMost, r.left, r.handFast);
    }
    std::fclose(out);
}
