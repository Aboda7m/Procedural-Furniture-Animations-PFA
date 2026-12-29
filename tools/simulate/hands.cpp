// hands.cpp
// What the arms can do against how hard the body is driven (core/Drive, core/Brain), asked of the whole library on every kind of
// surface: every stage's first actor is walked up until its hands are on it, then driven softly for six seconds, hard for
// eight, softly again for eleven. Nobody pushes on: what the scene does it does by itself, as game/SceneMode has it.
//
//   g++ -std=c++20 -O1 -I src -I tools/simulate tools/simulate/hands.cpp src/core/*.cpp -o hands
//   ./hands <list.txt> <rows.csv>    PFA_ON=wall|face|bars|pole|table|floor; PFA_OLD=1: nobody knows how hard (0.1.34);
//                                    PFA_SOFT=8, PFA_HARD=70 (units a second); PFA_LOG=1; PFA_EVERY=3
//                                    PFA_REAL=1 PFA_BUMP=1: as strongly as the animation itself moves, all the way through
//
// id,upright,surface, then for the end of each of the three: stage (0 none, 1 holds off, 2 gives, 3 against it),shoulders from it (floor:
// above the hands),arm (share of its length),chest from it (floor: above the floor); then driven hand frames,crossed,squeezed,deepest a hand
// or elbow in it,planted hand off its spot,most,times a hand went to a new spot,lowest head and elbow over the floor,fastest the scene went,
// how strongly the animation moves, and what struct Audit counts. PFA_TOP=76: the table's height; PFA_FPS=30; PFA_PACE=1: the animation faster;
// PFA_LIMBS=1: with core/Limbs, as in the game
#include "common.h"
#include "core/Bump.h"
#include "core/Drive.h"
#include "core/Apart.h"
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
    int   say[3]{}, n3[3]{}, moved = 0;
    float sh3[3]{}, arm3[3]{}, ch3[3]{}, low = 99, fast = 0, drive = 0;
    int   stage = 0;                       // the furthest it came (Brain::Press)
    float at[4] = { -1, -1, -1, -1 };      // seconds of pushing until each stage
    float gap[4] = { 0, 0, 0, 0 };         // from the shoulders to the wall at the end of each stage
    float chest = 0, head = 0, hips = 0;   // from the wall, pushed on for five seconds
    int   pinnedFrames = 0, handsOn = 0, driven = 0, crossed = 0, squeezed = 0, offN = 0;
    float in = 0, offSum = 0, offMost = 0, left = -1, handFast = 0, gave = 0;   // deepest a hand or elbow was in the wall; until it is free of the wall when taken away
};

// Is the body still a body? Asked of every frame from the first hand on (tools/simulate/body_an.py).
struct Audit
{
    int   frames = 0, arm = 0;                 // frames; arms driven (two a frame)
    float bone = 0;                            // units a bone of the arm is longer or shorter than the animation has it
    int   locked = 0, folded = 0;              // arms drawn out over 0.985 of their length; elbows folded under 40 degrees (and the clip's not)
    int   snaps = 0; float snap = 0;           // an upper arm or forearm turned over 20 degrees in a thirtieth of a second more than the clip does; most
    int   wrist = 0; float wristMost = 0;      // a wrist bent over 90 degrees and more than the clip's
    int   back = 0;                            // an elbow behind the back (over 25 units behind the shoulders' line and the clip's not)
    int   slides = 0; float slide = 0;         // a planted hand that moves on its spot, over 1.5 units
    int   armIn = 0; float armDeep = 0;        // elbow, forearm or wrist in the thing, over 2 units; deepest
    int   bodyIn = 0; float bodyDeep = 0;      // head or chest in it (their middle)
    int   turns = 0;                           // times the scene's own drift turned round
    int   jerks = 0; float jerk = 0;           // the scene's speed changed over 60 units a second in a thirtieth; most
};
static float InBox(const BoxWorld& a_world, const Vec3& p)
{
    float deep = 0.0f;
    for (std::size_t i = 1; i < a_world.boxes.size(); ++i) {
        const auto& b = a_world.boxes[i];
        deep = (std::max)(deep, (std::min)({ p.x - b.lo.x, b.hi.x - p.x, p.y - b.lo.y, b.hi.y - p.y, p.z - b.lo.z, b.hi.z - p.z }));
    }
    return deep;
}
static float AngleOf(float a_cos) { return std::acos(std::clamp(a_cos, -1.0f, 1.0f)) * 57.29578f; }
static Audit s_audit;

static Row Run(const std::vector<Actor>& actors, bool a_look)
{
    const Actor& A  = actors[0];
    const float  fps = std::getenv("PFA_FPS") ? static_cast<float>(std::atof(std::getenv("PFA_FPS"))) : 30.0f, dt = 1.0f / fps, pace = std::getenv("PFA_PACE") ? static_cast<float>(std::atof(std::getenv("PFA_PACE"))) : 1.0f;
    s_audit = {};
    Audit& q = s_audit;
    Quat   armWas[2][2], clipWas[2][2];
    Vec3   handWas[2], plantWas[2], posWas;
    bool   hadWas = false, onWas[2]{};
    int    driftWas = 0;
    float  goWas = 0;
    const auto   I  = [&](int b) { return static_cast<std::size_t>(A.sk.id[static_cast<std::size_t>(b)]); };
    Row          r;
    BoxWorld     world;
    const float  face = 200.0f;
    const std::string thing = std::getenv("PFA_ON") ? std::getenv("PFA_ON") : "wall";
    const auto        env0  = [](const char* n, float d) { return std::getenv(n) ? static_cast<float>(std::atof(std::getenv(n))) : d; };
    const bool        old = std::getenv("PFA_OLD") != nullptr, floor = thing == "floor";
    const float       soft = env0("PFA_SOFT", 8.0f), hard = env0("PFA_HARD", 70.0f);
    if (thing == "wall") {
        world.boxes.push_back({ { -2000, face, 0 }, { 2000, face + 20, 300 } });
    } else if (thing == "bars") {
        for (int k = -20; k <= 20; ++k) {
            const float x = 11.0f + 22.0f * static_cast<float>(k);
            world.boxes.push_back({ { x - 2, face - 2, 0 }, { x + 2, face + 2, 220 } });
        }
    } else if (thing == "pole") {
        world.boxes.push_back({ { -2, face - 2, 0 }, { 2, face + 2, 220 } });
    } else if (thing == "table") {
        world.boxes.push_back({ { -200, face, 0 }, { 200, face + 70, env0("PFA_TOP", 76.0f) } });
    } else if (thing == "face") {
        world.boxes.push_back({ { -200, face, 0 }, { 200, face + 70, 112 } });
    }
    const bool real = std::getenv("PFA_REAL") != nullptr;   // as strongly as the animation moves, with core/Bump
    Drive      felt;
    Vec3       plants[2];
    bool had[2] = { false, false };
    Pushing pushing;
    float   room0 = 0.0f;
    Bump    bump;
    Vec3    bumped;
    const float strength = std::getenv("PFA_BUMP") ? static_cast<float>(std::atof(std::getenv("PFA_BUMP"))) : 0.0f;
    Level   level;
    int     side = 1;
    SolverState st;
    Feedback    fb;
    Command     cmd;
    Brain       brain;
    Limbs       limbs;
    GiveWay     giveWay;
    Vec3        popWas[2];
    int         popped = 99;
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
    for (int f = 0; f < static_cast<int>(34.0f * fps); ++f) {
        const float t = static_cast<float>(f) * dt;
        const Quat  turn = QMul(QAxis({ 0, 0, 1 }, yaw), face0);
        Xf          mw;
        mw.q             = QMul(turn, A.offQ);
        mw.t             = pos + bumped + QRot(turn, A.offT);
        cmd.modelToWorld = mw;
        cmd.hasFloor     = true;
        thread_local Pose pose, clip;
        Sample(A.clip, t * pace, clip);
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
        if (forced >= 0.0f) {   // ── the audit ──
            ++q.frames;
            const Vec3 inScene[2] = { wc.p[I(kUpperArm)] - pos - bumped, wc.p[I(kPelvis)] - pos - bumped };
            popped = hadWas && (Len(inScene[0] - popWas[0]) > 240.0f * dt || Len(inScene[1] - popWas[1]) > 240.0f * dt) ? 0 : popped + 1;   // the animation itself jumps (its end does not meet its beginning)
            popWas[0] = inScene[0];
            popWas[1] = inScene[1];
            const bool calm = popped > static_cast<int>(fps * 0.15f);
            const float share = 30.0f / fps;   // (told for a thirtieth of a second at any rate)
            const auto  C = [&](int b) { return wc.p[I(b)]; };
            const auto  W = [&](int b) { return w.p[I(b)]; };
            const auto  mid0 = [&](const World& a_w) { return (a_w.p[I(kUpperArm)] + a_w.p[I(kUpperArmR)]) * 0.5f; };
            const Quat  chestQ = w.r[I(kSpine2)], chestC = wc.r[I(kSpine2)];
            const float bodyDeep = (std::max)(InBox(world, W(kHead)), InBox(world, W(kSpine2)));
            q.bodyIn += bodyDeep > 1.0f && InBox(world, C(kHead)) <= 1.0f && InBox(world, C(kSpine2)) <= 1.0f;
            q.bodyDeep = (std::max)(q.bodyDeep, bodyDeep);
            for (int s = 0; s < 2; ++s) {
                const Vec3  S = W(kUpperArm + s), E = W(kForearm + s), H = W(kHand + s), cS = C(kUpperArm + s), cE = C(kForearm + s), cH = C(kHand + s);
                const float l1 = Len(E - S), l2 = Len(H - E), c1 = Len(cE - cS), c2 = Len(cH - cE);
                q.bone      = (std::max)({ q.bone, std::fabs(l1 - c1), std::fabs(l2 - c2), std::fabs(Len(S - W(kClavicle + s)) - Len(cS - C(kClavicle + s))) });
                const bool on = cmd.active && st.weight * st.armWeight[s] > 0.05f;
                const Quat now[2] = { QMul(QConj(chestQ), w.r[I(kUpperArm + s)]), QMul(QConj(chestQ), w.r[I(kForearm + s)]) }, own[2] = { QMul(QConj(chestC), wc.r[I(kUpperArm + s)]), QMul(QConj(chestC), wc.r[I(kForearm + s)]) };
                Vec3       plant;
                const bool planted = on && brain.Planted(s, plant) && cmd.hand[s].drive && st.armWeight[s] > 0.95f;
                if (on) {
                    ++q.arm;
                    q.locked += Len(H - S) > 0.985f * (l1 + l2) && Len(cH - cS) <= 0.985f * (c1 + c2);
                    q.folded += AngleOf(Dot(Norm(S - E), Norm(H - E))) < 40.0f && AngleOf(Dot(Norm(cS - cE), Norm(cH - cE))) >= 40.0f;
                    if (hadWas) {
                        for (int k = 0; k < 2; ++k) {
                            const auto turned = [](const Quat& a, const Quat& b) { return 2.0f * AngleOf(std::fabs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w)); };
                            const float more  = (turned(now[k], armWas[s][k]) - turned(own[k], clipWas[s][k])) / share;
                            q.snaps += calm && more > 20.0f;
                            if (calm && more > 20.0f && a_look) {
                                std::printf("  snap: t %.2f side %d %s %.0f deg, state %s, planted %d weight %.2f, arm %.2f\n", t, s, k ? "forearm" : "upper arm", more, ToString(brain.GetState()), planted, st.armWeight[s], Len(H - S) / (l1 + l2));
                            }
                            q.snap = (std::max)(q.snap, calm ? more : 0.0f);
                        }
                    }
                    const auto  bend = [&](const World& a_w) { return AngleOf(Dot(Norm(a_w.p[I(kHand + s)] - a_w.p[I(kForearm + s)]), Norm(a_w.p[I(Finger(s, 2, 0))] - a_w.p[I(kHand + s)]))); };
                    if (A.sk.fingers) {
                        const float b = bend(w), c = bend(wc);
                        q.wrist += b > 95.0f && b > c + 5.0f;
                        q.wristMost = (std::max)(q.wristMost, b > c + 5.0f ? b : 0.0f);
                    }
                    const Vec3 eb = fb.body.ToBody(E) - fb.body.ToBody(S), ec = fb.body.ToBody(cE) - fb.body.ToBody(cS);
                    q.back += eb.y < -15.0f && ec.y >= -12.0f;
                    const float deep = (std::max)({ InBox(world, E), InBox(world, (E + H) * 0.5f), InBox(world, H) });
                    q.armIn += deep > 2.0f;
                    q.armDeep = (std::max)(q.armDeep, deep);
                }
                if (planted && onWas[s] && Len(plant - plantWas[s]) < 0.01f) {
                    const float m = Len(H - plant);
                    q.slides += calm && m > 1.5f;
                    if (calm && m > 1.5f && a_look) {
                        std::printf("  slide: t %.2f side %d %.1f off, state %s, arm %.2f own %.1f clamped %d high %.0f | plant (%.0f %.0f %.0f) hand (%.0f %.0f %.0f) shoulder (%.0f %.0f %.0f)\n", t, s, m, ToString(brain.GetState()), Len(H - S) / (l1 + l2), (s ? 1.0f : -1.0f) * Dot(plant - mid0(w), Norm(W(kUpperArmR) - W(kUpperArm))), fb.clamped[s], plant.z - S.z, plant.x, plant.y, plant.z, H.x, H.y, H.z, S.x, S.y, S.z);
                    }
                    q.slide = (std::max)(q.slide, calm ? m : 0.0f);
                }
                onWas[s]    = planted;
                plantWas[s] = plant;
                handWas[s]  = H;
                for (int k = 0; k < 2; ++k) {
                    armWas[s][k]  = now[k];
                    clipWas[s][k] = own[k];
                }
            }
            const Vec3  at = pos;
            const float go = hadWas ? (at.y - posWas.y) / dt : 0.0f;
            if (hadWas) {
                const float j = std::fabs(go - goWas) / share;
                q.jerks += j > 60.0f;
                if (j > 60.0f && a_look) {
                    std::printf("  jerk: t %.2f %.0f, speed %.0f to %.0f, bump %.1f, drives %.0f, stage %d, press %.2f, pos %.2f\n", t, j, goWas, go, bumped.y, felt.Speed(), static_cast<int>(brain.Pressed()), pushing.Amount(), pos.y);
                }
                q.jerk = (std::max)(q.jerk, j);
            }
            posWas = at;
            goWas  = go;
            hadWas = true;
        }
        // ── what is seen ──
        const auto  P   = [&](int b) { return w.p[I(b)]; };
        const Vec3  mid = (P(kUpperArm) + P(kUpperArmR)) * 0.5f, line = Norm(P(kUpperArmR) - P(kUpperArm)), trunk = mid - P(kPelvis);
        r.upright       = trunk.z > 0.6f * Len(trunk) && !brain.Carry();
        const bool pushed = forced >= 0.0f;
        const int  part = forced < 6.0f ? 0 : forced < 14.0f ? 1 : 2;
        const bool ends = pushed && ((forced > 5.0f && forced < 6.0f) || (forced > 12.5f && forced < 14.0f) || forced > 23.5f);
        if (pushed) {
            for (int k : { static_cast<int>(kHead), static_cast<int>(kForearm), static_cast<int>(kForearmR) }) {
                r.low = (std::min)(r.low, P(k).z);
            }
        }
        if (ends) {
            const int stage = static_cast<int>(brain.Pressed());
            r.say[part]     = (std::max)(r.say[part], stage);
            float arm = 0, high = 0;
            int   on  = 0;
            for (int s = 0; s < 2; ++s) {
                Vec3 plant;
                if (brain.Planted(s, plant) && cmd.hand[s].drive) {
                    arm += Len(P(kHand + s) - P(kUpperArm + s)) / (std::max)(fb.armLength[s], 1.0f);
                    high += P(kUpperArm + s).z - P(kHand + s).z;
                    ++on;
                }
            }
            if (on) {
                ++r.n3[part];
                r.arm3[part] += arm / static_cast<float>(on);
                r.sh3[part] += floor ? high / static_cast<float>(on) : face - mid.y;
                r.ch3[part] += floor ? P(kSpine2).z : face - P(kSpine2).y;
            }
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
                r.in = (std::max)(r.in, floor ? -(std::min)(H.z, E.z) : (std::max)(H.y, E.y) - face);
                if (brain.Planted(s, plant)) {
                    const float e = Len(H - plant);
                    r.offSum += e;
                    r.offMost = (std::max)(r.offMost, e);
                    ++r.offN;
                    r.moved += had[s] && Len(plant - plants[s]) > 3.0f ? 1 : 0;
                    plants[s] = plant;
                    had[s]    = true;
                }
            }
            const Vec3 hb = fb.body.ToBody(H);
            if (have && forced >= 0.0f && st.weight * st.armWeight[s] > 0.01f) {
                r.handFast = (std::max)(r.handFast, Len(hb - lastHand[s]) / dt);
            }
            lastHand[s] = hb;
        }
        have = true;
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
            since = floor ? (brain.Carry() && (on0 || on1) ? since + dt : 0.0f) : (on0 || on1) && (state == State::kPress || state == State::kHold || (state == State::kReach && since > 0.0f)) ? since + dt : 0.0f;
            if (since > 0.6f) {
                forced    = 0.0f;
                r.planted = true;
            } else if (t > 6.5f) {
                return r;
            }
        } else if ((forced += dt) > 25.0f) {
            break;
        }
        const int  now = part;
        asked = forced < 0.0f && !floor ? (since > 0.0f ? Vec3{} : Vec3{ 0, 26, 0 }) : Vec3{};
        const float drive = forced < 0.0f || now != 1 ? soft : hard;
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
        Vec3        drift;
        float       sp = Len(asked);
        WayAnswer   go;
        const bool  pushes = sp > 0.0f;
        if (Vec3 to; !pushes && brain.Drift(to, room0)) {
            pushing.Face(to);
            if (std::fabs(room0) > 0.05f && !(room0 > 0.0f && giveWay.Lately())) {
                const int way = room0 > 0.0f ? 1 : -1;
                q.turns += driftWas && way != driftWas;
                if (a_look && driftWas && way != driftWas) {
                    std::printf("  turn: t %.2f drift %.1f, drives %.0f, driven %.2f, shoulders %.1f, bump %.1f\n", t, room0, felt.Speed(), brain.Driven(), face - mid.y, bumped.y);
                }
                driftWas = way;
                drift = to * (room0 > 0.0f ? 1.0f : -1.0f);
                sp    = DriftSpeed(room0, brain.Driven());
            }
        }
        if (sp > 0.0f) {
            go = Step(wi, level, pushes ? asked * (1.0f / sp) : drift, (std::min)(sp * dt, pushes ? 1e9f : std::fabs(room0)), side);
            r.fast = (std::max)(r.fast, pushes ? 0.0f : go.step / dt);
        }
        const auto stage = brain.Pressed();
        pushing.Update(dt, go.why == WayWhy::kSolid && go.turned < 45.0f, pushes ? asked * (1.0f / sp) : Vec3{}, stage == Brain::Press::kPinned ? 1 : stage == Brain::Press::kNone ? -1 : 0);
        const Vec3  dir  = go.dir;
        const float step = go.step;
        const Vec3 off   = KeepOff(world, body, pushing.Toward(), 36.0f, strength > 0.0f ? 0.3f : 2.0f);
        const Vec3 bumpedWas = bumped;
        if (strength > 0.0f) {
            std::vector<Vec3> hips{ body.part[0] };
            for (std::size_t o = 1; o < actors.size(); ++o) {
                thread_local Pose  op;
                thread_local World ow;
                Sample(actors[o].clip, t * pace, op);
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
            bi.pushing  = go.why == WayWhy::kSolid && pushes;
            bi.strength = strength;
            felt.Update(dt, hips.data(), static_cast<int>(hips.size()), 0, 1.0f);
            r.drive = felt.Speed();
            bump.Update(bi);
            bumped = bump.By();
        }
        const float ol   = Len(off);
        const float gives = giveWay.Update(dt, ol, 1.0f);
        pos              = pos + (ol > 0.05f ? off * (gives / ol) : Vec3{});   // (as game/SceneMode)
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
            in.wanted       = Vec3{};
            in.drive        = old ? -1.0f : real ? felt.Speed() : drive;
            in.driveWay     = real ? felt.Way() : fb.body.forward;
            in.bumped       = bumpedWas;
            in.hit          = real ? felt.Hit() : !old && now == 1 && f % static_cast<int>(fps * 0.5f) == 0 ? hard : 0.0f;   // two swings a second
            for (std::size_t o = 1; o < actors.size(); ++o) {
                thread_local Pose  op;
                thread_local World ow;
                const Actor&       O = actors[o];
                Sample(O.clip, t * pace, op);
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
        if (std::getenv("PFA_LIMBS")) {   // (as Director: what the animation puts through it ends at it)
            limbs.Update({ &fb, &world, dt, { holds[0], holds[1] }, true, 0.0f }, next);
        }
        cmd = next;
        pos = pos + dir * step;
    }
    return r;
}

int main(int argc, char** argv)
{
    if (argc < 3) {
        std::printf("usage: hands <list.txt> <rows.csv>\n");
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
        std::fprintf(out, "%s,%d,%s", parts[0].c_str(), r.upright ? 1 : 0, std::getenv("PFA_ON") ? std::getenv("PFA_ON") : "wall");
        for (int k = 0; k < 3; ++k) {
            const float n1 = static_cast<float>((std::max)(r.n3[k], 1));
            std::fprintf(out, ",%d,%.1f,%.2f,%.1f", r.n3[k] ? r.say[k] : -1, r.sh3[k] / n1, r.arm3[k] / n1, r.ch3[k] / n1);
        }
        std::fprintf(out, ",%d,%d,%d,%.1f,%.2f,%.1f,%d,%.1f,%.0f,%.1f", r.driven, r.crossed, r.squeezed, r.in, r.offN ? r.offSum / static_cast<float>(r.offN) : 0.0f, r.offMost, r.moved, r.low, r.fast, r.drive);
        const Audit& q = s_audit;
        std::fprintf(out, ",%d,%d,%.3f,%d,%d,%d,%.0f,%d,%.0f,%d,%d,%.1f,%d,%.1f,%d,%.1f,%d,%d,%.0f\n", q.frames, q.arm, q.bone, q.locked, q.folded, q.snaps, q.snap, q.wrist, q.wristMost, q.back, q.slides, q.slide, q.armIn, q.armDeep, q.bodyIn, q.bodyDeep, q.turns, q.jerks, q.jerk);
    }
    std::fclose(out);
}
