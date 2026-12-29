// Tests for the game-independent core (no Skyrim, no CommonLib).
//   g++ -std=c++20 -O1 -Isrc tests/core_tests.cpp src/core/*.cpp -o core_tests && ./core_tests
//   or: xmake build core_tests && xmake run core_tests
// A made-up humanoid skeleton (vanilla bone names, roughly vanilla proportions) stands in for an actor, boxes stand in
// for the world. This checks the maths and the state machine; it says nothing about how it looks or behaves in game.
#include "core/StageFit.h"
#include "core/BackRest.h"
#include "core/NextPose.h"
#include "core/Joins.h"
#include "core/Level.h"
#include "core/Apart.h"
#include "core/SoftBody.h"
#include "core/Framework.h"
#include "core/Way.h"
#include "core/Bump.h"
#include "core/Drive.h"
#include "core/Ini.h"
#include "core/Keys.h"
#include "core/Brain.h"
#include "core/Gait.h"
#include "core/Bvh.h"
#include "core/Rig.h"
#include "core/Scan.h"

#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace PFA::Core;

static int g_checks = 0, g_failed = 0;
#define CHECK(cond, ...)                                             \
    do {                                                             \
        ++g_checks;                                                  \
        if (!(cond)) {                                               \
            ++g_failed;                                              \
            std::printf("FAILED %s:%d  %s  | ", __FILE__, __LINE__, #cond); \
            std::printf(__VA_ARGS__);                                \
            std::printf("\n");                                       \
        }                                                            \
    } while (0)

// ── a made-up world: boxes ──────────────────────────────────────────────────────────────────────────────────────
struct Box
{
    Vec3 lo, hi;
};
struct BoxWorld : IWorld
{
    std::vector<Box> boxes{ { { -5000, -5000, -50 }, { 5000, 5000, 0 } } };  // the floor
    SurfaceHit Cast(const Vec3& from, const Vec3& dir, float dist) override
    {
        SurfaceHit best;
        best.dist = dist;
        for (const auto& b : boxes) {
            float t0 = 0.0f, t1 = best.dist;
            int   axis = -1;
            bool  miss = false;
            const float o[3] = { from.x, from.y, from.z }, d[3] = { dir.x, dir.y, dir.z };
            const float lo[3] = { b.lo.x, b.lo.y, b.lo.z }, hi[3] = { b.hi.x, b.hi.y, b.hi.z };
            for (int a = 0; a < 3 && !miss; ++a) {
                if (std::fabs(d[a]) < 1e-9f) {
                    miss = o[a] < lo[a] || o[a] > hi[a];
                    continue;
                }
                float n = (lo[a] - o[a]) / d[a], f = (hi[a] - o[a]) / d[a];
                if (n > f) {
                    std::swap(n, f);
                }
                if (n > t0) {
                    t0   = n;
                    axis = a;
                }
                t1   = (std::min)(t1, f);
                miss = t0 > t1;
            }
            if (miss || axis < 0) {
                continue;  // missed, or the ray starts inside the box
            }
            best.hit    = true;
            best.dist   = t0;
            best.point  = from + dir * t0;
            best.normal = {};
            (axis == 0 ? best.normal.x : axis == 1 ? best.normal.y : best.normal.z) = d[axis] > 0 ? -1.0f : 1.0f;
        }
        return best;
    }
};

// ── a made-up actor ─────────────────────────────────────────────────────────────────────────────────────────────
struct Rig
{
    std::vector<std::string>  names;
    std::vector<std::int16_t> parents;
    Pose                      pose;
    Skeleton                  sk;
    int Add(const std::string& n, int parent, Vec3 t)
    {
        names.push_back(n);
        parents.push_back(static_cast<std::int16_t>(parent));
        pose.t[names.size() - 1] = t;
        pose.r[names.size() - 1] = {};
        return static_cast<int>(names.size()) - 1;
    }
    int Id(int bone) const { return sk.id[static_cast<std::size_t>(bone)]; }
};

static Rig MakeRig(bool crawl)
{
    Rig r;
    const int root = r.Add("NPC Root [Root]", -1, {});
    const int com  = r.Add("NPC COM [COM ]", root, { 0, 0, crawl ? 33.0f : 68.0f });
    const int pel  = r.Add("NPC Pelvis [Pelv]", com, {});
    const int tl = r.Add("NPC L Thigh [LThg]", pel, { -6.6f, 0, 0 }), tr = r.Add("NPC R Thigh [RThg]", pel, { 6.6f, 0, 0 });
    const int cl = r.Add("NPC L Calf [LClf]", tl, { 0, 0, -32 }), cr = r.Add("NPC R Calf [RClf]", tr, { 0, 0, -32 });
    r.Add("NPC L Foot [Lft ]", cl, { 0, 0, -28 });
    r.Add("NPC R Foot [Rft ]", cr, { 0, 0, -28 });
    const int s0 = r.Add("NPC Spine [Spn0]", com, { 0, -1, 6 });
    const int s1 = r.Add("NPC Spine1 [Spn1]", s0, { 0, 0, 9 });
    const int s2 = r.Add("NPC Spine2 [Spn2]", s1, { 0, 0, 9 });
    const int nk = r.Add("NPC Neck [Neck]", s2, { 0, 0, 13 });
    r.Add("NPC Head [Head]", nk, { 0, 0, 8 });
    int upper[2];
    for (int s = 0; s < 2; ++s) {
        const float      x = s == 0 ? -1.0f : 1.0f;
        const std::string S = s == 0 ? "L" : "R";
        const int clav = r.Add("NPC " + S + " Clavicle [" + S + "Clv]", s2, { 2 * x, 0, 8 });
        upper[s]       = r.Add("NPC " + S + " UpperArm [" + S + "Uar]", clav, { 9 * x, 0, 0 });
        const int fore = r.Add("NPC " + S + " Forearm [" + S + "Lar]", upper[s], { 0, 0, -19 });
        const int hand = r.Add("NPC " + S + " Hand [" + S + "Hnd]", fore, { 0, 0, -19.5f });
        r.Add("NPC " + S + " ForearmTwist1 [" + S + "Lt1]", fore, { 0, 0, -6 });
        r.Add("NPC " + S + " ForearmTwist2 [" + S + "Lt2]", fore, { 0, 0, -13 });
        for (int d = 0; d < 5; ++d) {
            int parent = hand;
            for (int j = 0; j < 3; ++j) {
                const std::string n = std::to_string(d) + std::to_string(j);
                parent = r.Add("NPC " + S + " Finger" + n + " [" + S + "F" + n + "]", parent,
                    j == 0 ? Vec3{ (static_cast<float>(d) - 2.0f) * 1.6f * x, 0, -4 } : Vec3{ 0, 0, j == 1 ? -2.0f : -1.5f });
            }
        }
    }
    if (crawl) {  // trunk pitched forward 70 degrees, thighs straight down, lower legs lying back, arms straight down
        r.pose.r[static_cast<std::size_t>(com)] = PitchQ(70);
        r.pose.r[static_cast<std::size_t>(tl)] = r.pose.r[static_cast<std::size_t>(tr)] = PitchQ(-70);
        r.pose.r[static_cast<std::size_t>(cl)] = r.pose.r[static_cast<std::size_t>(cr)] = PitchQ(90);
        r.pose.r[static_cast<std::size_t>(upper[0])] = r.pose.r[static_cast<std::size_t>(upper[1])] = PitchQ(-70);
    }
    const bool ok = BuildSkeleton(r.sk, static_cast<int>(r.names.size()), r.parents.data(), [&](int i) { return std::string_view(r.names[static_cast<std::size_t>(i)]); });
    CHECK(ok, "skeleton: %s", r.sk.problem.c_str());
    return r;
}

// The pose as the game gets it: the clip's, with only the bones the hook writes back taken from the solver.
static Pose AsWritten(const Rig& rig, const Pose& solved, const SolverState& st)
{
    Pose out = rig.pose;
    if (!Writes(st)) {
        return out;
    }
    for (int b = 0; b < kBoneCount; ++b) {
        const int i = rig.sk.id[static_cast<std::size_t>(b)];
        if (i >= 0 && Writes(st, b)) {
            out.r[static_cast<std::size_t>(i)] = solved.r[static_cast<std::size_t>(i)];
        }
    }
    if (WritesShift(st)) {   // the hips were moved: the COM bone's translation goes back too
        const auto com = static_cast<std::size_t>(rig.sk.id[kCOM]);
        out.t[com]     = solved.t[com];
    }
    return out;
}

struct RunResult
{
    std::string states;       // every state entered, in order
    Feedback    fb;
    Command     cmd;
    Brain       brain;
    float       slipWorst = 0.0f, slipSum = 0.0f;
    int         slipN = 0;
    float       legDrift = 0.0f, travelled = 0.0f, worstTurn = 0.0f, assisted = 0.0f, endX = 0.0f;
    std::string worstWhere;
    float       curl[2]{};
};

// The actor walks forward (+Y) at up to a_speed; the driver runs on top, as it would in game: solver, then the brain
// with that frame's feedback, a look ahead a few times a second.
static RunResult Run(bool crawl, BoxWorld& world, float a_seconds, float a_speed, BrainParams params = {}, float a_stopAt = 1e9f, bool a_odd = false,
    bool a_holdRight = false, bool a_assist = false)
{
    Rig         rig = MakeRig(crawl);
    if (a_odd) {   // upright, both thighs lifted straight forward: near no template
        rig.pose.r[static_cast<std::size_t>(rig.Id(kThigh))] = rig.pose.r[static_cast<std::size_t>(rig.Id(kThighR))] = PitchQ(-95);
    }
    RunResult   out;
    SolverState st;
    Command     cmd;
    Env         env;
    Xf          mw;
    const float dt = 1.0f / 30.0f;
    float       lookTimer = 0.0f;
    Pose        last = rig.pose;
    bool        haveLast = false;
    Vec3        assistV;
    World       wClip, wNow;
    for (float t = 0.0f; t < a_seconds; t += dt) {
        cmd.modelToWorld = mw;
        Pose pose        = rig.pose;
        Solve(rig.sk, pose, cmd, st, out.fb, dt);
        pose = AsWritten(rig, pose, st);
        // lower legs stay where the clip has them
        const Frame id{};
        Fk(rig.sk, rig.pose, id, wClip);
        Fk(rig.sk, pose, id, wNow);
        for (int b : { kCalf, kCalfR, kFoot, kFootR }) {
            out.legDrift = (std::max)(out.legDrift, Len(wNow.p[static_cast<std::size_t>(rig.Id(b))] - wClip.p[static_cast<std::size_t>(rig.Id(b))]));
        }
        if (haveLast) {
            for (std::int16_t i : rig.sk.order) {
                const float turn = Deg(QAngle(last.r[static_cast<std::size_t>(i)], pose.r[static_cast<std::size_t>(i)]));
                if (turn > out.worstTurn) {
                    out.worstTurn  = turn;
                    out.worstWhere = rig.names[static_cast<std::size_t>(i)] + " at " + std::to_string(t).substr(0, 4) + " s (" + ToString(out.brain.GetState()) + ")";
                }
            }
        }
        last     = pose;
        haveLast = true;
        for (int s = 0; s < 2; ++s) {
            Vec3 plant;
            if (out.fb.weight > 0.999f && st.armWeight[s] > 0.999f && out.brain.Planted(s, plant) && !out.fb.clamped[s]) {
                const float e = Len(out.fb.body.ToWorld(out.fb.hand[s]) - plant);
                out.slipWorst = (std::max)(out.slipWorst, e);
                out.slipSum += e;
                ++out.slipN;
            }
            out.curl[s] = st.curl[s];
        }
        lookTimer -= dt;
        if (lookTimer <= 0.0f) {
            lookTimer = 0.15f;
            const float shZ = (out.fb.clipShoulder[0].z + out.fb.clipShoulder[1].z) * 0.5f;
            const Vec3  o   = out.fb.body.ToWorld({ 0, (std::min)(out.fb.clipShoulder[0].y, out.fb.shoulder[0].y) - 6.0f, 0 });
            env             = Look(world, o, out.fb.body.forward, 1.0f, shZ);
        }
        const State    state = out.brain.GetState();
        const float    v = state == State::kWalk || state == State::kIdle || state == State::kOff ? a_speed
                           : state == State::kClimb ? a_speed * 0.8f : state == State::kReach ? a_speed * 0.6f
                           : state == State::kPress ? a_speed * 0.45f : 0.0f;
        const float    vNow = mw.t.y >= a_stopAt ? 0.0f : v;
        Brain::Input   in;
        in.feedback     = &out.fb;
        in.env          = &env;
        in.dt           = dt;
        in.velocity     = { assistV.x, vNow + assistV.y, 0 };
        in.eligible     = true;
        in.modelToWorld = mw;
        in.hasFloor     = true;
        in.holdsPartner[1] = a_holdRight;
        out.brain.Update(in, world, params, cmd);
        if (out.brain.Changed()) {
            out.states += std::string(out.states.empty() ? "" : " ") + ToString(out.brain.GetState());
        }
        mw.t.y += vNow * dt;
        assistV = {};
        if (a_assist && vNow == 0.0f) {   // scene mode's auto-walk: stopped, the body goes where the brain says there is something to take
            const Vec3 a = out.brain.Assist();
            if (Len(a) > 0.5f && out.assisted < 35.0f) {
                assistV = Norm(a) * 14.0f;
                mw.t    = mw.t + assistV * dt;
                out.assisted += 14.0f * dt;
            }
        }
    }
    out.endX      = mw.t.x;
    out.cmd       = cmd;
    out.travelled = mw.t.y;
    return out;
}

static void TestBvh()
{
    // nine bars (boxes of 12 triangles), 22 apart: rays at a bar hit, rays between bars pass
    std::vector<Vec3>          pos;
    std::vector<std::uint16_t> idx;
    for (int k = -4; k <= 4; ++k) {
        const float cx = 22.0f * static_cast<float>(k);
        const auto  base = static_cast<std::uint16_t>(pos.size());
        for (int i = 0; i < 8; ++i) {
            pos.push_back({ cx + ((i & 1) ? 2.0f : -2.0f), (i & 2) ? 2.0f : -2.0f, (i & 4) ? 140.0f : 0.0f });
        }
        constexpr int f[12][3] = { { 0, 1, 3 }, { 0, 3, 2 }, { 4, 7, 5 }, { 4, 6, 7 }, { 0, 5, 1 }, { 0, 4, 5 },
            { 2, 3, 7 }, { 2, 7, 6 }, { 0, 2, 6 }, { 0, 6, 4 }, { 1, 5, 7 }, { 1, 7, 3 } };
        for (const auto& t : f) {
            for (int v : t) {
                idx.push_back(static_cast<std::uint16_t>(base + v));
            }
        }
    }
    TriMesh mesh;
    CHECK(mesh.Build(pos, idx.data(), idx.size() / 3) == 108, "triangles kept");
    for (float x = -90.0f; x <= 90.0f; x += 0.5f) {
        const auto h      = mesh.Cast({ x, -50, 60 }, { x, 50, 60 });
        const float cell  = std::fabs(std::remainder(x, 22.0f));
        const bool  onBar = cell < 1.99f, inGap = cell > 2.01f;
        CHECK(!(onBar && !h.hit), "ray at x=%.1f should hit a bar", x);
        CHECK(!(inGap && h.hit), "ray at x=%.1f should pass between bars", x);
        if (h.hit) {
            CHECK(std::fabs(h.t * 100.0f - 48.0f) < 0.01f && h.normal.y < -0.99f, "hit on the near face: t=%.3f n.y=%.2f", h.t, h.normal.y);
        }
    }
    // tMin: starting past the near face finds the far face
    const auto far = mesh.Cast({ 0, -50, 60 }, { 0, 50, 60 }, 0.49f);
    CHECK(far.hit && std::fabs(far.t * 100.0f - 52.0f) < 0.01f, "far face with tMin: t=%.3f", far.t);
    // against brute force on random rays through a random soup
    std::mt19937                          rng(7);
    std::uniform_real_distribution<float> u(-50.0f, 50.0f);
    std::vector<Vec3>                     p2;
    std::vector<std::uint16_t>            i2;
    for (int i = 0; i < 900; ++i) {
        const Vec3 c{ u(rng), u(rng), u(rng) };
        for (int k = 0; k < 3; ++k) {
            p2.push_back(c + Vec3{ u(rng), u(rng), u(rng) } * 0.08f);
            i2.push_back(static_cast<std::uint16_t>(p2.size() - 1));
        }
    }
    TriMesh soup;
    soup.Build(p2, i2.data(), i2.size() / 3);
    int hits = 0;
    for (int r = 0; r < 3000; ++r) {
        const Vec3 a{ u(rng), u(rng), u(rng) }, b{ u(rng), u(rng), u(rng) };
        const auto h = soup.Cast(a, b);
        float      best = 2.0f;
        for (std::size_t t = 0; t + 2 < i2.size(); t += 3) {
            const Vec3 A = p2[i2[t]], e1 = p2[i2[t + 1]] - A, e2 = p2[i2[t + 2]] - A, d = b - a, pv = Cross(d, e2);
            const float det = Dot(e1, pv);
            if (std::fabs(det) < 1e-12f) {
                continue;
            }
            const Vec3  s = a - A, q = Cross(s, e1);
            const float uu = Dot(s, pv) / det, vv = Dot(d, q) / det, tt = Dot(e2, q) / det;
            if (uu >= -1e-5f && vv >= -1e-5f && uu + vv <= 1.00001f && tt >= 0.0f && tt <= 1.0f) {
                best = (std::min)(best, tt);
            }
        }
        CHECK(h.hit == (best <= 1.0f) && (!h.hit || std::fabs(h.t - best) < 1e-4f), "tree and brute force agree (ray %d)", r);
        hits += h.hit ? 1 : 0;
    }
    CHECK(hits > 50, "the random rays hit something (%d)", hits);
}

static void TestLook()
{
    BoxWorld wall, bed, bars, table, empty;
    wall.boxes.push_back({ { -200, 150, 0 }, { 200, 170, 300 } });
    bed.boxes.push_back({ { -100, 150, 0 }, { 100, 240, 38 } });
    table.boxes.push_back({ { -100, 150, 50 }, { 100, 220, 54 } });  // a slab on nothing: air under it
    for (int k = -4; k <= 4; ++k) {
        bars.boxes.push_back({ { 5.0f + 22.0f * static_cast<float>(k) - 2, 148, 0 }, { 5.0f + 22.0f * static_cast<float>(k) + 2, 152, 200 } });
    }
    const Vec3 o{ 0, 100, 0 }, f{ 0, 1, 0 };
    Env e = Look(wall, o, f, 1.0f, 45.0f);
    CHECK(e.kind == Ahead::kWall && std::fabs(e.facePoint.y - 150.0f) < 0.01f && e.faceNormal.y < -0.99f, "wall: %s", ToString(e.kind));
    e = Look(bed, o, f, 1.0f, 45.0f);
    CHECK(e.kind == Ahead::kTop && std::fabs(e.topZ - 38.0f) < 0.01f, "bed: %s top %.1f", ToString(e.kind), e.topZ);
    e = Look(table, o, f, 1.0f, 100.0f);
    CHECK(e.kind == Ahead::kTop && std::fabs(e.topZ - 54.0f) < 0.01f, "table slab seen from standing height: %s top %.1f", ToString(e.kind), e.topZ);
    e = Look(bars, o, f, 1.0f, 45.0f);
    CHECK(e.kind == Ahead::kBars && e.bars.size() >= 3, "bars: %s, %zu bars", ToString(e.kind), e.bars.size());
    for (const float x : { 0.0f, 14.0f }) {
        BoxWorld pole, cup;
        pole.boxes.push_back({ { x - 2, 148, 0 }, { x + 2, 152, 200 } });
        cup.boxes.push_back({ { x - 2, 148, 40 }, { x + 2, 152, 48 } });
        const auto p = Look(pole, o, f, 1.0f, 45.0f), c = Look(cup, o, f, 1.0f, 45.0f);
        CHECK(p.kind == Ahead::kBars && p.bars.size() == 1, "one pole %.0f to the side: %s, %zu bars", x, ToString(p.kind), p.bars.size());
        CHECK(c.kind != Ahead::kBars, "something small at that height is no pole (%s)", ToString(c.kind));
    }
    if (e.kind == Ahead::kBars) {
        for (const auto& b : e.bars) {
            CHECK(std::fabs(std::remainder(b.x - 5.0f, 22.0f)) < 1.0f, "bar found at x=%.1f", b.x);
        }
    }
    e = Look(empty, o, f, 1.0f, 45.0f);
    CHECK(e.kind == Ahead::kNone, "open floor: %s", ToString(e.kind));
    // the same wall seen by an actor half the size, twice as close: the same answer
    e = Look(wall, { 0, 125, 0 }, f, 0.5f, 45.0f);
    CHECK(e.kind == Ahead::kWall, "wall at half scale: %s", ToString(e.kind));
}

static void TestPostureAndTrunk()
{
    for (int crawl = 0; crawl < 2; ++crawl) {
        Rig         rig = MakeRig(crawl != 0);
        SolverState st;
        Feedback    fb;
        Command     cmd;
        Pose        pose = rig.pose;
        Solve(rig.sk, pose, cmd, st, fb, 1.0f / 30.0f);
        CHECK(fb.posture.kind == (crawl ? PostureKind::kCrawl : PostureKind::kStand), "posture of the %s rig: %s (rule %s, %.2f steps; hips %.0f line %.0f flex %.0f/%.0f shoulders %.0f chest %.2f)",
            crawl ? "crawl" : "standing", ToString(fb.posture.kind), ToString(fb.posture.rule), fb.posture.distance, fb.posture.hips, fb.posture.line,
            fb.posture.hipFlex[0], fb.posture.hipFlex[1], fb.posture.shoulders, fb.posture.chestUp);
        for (std::int16_t i : rig.sk.order) {
            CHECK(QAngle(pose.r[static_cast<std::size_t>(i)], rig.pose.r[static_cast<std::size_t>(i)]) < 2e-3f, "an idle driver writes nothing (bone %d)", i);
        }
        // shoulders to a height, at the hips first: the legs must stay where they were
        cmd.active       = true;
        cmd.limits       = { fb.posture.raiseRoom, fb.posture.foldRoom, fb.posture.spineFlex };
        cmd.shoulderGoal = true;
        cmd.shoulderZ    = fb.posture.shoulders + (crawl ? 12.0f : -15.0f);
        cmd.tableSeq     = 1;
        World wClip, wNow;
        const Frame id{};
        Fk(rig.sk, rig.pose, id, wClip);
        float spine = 0.0f;
        for (int f = 0; f < 90; ++f) {
            pose = rig.pose;
            Solve(rig.sk, pose, cmd, st, fb, 1.0f / 30.0f);
        }
        Fk(rig.sk, pose, id, wNow);
        const float got = (fb.shoulder[0].z + fb.shoulder[1].z) * 0.5f;
        CHECK(std::fabs(got - cmd.shoulderZ) < 1.0f, "%s: shoulders at %.1f, asked %.1f", crawl ? "crawl" : "stand", got, cmd.shoulderZ);
        for (int b : { kCalf, kCalfR, kFoot, kFootR }) {
            const float d = Len(wNow.p[static_cast<std::size_t>(rig.Id(b))] - wClip.p[static_cast<std::size_t>(rig.Id(b))]);
            CHECK(d < 0.5f, "%s: %s moved %.2f", crawl ? "crawl" : "stand", BoneName(b).c_str(), d);
        }
        for (int b : { kSpine0, kSpine1, kSpine2 }) {
            spine += Deg(QAngle(pose.r[static_cast<std::size_t>(rig.Id(b))], rig.pose.r[static_cast<std::size_t>(rig.Id(b))]));
        }
        CHECK(spine < K::kHingeCap + K::kMaxFold + 1.0f, "spine and hinge within range: %.1f", spine);
        CHECK(fb.tableSeq == 1 && fb.tableCount >= 2, "lean table measured (%d samples)", fb.tableCount);
        // an arm to a point in reach, palm facing forward: the wrist gets there
        cmd.shoulderGoal   = false;
        cmd.hand[1].drive  = true;
        cmd.hand[1].target = fb.body.ToWorld(fb.clipShoulder[1] + Vec3{ 3, 24, crawl ? -10.0f : 4.0f });
        cmd.hand[1].rot    = HandRot::kFacing;
        cmd.hand[1].palm   = { 0, 1, 0 };
        cmd.hand[1].fingers = { 0, 0, 1 };
        for (int f = 0; f < 90; ++f) {
            pose = rig.pose;
            Solve(rig.sk, pose, cmd, st, fb, 1.0f / 30.0f);
        }
        if (!crawl) {
            const float miss = Len(fb.body.ToWorld(fb.hand[1]) - cmd.hand[1].target);
            CHECK(miss < 0.6f, "stand: wrist %.2f from its target", miss);
            Fk(rig.sk, pose, id, wNow);
            const Vec3 hand = wNow.p[static_cast<std::size_t>(rig.Id(kHandR))];
            const Vec3 knuckle = wNow.p[static_cast<std::size_t>(rig.Id(Finger(1, 2, 0)))];
            CHECK(Norm(knuckle - hand).z > 0.9f, "stand: fingers point up (%.2f)", Norm(knuckle - hand).z);
        }
    }
}

static void TestScenarios()
{
    {   // crawl onto a bed
        BoxWorld w;
        w.boxes.push_back({ { -100, 150, 0 }, { 100, 240, 38 } });
        auto r = Run(true, w, 14.0f, 26.0f);
        std::printf("  crawl + bed 38:   %s | behaviour: %s | steps %d | planted hand off its spot: mean %.2f worst %.2f | legs %.2f | worst turn %.0f deg/frame, %s | travelled %.0f\n",
            r.states.c_str(), ToString(r.brain.GetBehaviour()), r.brain.Steps(), r.slipN ? r.slipSum / static_cast<float>(r.slipN) : 0.0f, r.slipWorst, r.legDrift, r.worstTurn, r.worstWhere.c_str(), r.travelled);
        CHECK(r.states == "walk climb lean", "states: %s", r.states.c_str());
        Vec3 p;
        for (int s = 0; s < 2; ++s) {
            CHECK(r.brain.Planted(s, p) && p.z > 38.0f && p.z < 46.0f && p.y > 150.0f, "hand %d rests on the bed (%.0f, %.0f, %.0f)", s, p.x, p.y, p.z);
        }
        CHECK(r.legDrift < 0.5f, "lower legs moved %.2f", r.legDrift);
        CHECK(r.brain.Steps() >= 6, "hands stepped (%d)", r.brain.Steps());
    }
    {   // crawl to a wall
        BoxWorld w;
        w.boxes.push_back({ { -200, 150, 0 }, { 200, 170, 300 } });
        auto r = Run(true, w, 12.0f, 26.0f);
        std::printf("  crawl + wall:     %s | behaviour: %s | steps %d | planted: mean %.2f worst %.2f | worst turn %.0f, %s | travelled %.0f\n", r.states.c_str(),
            ToString(r.brain.GetBehaviour()), r.brain.Steps(), r.slipN ? r.slipSum / static_cast<float>(r.slipN) : 0.0f, r.slipWorst, r.worstTurn, r.worstWhere.c_str(), r.travelled);
        CHECK(r.states == "walk reach press hold", "states: %s", r.states.c_str());
        Vec3 p;
        for (int s = 0; s < 2; ++s) {
            CHECK(r.brain.Planted(s, p) && std::fabs(p.y - 145.5f) < 0.6f, "hand %d is on the wall (y %.1f)", s, p.y);
        }
        CHECK(r.fb.head.y + r.travelled < 150.0f, "the head stayed in front of the wall");
    }
    {   // crawl to a table too tall to lean on: braced like a wall, palms below its edge
        BoxWorld w;
        w.boxes.push_back({ { -100, 150, 0 }, { 100, 220, 72 } });
        auto r = Run(true, w, 12.0f, 26.0f);
        std::printf("  crawl + top 72:   %s | behaviour: %s\n", r.states.c_str(), ToString(r.brain.GetBehaviour()));
        CHECK(r.brain.GetBehaviour() == Behaviour::kBrace && r.states == "walk reach press hold", "states: %s", r.states.c_str());
        Vec3 p;
        CHECK(r.brain.Planted(0, p) && p.z < 66.0f, "palm below the top's edge (z %.1f)", p.z);
    }
    {   // crawl to bars
        BoxWorld w;
        for (int k = -4; k <= 4; ++k) {
            w.boxes.push_back({ { 5.0f + 22.0f * static_cast<float>(k) - 2, 148, 0 }, { 5.0f + 22.0f * static_cast<float>(k) + 2, 152, 200 } });
        }
        auto r = Run(true, w, 12.0f, 26.0f);
        std::printf("  crawl + bars:     %s | behaviour: %s | curl %.2f %.2f | planted: worst %.2f\n", r.states.c_str(), ToString(r.brain.GetBehaviour()), r.curl[0], r.curl[1], r.slipWorst);
        CHECK(r.brain.GetBehaviour() == Behaviour::kGrip && r.states == "walk reach press hold", "states: %s (%s)", r.states.c_str(), ToString(r.brain.GetBehaviour()));
        CHECK(r.curl[0] > 0.99f && r.curl[1] > 0.99f, "fingers closed (%.2f %.2f)", r.curl[0], r.curl[1]);
        Vec3 pl, pr;
        if (r.brain.Planted(0, pl) && r.brain.Planted(1, pr)) {
            CHECK(std::fabs(std::remainder(pl.x - 5.0f, 22.0f)) < 5.0f && std::fabs(std::remainder(pr.x - 5.0f, 22.0f)) < 5.0f && pr.x - pl.x > 15.0f,
                "each hand on its own bar (x %.1f and %.1f)", pl.x, pr.x);
        } else {
            CHECK(false, "both hands on a bar");
        }
    }
    {   // standing, walking into a wall with an opening where the right hand would land: it braces beside the opening
        BoxWorld w;
        w.boxes.push_back({ { -200, 150, 0 }, { 5, 170, 300 } });     // left of the opening
        w.boxes.push_back({ { 25, 150, 0 }, { 200, 170, 300 } });     // right of it
        w.boxes.push_back({ { 5, 150, 0 }, { 25, 170, 80 } });        // below it
        w.boxes.push_back({ { 5, 150, 125 }, { 25, 170, 300 } });     // above it
        auto r = Run(false, w, 10.0f, 26.0f, {}, 150.0f - 30.0f);
        std::printf("  stand + wall with an opening: %s | behaviour: %s | hands refused air %d times | planted: worst %.2f\n", r.states.c_str(),
            ToString(r.brain.GetBehaviour()), r.brain.AirRefusals(), r.slipWorst);
        CHECK(r.states.find("reach press") != std::string::npos, "states: %s", r.states.c_str());
        Vec3 p;
        if (r.brain.Planted(1, p)) {
            const bool inOpening = p.x > 5.0f && p.x < 25.0f && p.z > 80.0f && p.z < 125.0f;
            CHECK(!inOpening, "right hand is on the wall, not in the opening (%.1f, %.1f, %.1f)", p.x, p.y, p.z);
        } else {
            CHECK(false, "right hand found the wall beside the opening");
        }
        CHECK(r.brain.Planted(0, p) && std::fabs(p.y - 145.5f) < 0.6f, "left hand on the wall");
        CHECK(r.legDrift < 1e-3f && r.fb.pitch == 0.0f, "a standing actor's trunk and legs are not touched");
    }
    {   // standing: nothing solid at all on the right side: that hand stays with the clip, the left one braces
        BoxWorld w;
        w.boxes.push_back({ { -200, 150, 0 }, { 0, 170, 300 } });
        auto r = Run(false, w, 10.0f, 26.0f, {}, 120.0f);
        std::printf("  stand + half a wall: %s | hands refused air %d times\n", r.states.c_str(), r.brain.AirRefusals());
        Vec3 p;
        CHECK(r.brain.Planted(0, p), "left hand braces");
        CHECK(!r.cmd.hand[1].drive || (r.brain.Planted(1, p) && p.x < 0.5f), "right hand does not brace on air");
    }
    {   // standing still next to a wall: nothing happens (hands only go out while walking into it)
        BoxWorld w;
        w.boxes.push_back({ { -200, 30, 0 }, { 200, 50, 300 } });
        auto r = Run(false, w, 3.0f, 0.0f);
        CHECK(r.states == "idle" && !r.cmd.active, "states: %s", r.states.c_str());
    }
    {   // standing, walking up to a table: hands on its top
        BoxWorld w;
        w.boxes.push_back({ { -100, 150, 86 }, { 100, 220, 90 } });
        auto r = Run(false, w, 10.0f, 26.0f, {}, 150.0f - 12.0f);
        std::printf("  stand + counter 90: %s | behaviour: %s\n", r.states.c_str(), ToString(r.brain.GetBehaviour()));
        CHECK(r.brain.GetBehaviour() == Behaviour::kProp, "behaviour: %s", ToString(r.brain.GetBehaviour()));
        Vec3 p;
        CHECK(r.brain.Planted(0, p) && std::fabs(p.z - 94.5f) < 0.6f && p.y > 150.0f, "left hand on the table top (%.1f, %.1f, %.1f)", p.x, p.y, p.z);
    }
    {   // standing 37 short of the same table, controls let go: it is not taken from there, but the auto-walk goes in and takes it
        BoxWorld w;
        w.boxes.push_back({ { -100, 150, 86 }, { 100, 220, 90 } });
        auto far = Run(false, w, 8.0f, 26.0f, {}, 150.0f - 37.0f);
        CHECK(!far.cmd.hand[0].drive && !far.cmd.hand[1].drive, "37 short of the table, no auto-walk: no hand goes out (%s)", far.states.c_str());
        auto r = Run(false, w, 10.0f, 26.0f, {}, 150.0f - 37.0f, false, false, true);
        std::printf("  stand + counter 90, auto-walk: %s | walked %.1f by itself\n", r.states.c_str(), r.assisted);
        Vec3 p;
        CHECK(r.brain.Planted(0, p) && r.brain.Planted(1, p), "auto-walk: both hands end on the table (%s)", r.states.c_str());
        CHECK(r.assisted > 5.0f && r.assisted < 34.0f, "auto-walk: it stops by itself once the hands are on (walked %.1f)", r.assisted);
        CHECK(Len(r.brain.Assist()) < 0.5f, "auto-walk: nothing more is asked once the hands are on");
    }
    {   // standing before bars, a little to one side of a pair: the auto-walk first stands evenly before the two, then goes in
        BoxWorld w;
        for (int k = -4; k <= 4; ++k) {
            w.boxes.push_back({ { 5.0f + 22.0f * static_cast<float>(k) - 2, 148, 0 }, { 5.0f + 22.0f * static_cast<float>(k) + 2, 152, 200 } });
        }
        auto r = Run(false, w, 10.0f, 26.0f, {}, 150.0f - 45.0f, false, false, true);
        std::printf("  stand + bars, auto-walk: %s | behaviour: %s | walked %.1f, ended %.1f to the side\n", r.states.c_str(), ToString(r.brain.GetBehaviour()), r.assisted, r.endX);
        CHECK(std::fabs(r.endX + 6.0f) < 3.0f, "auto-walk: the body ends evenly before its pair of bars (x %.1f, the pair's middle is -6)", r.endX);
        Vec3 pl, pr;
        CHECK(r.brain.Planted(0, pl) && r.brain.Planted(1, pr) && pr.x - pl.x > 15.0f, "auto-walk: each hand on its own bar (%s)", r.states.c_str());
    }
    {   // standing 22 short of a table 70 high: the top is beyond a straight arm, so no hand is sent to it
        BoxWorld w;
        w.boxes.push_back({ { -100, 150, 66 }, { 100, 220, 70 } });
        auto r = Run(false, w, 10.0f, 26.0f, {}, 150.0f - 22.0f);
        std::printf("  stand + counter 70, out of reach: %s\n", r.states.c_str());
        CHECK(!r.cmd.hand[0].drive && !r.cmd.hand[1].drive, "no hand is driven to a top out of reach");
    }
    {   // a pose near no template: left alone by default, arms only with anyPose
        BoxWorld w;
        w.boxes.push_back({ { -200, 150, 0 }, { 200, 170, 300 } });
        auto r = Run(false, w, 8.0f, 26.0f, {}, 120.0f, true);
        CHECK(r.states.empty() && r.fb.posture.kind == PostureKind::kNone, "untemplated pose is left alone: '%s' (%s, %.2f steps)", r.states.c_str(),
            ToString(r.fb.posture.kind), r.fb.posture.distance);
        BrainParams any;
        any.anyPose = true;
        r = Run(false, w, 8.0f, 26.0f, any, 120.0f, true);
        std::printf("  untemplated pose + wall, anyPose: %s\n", r.states.c_str());
        Vec3 p;
        CHECK(r.brain.Untemplated() && r.states.find("reach press") != std::string::npos && r.brain.Planted(0, p), "anyPose: %s", r.states.c_str());
        CHECK(r.legDrift < 1e-3f && r.fb.pitch == 0.0f, "anyPose: trunk and legs untouched");
    }
    {   // the right hand holds a partner: it stays with the clip, the left one braces
        BoxWorld w;
        w.boxes.push_back({ { -200, 150, 0 }, { 200, 170, 300 } });
        auto r = Run(false, w, 8.0f, 26.0f, {}, 120.0f, false, true);
        Vec3 p;
        CHECK(r.brain.Planted(0, p) && !r.cmd.hand[1].drive, "a hand holding a partner is not driven (states %s)", r.states.c_str());
    }
    {   // walking away again: the hands let go
        BoxWorld w;
        w.boxes.push_back({ { -200, 150, 0 }, { 200, 170, 300 } });
        Rig rig = MakeRig(false);
        (void)rig;
        auto r = Run(false, w, 6.0f, 26.0f, {}, 120.0f);
        CHECK(r.cmd.active, "braced before leaving");
    }
}

// An actor carried along at a steady speed, then stopped: the legs step under it and come back to the clip's.
static void TestGait()
{
    for (int crawl = 0; crawl < 2; ++crawl) {
        Rig         rig = MakeRig(crawl != 0);
        SolverState st;
        Feedback    fb;
        Command     cmd;
        Gait        gait;
        Xf          mw;
        const float dt = 1.0f / 60.0f, speed = 30.0f;
        int         stepsOf[2] = { 0, 0 }, both = 0, driven = 0, lost = 0;
        float       worstLegMiss = 0.0f;
        bool        was[2] = { false, false };
        float       worstMiss = 0.0f, worstTurn = 0.0f, worstSlide = 0.0f;
        Pose        last = rig.pose;
        Vec3        lastFoot[2];
        World       w;
        for (float t = 0.0f; t < 5.0f; t += dt) {
            const bool go = t > 0.2f && t < 3.2f;
            cmd.modelToWorld = mw;
            Pose pose        = rig.pose;
            Solve(rig.sk, pose, cmd, st, fb, dt);
            const bool solverMoved = Deg(QAngle(pose.r[static_cast<std::size_t>(rig.Id(kCalf))], rig.pose.r[static_cast<std::size_t>(rig.Id(kCalf))])) > 1.0f ||
                                     Deg(QAngle(pose.r[static_cast<std::size_t>(rig.Id(kThigh))], rig.pose.r[static_cast<std::size_t>(rig.Id(kThigh))])) > 1.0f;
            pose = AsWritten(rig, pose, st);   // what reaches the game
            const bool gameMoved = Deg(QAngle(pose.r[static_cast<std::size_t>(rig.Id(kCalf))], rig.pose.r[static_cast<std::size_t>(rig.Id(kCalf))])) > 1.0f ||
                                   Deg(QAngle(pose.r[static_cast<std::size_t>(rig.Id(kThigh))], rig.pose.r[static_cast<std::size_t>(rig.Id(kThigh))])) > 1.0f;
            lost += solverMoved && !gameMoved ? 1 : 0;
            worstLegMiss = (std::max)(worstLegMiss, (std::max)(fb.legMiss[0], fb.legMiss[1]));
            Frame f;
            f.t = mw.t;
            Fk(rig.sk, pose, f, w);
            for (std::int16_t i : rig.sk.order) {
                worstTurn = (std::max)(worstTurn, Deg(QAngle(last.r[static_cast<std::size_t>(i)], pose.r[static_cast<std::size_t>(i)])));
            }
            last = pose;
            for (int s = 0; s < 2; ++s) {
                const Vec3 at = w.p[static_cast<std::size_t>(rig.Id((crawl ? kCalf : kFoot) + s))];
                if (cmd.leg[s].drive && t > 0.6f) {
                    worstMiss = (std::max)(worstMiss, Len(at - cmd.leg[s].target));
                    ++driven;
                    if (!gait.Swinging(s) && was[s] == false && go && t > 0.7f) {
                        worstSlide = (std::max)(worstSlide, Len(at - lastFoot[s]));   // a planted foot does not slide
                    }
                }
                lastFoot[s] = at;
            }
            Gait::Input in;
            in.feedback   = &fb;
            in.dt         = dt;
            in.velocity   = { 0, go ? speed : 0.0f, 0 };
            in.travelling = go;
            in.baseZ      = mw.t.z;
            cmd.leg[0] = cmd.leg[1] = {};
            gait.Update(in, cmd.leg);
            for (int s = 0; s < 2; ++s) {
                if (gait.Swinging(s) && !was[s]) {
                    ++stepsOf[s];
                }
                was[s] = gait.Swinging(s);
            }
            both += gait.Swinging(0) && gait.Swinging(1) ? 1 : 0;
            if (go) {
                mw.t.y += speed * dt;
            }
        }
        const char* what = crawl ? "crawl" : "standing";
        CHECK(stepsOf[0] >= 3 && stepsOf[1] >= 3, "gait, %s: both legs step (%d left, %d right)", what, stepsOf[0], stepsOf[1]);
        CHECK(std::abs(stepsOf[0] - stepsOf[1]) <= 2, "gait, %s: the legs take turns (%d left, %d right)", what, stepsOf[0], stepsOf[1]);
        CHECK(both == 0, "gait, %s: never both legs in the air (%d frames)", what, both);
        CHECK(lost == 0, "gait, %s: what the solver does to a leg reaches the game (%d frames where it was not written back)", what, lost);
        CHECK(worstLegMiss < 3.0f, "gait, %s: the solver's own measure of a missed leg target stays small (worst %.2f)", what, worstLegMiss);
        CHECK(driven > 60 && worstMiss < 3.0f, "gait, %s: the %s is where the gait wants it (worst %.2f off, %d frames)", what, crawl ? "knee" : "foot", worstMiss, driven);
        CHECK(worstSlide < 1.5f, "gait, %s: a planted %s stays on its spot (worst %.2f a frame)", what, crawl ? "knee" : "foot", worstSlide);
        CHECK(worstTurn < 35.0f, "gait, %s: no bone snaps (worst %.1f degrees a frame)", what, worstTurn);
        CHECK(!gait.On(0) && !gait.On(1), "gait, %s: the legs are let go after the stop", what);
        Pose pose        = rig.pose;
        cmd.modelToWorld = mw;
        Solve(rig.sk, pose, cmd, st, fb, dt);
        pose = AsWritten(rig, pose, st);
        float off = 0.0f;
        for (std::int16_t i : rig.sk.order) {
            off = (std::max)(off, Deg(QAngle(pose.r[static_cast<std::size_t>(i)], rig.pose.r[static_cast<std::size_t>(i)])));
        }
        CHECK(off < 0.5f, "gait, %s: the clip's own legs are back after the stop (worst %.2f degrees)", what, off);
    }
}

// The edge of a bed or a table top. A kneeling body backed off it stands down on the floor below, feet flat and clear
// of its side, and kneels again when carried back on. A body that lies on it is carried no further than its hips.
static void TestEdge()
{
    const float dt = 1.0f / 60.0f, top = 30.0f, edge = -40.0f;   // the top ends at y = -40; the floor is 30 below
    BoxWorld world;
    world.boxes.clear();
    world.boxes.push_back({ { -5000, -5000, -top - 50 }, { 5000, 5000, -top } });
    world.boxes.push_back({ { -300, edge, -top }, { 300, 600, 0 } });
    {
        Rig         rig = MakeRig(true);   // on hands and knees, facing +y: backed toward the edge, feet first
        SolverState st;
        Feedback    fb;
        Command     cmd;
        Gait        gait;
        Xf          mw;
        World       w;
        float       roomMin = 1e6f, inSide = 0.0f, floorOff = 0.0f, flat = 1.0f, toes = 1.0f, out = 1e6f;
        bool        downAtEdge = false, downBack = true;
        int         both = 0;
        for (float t = 0.0f; t < 14.0f; t += dt) {
            // back 62 units (hips 22 past the edge), stand 2 seconds, forward 62 units, stand
            const float vy = t > 0.2f && mw.t.y > -62.0f && t < 6.0f ? -15.0f : t > 7.0f && mw.t.y < 0.0f ? 15.0f : 0.0f;
            cmd.modelToWorld = mw;
            Pose pose        = rig.pose;
            Solve(rig.sk, pose, cmd, st, fb, dt);
            pose = AsWritten(rig, pose, st);
            Frame f;
            f.t = mw.t;
            Fk(rig.sk, pose, f, w);
            if (t > 5.5f && t < 6.9f) {   // standing past the edge
                downAtEdge = gait.Down(0) && gait.Down(1) && !gait.Reaching(0) && !gait.Reaching(1);
                for (int s = 0; s < 2; ++s) {
                    const Vec3 knee = w.p[static_cast<std::size_t>(rig.Id(kCalf + s))], foot = w.p[static_cast<std::size_t>(rig.Id(kFoot + s))];
                    const Quat fr   = w.r[static_cast<std::size_t>(rig.Id(kFoot + s))];
                    floorOff        = (std::max)(floorOff, std::fabs(foot.z - (-top + K::kAnkle)));
                    out             = (std::min)(out, edge - foot.y);
                    flat            = (std::min)(flat, QRot(fr, K::kSoleUpLocal).z);
                    toes            = (std::min)(toes, QRot(fr, K::kToeLocal).y);   // the body faces +y
                    if (knee.y > edge && knee.z < 0.0f) {
                        inSide = (std::max)(inSide, (std::min)(knee.y - edge, -knee.z));
                    }
                }
            }
            if (t > 13.5f) {
                downBack = gait.Down(0) || gait.Down(1);
            }
            both += gait.Down(0) && gait.Down(1) && gait.Swinging(0) && gait.Swinging(1) ? 1 : 0;
            Gait::Input in;
            in.feedback   = &fb;
            in.dt         = dt;
            in.velocity   = { 0, vy, 0 };
            in.travelling = vy != 0.0f;
            in.world      = &world;
            in.baseZ      = mw.t.z;
            cmd.leg[0] = cmd.leg[1] = {};
            gait.Update(in, cmd.leg);
            roomMin = (std::min)(roomMin, gait.Room());
            mw.t.y += vy * dt;
        }
        CHECK(roomMin > 1e5f, "edge, kneeling: a body that can stand down is not stopped at the edge (room %.1f)", roomMin);
        CHECK(downAtEdge, "edge, kneeling: both legs stand down once the hips are out over the floor");
        CHECK(floorOff < 1.5f, "edge, kneeling: the feet stand on the floor below (worst %.2f off an ankle's height)", floorOff);
        CHECK(out > 7.0f, "edge, kneeling: the feet stand clear of the side of the top (nearest %.1f out)", out);
        CHECK(inSide < 1.0f, "edge, kneeling: no knee in the side of the top (%.1f deep)", inSide);
        CHECK(flat > 0.95f && toes > 0.9f, "edge, kneeling: the feet are flat, toes the way the body faces (sole up %.2f, toes forward %.2f)", flat, toes);
        CHECK(both == 0, "edge, kneeling: one leg at a time (%d frames with both in the air)", both);
        CHECK(!downBack, "edge, kneeling: back on the top the legs kneel again");
        // too high a top: the floor is out of the leg's reach, the knees stay on the top and the body is stopped
        BoxWorld high;
        high.boxes.clear();
        high.boxes.push_back({ { -5000, -5000, -110 }, { 5000, 5000, -60 } });
        high.boxes.push_back({ { -300, edge, -60 }, { 300, 600, 0 } });
        Gait        gait2;
        SolverState st2;
        Feedback    fb2;
        Command     cmd2;
        Xf          mw2;
        bool        anyDown = false;
        for (float t = 0.0f; t < 6.0f; t += dt) {
            cmd2.modelToWorld = mw2;
            Pose pose         = rig.pose;
            Solve(rig.sk, pose, cmd2, st2, fb2, dt);
            const float step = t > 0.2f ? (std::min)(15.0f * dt, (std::max)(gait2.Room(), 0.0f)) : 0.0f;
            Gait::Input in;
            in.feedback   = &fb2;
            in.dt         = dt;
            in.velocity   = { 0, t > 0.2f ? -15.0f : 0.0f, 0 };
            in.travelling = t > 0.2f;
            in.world      = &high;
            in.baseZ      = 0.0f;
            cmd2.leg[0] = cmd2.leg[1] = {};
            gait2.Update(in, cmd2.leg);
            anyDown = anyDown || gait2.Down(0) || gait2.Down(1);
            mw2.t.y -= step;
        }
        // (the knees are under the hips in this pose, at the body's own y)
        CHECK(!anyDown && mw2.t.y > edge - 1.0f && mw2.t.y < edge + 6.0f, "edge, kneeling: a floor out of reach: no leg stands down and the knees stop at the edge (%.1f from it)", mw2.t.y - edge);
    }
    for (int headFirst = 0; headFirst < 2; ++headFirst) {
        Rig rig = MakeRig(false);
        rig.pose.r[static_cast<std::size_t>(rig.Id(kCOM))] = PitchQ(-90);   // laid on its back, head toward -y
        rig.pose.t[static_cast<std::size_t>(rig.Id(kCOM))] = { 0, 0, 10 };
        BoxWorld bed;
        bed.boxes.clear();
        bed.boxes.push_back({ { -5000, -5000, -top - 50 }, { 5000, 5000, -top } });
        bed.boxes.push_back(headFirst ? Box{ { -300, -120.0f, -top }, { 300, 600, 0 } } : Box{ { -300, -600, -top }, { 300, 120.0f, 0 } });
        const float way = headFirst ? -1.0f : 1.0f, edgeAt = way * 120.0f;
        SolverState st;
        Feedback    fb;
        Command     cmd;
        Gait        gait;
        Xf          mw;
        World       w;
        float       past = -1e6f;
        for (float t = 0.0f; t < 14.0f; t += dt) {
            cmd.modelToWorld = mw;
            Pose pose        = rig.pose;
            Solve(rig.sk, pose, cmd, st, fb, dt);
            pose = AsWritten(rig, pose, st);
            Frame f;
            f.t = mw.t;
            Fk(rig.sk, pose, f, w);
            for (int b : { kPelvis, kUpperArm, kUpperArmR, kHead }) {
                past = (std::max)(past, (w.p[static_cast<std::size_t>(rig.Id(b))].y - edgeAt) * way);
            }
            const float step = t > 0.2f ? (std::min)(15.0f * dt, (std::max)(gait.Room(), 0.0f)) : 0.0f;
            Gait::Input in;
            in.feedback   = &fb;
            in.dt         = dt;
            in.velocity   = { 0, t > 0.2f ? way * 15.0f : 0.0f, 0 };
            in.travelling = t > 0.2f;
            in.world      = &bed;
            in.baseZ      = 0.0f;
            cmd.leg[0] = cmd.leg[1] = {};
            gait.Update(in, cmd.leg);
            mw.t.y += way * step;
        }
        CHECK(gait.Rests(), "edge, lying: the body rests on the top");
        if (!headFirst) {
            // Let down beside the top it lay on: hips 10 units out past the edge, the trunk still over the top. Level
            // with the top the back need not rise much; 20 units down it must, to pass over the corner, and the
            // hips may go no further down than the back, as it is, clears.
            BoxWorld side;
            side.boxes.clear();
            side.boxes.push_back({ { -5000, -5000, -top - 50 }, { 5000, 5000, -top } });
            side.boxes.push_back({ { -300, -600, -top }, { 300, 0.0f, 0 } });   // the top ends at y = 0; the head is toward -y
            float asked[3] = { 0, 0, 0 }, drop[3] = { 0, 0, 0 };
            for (int low = 0; low < 3; ++low) {   // (the third: hips at the edge, a unit and a half past it, level with the top)
                SolverState st2;
                Feedback    fb2;
                Command     cmd2;
                BackRest    rest;
                Xf          at;
                at.t = { 0, low == 2 ? 1.5f : 10.0f, low == 1 ? -20.0f : 0.0f };
                for (int f = 0; f < 3; ++f) {   // (the clip's own pose: the back has not risen yet)
                    cmd2              = {};
                    cmd2.modelToWorld = at;
                    cmd2.hasFloor     = true;
                    cmd2.floorZ       = at.t.z;
                    Pose pose         = rig.pose;
                    Solve(rig.sk, pose, cmd2, st2, fb2, dt);
                    Command next;
                    rest.Update({ &fb2, dt, &side, nullptr, 0 }, next);
                    asked[low] = rest.Asked();
                    drop[low]  = rest.Drop();
                }
            }
            CHECK(asked[1] > asked[0] + 20.0f && asked[1] > 45.0f, "corner: the lower the hips beside the top, the more the back is asked to rise (%.0f level, %.0f twenty down)", asked[0], asked[1]);
            CHECK(drop[0] > 0.5f && drop[0] < 20.0f && drop[1] < 0.5f, "corner: the hips go down no faster than the back clears the corner (may drop %.1f level; %.1f twenty down with the back flat)", drop[0], drop[1]);
            CHECK(asked[2] < 0.5f, "corner: a body that lies on the top with its hips at the edge is asked nothing (%.0f degrees)", asked[2]);
        }
        CHECK(past < 0.5f && past > -8.0f, "edge, lying, %s first: carried to the edge and no further (%s %.1f %s it)", headFirst ? "head" : "feet", headFirst ? "head or shoulders" : "hips", std::fabs(past),
            past > 0.0f ? "past" : "inside");
    }
}

// What joins two bodies is never moved: found by distance over a loop that goes in and out, and held by the solver.
static void TestJoins()
{
    // two bodies, hips to hips for a moment, then apart
    JoinWatch  a, b;
    JoinPoints pa, pb;
    pa.pelvis = { 0, 0, 40 };
    pa.head   = { 0, 0, 100 };
    pa.hipFront  = { 0, 7, 34 };
    pa.face  = { 0, 8, 101 };
    pb        = pa;
    const auto shift = [&](float y, float z) {
        pb.pelvis = { 0, y, 40 + z };
        pb.head   = { 0, y, 100 + z };
        pb.hipFront  = { 0, y - 7, 34 + z };
        pb.face  = { 0, y - 8, 101 + z };
    };
    shift(60.0f, 0.0f);
    a.Update(pa, &pb, 1, 0.1f);
    CHECK(!a.Get().Any(), "joins: bodies 60 apart are not joined");
    shift(12.0f, 0.0f);
    pb.head.z  += 30.0f;   // the taller of the two: faces apart
    pb.face.z += 30.0f;
    a.Update(pa, &pb, 1, 0.1f);
    b.Update(pb, &pa, 1, 0.1f);
    CHECK(a.Get().hips && b.Get().hips && !a.Get().head && !b.Get().head, "joins: hips 12 apart are joined, heads are not");
    shift(60.0f, 0.0f);
    for (float t = 0.0f; t < JoinWatch::kLatch - 0.2f; t += 0.1f) {
        a.Update(pa, &pb, 1, 0.1f);
    }
    CHECK(a.Get().hips, "joins: a loop that draws apart keeps its join for a while");
    for (float t = 0.0f; t < 0.5f; t += 0.1f) {
        a.Update(pa, &pb, 1, 0.1f);
    }
    CHECK(!a.Get().hips, "joins: bodies that stay apart are free again");
    // b is lower than a, its head at a's hips
    a.Reset();
    b.Reset();
    pb.pelvis = { 0, 40, 20 };
    pb.hipFront  = { 0, 33, 16 };
    pb.head   = { 0, 20, 34 };
    pb.face  = { 0, 12, 35 };
    a.Update(pa, &pb, 1, 0.1f);
    b.Update(pb, &pa, 1, 0.1f);
    CHECK(a.Get().hips && !a.Get().head && b.Get().head && !b.Get().hips, "joins: a head at the hips joins that head to those hips (a: hips %d head %d, b: hips %d head %d)",
        a.Get().hips, a.Get().head, b.Get().hips, b.Get().head);
    a.Report(JoinPart::kHandR);
    CHECK(a.Get().hand[1] && !a.Get().hand[0], "joins: a reported hand");

    // the solver: a lean with the hips joined leaves the pelvis as the clip has it and still brings the shoulders down
    for (int joined = 0; joined < 2; ++joined) {
        Rig         rig = MakeRig(false);
        SolverState st;
        Feedback    fb;
        Command     cmd;
        Pose        pose = rig.pose;
        Solve(rig.sk, pose, cmd, st, fb, 1.0f / 30.0f);
        cmd.active       = true;
        cmd.limits       = { fb.posture.raiseRoom, fb.posture.foldRoom, fb.posture.spineFlex };
        cmd.shoulderGoal = true;
        cmd.shoulderZ    = fb.posture.shoulders - 15.0f;
        cmd.tableSeq     = 1;
        Joins joins;
        joins.hips = joined != 0;
        Hold(cmd, joins);
        for (int f = 0; f < 90; ++f) {
            pose = rig.pose;
            Solve(rig.sk, pose, cmd, st, fb, 1.0f / 30.0f);
        }
        pose = AsWritten(rig, pose, st);
        const auto  pelvis = static_cast<std::size_t>(rig.Id(kPelvis));
        const float turned = Deg(QAngle(pose.r[pelvis], rig.pose.r[pelvis]));
        const float got    = (fb.shoulder[0].z + fb.shoulder[1].z) * 0.5f;
        CHECK(joined ? turned < 0.05f : turned > 2.0f, "joins: pelvis turned %.2f degrees with the hips %s", turned, joined ? "joined" : "free");
        CHECK(std::fabs(got - cmd.shoulderZ) < 1.5f, "joins: shoulders at %.1f, asked %.1f, hips %s", got, cmd.shoulderZ, joined ? "joined" : "free");
        World wClip, wNow;
        Fk(rig.sk, rig.pose, Frame{}, wClip);
        Fk(rig.sk, pose, Frame{}, wNow);
        for (int bone : { kThigh, kThighR, kCalf, kCalfR, kFoot, kFootR }) {
            const float d = Len(wNow.p[static_cast<std::size_t>(rig.Id(bone))] - wClip.p[static_cast<std::size_t>(rig.Id(bone))]);
            CHECK(d < 0.5f, "joins: %s moved %.2f with the hips %s", BoneName(bone).c_str(), d, joined ? "joined" : "free");
        }
        // a joined head: the trunk is the clip's whatever was asked
        Joins head;
        head.head = true;
        Hold(cmd, head);
        for (int f = 0; f < 90; ++f) {
            pose = rig.pose;
            Solve(rig.sk, pose, cmd, st, fb, 1.0f / 30.0f);
        }
        pose = AsWritten(rig, pose, st);
        Fk(rig.sk, pose, Frame{}, wNow);
        const float moved = Len(wNow.p[static_cast<std::size_t>(rig.Id(kHead))] - wClip.p[static_cast<std::size_t>(rig.Id(kHead))]);
        CHECK(moved < 0.3f, "joins: a joined head moved %.2f", moved);
    }
}

// The hips moved from the clip's place (a low kneel risen to walk): the whole body goes, eased, and comes back.
static void TestShift()
{
    Rig         rig = MakeRig(true);
    SolverState st;
    Feedback    fb;
    Command     cmd;
    World       wClip, wNow;
    Fk(rig.sk, rig.pose, Frame{}, wClip);
    Pose pose = rig.pose;
    Solve(rig.sk, pose, cmd, st, fb, 1.0f / 60.0f);
    CHECK(!WritesShift(st) && !Writes(st), "shift: nothing asked, nothing written");
    cmd.shift = { 0.0f, 3.0f, 9.0f };
    float fastest = 0.0f, lastZ = 0.0f;
    for (int f = 0; f < 60; ++f) {
        pose = rig.pose;
        Solve(rig.sk, pose, cmd, st, fb, 1.0f / 60.0f);
        fastest = (std::max)(fastest, std::fabs(fb.shift.z - lastZ) * 60.0f);
        lastZ   = fb.shift.z;
    }
    pose = AsWritten(rig, pose, st);
    Fk(rig.sk, pose, Frame{}, wNow);
    for (int b : { kPelvis, kHead, kHand, kFoot }) {
        const Vec3 d = wNow.p[static_cast<std::size_t>(rig.Id(b))] - wClip.p[static_cast<std::size_t>(rig.Id(b))];
        CHECK(std::fabs(d.z - 9.0f) < 0.05f && std::fabs(std::sqrt(d.x * d.x + d.y * d.y) - 3.0f) < 0.05f, "shift: %s went along (%.2f %.2f %.2f)", BoneName(b).c_str(), d.x, d.y, d.z);
    }
    CHECK(WritesShift(st) && fastest < 31.0f, "shift: eased in (fastest %.1f units a second)", fastest);
    for (int b = 0; b < kBoneCount; ++b) {
        const int i = rig.sk.id[static_cast<std::size_t>(b)];
        if (i >= 0) {
            CHECK(QAngle(pose.r[static_cast<std::size_t>(i)], rig.pose.r[static_cast<std::size_t>(i)]) < 2e-3f, "shift: no bone is turned by it (%s)", BoneName(b).c_str());
        }
    }
    cmd.shift = {};
    for (int f = 0; f < 60; ++f) {
        pose = rig.pose;
        Solve(rig.sk, pose, cmd, st, fb, 1.0f / 60.0f);
    }
    CHECK(!WritesShift(st) && !Writes(st), "shift: back at the clip's place, nothing is written");
}

// A hand that lets go eases back to the clip from where it was: it does not leap anywhere on the way.
static void TestLetGo()
{
    Rig         rig = MakeRig(false);
    SolverState st;
    Feedback    fb;
    Command     cmd;
    Pose        pose = rig.pose;
    Solve(rig.sk, pose, cmd, st, fb, 1.0f / 60.0f);
    cmd.active = true;
    cmd.limits = { fb.posture.raiseRoom, fb.posture.foldRoom, fb.posture.spineFlex };
    for (int s = 0; s < 2; ++s) {
        cmd.hand[s].drive  = true;
        cmd.hand[s].target = fb.body.ToWorld(fb.clipShoulder[s] + Vec3{ 0, 34, 6 });
    }
    World w;
    Vec3  last[2];
    float farthest = 0.0f, reached = 0.0f;
    for (int f = 0; f < 150; ++f) {
        if (f == 90) {
            reached = Len(fb.body.ToBody(cmd.hand[0].target) - fb.hand[0]);
            cmd     = {};   // let go: the command says nothing of where the hands were
        }
        pose = rig.pose;
        Solve(rig.sk, pose, cmd, st, fb, 1.0f / 60.0f);
        Fk(rig.sk, AsWritten(rig, pose, st), Frame{}, w);
        for (int s = 0; s < 2; ++s) {
            const Vec3 hand = w.p[static_cast<std::size_t>(rig.Id(kHand + s))];
            if (f >= 90) {   // from the very frame it lets go
                farthest = (std::max)(farthest, Len(hand - last[s]));
            }
            last[s] = hand;
        }
    }
    CHECK(reached < 1.5f, "let go: the hand was on its spot first (%.2f away)", reached);
    CHECK(farthest < 7.0f, "let go: the farthest a hand went in one frame is %.1f units", farthest);
    World wClip;
    Fk(rig.sk, rig.pose, Frame{}, wClip);
    CHECK(Len(last[0] - wClip.p[static_cast<std::size_t>(rig.Id(kHand))]) < 0.5f && !Writes(st), "let go: the clip's own arm is back and nothing is written");

    // the next pose: kept when it is of the same kind and the held spots stay in reach
    PoseSummary next;
    Xf          mw;
    next.Add(fb, mw);
    const bool  held[2] = { true, true };
    const Vec3  near[2] = { fb.body.ToWorld(fb.clipShoulder[0] + Vec3{ 0, 30, 0 }), fb.body.ToWorld(fb.clipShoulder[1] + Vec3{ 0, 30, 0 }) };
    const Vec3  far[2]  = { near[0] + Vec3{ 0, 60, 0 }, near[1] };
    CHECK(KeepsHold(next, mw, fb.posture.kind, held, near, fb.armLength), "next pose: same kind, spots in reach: the hold is kept");
    CHECK(!KeepsHold(next, mw, fb.posture.kind, held, far, fb.armLength), "next pose: a spot out of reach: let go");
    CHECK(!KeepsHold(next, mw, PostureKind::kCrawl, held, near, fb.armLength), "next pose: another kind of posture: let go");
    const bool none[2] = { false, false };
    CHECK(!KeepsHold(next, mw, fb.posture.kind, none, near, fb.armLength), "next pose: nothing held, nothing to keep");
}

// A new stage fitted to the wall the scene stands at: nobody inside it, the first body still the one at it.
static void TestStageFit()
{
    const Vec3 wall{ 0, 0, 0 }, out{ 0, -1, 0 };   // the wall's face is the plane y = 0, the room is at y < 0
    const auto body = [](float y) {
        BodySummary b;
        b.count = 1;
        for (int i = 0; i < BodySummary::kPoints; ++i) {
            b.point[0][i] = { static_cast<float>(i % 3) * 6.0f - 6.0f, y, 30.0f + 8.0f * static_cast<float>(i) };
        }
        return b;
    };
    const auto clear = [&](const BodySummary* bodies, const Xf* at, int n, const StageFit& fit) {
        float least = 1e9f;
        for (int b = 0; b < n; ++b) {
            for (int i = 0; i < BodySummary::kPoints; ++i) {
                least = (std::min)(least, Dot(fit.Apply(bodies[b].point[0][i] + at[b].t) - wall, out) - BodySummary::kRadius[i]);
            }
        }
        return least;
    };
    const Xf at[2]{};
    {   // the partner stands in the wall, the first body is out in the room: a half turn and a step
        const BodySummary bodies[2] = { body(-40.0f), body(6.0f) };
        const StageFit    fit = FitToWall(bodies, at, 2, wall, out);
        CHECK(fit.turn && fit.firstAtWall && fit.deepest > 10.0f, "stage fit: the two the wrong way round are turned (turn %d, first at the wall %d, was %.1f inside)",
            fit.turn, fit.firstAtWall, fit.deepest);
        CHECK(std::fabs(clear(bodies, at, 2, fit)) < 0.05f, "stage fit: after it the nearest body rests on the wall (%.2f)", clear(bodies, at, 2, fit));
        CHECK(Dot(fit.Apply(bodies[0].point[0][0]) - wall, out) < Dot(fit.Apply(bodies[1].point[0][0]) - wall, out), "stage fit: the first body is the nearer one");
    }
    {   // the first body already at the wall, a little way off: no turn, a step toward it
        const BodySummary bodies[2] = { body(-22.0f), body(-50.0f) };
        const StageFit    fit = FitToWall(bodies, at, 2, wall, out);
        CHECK(!fit.turn && fit.firstAtWall && fit.deepest == 0.0f && Dot(fit.shift, out) < -5.0f, "stage fit: already the right way round: brought to the wall (turn %d, step %.1f)",
            fit.turn, Dot(fit.shift, out));
        CHECK(std::fabs(clear(bodies, at, 2, fit)) < 0.05f, "stage fit: ... and resting on it (%.2f)", clear(bodies, at, 2, fit));
    }
    {   // far from any wall: not dragged across the room
        const BodySummary bodies[1] = { body(-200.0f) };
        const StageFit    fit = FitToWall(bodies, at, 1, wall, out);
        CHECK(!fit.turn && std::fabs(Dot(fit.shift, out) + 40.0f) < 0.05f, "stage fit: no more than 40 units toward a wall (%.1f)", Dot(fit.shift, out));
    }
}

// A body on its back with a wall behind its head sits up against it; its hips stay, and are not turned when joined.
static void TestBackRest()
{
    for (int mode = 0; mode < 3; ++mode) {   // a wall in reach; the same with the hips joined; a wall out of reach
        Rig rig = MakeRig(false);
        rig.pose.r[static_cast<std::size_t>(rig.Id(kCOM))] = PitchQ(-90);   // laid on its back, head toward -y
        rig.pose.t[static_cast<std::size_t>(rig.Id(kCOM))] = { 0, 0, 10 };
        BoxWorld world;
        const float face = mode == 2 ? -200.0f : -40.0f;
        world.boxes.push_back({ { -300, face - 60.0f, 0 }, { 300, face, 200 } });
        SolverState st;
        Feedback    fb;
        Command     cmd;
        BackRest    rest;
        Joins       joins;
        joins.hips = mode == 1;
        World wClip, wNow;
        Fk(rig.sk, rig.pose, Frame{}, wClip);
        Pose pose = rig.pose;
        for (int f = 0; f < 240; ++f) {
            pose = rig.pose;
            Solve(rig.sk, pose, cmd, st, fb, 1.0f / 60.0f);
            Command next;
            next.hasFloor = true;
            rest.Update({ &fb, 1.0f / 60.0f, &world, nullptr, 0 }, next);
            Hold(next, joins);
            cmd = next;
        }
        pose = AsWritten(rig, pose, st);
        Fk(rig.sk, pose, Frame{}, wNow);
        const auto  sh = static_cast<std::size_t>(rig.Id(kUpperArm)), hd = static_cast<std::size_t>(rig.Id(kHead)), pv = static_cast<std::size_t>(rig.Id(kPelvis));
        const float rose = wNow.p[sh].z - wClip.p[sh].z;
        const char* what = mode == 0 ? "wall in reach" : mode == 1 ? "wall in reach, hips joined" : "wall out of reach";
        if (mode == 2) {
            CHECK(!rest.On() && std::fabs(rose) < 0.1f && !Writes(st), "back rest, %s: nothing is done (shoulders rose %.1f)", what, rose);
            continue;
        }
        CHECK(rest.On() && rose > 12.0f, "back rest, %s: the shoulders rise (%.1f units; %.0f degrees asked)", what, rose, rest.Raise());
        CHECK(wNow.p[hd].y - 8.0f > face - 1.5f && wNow.p[sh].y - 7.0f > face - 1.5f, "back rest, %s: neither head nor back is in the wall (head %.1f, back %.1f from it)", what,
            wNow.p[hd].y - 8.0f - face, wNow.p[sh].y - 7.0f - face);
        CHECK(Len(wNow.p[pv] - wClip.p[pv]) < 0.05f, "back rest, %s: the hips stay where they are", what);
        const float turned = Deg(QAngle(pose.r[pv], rig.pose.r[pv]));
        CHECK(mode == 1 ? turned < 0.05f : true, "back rest, %s: joined hips are not turned (%.2f degrees)", what, turned);
        for (int b : { kCalf, kCalfR, kFoot, kFootR }) {
            const float d = Len(wNow.p[static_cast<std::size_t>(rig.Id(b))] - wClip.p[static_cast<std::size_t>(rig.Id(b))]);
            CHECK(d < 0.6f, "back rest, %s: %s moved %.2f", what, BoneName(b).c_str(), d);
        }
        if (mode == 0) {
            // the face not found for a fifth of a second (rays between bars): still leant on; for longer: let go
            BoxWorld bare;
            bool     kept = true;
            for (int f = 0; f < 12; ++f) {
                Command c;
                rest.Update({ &fb, 1.0f / 60.0f, &bare, nullptr, 0 }, c);
                kept = kept && rest.On() && c.raiseGoal;
            }
            for (int f = 0; f < 30; ++f) {
                Command c;
                rest.Update({ &fb, 1.0f / 60.0f, &bare, nullptr, 0 }, c);
            }
            CHECK(kept && !rest.On(), "back rest: a face lost for 0.2 s is still leant on (%d), one lost for 0.7 s is not (%d)", kept ? 1 : 0, rest.On() ? 0 : 1);
            // a partner leaning over the chest: free, it is asked to rise and the raise is whole; not free, the raise is held back
            const Vec3 hips = fb.body.ToWorld(fb.clipPelvis);
            BackRest::Partner over{ hips + Vec3{ 0, 4, 12 }, hips + Vec3{ 0, -22, 30 }, hips + Vec3{ 0, -34, 36 }, true, false, false, {}, {}, {} };
            BackRest          a, b;
            Command           c1, c2;
            a.Update({ &fb, 1.0f / 60.0f, &world, &over, 1 }, c1);
            CHECK(!a.On() && a.YieldOf(0).raise == 0.0f && c1.raise == 0.0f, "back rest: a face seen for one frame is not leant on, and nothing is asked of a partner for it");
            for (int f = 0; f < 20; ++f) {   // a face is leant on once it has been there a quarter of a second
                c1 = {};
                a.Update({ &fb, 1.0f / 60.0f, &world, &over, 1 }, c1);
            }
            over.free = false;
            for (int f = 0; f < 21; ++f) {
                c2 = {};
                b.Update({ &fb, 1.0f / 60.0f, &world, &over, 1 }, c2);
            }
            CHECK(a.On() && !a.Held() && a.YieldOf(0).raise > 3.0f && Len(a.YieldOf(0).shift) < 0.1f, "back rest: a partner leaning over is asked to rise (%.0f degrees; own raise %.0f)",
                a.YieldOf(0).raise, a.Raise());
            CHECK(b.Held() && b.Raise() < a.Raise() - 3.0f && b.YieldOf(0).raise == 0.0f, "back rest: a partner that may not move holds the raise back (%.0f against %.0f)", b.Raise(),
                a.Raise());
            // one sitting too far up, hips free: moved down toward the lap
            BackRest::Partner above{ hips + Vec3{ 0, -20, 12 }, hips + Vec3{ 0, -20, 40 }, hips + Vec3{ 0, -20, 52 }, true, true, false, {}, {}, {} };
            BackRest          c;
            Command           c3;
            for (int f = 0; f < 21; ++f) {
                c3 = {};
                c.Update({ &fb, 1.0f / 60.0f, &world, &above, 1 }, c3);
            }
            CHECK(c.On() && !c.Held() && c.YieldOf(0).shift.y > 3.0f, "back rest: a partner sitting too far up is moved toward the lap (%.0f units)", c.YieldOf(0).shift.y);
            Command  pc;
            Feedback pf = fb;
            BackRest::GiveWay(c.YieldOf(0), pf, pc);
            CHECK(pc.active && Len(pc.shift) > 3.0f, "back rest: giving way reaches the partner's command");
            // a body whose own head or hand is joined asks nothing of anyone, and still says how near it may come
            BackRest e;
            Command  c5;
            over.free = true;
            e.Update({ &fb, 1.0f / 60.0f, &world, &over, 1, true }, c5);
            CHECK(!e.On() && !c5.raiseGoal && e.YieldOf(0).raise == 0.0f && e.Room() < 1e5f, "back rest: a held trunk is not raised and asks nothing (room %.0f)", e.Room());
            // the back follows the partner up: while the partner is still where its clip has it the raise waits short of
            // it; once it is out of the way the raise is whole
            BackRest::Partner slow{ hips + Vec3{ 0, 4, 12 }, hips + Vec3{ 0, -22, 30 }, hips + Vec3{ 0, -34, 36 }, true, false, true, {}, {}, {} };
            slow.nowHips  = slow.hips;
            slow.nowChest = slow.chest;
            slow.nowHead  = slow.head;
            BackRest d;
            for (int i = 0; i < 30; ++i) {
                Command c4;
                d.Update({ &fb, 1.0f / 60.0f, &world, &slow, 1 }, c4);
            }
            CHECK(d.Waits() && d.Raise() < a.Raise() - 3.0f && d.YieldOf(0).raise > 3.0f, "back rest: the back waits for a partner that has not moved yet (%.0f of %.0f degrees)", d.Raise(), a.Raise());
            const float waited = d.Raise();
            slow.nowChest = slow.chest + Vec3{ 0, 40, 20 };
            slow.nowHead  = slow.head + Vec3{ 0, 40, 20 };
            for (int i = 0; i < 180; ++i) {
                Command c4;
                d.Update({ &fb, 1.0f / 60.0f, &world, &slow, 1 }, c4);
            }
            CHECK(!d.Waits() && d.Raise() > a.Raise() - 1.0f && d.Raise() > waited + 3.0f, "back rest: and follows it up once it is out of the way (%.0f of %.0f degrees)", d.Raise(), a.Raise());
        }
    }
    // A body lying face down has no move to make at a face its head is carried to, but says how near it may come;
    // one that stands says nothing.
    for (int lying = 0; lying < 2; ++lying) {
        Rig rig = MakeRig(false);
        if (lying) {
            rig.pose.r[static_cast<std::size_t>(rig.Id(kCOM))] = PitchQ(90);   // face down, head toward +y
            rig.pose.t[static_cast<std::size_t>(rig.Id(kCOM))] = { 0, 0, 10 };
        }
        BoxWorld world;
        world.boxes.push_back({ { -300, 80.0f, 0 }, { 300, 140.0f, 200 } });
        SolverState st;
        Feedback    fb;
        Command     cmd, next;
        BackRest    rest;
        for (int f = 0; f < 3; ++f) {
            Pose pose = rig.pose;
            Solve(rig.sk, pose, cmd, st, fb, 1.0f / 60.0f);
            next = {};
            rest.Update({ &fb, 1.0f / 60.0f, &world, nullptr, 0 }, next);
        }
        if (lying) {
            CHECK(!rest.On() && !next.raiseGoal && rest.Room() > 10.0f && rest.Room() < 40.0f && rest.Toward().y > 0.99f,
                "back rest: a body face down is not raised, and its head may be carried %.0f units nearer the face", rest.Room());
        } else {
            CHECK(!rest.On() && rest.Room() > 1e5f, "back rest: a standing body says nothing of a wall ahead (room %.0f)", rest.Room());
        }
    }
}

// A clip may turn the body on its root bone: the body frame goes by the way the hips face, so a back asked to rise
// rises whichever way the body lies on its root.
static void TestFacing()
{
    float plain = 0.0f;
    for (const float yaw : { 0.0f, 180.0f, 90.0f, -90.0f, 10.0f }) {
        Rig rig = MakeRig(false);
        rig.pose.r[static_cast<std::size_t>(rig.Id(kCOM))] = QMul(YawQ(yaw), PitchQ(-90));   // on its back, turned on the root
        rig.pose.t[static_cast<std::size_t>(rig.Id(kCOM))] = { 0, 0, 10 };
        const Vec3 head = QRot(YawQ(yaw), Vec3{ 0, -1, 0 }), feet = head * -1.0f;
        BoxWorld   world;
        Box        wall{ { -300, -300, 0 }, { 300, 300, 200 } };   // its face 40 units behind the head
        if (std::fabs(head.y) > 0.5f) {
            (head.y < 0.0f ? wall.hi.y : wall.lo.y) = head.y * 40.0f;
            (head.y < 0.0f ? wall.lo.y : wall.hi.y) = head.y * 100.0f;
        } else {
            (head.x < 0.0f ? wall.hi.x : wall.lo.x) = head.x * 40.0f;
            (head.x < 0.0f ? wall.lo.x : wall.hi.x) = head.x * 100.0f;
        }
        world.boxes.push_back(wall);
        SolverState st;
        Feedback    fb;
        Command     cmd;
        BackRest    rest;
        World       wClip, wNow;
        Fk(rig.sk, rig.pose, Frame{}, wClip);
        Pose pose = rig.pose;
        for (int f = 0; f < 240; ++f) {
            pose = rig.pose;
            Solve(rig.sk, pose, cmd, st, fb, 1.0f / 60.0f);
            Command next;
            next.hasFloor = true;
            rest.Update({ &fb, 1.0f / 60.0f, &world, nullptr, 0 }, next);
            cmd = next;
        }
        pose = AsWritten(rig, pose, st);
        Fk(rig.sk, pose, Frame{}, wNow);
        const auto  sh = static_cast<std::size_t>(rig.Id(kUpperArm));
        const float rose = wNow.p[sh].z - wClip.p[sh].z;
        if (yaw == 10.0f) {
            CHECK(fb.body.forward.y > 0.999f, "facing: a body turned 10 degrees on its root keeps the root's forward (%.3f %.3f)", fb.body.forward.x, fb.body.forward.y);
            continue;
        }
        CHECK(Dot(fb.body.forward, feet) > 0.99f, "facing, turned %.0f on the root: the body frame faces the way the hips do (%.2f %.2f)", yaw, fb.body.forward.x, fb.body.forward.y);
        CHECK(rest.On() && rose > 12.0f, "facing, turned %.0f on the root: a back asked to rise rises (%.1f units; %.0f degrees asked)", yaw, rose, rest.Raise());
        if (yaw == 0.0f) {
            plain = rose;
        } else {
            CHECK(std::fabs(rose - plain) < 1.5f, "facing, turned %.0f on the root: as far as the body that is not turned (%.1f, %.1f)", yaw, rose, plain);
        }
    }
    // an actor on its own (the driver says so) keeps the root bone's forward whatever its hips do, and gets the
    // hips' again as soon as it is told to
    Rig rig = MakeRig(false);
    rig.pose.r[static_cast<std::size_t>(rig.Id(kCOM))] = YawQ(180);
    SolverState st;
    Feedback    fb;
    Command     cmd;
    cmd.faceHips = false;
    for (int f = 0; f < 30; ++f) {
        Pose pose = rig.pose;
        Solve(rig.sk, pose, cmd, st, fb, 1.0f / 60.0f);
    }
    CHECK(fb.body.forward.y > 0.999f, "facing: told to go by the root, a body turned on it keeps the root's forward (%.2f)", fb.body.forward.y);
    cmd.faceHips = true;
    Pose pose = rig.pose;
    Solve(rig.sk, pose, cmd, st, fb, 1.0f / 60.0f);
    CHECK(fb.body.forward.y < -0.999f, "facing: told to go by the hips, it faces the way they do at once (%.2f)", fb.body.forward.y);
}

// A body lying with its hips already out past the side of what it lies on (a new stage laid it so, or it was carried
// there before anything held it): carried on the same way it is held, however far out the hips are. Not on ground that
// only slopes away under it.
static void TestOffTheEdge()
{
    for (int kind = 0; kind < 3; ++kind) {   // hips 20 past a bed's side; 40 past it; on a slope
        Rig rig = MakeRig(false);
        rig.pose.r[static_cast<std::size_t>(rig.Id(kCOM))] = PitchQ(-90);
        rig.pose.t[static_cast<std::size_t>(rig.Id(kCOM))] = { 0, 0, 10 };
        BoxWorld world;
        world.boxes.clear();
        world.boxes.push_back({ { -5000, -5000, -90 }, { 5000, 5000, -40 } });
        if (kind < 2) {
            world.boxes.push_back({ { -300, -300, -40 }, { 300, kind == 0 ? -20.0f : -40.0f, 0 } });   // the head is toward -y
        } else {
            for (float y = -100.0f; y < 100.0f; y += 2.0f) {   // the ground falls 0.3 for each unit toward +y, level with the body 60 units back
                world.boxes.push_back({ { -300, y, -90 }, { 300, y + 2.0f, -0.3f * (y + 60.0f) } });
            }
        }
        SolverState st;
        Feedback    fb;
        Command     cmd;
        Gait        gait;
        float       least = 1e6f;
        // (the body is not moved here; on the slope only the first looks count, before the room that the shoulders
        // have to where the ground has fallen 10 units is used up by a travel that does not happen)
        for (float t = 0.0f; t < (kind < 2 ? 1.0f : 0.3f); t += 1.0f / 60.0f) {
            Pose pose = rig.pose;
            Solve(rig.sk, pose, cmd, st, fb, 1.0f / 60.0f);
            Gait::Input in;
            in.feedback   = &fb;
            in.dt         = 1.0f / 60.0f;
            in.velocity   = { 0, t > 0.2f ? 10.0f : 0.0f, 0 };
            in.travelling = t > 0.2f;
            in.world      = &world;
            Command next;
            gait.Update(in, next.leg);
            cmd   = next;
            least = (std::min)(least, gait.Room());
        }
        const float hipsY = fb.body.ToWorld(fb.clipPelvis).y;
        if (kind < 2) {
            CHECK(gait.Rests() && least < 0.5f && std::string(gait.RoomOf()) == "its hips",
                "off the edge: hips %.0f units past the side of what the body lies on, carried on that way: held (room %.1f, by %s)", hipsY - (kind == 0 ? -20.0f : -40.0f), least, gait.RoomOf());
        } else {
            CHECK(gait.Rests() && least > 0.5f && std::string(gait.RoomOf()) != "its hips",
                "off the edge: hips over ground that slopes away, level with the body 60 units back, are not taken for hips past an edge (room %.1f, by %s)", least, gait.RoomOf());
        }
    }
}

// Hands on a wall, and the body carried off it: straight back, sideways and between the two, at a walk and at a run.
// The mover is scene mode's: it goes where it is asked at the speed it is asked, no further than the rooms it is
// offered allow. What is measured is what is seen: how long the arm gets, how far the hand is dragged off its spot,
// how long the scene is held, and the way the hand takes back to where the clip has it once it has let go.
struct CarryResult
{
    bool        planted = false, letGo = false, byAsk = false;
    float       ext = 0.0f, offSpot = 0.0f, held = 0.0f, letGoAt = 0.0f, letGoDist = 0.0f, fade = 0.0f, went = 0.0f, wayBack = 0.0f;
    std::string states;
};
static CarryResult CarryOff(bool a_hold, Vec3 a_dir, float a_speed, bool a_bars = false)
{
    Rig      rig = MakeRig(false);
    BoxWorld world;
    if (a_bars) {   // a pair of bars before the body, one for each hand
        for (int k = -4; k <= 4; ++k) {
            world.boxes.push_back({ { 11.0f + 22.0f * static_cast<float>(k) - 2, 148, 0 }, { 11.0f + 22.0f * static_cast<float>(k) + 2, 152, 200 } });
        }
    } else {
        world.boxes.push_back({ { -200, 150, 0 }, { 200, 170, 300 } });
    }
    BrainParams params;
#ifndef PFA_OLD_CORE
    params.holdOn = a_hold;
#else
    (void)a_hold;
#endif
    SolverState st;
    Feedback    fb;
    Command     cmd;
    Brain       brain;
    Env         env;
    Xf          mw;
    World       wNow;
    CarryResult out;
    const float dt = 1.0f / 30.0f, from = 6.0f;
    float       lookTimer = 0.0f;
    Vec3        spot[2], start, left[2], prev[2];
    float       path[2] = { 0, 0 }, direct[2] = { 0, 0 };
    bool        haveSpot[2] = { false, false };
    a_dir = Norm(a_dir);
    for (float t = 0.0f; t < from + 4.0f; t += dt) {
        cmd.modelToWorld = mw;
        Pose pose        = rig.pose;
        Solve(rig.sk, pose, cmd, st, fb, dt);
        pose = AsWritten(rig, pose, st);
        Fk(rig.sk, pose, Frame{}, wNow);
        const bool  carried = t >= from;
        const State state   = brain.GetState();
        const bool  on      = state == State::kReach || state == State::kPress || state == State::kHold;
        if (!carried) {
            start = mw.t;
            Vec3 a, b;
            out.planted = brain.Planted(0, a) && brain.Planted(1, b);
        } else {
            for (int s = 0; s < 2; ++s) {
                const Vec3  sh = wNow.p[static_cast<std::size_t>(rig.Id(kUpperArm + s))] + mw.t, hd = wNow.p[static_cast<std::size_t>(rig.Id(kHand + s))] + mw.t;
                const float ext = Len(hd - sh) / fb.armLength[s];
                Vec3        plant;
                if (brain.Planted(s, plant)) {
                    spot[s]     = plant;
                    haveSpot[s] = true;
                    if (st.armWeight[s] > 0.999f) {
                        out.offSpot = (std::max)(out.offSpot, Len(hd - plant));
                    }
                }
                if (on && haveSpot[s] && st.armWeight[s] > 0.999f) {   // while it holds on (the clip's own arm hangs straight)
                    out.ext = (std::max)(out.ext, ext);
                }
                // on the body, the way the hand takes back to where the clip has it once it has let go: its length,
                // against the straight line between the two ends
                const Vec3 onBody = wNow.p[static_cast<std::size_t>(rig.Id(kHand + s))];
                if (on) {
                    left[s] = onBody;
                } else if (haveSpot[s] && (st.armWeight[s] > 0.0f || path[s] > 0.0f) && direct[s] == 0.0f) {
                    path[s] += Len(onBody - prev[s]);
                    if (st.armWeight[s] <= 0.0f) {
                        direct[s] = (std::max)(Len(onBody - left[s]), 1e-3f);
                    }
                }
                prev[s] = onBody;
            }
            if (out.letGo && (st.armWeight[0] > 0.0f || st.armWeight[1] > 0.0f)) {
                out.fade += dt;
            }
        }
        lookTimer -= dt;
        if (lookTimer <= 0.0f) {
            lookTimer       = 0.15f;
            const float shZ = (fb.clipShoulder[0].z + fb.clipShoulder[1].z) * 0.5f;
            env             = Look(world, fb.body.ToWorld({ 0, (std::min)(fb.clipShoulder[0].y, fb.shoulder[0].y) - 6.0f, 0 }), fb.body.forward, 1.0f, shZ);
        }
        Vec3 vel;
        if (!carried) {   // up to the wall, as Run() does
            const float v = state == State::kWalk || state == State::kIdle || state == State::kOff ? 26.0f : state == State::kReach ? 26.0f * 0.6f
                            : state == State::kPress ? 26.0f * 0.45f : 0.0f;
            vel = { 0, mw.t.y >= (a_bars ? 118.0f : 120.0f) ? 0.0f : v, 0 };
        } else {
            const float asked = a_speed * dt;
            float       step  = asked;
#ifndef PFA_OLD_CORE
            for (int s = 0; s < 2; ++s) {   // as SceneMode does with the rooms it is offered
                Vec3  toward;
                float room = 0.0f;
                if (brain.Room(s, toward, room)) {
                    const float along = Dot(a_dir, toward);
                    if (along > 0.1f && step > (std::max)(room, 0.0f) / along) {
                        step = (std::max)(room, 0.0f) / along;
                    }
                }
            }
#endif
            out.held += step < asked * 0.25f ? dt : 0.0f;
            vel = a_dir * (step / dt);
        }
        Brain::Input in;
        in.feedback     = &fb;
        in.env          = &env;
        in.dt           = dt;
        in.velocity     = vel;
        in.eligible     = true;
        in.modelToWorld = mw;
        in.hasFloor     = true;
#ifndef PFA_OLD_CORE
        in.wanted = carried ? a_dir * a_speed : Vec3{};
#endif
        brain.Update(in, world, params, cmd);
        if (brain.Changed()) {
            out.states += std::string(out.states.empty() ? "" : " ") + ToString(brain.GetState());
        }
#ifndef PFA_OLD_CORE
        out.byAsk = out.byAsk || brain.LetGoAsked();
#endif
        if (carried && !out.letGo && on && brain.GetState() == State::kIdle) {
            out.letGo     = true;
            out.letGoAt   = t - from;
            out.letGoDist = Len(mw.t - start);
        }
        mw.t = mw.t + vel * dt;
    }
    for (int s = 0; s < 2; ++s) {
        out.wayBack = (std::max)(out.wayBack, direct[s] > 0.0f ? path[s] / direct[s] : 0.0f);
    }
    out.went  = Len(mw.t - start);
    return out;
}

static void TestCarriedOff()
{
    const struct
    {
        const char* name;
        Vec3        dir;
    } ways[] = { { "back", { 0, -1, 0 } }, { "sideways", { 1, 0, 0 } }, { "back and aside", { 1, -1, 0 } } };
    for (int bars = 0; bars < 2; ++bars) {
    for (const auto& way : ways) {
        for (float speed : { 25.0f, 45.0f, 90.0f, 140.0f }) {
            for (int hold = 1; hold >= 0; --hold) {
                const auto r = CarryOff(hold != 0, way.dir, speed, bars != 0);
                std::printf("  %s, carried off %-14s at %3.0f, hands %s: arm at most %.3f of its length | hand off its spot %.1f | scene held %.2f s | let go after %.2f s and %.1f units | the hand's way back to the clip is %.2f times the straight one | fade %.2f s | went %.0f\n",
                    bars ? "bars" : "wall", way.name, speed, hold ? "hold on" : "as before", r.ext, r.offSpot, r.held, r.letGoAt, r.letGoDist, r.wayBack, r.fade, r.went);
#ifndef PFA_OLD_CORE
                CHECK(r.planted, "carried off %s at %.0f: both hands were on the wall first (%s)", way.name, speed, r.states.c_str());
                if (hold) {
                    CHECK(r.ext < 0.975f, "carried off %s at %.0f: the arm is not drawn out straight (%.3f of its length)", way.name, speed, r.ext);
                    CHECK(r.offSpot < 1.5f, "carried off %s at %.0f: the hand stays on its spot while it holds (%.1f off)", way.name, speed, r.offSpot);
                    CHECK(r.letGo && r.held < 0.45f, "carried off %s at %.0f: the scene is held no longer than a moment (%.2f s) and the hands let go (%d)", way.name, speed, r.held, r.letGo ? 1 : 0);
                    CHECK(r.went > speed * 4.0f * 0.8f, "carried off %s at %.0f: then the scene goes (%.0f units in 4 s)", way.name, speed, r.went);
                }
                if (hold) {
                    CHECK(r.wayBack < 1.3f, "carried off %s at %.0f: the hand that lets go goes back to the clip without a detour (%.2f times the straight way)", way.name, speed, r.wayBack);
                }
                CHECK(r.fade < 0.8f, "carried off %s at %.0f, hands %s: the arm is the clip's again %.2f s after it let go", way.name, speed, hold ? "hold on" : "as before", r.fade);
#endif
            }
        }
    }
    }
#ifndef PFA_OLD_CORE
    {   // asked on toward the wall the hands are on: nothing holds the scene, and the hands are not let go for it
        const auto r = CarryOff(true, { 0, 1, 0 }, 4.0f);
        CHECK(r.planted && r.held == 0.0f && !r.byAsk, "asked on toward the wall: the hands do not hold the scene back (%.2f s) nor let go for it (%d)", r.held, r.byAsk ? 1 : 0);
    }
    {   // not asked anywhere: the hands stay
        const auto r = CarryOff(true, { 0, -1, 0 }, 0.0f);
        CHECK(r.planted && !r.letGo && !r.byAsk, "asked nowhere: the hands stay on the wall (%s)", r.states.c_str());
    }
#endif
}

// A body on its back with its legs folded back over it (feet on the ground beside its head) has no leg to stand or
// push on: the legs are left to the clip and it goes on the hand that lies free on the ground. Planks: a gap in the
// ground narrower than a hand is not an edge. Hurried, a body on its feet keeps up with more.
static void TestBackCrawl()
{
    const float dt = 1.0f / 60.0f;
    {
        Rig rig = MakeRig(false);
        const auto id = [&](int b) { return static_cast<std::size_t>(rig.Id(b)); };
        rig.pose.r[id(kCOM)] = PitchQ(-110);   // on its back, head toward -y, the hips lifted
        rig.pose.t[id(kCOM)] = { 0, 0, 17 };
        for (int s = 0; s < 2; ++s) {
            rig.pose.r[id(kThigh + s)]    = PitchQ(-180);   // thighs over toward the head, knees down beside the chest
            rig.pose.r[id(kCalf + s)]     = PitchQ(20);     // shins on along the ground
            const float out               = s == 0 ? -1.0f : 1.0f;
            rig.pose.r[id(kUpperArm + s)] = QAxis({ 0, 1, 0 }, Rad(100.0f * out));   // arms out on the ground, bent
            rig.pose.r[id(kForearm + s)]  = QAxis({ 0, 1, 0 }, Rad(70.0f * out));
        }
        World clip;
        Fk(rig.sk, rig.pose, Frame{}, clip);
        const Vec3 foot = clip.p[id(kFoot)], hip = clip.p[id(kThigh)], head = clip.p[id(kHead)], hand = clip.p[id(kHand)];
        CHECK(foot.z < 20.0f && (foot.y - hip.y) * (head.y - hip.y) > 0.0f && std::fabs(foot.y - hip.y) > 25.0f && hand.z < 9.0f,
            "back crawl: the pose is a pretzel (foot %.0f toward the head at height %.0f, hand at height %.0f)", std::fabs(foot.y - hip.y), foot.z, hand.z);
        SolverState st;
        Feedback    fb;
        Command     cmd;
        Gait        gait;
        Xf          mw;
        World       w;
        int         legFrames = 0, flipFrames = 0, walked = 0, reaches = 0, otherWalked = 0, moving = 0;
        bool        swung = false;
        float       worst = 0.0f, pace = 0.0f;
        for (float t = 0.0f; t < 8.5f; t += dt) {
            const bool go    = t > 0.6f && t < 6.5f;
            cmd.modelToWorld = mw;
            Pose pose        = rig.pose;
            Solve(rig.sk, pose, cmd, st, fb, dt);
            pose = AsWritten(rig, pose, st);
            Frame f;
            f.t = mw.t;
            Fk(rig.sk, pose, f, w);
            if (go && t > 1.6f) {
                ++moving;
                legFrames += gait.On(0) || gait.On(1);
                flipFrames += gait.Flipped(0) && gait.Flipped(1);
                walked += gait.Paddling(0);
                otherWalked += gait.Paddling(1);
                reaches += gait.HandSwings(0) && !swung;
                if (gait.Paddling(0) && !gait.HandSwings(0) && cmd.hand[0].drive) {
                    worst = (std::max)(worst, Len(w.p[id(kHand)] - cmd.hand[0].target));   // planted: on its spot
                }
                pace = gait.Pace();
            }
            swung = gait.HandSwings(0);
            Gait::Input in;
            in.feedback    = &fb;
            in.dt          = dt;
            in.velocity    = { 0, go ? -15.0f : 0.0f, 0 };
            in.travelling  = go;
            in.handFree[1] = false;   // the right hand holds a partner
            Command next;
            gait.Update(in, next.leg);
            gait.Upper(next);
            cmd = next;
            mw.t.y += in.velocity.y * dt;
        }
        CHECK(flipFrames == moving && legFrames == 0, "back crawl: legs folded back over the body are left to the clip (%d of %d frames a leg stepped)", legFrames, moving);
        CHECK(walked > moving * 8 / 10 && reaches >= 3, "back crawl: the hand that lies free on the ground walks (%d of %d frames, %d reaches)", walked, moving, reaches);
        CHECK(worst < 1.5f, "back crawl: between its reaches the hand stays on its spot (%.1f units off at most)", worst);
        CHECK(otherWalked == 0, "back crawl: a hand that holds a partner does not walk (%d frames)", otherWalked);
        CHECK(pace > 10.0f, "back crawl: on its hands the body keeps up with a lying body's pace (%.0f)", pace);
        CHECK(!gait.Paddling(0) && !cmd.hand[0].drive, "back crawl: stopped, the hand is the clip's again");
    }
    // Planks, and running. A body on all fours: a gap of 12 units in what it is on is not an edge, one of 30 with
    // nothing in reach below is. A body on its feet is not held by the gait at either: where it walks is the mover's.
    for (int kind = 0; kind < 3; ++kind) {   // on all fours over a 12-unit gap; over a 30-unit one; on its feet over the 30
        Rig      rig = MakeRig(kind < 2);
        BoxWorld world;
        world.boxes.clear();
        world.boxes.push_back({ { -5000, -5000, -250 }, { 5000, 5000, -200 } });
        world.boxes.push_back({ { -300, -300, -50 }, { 300, 60, 0 } });
        world.boxes.push_back({ { -300, kind == 0 ? 72.0f : 90.0f, -50 }, { 300, 600, 0 } });
        SolverState st;
        Feedback    fb;
        Command     cmd;
        Gait        gait;
        Xf          mw;
        float       least = 1e6f, pace[2] = { 0, 0 };
        const float speed = kind < 2 ? 12.0f : 30.0f;
        for (float t = 0.0f; t < (kind < 2 ? 14.0f : 6.0f); t += dt) {
            cmd.modelToWorld = mw;
            Pose pose        = rig.pose;
            Solve(rig.sk, pose, cmd, st, fb, dt);
            const bool  go   = t > 0.2f;
            const float step = go ? (std::min)(speed * dt, (std::max)(gait.Room(), 0.0f)) : 0.0f;
            Gait::Input in;
            in.feedback   = &fb;
            in.dt         = dt;
            in.velocity   = { 0, go ? speed : 0.0f, 0 };
            in.travelling = go;
            in.world      = &world;
            in.hurry      = kind == 2 && t > 3.0f;
            Command next;
            gait.Update(in, next.leg);
            cmd   = next;
            least = (std::min)(least, gait.Room());
            pace[in.hurry ? 1 : 0] = gait.Pace();
            mw.t.y += step;
        }
        if (kind == 0) {
            CHECK(least > 1e5f && mw.t.y > 150.0f, "planks: on all fours, a gap of 12 units in the ground is not an edge (room %.0f, went to %.0f)", least, mw.t.y);
        } else if (kind == 1) {
            CHECK(least < 1.0f && mw.t.y < 130.0f && std::string(gait.RoomOf()) == "a kneeling leg",
                "planks: on all fours, a gap of 30 units with nothing in reach below is one (room %.1f, stopped at %.0f, held by %s)", least, mw.t.y, gait.RoomOf());
        } else {
            CHECK(least > 1e5f && mw.t.y > 150.0f, "planks: a body on its feet is not held by the gait at a gap (room %.0f, went to %.0f): the mover reads the ground", least, mw.t.y);
            CHECK(pace[0] > 55.0f && pace[0] < 65.0f && pace[1] > 130.0f, "run: on its feet a body keeps up with %.0f units a second, hurried with %.0f", pace[0], pace[1]);
        }
    }
    // carried faster than a lying body's heels can go (a scene that runs), its legs are left to the clip
    {
        Rig rig = MakeRig(false);
        rig.pose.r[static_cast<std::size_t>(rig.Id(kCOM))] = PitchQ(-90);
        rig.pose.t[static_cast<std::size_t>(rig.Id(kCOM))] = { 0, 0, 10 };
        SolverState st;
        Feedback    fb;
        Command     cmd;
        Gait        gait;
        Xf          mw;
        int         slow = 0, fast = 0;
        for (float t = 0.0f; t < 6.0f; t += dt) {
            cmd.modelToWorld = mw;
            Pose pose        = rig.pose;
            Solve(rig.sk, pose, cmd, st, fb, dt);
            const float speed = t < 0.2f ? 0.0f : t < 3.0f ? 15.0f : 90.0f;
            Gait::Input in;
            in.feedback   = &fb;
            in.dt         = dt;
            in.velocity   = { 0, -speed, 0 };
            in.travelling = speed > 0.0f;
            in.hurry      = t >= 3.0f;
            Command next;
            gait.Update(in, next.leg);
            cmd = next;
            mw.t.y -= speed * dt;
            if (t > 1.5f && t < 3.0f) {
                slow += gait.On(0) || gait.On(1);
            } else if (t > 4.0f) {
                fast += gait.On(0) || gait.On(1);
            }
        }
        CHECK(slow > 60 && fast == 0, "run: a body on its back pushes with its heels at its own pace (%d frames) and is carried, legs the clip's, at 90 (%d frames)", slow, fast);
    }
}

// The arm itself: whatever it is asked, a driven arm stays on its own side of the chest, is not pulled out straight, does
// not take its shoulder with it, and its wrist is not bent back on the forearm.
static void TestOwnSide()
{
    for (int s = 0; s < 2; ++s) {
        const float sign = s == 0 ? -1.0f : 1.0f;
        for (const Vec3& to : { Vec3{ -sign * 25.0f, 28.0f, 5.0f }, Vec3{ -sign * 8.0f, 6.0f, -4.0f }, Vec3{ 0, 24.0f, 20.0f }, Vec3{ -sign * 300.0f, 200.0f, 0 }, Vec3{ -sign * 10.0f, -2.0f, 0 } }) {
            Rig         rig = MakeRig(false);
            SolverState st;
            Feedback    fb;
            Command     cmd;
            Pose        pose = rig.pose;
            Solve(rig.sk, pose, cmd, st, fb, 1.0f / 60.0f);
            const Vec3 mid = (fb.clipShoulder[0] + fb.clipShoulder[1]) * 0.5f;
            cmd.active          = true;
            cmd.limits          = { fb.posture.raiseRoom, fb.posture.foldRoom, fb.posture.spineFlex };
            cmd.hand[s].drive   = true;
            cmd.hand[s].ownSide = true;
            cmd.hand[s].most    = 0.975f;
            cmd.hand[s].rot     = HandRot::kFacing;
            cmd.hand[s].palm    = { 0, 1, 0 };
            cmd.hand[s].fingers = { 0, 0, 1 };
            cmd.hand[s].pole    = { sign, -0.3f, -0.5f };
            cmd.hand[s].target  = fb.body.ToWorld(mid + to);
            float over = -1e9f, longest = 0.0f, bent = 0.0f, went = 0.0f;
            World w, wClip;
            Fk(rig.sk, rig.pose, Frame{}, wClip);
            for (int f = 0; f < 120; ++f) {
                pose = rig.pose;
                Solve(rig.sk, pose, cmd, st, fb, 1.0f / 60.0f);
                Fk(rig.sk, AsWritten(rig, pose, st), Frame{}, w);
                const auto P    = [&](int b) { return w.p[static_cast<std::size_t>(rig.Id(b))]; };
                const Vec3 line = Norm(fb.shoulder[1] - fb.shoulder[0]), m = (fb.shoulder[0] + fb.shoulder[1]) * 0.5f;
                if (f > 40) {
                    over    = (std::max)({ over, -sign * Dot(P(kHand + s) - m, line), -sign * Dot(P(kForearm + s) - m, line) });
                    longest = (std::max)(longest, Len(P(kHand + s) - P(kUpperArm + s)) / fb.armLength[s]);
                    bent    = (std::max)(bent, Deg(std::acos(std::clamp(Dot(Norm(P(kHand + s) - P(kForearm + s)), QRot(w.r[static_cast<std::size_t>(rig.Id(kHand + s))], st.fingerDir[s])), -1.0f, 1.0f))));
                    went    = (std::max)(went, Len(P(kUpperArm + s) - wClip.p[static_cast<std::size_t>(rig.Id(kUpperArm + s))]));
                }
            }
            CHECK(over < 0.5f, "own side: %s arm asked to (%.0f %.0f %.0f) of the chest: hand and elbow stay on their side (%.1f over)", s ? "right" : "left", to.x, to.y, to.z, over);
            CHECK(longest < 0.98f, "own side: ... not drawn out straight (%.3f)", longest);
            CHECK(bent < 87.0f, "own side: ... the wrist bent %.0f degrees at most", bent);
            CHECK(went < 6.0f, "own side: ... and its shoulder stays where a shoulder is (%.1f units)", went);
        }
    }
}

// Forced toward, along and round what its hands are on: no arm crosses, none is pressed together or left behind.
static void TestForced()
{
    for (int thing = 0; thing < 3; ++thing) {   // a wall, a row of bars, one bar in the middle
        for (int force = 0; force < 4; ++force) {   // toward, sideways, round, toward at a run
            Rig      rig = MakeRig(false);
            BoxWorld world;
            if (thing == 0) {
                world.boxes.push_back({ { -400, 150, 0 }, { 400, 170, 300 } });
            } else {
                for (int k = thing == 1 ? -8 : 0; k <= (thing == 1 ? 8 : 0); ++k) {
                    const float x = thing == 1 ? 11.0f + 22.0f * static_cast<float>(k) : 0.0f;
                    world.boxes.push_back({ { x - 2, 148, 0 }, { x + 2, 152, 220 } });
                }
            }
            BrainParams params;
            params.holdOn = true;
            SolverState st;
            Feedback    fb;
            Command     cmd;
            Brain       brain;
            Env         env;
            Xf          mw;
            World       w;
            float       look = 0, yaw = 0, over = -1e9f, least = 9, longest = 0, off = 0, held = 0;
            bool        planted = false;
            const float dt = 1.0f / 30.0f;
            for (float t = 0; t < 9.0f; t += dt) {
                mw.q             = QAxis({ 0, 0, 1 }, yaw);
                cmd.modelToWorld = mw;
                Pose pose        = rig.pose;
                Solve(rig.sk, pose, cmd, st, fb, dt);
                Frame f;
                f.q = mw.q;
                f.t = mw.t;
                Fk(rig.sk, AsWritten(rig, pose, st), f, w);
                const bool forced = t > 6.0f;
                const auto P      = [&](int b) { return w.p[static_cast<std::size_t>(rig.Id(b))]; };
                const Vec3 m = (P(kUpperArm) + P(kUpperArmR)) * 0.5f, line = Norm(P(kUpperArmR) - P(kUpperArm));
                for (int s = 0; s < 2; ++s) {
                    Vec3 plant;
                    const bool on = brain.Planted(s, plant) && cmd.hand[s].drive && st.armWeight[s] > 0.99f;
                    planted       = planted || (on && !forced);
                    if (forced && cmd.hand[s].drive && st.armWeight[s] > 0.99f) {
                        const float share = Len(P(kHand + s) - P(kUpperArm + s)) / fb.armLength[s];
                        over    = (std::max)({ over, (s ? -1.0f : 1.0f) * Dot(P(kHand + s) - m, line), (s ? -1.0f : 1.0f) * Dot(P(kForearm + s) - m, line) });
                        least   = (std::min)(least, share);
                        longest = (std::max)(longest, share);
                        off     = on ? (std::max)(off, Len(P(kHand + s) - plant)) : off;
                    }
                }
                look -= dt;
                if (look <= 0) {
                    look = 0.15f;
                    env  = Look(world, fb.body.ToWorld({ 0, fb.clipShoulder[0].y - 6.0f, 0 }), fb.body.forward, 1.0f, (fb.clipShoulder[0].z + fb.clipShoulder[1].z) * 0.5f);
                }
                const State state = brain.GetState();
                Vec3        want;
                if (!forced) {
                    const bool reach = state == State::kReach || state == State::kPress || state == State::kHold;
                    want             = { 0, mw.t.y > 119.0f || (reach && planted) ? 0.0f : 26.0f, 0 };
                } else {
                    want = force == 0 ? Vec3{ 0, 45, 0 } : force == 1 ? Vec3{ 45, 0, 0 } : force == 3 ? Vec3{ 0, 140, 0 } : Vec3{};
                    yaw += force == 2 ? Rad(45.0f) * dt : 0.0f;
                }
                Vec3 step = want * dt;
                if (step.y > 0.0f && mw.t.y + step.y > 134.0f) {   // the chest stops short of the thing
                    step.y = (std::max)(0.0f, 134.0f - mw.t.y);
                }
                for (int s = 0; s < 2 && forced; ++s) {
                    Vec3  toward;
                    float room = 0;
                    for (int in = 0; in < 2; ++in) {
                        if ((in ? brain.RoomIn(s, toward, room) : brain.Room(s, toward, room)) && Len(step) > 0.0f) {
                            const float along = Dot(Norm(step), toward);
                            step              = along > 0.1f && Len(step) > room / along ? Norm(step) * (room / along) : step;
                        }
                    }
                }
                held += forced && force != 2 && Len(step) < 0.25f * Len(want) * dt && mw.t.y < 133.0f ? dt : 0.0f;
                Brain::Input in;
                in.feedback     = &fb;
                in.env          = &env;
                in.dt           = dt;
                in.velocity     = step * (1.0f / dt);
                in.eligible     = true;
                in.modelToWorld = mw;
                in.hasFloor     = true;
                in.wanted       = forced ? want : Vec3{};
                brain.Update(in, world, params, cmd);
                mw.t = mw.t + step;
            }
            const char* on[]  = { "a wall", "bars", "one bar" };
            const char* how[] = { "toward it", "along it", "round", "toward it at a run" };
            CHECK(planted, "forced %s, %s: a hand was on it first", how[force], on[thing]);
            CHECK(over < 0.5f, "forced %s, %s: no arm over the middle of the chest (%.1f)", how[force], on[thing], over);
            CHECK(least > 0.449f && longest < 0.98f, "forced %s, %s: arms between %.2f and %.2f of their length", how[force], on[thing], least, longest);
            CHECK(off < 9.0f, "forced %s, %s: a planted hand is on its spot or leaves it (%.1f off)", how[force], on[thing], off);
            if (thing == 0 && (force == 0 || force == 3)) {   // pushed against a wall the hands give way in stages; then it is against it
                CHECK(held > 1.2f && held < 2.6f && brain.Pressed() == Brain::Press::kPinned, "forced %s, %s: held off, then it gives (%.2f s, stage %d)", how[force], on[thing], held, static_cast<int>(brain.Pressed()));
                continue;
            }
            CHECK(held < 0.8f, "forced %s, %s: the scene is held no longer than a moment (%.2f s)", how[force], on[thing], held);
        }
    }
}

// Hands on the ground while the scene is turned round a point off to the side (the actor's own place reports no travel),
// and while the other hand holds a partner up at the chest.
static void TestTurnedAndHeld()
{
    BoxWorld world;
    float    off = 0.0f, worst = 0.0f;
    int      frames = 0;
    for (int held = 0; held < 2; ++held) {
        Rig         rig = MakeRig(true);
        SolverState st;
        Feedback    fb;
        Command     cmd;
        Env         env;
        Brain       brain;
        BrainParams params;
        Xf          mw;
        const float dt = 1.0f / 30.0f;
        float       clipZ = 0.0f, most = 0.0f;
        for (float t = 0.0f; t < 6.0f; t += dt) {
            cmd.modelToWorld = mw;
            Pose pose        = rig.pose;
            Solve(rig.sk, pose, cmd, st, fb, dt);
            clipZ = (fb.clipShoulder[0].z + fb.clipShoulder[1].z) * 0.5f;
            if (held) {   // it goes wherever the chest goes, a little above the shoulders
                fb.clipHand[1] = fb.shoulder[1] + Vec3{ 4, 10, 12 };
                fb.hand[1]     = fb.clipHand[1];
            } else if (Vec3 p; t > 3.0f) {
                for (int s = 0; s < 2; ++s) {
                    if (st.armWeight[s] > 0.999f && brain.Planted(s, p)) {
                        const float e = Len(fb.body.ToWorld(fb.hand[s]) - p);
                        off += e;
                        worst = (std::max)(worst, e);
                        ++frames;
                    }
                }
            }
            Brain::Input in;
            in.feedback        = &fb;
            in.env             = &env;
            in.dt              = dt;
            in.eligible        = true;
            in.modelToWorld    = mw;
            in.hasFloor        = true;
            in.holdsPartner[1] = held != 0;
            brain.Update(in, world, params, cmd);
            most = (std::max)(most, (fb.shoulder[0].z + fb.shoulder[1].z) * 0.5f);
            if (!held && t > 2.0f) {   // 45 degrees a second round the actor's own place
                mw.q = QAxis({ 0, 0, 1 }, (t - 2.0f) * 0.7854f);
            }
        }
        if (held) {
            CHECK(most < clipZ + 12.0f, "a hand on a partner does not raise the trunk (shoulders at %.1f, the clip's %.1f)", most, clipZ);
        }
    }
    std::printf("  turned: planted hands %.2f off their spots, worst %.1f, %d frames\n", off / static_cast<float>((std::max)(frames, 1)), worst, frames);
    CHECK(frames > 60 && off / static_cast<float>((std::max)(frames, 1)) < 1.0f && worst < 8.0f, "turned: hands step round with the body");
}

// Off a bed and back onto it: asked on at the edge, taken back when it cannot be done, no way over the board at its end.
static void TestLevel()
{
    const float dt = 1.0f / 60.0f;
    struct Out
    {
        bool  went = false, undone = false, offered = false, refused = false;
        float z = 0, y = 0, time = 0, fast = 0;
    };
    // a body lying along y on a bed 37 high (y -90 to 90), its hips `at`, asked along +y
    const auto run = [&](BoxWorld& world, Vec3 at, bool a_edge, bool a_face, float a_ask, float a_back, bool a_leans = false) {
        Out   out;
        Level level;
        for (float t = 0; t < 8.0f; t += dt) {
            LevelBody b;
            b.rests  = true;
            b.leans  = a_leans;
            b.baseZ  = at.z;
            b.pelvis = at + Vec3{ 0, 0, 8 };
            for (int s = 0; s < 2; ++s) {
                b.shoulder[s] = at + Vec3{ s ? 10.0f : -10.0f, -28, 8 };
                b.knee[s]     = at + Vec3{ s ? 8.0f : -8.0f, 25, 10 };
                b.foot[s]     = at + Vec3{ s ? 8.0f : -8.0f, 50, 5 };
            }
            b.head = at + Vec3{ 0, -40, 10 };
            Level::Input in;
            in.dt     = dt;
            in.world  = &world;
            in.bodies = &b;
            in.count  = 1;
            in.asked  = t < a_ask ? Vec3{ 0, 45, 0 } : a_back > 0.0f && t > a_back ? Vec3{ 0, -45, 0 } : Vec3{};
            in.edge   = a_edge;
            in.face   = a_face;
            const Vec3 by   = level.Update(in);
            const float want = std::fabs(by.y);
            float       can  = want;
            if (want > 0.0f) {
                const auto h = world.Cast(b.pelvis + Vec3{ 0, 0, 40 }, Vec3{ 0, by.y > 0 ? 1.0f : -1.0f, 0 }, want + 14.0f);
                can          = h.hit ? (std::min)(want, (std::max)(0.0f, h.dist - 14.0f)) : want;
                level.Went(can / want);
            }
            at.y += by.y > 0 ? can : -can;
            at.z += by.z;
            out.fast   = (std::max)(out.fast, Len(by) / dt);
            out.went   = out.went || level.Active();
            out.undone = out.undone || level.Undoing();
            out.offered = out.offered || level.Offers();
            out.refused = out.refused || level.Refused();
            out.time += level.Active() ? dt : 0.0f;
        }
        out.y = at.y;
        out.z = at.z;
        return out;
    };
    const auto bed = [] {
        BoxWorld w;
        w.boxes.clear();
        w.boxes.push_back({ { -5000, -5000, -100 }, { 5000, 5000, 0 } });
        w.boxes.push_back({ { -60, -90, 0 }, { 60, 90, 37 } });
        return w;
    };
    BoxWorld plain = bed();
    const Out off = run(plain, { 0, 88, 37 }, true, false, 1.0f, 0.0f);
    CHECK(off.went && !off.undone && std::fabs(off.z) < 0.1f && off.y > 98.0f && off.y < 160.0f, "level: asked on at the edge it goes off and down to the floor (at y %.0f, height %.1f)", off.y, off.z);
    CHECK(off.time < 3.0f && off.fast < 60.0f, "level: ... in %.1f s, no faster than %.0f units a second", off.time, off.fast);
    const Out touch = run(plain, { 0, 88, 37 }, true, false, 0.2f, 0.0f);
    CHECK(!touch.went, "level: a touch at the edge does nothing");
    const Out middle = run(plain, { 0, 0, 37 }, false, false, 4.0f, 0.0f);
    CHECK(!middle.went, "level: not stopped by anything, nothing");
    const Out back = run(plain, { 0, 88, 37 }, true, false, 0.4f, 0.45f);
    CHECK(back.undone && std::fabs(back.z - 37.0f) < 0.1f && std::fabs(back.y - 88.0f) < 1.5f, "level: asked back on the way, it is back where it was (y %.0f, height %.0f)", back.y, back.z);
    BoxWorld board = bed();
    board.boxes.push_back({ { -60, 88, 0 }, { 60, 92, 60 } });
    CHECK(!run(board, { 0, 60, 37 }, true, false, 4.0f, 0.0f).went, "level: not over the board at the end of the bed");
    BoxWorld wall = bed();
    wall.boxes.push_back({ { -300, 111, 0 }, { 300, 130, 300 } });
    const Out tight = run(wall, { 0, 88, 37 }, true, false, 1.0f, 0.0f);
    CHECK(tight.undone && std::fabs(tight.z - 37.0f) < 0.1f && std::fabs(tight.y - 88.0f) < 1.5f, "level: a wall too near: taken back (y %.0f, height %.0f)", tight.y, tight.z);
    BoxWorld cliff;
    cliff.boxes.clear();
    cliff.boxes.push_back({ { -300, -300, -500 }, { 300, 90, 37 } });
    CHECK(!run(cliff, { 0, 88, 37 }, true, false, 4.0f, 0.0f).went, "level: not down a drop that is no furniture's height");
    const Out on = run(plain, { 0, -150, 0 }, false, true, 1.3f, 0.0f);
    CHECK(on.went && !on.undone && std::fabs(on.z - 37.0f) < 0.1f && on.y > -60.0f && on.y < 60.0f, "level: asked on against the side for a second it goes up and in (y %.0f, height %.0f)", on.y, on.z);
    CHECK(!run(plain, { 0, -150, 0 }, false, true, 0.7f, 0.0f).went, "level: a back may rest against the side: a shorter push is left alone");
    const Out rest = run(plain, { 0, -150, 0 }, false, true, 1.0f, 0.0f, true);
    CHECK(!rest.went && rest.offered, "level: with a back against it, a second of pushing leaves the back there, and it says there is a way up");
    const Out up = run(plain, { 0, -150, 0 }, false, true, 1.5f, 0.0f, true);
    CHECK(up.went && !up.undone && std::fabs(up.z - 37.0f) < 0.1f, "level: pushed on for longer it goes up (height %.0f)", up.z);
    BoxWorld framed = bed();
    framed.boxes.push_back({ { -64, -96, 0 }, { 64, -88, 50 } });   // a frame 13 higher than what is lain on
    const Out over = run(framed, { 0, -150, 0 }, false, true, 1.5f, 0.0f);
    CHECK(over.went && !over.undone && std::fabs(over.z - 37.0f) < 0.1f && over.y > -60.0f, "level: over the frame and down onto the bed (y %.0f, height %.1f)", over.y, over.z);
    BoxWorld headboard = bed();
    headboard.boxes.push_back({ { -64, -96, 0 }, { 64, -88, 90 } });
    const Out no = run(headboard, { 0, -150, 0 }, false, true, 1.5f, 0.0f);
    CHECK(!no.went && no.refused && !no.offered, "level: not over a high board, and it says so");
    BoxWorld rail = bed();
    rail.boxes[1] = { { -60, -90, 0 }, { 60, -80, 37 } };
    CHECK(!run(rail, { 0, -150, 0 }, false, true, 3.0f, 0.0f).went, "level: not up onto a thing too narrow to lie on");
}

// Where the mover lets a scene go (core/Way): the faults of the game test of 0.1.28.
static void TestWay()
{
    // hips out past a bed's edge: the room's floor under them is not what the body stands on; a slope or a mat is
    CHECK(StandsOn(true, 0.0f, 36.0f, 16.0f) == 36.0f && StandsOn(true, 30.0f, 36.0f, 16.0f) == 30.0f && StandsOn(false, 0.0f, 36.0f, 16.0f) == 36.0f, "what a body stands on");
    BoxWorld world;
    world.boxes.push_back({ { 100, -500, 0 }, { 120, 500, 200 } });   // a wall, +x
    Level     level;
    WayBody   body{ { { 0, 0, 13 }, { 20, 0, 5 }, { 50, 0, 6 } }, 0.0f, 1.0f, false, {}, {} };   // on its back, the head toward the wall
    WayInput  in;
    in.seen = in.ground = &world;
    in.bodies     = &body;
    in.count      = 1;
    in.haveGround = true;
    in.resting    = true;
    int        side = 1;
    const auto shifted = [&](float x) {
        WayBody b = body;
        for (auto& p : b.part) {
            p.x += x;
        }
        return b;
    };
    WayBody close = shifted(36.0f);   // the head 14 from it
    in.bodies     = &close;
    auto go       = Step(in, level, { 1, 0, 0 }, 1.0f, side);
    CHECK(go.why == WayWhy::kSolid && go.step < 0.01f && go.turned == 0.0f, "straight at a wall: it stops (%.2f, turned %.0f)", go.step, go.turned);
    close.leans  = true;
    close.toward = { 1, 0, 0 };
    go           = Step(in, level, { 1, 0, 0 }, 1.0f, side);
    CHECK(go.why == WayWhy::kOpen && go.step > 0.99f, "a head on its way to the wall is let nearer: the back rest says how near");
    close.leans = false;
    for (const float slant : { 0.0f, 0.4f, 1.0f }) {   // pushed on at it for ten seconds: along it, and no nearer than the margin allows
        WayBody walks = close;
        for (int i = 0; i < 600; ++i) {
            in.bodies    = &walks;
            const auto w = Step(in, level, Norm(Vec3{ 1, slant, 0 }), 0.75f, side);
            for (auto& p : walks.part) {
                p = p + w.dir * w.step;
            }
        }
        CHECK(walks.part[2].x < 89.5f, "pushed on at a wall (%.1f): the head stays %.1f from it", slant, 100.0f - walks.part[2].x);
        CHECK(slant > 0.0f ? walks.part[2].y > 50.0f : std::fabs(walks.part[2].y) < 1.0f, "pushed on at a wall (%.1f): %.0f along it", slant, walks.part[2].y);
    }
    in.bodies = &close;
    for (const float sign : { -1.0f, 1.0f }) {   // at a slant: along it, the way that was meant, never into it
        go = Step(in, level, Norm(Vec3{ 1, sign, 0 }), 1.0f, side);
        CHECK(go.turned > 0.0f && go.step > 0.3f && go.dir.y * sign > 0.7f && go.dir.x * go.step < 0.1f, "at a slant: along the wall (%.2f %.2f, %.2f units)", go.dir.x, go.dir.y, go.step);
    }
    in.round = false;
    go       = Step(in, level, Norm(Vec3{ 1, 1, 0 }), 1.0f, side);
    CHECK(go.step < 0.01f, "bSceneRound off: it stops");
    in.round = true;
    // the edge of a bed is not gone along, and a drop is not taken while somebody lies on the bed
    BoxWorld bed;
    bed.boxes.push_back({ { -60, -500, 0 }, { 60, 500, 36 } });
    WayBody lying{ { { 59.5f, 0, 49 }, { 59, -20, 41 }, { 58, -50, 42 } }, 36.0f, 1.0f, false, {}, {} };
    in.seen = in.ground = &bed;
    in.bodies = &lying;
    in.middle = { 59.8f, 0, 36 };
    go        = Step(in, level, Norm(Vec3{ 1, 0.5f, 0 }), 1.0f, side);
    CHECK(go.edge && go.step == 0.0f && go.why == WayWhy::kDown && go.turned == 0.0f, "at a bed's edge it waits to be asked off");
    in.resting = false;
    go         = Step(in, level, Norm(Vec3{ 1, 0.5f, 0 }), 1.0f, side);
    CHECK(go.step > 0.99f, "nobody lies on it: a step down like any other");
}

// A body whose knees are drawn up over it: what its trunk cannot give the head does.
static void TestHeadUp()
{
    Rig rig = MakeRig(false);
    rig.pose.r[static_cast<std::size_t>(rig.Id(kCOM))] = PitchQ(-90);
    rig.pose.t[static_cast<std::size_t>(rig.Id(kCOM))] = { 0, 0, 10 };
    rig.pose.r[static_cast<std::size_t>(rig.Id(kThigh))] = rig.pose.r[static_cast<std::size_t>(rig.Id(kThighR))] = PitchQ(-110);
    BoxWorld world;
    world.boxes.push_back({ { -300, -100, 0 }, { 300, -52, 36 } });   // the side of a bed behind its head
    SolverState st;
    Feedback    fb;
    Command     cmd;
    BackRest    rest;
    World       wClip, wNow;
    Fk(rig.sk, rig.pose, Frame{}, wClip);
    Pose pose = rig.pose;
    for (int f = 0; f < 240; ++f) {
        pose = rig.pose;
        Solve(rig.sk, pose, cmd, st, fb, 1.0f / 60.0f);
        Command next;
        next.hasFloor = true;
        rest.Update({ &fb, 1.0f / 60.0f, &world, nullptr, 0 }, next);
        cmd = next;
    }
    pose = AsWritten(rig, pose, st);
    Fk(rig.sk, pose, Frame{}, wNow);
    const auto  hd   = static_cast<std::size_t>(rig.Id(kHead));
    const float rose = wNow.p[hd].z - wClip.p[hd].z;
    CHECK(rest.Reason() == BackRest::Why::kUp && rest.Neck() > 10.0f && rest.Neck() <= 50.0f, "head up: the neck takes what is left (%.0f degrees)", rest.Neck());
    CHECK(rose > 12.0f, "head up: it is seen to rise (%.1f units)", rose);
    CHECK(wNow.p[hd].y > -50.0f, "head up: not in the bed's side (%.1f)", wNow.p[hd].y);
}

static void TestKeys()
{
    const std::pair<const char*, int> good[] = { { "]", 0x1B }, { "0x1B", 0x1B }, { "0X1b", 0x1B }, { "27", 0x1B }, { "F7", 0x41 }, { "f7", 0x41 }, { "Page Up", 0xC9 }, { "page_up", 0xC9 }, { "Num5", 0x4C },
        { "Key7", 0x08 }, { "0", 0 }, { "none", 0 }, { "E", 0x12 }, { "Semicolon", 0x27 }, { "\"F7\"", 0x41 }, { "=", 0x0D } };
    for (const auto& [text, code] : good) {
        CHECK(KeyCode(text) == code, "key '%s': 0x%X, should be 0x%X", text, KeyCode(text), code);
    }
    for (const char* text : { "", "F13", "Ctrl+J", "0x", "0x100", "0x1G", "-5", "banana", "99999999999" }) {
        CHECK(KeyCode(text) == -1, "'%s' is not a key (0x%X)", text, KeyCode(text));
    }
    for (int code = 1; code < 256; ++code) {   // what the log calls a key can be written in the INI
        const auto name = KeyName(code);
        CHECK(KeyCode(name.substr(0, name.find(" ("))) == code, "0x%X is called %s", code, name.c_str());
    }
}

static void TestIni()
{
    const std::string tpl = "; head\n[A]\n; on or off\nbOn = true\nfFast = 45\niMany = 6\n[Keys]\niSceneKey = ]\nsClips =\n";
    const auto        fresh = MergeIni(tpl, "");
    CHECK(fresh.text == tpl && fresh.added.size() == 5, "nothing there: the file is the template");
    CHECK(!MergeIni(tpl, tpl).Changed() && !MergeIni(tpl, "\xEF\xBB\xBF" "bOn=0\r\n; mine\r\nfFast = 0,5\r\nIMANY = 3\r\niSceneKey=F7 ; my key\r\nsClips = a, b\r\n").Changed(), "a whole file is left alone");
    const auto old = MergeIni(tpl, "bOn = false\niSceneKey = 0x1B\nsClips = a, b\nbGone = true\n");
    CHECK(old.added.size() == 2 && old.fixed.empty() && old.unknown.size() == 1, "an older file: %zu added, %zu fixed, %zu unknown", old.added.size(), old.fixed.size(), old.unknown.size());
    CHECK(old.values.at("bon") == "false" && old.values.at("ffast") == "45" && old.values.at("sclips") == "a, b" && old.values.at("iscenekey") == "]", "its values are kept");
    CHECK(old.text.find("bOn = false") != std::string::npos && old.text.find("bGone = true") != std::string::npos && old.text.find("; on or off") != std::string::npos, "and written with this version's comments");
    const auto bad = MergeIni(tpl, "bOn = maybe\nfFast = 45abc\niMany =\niSceneKey = Ctrl+J\nsClips =\n");
    CHECK(bad.fixed.size() == 4 && bad.values.at("bon") == "true" && bad.values.at("ffast") == "45" && bad.values.at("imany") == "6" && bad.values.at("iscenekey") == "]", "faulty values: %zu put right", bad.fixed.size());
    CHECK(MergeIni(tpl, std::string("\xFF\xFE" "b\0O\0n\0=\0", 10)).values.at("bon") == "true", "not text: the defaults");
    CHECK(MergeIni(tpl, "bOn = true\nbOn = false\nfFast=nan\n").values.at("bon") == "false", "written twice: the last");
    for (const auto* m : { &fresh, &old, &bad }) {
        const auto again = MergeIni(tpl, m->text);
        CHECK(!again.Changed() && again.text == m->text, "once written it stays as it is");
    }
}

// Bodies and walls kept apart (core/Apart), and what gives when a body is pushed on against one (core/Way).
static LevelBody Standing(const Vec3& a_at, const Vec3& a_right)
{
    LevelBody b;
    b.baseZ  = a_at.z;
    b.pelvis = a_at + Vec3{ 0, 0, 68 };
    b.head   = a_at + Vec3{ 0, 0, 120 };
    for (int s = 0; s < 2; ++s) {
        const Vec3 side = a_right * (s == 0 ? -1.0f : 1.0f);
        b.shoulder[s]   = a_at + side * 14.0f + Vec3{ 0, 0, 105 };
        b.knee[s]       = a_at + side * 8.0f + Vec3{ 0, 0, 40 };
        b.foot[s]       = a_at + side * 8.0f + Vec3{ 0, 0, 6 };
    }
    return b;
}
static void TestApart()
{
    BoxWorld world;
    world.boxes.push_back({ { -500, 0, 0 }, { 500, 20, 300 } });   // a wall, free side -y
    // the first stands free, the second is through the wall
    LevelBody b[2] = { Standing({ 0, -40, 0 }, { 1, 0, 0 }), Standing({ 0, 12, 0 }, { 1, 0, 0 }) };
    auto      way  = FindWayOut(world, b, 2, 1.0f);
    CHECK(way.parts > 0 && way.deep > 8.0f, "through the wall: %d parts, %.1f deep", way.parts, way.deep);
    CHECK(way.by.y < -18.0f && way.by.y > -26.0f && std::fabs(way.by.x) < 0.5f && way.by.z == 0.0f, "out of it: (%.1f %.1f %.1f)", way.by.x, way.by.y, way.by.z);
    CHECK(way.left < 0.01f, "nothing left in it: %.1f", way.left);
    b[1] = Standing({ 0, -14, 0 }, { 1, 0, 0 });
    way  = FindWayOut(world, b, 2, 1.0f);
    CHECK(Len(way.by) < 0.01f && way.parts == 0, "clear of it: nobody is moved (%.1f)", Len(way.by));
    // a kerb is no wall
    BoxWorld kerb;
    kerb.boxes.push_back({ { -500, 0, 0 }, { 500, 200, 8 } });
    b[1] = Standing({ 0, 12, 0 }, { 1, 0, 0 });
    way  = FindWayOut(kerb, b, 2, 1.0f);
    CHECK(Len(way.by) < 0.01f, "a kerb between them is left alone (%.1f)", Len(way.by));
    // a body that lies on a bed is not taken off it
    BoxWorld room;
    room.boxes.push_back({ { -500, 0, 0 }, { 500, 20, 300 } });
    room.boxes.push_back({ { -60, -30, -40 }, { 60, 0, -1 } });
    LevelBody lies = Standing({ 0, 12, 0 }, { 1, 0, 0 });
    lies.pelvis    = { 0, -8, 6 };
    lies.rests     = true;
    lies.head      = { 0, 14, 20 };
    lies.shoulder[0] = { -14, 6, 20 };
    lies.shoulder[1] = { 14, 6, 20 };
    for (int s = 0; s < 2; ++s) {
        lies.knee[s] = { s ? 8.0f : -8.0f, -20, 20 };
        lies.foot[s] = { s ? 8.0f : -8.0f, -28, 20 };
    }
    way = FindWayOut(room, &lies, 1, 1.0f);
    CHECK(lies.pelvis.y + way.by.y > -30.5f || Len(way.by) < 0.01f, "it stays on the bed: by %.1f", way.by.y);

    // turning: free in the open, gives way beside a wall
    b[0] = Standing({ 0, -200, 0 }, { 1, 0, 0 });
    CHECK(Len(GiveToTurn(world, b, 1, { 0, -230, 0 }, Rad(2.0f), 1.0f)) < 0.001f, "turned in the open");
    b[0]            = Standing({ 60, -8.5f, 0 }, { 1, 0, 0 });
    const Vec3 give = GiveToTurn(world, b, 1, { 0, -8.5f, 0 }, Rad(3.0f), 1.0f);   // counter-clockwise: into the wall
    CHECK(give.y < -1.0f && std::fabs(give.x) < 0.01f, "turned into the wall it gives way: %.2f", give.y);
    CHECK(Len(GiveToTurn(world, b, 1, { 0, -8.5f, 0 }, Rad(-3.0f), 1.0f)) < 0.7f, "turned away from it");

    // what gives when it is pushed on
    Pushing    push;
    const Vec3 to{ 0, 1, 0 };
    for (int i = 0; i < 20; ++i) {
        push.Update(1.0f / 30.0f, true, to, -1);
    }
    CHECK(push.Amount() == 0.0f, "not at once: %.2f", push.Amount());
    for (int i = 0; i < 40; ++i) {
        push.Update(1.0f / 30.0f, true, to, -1);
    }
    CHECK(push.Amount() == 1.0f && push.Toward().y > 0.9f, "pushed on for two seconds: %.2f", push.Amount());
    push.Update(1.0f / 30.0f, false, {}, -1);
    CHECK(push.Amount() == 1.0f, "it stays there when the keys are let go");
    push.Update(1.0f / 30.0f, false, { 0, -1, 0 }, -1);
    CHECK(push.Amount() == 0.0f && Len(push.Toward()) < 0.1f, "taken away from it");
    for (int i = 0; i < 90; ++i) {
        push.Update(1.0f / 30.0f, true, to, 0);
    }
    CHECK(push.Amount() == 0.0f, "its hands hold it off: %.2f", push.Amount());

    // how near: the margin first, then its chest
    WayBody body{ { { 0, -60, 68 }, { 0, -60, 100 }, { 0, -60, 120 } }, 0.0f, 1.0f, false, {}, to, 0.0f };
    CHECK(std::fabs(Clear(world, &body, 1, to, 100.0f, 14.0f, 36.0f).allowed - 46.0f) < 0.5f, "the margin is kept");
    body.press = 1.0f;
    CHECK(std::fabs(Clear(world, &body, 1, to, 100.0f, 14.0f, 36.0f).allowed - 47.0f) < 0.5f, "its chest touches (13)");
    body.forward = { 0, -1, 0 };
    CHECK(Clear(world, &body, 1, to, 100.0f, 14.0f, 36.0f).allowed > 50.5f, "its back comes nearer than its chest");
    body.part[1].y = -3.0f;   // rocked into it
    CHECK(KeepOff(world, body, to, 36.0f).y < -2.0f, "rocked into the wall the scene gives way: %.1f", KeepOff(world, body, to, 36.0f).y);
    CHECK(Len(KeepOff(world, body, {}, 36.0f)) == 0.0f, "nothing it came up to: nothing gives way");

    // an arm and a leg end at the wall
    Feedback fb;
    fb.frames          = 10;
    fb.body            = {};
    fb.body.scale      = 1.0f;
    const auto local   = [&](const Vec3& p) { return fb.body.ToBody(p); };
    fb.pelvis          = local({ 0, -20, 68 });
    for (int s = 0; s < 2; ++s) {
        const float x        = s ? 14.0f : -14.0f;
        fb.shoulder[s]       = fb.clipShoulder[s] = local({ x, -20, 105 });
        fb.clipElbow[s]      = local({ x, -5, 95 });
        fb.clipHand[s]       = local({ x, s ? 18.0f : -10.0f, 95 });   // the right hand is through it
        fb.armLength[s]      = 50.0f;
        fb.hip[s]            = local({ x * 0.5f, -20, 66 });
        fb.knee[s]           = local({ x * 0.5f, -10, 40 });
        fb.foot[s]           = local({ x * 0.5f, s ? -12.0f : 14.0f, 20 });   // and the left foot
    }
    Limbs   limbs;
    Command cmd;
    for (int i = 0; i < 5; ++i) {
        cmd = {};
        limbs.Update({ &fb, &world, 1.0f / 30.0f, { false, false }, true, 0.0f }, cmd);
    }
    CHECK(!cmd.hand[0].drive && cmd.hand[1].drive && cmd.hand[1].target.y < -2.0f, "the hand that is through it ends at it: %.1f", cmd.hand[1].target.y);
    CHECK(cmd.leg[0].drive && !cmd.leg[1].drive && cmd.leg[0].target.y < -2.0f, "and the foot: %.1f", cmd.leg[0].target.y);
    cmd = {};
    limbs.Update({ &fb, &world, 1.0f / 30.0f, { false, true }, true, 0.0f }, cmd);
    CHECK(!cmd.hand[1].drive, "a hand that holds a partner is left alone");
}

// Soft parts at a surface (core/SoftBody): a patch of skin that hangs a quarter on a soft bone and for the rest on the trunk, as
// bodies are painted. (tools/simulate/soft_demo.cpp runs it with bones that swing.)
static void TestFramework()
{
    const auto f = ParseFramework("; a note\r\n[Scene]\r\nsPlugin = Some.esm \r\niFaction = 0x00ABCD\nsScripts = one, two ,three\nsCentreAlias=Mid\n[Bones]\nsSoft = LeftSide , rightside\nsChest =\n");
    CHECK(f.plugin == "Some.esm" && f.faction == 0xABCD && f.HasScene(), "framework: plugin and faction ('%s', %X)", f.plugin.c_str(), f.faction);
    CHECK(f.scripts.size() == 3 && f.scripts[1] == "two" && f.centreAlias == "Mid", "framework: a list of scripts (%zu)", f.scripts.size());
    CHECK(f.softBones.size() == 2 && f.softBones[1] == "rightside" && f.chestBones.empty() && !f.HasJoins(), "framework: bones (%zu), no join source", f.softBones.size());
    CHECK(!ParseFramework("").HasScene() && !ParseFramework("[Scene]\nsPlugin = <the framework's plugin>\niFaction = 0\n").HasScene(), "framework: an empty file or the example as it is names nothing");
}

static void TestSoftBody()
{
    BoxWorld world;
    world.boxes.push_back({ { -500, 0, 0 }, { 500, 20, 300 } });   // a wall, free side -y
    const Vec3 root{ 0, -14, 70 }, end{ 0, -14, 120 };
    Vec3       point, normal;
    CHECK(TouchOf(world, root, end, { 6, 1, 100 }, 6.0f, point, normal) && std::fabs(point.y) < 0.01f && normal.y < -0.99f, "soft: past the wall it knows the wall");
    CHECK(!TouchOf(world, root - Vec3{ 0, 40, 0 }, end - Vec3{ 0, 40, 0 }, { 6, -41, 100 }, 6.0f, point, normal), "soft: far from it nothing");
    CHECK(TouchOf(world, { 0, -200, 10 }, { 0, -250, 10 }, { 6, -230, 1 }, 6.0f, point, normal) && normal.z > 0.99f, "soft: a floor under a body that lies on its front");

    const Quat             turned = QAxis({ 0, 0, 1 }, 0.7f);   // (the bones' own axes do not matter)
    const float            scale = 1.1f;
    std::vector<SkinPoint> skin;
    const Vec3             rest[2] = { { 0, -14, 100 }, { 0, -6, 100 } };   // trunk, soft bone
    for (int x = -3; x <= 3; ++x) {
        for (int z = -3; z <= 3; ++z) {
            const Vec3 p{ static_cast<float>(x) * 2.0f, -0.15f * static_cast<float>(x * x + z * z), 100.0f + static_cast<float>(z) * 2.0f };
            SkinPoint  s;
            for (int j = 0; j < 2; ++j) {
                s.bone[j] = j;
                s.at[j]   = QRot(QConj(turned), p - rest[j]) * (1.0f / scale);
            }
            s.weight[0] = 0.75f;
            s.weight[1] = 0.25f;
            s.pad     = 0;
            skin.push_back(s);
        }
    }
    const std::vector<int> of{ -1, 0 };
    const SoftLimits      limits;
    for (const float fps : { 30.0f, 60.0f, 144.0f }) {
        for (const float in : { 1.0f, 3.0f, 4.5f, 9.0f }) {
            SoftPress              press;
            std::vector<SoftBone>  pad(1);
            std::vector<Xf>         bones(2);
            const auto              frame = [&](float a_y, bool a_wall) {
                for (int j = 0; j < 2; ++j) {
                    bones[static_cast<std::size_t>(j)].q = turned;
                    bones[static_cast<std::size_t>(j)].s = scale;
                    bones[static_cast<std::size_t>(j)].t = rest[j] + Vec3{ 0, a_y, 0 };
                }
                pad[0].touches = a_wall;
                pad[0].point   = { 0, 0, 0 };
                pad[0].normal  = { 0, -1, 0 };
                press.Update(bones, of, skin, pad, limits, 1.0f / fps);
                return press.Push(0);
            };
            CHECK(Len(frame(-5.0f, true)) < 1e-4f, "soft: before the wall nothing is pushed");
            Vec3 last;
            float shake = 0.0f;
            for (int f = 0; f < static_cast<int>(fps); ++f) {
                const Vec3 by = frame(in, true);
                shake         = f * 2 > static_cast<int>(fps) ? (std::max)(shake, Len(by - last)) : 0.0f;
                last          = by;
            }
            const float left = in - 0.25f * -last.y;
            CHECK(last.y < 0.0f && std::fabs(last.x) + std::fabs(last.z) < 0.01f, "soft: pushed straight out of the wall");
            CHECK(in > limits.give ? left > in - limits.give - 0.5f : left < 0.5f, "soft: %.0f in at %.0f fps: %.1f left", in, fps, left);
            CHECK(Len(last) <= limits.most + 0.01f && shake < 0.01f, "soft: no more than the most, and still (%.3f)", shake);
            for (int f = 0; f < 8; ++f) {
                last = frame(in, false);
            }
            CHECK(Len(last) < 1e-4f, "soft: taken away it is free at once");
        }
    }
}

// How hard a body is driven (core/Drive).
static void TestDrive()
{
    for (const float fps : { 30.0f, 60.0f, 144.0f }) {
        for (const float scale : { 1.0f, 0.9f }) {
            float was = 0.0f;
            for (const float swing : { 0.0f, 2.0f, 4.0f, 7.0f }) {
                Drive d;
                float least = 1e9f, most = 0.0f;
                for (int f = 0; f < static_cast<int>(fps * 8.0f); ++f) {
                    const float t = static_cast<float>(f) / fps;
                    const Vec3  at{ 40.0f * t, 70.0f * t, 0 };   // (carried along together)
                    const Vec3  hips[3] = { at + Vec3{ 0, 0, 60 }, at + Vec3{ 0, -20.0f * scale + swing * scale * std::sin(6.2832f * 1.5f * t), 60 }, at + Vec3{ 300, 0, 60 } };
                    d.Update(1.0f / fps, hips, 3, 0, scale);
                    if (t > 3.0f) {
                        least = (std::min)(least, d.Speed());
                        most  = (std::max)(most, d.Speed());
                    }
                }
                const float real = swing * 6.2832f * 1.5f;
                CHECK(least > real * 0.75f - 0.1f && most < real * 1.05f + 0.1f && most >= was, "drive: %.0f units a second told as %.0f to %.0f at %.0f fps", real, least, most, fps);
                CHECK(swing == 0.0f || d.Way().y > 0.95f, "drive: and the way it pushes");
                was = most;
            }
        }
    }
}

// Hard swings far apart are hard ones; and a body thrown into a wall gives way smoothly (core/Way).
static void TestSlowSwings()
{
    for (const float fps : { 30.0f, 60.0f, 144.0f }) {
        Drive d;
        float least = 1e9f, after = 0.0f, t = 0.0f;
        for (int f = 0; f < static_cast<int>(fps * 26.0f); ++f, t += 1.0f / fps) {
            const float in   = std::fmod(t, 3.5f);   // one push of 60 units a second every three and a half seconds
            const float at   = t > 14.0f ? 0.0f : in < 0.15f ? 60.0f * in : (std::max)(9.0f - (in - 0.15f) * 6.0f, 0.0f);
            const Vec3  hips[2] = { { 0, 0, 60 }, { 0, -20.0f + at, 60 } };
            d.Update(1.0f / fps, hips, 2, 0, 1.0f);
            least = t > 5.0f && t < 14.0f ? (std::min)(least, d.Speed()) : least;
            after = d.Speed();
        }
        CHECK(least > 45.0f, "drive: slow and hard is hard between the swings too (%.0f at %.0f fps)", least, fps);
        CHECK(after < 5.0f, "drive: and forgotten when it is over (%.0f)", after);
        GiveWay g;
        float   left = 12.0f, was = 0.0f, most = 0.0f, took = 0.0f;
        for (; left > 0.3f && took < 2.0f; took += 1.0f / fps) {
            const float by = g.Update(1.0f / fps, left, 1.0f), v = by * fps;
            most           = (std::max)(most, (v - was) * fps / 30.0f);
            was            = v;
            left -= by;
        }
        CHECK(took < 0.5f && most < 40.0f && g.Lately(), "gives way: out in %.2f s, gathering speed by %.0f a thirtieth", took, most);
    }
}

// How strongly they move, felt at a wall (core/Bump).
static void TestBump()
{
    struct Out { float most = -99, least = 99, in = -99, sideways = 0; int hits = 0; float left = 0; };
    const auto run = [](float fps, float swing, float often, float strength, bool pushing, float give) {
        Out        o;
        Bump       bump;
        const float dt = 1.0f / fps;
        for (int f = 0; f < static_cast<int>(fps * 14.0f); ++f) {
            const float t = static_cast<float>(f) * dt;
            Vec3        hips[2] = { { 0, 0, 60 }, { 0, -20.0f + swing * std::sin(6.2832f * often * t), 60 } };
            const Vec3  carried{ 30.0f * t, 50.0f * t, 0 };   // (the scene's own travel is no push)
            hips[0] = hips[0] + carried;
            hips[1] = hips[1] + carried;
            Bump::Input in;
            in.dt       = dt;
            in.toward   = t < 10.0f ? Vec3{ 0, 1, 0 } : Vec3{};
            in.hips     = hips;
            in.count    = 2;
            in.front    = 0;
            in.gap      = { t < 10.0f, 0.0f, give };
            in.pushing  = pushing;
            in.strength = strength;
            const float at = bump.Update(in);
            if (t > 4.0f && t < 10.0f) {
                o.most  = (std::max)(o.most, at);
                o.least = (std::min)(o.least, at);
            }
            o.sideways = (std::max)(o.sideways, std::fabs(bump.By().x) + std::fabs(bump.By().z));
            o.left     = std::fabs(at);
        }
        o.hits = bump.Hits();
        return o;
    };
    for (const float fps : { 30.0f, 60.0f, 144.0f }) {
        const Out none = run(fps, 0, 1, 1, false, 4), soft = run(fps, 2, 1, 1, false, 4), mid = run(fps, 4, 1.5f, 1, false, 4), hard = run(fps, 7, 2.2f, 1, false, 4), off = run(fps, 7, 2.2f, 0, false, 4), held = run(fps, 0, 1, 1, true, 4);
        CHECK(none.most < 0.01f && none.hits == 0, "bump: nobody moves, nothing is bumped");
        CHECK(std::fabs(off.most) + std::fabs(off.least) < 0.01f, "bump: off is off");
        CHECK(mid.most - mid.least > (soft.most - soft.least) * 1.3f && hard.most - hard.least > (mid.most - mid.least) * 1.3f, "bump: the harder the farther at %.0f fps (%.1f %.1f %.1f)", fps, soft.most - soft.least, mid.most - mid.least, hard.most - hard.least);
        CHECK(mid.most > soft.most && hard.most > mid.most && hard.most <= 4.01f, "bump: and the deeper, never past what gives (%.1f %.1f %.1f)", soft.most, mid.most, hard.most);
        CHECK(hard.hits > 10 && hard.sideways < 0.01f && hard.left < 0.05f, "bump: it hits (%d), straight, and is back when taken away (%.2f)", hard.hits, hard.left);
        CHECK(held.most > 1.0f && held.most < 2.0f, "bump: pushed on it is held into it (%.1f)", held.most);
        CHECK(run(fps, 7, 2.2f, 1, true, 1).most <= 1.01f, "bump: a head hardly gives");
    }
}

int main()
{
    std::printf("bvh\n");
    TestBvh();
    std::printf("look\n");
    TestLook();
    std::printf("posture, trunk, arm\n");
    TestPostureAndTrunk();
    std::printf("scenarios\n");
    TestScenarios();
    std::printf("gait\n");
    TestGait();
    std::printf("joins\n");
    TestJoins();
    std::printf("shift\n");
    TestShift();
    std::printf("let go, next pose\n");
    TestLetGo();
    std::printf("stage fit\n");
    TestStageFit();
    std::printf("back rest\n");
    TestBackRest();
    std::printf("edge\n");
    TestEdge();
    std::printf("facing\n");
    TestFacing();
    std::printf("back crawl, planks, run\n");
    TestBackCrawl();
    TestOffTheEdge();
    std::printf("carried off what its hands are on\n");
    TestCarriedOff();
    std::printf("own side, forced\n");
    TestOwnSide();
    TestForced();
    TestTurnedAndHeld();
    std::printf("the way of a carried scene\n");
    TestWay();
    TestKeys();
    TestIni();
    TestHeadUp();
    std::printf("bodies and walls apart\n");
    TestApart();
    std::printf("soft parts at a wall\n");
    TestSoftBody();
    TestFramework();
    std::printf("bumped against a wall\n");
    TestBump();
    TestDrive();
    TestSlowSwings();
    std::printf("off a bed and onto it\n");
    TestLevel();
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
