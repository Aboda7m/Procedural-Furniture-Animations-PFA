// soft_demo.cpp
// Soft parts at a surface (core/SoftBody) without the game and without anybody's body mesh: a made-up mound of skin on two soft
// bones that swing on springs of their own (what HDT-SMP or CBPC does in the game), carried into a wall, rocked there, held still
// and taken away. For every depth and frame rate it says how deep the skin is in the wall with nothing done and with core/SoftBody.
//
//   g++ -std=c++20 -O1 -I src -I tools/simulate tools/simulate/soft_demo.cpp src/core/*.cpp -o soft_demo
//   ./soft_demo [frames.csv]        PFA_GIVE=5: units the skin may be pressed in; PFA_SPRING=2.5: swings a second; PFA_DAMP=0.15
//
// Exit code 1 when a limit at the bottom of this file is broken. The springs are a stand-in: they are not either engine's own motion.
#include "common.h"
#include "core/SoftBody.h"

struct Swinging   // a bone on its place, one second-order spring
{
    Vec3 at, speed;
    void Step(const Vec3& a_to, float a_often, float a_damp, float a_dt)
    {
        const float w = 6.2832f * a_often;
        for (int i = 0; i < 4; ++i) {   // (small steps: the same swing at any frame rate)
            const float h = a_dt * 0.25f;
            speed = speed + ((a_to - at) * (w * w) - speed * (2.0f * a_damp * w)) * h;
            at    = at + speed * h;
        }
    }
};

struct Result
{
    float plain = 0, left = 0, push = 0, shake = 0, after = 0;
};

static float Option(const char* a_name, float a_else)
{
    const char* v = std::getenv(a_name);
    return v ? static_cast<float>(std::atof(v)) : a_else;
}

static Result Run(float a_depth, float a_fps, std::FILE* a_out)
{
    BoxWorld world;
    world.boxes.push_back({ { -500, 0, 0 }, { 500, 20, 300 } });   // a wall with its face at y = 0; the room is at y < 0
    const Vec3 root{ 0, -14, 70 }, end{ 0, -14, 120 };             // the line inside the trunk that the soft part hangs on
    const Vec3 rest[3] = { { 0, -14, 100 }, { 0, -9, 100 }, { 0, -5, 99 } };   // trunk, soft bone near it, soft bone at the tip
    std::vector<SkinPoint> skin;
    std::vector<Vec3>      points;
    for (int x = -4; x <= 4; ++x) {
        for (int z = -4; z <= 4; ++z) {
            const float r2 = static_cast<float>(x * x + z * z);
            if (r2 > 17.0f) {
                continue;
            }
            const Vec3  p{ static_cast<float>(x) * 1.8f, -0.45f * r2, 99.0f + static_cast<float>(z) * 1.8f };
            const float soft = 0.55f * (1.0f - r2 / 22.0f), tip = soft * 0.55f;
            const float w[3] = { 1.0f - soft, soft - tip, tip };
            SkinPoint   s;
            for (int j = 0; j < 3; ++j) {
                s.bone[j]   = j;
                s.weight[j] = w[j];
                s.at[j]     = p - rest[j];
            }
            s.pad = tip > soft - tip ? 1 : 0;
            skin.push_back(s);
            points.push_back(p);
        }
    }
    const std::vector<int> of{ -1, 0, 1 };
    SoftLimits             limits;
    limits.give = Option("PFA_GIVE", limits.give);
    const float often = Option("PFA_SPRING", 2.5f), damp = Option("PFA_DAMP", 0.15f), dt = 1.0f / a_fps;

    std::vector<SoftBone> pads(2);
    pads[0].reach = pads[1].reach = 7.0f;
    std::vector<Xf> bones(3);
    SoftPress       press;
    Swinging          spring[2];
    Vec3            lastPush[2];
    Result          r;
    for (int j = 0; j < 2; ++j) {
        spring[j].at = rest[j + 1] + Vec3{ 0, -20, 0 };
    }
    for (int f = 0; f < static_cast<int>(9.0f * a_fps); ++f) {
        const float t = static_cast<float>(f) * dt;
        // in over one second, rocked for three, still for three, away
        const float go   = std::clamp(t, 0.0f, 1.0f);
        const float rock = t > 1.0f && t < 4.0f ? 2.0f * std::sin(6.2832f * 1.5f * (t - 1.0f)) : 0.0f;
        const Vec3  body{ 0, t < 7.0f ? -20.0f + (a_depth + 20.0f) * go + rock : a_depth - 40.0f * (t - 7.0f), 0 };
        bones[0].t = rest[0] + body;
        for (int j = 0; j < 2; ++j) {
            spring[j].Step(rest[j + 1] + body, often, damp, dt);
            bones[static_cast<std::size_t>(j) + 1].t = spring[j].at;
            auto& p = pads[static_cast<std::size_t>(j)];
            p.touches = TouchOf(world, root + body, end + body, spring[j].at, p.reach, p.point, p.normal);
        }
        press.Update(bones, of, skin, pads, limits, dt);
        const Vec3 push[3] = { {}, press.Push(0), press.Push(1) };
        float      plain = -1e9f, left = -1e9f;
        for (const auto& s : skin) {
            Vec3 a, b;
            for (int j = 0; j < 3; ++j) {
                const Vec3 at = bones[static_cast<std::size_t>(j)].t + s.at[j];
                a = a + at * s.weight[j];
                b = b + (at + push[j]) * s.weight[j];
            }
            plain = (std::max)(plain, a.y);
            left  = (std::max)(left, b.y);
        }
        if (a_out) {
            std::fprintf(a_out, "%.0f,%.0f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f\n", a_depth, a_fps, t, body.y, plain, left, -push[1].y, -push[2].y);
        }
        if (t > 1.3f && t < 7.0f) {
            r.plain = (std::max)(r.plain, plain);
            r.left  = (std::max)(r.left, left);
            r.push  = (std::max)({ r.push, Len(push[1]), Len(push[2]) });
        }
        if (t > 6.0f && t < 7.0f) {   // still for two seconds by now: whatever moves is the push itself
            r.shake = (std::max)({ r.shake, Len(push[1] - lastPush[0]), Len(push[2] - lastPush[1]) });
        }
        r.after     = t > 8.0f ? (std::max)({ r.after, Len(push[1]), Len(push[2]) }) : 0.0f;
        lastPush[0] = push[1];
        lastPush[1] = push[2];
    }
    return r;
}

int main(int argc, char** argv)
{
    std::FILE* out = argc > 1 ? std::fopen(argv[1], "w") : nullptr;
    if (out) {
        std::fprintf(out, "depth,fps,time,body,plain,left,push1,push2\n");
    }
    int bad = 0;
    std::printf("soft parts at a wall, units      deepest skin        most a bone   moves while   push left\n");
    std::printf("body in   frames/s        nothing done   core/SoftBody   is pushed    it is still   when away\n");
    for (const float depth : { 1.0f, 3.0f, 5.0f, 8.0f }) {
        for (const float fps : { 30.0f, 60.0f, 144.0f }) {
            const Result r = Run(depth, fps, out);
            // what must hold: better than nothing, no trembling, a limit to the push, free when away
            const bool ok = r.left < r.plain && r.shake < 0.05f && r.push <= SoftLimits{}.most + 0.01f && r.after < 0.001f;
            bad += ok ? 0 : 1;
            std::printf("%7.0f %10.0f %19.1f %15.1f %11.1f %14.3f %11.3f%s\n", depth, fps, r.plain, r.left, r.push, r.shake, r.after, ok ? "" : "   <- not good");
        }
    }
    if (out) {
        std::fclose(out);
    }
    return bad ? 1 : 0;
}
