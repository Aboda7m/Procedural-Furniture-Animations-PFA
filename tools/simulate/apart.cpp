// apart.cpp
// Bodies and walls kept apart, asked of the whole library: every stage is put down three times, turned and shifted at random,
// so that a wall, a corner or the side of a bed goes through it (core/Apart: FindWayOut), then turned right round where it
// stands (GiveToTurn), its arms and legs held at the wall all the while (Limbs).
//
//   g++ -std=c++20 -O1 -I src -I tools/simulate tools/simulate/apart.cpp src/core/*.cpp -o apart
//   ./apart <list.txt> <rows.csv>
//
// id,actors,place,parts through it,deepest,shift,parts after,deepest after,deepest while turned (trunk),turned (degrees of 360),
// hand frames through the wall by the animation,... as driven,deepest hand as driven,the same three for feet,most a limb was
// moved in a frame (units)
#include "common.h"
#include "core/Apart.h"
#include "core/Way.h"

#include <random>

struct Actor
{
    Clip        clip;
    Skeleton    sk;
    Vec3        offT;
    Quat        offQ;
    SolverState st;
    Feedback    fb;
    Command     cmd;
    Limbs       limbs;
    World       w, wc;
    Vec3        last[4];
    bool        have = false;
};

static std::size_t I(const Actor& A, int b) { return static_cast<std::size_t>(A.sk.id[static_cast<std::size_t>(b)]); }
static LevelBody BodyOf(const Actor& A, float a_base)
{
    LevelBody b;
    b.baseZ  = a_base;
    b.pelvis = A.w.p[I(A, kPelvis)];
    b.head   = A.w.p[I(A, kHead)];
    for (int s = 0; s < 2; ++s) {
        b.shoulder[s] = A.w.p[I(A, kUpperArm + s)];
        b.knee[s]     = A.w.p[I(A, kCalf + s)];
        b.foot[s]     = A.w.p[I(A, kFoot + s)];
    }
    return b;
}

int main(int argc, char** argv)
{
    if (argc < 3) {
        std::printf("usage: apart <list.txt> <rows.csv>\n");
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
        std::vector<Actor> first(parts.size() > 1 ? parts.size() - 1 : 0);
        bool               ok = !first.empty();
        for (std::size_t i = 0; i < first.size() && ok; ++i) {
            if (const auto at = parts[i + 1].rfind('@'); at != std::string::npos) {
                float side = 0, forward = 0, up = 0, turn = 0;
                if (std::sscanf(parts[i + 1].c_str() + at + 1, "%f,%f,%f,%f", &side, &forward, &up, &turn) == 4) {
                    first[i].offT = { side, forward, up };
                    first[i].offQ = QAxis({ 0, 0, 1 }, -Rad(turn));
                }
                parts[i + 1].resize(at);
            }
            auto& c = first[i].clip;
            ok      = Load(parts[i + 1].c_str(), c) && BuildSkeleton(first[i].sk, c.bones, c.parents.data(), [&](int k) { return std::string_view(c.names[static_cast<std::size_t>(k)]); });
        }
        if (!ok) {
            continue;
        }
        std::mt19937 random(static_cast<unsigned>(std::hash<std::string>{}(parts[0])));
        const auto   some = [&](float a, float b) { return std::uniform_real_distribution<float>(a, b)(random); };
        for (int place = 0; place < 3; ++place) {
            std::vector<Actor> actors = first;
            BoxWorld           world;
            world.boxes.push_back({ { -2000, 0, 0 }, { place == 1 ? 0.0f : 2000.0f, 20, 300 } });   // a wall (its free side: -y)
            if (place == 1) {
                world.boxes.push_back({ { 0, -2000, 0 }, { 20, 20, 300 } });   // ... and a corner
            } else if (place == 2) {
                world.boxes[1] = { { -80, 0, 0 }, { 80, 160, 38 } };           // the side of a bed
            }
            float yaw = some(-kPi, kPi);
            Vec3  pos;
            const auto pose = [&](float t, float dt) {
                const Quat turn = QAxis({ 0, 0, 1 }, yaw);
                for (auto& A : actors) {
                    A.cmd.modelToWorld.q = QNorm(QMul(turn, A.offQ));
                    A.cmd.modelToWorld.t = QRot(turn, A.offT) + pos;
                    A.cmd.hasFloor       = true;
                    thread_local Pose p, clip;
                    Sample(A.clip, t, clip);
                    p = clip;
                    Solve(A.sk, p, A.cmd, A.st, A.fb, dt);
                    Pose game = clip;
                    if (Writes(A.st)) {
                        for (int b = 0; b < kBoneCount; ++b) {
                            const int i = A.sk.id[static_cast<std::size_t>(b)];
                            if (i >= 0 && Writes(A.st, b)) {
                                game.r[static_cast<std::size_t>(i)] = p.r[static_cast<std::size_t>(i)];
                            }
                        }
                    }
                    const Frame f{ A.cmd.modelToWorld.q, A.cmd.modelToWorld.t };
                    Fk(A.sk, game, f, A.w);
                    Fk(A.sk, clip, f, A.wc);
                }
            };
            pose(0.0f, 1.0f / 30.0f);
            // the middle of the bodies a little on the free side of the wall, up to 25 units from it
            Vec3  mid;
            float count = 0;
            for (const auto& A : actors) {
                for (int b : { kPelvis, kSpine2, kHead, kCalf, kCalfR }) {
                    mid = mid + A.w.p[I(A, b)];
                    count += 1.0f;
                }
            }
            mid = mid * (1.0f / count);
            pos = pos + Vec3{ (place == 1 ? some(-45, -15) : some(-20, 20)) - mid.x, some(-25, -3) - mid.y, 0 };
            pose(0.0f, 1.0f / 30.0f);
            const auto bodies = [&] {
                std::vector<LevelBody> b;
                for (const auto& A : actors) {
                    b.push_back(BodyOf(A, A.offT.z));
                }
                return b;
            };
            const auto deep = [&](const Vec3& p) {
                float d = 0.0f;
                for (std::size_t i = 1; i < world.boxes.size(); ++i) {
                    const auto& b = world.boxes[i];
                    if (p.z < b.hi.z && p.x > b.lo.x && p.x < b.hi.x) {   // (behind a wall is past it, however thin it is)
                        d = (std::max)(d, place == 2 ? (std::min)(p.y - b.lo.y, b.hi.y - p.y) : i == 1 ? p.y : 0.0f);
                    }
                    if (place == 1 && i == 2) {
                        d = (std::max)(d, p.x);
                    }
                }
                return d;
            };
            const auto through = [&](float& a_deep) {
                int c  = 0;
                a_deep = 0.0f;
                for (const auto& b : bodies()) {
                    for (const Vec3& p : { b.pelvis, (b.shoulder[0] + b.shoulder[1]) * 0.5f, b.head, b.knee[0], b.knee[1], b.foot[0], b.foot[1] }) {
                        const float d = deep(p);
                        a_deep        = (std::max)(a_deep, d);
                        c += d > 0.5f;
                    }
                }
                return c;
            };
            float     was = 0, is = 0;
            const int before = through(was);
            const auto b0    = bodies();
            const auto way   = FindWayOut(world, b0.data(), static_cast<int>(b0.size()), 1.0f);
            pos              = pos + way.by;
            pose(0.0f, 1.0f / 30.0f);
            const int after = through(is);
            // turned right round
            float trunk = 0, turned = 0, moved = 0, handDeep = 0, footDeep = 0;
            int   handClip = 0, handNow = 0, footClip = 0, footNow = 0;
            const float dt = 1.0f / 30.0f;
            for (float t = 0.0f; t < 9.0f && turned < 360.0f && after == 0; t += dt) {
                const auto b = bodies();
                Vec3       pivot;
                for (const auto& A : actors) {
                    pivot = pivot + A.cmd.modelToWorld.t;
                }
                pivot            = pivot * (1.0f / static_cast<float>(actors.size()));
                const float by   = Rad(45.0f) * dt;
                Vec3        give = GiveToTurn(world, b.data(), static_cast<int>(b.size()), pivot, by, 1.0f);
                const float all  = Len(give);
                give             = all > 2.5f ? give * (2.5f / all) : give;   // (as game/SceneMode: it gives way first, and turns once there is room)
                std::vector<WayBody> wb;
                for (const auto& x : b) {
                    wb.push_back({ { x.pelvis, (x.shoulder[0] + x.shoulder[1]) * 0.5f, x.head }, x.baseZ, 1.0f, false, {}, {}, 1.0f });
                }
                const float g  = Len(give);
                const bool  go = (g < 0.01f || Clear(world, wb.data(), static_cast<int>(wb.size()), give * (1.0f / g), g, 14.0f, 10.0f).allowed > 0.9f * g);
                if (go) {
                    const bool turns = all < 2.5f;
                    const Quat q     = QAxis({ 0, 0, 1 }, turns ? by : 0.0f);
                    pos              = pivot + QRot(q, pos - pivot) + give;
                    yaw += turns ? by : 0.0f;
                    turned += turns ? 45.0f * dt : 0.0f;
                }
                pose(t, dt);
                for (auto& A : actors) {
                    for (int p : { kPelvis, kSpine2, kHead }) {
                        trunk = (std::max)(trunk, deep(A.w.p[I(A, p)]));
                    }
                    const int ends[4] = { kHand, kHandR, kFoot, kFootR };
                    for (int i = 0; i < 4; ++i) {
                        const Vec3  p = A.w.p[I(A, ends[i])], c = A.wc.p[I(A, ends[i])], rel = A.fb.body.ToBody(p) - A.fb.body.ToBody(c);
                        const float d = deep(p), dc = deep(c);
                        (i < 2 ? handClip : footClip) += dc > 1.0f;
                        (i < 2 ? handNow : footNow) += d > 1.0f;
                        float& most = i < 2 ? handDeep : footDeep;
                        most        = (std::max)(most, d);
                        moved       = A.have ? (std::max)(moved, Len(rel - A.last[i])) : moved;
                        A.last[i]   = rel;
                        if (std::getenv("PFA_LOG") && i < 2 && d > 3.0f && std::fmod(t, 0.5f) < dt) {
                            const Vec3 S = A.w.p[I(A, kUpperArm + i)];
                            std::printf("place %d t %.1f turned %.0f hand %d: deep %.1f clip %.1f shoulder deep %.1f | driven %d weight %.2f target deep %.1f arm %.2f shoulder (%.0f %.0f %.0f) hand (%.0f %.0f %.0f)\n", place, t, turned, i, d, dc, deep(S), A.cmd.hand[i].drive, A.st.armWeight[i], deep(A.cmd.hand[i].target), Len(p - S) / A.fb.armLength[i], S.x, S.y, S.z, p.x, p.y, p.z);
                        }
                    }
                    A.have = true;
                    Command next;
                    next.hasFloor = true;
                    A.limbs.Update({ &A.fb, &world, dt, { false, false }, true, A.offT.z }, next);
                    A.cmd = next;
                }
            }
            std::fprintf(out, "%s,%zu,%d,%d,%.1f,%.1f,%d,%.1f,%.1f,%.0f,%d,%d,%.1f,%d,%d,%.1f,%.1f\n", parts[0].c_str(), actors.size(), place, before, was, Len(way.by), after, is, trunk, turned, handClip, handNow, handDeep, footClip, footNow, footDeep, moved);
        }
    }
    std::fclose(out);
}
