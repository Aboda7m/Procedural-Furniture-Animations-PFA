#include "core/Way.h"

#include <algorithm>

namespace PFA::Core
{
    namespace
    {
        // How near a part may come: the margin, and pushed on, to its skin. The spine, the hips and the head bone are not in the
        // middle of the body: what counts is whether it is the front, the back or a side that comes first.
        float Margin(const WayBody& b, int k, const Vec3& a_dir, float a_margin)
        {
            if (b.press <= 0.0f) {
                return a_margin;
            }
            return a_margin + ((std::min)(TouchAt(b, k, a_dir), a_margin) - a_margin) * (std::min)(b.press, 1.0f);
        }
    }

    float TouchAt(const WayBody& b, int k, const Vec3& a_dir)
    {
        const float front = Len(b.forward) > 0.5f ? Dot(b.forward, a_dir) : 0.0f;
        return k == 0 ? (front > 0.5f ? 10.0f : front < -0.5f ? 9.0f : 12.0f) : k == 1 ? (front > 0.5f ? b.chest : front < -0.5f ? 8.0f : 14.0f) : (front > 0.5f ? 9.5f : 8.0f);
    }

    Vec3 KeepOff(IWorld& a_world, const WayBody& a_body, const Vec3& a_toward, float a_stepUp, float a_gives)
    {
        constexpr float kBack = 25.0f;   // looked for from this far on its free side
        Vec3            give;
        WayBody         b = a_body;
        b.press           = 1.0f;
        if (Len(a_toward) < 0.5f) {
            return give;
        }
        for (int k = 0; k < 3; ++k) {
            if (k > 0 && b.leans) {
                continue;
            }
            const float skin = (Margin(b, k, a_toward, 14.0f) - a_gives) * b.scale, back = kBack * b.scale;
            Vec3        from = b.part[k] - a_toward * back;
            from.z           = (std::max)(from.z, b.baseZ + (a_stepUp + 2.0f) * b.scale);
            const auto h     = a_world.Cast(from, a_toward, back + skin);
            if (!h.hit || std::fabs(h.normal.z) > 0.6f || h.dist < 1.0f) {
                continue;
            }
            const Vec3  n    = Norm(Vec3{ h.normal.x, h.normal.y, 0.0f });
            const float need = skin - Dot(b.part[k] - h.point, n);
            if (need > 0.0f && need < 40.0f * b.scale) {
                give = give + n * (std::max)(need - Dot(give, n), 0.0f);
            }
        }
        return give;
    }

    WayStop Clear(IWorld& a_world, const WayBody* a_bodies, int a_count, const Vec3& a_dir, float a_want, float a_margin, float a_stepUp)
    {
        WayStop out;
        out.allowed = a_want;
        for (int i = 0; i < a_count; ++i) {
            const WayBody& b      = a_bodies[i];
            for (int k = 0; k < 3; ++k) {
                const float margin = Margin(b, k, a_dir, a_margin) * b.scale;
                if (k > 0 && b.leans && Dot(a_dir, b.toward) > 0.5f) {
                    continue;   // the back rest says how near
                }
                // A chest or head that already reaches over or through something (leaning over a railing, a head past a
                // table's edge) has that thing between it and its own hips. Its ray would hit the thing's far side on the
                // way back and pin the scene there for good: such a part has no say.
                if (k > 0) {
                    const Vec3  v = b.part[k] - b.part[0];
                    const float l = Len(v);
                    if (l > 1.0f) {
                        const auto between = a_world.Cast(b.part[0], v * (1.0f / l), l);
                        if (between.hit && between.dist < l - 1.0f) {
                            continue;
                        }
                    }
                }
                Vec3 from    = b.part[k];
                from.z       = (std::max)(from.z, b.baseZ + (a_stepUp + 2.0f) * b.scale);   // what can be stepped over does not stop a low body
                // The margin is kept square to the face, not along the way: met at a slant, a wall was come up to nearer the
                // flatter the way went, and pushed on at it the scene crept into it sideways.
                const auto h = a_world.Cast(from, a_dir, a_want + margin * 5.0f);
                if (!h.hit) {
                    continue;
                }
                const Vec3  n{ h.normal.x, h.normal.y, 0.0f };
                const float square = Len(n) > 0.3f ? -Dot(Norm(n), a_dir) : 1.0f;   // 1: straight at it
                if (square < 0.2f && h.dist * square > margin * 0.8f) {
                    continue;   // as good as along it
                }
                const float keep = margin / std::clamp(square, 0.2f, 1.0f);
                if (h.dist > a_want + keep) {
                    continue;
                }
                // Already inside something (solid within the margin behind it as well as ahead): this part cannot be kept
                // out of it any more, and must not hold the scene in it. It has no say.
                if (h.dist < margin && a_world.Cast(from, a_dir * -1.0f, margin * 1.5f).hit) {
                    ++out.inside;
                    continue;
                }
                if (const float room = (std::max)(0.0f, h.dist - keep); room < out.allowed) {
                    out.allowed = room;
                    out.body    = i;
                    out.part    = k;
                    out.dist    = h.dist;
                    out.face    = Len(n) > 0.3f ? Norm(n) : Vec3{};
                }
            }
        }
        return out;
    }

    namespace
    {
        WayAnswer Ask(const WayInput& in, const Level& a_level, const Vec3& a_dir, float a_step, bool a_beside)
        {
            WayAnswer   out;
            const float hardly = a_step * 0.25f;
            out.dir            = a_dir;
            out.step           = a_step;
            if (in.count > 0) {
                out.solid = Clear(*in.seen, in.bodies, in.count, a_dir, a_step, in.margin, in.stepUp);
                out.step  = out.solid.allowed;
                out.why   = out.step < hardly ? WayWhy::kSolid : WayWhy::kOpen;
            }
            // a body that lies: the side of a bed is lower than those rays look
            if (in.lie) {
                Level::Input li;
                li.world  = in.ground;
                li.bodies = in.lie;
                li.count  = in.lieCount;
                li.scale  = in.scale;
                li.least  = in.restStep;
                Vec3 face;
                if (const float side = a_level.Room(li, a_dir, &face); side < out.step) {
                    out.step       = side;
                    out.solid.face = face;
                    if (out.step < hardly) {
                        out.face = true;
                        out.why  = WayWhy::kSide;
                    }
                }
            }
            // a back rest: no nearer than that body's head and back allow (it rises as the scene comes on); the edge of a
            // bed or a table top: no further than what must stay on it may go
            for (int i = 0; i < in.roomCount; ++i) {
                const WayRoom& r      = in.rooms[i];
                const float    toward = Dot(a_dir, r.toward);
                if (toward <= 0.1f) {
                    continue;
                }
                // (going round something is no way over an edge, however slowly)
                const float may = a_beside && r.room < 2.0f * in.scale ? 0.0f : (std::max)(r.room, 0.0f) / toward;
                if (may < out.step) {
                    out.step = may;
                    if (out.step < hardly) {
                        out.edge = out.edge || r.kind == RoomKind::kEdge;
                        out.face = out.face || r.kind == RoomKind::kFace;
                        out.why  = WayWhy::kRoom;
                        out.room = i;
                    }
                }
            }
            // the ground under the scene's middle after the step: anything up to a step's height is climbed or stepped down
            // (kerbs, stairs); a higher face or a drop is not. A scene with a body lying on what it is on stays on that:
            // off a bed's side the ground is a bed's height lower, which is a step a walking scene takes.
            if (out.step > 0.0f && in.haveGround) {
                const float k = in.scale, up = (in.resting ? (std::min)(in.stepUp, in.restStep) : in.stepUp) * k,
                            down  = (in.resting ? (std::min)(in.stepDown, in.restStep) : in.stepDown) * k;
                const Vec3  at    = in.middle + a_dir * out.step;
                const auto  there = in.ground->Cast(at + Vec3{ 0, 0, up + 30.0f * k }, Vec3{ 0, 0, -1 }, up + down + 60.0f * k);
                const float by    = there.hit ? there.point.z - in.middle.z : 0.0f;
                out.height        = std::fabs(by) / k;
                if (!there.hit || by < -down) {
                    out.why  = there.hit ? WayWhy::kDown : WayWhy::kNoGround;
                    out.edge = in.resting;
                    out.step = 0.0f;
                } else if (by > up) {
                    out.why  = WayWhy::kUp;
                    out.face = in.resting;
                    out.step = 0.0f;
                } else {
                    out.groundKnown = true;
                    out.groundThere = there.point.z;
                }
            }
            return out;
        }
    }

    WayAnswer Step(const WayInput& in, const Level& a_level, const Vec3& a_dir, float a_step, int& a_side)
    {
        const WayAnswer first = Ask(in, a_level, a_dir, a_step, false);
        const bool      hold  = first.why == WayWhy::kRoom && first.room >= 0 && in.rooms[first.room].kind == RoomKind::kHold;
        const bool      drop  = first.why == WayWhy::kDown || first.why == WayWhy::kNoGround;
        if (first.why == WayWhy::kOpen || !in.round || first.edge || hold || drop) {
            return first;   // (at an edge it waits: asked on, it goes off it; a hand lets go)
        }
        WayAnswer  best;
        // Along the very face that is met, when that is open; else the nearest way beside it that does not go into it.
        const Vec3 face = first.why == WayWhy::kSolid || first.why == WayWhy::kSide ? first.solid.face : Vec3{};
        const auto ask  = [&](const Vec3& d, float a_want) {
            if (Dot(d, face) < -0.01f) {
                return 0.0f;
            }
            best = Ask(in, a_level, d, a_want, true);
            return best.step;
        };
        WayRound way;
        if (const Vec3 along = a_dir - face * Dot(a_dir, face); Len(face) > 0.5f && Len(along) > 0.2f) {
            const float part = Len(along);
            const Vec3  d    = along * (1.0f / part);
            const float go   = a_step * (std::max)(part, 0.5f);   // (pushed nearly straight at it, still at half the pace: in a narrow room it is the way out)
            if (const float can = ask(d, go); can >= 0.8f * go) {
                way = { d, can, Deg(std::acos((std::min)(part, 1.0f))) };
            }
        }
        if (way.turned <= 0.0f) {
            way = Round(a_dir, a_step, a_side, ask);
        }
        if (way.turned <= 0.0f) {
            return first;
        }
        best.dir    = way.dir;
        best.step   = way.step;
        best.turned = way.turned;
        best.why    = first.why;
        best.solid  = first.solid;
        best.room   = first.room;
        best.height = first.height;
        best.edge   = false;
        best.face   = first.face && way.turned >= 45.0f;   // pushed more against it than along it
        return best;
    }
}
