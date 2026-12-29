#include "core/Scan.h"

namespace PFA::Core
{
    const char* ToString(Ahead a_kind)
    {
        switch (a_kind) {
        case Ahead::kTop:
            return "top";
        case Ahead::kWall:
            return "wall";
        case Ahead::kBars:
            return "bars";
        default:
            return "nothing";
        }
    }

    namespace
    {
        Vec3 LevelNormal(const Vec3& a_normal, const Vec3& a_forward)
        {
            Vec3 n{ a_normal.x, a_normal.y, 0.0f };
            if (Len(n) < 0.35f || Dot(Norm(n), a_forward) > -0.2f) {  // a sloped or sideways face: square to the actor
                return a_forward * -1.0f;
            }
            return Norm(n);
        }
    }

    ScanResult Classify(const std::vector<RaySample>& a_fan, const std::vector<RaySample>& a_column, float a_shoulderZ, const Vec3& a_forward,
        const ScanParams& a_params)
    {
        ScanResult out;
        // ── bars: runs of near fan hits with air between them, every run narrow ──
        float fanMin = 1e9f;
        for (const auto& s : a_fan) {
            if (s.hit && s.dist <= a_params.range) {
                fanMin = (std::min)(fanMin, s.dist);
            }
        }
        const auto nearFan = [&](const RaySample& s) { return s.hit && s.dist <= fanMin + a_params.sameFace; };
        struct Run
        {
            std::size_t first, last;
        };
        std::vector<Run> runs;
        for (std::size_t i = 0; i < a_fan.size(); ++i) {
            if (!nearFan(a_fan[i])) {
                continue;
            }
            if (!runs.empty() && runs.back().last + 1 == i) {
                runs.back().last = i;
            } else {
                runs.push_back({ i, i });
            }
        }
        // (One is enough: a pole by itself. Taken for a wall, because the rays up the middle all hit it, it had both hands
        // feel their way sideways to it, over the middle of the chest.)
        bool narrow = !runs.empty();
        for (const auto& r : runs) {
            const bool atEdge = r.first == 0 || r.last + 1 == a_fan.size();  // cut off by the fan's end: width unknown
            if (static_cast<float>(r.last - r.first + 1) * a_params.fanStep > a_params.barWidth && !atEdge) {
                narrow = false;
            }
            if (atEdge && runs.size() == 1) {
                narrow = false;
            }
            if (atEdge && static_cast<float>(r.last - r.first + 1) * a_params.fanStep > a_params.barWidth * 2.0f) {
                narrow = false;
            }
        }
        if (narrow) {
            out.kind = Ahead::kBars;
            Vec3  normal{};
            for (const auto& r : runs) {
                Bar   b;
                float x = 0.0f;
                Vec3  p{};
                float nearest = 1e9f;
                for (std::size_t i = r.first; i <= r.last; ++i) {
                    x += a_fan[i].offset;
                    nearest = (std::min)(nearest, a_fan[i].dist);
                    p       = p + a_fan[i].point;
                    normal  = normal + a_fan[i].normal;
                }
                const float n = static_cast<float>(r.last - r.first + 1);
                b.x           = x / n;
                b.point       = p * (1.0f / n);   // the middle of the hits on this bar
                p             = b.point;
                b.halfWidth   = std::clamp(n * a_params.fanStep * 0.5f, 1.0f, a_params.barWidth * 0.5f);
                out.bars.push_back(b);
                if (nearest <= fanMin + 0.01f) {
                    out.facePoint = p;
                }
            }
            out.edgeDist   = fanMin;
            out.faceNormal = a_forward * -1.0f;  // bars are round: their own normals point everywhere
            return out;
        }

        // ── wall or top, from the column ──
        float colMin = 1e9f;
        for (const auto& s : a_column) {
            if (s.hit && s.dist <= a_params.range) {
                colMin = (std::min)(colMin, s.dist);
            }
        }
        if (colMin > 1e8f) {
            return out;
        }
        const auto nearCol = [&](const RaySample& s) { return s.hit && s.dist <= colMin + a_params.sameFace; };
        int upper = 0, upperHit = 0;
        const RaySample* chest = nullptr;
        const RaySample* highest = nullptr;
        const RaySample* nearest = nullptr;
        for (const auto& s : a_column) {
            const bool h = nearCol(s);
            if (s.offset >= a_shoulderZ - 5.0f && s.offset <= a_shoulderZ + 25.0f) {
                ++upper;
                upperHit += h ? 1 : 0;
                if (h && (!chest || std::fabs(s.offset - a_shoulderZ) < std::fabs(chest->offset - a_shoulderZ))) {
                    chest = &s;
                }
            }
            if (h && (!highest || s.offset > highest->offset)) {
                highest = &s;
            }
            if (h && (!nearest || s.dist < nearest->dist)) {
                nearest = &s;
            }
        }
        if (upper >= 2 && upperHit == upper && chest) {
            out.kind       = Ahead::kWall;
            out.facePoint  = chest->point;
            out.faceNormal = LevelNormal(chest->normal, a_forward);
            out.edgeDist   = chest->dist;
            return out;
        }
        if (highest && highest->offset < a_shoulderZ + 25.0f) {
            out.kind         = Ahead::kTop;
            out.facePoint    = nearest->point;
            out.faceNormal   = LevelNormal(nearest->normal, a_forward);
            out.edgeDist     = nearest->dist;
            out.topProbeZ    = highest->offset + 10.0f;
            out.topProbeDist = highest->dist + 6.0f;
        }
        return out;
    }

    Env Look(IWorld& a_world, const Vec3& a_origin, const Vec3& a_forward, float a_scale, float a_shoulderZ, const ScanParams& a_params)
    {
        Env        env;
        const Vec3 right{ a_forward.y, -a_forward.x, 0.0f };
        const auto cast = [&](float a_x, float a_z, float a_offset) {
            RaySample  s;
            s.offset       = a_offset;
            const Vec3 from = a_origin + right * (a_x * a_scale) + Vec3{ 0, 0, a_z * a_scale };
            const auto h    = a_world.Cast(from, a_forward, a_params.range * a_scale);
            ++env.rays;
            if (h.hit) {
                ++env.hits;
                s.hit    = true;
                s.dist   = h.dist / a_scale;
                s.point  = h.point;
                s.normal = h.normal;
            }
            return s;
        };
        std::vector<RaySample> fan, column;
        const float fanZ = (std::max)(a_shoulderZ, 12.0f);
        for (float x = -42.0f; x <= 42.01f; x += a_params.fanStep) {
            fan.push_back(cast(x, fanZ, x));
        }
        for (float z = 10.0f; z <= 130.01f; z += 10.0f) {
            column.push_back(cast(0.0f, z, z));
        }
        const auto r   = Classify(fan, column, a_shoulderZ, a_forward, a_params);
        env.kind       = r.kind;
        env.facePoint  = r.facePoint;
        env.faceNormal = r.faceNormal;
        env.bars       = r.bars;
        if (r.kind == Ahead::kBars && r.bars.size() == 1) {   // a pole goes on up and down; the corner of a cup does not
            const float x = Dot(r.bars[0].point - a_origin, right) / a_scale;
            for (const float up : { -12.0f, 12.0f }) {
                const auto s = cast(x, fanZ + up, x);
                if (!s.hit || std::fabs(s.dist - r.edgeDist) > a_params.sameFace) {
                    env.kind = Ahead::kNone;
                    env.bars.clear();
                    break;
                }
            }
        }
        if (r.kind == Ahead::kTop) {
            const Vec3 from = a_origin + a_forward * (r.topProbeDist * a_scale) + Vec3{ 0, 0, r.topProbeZ * a_scale };
            const auto h    = a_world.Cast(from, Vec3{ 0, 0, -1 }, (r.topProbeZ + 5.0f) * a_scale);
            ++env.rays;
            if (h.hit && h.point.z > a_origin.z + 2.0f * a_scale) {
                env.topZ = h.point.z;
            } else {
                env.kind = Ahead::kNone;  // nothing to put a hand on behind that edge
            }
        }
        return env;
    }
}
