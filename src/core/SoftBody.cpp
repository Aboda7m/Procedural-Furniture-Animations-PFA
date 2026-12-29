#include "core/SoftBody.h"

#include <algorithm>
#include <cmath>

namespace PFA::Core
{
    bool TouchOf(IWorld& a_world, const Vec3& a_root, const Vec3& a_end, const Vec3& a_bone, float a_reach, Vec3& a_point, Vec3& a_normal)
    {
        const Vec3  line = a_end - a_root;
        const float t    = std::clamp(Dot(a_bone - a_root, line) / (std::max)(Dot(line, line), 1e-4f), 0.0f, 1.0f);
        const Vec3  from = a_root + line * t, v = a_bone - from;
        const float l    = Len(v);
        if (l < 0.5f) {
            return false;
        }
        // (met at a slant the surface is farther along the ray than it is from the bone)
        const Vec3 dir = v * (1.0f / l);
        const auto h   = a_world.Cast(from, dir, l + a_reach * 2.5f + 4.0f);
        if (!h.hit || Dot(h.normal, dir) > -0.25f) {
            return false;
        }
        a_point  = h.point;
        a_normal = Norm(h.normal);
        return true;
    }

    void SoftPress::Update(const std::vector<Xf>& a_bones, const std::vector<int>& a_of, const std::vector<SkinPoint>& a_skin, const std::vector<SoftBone>& a_pad, const SoftLimits& a_limits, float a_dt)
    {
        m_push.resize(a_pad.size());
        m_want.assign(a_pad.size(), {});
        m_rows.clear();
        m_deepest = m_left = 0.0f;
        bool any = false;
        for (std::size_t i = 0; i < a_pad.size(); ++i) {
            any = any || a_pad[i].touches;
        }
        if (any) {
            for (const SkinPoint& s : a_skin) {
                if (s.pad < 0 || !a_pad[static_cast<std::size_t>(s.pad)].touches) {
                    continue;
                }
                const SoftBone& f = a_pad[static_cast<std::size_t>(s.pad)];
                Vec3             p;
                Row              row;
                float            soft = 0.0f;
                row.normal = f.normal;
                for (int j = 0; j < 4; ++j) {
                    if (s.bone[j] < 0 || s.weight[j] <= 0.0f) {
                        continue;
                    }
                    const auto b = static_cast<std::size_t>(s.bone[j]);
                    p            = p + (QRot(a_bones[b].q, s.at[j] * a_bones[b].s) + a_bones[b].t) * s.weight[j];
                    if (const int o = a_of[b]; o >= 0) {
                        row.pad[row.count]    = o;
                        row.weight[row.count++] = s.weight[j];
                        soft += s.weight[j];
                        row.size += s.weight[j] * s.weight[j];
                    }
                }
                row.past = a_limits.skin - Dot(p - f.point, f.normal);
                // (far behind the surface is not in it: the back of a head against a post)
                if (row.count > 0 && row.past > 0.0f && row.past < 30.0f) {
                    // (skin that hangs on the leg or the trunk for the most part can't give way as soft tissue does: it asks for less,
                    // or the soft bones would be thrown about for nothing)
                    const float give = (std::min)(soft / a_limits.full, 1.0f);
                    if (give >= 1.0f) {   // (what is measured is soft tissue, not a leg)
                        m_deepest = (std::max)(m_deepest, row.past - a_limits.skin);
                        row.lacks = row.past;
                    }
                    row.past = (std::min)(row.past, a_limits.give * give * give);
                    m_rows.push_back(row);
                }
            }
            // The smallest pushes (least squares) that take every point out: each point in turn asks for what it still lacks and
            // gives back what others have made needless (Hildreth). Points with little soft tissue weight ask softly.
            for (int turn = 0; turn < 24 && !m_rows.empty(); ++turn) {
                float changed = 0.0f;
                for (Row& r : m_rows) {
                    float has = 0.0f;
                    for (int j = 0; j < r.count; ++j) {
                        has += r.weight[j] * Dot(m_want[static_cast<std::size_t>(r.pad[j])], r.normal);
                    }
                    const float by = (std::max)(r.by + (r.past - has - a_limits.soft * r.by) / (r.size + a_limits.soft), 0.0f), d = by - r.by;
                    if (d == 0.0f) {
                        continue;
                    }
                    r.by = by;
                    for (int j = 0; j < r.count; ++j) {
                        auto& w = m_want[static_cast<std::size_t>(r.pad[j])];
                        w       = w + r.normal * (d * r.weight[j]);
                    }
                    changed = (std::max)(changed, std::fabs(d) * r.size);
                }
                if (changed < 0.01f) {
                    break;
                }
            }
        }
        const float step = a_limits.speed * a_dt;
        for (std::size_t i = 0; i < m_push.size(); ++i) {
            Vec3& w = m_want[i];
            if (const float l = Len(w); l > a_limits.most) {
                w = w * (a_limits.most / l);
            }
            const Vec3  by = w - m_push[i];
            const float l  = Len(by);
            m_push[i]      = l <= step ? w : m_push[i] + by * (step / l);
        }
        for (const Row& r : m_rows) {
            float has = 0.0f;
            for (int j = 0; j < r.count; ++j) {
                has += r.weight[j] * Dot(m_push[static_cast<std::size_t>(r.pad[j])], r.normal);
            }
            m_left = (std::max)(m_left, r.lacks - has - a_limits.skin);
        }
    }
}
