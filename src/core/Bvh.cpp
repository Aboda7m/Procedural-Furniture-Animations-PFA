#include "core/Bvh.h"

#include <array>
#include <numeric>

namespace PFA::Core
{
    namespace
    {
        constexpr std::uint32_t kLeaf = 6;

        Vec3 Min(const Vec3& a, const Vec3& b) { return { (std::min)(a.x, b.x), (std::min)(a.y, b.y), (std::min)(a.z, b.z) }; }
        Vec3 Max(const Vec3& a, const Vec3& b) { return { (std::max)(a.x, b.x), (std::max)(a.y, b.y), (std::max)(a.z, b.z) }; }
        float Axis(const Vec3& v, int a) { return a == 0 ? v.x : a == 1 ? v.y : v.z; }

        // slab test: does the segment o + d*t, t in [t0, t1], touch the box?
        bool HitsBox(const Vec3& o, const Vec3& inv, const Vec3& lo, const Vec3& hi, float t0, float t1)
        {
            for (int a = 0; a < 3; ++a) {
                float n = (Axis(lo, a) - Axis(o, a)) * Axis(inv, a);
                float f = (Axis(hi, a) - Axis(o, a)) * Axis(inv, a);
                if (n > f) {
                    std::swap(n, f);
                }
                t0 = (std::max)(t0, n);
                t1 = (std::min)(t1, f);
                if (t0 > t1) {
                    return false;
                }
            }
            return true;
        }
    }

    std::size_t TriMesh::Build(std::vector<Vec3> a_positions, const std::uint16_t* a_indices, std::size_t a_triangles)
    {
        m_pos = std::move(a_positions);
        m_tris.clear();
        m_nodes.clear();
        m_tris.reserve(a_triangles * 3);
        std::vector<Vec3> centres;
        centres.reserve(a_triangles);
        for (std::size_t i = 0; i < a_triangles; ++i) {
            const std::uint32_t a = a_indices[i * 3], b = a_indices[i * 3 + 1], c = a_indices[i * 3 + 2];
            if (a >= m_pos.size() || b >= m_pos.size() || c >= m_pos.size()) {
                continue;
            }
            const Vec3& A = m_pos[a];
            const Vec3& B = m_pos[b];
            const Vec3& C = m_pos[c];
            if (!Finite(A) || !Finite(B) || !Finite(C) || Len(Cross(B - A, C - A)) < 1e-6f) {
                continue;
            }
            m_tris.insert(m_tris.end(), { a, b, c });
            centres.push_back((A + B + C) * (1.0f / 3.0f));
        }
        if (m_tris.empty()) {
            return 0;
        }
        m_nodes.reserve(centres.size() / 2 + 8);
        m_nodes.push_back({ {}, {}, 0, static_cast<std::uint32_t>(centres.size()) });
        Split(0, centres, 0);
        return centres.size();
    }

    void TriMesh::Split(std::uint32_t a_node, std::vector<Vec3>& a_centres, int a_depth)
    {
        const std::uint32_t first = m_nodes[a_node].first, count = m_nodes[a_node].count;
        Vec3 lo{ 1e30f, 1e30f, 1e30f }, hi{ -1e30f, -1e30f, -1e30f }, clo = lo, chi = hi;
        for (std::uint32_t i = first; i < first + count; ++i) {
            for (int k = 0; k < 3; ++k) {
                lo = Min(lo, m_pos[m_tris[i * 3 + k]]);
                hi = Max(hi, m_pos[m_tris[i * 3 + k]]);
            }
            clo = Min(clo, a_centres[i]);
            chi = Max(chi, a_centres[i]);
        }
        m_nodes[a_node].lo = lo;
        m_nodes[a_node].hi = hi;
        if (count <= kLeaf || a_depth > 40) {
            return;
        }
        const Vec3 ext = chi - clo;
        const int  axis = ext.x >= ext.y && ext.x >= ext.z ? 0 : ext.y >= ext.z ? 1 : 2;
        if (Axis(ext, axis) < 1e-5f) {
            return;  // all centres in one spot: stays a leaf
        }
        const float mid = (Axis(clo, axis) + Axis(chi, axis)) * 0.5f;
        std::uint32_t i = first, j = first + count;
        while (i < j) {
            if (Axis(a_centres[i], axis) < mid) {
                ++i;
            } else {
                --j;
                std::swap(a_centres[i], a_centres[j]);
                for (int k = 0; k < 3; ++k) {
                    std::swap(m_tris[i * 3 + k], m_tris[j * 3 + k]);
                }
            }
        }
        if (i == first || i == first + count) {
            i = first + count / 2;  // the split put everything on one side: halve by order instead
        }
        const auto left = static_cast<std::uint32_t>(m_nodes.size());
        m_nodes.push_back({ {}, {}, first, i - first });
        m_nodes.push_back({ {}, {}, i, first + count - i });
        m_nodes[a_node].first = left;
        m_nodes[a_node].count = 0;
        Split(left, a_centres, a_depth + 1);
        Split(left + 1, a_centres, a_depth + 1);
    }

    MeshHit TriMesh::Cast(const Vec3& a_from, const Vec3& a_to, float a_tMin, float a_tMax) const
    {
        MeshHit out;
        if (m_nodes.empty()) {
            return out;
        }
        const Vec3 d = a_to - a_from;
        const auto inv1 = [](float v) { return std::fabs(v) > 1e-12f ? 1.0f / v : (v < 0.0f ? -1e12f : 1e12f); };
        const Vec3 inv{ inv1(d.x), inv1(d.y), inv1(d.z) };
        float      best = a_tMax;
        std::array<std::uint32_t, 96> stack{};
        int        top = 0;
        stack[top++]   = 0;
        while (top > 0) {
            const Node& n = m_nodes[stack[--top]];
            if (!HitsBox(a_from, inv, n.lo, n.hi, a_tMin, best)) {
                continue;
            }
            if (n.count == 0) {
                if (top + 2 <= static_cast<int>(stack.size())) {
                    stack[top++] = n.first;
                    stack[top++] = n.first + 1;
                }
                continue;
            }
            for (std::uint32_t i = n.first; i < n.first + n.count; ++i) {
                // Moeller-Trumbore, both faces
                const Vec3& A  = m_pos[m_tris[i * 3]];
                const Vec3  e1 = m_pos[m_tris[i * 3 + 1]] - A, e2 = m_pos[m_tris[i * 3 + 2]] - A;
                const Vec3  p  = Cross(d, e2);
                const float det = Dot(e1, p);
                if (std::fabs(det) < 1e-12f) {
                    continue;
                }
                const float idet = 1.0f / det;
                const Vec3  s    = a_from - A;
                const float u    = Dot(s, p) * idet;
                if (u < -1e-5f || u > 1.00001f) {
                    continue;
                }
                const Vec3  q = Cross(s, e1);
                const float v = Dot(d, q) * idet;
                if (v < -1e-5f || u + v > 1.00001f) {
                    continue;
                }
                const float t = Dot(e2, q) * idet;
                if (t < a_tMin || t > best) {
                    continue;
                }
                best         = t;
                out.hit      = true;
                out.t        = t;
                out.triangle = i;
                Vec3 nrm     = Norm(Cross(e1, e2));
                out.normal   = Dot(nrm, d) > 0.0f ? nrm * -1.0f : nrm;
            }
        }
        return out;
    }
}
