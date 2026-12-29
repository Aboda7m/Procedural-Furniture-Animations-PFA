// Bvh.h
// Ray against a triangle soup (one drawn shape of an object, in the shape's own space), with a small bounding volume
// tree so a ray tests a handful of triangles instead of all of them. No game types.
//
// Why: an object's collision is often a plain box or hull around a mesh that is mostly air (bars, railings, shelves,
// a table on legs). The physics ray says "solid wall"; the drawn triangles say where the object really is.
#pragma once

#include "core/Math.h"

#include <cstdint>
#include <vector>

namespace PFA::Core
{
    struct MeshHit
    {
        bool  hit = false;
        float t = 1.0f;     // along a_from -> a_to, 0..1
        Vec3  normal;       // unit, facing the ray's start
        std::uint32_t triangle = 0;
    };

    class TriMesh
    {
    public:
        // a_positions: xyz per vertex. a_indices: three per triangle. Triangles with an index out of range or no area
        // are left out. Returns the number of triangles kept.
        std::size_t Build(std::vector<Vec3> a_positions, const std::uint16_t* a_indices, std::size_t a_triangles);

        // The nearest crossing with a_tMin <= t <= a_tMax (both along a_from -> a_to). Both faces count.
        [[nodiscard]] MeshHit Cast(const Vec3& a_from, const Vec3& a_to, float a_tMin = 0.0f, float a_tMax = 1.0f) const;

        [[nodiscard]] std::size_t Triangles() const { return m_tris.size() / 3; }
        [[nodiscard]] std::size_t Bytes() const
        {
            return m_pos.capacity() * sizeof(Vec3) + m_tris.capacity() * sizeof(std::uint32_t) + m_nodes.capacity() * sizeof(Node);
        }
        [[nodiscard]] bool Empty() const { return m_tris.empty(); }

    private:
        struct Node
        {
            Vec3          lo, hi;
            std::uint32_t first = 0;   // leaf: first triangle; inner: left child (right = left + 1)
            std::uint32_t count = 0;   // leaf: triangles; inner: 0
        };
        void Split(std::uint32_t a_node, std::vector<Vec3>& a_centres, int a_depth);

        std::vector<Vec3>          m_pos;
        std::vector<std::uint32_t> m_tris;   // 3 vertex indices per triangle, in tree order
        std::vector<Node>          m_nodes;
    };
}
