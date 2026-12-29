#include "game/Meshes.h"

#include "core/Bvh.h"

#include <cstring>
#include <format>
#include <unordered_map>
#include <vector>

namespace PFA::Game::Meshes
{
    namespace
    {
        using Core::Vec3;
        constexpr std::size_t kMaxBytes = 96u << 20;   // everything is dropped and read again past this

        struct Shape
        {
            RE::NiPointer<RE::BSGeometry> geometry;   // kept alive: its world transform is read per ray
            Core::TriMesh                 mesh;
        };
        struct Entry
        {
            RE::NiPointer<RE::NiAVObject> root;
            std::vector<Shape>            shapes;
            std::size_t                   triangles = 0, bytes = 0;
            int                           skinned = 0, effect = 0, unreadable = 0, hidden = 0;
        };
        std::unordered_map<RE::FormID, Entry> s_cache;
        std::size_t                           s_bytes = 0;
        std::size_t                           s_unreadable = 0;

        // No C++ objects with destructors in here: structured exception handling.
        bool SafeCopy(void* a_to, const void* a_from, std::size_t a_size) noexcept
        {
            __try {
                std::memcpy(a_to, a_from, a_size);
                return true;
            } __except (1) {
                return false;
            }
        }

        bool Hidden(RE::NiAVObject* a_object, RE::NiAVObject* a_root)
        {
            for (auto* p = a_object; p; p = p->parent) {
                if (p->GetAppCulled()) {
                    return true;
                }
                if (p == a_root) {
                    break;
                }
            }
            return false;
        }

        void Read(RE::BSGeometry* a_geometry, Entry& a_entry)
        {
            auto* tri = a_geometry->AsTriShape();
            if (!tri || a_geometry->AsDynamicTriShape()) {
                ++a_entry.unreadable;
                return;
            }
            auto& rt = a_geometry->GetGeometryRuntimeData();
            if (rt.skinInstance) {
                ++a_entry.skinned;
                return;
            }
#if PFA_SKYRIM_17
            auto* shader = rt.shaderProperty.get();   // (the same member; its library has it by itself)
#else
            auto* shader = rt.properties[RE::BSGeometry::States::kEffect].get();
#endif
            if (!shader || !netimmerse_cast<RE::BSLightingShaderProperty*>(shader)) {
                ++a_entry.effect;   // effect planes, water, beams: nothing to put a hand on
                return;
            }
            const auto* data = rt.rendererData;
            std::uint64_t desc = 0;
            std::memcpy(&desc, &rt.vertexDesc, sizeof(desc));
            const std::size_t stride = static_cast<std::size_t>(desc & 0xF) * 4;   // the descriptor's vertex size, in floats
            const std::size_t offset = static_cast<std::size_t>((desc >> 2) & 0x3C);   // position attribute
            const bool        hasPosition = ((desc >> 44) & 1) != 0;
            const auto&       counts = tri->GetTrishapeRuntimeData();
            const std::size_t vertices = counts.vertexCount, triangles = counts.triangleCount;
            if (!data || !data->rawVertexData || !data->rawIndexData || !hasPosition || stride < offset + 12 || stride > 64 || vertices == 0 ||
                triangles == 0) {
                ++a_entry.unreadable;
                return;
            }
            std::vector<std::uint8_t>  raw(vertices * stride);
            std::vector<std::uint16_t> indices(triangles * 3);
            if (!SafeCopy(raw.data(), data->rawVertexData, raw.size()) || !SafeCopy(indices.data(), data->rawIndexData, indices.size() * sizeof(std::uint16_t))) {
                ++a_entry.unreadable;
                return;
            }
            std::vector<Vec3> positions(vertices);
            for (std::size_t v = 0; v < vertices; ++v) {
                std::memcpy(&positions[v], raw.data() + v * stride + offset, sizeof(float) * 3);   // Skyrim SE: always three floats
            }
            Shape shape;
            if (shape.mesh.Build(std::move(positions), indices.data(), triangles) == 0) {
                ++a_entry.unreadable;
                return;
            }
            shape.geometry.reset(a_geometry);
            a_entry.triangles += shape.mesh.Triangles();
            a_entry.bytes += shape.mesh.Bytes();
            a_entry.shapes.push_back(std::move(shape));
        }

        Entry* Find(RE::TESObjectREFR* a_ref)
        {
            auto* root = a_ref ? a_ref->Get3D() : nullptr;
            if (!root) {
                return nullptr;
            }
            auto it = s_cache.find(a_ref->GetFormID());
            if (it != s_cache.end() && it->second.root.get() == root) {
                return &it->second;
            }
            if (it != s_cache.end()) {   // its 3D was replaced
                s_bytes -= (std::min)(s_bytes, it->second.bytes);
                s_cache.erase(it);
            }
            if (s_bytes > kMaxBytes) {
                s_cache.clear();
                s_bytes = 0;
            }
            Entry entry;
            entry.root.reset(root);
            RE::BSVisit::TraverseScenegraphGeometries(root, [&](RE::BSGeometry* a_geometry) {
                if (a_geometry) {
                    if (Hidden(a_geometry, root)) {
                        ++entry.hidden;
                    } else {
                        Read(a_geometry, entry);
                    }
                }
                return RE::BSVisit::BSVisitControl::kContinue;
            });
            s_bytes += entry.bytes;
            s_unreadable += static_cast<std::size_t>(entry.unreadable);
            return &s_cache.emplace(a_ref->GetFormID(), std::move(entry)).first->second;
        }

        // world -> the shape's own space (NiTransform: world = rotate * local * scale + translate)
        Vec3 ToLocal(const RE::NiTransform& a_xf, const RE::NiPoint3& p)
        {
            const float x = p.x - a_xf.translate.x, y = p.y - a_xf.translate.y, z = p.z - a_xf.translate.z;
            const auto& m = a_xf.rotate.entry;
            const float s = a_xf.scale > 1e-6f ? 1.0f / a_xf.scale : 1.0f;
            return { (m[0][0] * x + m[1][0] * y + m[2][0] * z) * s, (m[0][1] * x + m[1][1] * y + m[2][1] * z) * s,
                (m[0][2] * x + m[1][2] * y + m[2][2] * z) * s };
        }
    }

    Result Cast(RE::TESObjectREFR* a_ref, const RE::NiPoint3& a_from, const RE::NiPoint3& a_to, float a_tMin)
    {
        Result out;
        auto*  entry = Find(a_ref);
        if (!entry || entry->shapes.empty()) {
            return out;
        }
        out.known = true;
        float best = 1.0f;
        for (const auto& shape : entry->shapes) {
            const auto& xf = shape.geometry->world;
            {   // the segment against the shape's bounding sphere
                const auto&  b = shape.geometry->worldBound;
                const auto   d = a_to - a_from;
                const auto   o = b.center - a_from;
                const float  l = d.SqrLength();
                const float  t = l > 1e-8f ? std::clamp(o.Dot(d) / l, 0.0f, 1.0f) : 0.0f;
                if ((a_from + d * t - b.center).Length() > b.radius + 1.0f) {
                    continue;
                }
            }
            const auto h = shape.mesh.Cast(ToLocal(xf, a_from), ToLocal(xf, a_to), (std::max)(a_tMin, 0.0f), best);
            if (!h.hit) {
                continue;
            }
            best    = h.t;
            out.hit = true;
            out.t   = h.t;
            const auto& m = xf.rotate.entry;
            out.normal    = { m[0][0] * h.normal.x + m[0][1] * h.normal.y + m[0][2] * h.normal.z,
                   m[1][0] * h.normal.x + m[1][1] * h.normal.y + m[1][2] * h.normal.z,
                   m[2][0] * h.normal.x + m[2][1] * h.normal.y + m[2][2] * h.normal.z };
        }
        return out;
    }

    Stats GetStats()
    {
        Stats s;
        s.objects    = s_cache.size();
        s.bytes      = s_bytes;
        s.unreadable = s_unreadable;
        for (const auto& [id, e] : s_cache) {
            s.shapes += e.shapes.size();
            s.triangles += e.triangles;
        }
        return s;
    }

    std::string Describe(RE::TESObjectREFR* a_ref)
    {
        const auto* e = Find(a_ref);
        if (!e) {
            return "no 3D";
        }
        return std::format("{} drawn shape(s), {} triangles read; left out: {} skinned, {} effect / no lighting shader, {} hidden, {} unreadable",
            e->shapes.size(), e->triangles, e->skinned, e->effect, e->hidden, e->unreadable);
    }

    void Clear()
    {
        s_cache.clear();
        s_bytes = 0;
    }
}
