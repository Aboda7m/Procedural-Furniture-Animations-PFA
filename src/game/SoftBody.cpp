#include "game/SoftBody.h"

#include "Settings.h"
#include "core/SoftBody.h"
#include "game/SceneSource.h"
#include "game/Rays.h"
#include "game/Trace.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <format>
#include <unordered_map>
#include <vector>

namespace PFA::Game::SoftBody
{
    namespace
    {
        using Core::Vec3;

        constexpr std::uint64_t  kFrameId = 36564;      // the game's frame function, 1.6 (Address Library)
        constexpr std::ptrdiff_t kFrameCalls[] = { 0x9DC, 0x9EE };   // the call in it: on 1.6.1170; from 1.7.99 on
        constexpr float          kReadAgain = 2.0f;     // seconds between two looks whether the body or its clothes were changed
        constexpr int            kEvery = 3;            // each bone's surface is looked for every so many frames
        constexpr float          kCell = 2.5f;          // units: one point of the skin is taken in each cell of this size
        constexpr float          kSome = 0.08f;         // a point counts from this much soft tissue weight on
        constexpr std::size_t    kMostPoints = 1500;

        bool s_on = false;

        struct World final : Core::IWorld
        {
            RE::TESObjectCELL* cell = nullptr;
            RE::TESObjectREFR* lastHit = nullptr;
            Core::SurfaceHit   Cast(const Vec3& a_from, const Vec3& a_dir, float a_dist) override
            {
                const RE::NiPoint3 from{ a_from.x, a_from.y, a_from.z }, dir{ a_dir.x, a_dir.y, a_dir.z };
                const auto         h = Trace(cell, from, from + dir * a_dist, Settings::meshRays);
                Core::SurfaceHit   out;
                out.hit    = h.hit;
                out.dist   = h.dist;
                out.point  = { h.point.x, h.point.y, h.point.z };
                out.normal = { h.normal.x, h.normal.y, h.normal.z };
                lastHit    = h.hit ? h.ref : lastHit;
                return out;
            }
        };

        using Node = RE::NiPointer<RE::NiAVObject>;
        struct Moved   // a node that is pushed: a soft bone, or something that hangs on one
        {
            Node         node;
            int          pad = 0;
            RE::NiPoint3 was, wrote;
            bool         held = false;   // it is where we put it, and `was` is where it belongs
        };
        struct Body
        {
            RE::FormID                    form = 0;
            std::string                   name;
            Node                          root;
            std::vector<Node>             bones;    // all that the skin near the soft tissue hangs on
            std::vector<int>              of;       // ... and the soft bone each goes with
            std::vector<Core::SkinPoint>  skin;
            std::vector<Core::SoftBone>  pad;
            std::vector<Node>             bone, from, to;   // of each soft bone: itself; the line inside the body it hangs on
            std::vector<Moved>            moved;
            Core::SoftPress              press;
            std::vector<Core::Xf>         at;
            std::uint64_t                 sign = 0;
            float                         again = 0.0f, chest = 0.0f;
            int                           frame = 0;
            bool                          seen = false, live = false;
            std::vector<RE::NiPoint3>     hung;   // where each soft bone was on what it hangs on, when first seen
            float                         alive = 0.0f, watched = 0.0f;   // units it moved there since: a physics is at work, or none
            bool                          saidAlive = false;
            // for the log
            bool                          touched = false;
            float                         sinceSaid = 99.0f, deepest = 0.0f, left = 0.0f, push = 0.0f, say = 0.0f;
            RE::FormID                    lastHit = 0;
        };
        std::vector<Body> s_bodies;
        float             s_dt = 1.0f / 60.0f;

        Vec3 V(const RE::NiPoint3& p) { return { p.x, p.y, p.z }; }
        bool Same(const RE::NiPoint3& a, const RE::NiPoint3& b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

        bool Has(std::string_view a_text, std::string_view a_part)
        {
            return std::search(a_text.begin(), a_text.end(), a_part.begin(), a_part.end(), [](char a, char b) {
                return std::tolower(static_cast<unsigned char>(a)) == std::tolower(static_cast<unsigned char>(b));
            }) != a_text.end();
        }
        std::string_view NameOf(const RE::NiAVObject* a_node) { return a_node && a_node->name.c_str() ? a_node->name.c_str() : ""; }
        bool             AnyOf(std::string_view a_name, const std::vector<std::string>& a_parts)
        {
            return std::any_of(a_parts.begin(), a_parts.end(), [&](const std::string& p) { return Has(a_name, p); });
        }
        bool             IsSoft(std::string_view a_name)
        {
            return AnyOf(a_name, SceneSource::Names().softBones);
        }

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

        float Half(std::uint16_t a_half)
        {
            const int   e = (a_half >> 10) & 0x1F, m = a_half & 0x3FF;
            const float f = e == 0 ? std::ldexp(static_cast<float>(m), -24) : e == 31 ? 0.0f : std::ldexp(static_cast<float>(m + 1024), e - 25);
            return a_half & 0x8000 ? -f : f;
        }

        // A skinned shape's vertices as the game keeps them beside the ones it gave to the graphics card.
        struct Shape
        {
            RE::NiSkinInstance* skin = nullptr;
            const std::uint8_t* raw = nullptr;
            std::uint32_t       count = 0;
            std::size_t         stride = 0, weights = 0;
        };
        template <class F>
        void Shapes(RE::NiAVObject* a_root, F&& a_each)
        {
            RE::BSVisit::TraverseScenegraphGeometries(a_root, [&](RE::BSGeometry* a_geometry) {
                const auto& skin = a_geometry->GetGeometryRuntimeData().skinInstance;
                if (!skin || !skin->skinData || !skin->skinData->boneData || !skin->bones || !skin->skinPartition || skin->skinPartition->numPartitions == 0 || a_geometry->GetAppCulled()) {
                    return RE::BSVisit::BSVisitControl::kContinue;
                }
                const auto* buffer = skin->skinPartition->partitions[0].buffData;
                if (!buffer || !buffer->rawVertexData || skin->skinPartition->vertexCount == 0) {
                    return RE::BSVisit::BSVisitControl::kContinue;
                }
                std::uint64_t desc = 0;
                std::memcpy(&desc, &buffer->vertexDesc, sizeof(desc));
                Shape s;
                s.skin    = skin.get();
                s.raw     = buffer->rawVertexData;
                s.count   = skin->skinPartition->vertexCount;
                s.stride  = static_cast<std::size_t>(desc & 0xF) * 4;
                s.weights = static_cast<std::size_t>((desc >> 28) & 0xF) * 4;
                const bool has = ((desc >> 44) & 1) != 0 && ((desc >> 50) & 1) != 0;   // positions, skinning
                if (has && s.stride >= 24 && s.weights >= 12 && s.weights + 12 <= s.stride && s.count < 200000) {
                    a_each(s);
                }
                return RE::BSVisit::BSVisitControl::kContinue;
            });
        }

        void PutBack(Body& a_body)
        {
            for (auto& m : a_body.moved) {
                if (m.held && Same(m.node->world.translate, m.wrote)) {
                    m.node->world.translate = m.was;
                }
                m.held = false;
            }
        }

        void Read(Body& a_body, RE::NiAVObject* a_root)
        {
            std::uint64_t sign = reinterpret_cast<std::uintptr_t>(a_root);
            Shapes(a_root, [&](const Shape& s) { sign = sign * 1099511628211ull ^ reinterpret_cast<std::uintptr_t>(s.raw) ^ s.count; });
            if (sign == a_body.sign) {
                return;
            }
            PutBack(a_body);
            a_body.sign = sign;
            a_body.root.reset(a_root);
            a_body.bones.clear();
            a_body.of.clear();
            a_body.skin.clear();
            a_body.pad.clear();
            a_body.bone.clear();
            a_body.from.clear();
            a_body.to.clear();
            a_body.moved.clear();
            a_body.press.Reset();
            a_body.hung.clear();
            a_body.alive = a_body.watched = 0.0f;
            a_body.saidAlive              = false;
            a_body.chest = 0.0f;
            const auto node = [&](const char* a_node) { return Node(a_root->GetObjectByName(RE::BSFixedString(a_node))); };
            const Node pelvis = node("NPC Pelvis [Pelv]"), neck = node("NPC Neck [Neck]");
            const Node thigh[2] = { node("NPC L Thigh [LThg]"), node("NPC R Thigh [RThg]") }, calf[2] = { node("NPC L Calf [LClf]"), node("NPC R Calf [RClf]") }, foot[2] = { node("NPC L Foot [Lft ]"), node("NPC R Foot [Rft ]") };
            if (!pelvis || !neck) {
                return;
            }
            std::unordered_map<RE::NiAVObject*, int> bones, pads;
            const auto padOf = [&](RE::NiAVObject* a_node) {   // the soft bone it is, or hangs on
                for (auto* p = a_node; p && p != a_root; p = p->parent) {
                    const auto name = NameOf(p);
                    if (!IsSoft(name)) {
                        continue;
                    }
                    if (const auto it = pads.find(p); it != pads.end()) {
                        return it->second;
                    }
                    const int  side = Has(name, " r ") || name.starts_with("R ") || Has(name, "_r_") ? 1 : 0;
                    const bool leg = Has(name, "thigh"), shin = Has(name, "rearcalf");
                    Node       from = leg ? thigh[side] : shin ? calf[side] : pelvis, to = leg ? calf[side] : shin ? foot[side] : neck;
                    if (!from || !to) {
                        return -1;
                    }
                    const int i = static_cast<int>(a_body.pad.size());
                    a_body.pad.emplace_back().reach = 0.0f;
                    a_body.bone.emplace_back(p);
                    a_body.from.push_back(from);
                    a_body.to.push_back(to);
                    pads[p] = i;
                    return i;
                }
                return -1;
            };
            struct Best
            {
                float           weight = 0.0f;
                Core::SkinPoint point;
            };
            std::unordered_map<std::uint64_t, Best> cells;
            int                                     shapes = 0, looked = 0;
            float                                   tip = 0.0f;
            Shapes(a_root, [&](const Shape& s) {
                const auto       count = s.skin->skinData->bones;
                std::vector<int>  pad(count, -1);
                std::vector<char> isChest(count, 0);
                bool              any = false;
                for (std::uint32_t b = 0; b < count; ++b) {
                    // (made a soft bone of the list only when the skin really hangs on it)
                    pad[b] = s.skin->bones[b] ? padOf(s.skin->bones[b]) : -1;
                    any      = any || pad[b] >= 0;
                    isChest[b] = pad[b] >= 0 && AnyOf(NameOf(a_body.bone[static_cast<std::size_t>(pad[b])].get()), SceneSource::Names().chestBones);
                }
                if (!any) {
                    return;
                }
                ++shapes;
                // where the spine is in the shape's own space, for how far the chest stands out from it
                float spine = 0.0f;
                bool  haveSpine = false;
                for (std::uint32_t b = 0; b < count; ++b) {
                    if (NameOf(s.skin->bones[b]) == "NPC Spine2 [Spn2]") {
                        spine     = (s.skin->skinData->boneData[b].skinToBone.Invert() * RE::NiPoint3{}).y;
                        haveSpine = true;
                    }
                }
                std::vector<std::uint8_t> raw(s.stride * s.count);
                if (!SafeCopy(raw.data(), s.raw, raw.size())) {
                    return;
                }
                for (std::uint32_t i = 0; i < s.count; ++i) {
                    const auto*   v = raw.data() + i * s.stride;
                    float         p[3];
                    std::uint16_t w[4];
                    std::uint8_t  b[4];
                    std::memcpy(p, v, sizeof(p));
                    std::memcpy(w, v + s.weights, sizeof(w));
                    std::memcpy(b, v + s.weights + 8, sizeof(b));
                    float weight[4], soft = 0.0f, chestShare = 0.0f, most = 0.0f;
                    int   top = -1;
                    float whole = 0.0f;   // all of its weight, on bones that are there
                    for (int j = 0; j < 4; ++j) {
                        weight[j] = Half(w[j]);
                        whole += weight[j] > 0.0f && b[j] < count && s.skin->bones[b[j]] ? weight[j] : 0.0f;
                        if (weight[j] <= 0.0f || b[j] >= count || pad[b[j]] < 0) {
                            continue;
                        }
                        soft += weight[j];
                        chestShare += isChest[b[j]] ? weight[j] : 0.0f;
                        if (weight[j] > most) {
                            most = weight[j];
                            top  = pad[b[j]];
                        }
                    }
                    if (soft < kSome || top < 0 || !(whole > 0.9f && whole < 1.1f) || !std::isfinite(p[0] + p[1] + p[2])) {
                        continue;
                    }
                    ++looked;
                    if (haveSpine && chestShare > 0.35f) {
                        tip = (std::max)(tip, p[1] - spine);
                    }
                    const auto key  = [](float x) { return static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(x / kCell)) + 4096) & 0x1FFF; };
                    auto&      cell = cells[key(p[0]) | key(p[1]) << 13 | key(p[2]) << 26];
                    if (soft <= cell.weight) {
                        continue;
                    }
                    cell.weight = soft;
                    cell.point  = {};
                    for (int j = 0; j < 4; ++j) {
                        auto* const bone = weight[j] > 0.0f && b[j] < count ? s.skin->bones[b[j]] : nullptr;
                        if (!bone) {
                            continue;
                        }
                        const auto [it, fresh] = bones.try_emplace(bone, static_cast<int>(a_body.bones.size()));
                        if (fresh) {
                            a_body.bones.emplace_back(bone);
                            a_body.of.push_back(pad[b[j]]);
                        }
                        cell.point.bone[j]   = it->second;
                        cell.point.weight[j] = weight[j] / whole;
                        cell.point.at[j]     = V(s.skin->skinData->boneData[b[j]].skinToBone * RE::NiPoint3{ p[0], p[1], p[2] });
                    }
                    cell.point.pad = top;
                }
            });
            for (const auto& [key, cell] : cells) {
                if (a_body.skin.size() >= kMostPoints) {
                    break;
                }
                a_body.skin.push_back(cell.point);
                auto& f = a_body.pad[static_cast<std::size_t>(cell.point.pad)];
                for (int j = 0; j < 4; ++j) {
                    if (cell.point.bone[j] >= 0 && a_body.of[static_cast<std::size_t>(cell.point.bone[j])] == cell.point.pad) {
                        f.reach = (std::max)(f.reach, (std::min)(Core::Len(cell.point.at[j]), 14.0f));
                    }
                }
            }
            // what is moved: the soft bones, and all that hangs on them
            for (std::size_t i = 0; i < a_body.bone.size(); ++i) {
                RE::BSVisit::TraverseScenegraphObjects(a_body.bone[i].get(), [&](RE::NiAVObject* a_object) {
                    if (a_object->AsNode() && (a_object == a_body.bone[i].get() || padOf(a_object) == static_cast<int>(i)) && a_body.moved.size() < 256) {
                        a_body.moved.push_back({ Node(a_object), static_cast<int>(i), {}, {}, false });
                    }
                    return RE::BSVisit::BSVisitControl::kContinue;
                });
            }
            a_body.chest = tip > 0.0f ? std::clamp(tip - 0.7f * Settings::sceneSoftGive, 9.0f, 34.0f) : 0.0f;
            std::string line;
            for (std::size_t i = 0; i < a_body.bone.size(); ++i) {
                line += std::format("{}'{}'", i ? ", " : "", NameOf(a_body.bone[i].get()));
            }
            logger::info("[Soft] '{}': {}.", a_body.name, a_body.skin.empty() ? std::format("no skin that hangs on soft bones was found ({} shape(s) with such bones)", shapes)
                : std::format("{} points of the skin ({} looked at, {} shape(s)) on {} soft bones: {}; its chest reaches {:.0f} units before the spine", a_body.skin.size(), looked, shapes, a_body.bone.size(), line, tip));
        }

        // Both physics are done with the frame: the pushes.
        void Press()
        {
            Core::SoftLimits limits;
            limits.give = std::clamp(Settings::sceneSoftGive, 0.5f, 12.0f);
            for (Body& body : s_bodies) {
                if (!body.live || body.skin.empty()) {
                    continue;
                }
                body.live = false;   // (once for each time it was looked at)
                for (auto& m : body.moved) {   // (nobody has touched it since: it is still where we put it)
                    if (m.held && Same(m.node->world.translate, m.wrote)) {
                        m.node->world.translate = m.was;
                    }
                    m.held = false;
                }
                body.at.resize(body.bones.size());
                bool sound = true;
                for (std::size_t i = 0; i < body.bones.size(); ++i) {
                    const auto& w = body.bones[i]->world;
                    body.at[i].q  = Core::QNorm(Core::QFromRows(w.rotate.entry));
                    body.at[i].t  = V(w.translate);
                    body.at[i].s  = w.scale;
                    sound         = sound && std::isfinite(w.translate.x + w.translate.y + w.translate.z + w.scale + body.at[i].q.w);
                }
                if (!sound) {
                    continue;
                }
                if (!body.saidAlive) {
                    const bool first = body.hung.size() != body.bone.size();
                    body.hung.resize(body.bone.size());
                    for (std::size_t i = 0; i < body.bone.size(); ++i) {
                        if (const auto* parent = body.bone[i]->parent) {
                            const auto on = parent->world.Invert() * body.bone[i]->world.translate;
                            body.alive    = first ? 0.0f : (std::max)(body.alive, on.GetDistance(body.hung[i]));
                            body.hung[i]  = first ? on : body.hung[i];
                        }
                    }
                    body.watched += s_dt;
                    if (body.watched > 5.0f) {
                        body.saidAlive = true;
                        logger::info("[Soft] '{}': {}.", body.name, body.alive > 0.05f ? std::format("its soft tissue moves on its own (by up to {:.1f} units in five seconds): a physics is at work on it", body.alive)
                            : std::string("its soft tissue does not move on its own: neither HDT-SMP nor CBPC is at work on this body as it is now. It is kept out of walls all the same"));
                    }
                }
                body.press.Update(body.at, body.of, body.skin, body.pad, limits, s_dt);
                body.deepest = (std::max)(body.deepest, body.press.Deepest());
                body.left    = (std::max)(body.left, body.press.Left());
                for (auto& m : body.moved) {
                    const Vec3& by = body.press.Push(static_cast<std::size_t>(m.pad));
                    if (const float l = Core::Len(by); l > 0.001f && std::isfinite(l)) {
                        body.push               = (std::max)(body.push, l);
                        m.was                   = m.node->world.translate;
                        m.wrote                 = m.was + RE::NiPoint3{ by.x, by.y, by.z };
                        m.node->world.translate = m.wrote;
                        m.held                  = true;
                    }
                }
            }
        }

        struct FrameCall
        {
            static void Thunk(void* a_this)
            {
                s_original(a_this);   // the game's own, and in it HDT-SMP's
                Press();
            }
            static inline REL::Relocation<decltype(Thunk)> s_original;
        };
    }

    void Install()
    {
        if (!Settings::sceneSoft) {
            logger::info("[Soft] off (bSceneSoft).");
            return;
        }
        if (!Plugin::ForThisGame(REL::Module::get().version())) {
            return;   // (PoseHook has said so)
        }
        auto site = REL::ID(kFrameId).address() + kFrameCalls[0];
        for (const auto at : kFrameCalls) {
            site = REL::ID(kFrameId).address() + at;
            if (*reinterpret_cast<const std::uint8_t*>(site) == 0xE8) {
                break;
            }
        }
        if (*reinterpret_cast<const std::uint8_t*>(site) != 0xE8) {
            logger::error("[Soft] off: the call in the game's frame function is not where it should be (+0x{:X}). Soft parts go through walls as before.", site - REL::Module::get().base());
            return;
        }
        FrameCall::s_original = SKSE::GetTrampoline().write_call<5>(site, FrameCall::Thunk);
        s_on                  = true;
        const auto loaded     = [](const wchar_t* a_dll) { return REX::W32::GetModuleHandleW(a_dll) != nullptr; };
        logger::info("[Soft] on: soft parts are kept out of walls, beds and floors after the body's own physics (HDT-SMP {}, CBPC {}).", loaded(L"hdtsmp64.dll") ? "loaded" : "not loaded", loaded(L"cbp.dll") ? "loaded" : "not loaded");
    }

    void Restore()
    {
        for (Body& body : s_bodies) {
            PutBack(body);
        }
    }

    void Look(RE::FormID a_form, const std::string& a_name, RE::NiAVObject* a_root, RE::TESObjectCELL* a_cell)
    {
        if (!s_on || !a_root || !a_cell) {
            return;
        }
        auto it = std::find_if(s_bodies.begin(), s_bodies.end(), [&](const Body& b) { return b.form == a_form; });
        if (it == s_bodies.end()) {
            s_bodies.emplace_back().form = a_form;
            it                           = s_bodies.end() - 1;
            it->name                     = a_name;
        }
        Body& body = *it;
        body.seen = body.live = true;
        if (body.again <= 0.0f || body.root.get() != a_root) {
            body.again = kReadAgain;
            Read(body, a_root);
        }
        World world;
        world.cell   = a_cell;
        int touching = 0;
        ++body.frame;
        for (std::size_t i = 0; i < body.pad.size(); ++i) {
            auto& f = body.pad[i];
            if ((body.frame + static_cast<int>(i)) % kEvery == 0) {
                const float scale = body.bone[i]->world.scale;
                f.touches         = Core::TouchOf(world, V(body.from[i]->world.translate), V(body.to[i]->world.translate), V(body.bone[i]->world.translate), (std::max)(f.reach, 4.0f) * scale, f.point, f.normal);
            }
            touching += f.touches ? 1 : 0;
        }
        if ((touching > 0) != body.touched && body.sinceSaid > 2.0f) {
            body.touched   = touching > 0;
            body.sinceSaid = 0.0f;
            logger::info("[Soft] '{}': {}.", a_name, touching > 0 ? std::format("{} of its {} soft bones are near a surface ({})", touching, body.pad.size(), Describe(world.lastHit)) : "its soft parts are free");
        }
    }

    void Publish(float a_dt)
    {
        if (!s_on) {
            return;
        }
        s_dt = a_dt > 0.0f ? a_dt : s_dt;
        std::erase_if(s_bodies, [](const Body& b) { return !b.seen; });   // (put back already: Restore comes first in a frame)
        for (auto& b : s_bodies) {
            b.seen = false;
            b.again -= a_dt;
            b.sinceSaid += a_dt;
            b.say += a_dt;
            if (b.say >= 3.0f) {
                if (b.deepest > 0.5f) {
                    logger::info("[Soft] '{}': its skin was {:.1f} units in something at most, {:.1f} after the push (bones moved by up to {:.1f}).", b.name, b.deepest, (std::max)(b.left, 0.0f), b.push);
                }
                b.say = b.deepest = b.left = b.push = 0.0f;
            }
        }
    }

    void Reset()
    {
        Restore();
        s_bodies.clear();
    }

    float Chest(RE::FormID a_form)
    {
        for (const auto& b : s_bodies) {
            if (b.form == a_form) {
                return b.chest;
            }
        }
        return 0.0f;
    }
}
