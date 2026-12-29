#include "game/Director.h"

#include "Settings.h"
#include "core/BackRest.h"
#include "core/Gait.h"
#include "core/Joins.h"
#include "core/Brain.h"
#include "game/SoftBody.h"
#include "game/Meshes.h"
#include "game/PoseHook.h"
#include "game/JoinSource.h"
#include "game/Rays.h"
#include "game/SceneMode.h"
#include "game/Trace.h"
#include "game/Hotkeys.h"

#include "RE/H/hkbCharacterSetup.h"

#include <array>
#include <atomic>
#include "core/Apart.h"

#include <cstring>
#include <format>
#include <string>
#include <vector>

namespace PFA::Game::Director
{
    namespace
    {
        using Core::Vec3;

        Vec3         V(const RE::NiPoint3& p) { return { p.x, p.y, p.z }; }
        RE::NiPoint3 N(const Vec3& v) { return { v.x, v.y, v.z }; }

        // ── the world the brain sees: gap-aware rays in the actor's cell ──
        struct GameWorld final : Core::IWorld
        {
            RE::TESObjectCELL* cell = nullptr;
            RE::TESObjectREFR* lastAir = nullptr;   // an object a ray went through where nothing of it is drawn
            RE::TESObjectREFR* lastHit = nullptr;
            bool               meshes = true;       // false: collision only, whatever the setting says
            RE::FormID         without = 0;         // seen through: the furniture the scene is made for
            Core::SurfaceHit Cast(const Vec3& a_from, const Vec3& a_dir, float a_dist) override
            {
                Core::SurfaceHit out;
                auto  h    = Trace(cell, N(a_from), N(a_from + a_dir * a_dist), Settings::meshRays && meshes);
                float past = 0.0f;
                while (without && h.hit && h.ref && h.ref->GetFormID() == without) {
                    past += h.dist + 1.0f;
                    if (past >= a_dist) {
                        return out;
                    }
                    h = Trace(cell, N(a_from + a_dir * past), N(a_from + a_dir * a_dist), Settings::meshRays && meshes);
                }
                if (h.airRef) {
                    lastAir = h.airRef;
                }
                if (h.hit) {
                    out.hit    = true;
                    out.point  = V(h.point);
                    out.normal = V(h.normal);
                    out.dist   = h.dist + past;
                    lastHit    = h.ref;
                }
                return out;
            }
        };

        // ── one watched actor ──
        struct Driven
        {
            bool                          used = false;
            RE::ActorHandle               handle;
            RE::FormID                    form = 0;
            std::string                   name;
            RE::NiPointer<RE::NiAVObject> root, frame;
            std::uintptr_t                bones = 0;
            int                           needed = 0;
            bool                          forced = false, matched = false;
            Core::Brain                   brain;
            Core::Gait                    gait;
            Core::BackRest                rest;
            Core::Limbs                   limbs;        // arms and legs the animation puts through a wall end at it
            int                           armsSaid = 0;
            Core::Brain::Press            pressed = Core::Brain::Press::kNone;   // (for the log)
            std::string                   limbLine;
            float                         limbTimer = 0;
            bool                          restOn = false;
            Core::BackRest::Yield         yieldIn;      // what a partner's back rest asks of this body
            float                         yieldAge = 9.0f;
            Core::Joins                   joined;       // scene mode: where it is joined, as last worked out
            RE::TESObjectREFR*            envRef = nullptr;   // the object the last look hit (compared only, never used)
            int                           envVotes = 0, lastSteps = 0;
            float                         envAge = 0;
            Core::Env                     env;
            float                         lookTimer = 0, floorTimer = 0, clipTimer = 0, probeTimer = 0;
            float                         holdTimer = 0;
            bool                          holds[2]{};   // scene mode: this hand holds, or is held by, a partner
            bool                          paddles = false;   // scene mode: it goes on its hands (for the log)
            bool                          atEdge = false;    // scene mode: it holds the scene at an edge (for the log)
            bool                          floorPast = false; // scene mode: its hips are out past the edge of what it stands on (for the log)
            std::string                   whyRest, whyHands, around;   // the last [Rest], [Hands] and [Around] lines
            float                         whyTimer = 0, aroundTimer = 0;
            bool                          atFace = false;    // scene mode: it holds the scene at what is behind its back (for the log)
            Core::JoinWatch               joinWatch;    // scene mode: where this body is joined to a partner
            Core::JoinPoints              joinAt;
            bool                          haveJoinAt = false;
            std::string                   joinLine;
            std::array<Vec3, 3>           bodyAt{};     // scene mode: this body's hips, chest and head, for its partners' drawn-up knees
            bool                          haveBodyAt = false;
            std::array<Vec3, 3>           nowAt{};      // the same three as the solver last left them
            int                           holdVotes[2]{};
            bool                          hasFloor = false, havePos = false, wasActive = false;
            float                         floorZ = 0;
            RE::NiPoint3                  lastPos;
            Vec3                          velocity;
            std::string                   clipLine, lookLine;
            // measured while driving, logged when it ends
            double                        probeSum = 0, slipSum = 0;
            int                           probeN = 0, slipN = 0;
            float                         probeMax = 0, slipMax = 0;
        };
        std::array<Driven, PoseHook::kSlots> s_driven;
        std::vector<RE::FormID>              s_forced;
        std::vector<RE::FormID>              s_scene;    // scene mode's actors
        float                                s_watchTimer = 0.0f;
        std::atomic_bool                     s_keyPlayer{ false }, s_keyNearest{ false }, s_keyReport{ false }, s_keyScene{ false };

        void Note(const std::string& a_text)
        {
            logger::info("{}", a_text);
            if (Settings::notify) {
                RE::DebugNotification(a_text.c_str());
            }
        }

        bool Forced(RE::FormID a_form)
        {
            return std::find(s_forced.begin(), s_forced.end(), a_form) != s_forced.end() || std::find(s_scene.begin(), s_scene.end(), a_form) != s_scene.end();
        }
        bool InSceneMode(RE::FormID a_form)
        {
            return std::find(s_scene.begin(), s_scene.end(), a_form) != s_scene.end();
        }

        // Is this point on another actor's body? Bone segments (a node to its parent) of the limbs and trunk.
        // a_reach: for a partner's hand or forearm (a held hand, a held wrist); a_grip: for the rest of its body, where only a
        // hand closed round a limb is that near a bone
        bool OnBody(RE::NiAVObject* a_root, const Vec3& a_point, float a_reach, float a_grip)
        {
            static const char* const names[] = { "NPC Head [Head]", "NPC Neck [Neck]", "NPC Spine2 [Spn2]", "NPC Spine1 [Spn1]", "NPC Spine [Spn0]",
                "NPC Pelvis [Pelv]", "NPC L Forearm [LLar]", "NPC R Forearm [RLar]", "NPC L Hand [LHnd]", "NPC R Hand [RHnd]", "NPC L Calf [LClf]",
                "NPC R Calf [RClf]", "NPC L Foot [Lft ]", "NPC R Foot [Rft ]", "NPC L UpperArm [LUar]", "NPC R UpperArm [RUar]", "NPC L Thigh [LThg]",
                "NPC R Thigh [RThg]" };
            for (const char* name : names) {
                auto* node = a_root->GetObjectByName(RE::BSFixedString(name));
                if (!node || !node->parent) {
                    continue;
                }
                const Vec3  a = V(node->world.translate), b = V(node->parent->world.translate), ab = b - a;
                const float l = Core::Dot(ab, ab);
                const float t = l > 1e-6f ? std::clamp(Core::Dot(a_point - a, ab) / l, 0.0f, 1.0f) : 0.0f;
                const bool arm = std::strstr(name, "Forearm") || std::strstr(name, "Hand");
                if (Core::Len(a_point - (a + ab * t)) < (arm ? a_reach : a_grip)) {
                    return true;
                }
            }
            return false;
        }

        // ── the actor's animation graph: identity, skeleton, the node bone 0 hangs in (as PPR's PoseFx::Resolve) ──
        struct HkArrayView
        {
            const std::byte* data;
            std::int32_t     size;
            std::int32_t     capacityAndFlags;
        };
        constexpr std::size_t kSkeletonParents = 0x18, kSkeletonBones = 0x28, kBoneStride = 0x10;   // hkaSkeleton, Havok 2010.2

        struct Resolved
        {
            std::uintptr_t                bones = 0, character = 0;
            Core::Skeleton                skeleton;
            RE::NiPointer<RE::NiAVObject> frame;
        };
        const char* Resolve(RE::Actor* a_actor, Resolved& a_out, bool a_full)
        {
            RE::BSTSmartPointer<RE::BSAnimationGraphManager> manager;
            if (!a_actor->GetAnimationGraphManager(manager) || !manager) {
                return "no animation graph manager";
            }
            RE::BSSpinLockGuard lock(manager->GetRuntimeData().updateLock);
            const auto          index = manager->GetRuntimeData().activeGraph;
            if (index >= manager->graphs.size() || !manager->graphs[index]) {
                return "no active graph";
            }
            auto* graph = manager->graphs[index].get();
            if (graph->holder != a_actor) {
                return "the active graph belongs to another actor";
            }
            a_out.bones     = reinterpret_cast<std::uintptr_t>(&graph->boneNodes);
            a_out.character = reinterpret_cast<std::uintptr_t>(&graph->characterInstance);
            if (!a_full) {
                return nullptr;
            }
            const auto* setup = graph->characterInstance.setup.get();
            const void* skel  = setup ? static_cast<const void*>(setup->animationSkeleton.get()) : nullptr;
            if (!skel) {
                return "no animation skeleton";
            }
            HkArrayView parents{}, bones{};
            std::memcpy(&parents, static_cast<const std::byte*>(skel) + kSkeletonParents, sizeof(parents));
            std::memcpy(&bones, static_cast<const std::byte*>(skel) + kSkeletonBones, sizeof(bones));
            if (!parents.data || !bones.data || parents.size != bones.size || bones.size <= 0 || bones.size > Core::kMaxBones) {
                return "unexpected animation skeleton";
            }
            std::array<std::int16_t, Core::kMaxBones> par{};
            std::memcpy(par.data(), parents.data, static_cast<std::size_t>(bones.size) * sizeof(std::int16_t));
            const auto nameOf = [&](int i) -> std::string_view {
                const char* n = reinterpret_cast<const RE::hkStringPtr*>(bones.data + static_cast<std::size_t>(i) * kBoneStride)->c_str();
                return n ? std::string_view(n) : std::string_view();
            };
            if (!Core::BuildSkeleton(a_out.skeleton, bones.size, par.data(), nameOf)) {
                return "not a skeleton the driver knows";
            }
            // pose bone i = graph bone node i: checked on the bones the driver writes (a mismatch would write the wrong bone)
            for (int b = 0; b < Core::kRequired; ++b) {
                const auto i = static_cast<std::size_t>(a_out.skeleton.id[static_cast<std::size_t>(b)]);
                if (i >= graph->boneNodes.size()) {
                    a_out.skeleton.problem = std::format("bone '{}' has no graph node", Core::BoneName(b));
                    return "the graph has fewer bone nodes than the skeleton";
                }
                const auto& e = graph->boneNodes[static_cast<RE::BSTArray<RE::BShkbAnimationGraph::BoneNodeEntry>::size_type>(i)];
                if (static_cast<std::int32_t>(e.unk08) < 0 && e.node && nameOf(static_cast<int>(i)) != std::string_view(e.node->name.c_str())) {
                    a_out.skeleton.problem = std::format("skeleton bone {} is '{}' but its graph node is '{}'", i, nameOf(static_cast<int>(i)), e.node->name.c_str());
                    return "pose bones and graph nodes do not line up";
                }
            }
            // the space bone 0 lives in: its node's parent
            auto* root3D = a_actor->Get3D(false);
            RE::NiAVObject* bone0 = nullptr;
            if (!graph->boneNodes.empty()) {
                const auto& e = graph->boneNodes[0];
                if (static_cast<std::int32_t>(e.unk08) < 0 && e.node) {
                    bone0 = e.node;
                }
            }
            if (!bone0 && root3D) {
                bone0 = root3D->GetObjectByName(RE::BSFixedString(std::string(nameOf(0))));
            }
            a_out.frame.reset(bone0 && bone0->parent ? static_cast<RE::NiAVObject*>(bone0->parent) : root3D);
            return a_out.frame ? nullptr : "no 3D";
        }

        bool Usable(RE::Actor* a_actor)
        {
            // (nobody of a scene is left out)
            return a_actor && a_actor->Is3DLoaded() && (!a_actor->IsDead() || InSceneMode(a_actor->GetFormID())) && !a_actor->IsDisabled() && a_actor->GetParentCell();
        }

        // What is round a body of the scene, and why its back and its hands did not go to it. A line when it changes, one of
        // a kind a second at most.
        void Explain(Driven& d, const Core::Feedback& fb, const Core::Command& a_command, const Core::Brain::Input& a_in, GameWorld& a_world, float a_dt)
        {
            d.whyTimer -= a_dt;
            d.aroundTimer -= a_dt;
            const float k     = (std::max)(fb.body.scale, 0.01f);
            const Vec3  chest = fb.body.ToWorld((fb.shoulder[0] + fb.shoulder[1]) * 0.5f), hips = fb.body.ToWorld(fb.pelvis);
            const auto  there = [&](const Vec3& a_from, const Vec3& a_dir, float a_dist) {
                a_world.lastAir = nullptr;
                const auto h    = a_world.Cast(a_from, a_dir, a_dist * k);
                return h.hit ? std::format("{} at {:.0f}", Describe(a_world.lastHit), h.dist / k) : a_world.lastAir ? std::format("nothing (through the collision of {}, nothing drawn there)", Describe(a_world.lastAir)) : std::string("nothing");
            };
            if (d.whyTimer <= 0.0f) {
                d.whyTimer = 1.0f;
                using Why = Core::BackRest::Why;
                std::string rest;
                const auto  why = d.rest.Reason();
                switch (why) {
                case Why::kNotLooked:
                    rest = "not looked for: its hands or shoulders are driven";
                    break;
                case Why::kNotOnBack:
                    rest = "not for it: it does not lie on its back";
                    break;
                case Why::kNothing:
                    rest = std::format("nothing to rest on: {} of {} rays behind its head met something upright{}", d.rest.Rays(), Core::BackRest::kRays,
                        d.rest.Rays() >= 2 ? std::format(", but {:.0f} units apart (12 at most)", d.rest.Spread()) : d.rest.Rays() == 1 ? " (two are needed)" : "");
                    break;
                case Why::kFar:
                    rest = "something is behind its head, not near enough yet";
                    break;
                case Why::kPartner:
                    rest = "a partner that cannot give way is over it: not raised";
                    break;
                case Why::kJoined:
                    rest = "its head or a hand is joined to a partner: not raised";
                    break;
                case Why::kMoment:
                    rest = "found, about to rise";
                    break;
                case Why::kUp:
                    rest = "raised";
                    break;
                }
                const std::string key = std::format("{}{}", rest, why == Why::kUp ? static_cast<int>(d.rest.Raise() / 10.0f) : 0);
                if (key != d.whyRest) {
                    d.whyRest = key;
                    if (why == Why::kUp || why == Why::kFar || why == Why::kNothing || why == Why::kPartner || why == Why::kJoined || why == Why::kMoment) {
                        rest += std::format(" | behind its head from the hips, 12 up: {}; 24 up: {} (its head reaches {:.0f})", there(Vec3{ hips.x, hips.y, d.floorZ + 12.0f * k }, d.rest.Behind(), 120.0f),
                            there(Vec3{ hips.x, hips.y, d.floorZ + 24.0f * k }, d.rest.Behind(), 120.0f), d.rest.Reach());
                    }
                    if (why == Why::kUp) {
                        rest += std::format(" | asked {:.0f} degrees, the trunk gives {:.0f}, the head comes up {:.0f} more", d.rest.Raise(), std::fabs(fb.pitch), d.rest.Neck());
                    }
                    logger::info("[Rest] '{}': {}", d.name, rest);
                }
                std::string hands;
                const auto  state = d.brain.GetState();
                for (int s = 0; s < 2; ++s) {
                    std::string h;
                    if (a_in.holdsPartner[s]) {
                        h = "on a partner";
                    } else if (!a_in.eligible) {
                        h = "the animation's (only the first actor's hands are driven, or it is not driven now)";
                    } else if (d.gait.Paddling(s)) {
                        h = "walks on the ground";
                    } else if (d.brain.OnIt(s)) {
                        h = "is on it";
                    } else if (d.brain.Waits(s)) {
                        h = "waits: its place is out of the arm's easy reach, or across the chest";
                    } else if (d.brain.NoSolid(s)) {
                        h = "nothing solid where its palm would go";
                    } else if (a_command.hand[s].drive) {
                        h = "is driven";
                    } else if (d.env.kind == Core::Ahead::kNone) {
                        h = std::format("nothing to take ahead of the chest ({} of {} rays hit)", d.env.hits, d.env.rays);
                    } else {
                        h = std::format("free: {} seen, {:.0f} units from the shoulders, taken within {:.0f}, facing {:.1f} (-1 is square on)", Core::ToString(d.env.kind), d.brain.Gap(), d.brain.Probe(), d.brain.Facing());
                    }
                    hands += std::format("{}{} hand: {}", s ? "; " : "", s ? "right" : "left", h);
                }
                std::string same;   // the same but for the numbers is the same line
                for (const char c : hands) {
                    if (c < '0' || c > '9') {
                        same += c;
                    }
                }
                if (same != d.whyHands) {
                    d.whyHands = same;
                    logger::info("[Hands] '{}' ({}): {}", d.name, Core::ToString(state), hands);
                }
            }
            if (d.aroundTimer <= 0.0f && SceneMode::Travelling()) {
                d.aroundTimer      = 1.0f;
                const Vec3 back = [&] {   // toward the head, level; of an upright body the way its back is
                    const Vec3  t = chest - hips;
                    const float l = std::sqrt(t.x * t.x + t.y * t.y);
                    return l > 10.0f * k ? Vec3{ t.x / l, t.y / l, 0.0f } : fb.body.forward * -1.0f;
                }();
                const Vec3 side{ back.y, -back.x, 0.0f };
                Vec3       from = chest;
                from.z          = (std::max)(from.z, d.floorZ + 20.0f * k);
                std::string line = std::format("past the head {}; the other way {}; one side {}; the other {}", there(from, back, 90.0f), there(from, back * -1.0f, 90.0f), there(from, side, 60.0f), there(from, side * -1.0f, 60.0f));
                std::string same;
                for (const char c : line) {
                    if (c < '0' || c > '9') {
                        same += c;
                    }
                }
                if (same != d.around) {
                    d.around = same;
                    logger::info("[Around] '{}', from the chest: {} | clip lies {:.0f} up, floor {:.0f}", d.name, line, (hips.z - d.floorZ) / k, d.floorZ);
                }
            }
        }

        void Summary(int a_slot, Driven& d, const char* a_why)
        {
            const auto c = PoseHook::GetCounters(a_slot);
            logger::info("[Driver] '{}' [{:08X}] let go ({}): {} poses seen, {} too short to drive (last pose {} bones, needs {}) | hand steps {}, "
                         "hand targets refused as air {} | planted hand off its spot: mean {:.1f}, worst {:.1f} ({} samples) | hand node vs the "
                         "solver's hand: mean {:.1f}, worst {:.1f} ({} samples; includes one frame of the actor's own travel).",
                d.name, d.form, a_why, c.poses, c.shortPoses, c.lastCount, d.needed, d.brain.Steps(), d.brain.AirRefusals(),
                d.slipN ? d.slipSum / d.slipN : 0.0, d.slipMax, d.slipN, d.probeN ? d.probeSum / d.probeN : 0.0, d.probeMax, d.probeN);
        }

        void Free(int a_slot, const char* a_why)
        {
            auto& d = s_driven[static_cast<std::size_t>(a_slot)];
            if (!d.used) {
                return;
            }
            PoseHook::Detach(a_slot);
            if (d.wasActive || d.forced) {
                Summary(a_slot, d, a_why);
            }
            d = {};
        }

        bool Take(RE::Actor* a_actor, bool a_forced)
        {
            int slot = -1;
            for (int i = 0; i < PoseHook::kSlots; ++i) {
                if (!s_driven[static_cast<std::size_t>(i)].used) {
                    slot = i;
                    break;
                }
            }
            if (slot < 0) {
                return false;
            }
            Resolved r;
            if (const char* error = Resolve(a_actor, r, true)) {
                if (a_forced) {
                    Note(std::format("PFA: cannot drive '{}': {}{}{}", a_actor->GetName(), error, r.skeleton.problem.empty() ? "" : " - ", r.skeleton.problem));
                }
                return false;
            }
            auto& d  = s_driven[static_cast<std::size_t>(slot)];
            d        = {};
            d.used   = true;
            d.handle = a_actor->GetHandle();
            d.form   = a_actor->GetFormID();
            d.name   = a_actor->GetName();
            d.root.reset(a_actor->Get3D(false));
            d.frame  = r.frame;
            d.bones  = r.bones;
            d.needed = r.skeleton.needed;
            d.forced = a_forced;
            PoseHook::Attach(slot, r.bones, r.character, r.skeleton);
            logger::info("[Driver] watching '{}' [{:08X}]{}: skeleton {} bones (driver needs the first {}), fingers {}, forearm twist bones {}.", d.name,
                d.form, a_forced ? " (test key)" : "", r.skeleton.count, r.skeleton.needed, r.skeleton.fingers ? "yes" : "no", r.skeleton.twist ? "yes" : "no");
            return true;
        }

        // ── who is watched ──
        void RefreshWatch()
        {
            auto* player = RE::PlayerCharacter::GetSingleton();
            if (!player) {
                return;
            }
            std::vector<RE::Actor*>              wanted;
            std::vector<RE::NiPointer<RE::Actor>> keep;   // alive while this function runs
            const auto                           want = [&](RE::Actor* a) {
                if (Usable(a) && std::find(wanted.begin(), wanted.end(), a) == wanted.end()) {
                    wanted.push_back(a);
                }
            };
            for (const auto form : s_forced) {
                want(RE::TESForm::LookupByID<RE::Actor>(form));
            }
            for (const auto form : s_scene) {
                want(RE::TESForm::LookupByID<RE::Actor>(form));
            }
            const int picked = static_cast<int>(wanted.size());
            if (!Settings::clips.empty()) {
                want(player);
                if (auto* lists = RE::ProcessLists::GetSingleton()) {
                    std::vector<std::pair<float, RE::Actor*>> nearby;
                    for (const auto& h : lists->highActorHandles) {
                        auto ptr = h.get();
                        if (auto* a = ptr.get(); Usable(a)) {
                            const float dist = a->GetPosition().GetDistance(player->GetPosition());
                            if (dist <= Settings::radius) {
                                nearby.emplace_back(dist, a);
                                keep.push_back(std::move(ptr));
                            }
                        }
                    }
                    std::sort(nearby.begin(), nearby.end());
                    for (const auto& [dist, a] : nearby) {
                        if (static_cast<int>(wanted.size()) >= Settings::maxActors + picked) {
                            break;
                        }
                        want(a);
                    }
                }
            }
            for (int i = 0; i < PoseHook::kSlots; ++i) {
                auto& d = s_driven[static_cast<std::size_t>(i)];
                if (!d.used) {
                    continue;
                }
                auto  ptr = d.handle.get();
                auto* a   = ptr.get();
                const char* lost = nullptr;
                Resolved    now;
                if (!Usable(a)) {
                    lost = "unloaded, dead or disabled";
                } else if (a->Get3D(false) != d.root.get()) {
                    lost = "its 3D was replaced";
                } else if (Resolve(a, now, false) || now.bones != d.bones) {
                    lost = "its animation graph was replaced";
                } else if (std::find(wanted.begin(), wanted.end(), a) == wanted.end()) {
                    lost = "no longer near or picked";
                }
                if (lost) {
                    Free(i, lost);
                } else {
                    d.forced = Forced(d.form);
                    wanted.erase(std::find(wanted.begin(), wanted.end(), a));
                }
            }
            for (auto* a : wanted) {
                Take(a, Forced(a->GetFormID()));
            }
        }

        // ── one watched actor, one frame ──
        void Update(int a_slot, float a_dt)
        {
            auto& d   = s_driven[static_cast<std::size_t>(a_slot)];
            auto  ptr = d.handle.get();
            auto* actor = ptr.get();
            if (!Usable(actor) || actor->Get3D(false) != d.root.get() || !d.frame) {
                Free(a_slot, "unloaded or its 3D was replaced");
                return;
            }
            const auto fb = PoseHook::GetFeedback(a_slot);

            // which clips play, and does one of them ask for the driver
            d.clipTimer -= a_dt;
            if (d.clipTimer <= 0.0f) {
                d.clipTimer = 0.25f;
                std::string line;
                bool        matched = false;
                for (auto name : PoseHook::ActiveClips(a_slot)) {
                    std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                    for (const auto& want : Settings::clips) {
                        matched = matched || name.find(want) != std::string::npos;
                    }
                    line += (line.empty() ? "" : " | ") + name;
                }
                d.matched = matched;
                if (line != d.clipLine && (Settings::logClips || d.forced) && (d.forced || matched || d.wasActive)) {
                    logger::info("[Clips] '{}' [{:08X}]: {}{}", d.name, d.form, line.empty() ? "(none seen)" : line, matched ? "  <- matches sClips" : "");
                }
                d.clipLine = line;
            }
            bool eligible = Settings::enabled && (d.forced || d.matched) && !actor->IsInRagdollState() && !actor->IsInKillMove();
            if (actor->IsPlayerRef()) {
                auto* camera = RE::PlayerCamera::GetSingleton();
                eligible     = eligible && !(camera && camera->IsInFirstPerson());
            }

            // where bone 0's space is in the world, and how fast the actor moves
            Core::Xf mw;
            mw.q = Core::QFromRows(d.frame->world.rotate.entry);
            mw.t = V(d.frame->world.translate);
            mw.s = d.frame->world.scale;
            const auto pos = actor->GetPosition() - (InSceneMode(d.form) ? SceneMode::Bumped() : RE::NiPoint3{});
            if (d.havePos && a_dt > 1e-4f) {
                const Vec3 v = V(pos - d.lastPos) * (1.0f / a_dt);
                d.velocity   = Core::Lerp(d.velocity, Core::Len(v) < 2000.0f ? v : Vec3{}, Core::EaseShare(0.3f, a_dt));
            }
            d.lastPos = pos;
            d.havePos = true;

            GameWorld world;
            world.cell = actor->GetParentCell();
            const bool changing = InSceneMode(d.form) && SceneMode::Changing();
            if (changing) {   // off a bed or onto it: its clip stands on its own height, whatever is under its hips on the way
                d.hasFloor   = true;
                d.floorZ     = pos.z;
                d.floorTimer = 0.0f;
            }
            if (fb.frames > 0) {
                // the surface the actor is on: a ray down from the hips
                d.floorTimer -= changing ? 0.0f : a_dt;
                if (!changing && d.floorTimer <= 0.0f) {
                    d.floorTimer   = 0.25f;
                    const Vec3 hip = fb.body.ToWorld(fb.pelvis);
                    const auto h   = world.Cast(hip + Vec3{ 0, 0, 5.0f * fb.body.scale }, Vec3{ 0, 0, -1 }, 160.0f * fb.body.scale);
                    if (InSceneMode(d.form)) {   // hips out past a bed's edge are not up in the air: the clip still stands on the bed
                        const float most = Settings::sceneRestStep * fb.body.scale;
                        d.hasFloor       = true;
                        d.floorZ         = Core::StandsOn(h.hit, h.point.z, pos.z, most);
                        if (const bool past = h.hit && std::fabs(h.point.z - pos.z) > most; past != d.floorPast) {
                            d.floorPast = past;
                            if (Settings::verbose) {
                                logger::info("[Floor] '{}': {}", d.name, past ? std::format("under its hips is {} {:.0f} units {} than what its animation stands on: not taken for its floor.", Describe(world.lastHit),
                                    std::fabs(h.point.z - pos.z), h.point.z < pos.z ? "lower" : "higher") : "its hips are over what it stands on.");
                            }
                        }
                    } else {
                        d.hasFloor = h.hit;
                        d.floorZ   = h.hit ? h.point.z : d.floorZ;
                    }
                }
                // what is ahead (kept by the brain once it is engaged)
                d.lookTimer -= a_dt;
                const auto state = d.brain.GetState();
                if (eligible && d.lookTimer <= 0.0f && (state == Core::State::kWalk || state == Core::State::kIdle || state == Core::State::kOff)) {
                    d.lookTimer    = Settings::scanInterval;
                    const float shZ = (fb.clipShoulder[0].z + fb.clipShoulder[1].z) * 0.5f;
                    const Vec3  o   = fb.body.ToWorld({ 0, (std::min)(fb.clipShoulder[0].y, fb.shoulder[0].y) - 6.0f, 0 });
                    world.lastAir   = world.lastHit = nullptr;
                    const auto seen = Core::Look(world, o, fb.body.forward, fb.body.scale, shZ);
                    auto* const seenRef = seen.kind != Core::Ahead::kNone ? world.lastHit : nullptr;
                    // One object keeps one reading. The same railing read as bars, then a top, then a wall within a
                    // second (the clip sways the chest past its rail) had the hands change their minds each time: a
                    // different reading of the same object must be seen three looks running, and bars are kept for a
                    // second whatever a single look says.
                    bool keep = false;
                    if (seen.kind != d.env.kind && seen.kind != Core::Ahead::kNone && d.env.kind != Core::Ahead::kNone && seenRef == d.envRef) {
                        d.envAge += Settings::scanInterval;
                        keep = (d.env.kind == Core::Ahead::kBars && d.envAge < 1.0f) || ++d.envVotes < 3;
                    }
                    if (!keep) {
                        d.env      = seen;
                        d.envRef   = seenRef;
                        d.envVotes = 0;
                        d.envAge   = 0.0f;
                    }
                    std::string line = std::format("{}", Core::ToString(d.env.kind));
                    if (d.env.kind != Core::Ahead::kNone) {
                        line += std::format(" ({})", Describe(world.lastHit));
                    }
                    if (world.lastAir) {
                        line += std::format("; rays passed through air inside the collision of {}", Describe(world.lastAir));
                    }
                    if (line != d.lookLine && (d.forced || d.wasActive)) {
                        logger::info("[Look] '{}': ahead: {}", d.name, line);
                    }
                    d.lookLine = line;
                }
            }

            // scene mode: a hand that rests on another actor of the scene holds it and is left alone
            const bool inScene = InSceneMode(d.form);
            if (!inScene) {
                d.holds[0] = d.holds[1] = false;
            } else if (fb.frames > 0 && (d.holdTimer -= a_dt) <= 0.0f) {
                d.holdTimer = 0.2f;
                for (int side = 0; side < 2; ++side) {
                    const Vec3 hand = fb.body.ToWorld(fb.clipHand[side]);   // where the clip has the hand
                    bool       on   = false;
                    for (const auto& other : s_driven) {
                        if (other.used && other.form != d.form && InSceneMode(other.form) && other.root) {
                            on = on || OnBody(other.root.get(), hand, 13.0f * fb.body.scale, 13.0f * fb.body.scale);
                        }
                    }
                    // a hand at its owner's own face or head (before the face, in the hair) is free, whoever is near
                    on = on && Core::Len(fb.clipHand[side] - fb.head) > 16.0f;
                    // three looks in a row (0.6 s) before it changes: a clip that swings a hand past a partner does not flip it
                    d.holdVotes[side] = on != d.holds[side] ? d.holdVotes[side] + 1 : 0;
                    if (d.holdVotes[side] < 3) {
                        continue;
                    }
                    d.holdVotes[side] = 0;
                    logger::info("[Driver] '{}': {} hand {} a partner{}.", d.name, side == 0 ? "left" : "right", on ? "holds or is held by" : "is free of",
                        on ? " (not driven)" : "");
                    d.holds[side] = on;
                }
            }

            // scene mode: what joins this body to a partner is never moved
            Core::Joins joins;
            if (inScene && Settings::sceneJoins && fb.frames > 0) {
                d.joinAt     = Core::JoinPointsOf(fb);
                d.haveJoinAt = true;
                Core::JoinPoints others[8];
                int              count = 0;
                for (const auto& other : s_driven) {
                    if (other.used && other.form != d.form && InSceneMode(other.form) && other.haveJoinAt && count < 8) {
                        others[count++] = other.joinAt;
                    }
                }
                d.joinWatch.Update(d.joinAt, others, count, a_dt);
                bool seen[4]{};
                if (JoinSource::Take(d.form, seen)) {
                    for (int i = 0; i < 4; ++i) {
                        if (seen[i]) {
                            d.joinWatch.Report(static_cast<Core::JoinPart>(i));
                        }
                    }
                }
                joins = d.joinWatch.Get();
                std::string line = std::format("{}{}{}{}", joins.hips ? " hips" : "", joins.head ? " head" : "", joins.hand[0] ? " left hand" : "",
                    joins.hand[1] ? " right hand" : "");
                if (line != d.joinLine) {
                    logger::info("[Joins] '{}': joined to a partner at:{}{}.", d.name, line.empty() ? " nothing" : line,
                        joins.head || joins.hand[0] || joins.hand[1] ? " (its trunk stays the clip's)" : joins.hips ? " (its pelvis is not turned)" : "");
                    d.joinLine = line;
                }
            } else {
                d.joinWatch.Reset();
                d.haveJoinAt = false;
                d.joinLine.clear();
            }

            Core::Brain::Input in;
            in.holdsPartner[0] = d.holds[0] || joins.hand[0];
            in.holdsPartner[1] = d.holds[1] || joins.hand[1];
            in.feedback     = &fb;
            in.env          = &d.env;
            in.dt           = a_dt;
            in.velocity     = d.velocity;
            // scene mode: only the first actor of the scene (the first in the framework's own order) has its arms driven;
            // the others are watched, so a hand on them still counts, but their clip is left as it is
            in.eligible     = eligible && !(inScene && Settings::sceneOnlyFirst && !s_scene.empty() && d.form != s_scene.front());
            in.modelToWorld = mw;
            in.hasFloor     = d.hasFloor;
            in.floorZ       = d.floorZ;
            // scene mode: hands that are on something hold the scene within their arms' reach, and let go when the
            // player asks it on
            const bool holdOn = inScene && Settings::sceneHandsHold;
            if (holdOn) {
                in.wanted = V(SceneMode::Asked());
            }
            if (holdOn && Settings::sceneArmsFail > 0.0f && s_scene.size() > 1) {
                const auto drive = SceneMode::DriveOf(d.form);
                in.drive         = drive.Speed();
                in.hit           = drive.Hit();
                in.driveWay      = drive.Way();
                in.bumped        = V(SceneMode::Bumped());
            }
            const Core::BrainParams params{ Settings::carry, Settings::freeHands, Settings::requireApproach, Settings::approachSpeed, Settings::twist,
                inScene && Settings::sceneAnyPose, holdOn, Settings::scenePress, Settings::sceneArmsHold, Settings::sceneArmsFail };
            Core::Command           command;
            d.brain.Update(in, world, params, command);
            if (holdOn) {
                for (int side = 0; side < 2; ++side) {
                    Vec3  toward;
                    float room = 0.0f;
                    if (d.brain.Room(side, toward, room)) {
                        SceneMode::OfferRoom({ toward.x, toward.y, 0.0f }, room, "a hand holds on to what it is on: it lets go when the scene is asked on");
                    }
                    if (d.brain.RoomIn(side, toward, room)) {
                        SceneMode::OfferRoom({ toward.x, toward.y, 0.0f }, room, "an arm would be pressed together: the hand moves or lets go when the scene is asked on");
                    }
                }
                {
                    Vec3  toward;
                    float units = 0.0f;
                    if (d.brain.Drift(toward, units)) {
                        SceneMode::OfferArms(d.form, N(toward), units, d.brain.Driven());
                    }
                    const float driven = d.brain.Driven();
                    const int   can    = driven > 0.85f ? 2 : driven > 0.3f ? 1 : driven < 0.15f ? 0 : d.armsSaid;
                    if (can != d.armsSaid && in.drive >= 0.0f) {
                        d.armsSaid = can;
                        logger::info("[Arms] '{}': driven at {:.0f} units a second: {} ({}; {:.0f} units from it; chest down by {:.0f}).", d.name, in.drive,
                            can == 2 ? "its arms can't hold any more" : can == 1 ? "its arms are giving way" : "its arms hold again", Core::ToString(d.brain.GetBehaviour()), d.brain.Gap(), d.brain.Sag());
                    }
                }
                using Press      = Core::Brain::Press;
                const auto press = d.brain.Pressed();
                if (press != Press::kNone) {
                    SceneMode::OfferPress(d.form, press == Press::kPinned ? 1 : 0);
                }
                if (press != d.pressed) {
                    d.pressed = press;
                    logger::info("[Press] '{}': {}; its shoulders are {:.0f} units from it.", d.name, press == Press::kHoldsOff ? "its hands hold it off the wall" : press == Press::kGives ? "pushed on: its arms give way"
                        : press == Press::kPinned ? "it cannot keep itself off: it is against the wall, its hands flat beside its shoulders" : "it is free of the wall again", d.brain.Gap());
                }
                if (d.brain.LetGoAsked()) {
                    logger::info("[Driver] '{}': the scene is asked on: its hands let go of what they are on.", d.name);
                }
            }
            // scene mode: legs step under a scene that travels (every actor of it, driven arms or not)
            if (inScene && Settings::sceneSteps && fb.frames > 0 && !actor->IsInRagdollState()) {
                // as the clip has them: not where a rise or a giving way has put them
                d.bodyAt     = { fb.body.ToWorld(fb.clipPelvis - fb.shift), fb.body.ToWorld((fb.clipShoulder[0] + fb.clipShoulder[1]) * 0.5f - fb.shift),
                    fb.body.ToWorld(fb.clipHead - fb.shift) };
                d.nowAt      = { fb.body.ToWorld(fb.pelvis), fb.body.ToWorld((fb.shoulder[0] + fb.shoulder[1]) * 0.5f), fb.body.ToWorld(fb.head) };
                d.haveBodyAt = true;
                std::array<Vec3, 24> others{};
                int                  otherCount = 0;
                for (const auto& other : s_driven) {
                    if (other.used && other.form != d.form && InSceneMode(other.form) && other.haveBodyAt && otherCount + 3 <= static_cast<int>(others.size())) {
                        for (const auto& p : other.bodyAt) {
                            others[static_cast<std::size_t>(otherCount++)] = p;
                        }
                    }
                }
                // What a body stands on is what holds it up: the collision, not the drawn mesh. The rays the hands go
                // by pass through whatever of an object is not drawn (the gaps between the planks of a walkway): for
                // the ground under a foot that made an edge of every gap (0.1.21: a scene on Riften's boardwalk was
                // stopped at "the edge of what it lies on" every few units).
                GameWorld ground;
                ground.cell   = world.cell;
                ground.meshes = false;
                Core::Gait::Input gin{ &fb, a_dt, d.velocity, SceneMode::Travelling(), &ground, pos.z, Settings::sceneRise && s_scene.size() == 1, others.data(), otherCount, Settings::sceneEdges };
                gin.hurry = SceneMode::Hurrying();
                for (int side = 0; side < 2; ++side) {   // a hand that holds a partner, or that the brain has, does not walk
                    gin.handFree[side] = Settings::sceneHands && !d.holds[side] && !joins.hand[side] && !command.hand[side].drive;
                }
                d.gait.Update(gin, command.leg);
                command.shift = d.gait.Shift();
                SceneMode::OfferPace(d.gait.Pace(), d.gait.Drag(), d.gait.Weak());
                if (d.gait.Rests()) {   // it lies on what the scene is on: the scene stays on that
                    SceneMode::OfferResting();
                }
                // the edge of a bed or a table top: no further than what must stay on it may go
                if (d.gait.Room() < 1e5f) {
                    const auto toward = d.gait.Toward();
                    SceneMode::OfferRoom({ toward.x, toward.y, 0.0f }, d.gait.Room(), nullptr, SceneMode::RoomKind::kEdge);
                }
                if (const bool atEdge = d.gait.Room() < 2.0f; atEdge != d.atEdge) {   // who holds the scene at an edge, and by what
                    d.atEdge = atEdge;
                    if (atEdge) {
                        logger::info("[Edge] '{}': {} is at the edge of what it is on ({:.1f} units of room the way the scene goes): the scene goes no further that way.", d.name,
                            d.gait.RoomOf(), d.gait.Room());
                    }
                }
                // a body on its back sits up against what is behind its head
                if (Settings::sceneBackRest) {
                    std::array<Core::BackRest::Partner, Core::BackRest::kPartners> partners{};
                    std::array<Driven*, Core::BackRest::kPartners>                 whose{};
                    int                                                            partnerCount = 0;
                    for (auto& other : s_driven) {
                        if (other.used && other.form != d.form && InSceneMode(other.form) && other.haveBodyAt && partnerCount < Core::BackRest::kPartners) {
                            partners[static_cast<std::size_t>(partnerCount)] = { other.bodyAt[0], other.bodyAt[1], other.bodyAt[2],
                                !(other.joined.head || other.joined.hand[0] || other.joined.hand[1]), !other.joined.hips, true, other.nowAt[0], other.nowAt[1], other.nowAt[2] };
                            whose[static_cast<std::size_t>(partnerCount++)] = &other;
                        }
                    }
                    d.rest.Update({ &fb, a_dt, &world, partners.data(), partnerCount, joins.head || joins.hand[0] || joins.hand[1] }, command);
                    for (int i = 0; i < partnerCount; ++i) {   // a partner in the way of the rising trunk gives way
                        const auto  y     = d.rest.YieldOf(i);
                        Driven&     other = *whose[static_cast<std::size_t>(i)];
                        const bool  fresh = other.yieldAge < 0.3f;
                        if (y.raise > 0.5f || Core::Len(y.shift) > 0.5f) {
                            // two bodies on their backs may both ask: the larger asking stands
                            if (!fresh || y.raise >= other.yieldIn.raise || Core::Len(y.shift) > Core::Len(other.yieldIn.shift)) {
                                other.yieldIn = y;
                            }
                            other.yieldAge = 0.0f;
                        }
                    }
                    if (d.rest.Room() < 1e5f) {
                        const auto toward = d.rest.Toward();
                        SceneMode::OfferRoom({ toward.x, toward.y, 0.0f }, d.rest.Room() * fb.body.scale, nullptr, SceneMode::RoomKind::kFace);
                        SceneMode::OfferLean(d.form, { toward.x, toward.y, 0.0f });
                    }
                    if (const bool atFace = d.rest.Room() * fb.body.scale < 2.0f; atFace != d.atFace) {   // who holds the scene at a wall
                        d.atFace = atFace;
                        if (atFace) {
                            logger::info("[Rest] '{}': its head or back is at what is behind it ({:.1f} units of room): the scene goes no further that way.", d.name, d.rest.Room() * fb.body.scale);
                        }
                    }
                    if (d.rest.On() != d.restOn) {
                        d.restOn = d.rest.On();
                        logger::info("[Rest] '{}': {}", d.name, d.restOn ? std::format("its back rises onto what is behind it ({:.0f} units from the hips, {:.0f} degrees{})", d.rest.Away(),
                            d.rest.Raise(), d.rest.Held() ? ", a partner in the way of more" : d.rest.Waits() ? ", waiting for a partner to give way" : "") : "its back is the clip's again");
                    }
                } else {
                    d.rest.Reset();
                }
                if (Settings::verbose) {
                    Explain(d, fb, command, in, world, a_dt);
                }
                Core::LevelBody lies;   // for the way off a bed and onto it
                lies.rests  = d.gait.Rests();
                lies.baseZ  = pos.z;
                lies.leans  = Settings::sceneBackRest && d.rest.On();
                lies.pelvis = d.nowAt[0];
                lies.head   = d.nowAt[2];
                for (int side = 0; side < 2; ++side) {
                    lies.shoulder[side] = fb.body.ToWorld(fb.shoulder[side]);
                    lies.knee[side]     = fb.body.ToWorld(fb.knee[side]);
                    lies.foot[side]     = fb.body.ToWorld(fb.foot[side]);
                    lies.down[side]     = d.gait.Down(side) && !d.gait.Reaching(side);
                }
                lies.drop = Settings::sceneBackRest ? d.rest.Drop() * fb.body.scale : 1e6f;
                SceneMode::OfferBody(lies);
            } else {
                d.gait.Reset();
                d.rest.Reset();
                d.haveBodyAt = false;
            }
            d.yieldAge += a_dt;
            if (inScene && Settings::sceneBackRest && d.yieldAge < 0.3f && fb.frames > 0) {
                Core::BackRest::GiveWay(d.yieldIn, fb, command);
            }
            // a lying body with no leg to use goes on its hands (after the back rest: it leaves a body alone whose hands are driven)
            if (inScene && Settings::sceneSteps && fb.frames > 0) {
                d.gait.Upper(command);
                const bool paddles = d.gait.Paddling(0) || d.gait.Paddling(1);
                if (paddles != d.paddles) {
                    d.paddles = paddles;
                    logger::info("[Steps] '{}': {}.", d.name, paddles ? std::format("no leg to use (folded back over it: left {}, right {}): it goes on its hands (left {}, right {})", d.gait.Flipped(0) ? "yes" : "no",
                        d.gait.Flipped(1) ? "yes" : "no", d.gait.Paddling(0) ? "walks" : "the clip's", d.gait.Paddling(1) ? "walks" : "the clip's") : "its hands are the clip's again");
                }
            }
            // last: what nothing drives and the animation puts through a wall ends at it
            if (inScene && Settings::sceneKeepOut && fb.frames > 0 && !actor->IsInRagdollState()) {
                GameWorld solid;
                solid.cell    = world.cell;
                solid.without = SceneMode::OwnFurniture();
                d.limbs.Update({ &fb, &solid, a_dt, { d.holds[0] || joins.hand[0], d.holds[1] || joins.hand[1] }, d.hasFloor, d.floorZ }, command);
                d.limbTimer -= a_dt;
                const auto line = std::format("{}{}{}{}", d.limbs.Arm(0) ? " left hand" : "", d.limbs.Arm(1) ? " right hand" : "", d.limbs.Leg(0) ? " left foot" : "", d.limbs.Leg(1) ? " right foot" : "");
                if (line != d.limbLine && d.limbTimer <= 0.0f) {   // (no more than once a second: an animation may put it there with every beat)
                    d.limbTimer = 1.0f;
                    d.limbLine  = line;
                    logger::info("[Apart] '{}': kept at the surface the animation puts it through:{}{}.", d.name, line.empty() ? " nothing" : line, line.empty() ? "" : std::format(" ({})", Describe(solid.lastHit)));
                }
            } else {
                d.limbs.Reset();
            }
            if (inScene && Settings::sceneSoft && fb.frames > 0) {
                SoftBody::Look(d.form, d.name, d.root.get(), world.cell);
            }
            d.joined = joins;
            Core::Hold(command, joins);
            // An actor on its own keeps the root bone's forward (a stance may twist its hips against the way it goes);
            // a scene's clips turn whole bodies on their roots, and there the body faces the way its hips do.
            command.faceHips = inScene;
            PoseHook::SetCommand(a_slot, command);

            if (d.brain.Changed()) {
                const auto state = d.brain.GetState();
                std::string text = std::format("'{}': {} (posture {}{}{}{})", d.name, Core::ToString(state), Core::ToString(d.brain.GetPosture()),
                    d.brain.Untemplated() && state != Core::State::kOff ? ": no template, arms only" : "",
                    d.brain.GetBehaviour() != Core::Behaviour::kIgnore ? std::format(", {}", Core::ToString(d.brain.GetBehaviour())) : "",
                    d.env.kind == Core::Ahead::kTop && state != Core::State::kWalk && state != Core::State::kIdle && state != Core::State::kOff
                        ? std::format(", top {:.0f} above the floor", d.brain.Top()) : "");
                text += std::format("; edge {:.0f} from the shoulders, taken within {:.0f}, facing {:.2f}", d.brain.Gap(), d.brain.Probe(), d.brain.Facing());
                logger::info("[Driver] {} | read from the clip's pose: hips {:.0f}, body line {:.0f}, hip flex {:.0f}/{:.0f}, spine {:.0f}, shoulders {:.0f}, "
                             "chest {:.2f}; nearest template {:.2f} steps away (rule says {}).",
                    text, fb.posture.hips, fb.posture.line, fb.posture.hipFlex[0], fb.posture.hipFlex[1], fb.posture.spineFlex, fb.posture.shoulders,
                    fb.posture.chestUp, fb.posture.distance, Core::ToString(fb.posture.rule));
                if (Settings::notify && d.forced) {
                    RE::DebugNotification(("PFA " + text).c_str());
                }
                if (state == Core::State::kOff && d.wasActive) {
                    Summary(a_slot, d, "the driver stopped");
                    d.wasActive = false;
                    d.probeSum = d.slipSum = 0;
                    d.probeN = d.slipN = 0;
                    d.probeMax = d.slipMax = 0;
                }
            }
            d.wasActive = d.wasActive || command.active;

            // measurements: does a planted hand stay on its spot, and does the node end up where the solver put the bone
            if (fb.weight > 0.999f) {
                for (int s = 0; s < 2; ++s) {
                    Vec3 plant;
                    if (d.brain.Planted(s, plant) && !fb.clamped[s]) {
                        const float e = Core::Len(fb.body.ToWorld(fb.hand[s]) - plant) / fb.body.scale;
                        d.slipSum += e;
                        d.slipMax = (std::max)(d.slipMax, e);
                        ++d.slipN;
                    }
                }
                d.probeTimer -= a_dt;
                if (d.probeTimer <= 0.0f) {
                    d.probeTimer = 0.5f;
                    if (auto* node = d.root->GetObjectByName(RE::BSFixedString("NPC R Hand [RHnd]"))) {
                        const float e = Core::Len(V(node->world.translate) - fb.body.ToWorld(fb.hand[1])) / fb.body.scale;
                        d.probeSum += e;
                        d.probeMax = (std::max)(d.probeMax, e);
                        ++d.probeN;
                    }
                }
            }
        }

        // ── the test keys ──
        void TogglePlayer()
        {
            auto* player = RE::PlayerCharacter::GetSingleton();
            if (!player) {
                return;
            }
            const auto form = player->GetFormID();
            if (Forced(form)) {
                std::erase(s_forced, form);
                Note("PFA: the player is no longer driven.");
            } else {
                s_forced.push_back(form);
                Note("PFA: driving the player (third person). Walk into a wall, bars or a chest-high top.");
            }
            s_watchTimer = 0.0f;
        }

        void ToggleNearest()
        {
            auto* player = RE::PlayerCharacter::GetSingleton();
            auto* lists  = RE::ProcessLists::GetSingleton();
            if (!player || !lists) {
                return;
            }
            for (const auto form : s_forced) {
                if (form != player->GetFormID()) {
                    std::erase(s_forced, form);
                    Note("PFA: the picked NPC is no longer driven.");
                    s_watchTimer = 0.0f;
                    return;
                }
            }
            RE::Actor* best = nullptr;
            float      bestDist = 800.0f;
            for (const auto& h : lists->highActorHandles) {
                auto ptr = h.get();
                if (auto* a = ptr.get(); Usable(a) && !a->IsPlayerRef()) {
                    const float dist = a->GetPosition().GetDistance(player->GetPosition());
                    if (dist < bestDist) {
                        bestDist = dist;
                        best     = a;
                    }
                }
            }
            if (!best) {
                Note("PFA: no NPC within 800 units.");
                return;
            }
            s_forced.push_back(best->GetFormID());
            Note(std::format("PFA: driving '{}' ({:.0f} units away), whatever it plays.", best->GetName(), bestDist));
            s_watchTimer = 0.0f;
        }

        // What the rays see ahead of the player, with and without the drawn triangles.
        void Report()
        {
            auto* player = RE::PlayerCharacter::GetSingleton();
            auto* root   = player ? player->Get3D(false) : nullptr;
            if (!root || !player->GetParentCell()) {
                return;
            }
            const float yaw   = player->GetAngleZ();
            const float scale = player->GetScale() > 0.01f ? player->GetScale() : 1.0f;
            const Vec3  fwd{ std::sin(yaw), std::cos(yaw), 0.0f };
            const Vec3  feet = V(player->GetPosition());
            float       shZ  = 100.0f;
            if (auto* shoulder = root->GetObjectByName(RE::BSFixedString("NPC R UpperArm [RUar]"))) {
                shZ = (shoulder->world.translate.z - feet.z) / scale;
            }
            GameWorld world;
            world.cell = player->GetParentCell();
            const auto run = [&](bool a_meshes) {
                const bool before = Settings::meshRays;
                Settings::meshRays = a_meshes;
                Counters()         = {};
                world.lastAir = world.lastHit = nullptr;
                const auto env     = Core::Look(world, feet - fwd * (6.0f * scale), fwd, scale, shZ);
                Settings::meshRays = before;
                return env;
            };
            const auto  plain = run(false);
            const auto  plainCounters = Counters();
            auto* const plainHit = world.lastHit;
            const auto  exact = run(true);
            const auto  c = Counters();
            const auto  describe = [&](const Core::Env& e) {
                std::string s = Core::ToString(e.kind);
                if (e.kind == Core::Ahead::kTop) {
                    s += std::format(" {:.0f} high", (e.topZ - feet.z) / scale);
                } else if (e.kind == Core::Ahead::kBars) {
                    s += std::format(", {} bars", e.bars.size());
                }
                return s;
            };
            Note(std::format("PFA ahead: {} by collision, {} by drawn mesh. {} of {} rays that hit collision went through air.", describe(plain), describe(exact),
                c.air, c.air + c.onMesh + c.physicsOnly));
            logger::info("[Report] collision only: {} ({} rays, {} hits; last object {}).", describe(plain), plainCounters.rays, plainCounters.physicsHits,
                Describe(plainHit));
            logger::info("[Report] with drawn triangles: {} | rays {}, on drawn triangles {}, through air inside a collision shape {}, collision only "
                         "(no object or no readable mesh) {}.",
                describe(exact), c.rays, c.onMesh, c.air, c.physicsOnly);
            for (auto* ref : { world.lastHit, world.lastAir }) {
                if (ref) {
                    logger::info("[Report] {} {}: {}.", ref == world.lastAir ? "air inside the collision of" : "hit", Describe(ref), Meshes::Describe(ref));
                }
            }
            const auto m = Meshes::GetStats();
            logger::info("[Report] mesh cache: {} objects, {} shapes, {} triangles, {:.1f} MB; {} shapes unreadable so far.", m.objects, m.shapes, m.triangles,
                static_cast<double>(m.bytes) / 1048576.0, m.unreadable);
        }

        void Tick(float a_delta)
        {
            if (!PoseHook::Installed()) {
                return;
            }
            SoftBody::Restore();
            if (s_keyPlayer.exchange(false)) {
                TogglePlayer();
            }
            if (s_keyNearest.exchange(false)) {
                ToggleNearest();
            }
            if (s_keyReport.exchange(false)) {
                Report();
            }
            if (s_keyScene.exchange(false)) {
                SceneMode::Toggle();
                s_watchTimer = 0.0f;
            }
            SceneMode::Tick(a_delta);
            const float dt = std::clamp(a_delta, 0.0f, 0.1f);
            s_watchTimer -= dt;
            if (s_watchTimer <= 0.0f) {
                s_watchTimer = 0.5f;
                RefreshWatch();
            }
            for (int i = 0; i < PoseHook::kSlots; ++i) {
                if (s_driven[static_cast<std::size_t>(i)].used) {
                    Update(i, dt);
                }
            }
            SoftBody::Publish(dt);
        }

        struct PlayerUpdateHook
        {
            static void Thunk(RE::PlayerCharacter* a_this, float a_delta)
            {
                s_original(a_this, a_delta);
                Tick(a_delta);
            }
            static inline REL::Relocation<decltype(Thunk)> s_original;
        };
    }

    void Install()
    {
        REL::Relocation<std::uintptr_t> playerVtbl{ RE::VTABLE_PlayerCharacter[0] };
        PlayerUpdateHook::s_original = playerVtbl.write_vfunc(0xAD, PlayerUpdateHook::Thunk);
        Hotkeys::Install();
        const auto bind = [&](int a_key, std::atomic_bool& a_flag) {
            if (a_key > 0) {
                Hotkeys::Bind(static_cast<std::uint32_t>(a_key), [&a_flag] { a_flag.store(true); });
            }
        };
        bind(Settings::keyPlayer, s_keyPlayer);
        bind(Settings::keyNearest, s_keyNearest);
        bind(Settings::keyReport, s_keyReport);
        bind(Settings::keyScene, s_keyScene);
        SceneMode::Install();
        logger::info("[Driver] installed (PlayerCharacter::Update, test keys).");
    }

    void SetSceneActors(std::vector<RE::FormID> a_forms)
    {
        s_scene      = std::move(a_forms);
        s_watchTimer = 0.0f;
    }

    bool BodyOf(RE::FormID a_form, Core::BodyFrame& a_out)
    {
        for (int i = 0; i < PoseHook::kSlots; ++i) {
            const auto& d = s_driven[static_cast<std::size_t>(i)];
            if (d.used && d.form == a_form) {
                const auto fb = PoseHook::GetFeedback(i);
                if (fb.frames == 0) {
                    return false;
                }
                a_out = fb.body;
                return true;
            }
        }
        return false;
    }

    bool SceneAssist(RE::NiPoint3& a_move)
    {
        if (s_scene.empty()) {
            return false;
        }
        for (int i = 0; i < PoseHook::kSlots; ++i) {
            const auto& d = s_driven[static_cast<std::size_t>(i)];
            if (d.used && d.form == s_scene.front()) {
                const auto fb = PoseHook::GetFeedback(i);
                const Vec3 a  = d.brain.Assist();
                if (fb.frames == 0 || Core::Len(a) < 0.5f) {
                    return false;
                }
                a_move = N(fb.body.DirToWorld({ a.x, a.y, 0.0f }) * fb.body.scale);
                return true;
            }
        }
        return false;
    }

    void Reset(const char* a_why)
    {
        SceneMode::Reset(a_why);
        s_scene.clear();
        SoftBody::Reset();
        for (int i = 0; i < PoseHook::kSlots; ++i) {
            Free(i, a_why);
        }
        s_forced.clear();
        Meshes::Clear();
        s_watchTimer = 0.0f;
    }
}
