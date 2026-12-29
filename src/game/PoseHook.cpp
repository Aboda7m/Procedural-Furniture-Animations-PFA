#include "game/PoseHook.h"

#include <array>
#include <chrono>
#include <cstring>
#include <format>
#include <utility>

namespace PFA::Game::PoseHook
{
    namespace
    {
        using Clock = std::chrono::steady_clock;
        constexpr std::int32_t kQsBytes = 48;   // hkQsTransform: translation (4 floats), rotation (x y z w), scale (4 floats)
        constexpr int          kClips = 12;

        struct Slot
        {
            std::atomic<std::uintptr_t> bones{ 0 }, character{ 0 };
            std::mutex                  lock;      // everything below, between the animation thread and the main thread
            Core::Skeleton              skeleton;
            Core::Command               command;
            Core::Feedback              feedback;
            Core::SolverState           solver;
            Clock::time_point           last{};
            bool                        haveLast = false;
            Counters                    counters;
            std::mutex                  clipLock;
            struct Clip
            {
                char              name[160]{};
                Clock::time_point seen{};
            };
            std::array<Clip, kClips> clips{};
        };
        std::array<Slot, kSlots> s_slots;
        std::atomic_bool         s_installed{ false };
        std::atomic_int          s_attached{ 0 };

        using BoneArray = RE::BSTArray<RE::BShkbAnimationGraph::BoneNodeEntry>;

        void Drive(Slot& a_slot, std::byte* a_buffer, std::int32_t a_count)
        {
            thread_local Core::Pose pose;
            const auto&             sk = a_slot.skeleton;
            ++a_slot.counters.poses;
            a_slot.counters.lastCount = a_count;
            if (!sk.ok || a_count < sk.needed) {
                ++a_slot.counters.shortPoses;   // not every bone is in this frame's pose: nothing is guessed
                return;
            }
            const auto now = Clock::now();
            float      dt  = a_slot.haveLast ? std::chrono::duration<float>(now - a_slot.last).count() : 1.0f / 60.0f;
            dt             = std::clamp(dt, 1.0f / 240.0f, 0.1f);
            a_slot.last    = now;
            a_slot.haveLast = true;
            for (const std::int16_t bone : sk.order) {
                float f[8];
                std::memcpy(f, a_buffer + static_cast<std::size_t>(bone) * kQsBytes, sizeof(f));
                pose.t[static_cast<std::size_t>(bone)] = { f[0], f[1], f[2] };
                pose.r[static_cast<std::size_t>(bone)] = { f[4], f[5], f[6], f[7] };
            }
            Core::Solve(sk, pose, a_slot.command, a_slot.solver, a_slot.feedback, dt);
            if (!Core::Writes(a_slot.solver)) {
                return;   // idle, no leg stepping: the pose is passed on as it came
            }
            if (Core::WritesShift(a_slot.solver) && sk.id[Core::kCOM] >= 0) {   // the hips were moved: the COM bone's translation
                const auto  i = static_cast<std::size_t>(sk.id[Core::kCOM]);
                const auto& t = pose.t[i];
                const float f[3] = { t.x, t.y, t.z };
                std::memcpy(a_buffer + i * kQsBytes, f, sizeof(f));
            }
            for (int b = 0; b < Core::kBoneCount; ++b) {   // only bones the solver turned this frame; rotations only
                const int i = sk.id[static_cast<std::size_t>(b)];
                if (i < 0 || !Core::Writes(a_slot.solver, b)) {
                    continue;
                }
                const auto& q = pose.r[static_cast<std::size_t>(i)];
                const float f[4] = { q.x, q.y, q.z, q.w };
                std::memcpy(a_buffer + static_cast<std::size_t>(i) * kQsBytes + 16, f, sizeof(f));
            }
        }

        template <std::size_t I>
        struct PoseCopy
        {
            static void Thunk(const void* a_pose, BoneArray* a_bones, std::int32_t a_count)
            {
                if (s_attached.load(std::memory_order_relaxed) == 0 || !a_pose || !a_bones) {
                    s_original(a_pose, a_bones, a_count);
                    return;
                }
                const auto key = reinterpret_cast<std::uintptr_t>(a_bones);
                for (auto& slot : s_slots) {
                    if (slot.bones.load(std::memory_order_acquire) != key) {
                        continue;
                    }
                    const auto nodes = static_cast<std::int32_t>(a_bones->size());
                    const auto n     = a_count < 0 ? nodes : (std::min)(a_count, nodes);
                    if (n <= 0 || n > Core::kMaxBones) {
                        break;
                    }
                    alignas(16) thread_local std::byte buffer[Core::kMaxBones * kQsBytes];
                    std::memcpy(buffer, a_pose, static_cast<std::size_t>(n) * kQsBytes);
                    {
                        std::scoped_lock l{ slot.lock };
                        if (slot.bones.load(std::memory_order_relaxed) != key) {
                            break;   // detached meanwhile
                        }
                        Drive(slot, buffer, n);
                    }
                    s_original(buffer, a_bones, a_count);   // the engine's own pose buffer is never written
                    return;
                }
                s_original(a_pose, a_bones, a_count);
            }
            static inline REL::Relocation<decltype(Thunk)> s_original;
        };

        // 1.6.1170: the copy function and the five calls to it.
        constexpr std::uint64_t kPoseCopyId = 63856;
        struct Site
        {
            std::uint64_t  caller;
            std::ptrdiff_t offset;
        };
        constexpr std::array<Site, 5> kSites{ { { 63563, 0x285 }, { 63566, 0x71 }, { 63568, 0x382 }, { 63572, 0x2F }, { 63589, 0xC1 } } };

        // hkbClipGenerator::Generate(context, activeChildrenOutput, output, timeOffset): the Havok 2010 signature, as
        // Open Animation Replacer hooks it too. CommonLib declares the slot with the context
        // only; a thunk with that shorter signature loses the other three arguments (0.1.0 crashed that way as soon as
        // an actor was watched). All of them are passed on untouched.
        struct ClipGenerate
        {
            static void Thunk(RE::hkbClipGenerator* a_this, const RE::hkbContext& a_context, const void** a_children, void* a_output, float a_timeOffset)
            {
                if (s_attached.load(std::memory_order_relaxed) != 0 && a_this) {
                    const auto key = reinterpret_cast<std::uintptr_t>(a_context.character);
                    for (auto& slot : s_slots) {
                        if (key == 0 || slot.character.load(std::memory_order_acquire) != key) {
                            continue;
                        }
                        const char* name = a_this->animationName.c_str();
                        if (!name || !*name) {
                            break;
                        }
                        const auto       now = Clock::now();
                        std::scoped_lock l{ slot.clipLock };
                        Slot::Clip*      use = nullptr;
                        for (auto& c : slot.clips) {
                            if (std::strncmp(c.name, name, sizeof(c.name) - 1) == 0) {
                                use = &c;
                                break;
                            }
                            if (!use || c.seen < use->seen) {
                                use = &c;   // else the one not seen for the longest
                            }
                        }
                        strncpy_s(use->name, name, sizeof(use->name) - 1);
                        use->seen = now;
                        break;
                    }
                }
                s_original(a_this, a_context, a_children, a_output, a_timeOffset);
            }
            static inline REL::Relocation<decltype(Thunk)> s_original;
        };
    }

    bool Install()
    {
        if (s_installed) {
            return true;
        }
        const auto& module  = REL::Module::get();
        const auto  runtime = module.version();
        if (runtime != REL::Version(1, 6, 1170, 0)) {
            logger::error("[PoseHook] off: the pose copy's call sites are known for Skyrim 1.6.1170 only (this is {}). Nothing is hooked; "
                          "the mod does nothing on this version.",
                runtime.string());
            return false;
        }
        const auto  copy = REL::ID(kPoseCopyId).address();
        const auto& text = module.segment(REL::Segment::textx);
        const auto  inGame = [&](std::uintptr_t a) { return a >= text.address() && a < text.address() + text.size(); };
        int         hooked = 0;
        std::string sites;
        const auto  hookOne = [&]<std::size_t I>() {
            const auto   site = REL::ID(kSites[I].caller).address() + kSites[I].offset;
            const auto*  code = reinterpret_cast<const std::uint8_t*>(site);
            std::int32_t rel  = 0;
            std::memcpy(&rel, code + 1, sizeof(rel));
            const auto dest = static_cast<std::uintptr_t>(static_cast<std::intptr_t>(site) + 5 + rel);
            const auto at   = site - module.base();
            // a 5-byte call that goes to the copy, or out of the game's code (another plugin's hook of it, called after ours)
            if (code[0] != 0xE8 || (dest != copy && inGame(dest))) {
                sites += std::format("{}+0x{:X} skipped (not the pose copy)", sites.empty() ? "" : ", ", at);
                return;
            }
            PoseCopy<I>::s_original = SKSE::GetTrampoline().write_call<5>(site, PoseCopy<I>::Thunk);
            ++hooked;
            sites += std::format("{}+0x{:X}{}", sites.empty() ? "" : ", ", at, dest == copy ? "" : " (after another plugin)");
        };
        [&]<std::size_t... I>(std::index_sequence<I...>) {
            (hookOne.template operator()<I>(), ...);
        }(std::make_index_sequence<kSites.size()>{});
        if (hooked == 0) {
            logger::error("[PoseHook] off: no pose copy call site matched ({}).", sites);
            return false;
        }
        REL::Relocation<std::uintptr_t> clipVtbl{ RE::VTABLE_hkbClipGenerator[0] };
        ClipGenerate::s_original = clipVtbl.write_vfunc(0x17, ClipGenerate::Thunk);
        s_installed              = true;
        logger::info("[PoseHook] on: the final pose copy hooked at {} of 5 sites ({}); hkbClipGenerator::Generate hooked for clip names.", hooked, sites);
        return true;
    }

    bool Installed()
    {
        return s_installed.load();
    }

    void Attach(int a_slot, std::uintptr_t a_bones, std::uintptr_t a_character, const Core::Skeleton& a_skeleton)
    {
        auto& slot = s_slots[static_cast<std::size_t>(a_slot)];
        {
            std::scoped_lock l{ slot.lock };
            slot.skeleton = a_skeleton;
            slot.command  = {};
            slot.feedback = {};
            slot.solver   = {};
            slot.haveLast = false;
            slot.counters = {};
        }
        {
            std::scoped_lock l{ slot.clipLock };
            slot.clips = {};
        }
        if (slot.bones.exchange(a_bones, std::memory_order_release) == 0) {
            s_attached.fetch_add(1, std::memory_order_relaxed);
        }
        slot.character.store(a_character, std::memory_order_release);
    }

    void Detach(int a_slot)
    {
        auto& slot = s_slots[static_cast<std::size_t>(a_slot)];
        slot.character.store(0, std::memory_order_release);
        std::scoped_lock l{ slot.lock };   // a pose being solved right now finishes first
        if (slot.bones.exchange(0, std::memory_order_release) != 0) {
            s_attached.fetch_sub(1, std::memory_order_relaxed);
        }
    }

    void SetCommand(int a_slot, const Core::Command& a_command)
    {
        auto&            slot = s_slots[static_cast<std::size_t>(a_slot)];
        std::scoped_lock l{ slot.lock };
        slot.command = a_command;
    }

    Core::Feedback GetFeedback(int a_slot)
    {
        auto&            slot = s_slots[static_cast<std::size_t>(a_slot)];
        std::scoped_lock l{ slot.lock };
        return slot.feedback;
    }

    std::vector<std::string> ActiveClips(int a_slot, float a_seconds)
    {
        auto&                    slot = s_slots[static_cast<std::size_t>(a_slot)];
        std::vector<std::string> out;
        const auto               now = Clock::now();
        std::scoped_lock         l{ slot.clipLock };
        for (const auto& c : slot.clips) {
            if (c.name[0] && std::chrono::duration<float>(now - c.seen).count() <= a_seconds) {
                out.emplace_back(c.name);
            }
        }
        return out;
    }

    Counters GetCounters(int a_slot)
    {
        auto&            slot = s_slots[static_cast<std::size_t>(a_slot)];
        std::scoped_lock l{ slot.lock };
        return slot.counters;
    }
}
