#include "game/JoinSource.h"

#include "Settings.h"
#include "game/SceneSource.h"

#include <mutex>
#include <unordered_map>

namespace PFA::Game::JoinSource
{
    namespace
    {
        // Version 1 of the interface (docs/framework.md): member order and types are fixed.
        enum class Site : std::uint8_t { kNone, kHead, kHipsA, kHipsB, kHipsC, kHandL, kHandR, kHands };
        struct Partner
        {
            RE::ActorHandle actor;
            Site            site;
            std::uint8_t    position;
            float           values[3];
        };
        struct Event
        {
            std::uint32_t   apiVersion, size;
            RE::ActorHandle target;
            std::uint8_t    position;
            std::uint32_t   context;
            const Partner*  self;
            const Partner*  actors;
            std::uint32_t   actorCount;
            float           values[2];
            bool            ending;
        };
        using Callback = void(__cdecl*)(const Event*, void*);
        struct Interface
        {
            std::uint32_t version, size;
            std::uint64_t (__cdecl* add)(Callback, void*);
            bool (__cdecl* remove)(std::uint64_t);
        };
        static_assert(sizeof(RE::ActorHandle) == 4 && sizeof(Partner) == 20 && offsetof(Event, self) == 24 && offsetof(Event, ending) == 52);
        constexpr std::uint32_t kVersion = 1;

        std::mutex                                         s_lock;
        std::unordered_map<RE::FormID, std::array<bool, 4>> s_seen;
        bool                                               s_present = false;

        void Mark(RE::ActorHandle a_handle, Core::JoinPart a_part)
        {
            if (const auto actor = a_handle.get()) {
                s_seen[actor->GetFormID()][static_cast<std::size_t>(a_part)] = true;
            }
        }

        // on the target's body
        void MarkSite(RE::ActorHandle a_handle, Site a_site)
        {
            switch (a_site) {
            case Site::kHead:
                Mark(a_handle, Core::JoinPart::kHead);
                break;
            case Site::kHipsA:
            case Site::kHipsB:
            case Site::kHipsC:
                Mark(a_handle, Core::JoinPart::kHips);
                break;
            case Site::kHandL:
                Mark(a_handle, Core::JoinPart::kHandL);
                break;
            case Site::kHandR:
                Mark(a_handle, Core::JoinPart::kHandR);
                break;
            case Site::kHands:
                Mark(a_handle, Core::JoinPart::kHandL);
                Mark(a_handle, Core::JoinPart::kHandR);
                break;
            default:
                break;
            }
        }

        void __cdecl OnUpdate(const Event* a_event, void*)
        {
            if (!a_event || a_event->apiVersion != kVersion || a_event->size < offsetof(Event, ending) + 1 || a_event->ending) {
                return;
            }
            const std::scoped_lock lock(s_lock);
            for (std::uint32_t i = 0; a_event->actors && i < a_event->actorCount && i < 8; ++i) {
                const Partner& p = a_event->actors[i];
                if (p.site != Site::kNone) {
                    MarkSite(a_event->target, p.site);
                    Mark(p.actor, Core::JoinPart::kHips);   // (and the partner by its hips)
                }
            }
            if (a_event->self && a_event->self->site != Site::kNone) {   // itself
                MarkSite(a_event->target, a_event->self->site);
                Mark(a_event->target, Core::JoinPart::kHips);
            }
        }
    }

    void Install()
    {
        if (!Settings::sceneJoinSource) {
            return;
        }
        const auto& names = SceneSource::Names();
        if (!names.HasJoins()) {
            logger::info("[Joins] no join source is named: joins are judged by distance alone.");
            return;
        }
        const auto module = REX::W32::GetModuleHandleA(names.joinLibrary.c_str());
        if (!module) {
            logger::info("[Joins] the join source '{}' is not installed: joins are judged by distance alone.", names.joinLibrary);
            return;
        }
        using GetApi = const Interface*(__cdecl*)();
        const auto get = reinterpret_cast<GetApi>(REX::W32::GetProcAddress(module, names.joinExport.c_str()));
        const auto api = get ? get() : nullptr;
        if (!api || api->version != kVersion || api->size < sizeof(Interface) || !api->add) {
            logger::warn("[Joins] the join source is installed, but its interface is not version {} (found {}): joins are judged by distance alone.",
                kVersion, api ? api->version : 0);
            return;
        }
        s_present = api->add(&OnUpdate, nullptr) != 0;
        logger::info("[Joins] join source {}: what it reports as joined is never moved.", s_present ? "linked" : "refused the listener");
    }

    bool Present()
    {
        return s_present;
    }

    bool Take(RE::FormID a_actor, bool a_seen[4])
    {
        if (!s_present) {
            return false;
        }
        const std::scoped_lock lock(s_lock);
        const auto             it = s_seen.find(a_actor);
        if (it == s_seen.end()) {
            return false;
        }
        bool any = false;
        for (std::size_t i = 0; i < 4; ++i) {
            a_seen[i] = it->second[i];
            any       = any || a_seen[i];
        }
        s_seen.erase(it);
        return any;
    }
}
