#include "game/SceneSource.h"

#include "Settings.h"

#include <fstream>
#include <sstream>

#undef GetObject   // wingdi.h; RE::BSScript::Variable::GetObject is meant below

namespace PFA::Game::SceneSource
{
    namespace
    {
        constexpr auto  kPath = "Data/SKSE/Plugins/ProceduralFurnitureAnimations.framework.ini";
        Core::Framework s_names;
        RE::TESFaction* s_faction = nullptr;

        using ObjectPtr = RE::BSTSmartPointer<RE::BSScript::Object>;

        bool Thread(RE::TESQuest* a_quest, ObjectPtr& a_out, std::string* a_class)
        {
            auto* vm     = RE::BSScript::Internal::VirtualMachine::GetSingleton();
            auto* policy = vm ? vm->GetObjectHandlePolicy() : nullptr;
            if (!policy || !a_quest) {
                return false;
            }
            const auto handle = policy->GetHandleForObject(RE::FormType::Quest, a_quest);
            if (handle == policy->EmptyHandle()) {
                return false;
            }
            for (const auto& name : s_names.scripts) {
                if (vm->FindBoundObject(handle, name.c_str(), a_out) && a_out) {
                    if (a_class) {
                        *a_class = name;
                    }
                    return true;
                }
            }
            return false;
        }
    }

    void Load()
    {
        std::ifstream in(kPath, std::ios::binary);
        if (!in) {
            logger::info("[Source] {} is not there: no scenes, no join source, no soft bones. The test keys work without it.", kPath);
            return;
        }
        std::stringstream all;
        all << in.rdbuf();
        s_names = Core::ParseFramework(all.str());
        logger::info("[Source] {} read: scenes {}, join source {}, {} soft bone name(s).", kPath, s_names.HasScene() ? "named" : "not named", s_names.HasJoins() ? "named" : "not named", s_names.softBones.size());
    }

    const Core::Framework& Names()
    {
        return s_names;
    }

    bool Init()
    {
        if (!s_names.HasScene()) {
            logger::info("[Source] no scene framework is named: the scene key does nothing.");
            return false;
        }
        auto* data = RE::TESDataHandler::GetSingleton();
        s_faction  = data ? data->LookupForm<RE::TESFaction>(s_names.faction, s_names.plugin) : nullptr;
        if (!s_faction) {
            logger::info("[Source] not found (no '{}', or no faction {:06X} in it): the scene key does nothing.", s_names.plugin, s_names.faction);
            return false;
        }
        logger::info("[Source] found: scene faction [{:08X}] of '{}'.", s_faction->GetFormID(), s_names.plugin);
        return true;
    }

    bool Available()
    {
        return s_faction != nullptr;
    }

    bool InScene(RE::Actor* a_actor)
    {
        return s_faction && a_actor && a_actor->IsInFaction(s_faction);
    }

    bool Find(RE::Actor* a_actor, Scene& a_out, std::string& a_why)
    {
        a_out = {};
        if (!InScene(a_actor)) {
            a_why = "not in a scene";
            return false;
        }
        // the actor's quest aliases: the one whose quest carries the thread script is the scene
        ObjectPtr thread;
        if (const auto* aliases = a_actor->extraList.GetByType<RE::ExtraAliasInstanceArray>()) {
            RE::BSReadLockGuard lock(aliases->lock);
            for (const auto* instance : aliases->aliases) {
                if (instance && instance->quest && Thread(instance->quest, thread, &a_out.threadClass)) {
                    a_out.quest = instance->quest;
                    break;
                }
            }
        }
        if (!a_out.quest) {
            a_why = "in the scene faction, but none of its quest aliases belongs to a scene";
            return false;
        }
        {
            RE::BSReadLockGuard lock(a_out.quest->aliasAccessLock);
            for (auto* base : a_out.quest->aliases) {
                if (!base || base->GetVMTypeID() != RE::BGSRefAlias::VMTYPEID) {
                    continue;
                }
                // (the centre may be an actor too: it is not a place in the scene)
                if (!s_names.centreAlias.empty() && base->aliasName == s_names.centreAlias.c_str()) {
                    continue;
                }
                auto* actor = static_cast<RE::BGSRefAlias*>(base)->GetActorReference();
                if (!actor) {
                    continue;
                }
                // Whoever fills an actor alias is in the scene. One that cannot be carried means the scene is not
                // taken: never a part of it.
                const char* cannot = !InScene(actor) ? "is not in the scene faction" : !actor->Is3DLoaded() ? "is not loaded" : nullptr;
                logger::info("[Source] {}: '{}' [{:08X}]{}{}.", base->aliasName.c_str(), actor->GetName(), actor->GetFormID(), cannot ? ", " : "", cannot ? cannot : "");
                if (cannot) {
                    a_why = std::format("'{}' is one of its actors but {}", actor->GetName(), cannot);
                    return false;
                }
                a_out.actors.emplace_back(actor);
            }
        }
        if (a_out.actors.empty()) {
            a_why = "the thread has no loaded actors";
            return false;
        }
        // the centre: the reference in the scene script's centre property
        if (const auto* var = s_names.centreAlias.empty() ? nullptr : thread->GetProperty(s_names.centreAlias.c_str()); var && var->IsObject()) {
            if (const auto aliasObject = var->GetObject()) {
                auto* policy = RE::BSScript::Internal::VirtualMachine::GetSingleton()->GetObjectHandlePolicy();
                auto* alias  = static_cast<RE::BGSRefAlias*>(policy->GetObjectForHandle(RE::BGSRefAlias::VMTYPEID, aliasObject->GetHandle()));
                if (auto* ref = alias ? alias->GetReference() : nullptr) {
                    a_out.centre.reset(ref);
                    const auto* base = ref->GetBaseObject();
                    a_out.centreIsFurniture = base && base->Is(RE::FormType::Furniture);
                    for (const auto& actor : a_out.actors) {
                        a_out.centreIsSceneActor = a_out.centreIsSceneActor || actor.get() == ref;
                    }
                }
            }
        }
        return true;
    }

    bool CenterOn(RE::TESQuest* a_quest, RE::TESObjectREFR* a_ref)
    {
        ObjectPtr thread;
        if (!a_ref || s_names.centreFunction.empty() || !Thread(a_quest, thread, nullptr)) {
            return false;
        }
        auto* vm   = RE::BSScript::Internal::VirtualMachine::GetSingleton();
        auto* args = RE::MakeFunctionArguments(std::move(a_ref), true);
        RE::BSTSmartPointer<RE::BSScript::IStackCallbackFunctor> callback;
        return vm->DispatchMethodCall(thread, s_names.centreFunction.c_str(), args, callback);
    }
}
