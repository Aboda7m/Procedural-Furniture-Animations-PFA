// SceneSource.h
// What the plugin needs to know about a running scene of the scene framework, with none of its files touched and no plugin master.
// The names (plugin, faction, scripts) come from the framework file: core/Framework, docs/framework.md.
//
//  - An actor of a scene is in the framework's scene faction.
//  - A scene ("thread") is a quest with one of the framework's scripts; its actors fill reference aliases of that quest. So the
//    quest of an actor's alias groups a scene exactly, with no guess by distance.
//  - The scene's centre is the reference in the centre alias. A function of the script moves it, called through the Papyrus VM: it
//    runs when the VM gets to it, not at once.
// Main thread only.
#pragma once

#include "RE/Skyrim.h"

#include "core/Framework.h"

#include <vector>

namespace PFA::Game::SceneSource
{
    void Load();   // kDataLoaded, first of all: reads the framework file
    [[nodiscard]] const Core::Framework& Names();
    bool Init();   // kDataLoaded, after Load. False: the framework or its faction is not there (the scene key then does nothing)
    [[nodiscard]] bool Available();
    [[nodiscard]] bool InScene(RE::Actor* a_actor);   // in the scene faction

    struct Scene
    {
        RE::TESQuest*                         quest = nullptr;
        std::vector<RE::NiPointer<RE::Actor>> actors;   // all of the scene's actors
        RE::NiPointer<RE::TESObjectREFR>      centre;   // may be null (not readable)
        bool                                  centreIsSceneActor = false, centreIsFurniture = false;
        std::string                           threadClass;   // the bound script that was found
    };
    // The scene a_actor is in. False (a_why says why) when it is in none or the thread could not be found.
    bool Find(RE::Actor* a_actor, Scene& a_out, std::string& a_why);

    // Asks the scene's thread to centre on a_ref. False when the call could not be queued.
    bool CenterOn(RE::TESQuest* a_quest, RE::TESObjectREFR* a_ref);
}
