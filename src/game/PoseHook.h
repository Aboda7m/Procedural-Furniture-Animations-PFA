// PoseHook.h
// Where the driver touches the animation. Two hooks, both proven in an earlier plugin of the author's:
//
//  1. The engine's copy of an animation graph's FINAL pose into the actor's skeleton nodes.
//     Every clip, blend, layer and behavior modifier has run; (pose, &BShkbAnimationGraph::boneNodes, count) holds
//     local transforms, pose bone i = skeleton bone i. For a watched actor a copy of the pose goes through
//     Core::Solve and the copy is passed on. The animation graph, its state and the clip are never changed, so the
//     clip keeps playing on every bone the solver leaves alone. Because the pose is edited before the engine
//     distributes it, the engine itself carries it to the nodes it keeps in sync (no second write to keep up).
//     Call sites are known for runtime 1.6.1170 only (Address Library IDs); each is checked before it is hooked.
//     Animation threads.
//  2. hkbClipGenerator::Generate (vtable slot 0x17, five arguments): called for every clip that is playing.
//     For watched actors the clip's animation name is noted, which is how "this actor is playing one of those
//     animations" is known without touching any file. Animation threads.
//
// Main thread side: game/Director attaches actors to slots and exchanges Command / Feedback with the solver.
#pragma once

#include "RE/Skyrim.h"

#include "core/Rig.h"

#include <atomic>
#include <mutex>
#include <string>
#include <vector>

namespace PFA::Game::PoseHook
{
    inline constexpr int kSlots = 10;

    // kDataLoaded. False (logged) when the runtime is not one the call sites are known for: nothing is hooked then.
    bool Install();
    [[nodiscard]] bool Installed();

    // ── main thread ──
    // Starts passing a_slot's poses through the solver. a_bones: &graph->boneNodes, a_character: &graph->characterInstance.
    void Attach(int a_slot, std::uintptr_t a_bones, std::uintptr_t a_character, const Core::Skeleton& a_skeleton);
    void Detach(int a_slot);   // the next pose of that actor is the graph's own
    void SetCommand(int a_slot, const Core::Command& a_command);
    [[nodiscard]] Core::Feedback GetFeedback(int a_slot);
    // Animation names of the clips that played on the slot's actor within the last a_seconds.
    [[nodiscard]] std::vector<std::string> ActiveClips(int a_slot, float a_seconds = 0.35f);

    struct Counters
    {
        std::uint32_t poses = 0;       // final poses of this actor seen
        std::uint32_t shortPoses = 0;  // of them: fewer bones than the driver needs, passed on untouched
        std::int32_t  lastCount = 0;   // bones in the last pose
    };
    [[nodiscard]] Counters GetCounters(int a_slot);
}
