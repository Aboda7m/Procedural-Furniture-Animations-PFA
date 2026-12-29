// Procedural Furniture Animations
// Drives an actor's upper body on top of whatever animation it plays, from what rays find around it.
//   game/PoseHook  the two hooks (final pose copy, clip names)        core/Rig    posture reading and the solver
//   game/Director  who is watched, rays, test keys (main thread)      core/Brain  behaviour and hand stepping
//   game/Trace     physics ray refined by the object's drawn mesh     core/Scan   wall / top / bars from rays
// docs/architecture.md has the details.
#include "Settings.h"
#include "game/SoftBody.h"
#include "game/JoinSource.h"
#include "game/SceneSource.h"
#include "game/Director.h"
#include "game/PoseHook.h"

static void SKSEMessageHandler(SKSE::MessagingInterface::Message* message)
{
    switch (message->type) {
    case SKSE::MessagingInterface::kDataLoaded:
        PFA::Settings::Load();
        if (!PFA::Settings::enabled) {
            logger::info("Off (bEnabled = false): nothing is hooked.");
            break;
        }
        PFA::Game::SceneSource::Load();
        if (PFA::Game::PoseHook::Install()) {
            PFA::Game::Director::Install();
            PFA::Game::JoinSource::Install();
            PFA::Game::SoftBody::Install();
        }
        break;
    case SKSE::MessagingInterface::kPreLoadGame:
        PFA::Game::Director::Reset("loading a save");
        break;
    case SKSE::MessagingInterface::kNewGame:
        PFA::Game::Director::Reset("new game");
        break;
    default:
        break;
    }
}

extern "C" DLLEXPORT bool SKSEAPI SKSEPlugin_Load(const SKSE::LoadInterface* a_skse)
{
    REL::Module::reset();

    auto g_messaging = reinterpret_cast<SKSE::MessagingInterface*>(a_skse->QueryInterface(SKSE::LoadInterface::kMessaging));

    if (!g_messaging) {
        logger::critical("Failed to load messaging interface! This error is fatal, plugin will not load.");
        return false;
    }

    SKSE::Init(a_skse);
    const auto game = REL::Module::get().version();
    logger::info("{} v{}, the build for Skyrim {}, on Skyrim {}"sv, Plugin::NAME, Plugin::VERSION.string(), Plugin::GAME, game.string());
#if PFA_SKYRIM_17
    // (its classes are laid out as in 1.7: on an older game nothing of it may run)
    if (!Plugin::ForThisGame(game)) {
        logger::critical("This DLL was built for Skyrim 1.7. For Skyrim 1.6.1170 use the one that build.bat makes.");
        return true;
    }
#endif
    SKSE::AllocTrampoline(1 << 8);   // PoseHook: five calls, SoftBody: one, 14 bytes each

    g_messaging->RegisterListener("SKSE", SKSEMessageHandler);

    return true;
}
