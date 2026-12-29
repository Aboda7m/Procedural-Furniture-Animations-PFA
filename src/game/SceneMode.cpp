#include "game/SceneMode.h"

#include "Settings.h"
#include "core/Apart.h"
#include "core/Bump.h"
#include "core/Rig.h"
#include "game/Director.h"
#include "game/SoftBody.h"
#include "game/Rays.h"
#include "game/SceneSource.h"
#include "game/Trace.h"
#include "game/Hotkeys.h"

#include <atomic>
#include <format>
#include <vector>

namespace PFA::Game::SceneMode
{
    namespace
    {
        constexpr float kBodyMargin   = 14.0f;   // head, chest and hips stop this far from something solid (units, at scale 1)
        constexpr float kPutBack      = 2.0f;    // an actor farther than this from where it was put may have been placed again by the framework
        constexpr float kPlaced       = 6.0f;    // moved this far in one frame: placed by the framework, not pushed
        constexpr float kSameStep     = 25.0f;   // actors that all jumped within this of one another were moved as one (two stages' offsets differ by less)
        constexpr float kSameTurn     = 0.26f;   // ... and turned within this of one another (radians, 15 degrees)
        constexpr float kPushed       = 0.4f;    // farther than this: something moved it; it is set again
        constexpr float kSettle       = 0.5f;    // seconds without input before the framework is told the new centre
        constexpr float kStepInterval = 0.25f;   // stepped mode: seconds between re-centre requests

        enum class Mover
        {
            kDirect,     // the actors are set every frame
            kThroughSource,  // the thread is asked to re-centre a few times a second
            kOff,        // the scene cannot be moved (reason logged); the driver still runs
        };

        struct Member
        {
            RE::ActorHandle handle;
            RE::NiPoint3    start;       // position when the mode started
            float           startYaw = 0.0f;
            RE::NiPoint3    lastSet;
            bool            haveLast = false;
            int             placed = 0, pushed = 0;   // times the framework placed it again; frames something else moved it
            float           worstPush = 0.0f, lastYaw = 0.0f;
            int             turnedBack = 0;   // frames its heading was not the one we set
            int             streak = 0;       // frames in a row something else moved it
            int             placedHere = 0;   // of the placements, those already in the carried place
            RE::NiPoint3    prev;
            Core::Drive     drive;            // how hard it is driven by the others
            float           lost = 0.0f;      // seconds its hands have been off that
            bool            faced = false;    // `pushing` knows the way from its hands
            Core::Pushing   pushing;          // pushed on against something (core/Way)
            bool            stops = false;    // it is what stopped the scene when that was last asked to go
        };

        float s_dragNext = 0.0f, s_weakNext = 0.0f;
        using Room = Core::WayRoom;
        struct Lean
        {
            RE::FormID   form = 0;
            RE::NiPoint3 toward;
        };
        RE::NiPoint3 s_bumped;   // units all actors stand off the scene's own place as they were last set: bumped against something (core/Bump)
        std::vector<Lean> s_leans, s_leansNext;   // bodies whose back or head is on its way to what is behind it
        struct Press
        {
            RE::FormID form = 0;
            int        hands = -1;   // Core::Pushing: 0 they hold it off, 1 it is against the wall
        };
        std::vector<Press> s_press, s_pressNext;
        struct Arms
        {
            RE::FormID form = 0;
            Core::Vec3 toward;
            float      units = 0.0f, driven = 0.0f;
        };
        std::vector<Arms> s_arms, s_armsNext;
        RE::NiPoint3 s_asked;   // where the player asks the scene to go this frame, units a second
        bool         s_resting = false, s_restingNext = false;   // a body of the scene lies on what the scene is on
        std::vector<Core::LevelBody> s_bodies, s_bodiesNext;     // where the scene's bodies are
        std::vector<Room> s_rooms, s_roomsNext;   // back rests: how far the scene may go which way
        float s_pace = 0.0f, s_paceNext = 0.0f;   // what the stepping legs can keep up with: this frame's, and being gathered
        bool  s_paceKnown = false, s_paceSeen = false;

        struct State
        {
            bool                             active = false;
            bool                             moving = false;   // the movement keys carry the scene; false: it is held where it is
            float                            gait = 0.0f;      // seconds into the stepping rhythm
            float                            zGoal = 0.0f;     // height the scene is easing to
            float                            groundZ = 0.0f;   // the ground the scene's middle stands on
            bool                             yielding = false; // something else is walking the actors about: hands off until they stand still
            float                            stillFor = 0.0f;
            int                              yields = 0;
            float                            inputLog = 0.0f;
            RE::NiPoint3                     lastLogged;
            bool                             haveGround = false;
            float                            faceOffset = 0.0f;   // the leading actor's skeleton facing, from its reference heading
            bool                             haveFace = false;
            RE::TESQuest*                    quest = nullptr;
            std::vector<Member>              members;
            Core::GiveWay                    giveWay;          // rocked into something: how fast it gives, and that it did
            Core::Bump                       bump;             // how strongly they move, felt where the scene is up against something
            int                              bumpsSaid = 0;
            float                            bumpLog = 0.0f, bumpMost = 0.0f, bumpHardest = 0.0f;
            std::size_t                      lead = 0;
            RE::NiPoint3                     pivot0;       // the group's middle at the start
            RE::NiPoint3                     shift;        // travelled so far
            float                            yaw = 0.0f;   // turned so far (radians, clockwise like the game's heading)
            Mover                            mover = Mover::kDirect;
            bool                             centreKnown = false;
            bool                             tell = true;   // false: the framework keeps its own centre (furniture); the actors are only held where they were carried
            RE::NiPoint3                     centre0;
            float                            centreYaw0 = 0.0f;
            int                              centreMember = -1;   // the centre is this one of the scene's actors (its position stands in for it)
            RE::NiPointer<RE::TESObjectREFR> marker;
            bool                             dirty = false;      // moved since the framework was last told
            float                            idle = 0.0f, stepTimer = 0.0f, checkTimer = 0.0f;
            int                              movedFrames = 0, putBackFrames = 0, recentres = 0;
            float                            travelled = 0.0f, blockedFor = 0.0f;
            bool                             saidBlocked = false, saidCamera = false, ran = false;
            RE::NiPoint3                     baseShift;       // how far the scene had been carried when the framework last placed it somewhere new
            float                            baseYaw = 0.0f;
            float                            sinceMoved = 99.0f;
            // auto-walk
            float                            sinceInput = 0.0f, assistUsed = 0.0f;
            bool                             assistOff = false, assisting = false;
            int                              assists = 0;
            // bodies out of what they are through (core/Apart)
            RE::FormID                       own = 0;           // the furniture the scene is made for: its bodies may be in it
            float                            apartIn = 0.7f;    // seconds until it is looked whether a body is through something
            int                              apartTries = 3;
            float                            apartWaited = 0.0f;
            RE::NiPoint3                     apartLeft;         // what is left of the way out
            float                            keptOff = 0.0f;    // units given way (for the log)
            bool                             saidTurn = false;
            // the player on the game's own physics
            Core::Level                      level;             // the way off a bed or onto it, while the scene is on one
            float                            restFor = 0.0f;    // seconds the scene still counts as lying on what it is on
            int                              side = 1;          // the side it last went round something
            RE::NiPoint3                     cameraWay;         // the way the camera looks, as last read
            bool                             byCamera = false;  // directions go by that (false: by the leading actor)
            float                            turnedOff = 0.0f;  // degrees it goes beside the way asked
            float                            aroundLog = 0.0f;
            bool                             atEdge = false, atFace = false;   // what stopped the scene when it was last asked to go
            bool                             driving = false;   // his capsule is switched on and given a speed this frame
            int                              follow = 0;        // frames after driving in which the scene still goes by where he is
            std::uint32_t                    savedFlags = 0;
            RE::hkpCharacterStateType        savedWant = RE::hkpCharacterStateType::kOnGround;
            RE::NiPoint3                     physPrev, physDelta, physDir;
            float                            physAsked = 0.0f, physGot = 0.0f, physZ0 = 0.0f;
        };
        State s;

        // markers given to a thread as its centre must outlive the mode: they go when their scene has ended
        struct Retired
        {
            RE::NiPointer<RE::TESObjectREFR> marker;
            RE::ActorHandle                  actor;
        };
        std::vector<Retired> s_retired;

        // The player's physics capsule is switched off by the framework for the scene (its flags carry "no simulation"). Scene
        // mode switches it on while the scene travels and gives it a speed. How the game takes that speed is not
        // documented, so the ways are tried in turn, each measured against how far he really went; the first that
        // carries him is kept for the session, and if none does the ray mover takes over.
        constexpr int   kPhysMethods = 4;
        constexpr float kHavok = 69.99125f;   // Havok to game units
        int             s_physMethod = 0;
        bool            s_physProven = false, s_physDead = false;

        int              s_embedded = 0;   // body parts found inside something this session of scene mode (for the log)
        std::atomic_bool s_logInput{ false };
        std::atomic_bool s_key[6]{};   // forward, back, left, right, turn left, turn right: held (the INI's own keys)

        // The game's own movement controls, whatever they are bound to: the Forward / Back / Strafe buttons and the
        // gamepad's left stick. Read from the input events themselves, so it works while the framework has the player's
        // movement switched off.
        std::atomic_bool   s_ctl[4]{};          // forward, back, left, right
        std::atomic_bool   s_run{ false }, s_runKey{ false };   // the game's Sprint control; the INI's own run key
        std::atomic<float> s_stickX{ 0.0f }, s_stickY{ 0.0f };
        std::atomic_bool   s_saidSource{ false };

        class ControlSink : public RE::BSTEventSink<RE::InputEvent*>
        {
        public:
            RE::BSEventNotifyControl ProcessEvent(RE::InputEvent* const* a_events, RE::BSTEventSource<RE::InputEvent*>*) override
            {
                const auto* names = RE::UserEvents::GetSingleton();
                if (!a_events || !names) {
                    return RE::BSEventNotifyControl::kContinue;
                }
                for (auto* e = *a_events; e; e = e->next) {
                    if (const auto* button = e->AsButtonEvent()) {
                        const auto&                 name = button->QUserEvent();
                        if (s_logInput.load() && Settings::logKeys && (button->IsDown() || button->IsUp())) {
                            const auto dev = button->GetDevice();
                            logger::info("[Input] {} button 0x{:X} {} (the game calls it '{}')", dev == RE::INPUT_DEVICE::kKeyboard ? "keyboard" : dev == RE::INPUT_DEVICE::kMouse ? "mouse" : "gamepad",
                                button->GetIDCode(), button->IsDown() ? "down" : "up", name.c_str());
                        }
                        // running: the game's Sprint control, by its name or (a scene hands keys over with no name) by its binding
                        {
                            auto*      map   = RE::ControlMap::GetSingleton();
                            const auto dev   = button->GetDevice();
                            const bool bound = map && dev != RE::INPUT_DEVICE::kMouse && map->GetMappedKey(names->sprint.c_str(), dev) == button->GetIDCode();
                            if (name == names->sprint || bound) {
                                s_run.store(button->IsPressed());
                            }
                        }
                        const RE::BSFixedString*    all[4] = { &names->forward, &names->back, &names->strafeLeft, &names->strafeRight };
                        // During a scene the game hands keyboard presses over with no control name (the log of
                        // 0.1.9 shows W, D and Q arriving as ''), so the key is also looked up in the game's own bindings.
                        auto*      map = RE::ControlMap::GetSingleton();
                        const auto device = button->GetDevice();
                        for (int i = 0; i < 4; ++i) {
                            const bool bound = map && device != RE::INPUT_DEVICE::kMouse && map->GetMappedKey(all[i]->c_str(), device) == button->GetIDCode();
                            if (name == *all[i] || bound) {
                                s_ctl[i].store(button->IsPressed());
                                if (button->IsDown() && !s_saidSource.exchange(true)) {
                                    logger::info("[Scene] movement comes from the game's own controls ('{}' seen, button 0x{:X}).", all[i]->c_str(), button->GetIDCode());
                                }
                            }
                        }
                    } else if (e->GetEventType() == RE::INPUT_EVENT_TYPE::kThumbstick) {
                        const auto* stick = static_cast<const RE::ThumbstickEvent*>(e);
                        if (stick->IsLeft()) {
                            const float ox = s_stickX.load(), oy = s_stickY.load();
                            if (s_logInput.load() && Settings::logKeys && (std::fabs(ox - stick->xValue) > 0.3f || std::fabs(oy - stick->yValue) > 0.3f)) {
                                logger::info("[Input] left stick x {:.2f} y {:.2f}", stick->xValue, stick->yValue);
                            }
                            s_stickX.store(stick->xValue);
                            s_stickY.store(stick->yValue);
                        }
                    }
                }
                return RE::BSEventNotifyControl::kContinue;
            }
        };
        ControlSink s_sink;

        void Note(const std::string& a_text)
        {
            logger::info("[Scene] {}", a_text);
            if (Settings::notify) {
                RE::DebugNotification(("PFA: " + a_text).c_str());
            }
        }

        float Wrap(float a)
        {
            while (a > 3.14159265f) {
                a -= 6.2831853f;
            }
            while (a < -3.14159265f) {
                a += 6.2831853f;
            }
            return a;
        }
        RE::NiPoint3 Turn(const RE::NiPoint3& v, float a_yaw)   // clockwise seen from above, like GetAngleZ
        {
            const float c = std::cos(a_yaw), n = std::sin(a_yaw);
            return { v.x * c + v.y * n, -v.x * n + v.y * c, v.z };
        }
        RE::NiPoint3 Carried(const RE::NiPoint3& a_start)
        {
            return s.pivot0 + Turn(a_start - s.pivot0, s.yaw) + s.shift;
        }

        void DropMarker(RE::NiPointer<RE::TESObjectREFR>& a_marker)
        {
            if (a_marker) {
                a_marker->Disable();
                a_marker->SetDelete(true);
                a_marker.reset();
            }
        }

        void End(const std::string& a_why, bool a_tellSource);

        // The actor's physics capsule as the game has it now (read only).
        std::string Capsule(RE::Actor* a_actor)
        {
            auto* c = a_actor ? a_actor->GetCharController() : nullptr;
            if (!c) {
                return "no physics capsule";
            }
            RE::hkVector4 p, v;
            c->GetPositionImpl(p, false);
            c->GetLinearVelocityImpl(v);
            alignas(16) float pf[4], vf[4];
            _mm_store_ps(pf, p.quad);
            _mm_store_ps(vf, v.quad);
            const float k   = kHavok;
            const auto  ref = a_actor->GetPosition();
            return std::format("capsule state {}, flags 0x{:X}, {:.1f} units from the reference (height {:+.1f}), speed ({:.0f}, {:.0f}, {:.0f})",
                static_cast<int>(c->context.currentState), c->flags.underlying(),
                std::sqrt((pf[0] * k - ref.x) * (pf[0] * k - ref.x) + (pf[1] * k - ref.y) * (pf[1] * k - ref.y)), pf[2] * k - ref.z, vf[0] * k, vf[1] * k, vf[2] * k);
        }

        const char* PhysMethodName(int a_method)
        {
            static const char* const names[kPhysMethods] = { "capsule on, speed set on it", "capsule on, asked to stand on the ground, speed set on it",
                "capsule on, on the ground, speed given as a push (velocityMod)", "capsule on, on the ground, speed set every way" };
            return a_method >= 0 && a_method < kPhysMethods ? names[a_method] : "none";
        }

        void PhysicsBegin(RE::Actor* a_player)
        {
            auto* c = a_player->GetCharController();
            if (!c || s.driving) {
                return;
            }
            s.savedFlags = c->flags.underlying();
            s.savedWant  = c->wantState;
            c->flags.reset(RE::CHARACTER_FLAGS::kNoSim);
            c->flags.set(RE::CHARACTER_FLAGS::kNoCharacterCollisions);   // the partner stands inside his capsule
            s.driving  = true;
            s.physPrev = a_player->GetPosition();
            s.physZ0   = s.physPrev.z;
            s.physDelta = {};
        }

        // a_velocity: game units a second, level
        void PhysicsDrive(RE::Actor* a_player, const RE::NiPoint3& a_velocity)
        {
            auto* c = a_player->GetCharController();
            if (!c) {
                return;
            }
            RE::hkVector4 cur;
            c->GetLinearVelocityImpl(cur);
            alignas(16) float f[4];
            _mm_store_ps(f, cur.quad);
            const RE::hkVector4 level(a_velocity.x / kHavok, a_velocity.y / kHavok, 0.0f, 0.0f);
            const RE::hkVector4 full(a_velocity.x / kHavok, a_velocity.y / kHavok, std::isfinite(f[2]) ? f[2] : 0.0f, 0.0f);   // its own fall is kept
            if (s_physMethod >= 1) {
                c->wantState = RE::hkpCharacterStateType::kOnGround;
            }
            if (s_physMethod == 0 || s_physMethod == 1 || s_physMethod == 3) {
                c->SetLinearVelocityImpl(full);
            }
            if (s_physMethod >= 2) {
                c->velocityMod  = level;
                c->velocityTime = 0.2f;
            }
            if (s_physMethod == 3) {
                c->outVelocity = full;
            }
        }

        void PhysicsEnd(RE::Actor* a_player)
        {
            if (!s.driving) {
                return;
            }
            s.driving = false;
            s.follow  = 3;
            auto* c   = a_player ? a_player->GetCharController() : nullptr;
            if (!c) {
                return;
            }
            const RE::hkVector4 zero(0.0f, 0.0f, 0.0f, 0.0f);
            c->SetLinearVelocityImpl(zero);
            c->velocityMod  = zero;
            c->velocityTime = 0.0f;
            c->flags        = static_cast<RE::CHARACTER_FLAGS>(s.savedFlags);   // as the framework left it
            c->wantState    = s.savedWant;
        }

        // Asks the thread to centre on where the scene's centre has been carried to.
        bool TellSource()
        {
            if (!s.centreKnown || !s.tell || !s.quest) {
                return false;
            }
            auto leadPtr = s.members[s.lead].handle.get();
            if (!leadPtr) {
                return false;
            }
            if (!s.marker) {
                auto* xmarker = RE::TESForm::LookupByID<RE::TESBoundObject>(0x3B);
                s.marker      = xmarker ? leadPtr->PlaceObjectAtMe(xmarker, false) : nullptr;
                if (!s.marker) {
                    logger::warn("[Scene] could not place a centre marker; the framework is not told the new centre.");
                    s.centreKnown = false;
                    return false;
                }
            }
            const auto pos = Carried(s.centre0);
            s.marker->SetPosition(pos);
            s.marker->SetAngle({ 0.0f, 0.0f, s.centreYaw0 + s.yaw });
            if (!SceneSource::CenterOn(s.quest, s.marker.get())) {
                logger::warn("[Scene] the thread did not take the CenterOnObject call.");
                return false;
            }
            ++s.recentres;
            s.dirty = false;
            return true;
        }

        void End(const std::string& a_why, bool a_tellSource)
        {
            if (!s.active) {
                return;
            }
            if (a_tellSource && s.dirty && s.mover != Mover::kOff) {
                TellSource();
            }
            if (s.driving) {
                PhysicsEnd(RE::PlayerCharacter::GetSingleton());
            }
            logger::info("[Scene] the player's physics this session: {}.", s_physDead ? "did not carry him; the ray mover was used" : s_physProven
                ? std::format("carried him ({})", PhysMethodName(s_physMethod)) : !Settings::scenePhysics ? "off (bScenePhysics)" : "not settled yet (the scene travelled too little)");
            Director::SetSceneActors({});
            s_logInput.store(false);
            logger::info("[Scene] body parts found inside something and ignored: {} ray(s); given way to walls: {:.0f} units.", s_embedded, s.keptOff);
            logger::info("[Scene] off ({}): moved {:.0f} units, turned {:.0f} deg; mover {}; frames with movement {}, of them {} where an actor "
                         "had been put back by something else; the framework asked to re-centre {} time(s); let go for something else moving the actors {} time(s).",
                a_why, s.travelled, s.yaw * 57.2958f,
                s.mover == Mover::kDirect ? "direct (every frame)" : s.mover == Mover::kThroughSource ? "through the framework (stepped)" : "off", s.movedFrames,
                s.putBackFrames, s.recentres, s.yields);
            for (std::size_t i = 0; i < s.members.size(); ++i) {
                if (auto ptr = s.members[i].handle.get()) {
                    logger::info("[Scene] '{}': placed again by the framework {} time(s), {} of them already where the scene was carried (each taken as its new place in the formation); moved by something else on {} frame(s), worst {:.1f} units (set back); heading changed by something else on {} frame(s).",
                        ptr->GetName(), s.members[i].placed, s.members[i].placedHere, s.members[i].pushed, s.members[i].worstPush, s.members[i].turnedBack);
                }
            }
            if (s.marker) {   // the thread may still use it as its centre
                s_retired.push_back({ s.marker, s.members[s.lead].handle });
            }
            s = {};
            s_bumped = {};
            if (Settings::notify) {
                RE::DebugNotification(("PFA: scene mode off (" + a_why + ").").c_str());
            }
        }

        void Start()
        {
            auto* player = RE::PlayerCharacter::GetSingleton();
            if (!player) {
                return;
            }
            if (!SceneSource::Available()) {
                Note("The framework was not found; the scene key does nothing.");
                return;
            }
            // the player's scene, else the nearest scene actor's
            RE::NiPointer<RE::Actor> pick;
            if (SceneSource::InScene(player)) {
                pick.reset(player);
            } else if (auto* lists = RE::ProcessLists::GetSingleton()) {
                float best = 2000.0f;
                for (const auto& h : lists->highActorHandles) {
                    auto ptr = h.get();
                    if (auto* a = ptr.get(); a && a->Is3DLoaded() && SceneSource::InScene(a)) {
                        const float d = a->GetPosition().GetDistance(player->GetPosition());
                        if (d < best) {
                            best = d;
                            pick = ptr;
                        }
                    }
                }
            }
            if (!pick) {
                Note("no scene here.");
                return;
            }
            SceneSource::Scene scene;
            std::string   why;
            if (!SceneSource::Find(pick.get(), scene, why)) {
                Note(std::format("cannot take the scene of '{}': {}.", pick->GetName(), why));
                return;
            }
            s        = {};
            s.active = true;
            if (!s_physProven) {   // a wall in the way of the first steps can fail a way that works: each scene tries afresh
                s_physMethod = 0;
                s_physDead   = false;
            }
            s.quest  = scene.quest;
            std::vector<RE::FormID> forms;
            std::string             names;
            std::vector<RE::NiPointer<RE::Actor>> unique;   // the 0.1.10 log had the player in the scene's list twice
            for (const auto& actor : scene.actors) {
                if (actor && std::find(unique.begin(), unique.end(), actor) == unique.end()) {
                    unique.push_back(actor);
                }
            }
            scene.actors = unique;
            for (const auto& actor : scene.actors) {
                Member m;
                m.handle   = actor->GetHandle();
                m.start    = actor->GetPosition();

                m.startYaw = actor->GetAngleZ();
                s.members.push_back(m);
                s.pivot0 += m.start;
                forms.push_back(actor->GetFormID());
                names += std::format("{}'{}'", names.empty() ? "" : ", ", actor->GetName());
            }
            s.pivot0 /= static_cast<float>(s.members.size());
            // the leading actor: the one with nobody in front of it (its facing points away from the others)
            float bestScore = -1e9f;
            for (std::size_t i = 0; i < s.members.size(); ++i) {
                const float        yaw = s.members[i].startYaw;
                const RE::NiPoint3 fwd{ std::sin(yaw), std::cos(yaw), 0.0f };
                const float        score = fwd.Dot(s.members[i].start - s.pivot0);
                if (score > bestScore) {
                    bestScore = score;
                    s.lead    = i;
                }
            }
            s.mover  = Settings::sceneMove ? Mover::kDirect : Mover::kOff;
            s.moving = s.mover != Mover::kOff;
            s.tell   = Settings::sceneTellSource;
            std::string centre = "not readable: the framework will not be told where the scene went, and a stage change may put it back";
            if (scene.centre) {
                s.centreKnown = true;
                s.centre0     = scene.centre->GetPosition();
                s.centreYaw0  = scene.centre->GetAngleZ();
                s.own         = scene.centreIsFurniture ? scene.centre->GetFormID() : 0;
                centre        = std::format("{} at ({:.0f}, {:.0f}, {:.0f})", Describe(scene.centre.get()), s.centre0.x, s.centre0.y, s.centre0.z);
                if (scene.centreIsFurniture) {
                    s.tell = false;   // a marker cannot stand in for the furniture the scene needs
                    centre += "; furniture: the framework keeps it as its centre whatever bSceneTellSource says";
                } else if (scene.centreIsSceneActor) {
                    centre += "; the centre is one of the scene's actors, so its position stands in for the centre (re-centring may shift the scene by that actor's offset)";
                    for (std::size_t i = 0; i < scene.actors.size(); ++i) {
                        if (scene.actors[i].get() == scene.centre.get()) {
                            s.centreMember = static_cast<int>(i);
                        }
                    }
                }
            }
            Director::SetSceneActors(forms);
            s_logInput.store(true);
            s_embedded = 0;
            for (const auto& actor : scene.actors) {
                logger::info("[Scene] '{}': {}.", actor->GetName(), Capsule(actor.get()));
            }
            logger::info("[Scene] on: thread script {} on quest [{:08X}]; actors {}; leading actor '{}'; centre {}; mover {}.", scene.threadClass,
                scene.quest->GetFormID(), names, scene.actors[s.lead]->GetName(), centre, s.mover == Mover::kOff ? "off" : "direct");
            if (Settings::notify) {
                RE::DebugNotification(std::format("PFA: scene mode on, {} actor(s){}.", s.members.size(),
                    s.mover == Mover::kOff ? " (this scene is not moved)" : "; move with the movement keys").c_str());
            }
        }

        // What holds bodies up and stands in their way low down: collision, whatever of it is drawn.
        struct Ground final : Core::IWorld
        {
            RE::TESObjectCELL* cell = nullptr;
            Core::SurfaceHit   Cast(const Core::Vec3& a_from, const Core::Vec3& a_dir, float a_dist) override
            {
                const RE::NiPoint3 from{ a_from.x, a_from.y, a_from.z }, dir{ a_dir.x, a_dir.y, a_dir.z };
                const auto         h = Trace(cell, from, from + dir * a_dist, false);
                Core::SurfaceHit   out;
                out.hit    = h.hit;
                out.dist   = h.dist;
                out.point  = { h.point.x, h.point.y, h.point.z };
                out.normal = { h.normal.x, h.normal.y, h.normal.z };
                return out;
            }
        };

        // What a head, chest or hip meets: collision refined by the drawn mesh, as the hands see it.
        struct Seen final : Core::IWorld
        {
            RE::TESObjectCELL* cell = nullptr;
            RE::FormID         without = 0;   // seen through: the furniture the scene is made for
            RE::TESObjectREFR* lastHit = nullptr;
            Core::SurfaceHit   Cast(const Core::Vec3& a_from, const Core::Vec3& a_dir, float a_dist) override
            {
                const RE::NiPoint3 from{ a_from.x, a_from.y, a_from.z }, dir{ a_dir.x, a_dir.y, a_dir.z };
                auto               h    = Trace(cell, from, from + dir * a_dist, Settings::meshRays);
                float              past = 0.0f;
                for (int i = 0; i < 6 && without && h.hit && h.ref && h.ref->GetFormID() == without; ++i) {
                    past += h.dist + 1.0f;
                    if (past >= a_dist) {
                        return {};
                    }
                    h = Trace(cell, from + dir * past, from + dir * a_dist, Settings::meshRays);
                }
                if (without && h.hit && h.ref && h.ref->GetFormID() == without) {
                    return {};
                }
                lastHit = h.hit ? h.ref : lastHit;
                Core::SurfaceHit out;
                out.hit    = h.hit;
                out.dist   = h.dist + past;
                out.point  = { h.point.x, h.point.y, h.point.z };
                out.normal = { h.normal.x, h.normal.y, h.normal.z };
                return out;
            }
        };

        int HandsOf(RE::FormID a_form)
        {
            for (const auto& p : s_press) {
                if (p.form == a_form) {
                    return p.hands;
                }
            }
            return -1;
        }

        // Where the hips, chest and head of the scene's actors are (those with a skeleton to read).
        std::vector<Core::WayBody> WayBodies(const std::vector<RE::NiPointer<RE::Actor>>& a_actors, std::vector<RE::Actor*>& a_whose)
        {
            std::vector<Core::WayBody> out;
            a_whose.clear();
            for (const auto& actor : a_actors) {
                auto* root = actor->Get3D(false);
                if (!root) {
                    continue;
                }
                Core::WayBody b;
                bool          all = true;
                int           k   = 0;
                for (const char* name : { "NPC Pelvis [Pelv]", "NPC Spine2 [Spn2]", "NPC Head [Head]" }) {
                    auto* node = root->GetObjectByName(RE::BSFixedString(name));
                    all        = all && node;
                    if (node) {
                        const auto& t = node->world.translate;
                        b.part[k]     = { t.x - s_bumped.x, t.y - s_bumped.y, t.z };   // (the scene's own place)
                    }
                    ++k;
                }
                if (!all) {
                    continue;
                }
                b.baseZ = actor->GetPosition().z;
                b.scale = actor->GetScale() > 0.01f ? actor->GetScale() : 1.0f;
                for (const auto& l : s_leans) {
                    if (l.form == actor->GetFormID()) {
                        b.leans  = true;
                        b.toward = { l.toward.x, l.toward.y, 0.0f };
                    }
                }
                if (Settings::scenePress) {
                    b.chest = (std::max)(Settings::scenePressChest, SoftBody::Chest(actor->GetFormID()));   // (a bigger chest stops farther out)
                    if (Core::BodyFrame frame; Director::BodyOf(actor->GetFormID(), frame)) {
                        const Core::Vec3 level{ frame.forward.x, frame.forward.y, 0.0f };
                        b.forward = Core::Len(level) > 0.3f ? Core::Norm(level) : Core::Vec3{};
                    }
                    for (const auto& m : s.members) {
                        b.press = m.handle == actor->GetHandle() ? m.pushing.Amount() : b.press;
                    }
                }
                out.push_back(b);
                a_whose.push_back(actor.get());
            }
            return out;
        }

        // What is at a_dist from that part, by name (for the log).
        std::string Named(const std::vector<Core::WayBody>& a_bodies, const std::vector<RE::Actor*>& a_whose, const Core::WayStop& a_stop, const RE::NiPoint3& a_dir)
        {
            static const char* const parts[] = { "the hips", "the chest", "the head" };
            if (a_stop.body < 0 || a_stop.body >= static_cast<int>(a_bodies.size())) {
                return "?";
            }
            const auto& b = a_bodies[static_cast<std::size_t>(a_stop.body)];
            auto*       a = a_whose[static_cast<std::size_t>(a_stop.body)];
            const auto& p = b.part[a_stop.part];
            RE::NiPoint3 from{ p.x, p.y, (std::max)(p.z, b.baseZ + (Settings::sceneStepUp + 2.0f) * b.scale) };
            const auto   h = Trace(a->GetParentCell(), from, from + a_dir * (a_stop.dist + 2.0f), Settings::meshRays);
            return std::format("{} of '{}' {} {:.0f} units from {}", parts[a_stop.part], a->GetName(), a_stop.part == 0 ? "are" : "is", a_stop.dist, h.hit ? Describe(h.ref) : "something");
        }

        // The way the camera looks, level: from its own turn, or (looking steeply down, or if that turn is not what it
        // seems) from where it stands to the scene. False: no third-person camera to go by.
        bool CameraWay(const RE::NiPoint3& a_scene, RE::NiPoint3& a_out)
        {
            auto* camera = RE::PlayerCamera::GetSingleton();
            if (!camera || !camera->cameraRoot || camera->IsInFirstPerson()) {
                return false;
            }
            const auto&  world = camera->cameraRoot->world;
            RE::NiPoint3 look{ world.rotate.entry[0][1], world.rotate.entry[1][1], 0.0f }, to = a_scene - world.translate;
            to.z              = 0.0f;
            const float level = look.Length(), away = to.Length();
            if (level > 0.2f) {
                look /= level;
                // far from the scene the two must agree roughly: the camera looks at it
                if (away < 100.0f || (look.x * to.x + look.y * to.y) / away > 0.3f) {
                    a_out = look;
                    return true;
                }
            }
            if (away > 30.0f) {
                a_out = to / away;
                return true;
            }
            return false;
        }

        // A body may be through something where the scene stands now: it is looked in a moment, when the actors are in the pose.
        void LookApart()
        {
            s.apartIn     = 0.7f;
            s.apartTries  = 3;
            s.apartWaited = 0.0f;
            s.apartLeft   = {};
        }

        // Out of what the bodies are through, a little a frame. True: the scene was moved.
        bool KeepApart(Seen a_seen, float a_scale, float a_dt)
        {
            a_seen.without = s.own;
            if (s.apartTries > 0 && (s.apartIn -= a_dt) <= 0.0f && s.apartLeft.Length() < 0.01f) {
                s.apartWaited += a_dt;
                if (s_bodies.empty() || (s_bodies.size() < s.members.size() && s.apartWaited < 2.0f)) {
                    return false;   // not all of them have a pose yet
                }
                --s.apartTries;
                s.apartIn      = 0.4f;
                const auto way = Core::FindWayOut(a_seen, s_bodies.data(), static_cast<int>(s_bodies.size()), a_scale);
                const float l  = Core::Len(way.by);
                if (l > 0.5f) {
                    // the ground there: about where it is here, or the scene would be put down a step or in the air
                    const auto mid  = Carried(s.pivot0);
                    const auto high = RE::NiPoint3{ 0, 0, 40.0f * a_scale }, deep = RE::NiPoint3{ 0, 0, 80.0f * a_scale }, by = RE::NiPoint3{ way.by.x, way.by.y, 0.0f };
                    const auto here = Trace(a_seen.cell, mid + high, mid - deep, false), there = Trace(a_seen.cell, mid + by + high, mid + by - deep, false);
                    if (here.hit && (!there.hit || std::fabs(there.point.z - here.point.z) > Settings::sceneRestStep * a_scale)) {
                        logger::info("[Apart] {} part(s) of the bodies are through something ({:.0f} units at most); {:.0f} units away they would be out of it, but the ground is not the same there: the scene stays.", way.parts, way.deep, l);
                        s.apartTries = 0;
                        return false;
                    }
                    s.apartLeft = by;
                    logger::info("[Apart] {} part(s) of the bodies are through something or too near it ({:.0f} units deep at most, last seen: {}): the scene goes {:.0f} units, ({:+.0f}, {:+.0f}); {:.0f} units deep after that.",
                        way.parts, way.deep, Describe(a_seen.lastHit), l, by.x, by.y, way.left);
                } else {
                    if (way.parts > 0) {
                        logger::info("[Apart] {} part(s) of the bodies are through something ({:.0f} units at most, last seen: {}), and no way out of it was found: the scene stays.", way.parts, way.deep, Describe(a_seen.lastHit));
                    }
                    s.apartTries = 0;
                }
            }
            const float left = s.apartLeft.Length();
            if (left < 0.01f) {
                return false;
            }
            const float go = (std::min)(left, 90.0f * a_scale * a_dt);
            const auto  by = s.apartLeft * (go / left);
            s.apartLeft    = s.apartLeft - by;
            s.shift += by;
            s.travelled += go;
            s.haveGround = false;
            s.dirty      = true;
            s.apartIn    = 0.4f;
            return true;
        }

        void Move(float a_dt)
        {
            std::vector<RE::NiPointer<RE::Actor>> actors;
            for (const auto& m : s.members) {
                auto ptr = m.handle.get();
                if (!ptr || !ptr->Is3DLoaded() || !SceneSource::InScene(ptr.get())) {
                    End("the scene ended or an actor unloaded", false);
                    return;
                }
                actors.push_back(std::move(ptr));
            }
            if (s.mover == Mover::kOff) {
                return;
            }
            const bool carried = s.shift.Length() > 0.0f || s_bumped.Length() > 0.0f || s.yaw != 0.0f || s.driving || s.follow > 0;

            // What something else did to the actors since they were set. The framework places each actor again at every stage,
            // in its own frame and with that stage's own offsets: that position becomes the actor's new place in the
            // formation, or a later stage would be played with an earlier stage's spacing. Anything else (the game's
            // character controller, the player's own movement keys) is a push and is undone.
            int pi = -1;   // the player's place among the scene's actors
            for (std::size_t i = 0; i < actors.size(); ++i) {
                if (actors[i]->IsPlayerRef()) {
                    pi = static_cast<int>(i);
                }
            }
            bool putBack = false, playerPlaced = false;
            // Did every actor jump, and all by the same step? Then the framework has put the scene, whole, back where it
            // has its centre, and that is never "where the scene was carried", however near it is. (0.1.23 took
            // any jump of less than 80 units as the framework placing the actors where the scene stands. In the game a
            // scene carried 65 units from where its animation had been picked went back those 65 units at the next
            // stage change, without a line in the log, and its middle was left behind.)
            // And all turned alike: a new animation picked where the scene stands can move everybody by much the same
            // step too, but turns a partner round. That is a new formation, not the old one put back. (0.1.25 and
            // 0.1.26 did not ask, and could leave the pair standing as the old animation had them.)
            bool wholeScene = carried && s.mover == Mover::kDirect && !actors.empty();
            {
                RE::NiPoint3 first;
                float        firstTurn = 0.0f;
                for (std::size_t i = 0; i < actors.size() && wholeScene; ++i) {
                    const auto& m = s.members[i];
                    if (!m.haveLast) {
                        wholeScene = false;
                        break;
                    }
                    const bool onPhysics = static_cast<int>(i) == pi && (s.driving || s.follow > 0);
                    const auto jump      = actors[i]->GetPosition() - (onPhysics ? s.physPrev : m.lastSet);
                    const float turned   = Wrap(actors[i]->GetAngleZ() - m.lastYaw);
                    if (i == 0) {
                        first     = jump;
                        firstTurn = turned;
                    }
                    wholeScene = jump.Length() > kPlaced && (jump - first).Length() < kSameStep && std::fabs(Wrap(turned - firstTurn)) < kSameTurn;
                }
            }
            for (std::size_t i = 0; i < actors.size() && s.mover == Mover::kDirect; ++i) {
                auto&      m   = s.members[i];
                const auto now = actors[i]->GetPosition();
                if (!carried) {   // nothing carried yet: the framework's placement is the formation
                    if (now.GetDistance(m.start) > kPlaced) {
                        LookApart();
                    }
                    m.start    = now;
                    m.startYaw = actors[i]->GetAngleZ();
                    continue;
                }
                if (!m.haveLast) {
                    continue;
                }
                if (static_cast<int>(i) == pi && (s.driving || s.follow > 0)) {
                    // the player is where the game's physics took him: that is expected, not a push
                    if (now.GetDistance(s.physPrev) <= kPlaced) {
                        m.streak = 0;
                        continue;
                    }
                    playerPlaced = true;   // a jump all the same: the framework placed him
                }
                const float off = now.GetDistance(m.lastSet);
                if (off <= kPushed) {
                    m.streak = 0;
                    continue;
                }
                ++m.streak;
                putBack = true;
                if (off > kPlaced) {
                    // A jump: the framework placed it (a new stage, or a new scene picked from its menu). Either in its own
                    // frame, back where the scene began, or already where the scene was carried to (it centres a
                    // changed scene on the player as he stands). Both become the actor's new place in the formation;
                    // going back to the old one would play the new scene with the old scene's spacing, the actors
                    // inside each other.
                    //
                    // Which of the two it is. The log of 0.1.10 shows a stage change putting the scene back 174 units, to
                    // where it had been when its animation was picked: the framework's centre was still there. A placement in
                    // the framework's own frame only changes the actor's place in the formation; the scene stays where it was
                    // carried. The framework's frame is the scene as it was carried when the framework last placed it "here"
                    // (baseShift, baseYaw); when a far jump does not fit that either, the frame is learnt from the jump.
                    const float angle = actors[i]->GetAngleZ();
                    const float inOwn = now.GetDistance(s.pivot0 + Turn(m.start - s.pivot0, s.baseYaw) + s.baseShift);
                    if (!(inOwn < 40.0f && inOwn < off) && off < 80.0f && !wholeScene) {
                        m.start     = s.pivot0 + Turn(now - s.shift - s.pivot0, -s.yaw);
                        m.startYaw  = angle - s.yaw;
                        s.baseShift = s.shift;
                        s.baseYaw   = s.yaw;
                        ++m.placedHere;
                    } else {
                        // (a scene put back whole has one frame, the first actor's: one each would undo the new spacing)
                        if (!(inOwn < 40.0f && inOwn < off) && !(wholeScene && i > 0)) {
                            s.baseYaw   = Wrap(angle - m.startYaw);
                            s.baseShift = now - (s.pivot0 + Turn(m.start - s.pivot0, s.baseYaw));
                        }
                        m.start    = s.pivot0 + Turn(now - s.baseShift - s.pivot0, -s.baseYaw);
                        m.startYaw = angle - s.baseYaw;
                        logger::info("[Scene] the framework put '{}' back in its own place, {:.0f} units from where the scene was carried: the scene stays where it was carried.",
                            actors[i]->GetName(), off);
                    }
                    m.streak = 0;
                    ++m.placed;
                    LookApart();
                } else {
                    ++m.pushed;
                    m.worstPush = (std::max)(m.worstPush, off);
                }
            }
            // The scene turns about the middle of its members' places, and the ground it walks on is read under that
            // middle. The framework's placements move those places: above, and every frame while nothing has been carried
            // yet. The middle goes with them, and the shift is rewritten so that nobody moves by it.
            // (0.1.23 and before: the middle stayed where it was first taken. In the game, after the framework's own
            // move-scene had put the scene somewhere new, it was some 360 units from the actors: the turn keys swung
            // the scene round it in a wide arc, and the ground was read under a spot the actors were not on, which
            // stopped the scene for steps that were not in its way.)
            if (s.mover == Mover::kDirect && !s.members.empty() && !s.yielding) {
                RE::NiPoint3 mid{};
                for (const auto& m : s.members) {
                    mid += m.start;
                }
                mid /= static_cast<float>(s.members.size());
                const RE::NiPoint3 was = s.pivot0 - mid, to = mid - s.pivot0;
                if (was.Length() > 0.5f) {
                    s.shift += was + Turn(to, s.yaw);
                    s.baseShift += was + Turn(to, s.baseYaw);
                    s.pivot0 = mid;
                    if (was.Length() > 10.0f) {
                        s.haveGround = false;   // read again, under where the scene really is
                        logger::info("[Scene] the scene's middle moved {:.0f} units with the framework's placement of the actors: it turns about them again.", was.Length());
                    }
                }
            }
            auto* const pc = pi >= 0 ? actors[static_cast<std::size_t>(pi)].get() : nullptr;
            if (playerPlaced) {
                PhysicsEnd(pc);
                s.follow = 0;
            }

            // An actor moved on many frames in a row is being walked by something else: the framework's own move-scene (its K
            // key) frees the actors to walk to a new spot. Holding them would pin them; scene mode lets go, takes
            // wherever they end up as the scene's place, and carries on from there.
            for (const auto& m : s.members) {
                if (m.streak >= 20 && !s.yielding) {
                    s.yielding = true;
                    s.stillFor = 0.0f;
                    ++s.yields;
                    logger::info("[Scene] the actors are being moved by something else (the framework's own move-scene?): scene mode lets go until they stand still again.");
                }
            }
            if (s.yielding) {
                s.level.Reset();
                s.bump.Reset();
                s_bumped = {};
                for (auto& m : s.members) {
                    m.pushing.Reset();
                }
                PhysicsEnd(pc);
                s.follow    = 0;
                s.baseShift = {};
                s.baseYaw   = 0.0f;
                bool still = true;
                for (std::size_t i = 0; i < actors.size(); ++i) {
                    auto&      m   = s.members[i];
                    const auto now = actors[i]->GetPosition();
                    still          = still && now.GetDistance(m.prev) < 0.2f;
                    m.prev         = now;
                    m.start        = now;
                    m.startYaw     = actors[i]->GetAngleZ();
                    m.haveLast     = false;
                    m.streak       = 0;
                }
                s.shift = {};
                s.yaw   = 0.0f;
                s.zGoal = 0.0f;
                s.haveGround = s.haveFace = false;
                s.pivot0 = {};
                for (const auto& m : s.members) {
                    s.pivot0 += m.start;
                }
                s.pivot0 /= static_cast<float>(s.members.size());
                s.stillFor = still ? s.stillFor + a_dt : 0.0f;
                if (s.stillFor < 1.0f) {
                    return;
                }
                s.yielding = false;
                LookApart();
                // the centre the framework is told goes by the scene as it stands now: as at the start, the actor that is the
                // centre stands in for it. (Before: it stayed where the scene had first been, and the framework was told a
                // centre that far from the actors.) A centre that is not one of the actors cannot be read again here.
                if (s.centreMember >= 0 && static_cast<std::size_t>(s.centreMember) < s.members.size()) {
                    s.centre0    = s.members[static_cast<std::size_t>(s.centreMember)].start;
                    s.centreYaw0 = s.members[static_cast<std::size_t>(s.centreMember)].startYaw;
                } else if (s.centreKnown && s.tell) {
                    s.tell = false;
                    logger::info("[Scene] the scene's centre is not one of its actors and cannot be read again after that: the framework is not told where the scene goes from here (a stage change may put it back; scene mode holds it where it was carried).");
                }
                logger::info("[Scene] the actors stand still again: this is the scene's place now.");
            }

            // The player on the game's physics: the scene goes where he went since the last frame.
            const bool usePhys = Settings::scenePhysics && !s_physDead && pc && s.mover == Mover::kDirect && pc->GetCharController();
            if (pc && (s.driving || s.follow > 0) && !playerPlaced) {
                auto&      m   = s.members[static_cast<std::size_t>(pi)];
                const auto now = pc->GetPosition();
                s.physDelta    = now - s.physPrev;
                s.physPrev     = now;
                s.physGot += s.physDelta.x * s.physDir.x + s.physDelta.y * s.physDir.y;
                s.travelled += std::sqrt(s.physDelta.x * s.physDelta.x + s.physDelta.y * s.physDelta.y);
                s.shift      = now - (s.pivot0 + Turn(m.start - s.pivot0, s.yaw));
                s.zGoal      = s.shift.z;
                s.haveGround = false;
                m.lastSet    = now;
                m.haveLast   = true;
                if (!s.driving) {
                    --s.follow;
                    s.physDelta = {};
                }
                // one way of driving him, measured: kept if he went about as far as asked
                if (s.driving && !s_physProven && s.physAsked >= 14.0f) {
                    const float ratio = s.physGot / s.physAsked;
                    logger::info("[Physics] way {} ({}): asked {:.1f} units, he went {:.1f} ({:.0f}%), height {:+.1f} | {}", s_physMethod, PhysMethodName(s_physMethod),
                        s.physAsked, s.physGot, ratio * 100.0f, now.z - s.physZ0, Capsule(pc));
                    if (ratio >= 0.5f && ratio <= 1.7f && std::fabs(now.z - s.physZ0) < 60.0f) {
                        s_physProven = true;
                        Note(std::format("the player walks on the game's physics ({}).", PhysMethodName(s_physMethod)));
                    } else if (++s_physMethod >= kPhysMethods) {
                        s_physDead = true;
                        PhysicsEnd(pc);
                        Note("the game's physics did not carry the player during this scene: the ray mover is used instead.");
                    } else {
                        PhysicsEnd(pc);   // the next way starts from the capsule as the framework left it
                    }
                    s.physAsked = s.physGot = 0.0f;
                }
            }

            float forward = 0.0f, strafe = 0.0f;
            if (s.moving) {
                const auto held = [](int i) { return s_key[i].load() || (Settings::sceneGameControls && s_ctl[i].load()); };
                forward         = (held(0) ? 1.0f : 0.0f) - (held(1) ? 1.0f : 0.0f);
                strafe          = (held(3) ? 1.0f : 0.0f) - (held(2) ? 1.0f : 0.0f);
                if (Settings::sceneGameControls) {   // the left stick, past its dead zone
                    const float x = s_stickX.load(), y = s_stickY.load();
                    if (std::sqrt(x * x + y * y) > 0.25f) {
                        forward = std::clamp(forward + y, -1.0f, 1.0f);
                        strafe  = std::clamp(strafe + x, -1.0f, 1.0f);
                    }
                }
            }
            float turn    = s.moving ? (s_key[5] ? 1.0f : 0.0f) - (s_key[4] ? 1.0f : 0.0f) : 0.0f;
            auto* ui      = RE::UI::GetSingleton();
            auto* camera  = RE::PlayerCamera::GetSingleton();
            if ((ui && ui->GameIsPaused()) || (camera && camera->IsInFreeCameraMode())) {
                if ((forward != 0.0f || strafe != 0.0f || turn != 0.0f) && camera && camera->IsInFreeCameraMode() && !s.saidCamera) {
                    s.saidCamera = true;
                    Note("the scene is not moved while the free camera is on.");
                }
                forward = strafe = turn = 0.0f;
            }

            auto&       lead  = actors[s.lead];
            const float scale = lead->GetScale() > 0.01f ? lead->GetScale() : 1.0f;
            bool        moved = false, drove = false;
            // Auto-walk: with the controls let go, the scene walks the last bit to what the first actor can take.
            const bool   input = forward != 0.0f || strafe != 0.0f || turn != 0.0f;
            RE::NiPoint3 assist;
            // How strongly they move, and what the arms of the one who holds on make of it: they keep the scene off, or can't.
            const bool paused = ui && ui->GameIsPaused();
            if (!paused) {
                std::vector<Core::Vec3> hips;
                for (const auto& a : actors) {
                    auto* root = a->Get3D(false);
                    auto* node = root ? root->GetObjectByName(RE::BSFixedString("NPC Pelvis [Pelv]")) : nullptr;
                    if (!node) {
                        hips.clear();
                        break;
                    }
                    hips.push_back({ node->world.translate.x, node->world.translate.y, node->world.translate.z });
                }
                for (std::size_t i = 0; i < s.members.size(); ++i) {
                    s.members[i].drive.Update(a_dt, hips.data(), static_cast<int>(hips.size()), static_cast<int>(i), scale);
                }
            }
            const Arms* arms = nullptr;
            for (std::size_t i = 0; i < s.members.size() && i < actors.size(); ++i) {
                auto&       m  = s.members[i];
                const Arms* is = nullptr;
                for (const auto& a : s_arms) {
                    is = a.form == actors[i]->GetFormID() ? &a : is;
                }
                if (is) {
                    m.pushing.Face(is->toward);
                    arms = !arms || std::fabs(is->units) > std::fabs(arms->units) ? is : arms;
                }
                // (a hand that goes to another spot is off it for a moment)
                m.lost  = is ? 0.0f : m.lost + a_dt;
                m.faced = m.faced || is;
                if (m.faced && m.lost > 0.8f) {
                    m.faced = false;
                    if (!input) {
                        m.pushing.Reset();
                    }
                }
            }
            const bool   canAssist = Settings::sceneAutoWalk && s.moving && !(ui && ui->GameIsPaused()) && !(camera && camera->IsInFreeCameraMode()) &&
                                     Director::SceneAssist(assist) && assist.Length() > 0.5f;
            s.sinceInput = input ? 0.0f : s.sinceInput + a_dt;
            if (input) {
                s.assistUsed = 0.0f;
            }
            // Off a bed or onto it (core/Level): once begun it carries the scene by itself until it is down, up, or back.
            Ground ground;
            ground.cell = lead->GetParentCell();
            Seen seen;
            seen.cell = ground.cell;
            std::vector<RE::Actor*> whose;
            bool                    against = false;   // a body has come up to something
            for (const auto& m : s.members) {
                against = against || Core::Len(m.pushing.Toward()) > 0.5f;
            }
            const auto way = input || canAssist || against || s.level.Active() ? WayBodies(actors, whose) : std::vector<Core::WayBody>{};
            // A body that lay on it a moment ago still does: a look that misses (its hips just past the edge) must not let
            // the scene take a bed's height as a step. (0.1.28 in the game: it fell off the bed beside its own way off.)
            s.restFor          = s_resting ? 1.0f : (std::max)(s.restFor - a_dt, 0.0f);
            const bool resting = s.restFor > 0.0f;
            const auto change = [&](const RE::NiPoint3& a_asked, bool a_edge, bool a_face) {
                Core::Level::Input li;
                li.dt     = a_dt;
                li.world  = &ground;
                li.bodies = s_bodies.data();
                li.count  = static_cast<int>(s_bodies.size());
                li.asked  = { a_asked.x, a_asked.y, 0.0f };
                li.edge   = a_edge;
                li.face   = a_face;
                li.scale  = scale;
                li.most   = Settings::sceneOffTopMost;
                li.least  = Settings::sceneRestStep;
                li.leant  = Settings::sceneOnTopAfter;
                const auto was     = s.level.Now();
                const bool offered = s.level.Offers();
                const auto by      = s.level.Update(li);
                if (s.level.Offers() && !offered) {
                    logger::info("[Level] there is something to lie on that way ({:.0f} units high): pushed on, the scene goes up onto it.", s.level.Height());
                    if (Settings::notify) {
                        RE::DebugNotification("PFA: keep pushing to get up onto it.");
                    }
                }
                if (const char* why = s.level.Refused()) {
                    logger::info("[Level] pushed on against the side of something, but it is not gone onto: {}.", why);
                }
                const auto now = s.level.Now();
                if (now != was) {
                    using P = Core::Level::Phase;
                    if (now == P::kOff || now == P::kOn) {
                        logger::info("[Level] the scene goes {} (it is {:.0f} units high).", now == P::kOff ? "off what it is on, down to the floor" : "up onto what it is beside", s.level.Height());
                    } else if (now == P::kUndo) {
                        logger::info("[Level] that way it cannot be finished, or the scene is asked back: it is taken back the way it came.");
                    } else {
                        logger::info("[Level] {}.", was == P::kOff ? "the scene is on the floor" : was == P::kOn ? "the scene is up on it" : "the scene is back where it was");
                    }
                }
                if (was == Core::Level::Phase::kNone && now == Core::Level::Phase::kNone) {
                    return;
                }
                RE::NiPoint3 flat{ by.x, by.y, 0.0f };
                if (const float want = flat.Length(); want > 1e-4f) {
                    const float can = Core::Clear(seen, way.data(), static_cast<int>(way.size()), { flat.x / want, flat.y / want, 0.0f }, want, kBodyMargin, Settings::sceneStepUp).allowed;
                    s.level.Went(can / want);
                    flat = flat * (can / want);
                    s.travelled += can;
                }
                s.shift += flat;
                s.shift.z += by.z;
                s.zGoal      = s.shift.z;
                s.haveGround = false;   // read again, where it ends
                s.atEdge = s.atFace = false;
                s.gait              = 0.0f;
                s.dirty             = true;
                moved               = true;
            };
            const bool changing = s.level.Active();
            const bool onRays   = !usePhys && !s.driving && s.follow == 0;   // (the player's own capsule keeps him out)
            if (Settings::sceneKeepOut && onRays && !changing && !(ui && ui->GameIsPaused()) && KeepApart(seen, scale, a_dt)) {
                moved = true;
            }
            bool rocked = false;
            if (Settings::scenePress && onRays && !changing && against) {   // rocked by its animation into what it came up to
                Core::Vec3 off;
                for (std::size_t i = 0; i < way.size(); ++i) {
                    for (const auto& m : s.members) {
                        if (auto ptr = m.handle.get(); ptr && ptr.get() == whose[i]) {
                            const auto by = Core::KeepOff(seen, way[i], m.pushing.Toward(), Settings::sceneStepUp, Settings::sceneBump > 0.0f ? 0.3f : 2.0f);
                            off           = Core::Len(by) > Core::Len(off) ? by : off;
                        }
                    }
                }
                const float l = Core::Len(off), go = s.giveWay.Update(a_dt, l, scale);
                if (l > 0.05f) {
                    s.shift += RE::NiPoint3{ off.x, off.y, 0.0f } * (go / l);
                    s.keptOff += go;
                    s.dirty = rocked = true;   // (not travel: nobody steps for it)
                }
            }
            if (changing) {
                const float  facing = s.members[s.lead].startYaw + s.yaw + (s.haveFace ? s.faceOffset : 0.0f);
                RE::NiPoint3 ahead{ std::sin(facing), std::cos(facing), 0.0f };
                if (RE::NiPoint3 look; Settings::sceneByCamera && CameraWay(Carried(s.pivot0), look)) {
                    ahead = look;
                }
                change(ahead * forward + RE::NiPoint3{ ahead.y, -ahead.x, 0.0f } * strafe, false, false);
            }
            // (hands that hold on say themselves how near the scene comes: no auto-walk against them)
            const bool drifts   = !changing && !input && !paused && s.moving && onRays && s.mover == Mover::kDirect && arms && std::fabs(arms->units) > 0.05f && !(arms->units > 0.0f && s.giveWay.Lately());
            if (drifts) {
                assist = RE::NiPoint3{ arms->toward.x, arms->toward.y, 0.0f } * arms->units;
            }
            const bool walks    = !changing && !input && !drifts && canAssist && !s.assistOff && s.sinceInput > 0.5f && s.assistUsed < Settings::sceneAutoWalkMax * scale;
            const bool assisted = walks || drifts;
            if (walks != s.assisting) {
                s.assisting = walks;
                if (walks) {
                    ++s.assists;
                    logger::info("[Scene] auto-walk: {:.0f} units to what '{}' can take hold of.", assist.Length(), actors[0]->GetName());
                } else if (!input) {
                    logger::info("[Scene] auto-walk done ({:.0f} units walked{}).", s.assistUsed, canAssist ? ", its limit" : "");
                }
            }
            if ((input || assisted) && !changing) {
                // The way the leading actor's skeleton faces, not its reference: read once, as an angle from its reference
                // heading, so the clip's own swaying does not steer. (Until 0.1.28 it was read again at every stage, and
                // each stage has the body lie another way: in the game "forward" went from north to west at a stage
                // change, in the middle of a push.)
                const auto& leadM = s.members[s.lead];
                if (!s.haveFace) {
                    Core::BodyFrame body;
                    if (Director::BodyOf(lead->GetFormID(), body) && (std::fabs(body.forward.x) + std::fabs(body.forward.y)) > 0.3f) {
                        s.faceOffset = Wrap(std::atan2(body.forward.x, body.forward.y) - lead->GetAngleZ());
                        s.haveFace   = true;
                    }
                }
                float facing = leadM.startYaw + s.yaw + (s.haveFace ? s.faceOffset : 0.0f);
                // While it travels, the scene turns to face the way the camera looks, as a walking character does.
                float follow = 0.0f;
                if (Settings::sceneFollowCamera && (forward != 0.0f || strafe != 0.0f) && camera && camera->cameraRoot && !camera->IsInFirstPerson()) {
                    const auto to = Carried(s.pivot0) - camera->cameraRoot->world.translate;
                    if (std::sqrt(to.x * to.x + to.y * to.y) > 30.0f) {
                        const float off  = Wrap(std::atan2(to.x, to.y) - facing);
                        const float most = Settings::sceneTurnSpeed * 2.0f * 0.0174532925f * a_dt;
                        follow           = std::fabs(off) > 0.05f ? std::clamp(off, -most, most) : 0.0f;
                        facing           = std::atan2(to.x, to.y);   // travel is by the camera at once; the bodies turn to it as they go
                    }
                }
                RE::NiPoint3 ahead{ std::sin(facing), std::cos(facing), 0.0f };
                // Forward is away from the camera, whatever way the bodies lie and however far the scene has been turned.
                s.byCamera = false;
                if (RE::NiPoint3 look; Settings::sceneByCamera && !assisted && CameraWay(Carried(s.pivot0), look)) {
                    ahead       = look;
                    s.cameraWay = look;
                    s.byCamera  = true;
                } else if (Settings::sceneByCamera && !assisted && camera && !camera->IsInFirstPerson() && s.cameraWay.Length() > 0.5f) {
                    ahead      = s.cameraWay;   // (straight above the scene: as it was last)
                    s.byCamera = true;
                }
                const RE::NiPoint3 right{ ahead.y, -ahead.x, 0.0f };
                RE::NiPoint3       dir = assisted ? assist : ahead * forward + right * strafe;
                const bool         walking = dir.Length() > 1e-3f;
                if (walking) {
                    dir.Unitize();
                }
                // backing away from the thing keeps the auto-walk off; moving any other way allows it again
                if (input && walking) {
                    s.assistOff = canAssist && (dir.x * assist.x + dir.y * assist.y) / assist.Length() < -0.3f;
                }
                // travel comes in short steps with a pause between, eased in and out: a shuffle, not an even glide
                float step = 0.0f;
                if (drifts) {
                    step   = (std::min)(assist.Length(), Core::DriftSpeed(arms->units, arms->driven) * scale * a_dt);
                    s.gait = 0.0f;
                } else if (assisted) {
                    step = (std::min)(assist.Length(), (std::max)(Settings::sceneAutoWalkSpeed, 1.0f) * scale * a_dt);
                    s.assistUsed += step;
                    s.gait = 0.0f;
                } else if (walking) {
                    // no faster than the slowest stepping body; with nobody stepping, a slow glide
                    // (running: the run speed, in one even glide; the legs say how much of it they keep up with)
                    const bool  runs  = Hurrying();
                    const float top   = runs ? Settings::sceneRunSpeed : Settings::sceneSpeed;
                    float       limit = !Settings::scenePace || !s_paceKnown ? top : s_pace > 0.0f ? (std::min)(top, s_pace) : (std::min)(top, 15.0f);
                    if (runs) {   // running is for getting somewhere: never slower than this, whatever the legs keep up with (those that cannot are left to the clip)
                        limit = (std::max)(limit, (std::min)(top, Settings::sceneRunFloor));
                    }
                    const float len = Settings::sceneStepLength * scale, speed = (std::max)(limit * scale, 1.0f);
                    s_asked         = dir * speed;   // what is asked, through the pause between two steps as well
                    if (runs != s.ran) {
                        s.ran = runs;
                        logger::info("[Move] {} (the legs keep up with {:.0f} units a second; the scene goes at {:.0f}).", runs ? std::format("running: up to {:.0f} units a second", Settings::sceneRunSpeed) : "walking again", s_pace, limit);
                    }
                    if (len <= 0.0f || runs) {
                        step = speed * a_dt;
                    } else {
                        const float moveT  = len / speed * 1.5f;   // eased travel peaks at 1.5 times its mean speed
                        const float period = moveT + (std::max)(Settings::sceneStepPause, 0.0f);
                        const auto  at     = [&](float t) {
                            const float x = std::clamp(t / moveT, 0.0f, 1.0f);
                            return len * x * x * (3.0f - 2.0f * x);
                        };
                        const float t1 = std::fmod(s.gait + a_dt, period), t0 = std::fmod(s.gait, period);
                        step           = t1 >= t0 ? at(t1) - at(t0) : (len - at(t0)) + at(t1);
                        s.gait += a_dt;
                    }
                } else {
                    s.gait = 0.0f;
                }
                std::string        stopped;
                const float        asked    = step;
                const RE::NiPoint3 askedDir = dir;
                int                stopper  = -1;   // whose body stops it: in `way`
                bool  atEdge = false, atFace = false;   // stopped by the edge of what the scene is on; by the side of something
                float rise = 0.0f, groundThere = 0.0f;
                bool  groundKnown = false;
                if (step > 0.0f) {
                    auto mid = Carried(s.pivot0);
                    if (!usePhys && !s.haveGround) {
                        mid.z = s.pivot0.z + s.zGoal;
                        const auto here = Trace(lead->GetParentCell(), mid + RE::NiPoint3{ 0, 0, 40.0f * scale }, mid - RE::NiPoint3{ 0, 0, 80.0f * scale }, false);
                        if (here.hit) {
                            // (out past the edge of what a body lies on, the floor below is not what the scene stands on)
                            s.groundZ    = resting ? Core::StandsOn(true, here.point.z, mid.z, Settings::sceneRestStep * scale) : here.point.z;
                            s.haveGround = true;
                        }
                    }
                    // on physics the player's own capsule answers for him: the rays are for the others
                    auto others = way;
                    if (usePhys) {
                        for (std::size_t i = 0; i < others.size(); ++i) {
                            if (whose[i] == pc) {
                                others.erase(others.begin() + static_cast<std::ptrdiff_t>(i));
                                break;
                            }
                        }
                    }
                    Core::WayInput wi;
                    wi.seen       = &seen;
                    wi.ground     = &ground;
                    wi.bodies     = others.data();
                    wi.count      = static_cast<int>(others.size());
                    wi.lie        = Settings::sceneOffTop && !usePhys ? s_bodies.data() : nullptr;
                    wi.lieCount   = static_cast<int>(s_bodies.size());
                    wi.rooms      = s_rooms.data();
                    wi.roomCount  = static_cast<int>(s_rooms.size());
                    wi.middle     = { mid.x, mid.y, s.groundZ };
                    wi.haveGround = s.haveGround && !usePhys;
                    wi.resting    = resting;
                    wi.scale      = scale;
                    wi.margin     = kBodyMargin;
                    wi.stepUp     = Settings::sceneStepUp;
                    wi.stepDown   = Settings::sceneStepDown;
                    wi.restStep   = Settings::sceneRestStep;
                    wi.round      = Settings::sceneRound && !usePhys && !assisted;
                    const auto go = Core::Step(wi, s.level, { dir.x, dir.y, 0.0f }, step, s.side);
                    s_embedded += go.solid.inside;
                    step        = go.step;
                    atEdge      = go.edge;
                    atFace      = go.face;
                    groundKnown = go.groundKnown;
                    groundThere = go.groundThere;
                    rise        = go.groundKnown ? go.groundThere - s.groundZ : 0.0f;
                    s.turnedOff = go.turned;
                    dir         = { go.dir.x, go.dir.y, 0.0f };
                    if (go.why == Core::WayWhy::kSolid && go.turned < 45.0f && go.solid.body >= 0 && !usePhys) {
                        stopper = go.solid.body;
                    }
                    if (go.why != Core::WayWhy::kOpen) {   // (named only when it is about to be written)
                        const bool  tell = s.inputLog - a_dt <= 0.0f || (s.blockedFor + a_dt > 0.4f && !s.saidBlocked);
                        const char* lies = resting ? "; a body lies on what the scene is on" : "";
                        using W          = Core::WayWhy;
                        if (!tell) {
                            stopped = "...";
                        } else if (go.why == W::kSolid) {
                            stopped = "something solid ahead: " + Named(others, whose, go.solid, askedDir);
                        } else if (go.why == W::kSide) {
                            stopped = "somebody who lies is at the side of something";
                        } else if (go.why == W::kRoom) {
                            const auto& r = s_rooms[static_cast<std::size_t>(go.room)];
                            stopped       = r.why ? r.why : r.kind == RoomKind::kEdge ? "a body is at the edge of what it lies or kneels on: the [Edge] line before this says which; keep asking to go off it"
                                                                                      : "a back or a head is at what is behind it: the [Rest] line before this says which";
                        } else if (go.why == W::kNoGround) {
                            stopped = std::format("no ground below that way{}", lies);
                        } else {
                            stopped = std::format("a {} of {:.0f} units{}", go.why == W::kUp ? "step up" : "drop", go.height, lies);
                        }
                        if (go.turned > 0.0f && tell) {
                            stopped += std::format("; it goes along it, {:.0f} degrees beside the way asked", go.turned);
                        }
                    }
                }
                if (asked > 1e-4f) {   // (through the pause between two steps it is as it was)
                    s.atEdge = atEdge;
                    s.atFace = atFace;
                    for (auto& m : s.members) {
                        auto ptr = m.handle.get();
                        m.stops  = stopper >= 0 && ptr && ptr.get() == whose[static_cast<std::size_t>(stopper)];
                    }
                }
                if (Settings::scenePress && !usePhys) {
                    for (auto& m : s.members) {
                        auto       ptr = m.handle.get();
                        const auto is  = m.pushing.Amount();
                        m.pushing.Update(a_dt, m.stops && walking, walking && !assisted ? Core::Vec3{ askedDir.x, askedDir.y, 0.0f } : Core::Vec3{}, HandsOf(ptr ? ptr->GetFormID() : 0));
                        if (is < 1.0f && m.pushing.Amount() >= 1.0f && ptr) {
                            logger::info("[Press] '{}' was pushed on long enough: it comes right against what stops it.", ptr->GetName());
                        }
                    }
                }
                if (Settings::sceneOffTop && !usePhys && input) {
                    change(walking ? askedDir : RE::NiPoint3{}, s.atEdge, s.atFace);
                    if (s.level.Active()) {
                        step = 0.0f;
                        rise = 0.0f;
                    }
                }
                if (!stopped.empty() && s.turnedOff <= 0.0f) {
                    s.blockedFor += a_dt;
                    if (s.blockedFor > 0.4f && !s.saidBlocked) {
                        s.saidBlocked = true;
                        logger::info("[Scene] stopped: {}.", stopped);
                    }
                } else if (step > 0.0f) {
                    s.blockedFor  = 0.0f;
                    s.saidBlocked = false;
                }
                float dYaw = turn * Settings::sceneTurnSpeed * 0.0174532925f * a_dt + follow;
                // Turning, no body is swung into what is beside it: the scene gives way as it turns, and where it cannot it
                // does not turn.
                if (Settings::sceneKeepOut && onRays && dYaw != 0.0f && !s_bodies.empty()) {
                    Seen other    = seen;
                    other.without = s.own;
                    const auto  pivot = Carried(s.pivot0);
                    auto        give  = Core::GiveToTurn(other, s_bodies.data(), static_cast<int>(s_bodies.size()), { pivot.x, pivot.y, pivot.z }, -dYaw, scale);
                    const float all = Core::Len(give), most = 75.0f * scale * a_dt;
                    if (all > 0.01f) {
                        auto close = way;
                        for (auto& b : close) {
                            b.press = 1.0f;   // (as near as touching will do)
                        }
                        const float want = (std::min)(all, most);
                        const bool  can  = Core::Clear(other, close.data(), static_cast<int>(close.size()), give * (1.0f / all), want, kBodyMargin, Settings::sceneStepUp).allowed > 0.9f * want;
                        if (can) {
                            s.shift += RE::NiPoint3{ give.x, give.y, 0.0f } * (want / all);
                            s.keptOff += want;
                            s.dirty = moved = true;
                        }
                        if (!can || all > most) {
                            dYaw = 0.0f;
                        }
                        if (!can && !s.saidTurn) {
                            s.saidTurn = true;
                            logger::info("[Apart] the scene is not turned that way: a body would go into {}, and there is no room to give way.", Describe(other.lastHit));
                        }
                    }
                } else if (turn == 0.0f) {
                    s.saidTurn = false;
                }
                // twice a second while there is input: what was asked, what the scene did, and where the player is
                s.inputLog -= a_dt;
                if (s.inputLog <= 0.0f) {
                    s.inputLog       = 0.5f;
                    auto*      pl    = RE::PlayerCharacter::GetSingleton();
                    const auto at    = pl ? pl->GetPosition() : RE::NiPoint3{};
                    logger::info("[Move] input forward {:+.2f} strafe {:+.2f} turn {:+.0f} (buttons F{} B{} L{} R{}, stick {:.2f} {:.2f}); forward is ({:+.2f}, {:+.2f}) by {} | this frame asked {:.2f}, allowed {:.2f}{} | scene moved {:.0f} so far | player at ({:.0f}, {:.0f}, {:.0f}), {:.1f} since the last line | player {}",
                        forward, strafe, turn, s_ctl[0].load() ? 1 : 0, s_ctl[1].load() ? 1 : 0, s_ctl[2].load() ? 1 : 0, s_ctl[3].load() ? 1 : 0, s_stickX.load(), s_stickY.load(), ahead.x, ahead.y,
                        s.byCamera ? "the camera" : "the leading actor", asked, step, stopped.empty() ? "" : " (" + stopped + ")", s.travelled, at.x, at.y, at.z, at.GetDistance(s.lastLogged), Capsule(pl));
                    if (usePhys) {
                        logger::info("[Move] mover: the game's physics, way {}{}; asked {:.1f} / went {:.1f} units in this trial; driving {}.", s_physMethod,
                            s_physProven ? " (proven)" : " (on trial)", s.physAsked, s.physGot, s.driving);
                    }
                    s.lastLogged = at;
                }
                if (usePhys) {
                    if (walking && a_dt > 1e-4f && !playerPlaced) {   // also through the pause between two steps: the capsule stays on
                        PhysicsBegin(pc);
                        PhysicsDrive(pc, dir * (step / a_dt));
                        s.physDir = dir;
                        s.physAsked += step;
                        drove = true;
                    }
                    if (step > 0.0f || dYaw != 0.0f) {
                        s.yaw += dYaw;
                        s.dirty = true;
                        moved   = true;
                    }
                } else if (step > 0.0f || dYaw != 0.0f) {
                    s.shift.x += dir.x * step;
                    s.shift.y += dir.y * step;
                    s.zGoal += rise;
                    if (groundKnown && step > 0.0f) {
                        s.groundZ = groundThere;
                    }
                    s.yaw += dYaw;
                    s.travelled += step;
                    s.dirty = true;
                    moved   = true;
                }
            } else if (!changing) {
                for (auto& m : s.members) {
                    m.stops = false;
                    if (Settings::scenePress && !usePhys) {
                        auto ptr = m.handle.get();
                        m.pushing.Update(a_dt, false, {}, HandsOf(ptr ? ptr->GetFormID() : 0));
                    }
                }
                s.saidTurn = false;
                s.gait   = 0.0f;
                s.atEdge = s.atFace = false;
                if (Settings::sceneOffTop) {
                    change({}, false, false);   // the controls are let go: the next one may begin
                }
            }
            if (s.driving && !drove) {
                PhysicsEnd(pc);   // no travel asked this frame: his capsule goes back to how the framework left it
            }
            s.sinceMoved = moved ? 0.0f : s.sinceMoved + a_dt;
            // height follows the ground smoothly, not in one jump at a kerb
            bool easing = false;
            if (const float dz = s.zGoal - s.shift.z; std::fabs(dz) > 0.01f) {
                const float most = 70.0f * scale * a_dt;
                s.shift.z += std::clamp(dz, -most, most);
                easing = true;
            }

            // How strongly they move: up against something, the motion between them carries them into it and back.
            const RE::NiPoint3 bumpedWas = s_bumped;
            if (Settings::sceneBump > 0.0f && Settings::scenePress && s.mover == Mover::kDirect && !(ui && ui->GameIsPaused())) {
                Core::Bump::Input       bi;
                std::vector<Core::Vec3> hips;
                bool                    pushes = false;
                for (const auto& b : way) {
                    hips.push_back(b.part[0]);
                }
                if (onRays && !changing && !s.level.Active()) {
                    float nearest = 1e9f;
                    for (std::size_t i = 0; i < way.size(); ++i) {
                        for (const auto& m : s.members) {
                            if (auto ptr = m.handle.get(); !ptr || ptr.get() != whose[i] || Core::Len(m.pushing.Toward()) < 0.5f) {
                                continue;
                            }
                            const auto gap = Core::GapTo(seen, way[i], m.pushing.Toward(), Settings::sceneSoft ? std::clamp(Settings::sceneSoftGive, 0.5f, 12.0f) : 2.0f, Settings::sceneStepUp);
                            if (gap.known && gap.room + gap.give < nearest) {
                                nearest   = gap.room + gap.give;
                                bi.gap    = gap;
                                bi.toward = m.pushing.Toward();
                                bi.front  = static_cast<int>(i);
                                pushes    = m.stops;
                            }
                        }
                    }
                }
                bi.dt       = a_dt;
                bi.hips     = hips.data();
                bi.count    = static_cast<int>(hips.size());
                bi.pushing  = pushes && (forward != 0.0f || strafe != 0.0f);
                bi.strength = std::clamp(Settings::sceneBump, 0.0f, 2.0f);
                bi.scale    = scale;
                s.bump.Update(bi);
                const auto by = s.bump.By();
                s_bumped      = { by.x, by.y, 0.0f };
                s.bumpMost    = (std::max)(s.bumpMost, std::fabs(s.bump.At()));
                s.bumpHardest = (std::max)(s.bumpHardest, s.bump.Closing());
                s.bumpLog += a_dt;
                if (s.bumpLog > 3.0f) {
                    if (s.bumpMost > 0.5f) {
                        logger::info("[Bump] they close on each other at up to {:.0f} units a second: carried up to {:.1f} units, {} bump(s) in {:.0f} seconds (the last at {:.0f} units a second).", s.bumpHardest, s.bumpMost, s.bump.Hits() - s.bumpsSaid, s.bumpLog, s.bump.HitAt());
                    }
                    s.bumpsSaid = s.bump.Hits();
                    s.bumpLog = s.bumpMost = s.bumpHardest = 0.0f;
                }
            } else if (s.mover != Mover::kDirect) {
                s_bumped = {};
            }
            const bool bumping = s_bumped.GetDistance(bumpedWas) > 0.001f;

            if (moved) {
                s.idle = 0.0f;
                ++s.movedFrames;
                s.putBackFrames += putBack ? 1 : 0;
                if (s.mover == Mover::kDirect && s.tell && s.movedFrames == 20 && s.putBackFrames >= 10) {
                    if (s.centreKnown) {
                        s.mover = Mover::kThroughSource;
                        Note("the actors are being put back every frame, so the scene is moved through the framework instead (in steps).");
                    }
                    for (auto& m : s.members) {
                        m.haveLast = false;
                    }
                }
            } else {
                s.idle += a_dt;
            }

            if (s.mover == Mover::kDirect && (moved || rocked || putBack || easing || bumping || s.driving || s.follow > 0) && (s.shift.Length() > 0.0f || s.yaw != 0.0f || bumping)) {
                for (std::size_t i = 0; i < actors.size(); ++i) {
                    const auto  pos  = Carried(s.members[i].start) + s_bumped;
                    const float want = Wrap(s.members[i].startYaw + s.yaw);
                    if (s.members[i].haveLast && std::fabs(Wrap(actors[i]->GetAngleZ() - s.members[i].lastYaw)) > 0.03f) {
                        ++s.members[i].turnedBack;   // something set its heading since we did
                    }
                    actors[i]->SetHeading(want);
                    actors[i]->data.angle.z = want;   // an NPC's heading did not follow SetHeading alone
                    s.members[i].lastYaw = want;
                    if (static_cast<int>(i) == pi && s.driving) {
                        continue;   // the game's physics has him
                    }
                    // the others go where he will be when this frame's physics step is done, not where he was
                    const auto there = s.driving ? pos + s.physDelta : pos;
                    actors[i]->SetPosition(there, true);
                    actors[i]->Update3DPosition(false);
                    s.members[i].lastSet  = there;
                    s.members[i].haveLast = true;
                }
            }
            if (s.mover == Mover::kThroughSource) {
                s.stepTimer -= a_dt;
                if (s.dirty && s.stepTimer <= 0.0f) {
                    s.stepTimer = kStepInterval;
                    TellSource();
                }
            } else if (s.mover == Mover::kDirect && s.tell && s.dirty && s.idle >= kSettle) {
                if (!TellSource()) {
                    s.dirty = false;   // not possible (logged): do not ask every frame
                }
            }
        }
    }

    void Install()
    {
        SceneSource::Init();
        const int codes[6] = { Settings::keyForward, Settings::keyBack, Settings::keyLeft, Settings::keyRight, Settings::keyTurnLeft, Settings::keyTurnRight };
        for (int i = 0; i < 6; ++i) {
            if (codes[i] <= 0) {
                continue;
            }
            Hotkeys::Bind(static_cast<std::uint32_t>(codes[i]), [i] { s_key[i].store(true); }, [i] { s_key[i].store(false); });
        }
        if (Settings::keyRun > 0) {
            Hotkeys::Bind(static_cast<std::uint32_t>(Settings::keyRun), [] { s_runKey.store(true); }, [] { s_runKey.store(false); });
        }
        if (auto* input = RE::BSInputDeviceManager::GetSingleton()) {
            input->AddEventSink(&s_sink);
        } else {
            logger::warn("[Scene] no input device manager: only the INI's own movement keys work.");
        }
    }

    void Toggle()
    {
        if (!s.active) {
            Start();
        } else if (s.mover == Mover::kOff) {
            End("the scene key", false);
        } else {
            // the scene stays taken until it ends: the actors are held where they were carried and the driver keeps running
            s.moving = !s.moving;
            Note(s.moving ? "scene: moving again." : std::format("scene locked here (moved {:.0f} units so far); it stays until the scene ends.", s.travelled));
        }
    }

    void OfferPace(float a_pace, float a_drag, bool a_weak)
    {
        s_paceSeen = true;
        if (a_pace > 0.0f) {
            float& of = a_weak ? s_weakNext : s_paceNext;
            of        = of > 0.0f ? (std::min)(of, a_pace) : a_pace;
        }
        if (a_drag > 0.0f) {
            s_dragNext = s_dragNext > 0.0f ? (std::min)(s_dragNext, a_drag) : a_drag;
        }
    }

    void OfferRoom(const RE::NiPoint3& a_toward, float a_room, const char* a_why, RoomKind a_kind)
    {
        if (s_roomsNext.size() < 20) {
            s_roomsNext.push_back({ { a_toward.x, a_toward.y, 0.0f }, a_room, a_why, a_kind });
        }
    }

    void OfferBody(const Core::LevelBody& a_body)
    {
        s_bodiesNext.push_back(a_body);
    }

    void OfferLean(RE::FormID a_form, const RE::NiPoint3& a_toward)
    {
        s_leansNext.push_back({ a_form, a_toward });
    }

    void OfferPress(RE::FormID a_form, int a_hands)
    {
        s_pressNext.push_back({ a_form, a_hands });
    }

    void OfferArms(RE::FormID a_form, const RE::NiPoint3& a_toward, float a_units, float a_driven)
    {
        s_armsNext.push_back({ a_form, { a_toward.x, a_toward.y, 0.0f }, a_units, a_driven });
    }

    Core::Drive DriveOf(RE::FormID a_form)
    {
        for (const auto& m : s.members) {
            if (auto ptr = m.handle.get(); s.active && ptr && ptr->GetFormID() == a_form) {
                return m.drive;
            }
        }
        return {};
    }

    RE::FormID OwnFurniture()
    {
        return s.active ? s.own : 0;
    }

    RE::NiPoint3 Asked()
    {
        return s_asked;
    }

    RE::NiPoint3 Bumped()
    {
        return s_bumped;
    }

    void OfferResting()
    {
        s_restingNext = true;
    }

    void Tick(float a_delta)
    {
        s_rooms.swap(s_roomsNext);
        s_roomsNext.clear();
        s_leans.swap(s_leansNext);
        s_leansNext.clear();
        s_press.swap(s_pressNext);
        s_pressNext.clear();
        s_arms.swap(s_armsNext);
        s_armsNext.clear();
        s_bodies.swap(s_bodiesNext);
        s_bodiesNext.clear();
        s_resting     = s_restingNext;
        s_restingNext = false;
        s_paceNext  = s_paceNext > 0.0f ? s_paceNext : s_weakNext;
        s_pace      = s_paceNext > 0.0f && s_dragNext > 0.0f ? (std::min)(s_paceNext, s_dragNext) : s_paceNext;
        s_dragNext  = 0.0f;
        s_weakNext  = 0.0f;
        s_paceKnown = s_paceSeen;
        s_paceNext  = 0.0f;
        s_paceSeen  = false;
        for (auto it = s_retired.begin(); it != s_retired.end();) {
            auto ptr = it->actor.get();
            if (!ptr || !SceneSource::InScene(ptr.get())) {   // its scene is over: the marker is no longer anyone's centre
                DropMarker(it->marker);
                it = s_retired.erase(it);
            } else {
                ++it;
            }
        }
        s_asked = {};
        if (s.active) {
            Move(std::clamp(a_delta, 0.0f, 0.1f));
        }
    }

    void Reset(const char* a_why)
    {
        if (s.active) {
            Director::SetSceneActors({});
            logger::info("[Scene] off ({}).", a_why);
        }
        s = {};
        s_bumped = {};
        s_logInput.store(false);
        s_retired.clear();   // references from the old game are not touched after a load
        for (auto& k : s_key) {
            k.store(false);
        }
    }

    bool Active()
    {
        return s.active;
    }

    bool Travelling()
    {
        return s.active && s.sinceMoved < 0.5f;
    }

    bool Changing()
    {
        return s.active && s.level.Active();
    }

    bool Hurrying()
    {
        return s.active && s.moving && Settings::sceneRunSpeed > Settings::sceneSpeed && (s_run.load() || s_runKey.load());
    }
}
