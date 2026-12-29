// Settings.h
// Data/SKSE/Plugins/ProceduralFurnitureAnimations.ini. Written with the defaults when it is missing; read at game start.
#pragma once

#include <string>
#include <vector>

namespace PFA::Settings
{
    inline bool                     enabled = true;
    // An actor is driven while it plays a clip whose file name contains one of these (lower case, no path needed).
    inline std::vector<std::string> clips{};
    inline float                    radius = 2500.0f;   // actors farther from the player are not looked at
    inline int                      maxActors = 6;

    inline bool  carry = true;             // held, crawl, on front: hands walk, climb, lean, brace, grip
    inline bool  freeHands = true;         // standing, sitting: hands go out to a wall, bars or a top walked into
    inline bool  requireApproach = true;
    inline float approachSpeed = 4.0f;
    inline bool  twist = true;

    inline bool  meshRays = true;          // false: physics rays only (collision shapes as they are)
    inline float scanInterval = 0.15f;

    inline int keyPlayer = 0x3E;           // F4: drive the player, whatever clip it plays (testing)
    inline int keyNearest = 0x3F;          // F5: drive the NPC nearest to the player (testing)
    inline int keyReport = 0x40;           // F6: what the rays see ahead of the player

    // scene mode (the framework)
    inline int   keyScene = 0x1B;          // "]": take the scene here, drive its actors, move it
    inline bool  sceneGameControls = true;   // the game's own Forward / Back / Strafe controls and the left stick move the scene
    inline int   keyForward = 0, keyBack = 0, keyLeft = 0, keyRight = 0;   // extra keys by scan code (0 = none)
    inline int   keyTurnLeft = 0x10, keyTurnRight = 0x12;                               // Q E: the scene turns
    inline bool  sceneMove = true;
    inline float sceneSpeed = 45.0f;       // units a second, within a step
    inline float sceneRunSpeed = 140.0f;   // units a second while the run control is held (an even glide); 0 = no running
    inline float sceneRunFloor = 90.0f;    // ... and never slower than this while it is held, whatever the legs keep up with (0 = only as fast as the legs)
    inline int   keyRun = 0;               // an extra run key by scan code (0 = none); the game's own Sprint control always counts
    inline bool  sceneHands = true;        // a lying body with no leg to use walks on the hands that lie on the ground
    inline bool  sceneHandsHold = true;    // hands on a wall, bars or a top hold the scene within their arms' reach, and let go when it is asked on
    inline float sceneStepLength = 16.0f;  // the scene travels in steps this long (units); 0 = one even glide
    inline float sceneStepPause = 0.10f;   // seconds between steps
    inline float sceneStepUp = 36.0f, sceneStepDown = 48.0f;   // the ground may rise / drop this much in one step of travel
    inline bool  sceneOffTop = true;       // asked on against a bed's edge the scene goes off it, against its side onto it (core/Level)
    inline float sceneOnTopAfter = 1.2f;   // seconds of pushing on before it goes onto what a back rests against
    inline float sceneOffTopMost = 70.0f;  // ... when it is no higher than this over the floor
    inline float sceneRestStep = 16.0f;    // ... and no more than this, either way, while a body of the scene lies on what the scene is on
    inline bool  sceneByCamera = true;    // scene mode: forward is away from the camera, whatever way the bodies lie
    inline bool  sceneRound = true;       // ... and what is met at a slant is gone along, not stopped at
    inline bool  verbose = true;          // scene mode: the log says what is round each body and why a hand or a back did not take it
    inline bool  logKeys = false;         // ... and every key press
    inline bool  sceneFollowCamera = false; // while it travels the scene turns to face the way the camera looks
    inline bool  sceneTellSource = false;  // ask the thread to re-centre where the scene was carried (the framework can end the scene over it)
    inline float sceneTurnSpeed = 45.0f;   // degrees a second
    inline bool  sceneAutoWalk = true;     // the scene walks the last bit by itself to what the first actor can take hold of
    inline float sceneAutoWalkSpeed = 14.0f, sceneAutoWalkMax = 35.0f;   // units a second; units at most per stop
    inline bool  scenePhysics = false;     // the player walks on the game's own physics capsule; the ray mover is the fallback
    inline bool  sceneSteps = true;        // legs step under a scene that travels
    inline bool  sceneBackRest = true;     // a body on its back sits up against what is behind its head
    inline bool  scenePress = true;        // pushed on against a wall its hands give way and a body comes right against it
    inline float sceneArmsHold = 18.0f;    // driven up to so hard (units a second) its arms keep it off what its hands are on
    inline float sceneArmsFail = 48.0f;    // ... from here on they can't (0: arms do not mind)
    inline float sceneBump = 1.0f;         // how much of how strongly they move is felt at a wall or furniture (0: nothing)
    inline float scenePressChest = 13.0f;  // ... with the front of its chest this far from its spine
    inline bool  sceneKeepOut = true;      // bodies through a wall are moved out of it; turning, a body is not swung into one; hands and feet end at it
    inline bool  sceneSoft = true;        // soft parts are kept out of walls, beds and floors, whoever moves them
    inline float sceneSoftGive = 5.0f;  // ... and pressed in by so many units at most
    inline bool  sceneEdges = true;        // on a bed or a table top the scene knows the edge: who lies on it stays, who kneels gets off
    inline bool  sceneRise = true;         // a body alone on low knees rises onto them to walk
    inline bool  scenePace = true;         // a scene travels no faster than its slowest stepping body can keep up with
    inline bool  sceneJoins = true;        // what joins two bodies of a scene (hips, a head, a hand) is never moved by the driver
    inline bool  sceneJoinSource = true;          // the join source, when installed, says where bodies are joined
    inline bool  sceneOnlyFirst = true; // only the first actor in the framework's order is driven
    inline bool  sceneAnyPose = true;      // poses near no tested template still get the arms-only behaviour

    inline bool notify = true;             // on-screen notes for the test keys and state changes of forced actors
    inline bool logClips = true;           // log the clip names of watched actors when they change

    void Load();
}
