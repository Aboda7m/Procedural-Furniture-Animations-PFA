#include "Settings.h"

#include "core/Ini.h"
#include "core/Keys.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <string>
#include <sstream>
#include <vector>

namespace PFA::Settings
{
    namespace
    {
        constexpr auto kPath = "Data/SKSE/Plugins/ProceduralFurnitureAnimations.ini";
        constexpr auto kDefault = R"(; Procedural Furniture Animations. Read at game start.
; A new version of the plugin adds its new settings here by itself and puts right a value that cannot be used; your own
; values stay. The file as it was before that is ProceduralFurnitureAnimations.ini.bak. Delete this file to start afresh.

[General]
bEnabled = true
; An actor is driven while it plays an animation whose file name contains one of these (comma separated, any case).
; Example: sClips = mymod_crawl, mymod_stand, mymod_hold
; Empty: nobody is driven automatically; use the test keys. The log names the clips of watched actors (bLogClips).
sClips =
; Actors farther than this from the player are not looked at, and at most this many are watched at once (up to 8).
fRadius = 2500
iMaxActors = 6

[Driver]
; Postures whose hands carry weight (held up by the hips, crawling, lying face down): hands step along the floor,
; climb onto low tops, brace against walls and tall tops, grip bars.
bCarry = true
; Standing and sitting actors: the hands go out to a wall, bars or a chest-high top the actor walks into.
bFreeHands = true
; ... only while the actor moves toward it faster than fApproachSpeed (units a second).
bRequireApproach = true
fApproachSpeed = 4
; Spread a changed wrist roll over the forearm twist bones.
bTwist = true

[Rays]
; true: a physics ray is checked against the object's drawn triangles, so air inside a boxy collision shape (bars,
; railings, shelves, a table on legs) is air. false: collision shapes as they are.
bMeshRays = true
fScanInterval = 0.15

[Keys]
; Every key here and in [Scene] is a name or a DirectX scan code (F7, 65 or 0x41; the key chart has the numbers). None or 0 = no key. Names:
;   A to Z, F1 to F12, Key0 to Key9 (a plain number is a scan code), [ ] - = ' , . / \ ` Semicolon,
;   Num0 to Num9, NumPlus, NumMinus, NumMultiply, NumDivide, NumPeriod, NumEnter,
;   Insert, Delete, Home, End, PageUp, PageDown, Up, Down, Left, Right, Space, Tab, Enter, Backspace, CapsLock,
;   LeftShift, RightShift, LeftCtrl, RightCtrl, LeftAlt, RightAlt, Pause, ScrollLock, NumLock.
; A name is a place on a US keyboard: on another layout the key at that place counts, whatever is printed on it.
; One key, no combinations. Changes take effect when the game is started again.
; Drive the player, whatever animation it plays (third person).
iPlayerKey = F4
; Drive the NPC nearest to the player; again to stop.
iNearestKey = F5
; Report what the rays see ahead of the player: wall, top, bars, and where collision and drawn mesh disagree.
iReportKey = F6

[Scene]
; The scene key ("]" by default, the second key to the right of P). No such key on your keyboard, or it is taken: write
; another one, for example iSceneKey = F7 or iSceneKey = 65. It takes the scene the player is in, or the nearest one, and drives its actors
; whatever animation they play (no sClips entry needed). Press again to lock the scene where it is (the keys below
; go back to the game), again to move it again. It stays taken until the scene ends. The framework's own keys are not touched.
iSceneKey = ]
; While scene mode is on, the game's own movement controls move the whole scene as it plays: Forward, Back, Strafe
; Left, Strafe Right, whatever they are bound to, and the gamepad's left stick. Directions are as the camera
; sees them (bSceneByCamera). It stops before a head, chest or hip reaches something solid.
bSceneMove = true
bSceneGameControls = true
; Extra keys by scan code for the same four directions (0 = none), for when the game's controls are not wanted.
iSceneForwardKey = 0
iSceneBackKey = 0
iSceneLeftKey = 0
iSceneRightKey = 0
; Keys that turn the scene (Q E).
iTurnLeftKey = Q
iTurnRightKey = E
; true: travel goes by the camera's look direction and the scene turns to face it. false (default): the camera is
; free, directions are as the leading actor faces, and only the two turn keys turn the scene.
bSceneFollowCamera = false
; true: forward is always away from the camera, left and right as you see them; the scene is not turned by that.
; false: directions are as the leading actor faced when the scene was taken.
bSceneByCamera = true
; true: met at a slant, a wall or a bed's side is gone along; false: the scene stops at it.
bSceneRound = true
; The log: what is round each body, and why a back or a hand did not go to it (once a second at most); every key press.
bSceneVerbose = true
bSceneLogKeys = false
; The highest step up and the deepest step down the scene takes as it travels (units; a stair is about 12).
fSceneStepUp = 36
fSceneStepDown = 48
; ... and no more than this, up or down, while a body of the scene lies or sits on what the scene is on: a scene on a
; bed stays on the bed (its side is a bed's height, which a walking scene steps down).
fSceneRestStep = 16
; true: such a scene goes off a bed or a table top when it is asked on at the edge for a third of a second: out until
; nobody is over it any more, then down to the floor; and back onto it when it is asked on against its side for a
; second. The other way takes it back. fSceneOffTopMost: the highest top (units) this is done for.
bSceneOffTop = true
fSceneOffTopMost = 70
; With a back resting against the side of a bed: how long (seconds) to push on before the scene goes up onto the bed. Let go
; before that and the back stays against it.
fSceneOnTopAfter = 1.2
; The scene travels in short steps, not one even glide: speed within a step (units a second), step length (units,
; 0 = glide), pause between steps (seconds).
fSceneMoveSpeed = 45
fSceneStepLength = 16
fSceneStepPause = 0.10
; Running: while the game's Sprint control is held (Left Alt, LB on a gamepad; or the extra key below, by scan code,
; 0 = none) the scene goes this fast in one even glide, as far as its bodies' legs keep up: about 140 on their feet,
; 50 on their knees, 20 lying. 0 = no running.
fSceneRunSpeed = 140
iSceneRunKey = 0
; ... and never slower than this while running, whatever the legs keep up with: legs that cannot (knees, a lying
; body's heels and hands) are left to the scene's own animation and the body is carried. 0 = only as fast as the legs.
fSceneRunFloor = 90
fSceneTurnSpeed = 45
; Scene actors whose pose is near none of the tested postures still get the arms-only behaviour (a free hand goes
; out to a wall, bars or a top). false: such poses are left alone.
bSceneAnyPose = true
; Auto-walk: when you let go of the movement controls near something the first actor can take hold of (a pair of
; bars a little to one side, a table or wall just out of reach), the scene walks the last bit by itself: sideways to
; stand evenly before the bars, forward until the hands are on. Any movement input stops it; backing away from the
; thing keeps it off until you move toward something again. Speed in units a second, and the most it walks per stop.
bSceneAutoWalk = true
fSceneAutoWalkSpeed = 14
fSceneAutoWalkMax = 35
; Experiment, off: drive the player's physics capsule while the scene travels. In 0.1.11 none of the four ways moved him
; (the framework keeps the capsule switched off), so the ray mover is what moves the scene.
bScenePhysics = false
; true: legs step under a travelling scene (feet when standing, knees when kneeling) on top of the scene's own animation.
bSceneSteps = true
; true: a lying body with no leg to use (legs folded back over it, or in the air) pulls itself along on the hands that
; lie on the ground, instead of being dragged. Legs folded back over the body are never stepped or pushed with.
bSceneHands = true
; true: hands that are on a wall, bars or a top hold the scene there: it is carried no further than their arms reach
; (the hand stays on its spot, the arm is not drawn out straight), and when it is asked on against that the hands let
; go, a quarter of a second at a walk, a tenth running, and the scene goes. false: as before 0.1.25 (the scene goes,
; the arm goes straight and lets go a moment later).
bSceneHandsHold = true
; true: pushed on against a wall, a body is held off by its hands first (about a second), then its arms give way, then it
; is against the wall with its hands flat beside its shoulders. false: it stops a hand's breadth off, as before 0.1.31.
bScenePress = true
; What the arms can do against how strongly the animation moves (units a second the hips close at; the log's [Arms] says it). Up
; to fSceneArmsHold they hold the body off the wall, table, bars or pole; from fSceneArmsFail on they can't, and it is driven
; against it; between them they give by so much. When it eases they push the body off again. On hands and knees the chest
; goes down between the arms instead. Easier to push over: lower both. fSceneArmsFail = 0: off. Needs bSceneHandsHold.
fSceneArmsHold = 18
fSceneArmsFail = 48
; Up against a wall or furniture, the stronger the animation moves the farther the scene is carried into it, bumps and comes
; back; pushing on with the movement keys presses harder. 1: as worked out from the animation; 0.5: half; 2: twice; 0: off.
; Needs bScenePress.
fSceneBump = 1
; How far the front of the chest is from the spine at the least (units). With bSceneSoft the body itself is measured and the
; larger of the two counts; raise this if the chest still goes into the wall.
fScenePressChest = 13
; true: a scene that starts, or changes its stage, with a body through a wall or furniture is moved out of it; it is not
; turned into a wall; hands and feet the animation puts through a wall end at it. The furniture a scene is made for is
; left out of this.
bSceneKeepOut = true
; true: soft parts (the bones named in the framework file) are pressed by walls, beds, floors and tables instead of going through them. The
; body's own physics (HDT-SMP or CBPC) is not changed: this comes after it. fSceneSoftGive: how far (units) the skin is
; pressed in at most; deeper than that it goes into the surface rather than flat.
bSceneSoft = true
fSceneSoftGive = 5
; true: a body alone on low knees (sitting back) rises onto its knees to walk and settles back when it stops.
bSceneRise = true
; true: a body on its back, carried up to a wall or the head of a bed, raises its back onto it (hips held where they
; are); the scene comes no nearer than the back can rise for.
bSceneBackRest = true
; true: on a bed or a table top a scene is carried no further than the edge lets the body that lies on it go (its hips
; come to the edge), and a kneeling partner gets off: its legs go over the edge and stand on the floor below when that
; is within their reach.
bSceneEdges = true
; true: a scene travels no faster than its slowest body can step: a walk standing, a crawl on the knees, a shuffle on
; low knees, slower still when a body on its back pushes with its heels.
bScenePace = true
; true: only the first actor of the scene (position 1 in the framework's order) takes hold of walls, rails and tops; the
; other actors keep their clip as it is. false: every actor of the scene is driven.
bSceneOnlyFirst = true
; true: where bodies are joined (hips, a head, a hand on a partner) nothing is moved, so they stay joined.
bSceneJoins = true
; true: the join source, when it is installed, is asked as well which bodies are joined.
bSceneJoinSource = true
; true: ask the framework to re-centre the scene where it was carried, so it stays there by the framework's own doing. With one framework
; this showed its "invalid centre" box and ended scenes, so it is off: the actors are held in place by this plugin.
bSceneTellSource = false

[Debug]
bNotify = true
bLogClips = true
)";

        std::string Trim(std::string s)
        {
            const auto b = s.find_first_not_of(" \t\r\n");
            const auto e = s.find_last_not_of(" \t\r\n");
            return b == std::string::npos ? std::string() : s.substr(b, e - b + 1);
        }
        std::string Lower(std::string s)
        {
            std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return s;
        }
    }

    void Load()
    {
        std::error_code ec;
        std::string     file;
        const bool      exists = std::filesystem::exists(kPath, ec);
        bool            read   = !exists;
        if (exists) {
            if (std::ifstream in(kPath, std::ios::binary); in) {
                std::stringstream all;
                all << in.rdbuf();
                file = all.str();
                read = true;
            }
        }
        const auto merged = Core::MergeIni(kDefault, file);
        const auto list   = [](const std::vector<std::string>& a_names) {
            std::string out;
            for (const auto& n : a_names) {
                out += (out.empty() ? "" : ", ") + n;
            }
            return out;
        };
        const auto write = [&](const std::string& a_path, const std::string& a_text) {
            std::ofstream out(a_path, std::ios::binary | std::ios::trunc);
            out << a_text;
            out.close();
            return !out.fail();
        };
        if (!read) {
            logger::warn("[Settings] {} is there but cannot be read: the defaults are used, the file is left alone.", kPath);
        } else if (!exists) {
            std::filesystem::create_directories(std::filesystem::path(kPath).parent_path(), ec);
            if (write(kPath, merged.text)) {
                logger::info("[Settings] {} written with the defaults.", kPath);
            } else {
                logger::warn("[Settings] {} could not be written; the defaults are used.", kPath);
            }
        } else if (merged.Changed()) {
            // the old file is kept beside it: comments the user wrote are not carried over
            const std::string backup = std::string(kPath) + ".bak";
            if (!merged.added.empty()) {
                logger::info("[Settings] the INI had no {}: added with the defaults.", list(merged.added));
            }
            for (const auto& f : merged.fixed) {
                logger::warn("[Settings] the INI had a value that cannot be used: {}.", f);
            }
            if (!write(backup, file)) {
                logger::warn("[Settings] {} could not be written, so the INI is left as it is; the values above are used.", backup);
            } else if (!write(kPath, merged.text)) {
                logger::warn("[Settings] {} could not be written (read only?); the values above are used. The old file is in {}.", kPath, backup);
            } else {
                logger::info("[Settings] {} brought up to date, your own values kept; the file as it was is {}.", kPath, backup);
            }
        }
        if (!merged.unknown.empty()) {
            logger::warn("[Settings] the INI has settings this version does not know, they do nothing: {}.", list(merged.unknown));
        }
        const auto& values = merged.values;
        const auto get = [&](const char* a_key) -> const std::string* {
            const auto it = values.find(Lower(a_key));
            return it != values.end() && !it->second.empty() ? &it->second : nullptr;
        };
        const auto boolean = [&](const char* a_key, bool& a_out) {
            if (const auto* v = get(a_key)) {
                const auto l = Lower(*v);
                a_out        = l == "true" || l == "1" || l == "yes";
            }
        };
        const auto number = [&](const char* a_key, float& a_out) {
            if (const auto* v = get(a_key)) {
                try {
                    a_out = std::stof(*v);
                } catch (...) {
                    logger::warn("[Settings] {} = '{}' is not a number; kept {}.", a_key, *v, a_out);
                }
            }
        };
        const auto integer = [&](const char* a_key, int& a_out) {
            if (const auto* v = get(a_key)) {
                try {
                    a_out = std::stoi(*v, nullptr, 0);
                } catch (...) {
                    logger::warn("[Settings] {} = '{}' is not a number; kept {}.", a_key, *v, a_out);
                }
            }
        };
        const auto key = [&](const char* a_key, int& a_out) {
            if (const auto* v = get(a_key)) {
                if (const int code = Core::KeyCode(*v); code >= 0) {
                    a_out = code;
                } else {
                    logger::warn("[Settings] {} = '{}' is not a key this plugin knows (one key, by name or scan code: F7, Num5, 65); kept {}.", a_key, *v, Core::KeyName(a_out));
                }
            }
        };
        boolean("bEnabled", enabled);
        clips.clear();
        if (const auto* v = get("sClips")) {
            std::stringstream ss(*v);
            std::string       item;
            while (std::getline(ss, item, ',')) {
                if (item = Lower(Trim(item)); !item.empty()) {
                    clips.push_back(item);
                }
            }
        }
        number("fRadius", radius);
        integer("iMaxActors", maxActors);
        maxActors = std::clamp(maxActors, 1, 8);
        boolean("bCarry", carry);
        boolean("bFreeHands", freeHands);
        boolean("bRequireApproach", requireApproach);
        number("fApproachSpeed", approachSpeed);
        boolean("bTwist", twist);
        boolean("bMeshRays", meshRays);
        number("fScanInterval", scanInterval);
        scanInterval = std::clamp(scanInterval, 0.03f, 2.0f);
        key("iPlayerKey", keyPlayer);
        key("iNearestKey", keyNearest);
        key("iReportKey", keyReport);
        key("iSceneKey", keyScene);
        key("iSceneForwardKey", keyForward);
        key("iSceneBackKey", keyBack);
        key("iSceneLeftKey", keyLeft);
        key("iSceneRightKey", keyRight);
        key("iTurnLeftKey", keyTurnLeft);
        key("iTurnRightKey", keyTurnRight);
        boolean("bSceneFollowCamera", sceneFollowCamera);
        boolean("bSceneByCamera", sceneByCamera);
        boolean("bSceneRound", sceneRound);
        boolean("bSceneVerbose", verbose);
        boolean("bSceneLogKeys", logKeys);
        number("fSceneStepUp", sceneStepUp);
        number("fSceneStepDown", sceneStepDown);
        number("fSceneRestStep", sceneRestStep);
        boolean("bSceneOffTop", sceneOffTop);
        number("fSceneOffTopMost", sceneOffTopMost);
        number("fSceneOnTopAfter", sceneOnTopAfter);
        boolean("bSceneMove", sceneMove);
        boolean("bSceneGameControls", sceneGameControls);
        number("fSceneMoveSpeed", sceneSpeed);
        number("fSceneStepLength", sceneStepLength);
        number("fSceneStepPause", sceneStepPause);
        number("fSceneRunSpeed", sceneRunSpeed);
        number("fSceneRunFloor", sceneRunFloor);
        key("iSceneRunKey", keyRun);
        boolean("bSceneHands", sceneHands);
        boolean("bSceneHandsHold", sceneHandsHold);
        boolean("bScenePress", scenePress);
        number("fSceneArmsHold", sceneArmsHold);
        number("fSceneArmsFail", sceneArmsFail);
        number("fSceneBump", sceneBump);
        number("fScenePressChest", scenePressChest);
        boolean("bSceneKeepOut", sceneKeepOut);
        boolean("bSceneSoft", sceneSoft);
        number("fSceneSoftGive", sceneSoftGive);
        boolean("bSceneTellSource", sceneTellSource);
        number("fSceneTurnSpeed", sceneTurnSpeed);
        boolean("bSceneAnyPose", sceneAnyPose);
        boolean("bSceneOnlyFirst", sceneOnlyFirst);
        boolean("bScenePhysics", scenePhysics);
        boolean("bSceneAutoWalk", sceneAutoWalk);
        number("fSceneAutoWalkSpeed", sceneAutoWalkSpeed);
        number("fSceneAutoWalkMax", sceneAutoWalkMax);
        boolean("bSceneSteps", sceneSteps);
        boolean("bSceneRise", sceneRise);
        boolean("bSceneBackRest", sceneBackRest);
        boolean("bSceneEdges", sceneEdges);
        boolean("bScenePace", scenePace);
        boolean("bSceneJoins", sceneJoins);
        boolean("bSceneJoinSource", sceneJoinSource);
        boolean("bNotify", notify);
        boolean("bLogClips", logClips);
                logger::info("[Settings] enabled {}, clips [{}], radius {:.0f}, at most {} actors; carry {}, free hands {} (approach {} at {:.0f}); mesh rays {}, "
                     "look every {:.2f} s; keys player {}, nearest {}, report {}; scene key {}, move {} ({:.0f} units/s, {:.0f} deg/s), any pose {}.",
            enabled, list(clips), radius, maxActors, carry, freeHands, requireApproach, approachSpeed, meshRays, scanInterval, Core::KeyName(keyPlayer), Core::KeyName(keyNearest), Core::KeyName(keyReport), Core::KeyName(keyScene), sceneMove, sceneSpeed, sceneTurnSpeed, sceneAnyPose);
        if (keyScene == 0) {
            logger::warn("[Settings] iSceneKey is none: a scene cannot be taken.");
        }
        const std::pair<const char*, int> others[] = { { "iPlayerKey", keyPlayer }, { "iNearestKey", keyNearest }, { "iReportKey", keyReport }, { "iSceneForwardKey", keyForward }, { "iSceneBackKey", keyBack },
            { "iSceneLeftKey", keyLeft }, { "iSceneRightKey", keyRight }, { "iTurnLeftKey", keyTurnLeft }, { "iTurnRightKey", keyTurnRight }, { "iSceneRunKey", keyRun } };
        for (const auto& [name, code] : others) {
            if (keyScene != 0 && code == keyScene) {
                logger::warn("[Settings] iSceneKey and {} are the same key, {}: one press does both. Change one, or set {} = None.", name, Core::KeyName(code), name);
            }
        }
    }
}
