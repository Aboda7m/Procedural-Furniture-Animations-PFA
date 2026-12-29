# Handoff

For anyone who wants to continue, port or fix this. As of 0.1.36.

## Where it stands

| Version | What it added | Seen in the game |
|---|---|---|
| up to 0.1.31 | carrying scenes, stepping legs, hands on walls, bars and tops, back rest, bed edges, off a bed, moved out of walls | yes; what was not reached is listed below |
| 0.1.32 | easier way back onto a bed | it ran, the way back itself was not tried |
| **0.1.33** | soft parts kept out of surfaces, a new method | **no** |
| **0.1.34** | force felt at a wall (`core/Bump`) | **no** |
| **0.1.35** | arms that hold, give or fail by force (`core/Drive`, `core/Brain`) | **no** |
| **0.1.36** | no flipped arms, no drifting (`core/Rig`, `core/Brain`, `core/Drive`, `core/Way`) | **no** |

"No" means: unit tests pass and thousands of simulated runs look right, but when this was written nobody had watched it. Since then the author's own
build of 0.1.36 has run once, for three scenes: soft parts and the force at a wall do something, and three faults were seen. A back can rise far too
much on a body on all fours beside a bed; hands can start over and over at a bed's edge; arms can give way for some seconds after a change of
animation. They are not fixed in this source.
This public source also differs from the build the author plays with in three places that have not run in the game at all: the names of
other mods are read from a file (`core/Framework`, `game/SceneSource`, `game/JoinSource`), the key listener is a new one
(`game/Hotkeys`), and some settings have other names ([framework.md](framework.md), at the end).

## What 0.1.36 changed, and what to look for

The whole simulated library (about 4,900 animation stages, private, not included) on six surfaces, some 15,700 runs of 25 seconds:

| Runs with | 0.1.35 | 0.1.36 |
|---|---|---|
| a bone that changed its length | 0 | 0 |
| an arm turned 45 degrees or more in 1/30 s | 645 | 29 |
| the scene turned round five times or more | 1,060 | 42 |
| a planted hand off its spot for half a second or more | 351 | 36 |
| the scene jerked | 144 | 4 |

| Change | Where | In the game, look for |
|---|---|---|
| Speed limits for elbow swing, arm roll, shoulder swing and the blend back to the animation | `Rig.cpp`: `kElbowSwing`, `kArmRoll`, `kArmSwing`, `kFadeTurn` | an arm that lags behind its hand in fast motion: raise them |
| The drift goes by where the body stands on average, not by its rocking | `Brain.cpp`: `m_off`, `DriftSpeed` | a scene that creeps in and out while hands hold |
| Force is the strongest of the last four to six seconds | `Drive.h` | arms that recover between two slow, strong swings |
| Out of a wall gathering speed, not carried back in for four seconds | `Way.h`: `GiveWay` | jerks when a body is thrown into a wall |
| Hands on the ground: a spot the arm can reach without folding short; out of reach they are the animation's | `Brain.cpp`: `roomy`, `m_outOf` | hands in the floor, or left behind on it |
| Low over a table the elbows point out and up | `Brain.cpp`: `kProp` | elbows through the top |
| Hands torn off three times are left alone for 20 seconds | `Brain.cpp`: `m_shaken` | hands that grasp and lose a wall again and again |

From the versions before it, not seen either:

- **0.1.35**: `[Arms]` in the log tells the force and whether the arms hold, give or can't. 18 and 48 (`fSceneArmsHold`, `fSceneArmsFail`)
  come from the spread of the library, not from the eye.
- **0.1.34**: `[Bump]` every three seconds. Actors are set every frame while it lasts; another mod that sets them too would fight it.
- **0.1.33**: `[Soft] on` must be in the log. The place of its hook was read from the game's code and has never run. At corners or a
  carved headboard it may jump: each soft bone knows one flat surface, looked for every third frame.
- **0.1.31**: arms giving way and a body right against a wall have not come up in a game run so far.

**The most useful thing anyone can do now is run it and post the log**, with a short video. The first line must say `0.1.36`.

## The direction

Any animation, alone or with others, on any furniture, with no list of supported ones: the pose is read while it plays, and what
the body does follows from the pose and from what is around it. Where bodies touch each other nothing is moved, so an animation never
breaks there; every other body part is free to adapt.

What is still far from that:

1. **Any furniture as a surface.** Beds, tables, walls, bars and poles work from their shape alone. Seats do not: nothing knows a chair, a
   bench or the edge of a bed as something to sit on.
2. **Leaning back on something**, with the hands behind the body. Never started.
3. **A change of animation** while a scene stands at a wall: hands should let go before it and the new pose should be fitted to the wall. Both are
   written and tested (`core/NextPose`, `core/StageFit`), and `src/game` does not use them yet.
4. **Every body, not only the first.** Legs and backs work for all actors; arms only for the first (`bSceneOnlyFirst`).
5. **Surfaces that tilt.** Feet find stairs and slopes; a lying body does not tilt with the ground.

## What you can work on

### Only compatibility

- **Skyrim 1.7**: `build_1.7.bat` builds a DLL for it. It needs people who run it and send logs.
- **Other game versions**: 1.5.97, 1.6.640 and VR. Two hooks and one Address Library table are in the way; everything else is
  ordinary CommonLib. [porting.md](porting.md) has the list.
- **Other scene frameworks**: anything that keeps its scene in a quest with reference aliases may only need a filled-in
  [framework file](framework.md). Others need a second implementation of `game/SceneSource.h` (six functions).
- **Other physics**: soft parts are read from the skin's weights, so any body mesh whose soft bones are named in the framework file
  should work. HDT-SMP and CBPC are assumed to be done when the hook runs.
- **Bodies of other proportions**: limits are in units at scale 1 and multiplied by the actor's scale.

### Known faults, good first fixes

- 29 runs of the private library still turn an arm 45 degrees or more in a thirtieth of a second; the worst, 146 degrees, is not traced.
  13 runs of the demo clips do it too, and those you can run yourself: `audit.py worst` names them ([simulation.md](simulation.md)).
- A back at a headboard rises and is given back several times a minute (`BackRest::Update`).
- Some scenes put into the side of a bed at random find no way out and stay (`core/Apart`, `FindWayOut`).
- A pair can be carried from a bed over an end table of the same height: to the plugin that is no edge.
- `game/SceneMode.cpp` (the mover) has no offline test. Moving more of it into `core/Way` and `core/Level` helps everyone.

### New features

- Wire `NextPose` and `StageFit` into `SceneMode` (3 above). The arithmetic is done.
- Seats (1 above): find a seat with rays, then a posture for it in `core/Brain`.
- Arms for the other actors (4 above). The brain is one per actor already; what is missing is who yields when two want one spot.
- Leaning back (2 above).

A new behaviour usually means: a check in `tests/core_tests.cpp` that fails, the code in `src/core`, a run of
[the simulation](simulation.md) before and after, a setting to turn it off, and only then the game.

## Traps

- Windows headers define `near` and `far`: not as names in `src/`.
- The version is in two places, `xmake.lua` and `src/plugin.h`.
- A scene framework may put its actors back at its own centre when the animation changes. The mover sets them where they were carried in the
  same frame. That is by design, and it is why the placement code in `SceneMode.cpp` is delicate.
- Clips cut short give wrong answers: for a while the library had only the first two seconds of each, and numbers from then are off.
