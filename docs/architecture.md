# Architecture

## In short

`src/core` is the animation code: no game types, compiles anywhere, tested outside the game. `src/game` connects it to Skyrim: hooks,
rays, input, moving actors. Every decision that can be made without the game belongs into `core`.

Units are Skyrim's (about 1.43 cm; a person is some 128 high, a bed 36 to 43). A **clip** is the animation an actor plays, a **scene** is
several actors playing clips made for each other, a **stage** is one loop of it. A **join** is where two bodies touch for the whole loop.

## `src/core`

| File | |
|---|---|
| `Math.h` | vectors, quaternions, two-bone IK, springs |
| `Rig` | the skeleton and the pose. `Solve` turns a `Command` into bone rotations, `Feedback` is what the body looks like, `Writes` says which bones go back |
| `Scan`, `Bvh` | what is ahead: a wall, a top, bars, how high; rays against triangles |
| `Brain` | hands: which behaviour fits, where each hand is planted, when it steps and lets go, whether the arms hold |
| `Gait` | legs: which leg can step, strides, the edge of what a body is on, the pace it can keep |
| `BackRest` | a body on its back at a wall: how far it rises, what a partner in the way must do |
| `Joins` | where bodies touch, and what must not be moved because of it |
| `Way`, `Level`, `Apart` | where a scene may be carried; off a bed and onto it; out of walls, and limbs that end at one |
| `Drive`, `Bump` | how strongly a body is moved by the others; what that does at a wall |
| `SoftBody` | the smallest push on soft bones that takes the skin out of a surface |
| `StageFit`, `NextPose` | fitting a new stage to a wall, letting go in time. Not used by `src/game` yet |
| `Ini`, `Keys`, `Framework` | settings, key names, names of other mods |

## `src/game`

| File | |
|---|---|
| `PoseHook` | the hook on the engine's copy of the final pose into the skeleton; a second one for clip names |
| `Director` | the tick (`PlayerCharacter::Update`): for each watched actor brain, gait, back rest and joins make the next `Command` |
| `SceneMode` | the scene key, input, and the mover: where the scene goes each frame |
| `SceneSource`, `JoinSource` | the scene framework and the join source, by the names in the [framework file](framework.md) |
| `SoftBody` | reads the skin, runs `core/SoftBody` after the physics mods and before drawing |
| `Rays`, `Trace`, `Meshes` | a physics ray, then the same ray against the drawn triangles: the air between bars is air |
| `Hotkeys` | the keys |

## Each frame

1. **Animation threads.** The engine has the final pose. `PoseHook` copies it, `Core::Solve` applies the last `Command`, the copy is passed
   on. The engine's own buffer, the animation graph and the files are never changed.
2. **Main thread, `Director`.** With that `Feedback`, for each actor: `Brain`, `Gait`, `BackRest`, then `Core::Hold` takes out what the joins
   forbid. The result is the next `Command`. Rooms (how far the scene may go before something must stop it) are offered to the mover.
3. **`SceneMode`.** Reads the movement controls, cuts the step by pace, rooms, solid things and the ground, and sets all actors as one
   rigid group. `Bump` adds a few units on top, the same for everyone.
4. **`SoftBody`.** After HDT-SMP and CBPC, before drawing: soft bones are pushed. Before the next frame they are put back, so the physics
   never sees it.

## Reading a log

`Documents\My Games\Skyrim Special Edition\SKSE\ProceduralFurnitureAnimations.log`. The first lines are the version.

| Tag | Says |
|---|---|
| `[PoseHook]` | `on: the final pose copy hooked at 5 of 5 sites` must be there |
| `[Source]` | which names were read, and the actors of a scene |
| `[Scene]`, `[Move]` | taking a scene; twice a second what was asked, what was allowed and why not |
| `[Driver]`, `[Arms]`, `[Press]` | what the hands do; whether the arms hold, give or can't |
| `[Steps]`, `[Edge]`, `[Rest]`, `[Joins]` | legs, edges, backs, where bodies touch |
| `[Level]`, `[Apart]` | off a bed and onto it; out of walls |
| `[Bump]`, `[Soft]` | force at a wall; skin in a surface before and after the push |
