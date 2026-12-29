# Trying a change without the game

Starting Skyrim, finding a wall and playing the right animation takes minutes and shows one case. The animation code runs outside the game,
so every case can be run in seconds and compared with the version before.

## In one go

    python tools/simulate/quick.py --save before
    ... change something in src/core ...
    python tools/simulate/quick.py --compare before

Needs Python 3.9 and g++ or clang++ (on Windows: MSYS2 or WSL). `--picture` also draws contact sheets of a pair on stairs, at bars and
at a table (needs matplotlib). Everything it makes is in `tools/simulate/out`, which git ignores. It runs:

1. **`core_tests`**: some 5,100 checks on a made-up skeleton in rooms of boxes. Each is one sentence of expected behaviour.
2. **`soft_demo`**: a mound of skin on two bones that swing on springs, carried into a wall, rocked, held and taken away, at 30, 60 and 144 frames a
   second. How deep the skin is in the wall with nothing done and with `core/SoftBody`, and whether it trembles.
3. **`hands`** through `audit.py`: every stage of a list is walked up to a wall, a table, bars, a pole and a tall face, or is on the floor, for 34
   simulated seconds, as strongly as its animation moves. Every frame is searched for faults.

## What is simulated, and what is not

| In the game | Here |
|---|---|
| the animation | a clip file: made-up ones, or your own |
| walls and furniture | boxes, and exact rays against them |
| the solver, hands, legs, back rest, force, bump, limits | **the plugin's own code**, `src/core`, not a copy |
| HDT-SMP / CBPC | a damped spring per bone. Not their motion: enough to see whether the push is steady at any frame rate |
| the mover | a short stand-in that goes by the same `core/Way` and `core/Level` |
| hooks, real meshes, frame order, other mods | **not at all** |

So: a fault that shows here is real. No fault here does not prove that it looks right in the game.

## What counts as a fault

| Column | Measured | Counts when |
|---|---|---|
| bone | length of collarbone, upper arm and forearm | it differs from the clip's |
| locked, folded | the arm drawn out, the elbow's angle | over 98.5% of its length; under 40 degrees; and the clip's is not |
| snaps | turn of upper arm and forearm in 1/30 s, less the clip's own | over 20 degrees; `compare` counts 45 |
| wrist, behind | hand against forearm; elbow behind the shoulder | past what an arm does, and the clip's is not |
| slides | a planted hand against its spot | over 1.5 units |
| arm in it, body in it | elbow, forearm, wrist; head and chest, inside the thing | over 2 units; over 1 |
| turns, jerks | the scene carried in, then out; a sudden change of its speed | each time; over 60 units a second in 1/30 s |

"Less the clip's own" matters: many animations are rough themselves.

0.1.36 is not at zero on the demo clips: 13 of 215 runs turn an arm 45 degrees or more. With the speed limits of 0.1.36 taken out of `core/Rig` it is 95.
That is the size of difference to expect from a change that matters; the numbers can differ a little between compilers.

## How a fault is found

    python tools/simulate/audit.py worst tools/simulate/out/last
    python tools/simulate/audit.py one tools/simulate/out/hands <stages.txt> stand/pair_strong wall

Look at the worst ones, not at the average. The second line prints every fault of one stage with its time and hand. Trace that one to its cause,
fix it, write a check for it in `tests/core_tests.cpp`, and run everything again: a fix for one thing tends to break another.

Useful switches, as environment variables: `PFA_FPS=60` (default 30), `PFA_PACE=1.6` (the animation faster), `PFA_TOP=90` (the table's height),
`PFA_LOG=1`, `PFA_EVERY=6` (every sixth stage).

## The other tools

Each builds with `g++ -std=c++20 -O2 -I src -I tools/simulate tools/simulate/<name>.cpp src/core/*.cpp -o <name>` and says at the top of its
file what it does and what its columns are.

| Tool | Question |
|---|---|
| `preview` | one pair walks, climbs stairs, meets a table or bars. `render.py` and `film.py` draw it |
| `survey` | what happens to a stage when it is carried forward, back and sideways |
| `press`, `bump` | pushed on against a wall; force at a wall |
| `arms` | hands that hold while the scene is dragged away six ways |
| `apart` | scenes that begin inside a wall, a corner or a bed |
| `rest`, `edge`, `offbed`, `room` | a back at a wall; the edge of a bed; off it and back; a whole small bedroom |
| `compare.py` | films two runs of `survey` one above the other (needs OpenCV and ffmpeg) |

## Clips

`make_demo_clips.py` writes 60 made-up stages. Twelve are tidy: standing, kneeling, on hands and knees, lying, alone and in pairs, gentle and strong.
48 are rough: arms and trunk go every way, from a fixed seed, so they are the same on every machine. The rough ones find the faults. Add your own there: a pose
is six numbers.

For real animations use `export_clip.py` with [PyNifly](https://github.com/BadDogSkyrim/PyNifly) and your own `.hkx` files. Take whole clips, not the
first seconds. Please do not add clips made from other people's animations to this repository.

A `.clip` is text:

    PFA_CLIP 1 <bones> <frames> <seconds>
    <parent index> <bone name>                one line for each bone, parents first, -1 for the root
    x y z  qx qy qz qw  x y z ...             one line for each frame: every bone's place and turn in its parent's space

A list has one stage a line, the body whose arms are driven first. `@side,forward,up,degrees` places a body, if its clip does not:

    my/stage1|a.clip|b.clip@0,40,0,180

Then: `python tools/simulate/quick.py --stages list.txt`.
