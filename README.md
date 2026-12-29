# Procedural Furniture Animations (PFA)

An SKSE plugin for Skyrim Special Edition that makes characters react to the room while an animation plays. It leaves the animation
running and turns a small set of bones on top of it, every frame, from what rays find around the body: hands brace on a wall, grip
bars or rest on a table, feet step when a body is carried along, a back leans on a headboard, soft parts give way at a surface.

Nothing is stored per animation or per object. There are no lists of supported animations and no animation files are changed.

**Status: 0.1.36, experimental.** The last four versions were worked out in simulation and have had very little time in the game.
[docs/HANDOFF.md](docs/HANDOFF.md) says what is tested, what is not, where this is going and what you can work on.

## What it does

- **Hands** take hold of walls, bars, poles and tops, keep their spot, step to a new one, and let go
- **Legs** step for a body that is moved while it plays an animation: feet, knees, heels, on stairs and at the edge of a bed
- **Backs** rise against what is behind them
- **Scenes** (animations that several actors play together) can be picked up and carried around with the movement controls, slide along
  walls, go off a bed and back onto it, and are moved out of walls they start in
- **Force** is felt: the stronger the motion, the more the arms give way
- **Soft parts** are kept out of surfaces, after HDT-SMP or CBPC have done their work and without changing them

## Requirements

- Skyrim **1.6.1170**, or **1.7.99 / 1.7.104** with a DLL of its own (new, hardly tested). On any other version the plugin says so in
  its log and does nothing: [docs/porting.md](docs/porting.md)
- SKSE64 and Address Library for SKSE Plugins

The test keys (F4: drive the player, F5: the nearest NPC, F6: what the rays see) need nothing else. Carrying scenes needs a mod that
plays them. The plugin finds that mod by the names in a small file; this repository has only an empty example of it:
[docs/framework.md](docs/framework.md).

## Try it without the game

The animation code has no game types in it and runs anywhere, against made-up rooms and bodies. With Python and g++ or clang++:

```
python tools/simulate/quick.py
```

builds it, runs the unit tests, walks made-up bodies up to a wall, a table, bars, a pole and a tall face, puts soft parts into a wall,
and prints every fault it finds. Seconds instead of a game start: [docs/simulation.md](docs/simulation.md).

## Build the plugin

Windows, [xmake](https://xmake.io) 3.0.1 or newer, Visual Studio 2022 (or its Build Tools) with C++:

```bat
build.bat          for Skyrim 1.6.1170
build_1.7.bat      for Skyrim 1.7.99 / 1.7.104
```

Each downloads its pinned CommonLib once, builds, and puts a folder ready for a mod manager into `dist`:
`ProceduralFurnitureAnimations` or `ProceduralFurnitureAnimations-1.7`. Neither needs the other. Details: [docs/building.md](docs/building.md).

## Documentation

| | |
|---|---|
| [Handoff](docs/HANDOFF.md) | what 0.1.33 to 0.1.36 added and nobody has seen in the game, the direction, open work |
| [Simulation](docs/simulation.md) | trying a change without the game, the clip format, your own clips |
| [Architecture](docs/architecture.md) | how the source is laid out, what happens each frame, how to read a log |
| [Porting](docs/porting.md) | everything that is tied to one version of the game |
| [Framework file](docs/framework.md) | the names of the mods it works with |
| [Building](docs/building.md) | |
| [Changelog](CHANGELOG.md) | |

## Contributing

New features, fixes and ports are welcome, and so are forks. See [CONTRIBUTING.md](CONTRIBUTING.md).

## License

Copyright (C) 2026 Aboda7m

Licensed under the GNU General Public License, version 3 or (at your option) any later version (GPL-3.0-or-later). The full text is in
[LICENSE](LICENSE). Third-party parts are listed in [THIRD-PARTY.md](THIRD-PARTY.md).

If you build on this project, please credit Aboda7m with a link back to it, and give a fork its own name, so users can tell the two apart.
