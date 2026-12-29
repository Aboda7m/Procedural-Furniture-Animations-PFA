# Contributing

Bug reports, fixes, new features and ports to other game versions are welcome. [docs/HANDOFF.md](docs/HANDOFF.md) lists open work.

## Bug reports

Please include:

- your Skyrim version and the plugin's version
- what you did, what you expected and what happened
- `Documents/My Games/Skyrim Special Edition/SKSE/ProceduralFurnitureAnimations.log`
- a short video if it is about how something looks

## Pull requests

- For anything larger than a fix, please open an issue first, so we can agree on the approach before you put work into it.
- `src/core` stays free of game types. A change there comes with a check in `tests/core_tests.cpp` that fails without it.
- Run `python tools/simulate/quick.py --compare <before>` and paste the table ([docs/simulation.md](docs/simulation.md)).
- Say what you tested in the game and what only in simulation. Passing tests is not proof of what the game does.
- Every new behaviour gets a setting that turns it off. Existing settings keep working.
- Keep it general: no lists of animations, objects or mods in the code. Names of other mods belong into the
  [framework file](docs/framework.md).
- Do not add clips, meshes or animations made by other people.
- An accepted change may be applied by hand and appear with a later update. You are credited.

## License of contributions

By contributing you agree that your contribution is licensed under GPL-3.0-or-later, like the project. You keep your copyright. Only
send code you wrote yourself or are allowed to share under that license, and say where it comes from if it is not yours.

## Review

This is a hobby project, and a review can take some time. Not every suggestion fits its direction; forks are fine too. Please keep
discussions friendly and about the project.
