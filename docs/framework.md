# The framework file

The plugin adapts bodies to a room. To carry a whole scene it has to know which actors play it together, and that is known by the mod
that plays the scene. No such mod is named in this source. The names are read from

    Data\SKSE\Plugins\ProceduralFurnitureAnimations.framework.ini

Without the file the test keys work and the scene key does nothing. `build.bat` puts an
[empty example](../config/ProceduralFurnitureAnimations.framework.example.ini) next to the DLL: rename it and fill it in for the mod you use.

## `[Scene]`

What a framework has to be like: its actors are in a faction while they play, and a running scene is a quest with a script on it whose
reference aliases are filled with the actors.

| Key | What | Where to find it |
|---|---|---|
| `sPlugin` | its plugin file | your mod manager |
| `iFaction` | local form ID of that faction, `0x` and six digits without the load order | xEdit, Faction records |
| `sScripts` | the script on the scene's quest | xEdit, the quest's scripts (VMAD) |
| `sCentreAlias` | optional: the alias, and the script property of the same name, that hold the scene's centre | the quest's aliases |
| `sCentreFunction` | optional: a function of the script that takes one reference and centres the scene on it. Only used with `bSceneTellSource` | the script's source |

The log's `[Source]` lines say what was read and found. A framework of another kind needs its own `src/game/SceneSource.cpp`; the rest of the
plugin only uses `SceneSource.h`.

## `[Joins]`

Where two bodies touch, nothing may be moved. The plugin works that out from distances. Another plugin that knows better can say so:
`sLibrary` is its DLL, `sEntry` an exported function without arguments that returns a pointer to a version 1 table:

```cpp
struct Partner { RE::ActorHandle actor; std::uint8_t site, position; float values[3]; };                 // 20 bytes
struct Event   { std::uint32_t version, size; RE::ActorHandle target; std::uint8_t position; std::uint32_t context;
                 const Partner* self; const Partner* actors; std::uint32_t actorCount; float values[2]; bool ending; };
struct Table   { std::uint32_t version, size; std::uint64_t (*add)(void (*)(const Event*, void*), void*); bool (*remove)(std::uint64_t); };
```

`site`: 0 none, 1 head, 2 to 4 hips, 5 left hand, 6 right hand, 7 both hands. Anything that does not match is refused, with a line in the log.

## `[Bones]`

`sSoft`: parts of the names of the skeleton nodes that carry soft tissue, as your body's physics files name them. `sChest`: which of those are the
chest; they decide how near a spine comes to a wall. Without them soft parts are left alone.

## Settings with other names

Builds released as a mod before this source have a few settings under other names. In
`ProceduralFurnitureAnimations.ini` this source knows `bSceneSoft`, `fSceneSoftGive`, `bSceneOnlyFirst`, `bSceneJoinSource` and
`bSceneTellSource`. An INI from such a build is brought up to date by itself: the new names get their defaults, so a value you had
changed there has to be set again. The old file is kept as `.bak`.
