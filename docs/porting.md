# Porting to other game versions

The plugin hooks nothing unless the game is **1.6.1170**. This is all that is tied to that version. Nothing here has been tried on another one.

## What has to be found again

| What | On 1.6.1170 | Where in the source |
|---|---|---|
| The copy of the final pose into the skeleton's nodes: `(pose, &graph->boneNodes, count)` | Address Library 63856 | `game/PoseHook.cpp`, `kPoseCopyId` |
| The five calls to it | 63563+0x285, 63566+0x71, 63568+0x382, 63572+0x2F, 63589+0xC1 | `kSites` |
| The call in the game's frame function that HDT-SMP hooks as well | 36564+0x9DC | `game/SoftBody.cpp`, `kFrameId`, `kFrameCall` |
| The two version checks | `REL::Version(1, 6, 1170, 0)` | `PoseHook::Install`, `SoftBody::Install` |

Virtual functions, which move only when a class changes: `PlayerCharacter::Update` (slot 0xAD, `game/Director.cpp`; VR has another
layout) and `hkbClipGenerator::Generate` (slot 0x17, `game/PoseHook.cpp`).

Every other engine access goes through CommonLibSSE-NG.

## How to go about it

1. **The pose copy.** Find function 63856 in 1.6.1170 (its offset is in the Address Library) and the same function in your version, by its shape
   and its five callers. Turn the IDs into `RELOCATION_ID(se, ae)` or a table by version. Each site is checked before it is hooked: it must be
   an `E8` call that goes to the copy, or out of the game's code (another plugin was there first). The log says how many of the five matched.
   Hands, legs, backs and carried scenes hang on this one only.
2. **The frame call.** Optional: without it only soft parts stay as they are. From the source of a public HDT-SMP version, not
   tried: 35565+0x56D on 1.5.97, and +0x9EE from 1.7.99 on.
3. **CommonLib.** The pinned revision covers 1.5.97 and 1.6. Newer games need a newer library. Check its license, and
   `NiSkinPartition`, `BSGraphics::TriShape` and `ExtraAliasInstanceArray`, whose layouts are read directly.
4. **Check in this order**: `[PoseHook] on` in the log; F4 at a wall in third person, the hands go out; F6, the rays see it; a carried scene;
   `[Soft] on`.

## With clang

`src/core`, the tests and the simulation build with g++ and clang++ on any system. The plugin is built with MSVC. Its sources also pass
clang's parser in MSVC mode (`--target=x86_64-pc-windows-msvc -fms-compatibility -fms-extensions -fdelayed-template-parsing -std=c++23`) against
the MSVC, Windows SDK and CommonLib headers; linking a DLL with clang-cl and lld-link has not been tried.
`game/SoftBody.cpp` uses structured exception handling (`__try`) in one small function, which clang-cl supports for this target.
