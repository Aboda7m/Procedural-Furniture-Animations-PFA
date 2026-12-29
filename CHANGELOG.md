# Changelog

Versions before 0.1.36 were not published as source.

## Source update, 29 Dec

- `build_1.7.bat`: a DLL for Skyrim 1.7.99 / 1.7.104 from the same source. The 1.6 build behaves as before; its first log line now also
  names the game it is for and the game it runs on.

## 0.1.36 (first public source)

- Arms no longer flip or twist round while they hold on or let go: elbows and shoulders move at the speed of a real arm.
- Scenes no longer drift in and out while hands are on bars, a pole, a table or a wall.
- Slow but strong motion counts as strong. Before, the arms recovered between two swings.
- Bodies thrown into a wall by their animation come out of it smoothly.
- Hands on the floor stay on their spot when the body lies low, lies on its side or rises.
- Bent low over a table, the elbows go out and up instead of through the top.
- When an animation keeps tearing the hands off, they are left to the animation for a while.

## 0.1.35 (not tested in the game)

- Arms react to force: they hold the body off, fold as the motion gets stronger, and at the strongest can't hold any more. When it
  eases they push the body off again. `fSceneArmsHold`, `fSceneArmsFail`.

## 0.1.34 (not tested in the game)

- Force is felt at a wall or furniture: the scene is carried into it, bumps, and comes back. `fSceneBump`.

## 0.1.33 (not tested in the game)

- Soft parts are kept out of surfaces by the skin's own weights, after HDT-SMP and CBPC. `bSceneSoft`, `fSceneSoftGive`.

## 0.1.32

- An easier way back onto a bed, and over its raised frame. `fSceneOnTopAfter`.

## 0.1.31

- Three stages of being pushed against a wall: the hands hold the body off, the arms give way, the body is against it. `bScenePress`.
- Scenes that start inside a wall or furniture are moved out of it. `bSceneKeepOut`.
- Turning does not swing a body into a wall. Hands and feet end at one.

## 0.1.30

- Keys by name in the INI; the INI brings itself up to date and keeps your values.

## 0.1.29

- Controls follow the camera. Scenes slide along walls and furniture. Scenes no longer fall off beds.

## 0.1.28

- Scenes can leave a bed. Arms stay on their own side and no longer stretch.

## 0.1.27

- First release as a mod.
