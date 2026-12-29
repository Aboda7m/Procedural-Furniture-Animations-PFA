#!/usr/bin/env python3
"""Makes a small library of clips to simulate with, out of nothing: no game files, no animations of other people.

  python make_demo_clips.py <folder>        writes <folder>/*.clip and <folder>/stages.txt

A made-up skeleton with the game's bone names (the one of tests/core_tests.cpp), posed by a few angles and moved by sines. Every
stage has one or two bodies. They look like nobody in particular; they are here so that every tool runs, and so that a change can be
tried in seconds. For real animations: export_clip.py. The format is described in docs/simulation.md. Standard library only."""
import math, random, sys
from pathlib import Path

FPS, SECONDS = 30, 4.0


def skeleton(com_up):
    bones = []   # name, parent, offset
    def add(name, parent, at):
        bones.append((name, parent, at))
        return len(bones) - 1
    root = add('NPC Root [Root]', -1, (0, 0, 0))
    com = add('NPC COM [COM ]', root, (0, 0, com_up))
    pelvis = add('NPC Pelvis [Pelv]', com, (0, 0, 0))
    thighs = [add(f'NPC {s} Thigh [{s}Thg]', pelvis, (6.6 * x, 0, 0)) for s, x in (('L', -1), ('R', 1))]
    calves = [add(f'NPC {s} Calf [{s}Clf]', t, (0, 0, -32)) for s, t in zip('LR', thighs)]
    for s, c in zip('LR', calves):
        add(f'NPC {s} Foot [{s}ft ]', c, (0, 0, -28))
    spine = add('NPC Spine [Spn0]', com, (0, -1, 6))
    spine1 = add('NPC Spine1 [Spn1]', spine, (0, 0, 9))
    spine2 = add('NPC Spine2 [Spn2]', spine1, (0, 0, 9))
    neck = add('NPC Neck [Neck]', spine2, (0, 0, 13))
    add('NPC Head [Head]', neck, (0, 0, 8))
    for s, x in (('L', -1), ('R', 1)):
        clavicle = add(f'NPC {s} Clavicle [{s}Clv]', spine2, (2 * x, 0, 8))
        upper = add(f'NPC {s} UpperArm [{s}Uar]', clavicle, (9 * x, 0, 0))
        fore = add(f'NPC {s} Forearm [{s}Lar]', upper, (0, 0, -19))
        hand = add(f'NPC {s} Hand [{s}Hnd]', fore, (0, 0, -19.5))
        add(f'NPC {s} ForearmTwist1 [{s}Lt1]', fore, (0, 0, -6))
        add(f'NPC {s} ForearmTwist2 [{s}Lt2]', fore, (0, 0, -13))
        for d in range(5):
            parent = hand
            for j in range(3):
                parent = add(f'NPC {s} Finger{d}{j} [{s}F{d}{j}]', parent, ((d - 2) * 1.6 * x, 0, -4) if j == 0 else (0, 0, -2.0 if j == 1 else -1.5))
    return bones


def pitch(deg):   # about the body's left-right axis; more than 0: the top goes forward. A quaternion, x y z w
    a = math.radians(-deg) / 2
    return (math.sin(a), 0, 0, math.cos(a))


def mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def yaw(deg):
    a = math.radians(deg) / 2
    return (0, 0, math.sin(a), math.cos(a))


# Angles at rest: trunk (COM), thigh, calf, upper arm, forearm (against their parents), the hips' height
POSES = {
    'stand': dict(trunk=0, thigh=0, calf=0, arm=0, fore=-10, up=66),
    'bent': dict(trunk=35, thigh=-35, calf=0, arm=-50, fore=-25, up=66),
    'crawl': dict(trunk=70, thigh=-70, calf=90, arm=-70, fore=0, up=33),
    'kneel': dict(trunk=0, thigh=0, calf=90, arm=-20, fore=-30, up=34),
    'back': dict(trunk=-90, thigh=0, calf=0, arm=0, fore=0, up=9),
    'side_sit': dict(trunk=-20, thigh=-70, calf=20, arm=20, fore=0, up=9),
}


def clip(path, pose, at=(0, 0), turn=0.0, rock=0.0, often=1.0, sway=0.0, phase=0.0, rough=None):
    """rock: units the whole body goes to and fro (along its own forward), often: times a second, sway: degrees the trunk goes along. rough: a seed;
    trunk, neck and arms then also turn about all three axes by up to some 40 degrees, each limb at its own pace"""
    p, bones = POSES[pose], skeleton(POSES[pose]['up'])
    frames = int(FPS * SECONDS) + 1   # (the last frame is the first again: a loop)
    lines = [f'PFA_CLIP 1 {len(bones)} {frames} {SECONDS:.6f}'] + [f'{parent} {name}' for name, parent, _ in bones]
    dice, wild = random.Random(rough), {}
    if rough is not None:
        for name, _, _ in bones:
            size = next((v for k, v in (('COM', 14), ('Spine', 9), ('Neck', 12), ('UpperArm', 38), ('Forearm [', 34)) if k in name), 0)
            wild[name] = [(dice.uniform(-size, size), dice.uniform(-size, size), dice.randint(1, 5) / SECONDS, dice.random()) for _ in range(3)] if size else []
    for f in range(frames):
        wave = math.sin(2 * math.pi * (often * f / FPS + phase))
        row = []
        for name, parent, offset in bones:
            t, q = list(offset), (0, 0, 0, 1)
            if 'Root' in name:
                t, q = [at[0], at[1], 0], yaw(turn)
            elif 'COM' in name:
                t[1] += rock * wave
                q = pitch(p['trunk'] + sway * wave)
            elif 'Thigh' in name:
                q = pitch(p['thigh'] - sway * wave)
            elif 'Calf' in name:
                q = pitch(p['calf'])
            elif 'UpperArm' in name:
                q = pitch(p['arm'])
            elif 'Forearm [' in name:
                q = pitch(p['fore'])
            for axis, (rest, swing, pace, at0) in enumerate(wild.get(name, [])):
                a = math.radians(rest + swing * math.sin(2 * math.pi * (pace * f / FPS + at0))) / 2
                q = mul(q, tuple(math.sin(a) if i == axis else 0 for i in range(3)) + (math.cos(a),))
            row += [*t, *q]
        lines.append(' '.join(f'{v:.5g}' for v in row))
    Path(path).write_text('\n'.join(lines) + '\n', encoding='utf-8')


# id: the bodies of the stage. The first is the one whose hands and arms are driven
STAGES = {
    'stand/still': [dict(pose='stand')],
    'stand/pair_soft': [dict(pose='stand', rock=1), dict(pose='stand', at=(0, -26), rock=2, phase=0.5)],
    'stand/pair_strong': [dict(pose='bent', rock=2, often=1.5), dict(pose='stand', at=(0, -24), rock=6, often=1.5, phase=0.5)],
    'stand/pair_fast': [dict(pose='bent', rock=2, often=2.5), dict(pose='stand', at=(0, -24), rock=6, often=2.5, phase=0.5)],
    'stand/facing': [dict(pose='stand', sway=3, often=0.5), dict(pose='stand', at=(0, 45), turn=180, sway=3, often=0.5)],
    'kneel/solo': [dict(pose='kneel', sway=4, often=0.5)],
    'kneel/pair': [dict(pose='kneel', rock=1), dict(pose='kneel', at=(0, -26), rock=3, phase=0.5)],
    'crawl/solo': [dict(pose='crawl', rock=2, often=0.75)],
    'crawl/pair': [dict(pose='crawl', rock=2, often=1.5), dict(pose='kneel', at=(0, -24), rock=5, often=1.5, phase=0.5)],
    'back/solo': [dict(pose='back')],
    'back/beside': [dict(pose='back'), dict(pose='kneel', at=(45, -20), turn=90, sway=3, often=0.5)],
    'back/sitting': [dict(pose='side_sit', sway=2, often=0.5)],
}

# ... and rough ones, where arms and trunk go every way: they find what the tidy ones above do not
for n in range(48):
    pose = ('stand', 'bent', 'crawl', 'kneel')[n % 4]
    STAGES[f'rough/{pose}_{n:02}'] = [dict(pose=pose, rock=n % 7, often=0.5 + n % 5 * 0.5, sway=n % 6 * 3, rough=n),
                                      dict(pose='stand' if n % 2 else 'kneel', at=(0, -25), rock=2 + n % 9, often=0.5 + n % 5 * 0.5, phase=0.5, rough=100 + n)]


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    out = Path(sys.argv[1]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    stages = []
    for name, bodies in STAGES.items():
        files = []
        for i, body in enumerate(bodies, 1):
            files.append(out / f"{name.replace('/', '_')}_{i}.clip")
            clip(files[-1], **body)
        stages.append('|'.join([name, *map(str, files)]))
    (out / 'stages.txt').write_text('\n'.join(stages) + '\n', encoding='utf-8')
    print(f'{len(stages)} stages in {out / "stages.txt"}')


if __name__ == '__main__':
    main()
