#!/usr/bin/env python3
"""Films two runs of the same stage one above the other: the code before a change and after it.

  python compare.py <out.mp4> "<title>|<note>[|<top label>|<bottom label>]"=<before.csv>,<after.csv> [more of the same ...]

The runs are survey's frame dumps (PFA_DUMP=<file> survey <list with one stage> <rows.csv>). Each row shows the stage
from the side (left) and from the front (right); the camera follows the scene, the marks on the floor stay where they
are in the world, 20 units apart. A leg is red while it stands on its spot, green while it swings, grey when it is
the clip's own. Only the first leg of the script is shown: stand, travel forward, stop."""
import csv, os, subprocess, sys, tempfile
from pathlib import Path
import cv2
import numpy as np

W, H, FPS, SCALE, BAND, ROW = 1280, 720, 30, 2.2, 84, 318
CHAINS = [['NPC Pelvis [Pelv]', 'NPC Spine2 [Spn2]', 'NPC Head [Head]'],
          ['NPC Spine2 [Spn2]', 'NPC L UpperArm [LUar]', 'NPC L Forearm [LLar]', 'NPC L Hand [LHnd]'],
          ['NPC Spine2 [Spn2]', 'NPC R UpperArm [RUar]', 'NPC R Forearm [RLar]', 'NPC R Hand [RHnd]']]
LEGS = {'L': ['NPC Pelvis [Pelv]', 'NPC L Thigh [LThg]', 'NPC L Calf [LClf]', 'NPC L Foot [Lft ]'],
        'R': ['NPC Pelvis [Pelv]', 'NPC R Thigh [RThg]', 'NPC R Calf [RClf]', 'NPC R Foot [Rft ]']}
BODY = [(200, 120, 30), (20, 130, 250), (160, 60, 160), (60, 150, 60)]   # BGR
MODE = {0: (150, 150, 150), 1: (40, 40, 215), 2: (50, 170, 50)}
FONT = cv2.FONT_HERSHEY_SIMPLEX


def load(path):
    rows = [r for r in csv.DictReader(open(path, encoding='utf-8')) if int(r['seg']) <= 2]
    frames = sorted({int(r['frame']) for r in rows})
    by = {}
    for r in rows:
        by.setdefault(int(r['frame']), []).append(r)
    return frames, by


def P(r, bone):
    return np.array([float(r[bone + '.x']), float(r[bone + '.y']), float(r[bone + '.z'])])


def draw(img, top, actors, cam, label, wall=None, bed=None):
    for view, (hx, ox) in enumerate(((1, W // 4), (0, 3 * W // 4))):
        floor = top + ROW - 34
        x0, x1 = view * W // 2, (view + 1) * W // 2 - 1

        def px(p):
            return int(ox + (p[hx] - cam[hx]) * SCALE), int(floor - p[2] * SCALE)
        if bed is not None:   # an edge run: the top the scene is on (edge, height, which side it lies on), the floor at 0
            edge, height, side = bed
            y = int(floor - height * SCALE)
            if view == 0:
                x = int(ox + (edge - cam[1]) * SCALE)
                a, b = (max(x, x0), x1) if side > 0 else (x0, min(x, x1))
                if a < b:
                    cv2.rectangle(img, (a, y), (b, floor), (215, 215, 215), -1)
                    cv2.line(img, (a, y), (b, y), (150, 150, 150), 1, cv2.LINE_AA)
            else:   # seen from its foot: it fills the view behind the bodies
                cv2.rectangle(img, (x0 + 1, y), (x1, floor), (232, 232, 232), -1)
                cv2.line(img, (x0 + 1, y), (x1, y), (190, 190, 190), 1, cv2.LINE_AA)
        cv2.line(img, (x0, floor), (x1, floor), (120, 120, 120), 1, cv2.LINE_AA)
        if wall is not None and view == 0:   # the wall of a stage-change run, seen edge on
            x = int(ox + (wall - cam[1]) * SCALE)
            if x0 < x < x1:
                cv2.rectangle(img, (x, top + 60), (min(x + 40, x1), floor), (205, 205, 205), -1)
        first = int((cam[hx] - (W // 4) / SCALE) // 20) * 20
        for mark in range(first, int(cam[hx] + (W // 4) / SCALE) + 20, 20):   # fixed in the world
            x = int(ox + (mark - cam[hx]) * SCALE)
            if x0 < x < x1:
                cv2.line(img, (x, floor), (x, floor + (10 if mark % 100 == 0 else 5)), (120, 120, 120), 1, cv2.LINE_AA)
        for r in sorted(actors, key=lambda r: -int(r['actor'])):
            colour = BODY[int(r['actor']) % len(BODY)]
            for chain in CHAINS:
                pts = [px(P(r, b)) for b in chain]
                for p, q in zip(pts, pts[1:]):
                    cv2.line(img, p, q, colour, 3, cv2.LINE_AA)
            head, neck = P(r, 'NPC Head [Head]'), P(r, 'NPC Spine2 [Spn2]')
            up = (head - neck) / max(np.linalg.norm(head - neck), 1e-3)
            cv2.circle(img, px(head + up * 5.0), 11, colour, -1, cv2.LINE_AA)
            for hand, bone in (('handL', 'NPC L Hand [LHnd]'), ('handR', 'NPC R Hand [RHnd]')):   # a hand the driver holds on something
                if r.get(hand) == '1':
                    cv2.circle(img, px(P(r, bone)), 6, (40, 40, 215), -1, cv2.LINE_AA)
            for side, chain in LEGS.items():
                mode = MODE[int(r['legL' if side == 'L' else 'legR'])]
                pts = [px(P(r, b)) for b in chain]
                for p, q in zip(pts, pts[1:]):   # whose leg it is, under what it is doing
                    cv2.line(img, p, q, colour, 8 if side == 'L' else 6, cv2.LINE_AA)
                for p, q in zip(pts, pts[1:]):
                    cv2.line(img, p, q, mode, 4 if side == 'L' else 2, cv2.LINE_AA)
                cv2.circle(img, pts[-1], 4, mode, -1, cv2.LINE_AA)
    r0 = actors[0]
    cv2.putText(img, label, (16, top + 24), FONT, 0.62, (40, 40, 40), 2, cv2.LINE_AA)
    caption = r0.get('caption') or f'{float(r0["pace"]):.0f} units a second, {float(r0["travelled"]):.0f} travelled'
    cv2.putText(img, caption, (16, top + 48), FONT, 0.55, (90, 90, 90), 1, cv2.LINE_AA)


def main():
    out = Path(sys.argv[1])
    raw = Path(tempfile.gettempdir()) / (out.stem + f'.{os.getpid()}.raw.mp4')   # not beside the film: that folder may not allow deleting
    vw = cv2.VideoWriter(str(raw), cv2.VideoWriter_fourcc(*'mp4v'), FPS, (W, H))
    for arg in sys.argv[2:]:
        head, paths = arg.split('=', 1)
        title, note, top, bottom = (head.split('|') + ['', 'Before: the code as it was', 'After: with your choices'])[:4] if head.count('|') < 2 else (head.split('|') + ['', ''])[:4]
        legend = head.split('|')[4] if head.count('|') >= 4 else 'leg red: on its spot   green: swinging   grey: the clip\'s own (it glides)   floor marks: 20 units apart, fixed in the world'
        runs = [load(p) for p in paths.split(',')]
        walls = [float(open(p + '.wall').read()) if os.path.exists(p + '.wall') else None for p in paths.split(',')]
        beds = [tuple(float(v) for v in open(p + '.top').read().split()) if os.path.exists(p + '.top') else None for p in paths.split(',')]
        cams = [None, None]
        count = max(len(f) for f, _ in runs)
        for k in list(range(0, count, 2)) + [count - 1] * 20:   # the runs are at 60 a second; the end is held
            img = np.full((H, W, 3), 245, np.uint8)
            cv2.putText(img, title, (16, 28), FONT, 0.8, (30, 30, 30), 2, cv2.LINE_AA)
            cv2.putText(img, note, (16, 54), FONT, 0.55, (90, 90, 90), 1, cv2.LINE_AA)
            cv2.putText(img, 'left: from the side   right: from the front', (W - 400, 76), FONT, 0.5, (110, 110, 110), 1, cv2.LINE_AA)
            for i, (frames, by) in enumerate(runs):
                actors = by[frames[min(k, len(frames) - 1)]]
                mid = sum(P(r, 'NPC Pelvis [Pelv]') for r in actors) / len(actors)
                cams[i] = mid if cams[i] is None else cams[i] + (mid - cams[i]) * 0.2
                draw(img, BAND + i * ROW, actors, cams[i], top if i == 0 else bottom, walls[i], beds[i])
            cv2.line(img, (W // 2, BAND), (W // 2, H), (200, 200, 200), 1)
            cv2.line(img, (0, BAND + ROW), (W, BAND + ROW), (200, 200, 200), 1)
            cv2.putText(img, legend, (16, 76), FONT, 0.5, (110, 110, 110), 1, cv2.LINE_AA)
            vw.write(img)
    vw.release()
    subprocess.run(['ffmpeg', '-v', 'error', '-y', '-i', str(raw), '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '23', str(out)], check=True)
    raw.unlink()
    print(out)


if __name__ == '__main__':
    main()
