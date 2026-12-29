#!/usr/bin/env python3
"""Films what preview.cpp wrote: stick figures from the side (left) and from the front (right), following the pair.

  python film.py <out.mp4> <title>=<run.csv> [<title>=<run.csv> ...]

Blue = actor 1 (the first one, arms driven), orange = actor 2. A leg is red while its foot is planted, green
while it swings, grey when it is the clip's own. Grey blocks are the made-up surroundings."""
import csv, subprocess, sys
from pathlib import Path
import cv2
import numpy as np

W, H, FPS, SCALE = 1280, 720, 30, 3.4
CHAINS = [['NPC Pelvis [Pelv]', 'NPC Spine2 [Spn2]', 'NPC Head [Head]'],
          ['NPC Spine2 [Spn2]', 'NPC L UpperArm [LUar]', 'NPC L Forearm [LLar]', 'NPC L Hand [LHnd]'],
          ['NPC Spine2 [Spn2]', 'NPC R UpperArm [RUar]', 'NPC R Forearm [RLar]', 'NPC R Hand [RHnd]']]
LEGS = {'L': ['NPC Pelvis [Pelv]', 'NPC L Thigh [LThg]', 'NPC L Calf [LClf]', 'NPC L Foot [Lft ]'],
        'R': ['NPC Pelvis [Pelv]', 'NPC R Thigh [RThg]', 'NPC R Calf [RClf]', 'NPC R Foot [Rft ]']}
BODY = {0: (200, 120, 30), 1: (20, 130, 250)}          # BGR
MODE = {0: (150, 150, 150), 1: (40, 40, 215), 2: (50, 170, 50)}


def main():
    out = Path(sys.argv[1])
    raw = out.with_suffix('.raw.mp4')
    vw = cv2.VideoWriter(str(raw), cv2.VideoWriter_fourcc(*'mp4v'), FPS, (W, H))
    for arg in sys.argv[2:]:
        title, path = arg.split('=', 1)
        rows = list(csv.DictReader(open(path, encoding='utf-8')))
        bp = Path(path + '.boxes')
        boxes = [[float(v) for v in line.split()] for line in bp.read_text().splitlines() if line.strip()] if bp.exists() else []
        by = {(int(r['frame']), int(r['actor'])): r for r in rows}
        frames = sorted({int(r['frame']) for r in rows})

        def P(r, bone):
            return np.array([float(r[bone + '.x']), float(r[bone + '.y']), float(r[bone + '.z'])])
        cam = None
        for f in frames[::2]:   # the run is at 60 a second
            img = np.full((H, W, 3), 245, np.uint8)
            mid = (P(by[(f, 0)], 'NPC Pelvis [Pelv]') + P(by[(f, 1)], 'NPC Pelvis [Pelv]')) * 0.5
            cam = mid if cam is None else cam + (mid - cam) * 0.15
            for view, (hx, ox) in enumerate(((1, W // 4), (0, 3 * W // 4))):
                def px(p):
                    return int(ox + (p[hx] - cam[hx]) * SCALE), int(H * 0.62 - (p[2] - cam[2]) * SCALE)
                for b in boxes:
                    lo, hi = np.array(b[:3]), np.array(b[3:])
                    if view == 1 and not (lo[1] - 40 <= cam[1] + 60 and hi[1] >= cam[1] - 60):
                        continue
                    a, c = px(lo), px(hi)
                    x0, x1 = sorted((a[0], c[0])); y0, y1 = sorted((a[1], c[1]))
                    x0, x1 = max(x0, view * W // 2), min(x1, (view + 1) * W // 2 - 1)
                    if x1 > x0:
                        cv2.rectangle(img, (x0, y0), (x1, y1), (205, 205, 205) if view == 0 else (225, 225, 225), -1)
                floor = int(H * 0.62 + cam[2] * SCALE)
                cv2.line(img, (view * W // 2, floor), ((view + 1) * W // 2 - 1, floor), (120, 120, 120), 1, cv2.LINE_AA)
                for a in (1, 0):
                    r = by[(f, a)]
                    for chain in CHAINS:
                        pts = [px(P(r, b)) for b in chain]
                        for p, q in zip(pts, pts[1:]):
                            cv2.line(img, p, q, BODY[a], 4, cv2.LINE_AA)
                    cv2.circle(img, px(P(r, 'NPC Head [Head]') + np.array([0, 0, 4.0])), 16, BODY[a], -1, cv2.LINE_AA)
                    for side, chain in LEGS.items():
                        colour = MODE[int(r['legL' if side == 'L' else 'legR'])]
                        pts = [px(P(r, b)) for b in chain]
                        for p, q in zip(pts, pts[1:]):
                            cv2.line(img, p, q, colour, 5 if side == 'L' else 3, cv2.LINE_AA)
                        cv2.circle(img, pts[-1], 6, colour, -1, cv2.LINE_AA)
            cv2.line(img, (W // 2, 0), (W // 2, H), (180, 180, 180), 1)
            r0 = by[(f, 0)]
            cv2.putText(img, f'{title}   {float(r0["time"]):5.2f} s   actor 1 hands: {r0["state"]}', (20, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (40, 40, 40), 2, cv2.LINE_AA)
            cv2.putText(img, 'from the side', (20, H - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (90, 90, 90), 2, cv2.LINE_AA)
            cv2.putText(img, 'from the front', (W // 2 + 20, H - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (90, 90, 90), 2, cv2.LINE_AA)
            cv2.putText(img, 'blue: actor 1   orange: actor 2   leg red: planted   green: swinging   grey: the clip\'s own', (20, 64), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (90, 90, 90), 1, cv2.LINE_AA)
            vw.write(img)
    vw.release()
    subprocess.run(['ffmpeg', '-v', 'error', '-y', '-i', str(raw), '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '23', str(out)], check=True)
    raw.unlink()
    print(out)


if __name__ == '__main__':
    main()
