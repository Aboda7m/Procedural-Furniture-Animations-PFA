#!/usr/bin/env python3
"""Draws what preview.cpp wrote: stick figures from the side (a contact sheet) and, per leg, where the foot is over
time against where the body is (a planted foot is a flat line; a sliding one follows the body).

  python render.py <out.csv> <name>      writes <name>_sheet.png and <name>_feet.png beside the csv
"""
import csv, sys
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

SIDE = 'NPC {} {} [{}{}]'
CHAINS = [  # joints drawn as lines
    ['NPC Pelvis [Pelv]', 'NPC Spine2 [Spn2]', 'NPC Head [Head]'],
    ['NPC Spine2 [Spn2]', 'NPC L UpperArm [LUar]', 'NPC L Forearm [LLar]', 'NPC L Hand [LHnd]'],
    ['NPC Spine2 [Spn2]', 'NPC R UpperArm [RUar]', 'NPC R Forearm [RLar]', 'NPC R Hand [RHnd]'],
]
LEGS = {'L': ['NPC Pelvis [Pelv]', 'NPC L Thigh [LThg]', 'NPC L Calf [LClf]', 'NPC L Foot [Lft ]'],
        'R': ['NPC Pelvis [Pelv]', 'NPC R Thigh [RThg]', 'NPC R Calf [RClf]', 'NPC R Foot [Rft ]']}
MODE = {0: '#888888', 1: '#d62728', 2: '#2ca02c'}   # leg: clip's own, planted, swinging


def main():
    path, name = Path(sys.argv[1]), sys.argv[2]
    view = sys.argv[3] if len(sys.argv) > 3 else 'side'
    rows = list(csv.DictReader(open(path, encoding='utf-8')))
    boxes = []
    bp = Path(str(path) + '.boxes')
    if bp.exists():
        boxes = [[float(v) for v in line.split()] for line in bp.read_text().splitlines() if line.strip()]
    frames = sorted({int(r['frame']) for r in rows})
    by = {(int(r['frame']), int(r['actor'])): r for r in rows}

    def P(r, bone):
        return float(r[bone + '.x']), float(r[bone + '.y']), float(r[bone + '.z'])
    h, v = (1, 2) if view == 'side' else (0, 2) if view == 'front' else (0, 1)

    cells, cols = 28, 7
    picks = [frames[int(i * (len(frames) - 1) / (cells - 1))] for i in range(cells)]
    fig, axes = plt.subplots(cells // cols, cols, figsize=(cols * 3.0, cells // cols * 3.0))
    for ax, f in zip(axes.flat, picks):
        cy = None
        for a, colour in ((0, '#1f77b4'), (1, '#ff7f0e')):
            r = by[(f, a)]
            for chain in CHAINS:
                pts = [P(r, b) for b in chain]
                ax.plot([p[h] for p in pts], [p[v] for p in pts], '-', color=colour, lw=1.6)
            for side, chain in LEGS.items():
                pts = [P(r, b) for b in chain]
                mode = int(r['legL' if side == 'L' else 'legR'])
                ax.plot([p[h] for p in pts], [p[v] for p in pts], '-', color=MODE[mode], lw=2.2 if a == 0 else 1.4, alpha=1.0 if side == 'L' else 0.6)
                ax.plot(pts[-1][h], pts[-1][v], 'o', color=MODE[mode], ms=3)
            head = P(r, 'NPC Head [Head]')
            ax.plot(head[h], head[v], 'o', color=colour, ms=7)
            cy = P(r, 'NPC Pelvis [Pelv]') if a == 0 else cy
        for b in boxes:
            lo, hi = b[:3], b[3:]
            ax.fill([lo[h], hi[h], hi[h], lo[h]], [lo[v], lo[v], hi[v], hi[v]], color='#cccccc', zorder=0)
        ax.set_xlim(cy[h] - 75, cy[h] + 75)
        if v == 2:
            ax.set_ylim(cy[2] - 80, cy[2] + 70)
        else:
            ax.set_ylim(cy[v] - 75, cy[v] + 75)
        ax.set_aspect('equal')
        ax.set_xticks([]); ax.set_yticks([])
        r0 = by[(f, 0)]
        ax.set_title(f"{float(r0['time']):.2f} s  {r0['state']}", fontsize=8)
    fig.suptitle(f'{name}: {view} view. Blue = actor 1 (first), orange = actor 2. Legs: red planted, green swinging, grey the clip\'s own.', fontsize=10)
    fig.tight_layout()
    fig.savefig(path.with_name(name + f'_sheet_{view}.png'), dpi=70)

    fig, axes = plt.subplots(2, 1, figsize=(13, 7), sharex=True)
    for a, ax in enumerate(axes):
        t = [float(by[(f, a)]['time']) for f in frames]
        body = [P(by[(f, a)], 'NPC Pelvis [Pelv]') for f in frames]
        ax.plot(t, [p[1] for p in body], '-', color='black', lw=1, label='hips, forward (y)')
        ax.plot(t, [p[0] for p in body], '--', color='black', lw=1, label='hips, sideways (x)')
        for side, colour in (('L', '#d62728'), ('R', '#1f77b4')):
            foot = [P(by[(f, a)], LEGS[side][-1]) for f in frames]
            ax.plot(t, [p[1] for p in foot], '-', color=colour, lw=1.5, label=f'{side} foot y')
            ax.plot(t, [p[0] for p in foot], '--', color=colour, lw=1.0, label=f'{side} foot x')
            ax.plot(t, [p[2] * 4 - 120 for p in foot], ':', color=colour, lw=1.0, label=f'{side} foot height x4 (offset)')
        ax.set_title(f'actor {a + 1}: a planted foot is a flat stretch; a sliding foot runs parallel to the hips', fontsize=9)
        ax.legend(fontsize=6, ncol=4)
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path.with_name(name + '_feet.png'), dpi=70)


if __name__ == '__main__':
    main()
