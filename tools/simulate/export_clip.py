#!/usr/bin/env python3
"""Turns a skeleton.hkx and animation .hkx files into the .clip files that the tools here read.

  python export_clip.py <PyNifly folder> <skeleton.hkx> <out folder> <a.hkx> [<b.hkx> ...]

<PyNifly folder>: a checkout of https://github.com/BadDogSkyrim/PyNifly (GPL-3.0); its hkx reader does the work and is not included
here. The skeleton and the animations are yours: do not put clips made from other people's animations into this repository."""
import sys
from pathlib import Path


def main():
    if len(sys.argv) < 5:
        sys.exit(__doc__)
    reader = next(Path(sys.argv[1]).rglob('hkx/anim_skyrim.py'), None)
    if not reader:
        sys.exit('no hkx/anim_skyrim.py in that folder')
    sys.path.insert(0, str(reader.parent))
    import anim_skyrim as S
    skeleton, out = S.load_skyrim_skeleton(sys.argv[2]), Path(sys.argv[3])
    out.mkdir(parents=True, exist_ok=True)
    for path in map(Path, sys.argv[4:]):
        a = S.load_skyrim_animation(str(path))
        if a.num_tracks != len(skeleton.bones):
            print(f'{path}: left out, its tracks are not the bones of this skeleton ({a.num_tracks} tracks, {len(skeleton.bones)} bones)')
            continue
        lines = [f'PFA_CLIP 1 {len(skeleton.bones)} {a.num_frames} {a.duration:.6f}'] + [f'{p} {n}' for p, n in zip(skeleton.parents, skeleton.bones)]
        for frame in range(a.num_frames):
            row = [v for t in a.tracks for v in (*t.translations[frame], *t.rotations[frame])]
            lines.append(' '.join(f'{v:.6g}' for v in row))
        (out / f'{path.stem}.clip').write_text('\n'.join(lines) + '\n', encoding='utf-8')
        print(f'{path.stem}.clip: {a.num_frames} frames, {a.duration:.2f} s')


if __name__ == '__main__':
    main()
