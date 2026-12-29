#!/usr/bin/env python3
"""The audit of docs/simulation.md: every stage of the library on every surface, frame by frame. Standard library only.

  audit.py run <hands binary> <stages.txt> <folder> [--on wall,table] [--every N] [PFA_PACE=1.6 ...]
  audit.py show <folder>                     the table of body_an.py
  audit.py compare <folder before> <folder after>
  audit.py worst <folder> [--top 7]          which stages have most of each fault
  audit.py one <hands binary> <stages.txt> <stage id> <surface> [snap|slide|jerk|turn|^t]

<stages.txt>: one stage a line, id|first.clip|second.clip|... (docs/simulation.md). Whole clips, not cut ones."""
import csv, os, re, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

SURFACES = 'wall table bars pole face floor'.split()
FIELDS = 'frames arm bone locked folded snaps snap wrist wristMost back slides slide armIn armDeep bodyIn bodyDeep turns jerks jerk'.split()
AS_IN_GAME = {'PFA_REAL': '1', 'PFA_BUMP': '1', 'PFA_LIMBS': '1'}   # as strongly as the animation moves; with core/Bump and core/Limbs


def rows(folder, surface):
    p = Path(folder) / f'{surface}.csv'
    if not p.exists():
        return []
    return [dict(zip(FIELDS, map(float, r[25:]))) | {'id': r[0], 'speed': float(r[24])} for r in csv.reader(open(p, encoding='utf-8')) if len(r) == 25 + len(FIELDS)]


def run(binary, stages, folder, on, every, env):
    lines = [l for l in open(stages, encoding='utf-8') if l.strip()][::every]
    Path(folder).mkdir(parents=True, exist_ok=True)
    workers = os.cpu_count() or 4
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(workers) as pool:
        parts = []
        for i in range(workers * 4):   # (small parts: a crash or a long clip holds up little)
            if chunk := lines[i::workers * 4]:
                parts.append(Path(tmp) / f'list{i}')
                parts[-1].write_text(''.join(chunk), encoding='utf-8')
        for surface in on:
            def job(part):
                out = part.with_name(f'{part.name}.{surface}')
                code = subprocess.run([binary, str(part), str(out)], env=os.environ | AS_IN_GAME | env | {'PFA_ON': surface}, stdout=subprocess.DEVNULL).returncode
                if code:
                    print(f'{surface}: a part ended with {code}', file=sys.stderr)
                return out.read_text(encoding='utf-8') if out.exists() else ''
            (Path(folder) / f'{surface}.csv').write_text(''.join(pool.map(job, parts)), encoding='utf-8')
            print(surface, len(rows(folder, surface)), 'runs', flush=True)


def compare(before, after):
    tests = {'runs': lambda r: True, 'bone changed length': lambda r: r['bone'] > 0.01, 'arm turned 45+ deg in 1/30 s': lambda r: r['snap'] >= 45,
             'scene turned round 5+ times': lambda r: r['turns'] > 4, 'planted hand off its spot 0.5+ s': lambda r: r['slides'] > 15, 'scene jerked': lambda r: r['jerks'] > 0}
    print(f"{'':34}" + ''.join(f'{s:>14}' for s in SURFACES) + f"{'all':>16}")
    for name, test in tests.items():
        n = [(sum(map(test, rows(before, s))), sum(map(test, rows(after, s)))) for s in SURFACES]
        n.append((sum(a for a, _ in n), sum(b for _, b in n)))
        print(f'{name:34}' + ''.join(f"{f'{a} > {b}':>{16 if i == len(SURFACES) else 14}}" for i, (a, b) in enumerate(n)))


def worst(folder, top):
    for s in SURFACES:
        for k in ('snaps', 'snap', 'slides', 'turns', 'jerks', 'armIn', 'bodyIn'):
            hit = sorted((r for r in rows(folder, s) if r[k] > (45 if k == 'snap' else 2)), key=lambda r: -r[k])
            if hit:
                print(f'{s:6}{k:7}{len(hit):5} runs: ' + '; '.join(f"{r['id']} {r[k]:.0f}" for r in hit[:top]))


def one(binary, stages, stage, surface, what):
    line = next((l for l in open(stages, encoding='utf-8') if l.startswith(stage + '|')), None)
    if not line:
        sys.exit('no such stage in the list')
    with tempfile.TemporaryDirectory() as tmp:
        (Path(tmp) / 'one').write_text(line, encoding='utf-8')
        text = subprocess.run([binary, str(Path(tmp) / 'one'), str(Path(tmp) / 'rows')], env=os.environ | AS_IN_GAME | {'PFA_ON': surface, 'PFA_LOG': '1'}, capture_output=True, text=True).stdout
    print('\n'.join(l for l in text.splitlines() if re.search(what, l)))


def main():
    a = sys.argv[1:]
    def option(name, default):
        if name in a:
            i = a.index(name)
            v = a[i + 1]
            del a[i:i + 2]
            return v
        return default
    on, every, top = option('--on', ','.join(SURFACES)).split(','), int(option('--every', 1)), int(option('--top', 7))
    env = dict(x.split('=', 1) for x in a if x.startswith('PFA_') and '=' in x)
    a = [x for x in a if not (x.startswith('PFA_') and '=' in x)]
    if a[:1] == ['run'] and len(a) == 4:
        run(a[1], a[2], a[3], on, every, env)
    elif a[:1] == ['show'] and len(a) == 2:
        subprocess.run([sys.executable, str(Path(__file__).parent / 'body_an.py')] + [str(Path(a[1]) / f'{s}.csv') for s in SURFACES if rows(a[1], s)])
    elif a[:1] == ['compare'] and len(a) == 3:
        compare(a[1], a[2])
    elif a[:1] == ['worst'] and len(a) == 2:
        worst(a[1], top)
    elif a[:1] == ['one'] and len(a) in (5, 6):
        one(a[1], a[2], a[3], a[4], a[5] if len(a) == 6 else 'snap|slide|jerk|turn')
    else:
        sys.exit(__doc__)


if __name__ == '__main__':
    main()
