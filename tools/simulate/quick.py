#!/usr/bin/env python3
"""Everything that can be tried without the game, in one go: about a minute the first time, seconds afterwards.

  python tools/simulate/quick.py                     build, unit tests, demo clips, every surface, soft parts, a table of faults
  python tools/simulate/quick.py --save before       ... and keep the rows in out/before
  python tools/simulate/quick.py --compare before    ... and compare with what was kept
  python tools/simulate/quick.py --stages <list>     your own stages (docs/simulation.md) in place of the demo clips
  python tools/simulate/quick.py --picture           contact sheets of the stairs, bars and table runs (needs matplotlib)

Needs Python 3.9 and a C++20 compiler: g++ or clang++ on the path, or another in the environment variable CXX. On Windows that is
MSYS2 or WSL; the plugin itself still needs Visual Studio (docs/building.md). Exit code 1 when a test fails."""
import argparse, os, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
OUT = HERE / 'out'
EXE = '.exe' if os.name == 'nt' else ''
TOOLS = ['hands', 'soft_demo', 'preview']


def sh(cmd, **kw):
    return subprocess.run([str(c) for c in cmd], **kw)


def build(cxx, names):
    """names: tools in this folder, or 'core_tests'. Only what changed is compiled again."""
    objects = OUT / 'obj'
    objects.mkdir(parents=True, exist_ok=True)
    flags = ['-std=c++20', '-O2', '-Wall', '-I', ROOT / 'src', '-I', HERE]
    headers = max(p.stat().st_mtime for d in (ROOT / 'src/core', HERE) for p in d.glob('*.h'))
    core = sorted((ROOT / 'src/core').glob('*.cpp'))
    sources = core + [ROOT / 'tests/core_tests.cpp' if n == 'core_tests' else HERE / f'{n}.cpp' for n in names]

    def one(source):
        o = objects / (source.stem + '.o')
        if o.exists() and o.stat().st_mtime > max(headers, source.stat().st_mtime):
            return 0
        return sh([cxx, *flags, '-c', source, '-o', o]).returncode
    with ThreadPoolExecutor(os.cpu_count() or 2) as pool:
        if any(pool.map(one, sources)):
            sys.exit('does not compile')
    for n in names:
        if sh([cxx, objects / f'{n}.o', *[objects / f'{c.stem}.o' for c in core], '-o', OUT / (n + EXE)]).returncode:
            sys.exit('does not link')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--save')
    ap.add_argument('--compare')
    ap.add_argument('--stages', type=Path)
    ap.add_argument('--picture', action='store_true')
    a = ap.parse_args()
    cxx = os.environ.get('CXX') or shutil.which('g++') or shutil.which('clang++')
    if not cxx:
        sys.exit('no C++ compiler found: install g++ or clang++, or set CXX')
    build(cxx, ['core_tests', *TOOLS])
    print('── unit tests', flush=True)
    tests = sh([OUT / ('core_tests' + EXE)], capture_output=True, text=True)
    print('\n'.join(l for l in tests.stdout.splitlines() if l.startswith('FAILED') or 'checks,' in l), flush=True)
    demo = OUT / 'demo'
    if not a.stages or a.picture:
        sh([sys.executable, HERE / 'make_demo_clips.py', demo], check=True, stdout=subprocess.DEVNULL)
    stages = a.stages or demo / 'stages.txt'
    print('── soft parts', flush=True)
    soft = sh([OUT / ('soft_demo' + EXE)]).returncode
    print('── bodies on every surface', flush=True)
    rows = OUT / (a.save or 'last')
    sh([sys.executable, HERE / 'audit.py', 'run', OUT / ('hands' + EXE), stages, rows], check=True, stdout=subprocess.DEVNULL)
    sh([sys.executable, HERE / 'audit.py', 'show', rows], check=True)
    if a.compare:
        print(f'── {a.compare} > now', flush=True)
        sh([sys.executable, HERE / 'audit.py', 'compare', OUT / a.compare, rows], check=True)
    if a.picture:
        for scenario in ('stairs', 'bars', 'table'):
            run = OUT / f'{scenario}.csv'
            sh([OUT / ('preview' + EXE), demo / 'stand_pair_soft_1.clip', demo / 'stand_pair_soft_2.clip', scenario, run, 60], check=True, stdout=subprocess.DEVNULL)
            sh([sys.executable, HERE / 'render.py', run, scenario, 'side'], check=True)
        print(f'pictures: {OUT}')
    return 1 if tests.returncode or soft else 0


if __name__ == '__main__':
    sys.exit(main())
