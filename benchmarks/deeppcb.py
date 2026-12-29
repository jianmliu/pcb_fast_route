"""How well the si_pi measurements agree with the published verdicts of the DeepPCB benchmark.

  git clone https://github.com/arx-lab/deeppcb /somewhere
  PYTHONPATH=src python benchmarks/deeppcb.py /somewhere [-v]

DeepPCB's boards, rubrics and verdicts are its authors'; nothing of them is kept here.  Each line compares one of
its gates with the same question asked by this package, over all layouts whose verdict covers that gate.
"""
import collections
import csv
import glob
import math
import sys
from concurrent.futures import ProcessPoolExecutor

from shapely.geometry import Point

from pcb_fast_route.kicad_board import Board
from pcb_fast_route.sim import farads

BAND = 1.25                                                     # the benchmark's own tolerance on its figures


def lane(b):
    nets = [n for n in b.nets if n.startswith(('DQ', 'DMI')) and len({p.ref for p in b.of(n)[2]}) == 2]
    return {n: b.graph(n).length(*sorted({p.ref for p in b.of(n)[2]})) for n in nets}


def ddr(b):
    d = lane(b)
    s = [v for n, v in d.items() if '_S' in n]
    vias = {len(b.of(n)[1]) for n in d}
    return {'R1': max(d.values()) - min(d.values()) > 1.27 * BAND, 'R2': abs(s[0] - s[1]) > 0.508 * BAND, 'R5': len(vias) > 1}


def bga(b):
    far = 0
    balls = b.parts['U30']
    for ref, pads in b.parts.items():
        if ref.startswith('C') and (farads(pads[0].value) or 1) < 2e-7:
            p = next(p for p in pads if p.num == '1')
            far = max(far, min((q.shape.distance(p.shape) for q in balls if q.net == p.net), default=math.inf))
    return {'P1': far > 1.6 * BAND}


def thermal(b):
    land = next(p for p in b.parts['U22'] if p.num == '11')
    return {'R1': sum(land.shape.covers(Point(v.x, v.y)) for v in b.of(land.net)[1]) < 2}


def esd(b):
    worst = 0
    for ref in ('D17', 'D22', 'D23'):
        for p in b.parts[ref]:
            if p.net == 'GND':
                worst = max(worst, min((math.dist((p.x, p.y), (v.x, v.y)) for v in b.of('GND')[1]), default=math.inf))
    return {'R2': worst > 1.2 * BAND}


TASKS = {'ddr-length-match': ddr, 'bga-decoupling': bga, 'exposed-pad-thermal': thermal, 'esd-protection': esd}


def one(job):
    task, name, path = job
    try:
        return task, name, TASKS[task](Board(path))
    except Exception as e:                                      # a layout that lacks what the question needs
        return task, name, f'{type(e).__name__}: {e}'


def main():
    root, verbose = sys.argv[1], '-v' in sys.argv
    verdict = {(r['task'], r['rollout']): r for r in csv.DictReader(open(f'{root}/rollouts/results.csv'))}
    jobs = [(t, 'answer-key', glob.glob(f'{root}/tasks/{t}/answer-key/*.kicad_pcb')[0]) for t in TASKS]
    jobs += [(t, r, p) for t, r in verdict if t in TASKS for p in glob.glob(f'{root}/rollouts/{t}/{r}/project/*.kicad_pcb')[:1]]
    n = collections.Counter()
    with ProcessPoolExecutor() as ex:
        for task, name, got in ex.map(one, jobs, chunksize=4):
            if isinstance(got, str):
                n[task, 'unread'] += 1
                print(f'{task} {name}: {got}')
                continue
            for gate, fails in got.items():
                if name == 'answer-key':
                    print(f'{task} {gate}: published layout {"FAILS" if fails else "passes"}')
                    continue
                theirs = gate in verdict[task, name]['failed_gates'].split()
                n[task, gate, theirs, fails] += 1
                if verbose and theirs != fails:
                    print(f'  {task} {gate} {name}: verdict {"fail" if theirs else "pass"}, here {"fail" if fails else "pass"}')
    print(f'{"gate":28}{"both fail":>10}{"both pass":>10}{"only here":>10}{"only there":>11}{"agree":>8}')
    for t, g in sorted({k[:2] for k in n if len(k) == 4}):
        a, b, c, d = n[t, g, True, True], n[t, g, False, False], n[t, g, False, True], n[t, g, True, False]
        print(f'{t + " " + g:28}{a:10}{b:10}{c:10}{d:11}{(a + b) / (a + b + c + d):8.0%}')


if __name__ == '__main__':
    main()
