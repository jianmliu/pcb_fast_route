"""Repair the DeepPCB layouts that fail a gate, and measure again.

  PYTHONPATH=src:benchmarks python benchmarks/deeppcb_fix.py /path/to/deeppcb out_dir [kicad-cli]

With kicad-cli every repaired board also gets its zones refilled and is held against KiCad's rules, next to the
layout as it was.  The repaired boards stay in out_dir: they are not ours to publish.
"""
import collections
import csv
import glob
import json
import os
import shutil
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor

from deeppcb import TASKS, lane

from pcb_fast_route.kicad_board import Board
from pcb_fast_route.si_pi_fix import Fixer, project_rules

GATE = {'ddr-length-match': ('R1', 'length'), 'exposed-pad-thermal': ('R1', 'thermal'), 'esd-protection': ('R2', 'ground')}


def project(task, path):
    """the task's own project file: the published layouts come without one"""
    return next(iter(glob.glob(f"{path.split('/rollouts/')[0]}/tasks/{task}/answer-key/*.kicad_pro")), '')


def config(task, b):
    cfg = {'rules': project_rules(project(task, b.path))}
    if task == 'ddr-length-match':
        nets = sorted(lane(b))
        cfg.update(ground=['GND'], buses=[{'name': 'lane', 'nets': nets, 'from': 'J9', 'to': 'U3', 'max_spread_mm': 0.5}],
                   pairs=[[n for n in nets if n.endswith('S0_P')] + [n for n in nets if n.endswith('S0_N')]])
    if task == 'exposed-pad-thermal':
        cfg['rules'].update(via=0.42, drill=0.21)
    if task == 'esd-protection':
        cfg.update(esd=['D17', 'D22', 'D23'], limits={'esd_ground_mm': 0.5})
        cfg['rules'].update(via=0.5, drill=0.3)
    return cfg


def drc(cli, path):
    out = path + '.json'
    subprocess.run([cli, 'pcb', 'drc', '--refill-zones', '--save-board', '--severity-error', '--format', 'json', '-o', out, path], capture_output=True)
    d = json.load(open(out))
    return len(d['violations']), len(d['unconnected_items'])


def one(job):
    task, name, path, out, cli = job
    gate, what = GATE[task]
    b = Board(path)
    if not TASKS[task](b)[gate]:
        return None
    fix = Fixer(b, config(task, b))
    log = fix.run([what])
    rules = []
    for tag in ('was', 'fixed'):
        to = f'{out}/{task}-{name}-{tag}.kicad_pcb'
        shutil.copy(path, to) if tag == 'was' else fix.save(to)
        if project(task, path):
            shutil.copy(project(task, path), os.path.splitext(to)[0] + '.kicad_pro')
        rules.append(drc(cli, to) if cli else None)
    return task, name, not TASKS[task](Board(to))[gate], rules, log


def main():
    root, out = sys.argv[1:3]
    cli = sys.argv[3] if len(sys.argv) > 3 else None
    os.makedirs(out, exist_ok=True)
    jobs = [(r['task'], r['rollout'], p, os.path.abspath(out), cli) for r in csv.DictReader(open(f'{root}/rollouts/results.csv'))
            if r['task'] in GATE for p in glob.glob(f"{root}/rollouts/{r['task']}/{r['rollout']}/project/*.kicad_pcb")[:1]]
    n = collections.Counter()
    with ProcessPoolExecutor() as ex:
        for got in ex.map(one, jobs):
            if got:
                task, name, ok, rules, log = got
                worse = bool(cli) and any(b > a for a, b in zip(*rules))
                n[task, 'failed'] += 1
                n[task, 'repaired'] += ok and not worse
                n[task, 'worse'] += worse
                if not ok or worse:
                    print(f'{task} {name}: {"passes" if ok else "still fails"}, rules {rules}; ' + '; '.join(log)[:300])
    for t in GATE:
        print(f"{t:22} failed {n[t, 'failed']:3}  repaired {n[t, 'repaired']:3}  new rule errors {n[t, 'worse']:3}")


if __name__ == '__main__':
    main()
