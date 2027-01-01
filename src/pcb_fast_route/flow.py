"""START HERE.  Routes a placed board in the order that works, and checks after every step:

    python -m pcb_fast_route.flow init  board > rules.json          what it guesses; correct it, fill in every "?"
    python -m pcb_fast_route.flow run   board rules.json -o out     owners, supplies, fast pairs, quiet lines, slow lines
    python -m pcb_fast_route.flow check board rules.json            the same checks in the same order, nothing is routed

board: a .kicad_pcb or an EasyEDA Pro .epcb2; the output is of the same kind.

  0 core     only with "core" in the config: the proven part of an older board, parts and copper, is brought over and locked (core.py)
  1 owner    every small part stands at the part it belongs to.  Nothing is routed before that: a part in the wrong place
             costs long tracks later, and no router can take them back
  2 supply   converter feedback, supplies and ground vias, wide, while there is room; then the loss from source to load against its limit
  3 fast     pairs side by side on the outer layers, then single fast lines; length, skew and ground below against their limits
  4 quiet    audio and other lines that are easily disturbed, one by one, then clocks, away from the fast ones
  5 slow     all others at once, those that go the same way in bundles that turn together;
             if room runs out, the quiet lines may move too
  6 final    every check once more on the whole board: what came later may have spoilt what was good

It stops at the first step that does not pass, and the exit code is 1.  "Everything is connected" is not a pass.
Accept a finding in the config with a reason, {"accept": {"pair_length CAM_*": "why"}}, as in si_pi.
What is routed already stays.  Nets that an outer pour will join are left to it.
"""
import argparse
import collections
import contextlib
import glob
import io
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile

from . import bundle, easyeda
from .autoroute import RULES, Job, board_rules
from .core import Core, located
from .kicad_board import Board, kid, kids
from .pdn import RHO, ampacity
from .si_pi import Check, _match, pairs, template
from .si_pi_fix import Fixer

STEPS = ('owner', 'supply', 'fast', 'quiet', 'slow', 'final')
CHECKS = {
    'core': ('core', 'short'),
    'owner': ('netlist', 'cap_owner', 'owner'),
    'supply': ('short', 'supply', 'switch_node', 'capacitor', 'cap_via', 'thermal', 'esd'),
    'fast': ('short', 'pair_length', 'pair_skew', 'pair_apart', 'bus_spread', 'ref_void', 'return_via', 'plane_cut'),
    'quiet': ('short', 'parallel', 'detour'),
    'slow': ('open', 'short', 'detour'),
}
ROUTE = {'pair_width': None, 'pair_gap': None, 'supply_width': None, 'minutes': 10, 'laps': 80, 'widths': {}, 'pours': None}


# audio, references and a backlight's own line: in the quiet step, one by one; never in a bundle.  More in the config: "sensitive": ["NAME*"]
SENSITIVE = re.compile(r'(^|[/_])(AEC|HPA?|SPK|[LR]OUT|AOUT|MK\d|MIX|V?REF|I2S|PDM|PA_(IN|OUT|BYP)|LED_[AK]$|\w*_?COMP$|CODEC)', re.I)


class Flow:
    def __init__(self, path, config=None, say=print):
        self.source, self.say = str(path), say
        self.c = dict(config or {})
        self.opt = {**ROUTE, **self.c.get('route', {})}
        self.rules = {**RULES, **board_rules(self.source), **{k: v for k, v in self.opt.items() if k in RULES and v}}
        self.dir = tempfile.mkdtemp(prefix='flow-')
        self.at = os.path.join(self.dir, 'board.kicad_pcb')                     # an EasyEDA board is worked on as a KiCad copy
        if easyeda.is_easyeda(self.source):
            src = easyeda.Source(self.source)
            if src.missing:
                raise ValueError(f'no footprint in the file for {", ".join(src.missing)}: their pads cannot be seen')
            if src.blind:
                raise ValueError('the board has blind or buried vias; the router knows only vias through the whole board')
        with open(self.at, 'w', encoding='utf-8') as f:
            f.write(easyeda.board_text(self.source))
        project = os.path.splitext(self.source)[0] + '.kicad_pro'
        if os.path.exists(project):
            shutil.copy(project, os.path.join(self.dir, 'board.kicad_pro'))
        self.b, self.refilled, self.routing = Board(self.at), False, False
        empty = self.empty_zones()
        if empty:
            self.refill()
            empty = self.empty_zones()
            if empty:
                self.say('pours never filled, so left to themselves: ' + ', '.join(sorted(empty)) + '.  Fill them first: a plane is known by its copper')
        self.first = self.b
        self.c.setdefault('netlist', {f'{p.ref}.{p.num}': p.net for p in self.b.pads if p.num})
        self.c['rules'] = {**{k: self.rules[k] for k in ('clearance', 'via', 'drill', 'hole_gap')}, **self.c.get('rules', {})}
        c = Check(self.b, self.c)
        planes = Job(self.b, self.rules).planes
        poured = {n for (l, n), g in self.b.fills.items() if g} - set(planes) if self.opt['pours'] is None else set(self.opt['pours'])
        self.pours, self.planes = poured | empty - set(planes), planes

    def close(self):
        shutil.rmtree(self.dir, ignore_errors=True)

    # ---- the board on its way
    def take(self, save):
        """save(path) writes the next state of the board; it is read again from the file, as any other program would"""
        new = os.path.join(self.dir, 'next.kicad_pcb')
        save(new)
        os.replace(new, self.at)
        self.b = Board(self.at)

    def empty_zones(self):
        nets = {(kid(z, 'net_name') or ('', self.b._net(z)))[1] for z in kids(self.b.tree, 'zone') if not kid(z, 'keepout')}
        return {n for n in nets - {''} if not any(k[1] == n and g for k, g in self.b.fills.items())}

    def refill(self):
        """rebuild the pours with KiCad's own program, where it is installed: new tracks and vias cut into them"""
        tool = shutil.which('kicad-cli')
        if not tool or not kids(self.b.tree, 'zone'):
            return
        done = subprocess.run([tool, 'pcb', 'drc', '--refill-zones', '--save-board', '--format', 'json', '-o', os.path.join(self.dir, 'drc.json'), self.at],
                              capture_output=True, text=True, timeout=900)
        if done.returncode:
            self.say(f'  pours not rebuilt: {(done.stderr or done.stdout).strip()[-200:]}')
            return
        self.b, self.refilled = Board(self.at), True

    def open_nets(self, nets):
        c = Check(self.b, self.c)
        list(c.open())
        return [n for n in nets if c.pieces.get(n, 1) > 1]

    def classes(self):
        """{step: nets}, each net in one"""
        c = Check(self.b, self.c)
        left = {n for n in self.b.nets if len({(p.ref, p.num, p.x, p.y) for p in self.b.of(n)[2]}) > 1} - self.pours
        out = {}
        owners = c._owners()[0]
        # a converter's feedback is short and sits among its supply pins: laid first of all, or the wide copper shuts it in
        self.feedback = {n for r, o in owners.items() if o.role == 'feedback' for p in self.b.parts[r] for n in [p.net]
                         if n not in c.power | c.gnd and {q.ref for q in self.b.of(n)[2]} & {o.chip}}
        quiet = c.quiet | c.clock | {n for n in left if SENSITIVE.search(n)} | _match(left, self.c.get('sensitive', ()))
        for step, nets in (('supply', c.power | set(self.planes) | c.gnd | self.feedback), ('fast', c.fast), ('quiet', quiet)):
            out[step] = nets & left
            left -= out[step]
        # a converter's switch node and the net behind its diode carry the full current, whatever they are called
        sw = {p.net for r, o in owners.items() if o.role == 'inductor' for p in self.b.parts[r]} & left
        out['supply'] |= sw
        out['slow'] = left - sw
        for k in ('fast', 'quiet'):
            out[k] -= sw
        return out

    # ---- routing
    def width_for(self, net):
        """as wide as its current needs: no more than 20 K, and half of the allowed loss on the straight way"""
        named = {n: w for n, w in self.opt['widths'].items()}
        if net in named:
            return named[net]
        need, lim = [self.opt['supply_width'] or max(0.3, self.rules['width'])], Check(self.b, self.c).lim
        for s in self.c.get('supplies', ()):
            if s['net'] != net or not s.get('amps'):
                continue
            ends = [[p for p in self.b.of(net)[2] if p.ref in str(e)] for e in (s['from'], s['to'])]
            if all(ends):
                way = min(math.dist((p.x, p.y), (q.x, q.y)) for p in ends[0] for q in ends[1])
                copper = self.b.copper[self.b.layers[0]]
                need.append(2 * s['amps'] * way * RHO * 1.16 / copper / (s.get('max_drop_mv', lim['max_drop_mv']) / 1e3))
                w = 0.1
                while ampacity(w, copper, True, lim['rise_k']) < s['amps'] and w < 3:
                    w += 0.05
                need.append(w)
        return round(min(max(need), 2.0), 2)

    def job(self, nets, groups=None, widths=(), again=(), laps=None):
        """the grid router on these nets only; the others are in the way, and stay"""
        job = Job(self.b, self.rules, [glob.escape(n) for n in self.b.nets if n not in nets], [glob.escape(n) for n in again], widths)
        with contextlib.redirect_stdout(io.StringIO()):
            job.run(laps or (self.opt['laps'] if groups is not None else 12), groups, self.opt['minutes'], lambda s: None)
        self.take(job.save)
        return job

    def side_by_side(self, groups, width, gap):
        began = {t.net for t in self.first.tracks} | {v.net for v in self.first.vias}
        part = [g for g in groups if set(g) & began]
        if part:                                                                # bundle.py would take their old copper off
            nets = [n for g in part for n in g]
            self.job(nets, part, [(glob.escape(n), width) for n in nets])
        groups = [g for g in groups if not set(g) & began]
        if groups:
            self._both_sides(groups, width, gap)

    def _both_sides(self, groups, width, gap):
        """the two-layer router of bundle.py: keeps off fast, clock and quiet lines and off gaps in the plane"""
        r = self.rules
        opt = {**bundle.OPTIONS, 'width': width, 'clearance': gap, 'via': r['via'], 'drill': r['drill'], 'hole_to_hole': r['hole_gap']}
        lines = []
        out = os.path.join(self.dir, 'next.kicad_pcb')
        if bundle.run(self.at, out, opt, only=groups, say=lines.append):
            self.take(lambda p: None)
        for s in lines:
            if s.startswith('left as they are'):
                self.say('  ' + s)

    def route_supply(self, nets):
        first = self.open_nets(self.feedback)
        if first:
            self.say('  feedback first: ' + ' '.join(first))
            self.job(first)
        todo = self.open_nets(nets)
        if todo:
            widths = [(glob.escape(n), self.width_for(n)) for n in todo if n not in self.planes]
            self.say('  ' + ', '.join(f'{n} {w} mm' for n, w in zip([n for n in todo if n not in self.planes], [w for _, w in widths])))
            self.job(todo, widths=widths)
        self.refill()
        self.repair('supply', 'ground', 'thermal')

    def repair(self, *what):
        fix = Fixer(self.b, self.c)
        for s in fix.run(what):
            self.say('  ' + s)
        if fix.tracks or fix.vias or fix.gone:
            self.take(fix.save)

    def route_fast(self, nets):
        self.with_room(nets, self._lay_fast)
        self.repair('length', 'return')

    def route_quiet(self, nets):
        self.with_room(nets, self._lay_quiet)

    def with_room(self, nets, lay):
        """lay the nets; what finds no way gets another chance without the ground vias, which came first and find
        another place more easily than a line does"""
        if not self.open_nets(nets):
            return
        lay(nets)
        shut = self.open_nets(nets)
        if shut and self.planes:
            self.say('  once more with the ground vias laid after them, for ' + ' '.join(shut))
            old = {(round(v.x, 3), round(v.y, 3)) for v in self.first.vias}
            kept = {t.line.wkt for t in self.first.tracks}
            gone = [v for v in self.b.vias if v.net in self.planes and (round(v.x, 3), round(v.y, 3)) not in old] + \
                [t for t in self.b.tracks if t.net in self.planes and t.line.wkt not in kept]
            self.take(lambda p: self.b.save(p, remove=gone))
            lay(nets)
            self.job(self.open_nets(self.planes))
            self.refill()
            self.repair('ground', 'thermal', 'return')

    def _lay_fast(self, nets):
        todo, c = set(self.open_nets(nets)), Check(self.b, self.c)
        pr = [list(p) for p in c.pairs if todo & set(p)]
        w = self.opt['pair_width'] or self.rules['min_width']
        if pr:
            self.side_by_side(pr, w, max(self.opt['pair_gap'] or 0, self.rules['clearance']))
        rest = todo - {n for p in pr for n in p}
        if rest:
            self.side_by_side([[n] for n in sorted(rest)], self.rules['min_width'], self.rules['clearance'])

    def _lay_quiet(self, nets):
        todo = set(self.open_nets(nets))
        clock = Check(self.b, self.c).clock
        for part in (todo - clock, todo & clock):
            both = [list(p) for p in pairs(part)]
            one = [[n] for n in sorted(part - {n for p in both for n in p})]
            if both or one:
                self.side_by_side(both + one, self.rules['min_width'], self.rules['clearance'])
        todo = self.open_nets(nets)
        if todo:                                                                # no way on the two outer layers
            self.job(todo, [], laps=20)
            self.once_more(nets, [], 'quiet')

    def route_slow(self, nets):
        todo = self.open_nets(nets)
        if not todo:
            return
        c = Check(self.b, self.c)
        opt = {**bundle.OPTIONS, 'min_mm': 8.0}
        groups = [g for g in ([n for n in g if n in todo] for g in bundle.groups(c, opt)) if len(g) > 1]
        for g in groups:
            self.say('  together: ' + ' '.join(g))
        self.job(todo, groups)
        self.once_more(set(nets) | self.quiet, groups, 'quiet and slow')         # room is short: the quiet lines may move too, all at once
        rest = self.open_nets(self.planes)
        if rest:                                                                # a ground pad that later lines cut off
            self.job(rest)

    def once_more(self, nets, groups, what):
        """where nets are still open, all of these that this run laid are taken off and negotiated together; kept if fewer are open then"""
        nets = sorted(nets)
        todo = self.open_nets(nets)
        if not todo:
            return
        mine = sorted(set(nets) - {t.net for t in self.first.tracks} - {v.net for v in self.first.vias})
        self.say(f'  {len(todo)} left open, once more with the {what} lines of this run free to move: ' + ' '.join(todo))
        before = os.path.join(self.dir, 'before.kicad_pcb')
        shutil.copy(self.at, before)
        self.job(sorted({*mine, *todo}), groups, again=mine)
        now = self.open_nets(nets)
        self.say(f'  {len(now)} open after it' + ('' if len(now) < len(todo) else ', no better: as it was'))
        if len(now) >= len(todo):
            self.take(lambda p: shutil.copy(before, p))

    # ---- the steps
    def near(self):
        """new copper closer to something than the rules allow, over the whole run"""
        job = Job(self.first, self.rules)
        was = collections.Counter((t.net, t.layer, round(t.width, 3), t.line.wkt) for t in self.first.tracks)
        old = collections.Counter((v.net, round(v.x, 3), round(v.y, 3)) for v in self.first.vias)
        job.tracks, job.vias, job.new_tracks, job.new_vias = [], [], [], []
        for t in self.b.tracks:
            k = t.net, t.layer, round(t.width, 3), t.line.wkt
            if was[k]:
                was[k] -= 1
                job.tracks.append(t)
            else:
                job.new_tracks.append((t.net, t.layer, t.width, list(t.line.coords)))
        for v in self.b.vias:
            k = v.net, round(v.x, 3), round(v.y, 3)
            if old[k]:
                old[k] -= 1
                job.vias.append(v)
            else:
                job.new_vias.append((v.net, v.x, v.y, v.size, v.drill))
        return job.near()

    def judge(self, step, nets=()):
        """what is wrong after a step: [text]"""
        c = Check(self.b, self.c)
        left, ok, stale = c.run(None if step == 'final' else [k for k in CHECKS[step] if k not in self.c.get('off', ())])
        later = self.pours if self.routing and not self.refilled else ()        # joined when the pours are rebuilt, perhaps
        bad = [f'{f.text}   [{f.check} {f.key}]' for f in left if not (f.check == 'open' and f.key in later)]
        if step in ('supply', 'fast', 'quiet'):
            bad += [f'{n} is not joined' for n in self.open_nets(nets)]
        if step in ('supply', 'final') and 'supplies' not in self.c:
            bad.append('no "supplies" in the config: nobody can say whether their loss is within the limit ([] if there is none to judge)')
        if step == 'final':
            bad += [f'{a} is {d} mm from {z or "copper without a net"} on {l} at {x}, {y}' for a, z, l, d, x, y in self.near()]
            bad += [f'accept "{k}" no longer occurs, take it off the list' for k in stale]
        for kind, name, text in c.table:
            if step != 'final' or kind in ('pair', 'supply', 'core'):
                self.say(f'  {kind:7} {name}  {text}')
        for f, why in ok:
            self.say(f'  accepted: {f.text}: {why}')
        if step == 'owner':
            self.say(f'  {len(c.owned) + len(c.part_owned) + len(c.groups)} parts have an owner')
            for f in c.owner_hints:
                self.say(f'  ~ {f.text}')
            for r, why in sorted(c.owner_unknown.items()):
                self.say(f'  ? {r}: {why}')
            for q in c.questions():
                self.say(f'  ? {q}')
            if c.owner_unknown:
                self.say(f'  {len(c.owner_unknown)} parts without a known owner were not checked: state them in "owners"')
        self.unknown = getattr(self, 'unknown', 0) or len(c.owner_unknown)
        for s in c.skipped:
            self.say(f'  not checked: {s}')
        return bad

    def report(self, step, bad):
        for s in bad:
            self.say(f'! {s}')
        self.say(f'  {step}: ' + (f'NOT PASSED, {len(bad)} findings' if bad else 'passed'))
        return bad

    def bring_core(self):
        """parts and copper of the older board, in their place and locked; from here on they count as what was there first"""
        block = Core(self.b, self.c)
        got = []
        self.take(lambda p: got.extend(block.carry(p, move=not easyeda.is_easyeda(self.source))))
        moved, tracks, vias = got
        x, y, turn = block.at
        self.say(f'  {len(block.parts)} parts of {os.path.basename(self.c["core"]["board"])} stay together, moved by {x:g}, {y:g} mm and turned {turn:g}; '
                 f'{tracks} tracks and {vias} vias brought over' + (f'; put in place: {" ".join(moved)}' if moved else ''))
        self.refill()
        self.first = self.b

    def run(self, route=True, keep_going=False, until='final'):
        """{step: [what is wrong]} of the steps that were done"""
        out, self.routing = {}, route
        if self.c.get('core'):
            self.say('== 0 core')
            if route:
                self.bring_core()
            out['core'] = self.report('core', self.judge('core'))
            if out['core'] and not keep_going:
                return out
        classes = self.classes()
        self.quiet = set(classes.get('quiet', ()))
        for step in STEPS[:STEPS.index(until) + 1]:
            self.say(f'== {STEPS.index(step) + 1} {step}')
            nets = sorted(classes.get(step, ()))
            if route and nets:
                getattr(self, 'route_' + step)(nets)
                self.refill()
            out[step] = self.report(step, self.judge(step, nets))
            if out[step] and not keep_going:
                break
        if self.b.fills and not self.refilled and route:
            self.say('the pours were not rebuilt (kicad-cli is not installed, or refused): what was said about them is provisional')
        return out

    def save(self, path):
        text = self.b.text
        if easyeda.is_easyeda(path) != easyeda.is_easyeda(self.source):
            raise ValueError('the output must be the same kind of file as the board')
        if easyeda.is_easyeda(path):
            return easyeda.write_back(self.source, text, path)
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text)


def first_config(path):
    """template() of si_pi, with the route rules and a "?" for every part whose owner is not known"""
    b = Board(path)
    c = Check(b)
    list(c.cap_owner()), list(c.owner())
    rules = {**RULES, **board_rules(path)}
    return {**template(b), 'owners': {r: '?' for r in sorted(c.owner_unknown)}, 'switches': {},
            'route': {**{k: rules[k] for k in RULES}, 'pair_width': rules['min_width'], 'pair_gap': rules['clearance'], 'minutes': ROUTE['minutes'], 'widths': {}}}


def main(argv=None):
    a = argparse.ArgumentParser(prog='pcb_fast_route.flow', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('do', choices=('init', 'run', 'check'))
    a.add_argument('board')
    a.add_argument('config', nargs='?')
    a.add_argument('-o', '--out')
    a.add_argument('--until', choices=STEPS, default='final', help='stop after this step')
    a.add_argument('--keep-going', action='store_true', help='do the later steps too when one does not pass; the exit code stays 1')
    a = a.parse_args(argv)
    if a.do == 'init':
        print(json.dumps(first_config(a.board), indent=1, ensure_ascii=False))
        return 0
    if a.do == 'run' and not a.out:
        raise SystemExit('run needs -o')
    if not a.config:
        raise SystemExit('needs the config: python -m pcb_fast_route.flow init board > rules.json, then correct it')
    with open(a.config, encoding='utf-8') as f:
        config = located(json.load(f), a.config)
    flow = Flow(a.board, config)
    try:
        out = flow.run(a.do == 'run', a.keep_going, a.until)
        bad = [s for s in out if out[s]]
        if a.do == 'run':
            if bad and os.path.realpath(a.out) == os.path.realpath(a.board):
                print('not passed: the board is left as it was')
            else:
                flow.save(a.out)
                print(f'{a.out}: written' + (', as far as it came' if bad else ''))
                if easyeda.is_easyeda(a.out):
                    print('open it in EasyEDA Pro, rebuild the pours and run the DRC there')
        if flow.unknown:
            print(f'{flow.unknown} parts have no known owner; they were listed, not checked')
        todo = [s for s in STEPS if s not in out]
        print('NOT PASSED: ' + ', '.join(bad) + (f'; not done: {", ".join(todo)}' if todo else '') if bad else
              'passed: ' + ', '.join(out) + (f'; not done: {", ".join(todo)}' if todo else ''))
        return int(bool(bad))
    finally:
        flow.close()


if __name__ == '__main__':
    sys.exit(main())
