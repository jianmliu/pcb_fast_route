"""Which part does each small part belong to?  The step before any routing: a part that stands at the wrong one costs
long tracks that no router can take back.

    python -m pcb_fast_route.owner board.kicad_pcb [si_pi.json]         a table, and what it could not tell

Capacitors: cap_owner.py.  Here: resistors (series, pull, feedback), inductors, ferrites, crystals, diodes, ESD parts,
light and key drivers, and switches between two hosts.  As there, the position is never used.  In this order:

  1. what you state: "owners" in the si_pi config ({"R12": "U3.7", "R13": null}; null = belongs to nobody, on purpose),
     or the footprint field "Owner" in KiCad
  2. the role that the circuit gives the part:
       feedback   on a chip's feedback pin                            that pin
       inductor   on the switch node of one chip                      that pin
       crystal    on the lines of one chip                            that chip
       esd        on the lines of one connector                       that connector
       series     between two signal nets                             the end that drives, from the pin types of the
                                                                      schematic; or the only side that has a chip
       pull       from a signal to a supply or ground                 the only chip on the signal
       matrix     a diode at a key                                    the key
  3. the name, as for capacitors: R_PA_IN on a net of U_PA
  4. the only chip on its nets

Evidence of the kinds "only ... on the net" says what a part is joined to, not that it was meant for it (`weak`): when such a
part stands far away it is shown, but does not fail the check.

  lights     a chip most of whose lines go to lights or keys: it stands beside them
  switch     a chip that joins two hosts to one connector: it stands on the way, not behind either

What is left is reported with the reason, not guessed.
"""
import argparse
import collections
import json
import re
import sys

try:
    from . import cap_owner
except ImportError:                                         # run as a script
    import cap_owner

Owner = collections.namedtuple('Owner', 'chip pin why role')
Group = collections.namedtuple('Group', 'role ends')        # lights: [(ref, pin)]; switch: ([hosts], [connectors])

ESD = re.compile(r'(TVS|\bESD|USBLC|SMF\d|PRTR|RCLAMP|TPD\d)', re.I)
SWITCH = re.compile(r'(HD3SS|TS3(USB|L|DV)|TS5A|FSUSB|FSA\d|PI3(USB|PCIE|WVR|DBS)|TMUX|CBTL|74\w*3157|74\w*CB3Q?\d|74\w*405[1-3]|NX3|'
                    r'(analog|bus|signal|usb|mipi|dsi) (switch|mux)|multiplexer|\bmux\b)', re.I)
LIGHT = re.compile(r'(\bLED\b|WS28\d\d|SK68\d\d)', re.I)
FEEDBACK = re.compile(r'((^|[_/])V?FB\d*$|FEEDBACK)', re.I)
PREFIX = re.compile(r'[A-Za-z]+')
CHIPS, PLUGS, KEYS, LIGHTS = {'U', 'IC'}, {'J', 'P', 'CN', 'CON', 'USB', 'FPC', 'HDMI', 'CARD', 'SD'}, {'SW', 'K', 'KEY', 'KB', 'S', 'BTN'}, {'LED', 'DS'}
MICS = {'MK', 'MIC'}
SMALL = {'R', 'RN', 'L', 'FB', 'Y', 'X', 'D', 'TV', 'TVS', 'ESD', 'Q', 'F', 'C'}
DRIVES = {'output': 2, 'tri_state': 2, 'open_collector': 2, 'open_emitter': 2, 'power_out': 2, 'bidirectional': 1, 'input': 0}
# how far from its owner, mm, pad edge to pad edge (own working values; the datasheet wins)
LIMITS = {'feedback': 5.0, 'inductor': 5.0, 'crystal': 5.0, 'esd': 6.0, 'series': 8.0, 'matrix': 8.0, 'diode': 8.0, 'transistor': 15.0,
          'pull': 20.0, 'lamp': 40.0, 'lights': 10.0, 'switch': 10.0}


def weak(own):
    return own.why.startswith('only ')


class Parts:
    """the netlist, seen from the small parts.  nets: {net: [(ref, pin)]}; values: {ref: text}; pins: {(ref, pin): (type, name)}"""

    def __init__(self, nets, grounds, power, values=None, pins=None):
        self.nets, self.rails = {n: m for n, m in nets.items() if n}, set(grounds) | set(power)
        self.grounds, self.values, self.pins = set(grounds), values or {}, pins or {}
        self.at = collections.defaultdict(dict)
        for n, m in self.nets.items():
            for r, p in m:
                self.at[r][str(p)] = n

    def kind(self, ref):
        k = (PREFIX.match(ref) or [''])[0].upper()
        if ref in self.at and len(self.at[ref]) <= 8 and (k in ('TV', 'TVS', 'ESD') or k in ('U', 'IC', 'D') and ESD.search(self.values.get(ref, ''))):
            return 'ESD'
        if k == 'D' and LIGHT.search(self.values.get(ref, '')):
            return 'LED'
        if k == 'X' and len(self.at.get(ref, ())) > 4:
            return 'J'
        return k

    def signals(self, ref):
        return sorted(set(self.at[ref].values()) - self.rails)

    def on(self, net, kinds, but=()):
        """[(ref, pin)] of the parts of these kinds on a net"""
        return [(r, str(p)) for r, p in self.nets[net] if r not in but and self.kind(r) in kinds]

    def one(self, net, kinds, but=()):
        """the only such part on a net as (ref, pin or None), else None"""
        got = self.on(net, kinds, but)
        return (got[0][0], got[0][1] if len(got) == 1 else None) if len({r for r, _ in got}) == 1 else None

    # ---- the roles
    def role(self, ref):
        """(role, (owner, pin) or None, why it is known or not)"""
        k, sig, me = self.kind(ref), self.signals(ref), (ref,)
        nets = sorted(set(self.at[ref].values()) - self.grounds)
        if k == 'ESD':
            return ('esd', *self._most(nets if not sig else sig, PLUGS, me, 'connector'))
        if k in ('Y', 'X'):
            return ('crystal', *self._most(sig, CHIPS, me, 'chip'))
        for n in sig:
            if k in ('R', 'C'):
                fb = [(r, p) for r, p in self.on(n, CHIPS, me) if FEEDBACK.search(n) or FEEDBACK.search(self.pins.get((r, p), ('', ''))[1])]
                if len(fb) == 1:
                    return 'feedback', fb[0], 'feedback net'
        if k == 'L':
            ends = {self.one(n, CHIPS, me) for n in sig} - {None}
            if len({r for r, _ in ends}) == 1:
                return 'inductor', (min(ends)[0], min(ends)[1] if len(ends) == 1 else None), 'switch node'
            return ('inductor', *(self._behind(nets, me) if not ends else (None, 'switch nodes of several chips')))
        if k == 'D':
            for n in sorted(sig, key=lambda n: len(self.nets[n])):
                key = self.one(n, KEYS, me)
                if key:
                    return 'matrix', key, 'key on the net'
            for n in sig:
                if self.on(n, {'L'}, me) and self.one(n, CHIPS, me):
                    return 'diode', self.one(n, CHIPS, me), 'switch node'
        if k == 'R':
            lamp = {self.one(n, LIGHTS, me) for n in sig} - {None}
            if len(lamp) == 1:
                return 'lamp', min(lamp), 'light on the net'
        role = {'D': 'diode', 'Q': 'transistor'}.get(k, 'series')
        if not sig:
            return (role, *self._behind(nets, me))
        if len(sig) == 1:
            n, role = sig[0], 'pull' if role == 'series' else role
            chips = {r for r, _ in self.on(n, CHIPS, me)}
            if len(chips) > 1:
                return role, None, f'{n} has {len(chips)} chips'
            for kinds, what in ((CHIPS, 'only chip on the net'), (PLUGS, 'only connector on the net'), ({'Q', 'LED', 'D', *KEYS, *MICS}, 'only active part on the net')):
                got = self.one(n, kinds, me)
                if got:
                    return role, got, what
            return role, None, f'nothing but passive parts on {n}'
        return (role, *self._driver(sig, me))

    def _most(self, nets, kinds, me, what):
        n = collections.Counter(r for net in nets for r in {r for r, _ in self.on(net, kinds, me)}).most_common(2)
        if not n:
            return None, f'no {what} on its nets'
        if len(n) > 1 and n[0][1] == n[1][1]:
            return None, f'{n[0][0]} and {n[1][0]} share as many nets with it'
        return (n[0][0], None), f'{what} on {n[0][1]} of its nets'

    def _behind(self, nets, me):
        """between two rails: the chip that is alone on one of them"""
        alone = [self.one(n, CHIPS, me) for n in nets]
        got = [a for a in alone if a]
        if len({a[0] for a in got}) == 1:
            return (got[0][0], got[0][1] if len(got) == 1 else None), 'only chip behind it'
        return None, 'several chips on both rails' if not got else 'one chip on each side'

    def _driver(self, sig, me):
        mic = {self.one(n, MICS, me) for n in sig} - {None}
        if len(mic) == 1:
            return min(mic), 'microphone drives the line'
        sides = {n: {r for r, _ in self.on(n, CHIPS, me)} for n in sig}
        have = {n: c for n, c in sides.items() if c}
        every = set().union(*have.values()) if have else set()
        if not every:
            return None, 'no chip on either side'
        if len(every) == 1:
            n = min(have, key=lambda n: len(self.nets[n]))
            return self.one(n, CHIPS, me), 'only chip on its nets'
        level = {}
        for n in sig:
            for r, p in self.on(n, CHIPS, me):
                t = self.pins.get((r, p), ('', ''))[0]
                level.setdefault(DRIVES.get(t), []).append((r, p))
        if len(level.get(2, ())) == 1:
            return level[2][0], 'drives the line'
        if None not in level and 2 not in level and len(level.get(1, ())) == 1:
            return level[1][0], 'drives the line'
        return None, 'chips on both sides, the pin types do not say which one drives' if len(have) > 1 else f'{len(every)} chips on one side'

    # ---- chips that belong between or beside others
    def _beyond(self, net, me):
        """parts on a net, and on the other side of a series part on it"""
        out = []
        for r, p in self.nets[net]:
            if r == me:
                continue
            out.append((r, str(p)))
            if self.kind(r) in ('R', 'D', 'C') and len(self.at[r]) == 2:
                far = [n for n in self.at[r].values() if n != net and n not in self.rails]
                out += [(q, str(s)) for n in far for q, s in self.nets[n] if q not in (me, r)]
        return out

    def lights(self, ref):
        lines = [n for n in self.signals(ref) if len(self.nets[n]) > 1]
        ends = {n: [(r, p) for r, p in self._beyond(n, ref) if self.kind(r) in LIGHTS | KEYS] for n in lines}
        n = sum(map(bool, ends.values()))
        return sorted({e for v in ends.values() for e in v}) if n >= 3 and n >= len(lines) / 2 else []

    def between(self, ref):
        """([hosts], [connectors]) that a switch joins, each with two of its lines or more"""
        n = collections.Counter(r for net in self.signals(ref) for r in {r for r, _ in self._beyond(net, ref)})
        return tuple(sorted(r for r, k in n.items() if k > 1 and self.kind(r) in kinds and not SWITCH.search(self.values.get(r, '')))
                     for kinds in (CHIPS | {'CM'}, PLUGS))


def owners(nets, grounds, power, stated=None, values=None, pins=None, switches=None):
    """-> ({part: Owner}, {chip: Group}, {part: why it is unknown}).  Capacitors that decouple or filter are in cap_owner.owners();
    those between two signal nets are here.  switches: {chip: [[hosts], [connectors]]}, stated ends of a switch (None: not a switch)."""
    p, stated, switches = Parts(nets, grounds, power, values, pins), stated or {}, switches or {}
    found, groups, unknown = {}, {}, {}
    for r in set(stated) - set(p.at):
        raise ValueError(f'{r}: has an owner stated, but is not on the board')
    for r in sorted(p.at):
        k = p.kind(r)
        if k in CHIPS:
            if r in switches or SWITCH.search(p.values.get(r, '')):
                if r in switches and switches[r] is None:
                    continue
                hosts, plugs = switches.get(r) or p.between(r)
                if any(e not in p.at for e in (*hosts, *plugs)):
                    raise ValueError(f'{r}: an end stated for this switch is not on the board')
                if hosts and plugs:
                    groups[r] = Group('switch', (list(hosts), list(plugs)))
                else:
                    unknown[r] = 'a switch, but its hosts and its connector are not clear (state them in "switches")'
            elif p.lights(r):
                groups[r] = Group('lights', p.lights(r))
            continue
        if r not in stated and (k not in SMALL | {'ESD'} or k == 'C' and len(p.signals(r)) < 2 or len(set(p.at[r].values())) < 2):
            continue
        if k == 'C' and len(p.signals(r)) < 2:
            continue                                        # stated, too: cap_owner's
        role, own, why = p.role(r)
        if r in stated:
            if stated[r] is None:
                continue
            chip, _, pin = str(stated[r]).partition('.')
            if chip not in p.at or pin and pin not in p.at[chip]:
                raise ValueError(f'{r}: its owner {stated[r]} is not on the board')
            if not set(p.at[r].values()) - p.grounds & ({p.at[chip][pin]} if pin else set(p.at[chip].values())):
                raise ValueError(f'{r}: shares no net with its owner {stated[r]}')
            found[r] = Owner(chip, pin or None, 'stated', role)
            continue
        host = None if own and role in ('feedback', 'inductor', 'crystal', 'esd', 'matrix') else \
            cap_owner.named(r, {q for n in set(p.at[r].values()) - p.grounds for q, _ in p.nets[n]} - {r})
        if host:
            found[r] = Owner(host, None, 'name', role)
        elif own:
            found[r] = Owner(*own, why, role)
        else:
            unknown[r] = f'{role}: {why}'
    return found, groups, unknown


def main(argv=None):
    from .si_pi import Check
    a = argparse.ArgumentParser(prog='pcb_fast_route.owner', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('board')
    a.add_argument('config', nargs='?')
    a = a.parse_args(argv)
    c = Check(a.board, json.load(open(a.config, encoding='utf-8')) if a.config else {})
    far = [*c.cap_owner(), *c.owner()]
    hints = c.owner_hints
    for r, o in sorted({**c.owned, **c.part_owned}.items()):
        print(f'  {r:14} {getattr(o, "role", "capacitor"):10} {o.chip}{"." + o.pin if o.pin else ""}   ({o.why})')
    for r, g in sorted(c.groups.items()):
        print(f'  {r:14} {g.role:10} ' + (' '.join(sorted({e for e, _ in g.ends})) if g.role == 'lights' else ' '.join(g.ends[0]) + ' <-> ' + ' '.join(g.ends[1])))
    for f in hints:
        print(f'~ {f.text}')
    for f in far:
        print(f'! {f.text}')
    for r, why in sorted(c.owner_unknown.items()):
        print(f'? {r:14} {why}')
    print(f'{len(c.owned) + len(c.part_owned)} owners known, {len(far)} parts too far away, {len(hints)} more perhaps, {len(c.owner_unknown)} unknown: state those in "owners"')
    return int(bool(far))


if __name__ == '__main__':
    sys.exit(main())
