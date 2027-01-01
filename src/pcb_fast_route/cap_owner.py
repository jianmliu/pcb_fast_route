"""Which chip does a capacitor belong to?

On a rail that feeds many chips the netlist does not say it: every capacitor of 3V3 is on the same two nets.  Going by
the nearest chip only repeats the placement's own mistake, so the position is never used here.  In this order:

  1. what you state: {"C12": "U3.7", "C13": "U3"} (a chip, or one pin of it; None = belongs to no chip, on purpose);
     on a KiCad board, the footprint field "Owner"
  2. the name: C_PA_10U on a net of U_PA; all words of the chip's name must be in the capacitor's, the longest wins,
     a chip before its coil or its connector
  3. the only chip on the capacitor's net

What is left is reported as unknown, not guessed.  The other small parts: owner.py.
"""
import collections
import re

Owner = collections.namedtuple('Owner', 'chip pin why')     # pin None: any pin of the chip on the capacitor's net
GROUND = re.compile(r'(^|[/_])(A|D|P|E|C)?(GND|VSS)(A|D|P)?\d*$', re.I)
CAP = re.compile(r'C(\d|_|$)')
CHIP = re.compile(r'(U|IC)(\d|_|$)')
HOST = re.compile(r'(U|IC|J|MK|Y|L|Q)(\d|_|$)')             # what a capacitor may be named after


def _words(ref):
    return [w for w in re.split(r'[_\-]', ref)[1:] if w]


def named(part, others):
    """the one of `others` that a part's name speaks of (R_PA_IN: U_PA), None if none or several do equally"""
    words = collections.Counter(_words(part))
    got = sorted(((len(_words(r)), bool(CHIP.match(r)), r) for r in others if HOST.match(r) and _words(r)
                  and not collections.Counter(_words(r)) - words), reverse=True)
    return got[0][2] if got and (len(got) == 1 or got[0][:2] > got[1][:2]) else None


def owners(nets, grounds, stated=None):
    """nets: {net: [(ref, pin), ...]} -> ({capacitor: Owner}, [capacitors on a rail whose chip is unknown])."""
    stated, grounds = stated or {}, set(grounds)
    at = collections.defaultdict(dict)
    for n, mem in nets.items():
        for r, p in mem:
            at[r][str(p)] = n
    found, unknown = {}, []
    for c in sorted(set(r for r in at if CAP.match(r)) | set(stated)):
        if c not in at:
            raise ValueError(f'{c}: stated in the capacitor list, not on the board')
        live = {n for n in at[c].values() if n not in grounds}
        if c in stated:
            if stated[c] is None:
                continue
            chip, _, pin = str(stated[c]).partition('.')
            if chip not in at or (pin and pin not in at[chip]):
                raise ValueError(f'{c}: its owner {stated[c]} is not on the board')
            if not live & ({at[chip][pin]} if pin else set(at[chip].values())):
                raise ValueError(f'{c}: shares no net with its owner {stated[c]}')
            found[c] = Owner(chip, pin or None, 'stated')
            continue
        if len(at[c]) != 2 or len(live) != 1 or not set(at[c].values()) & grounds:
            continue                                         # a coupling capacitor: it decouples nothing
        on = {r for r, _ in nets[next(iter(live))]} - {c}
        chips = sorted(r for r in on if CHIP.match(r))
        host = named(c, on)
        if host:
            found[c] = Owner(host, None, 'name')
        elif len(chips) == 1:
            found[c] = Owner(chips[0], None, 'only chip on the net')
        elif chips:
            unknown.append(c)
    return found, unknown


def spots(nets, cap, owner, grounds=()):
    """The owner's (ref, pin) this capacitor should stand at: the stated pin, or all its pins on the capacitor's net(s)."""
    if owner.pin:
        return [(owner.chip, owner.pin)]
    mine = {n for n, m in nets.items() if any(r == cap for r, _ in m)}
    shared = [(len(nets[n]), n) for n in mine if n not in grounds and any(r == owner.chip for r, _ in nets[n])]
    return [m for m in nets[min(shared)[1]] if m[0] == owner.chip] if shared else []
