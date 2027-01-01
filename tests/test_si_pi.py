"""Checks, repairs and simulations on small boards drawn here."""
import json
import math
import shutil

import pytest

from pcb_fast_route import si_pi
from pcb_fast_route.kicad_board import Board
from pcb_fast_route.pdn import RHO, NetSheet, Open, ampacity
from pcb_fast_route.si_pi import Check
from pcb_fast_route.si_pi_fix import Fixer
from pcb_fast_route.sim import Cap, Path, Regulator, Step, droop, farads, line

NETS = ('GND', 'VCC', 'USB_DP', 'USB_DN', 'MIC')


class Draw:
    """a 40 x 30 mm board of four layers"""

    def __init__(self):
        self.body = []

    def part(self, ref, x, y, pads, value='', layer='F.Cu'):
        """pads: (number, dx, dy, w, h, net)"""
        p = ''.join(f'(pad "{n}" smd rect (at {u} {v}) (size {w} {h}) (layers "{layer}") (net "{net}"))' for n, u, v, w, h, net in pads)
        self.body.append(f'(footprint "x" (layer "{layer}") (at {x} {y}) (property "Reference" "{ref}") (property "Value" "{value}") {p})')
        return self

    def track(self, net, pts, w=0.2, layer='F.Cu'):
        for a, b in zip(pts, pts[1:]):
            self.body.append(f'(segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width {w}) (layer "{layer}") (net "{net}"))')
        return self

    def via(self, net, x, y):
        self.body.append(f'(via (at {x} {y}) (size 0.5) (drill 0.3) (layers "F.Cu" "B.Cu") (net "{net}"))')
        return self

    def plane(self, net, layer, x0, y0, x1, y1):
        c = f'(pts (xy {x0} {y0}) (xy {x1} {y0}) (xy {x1} {y1}) (xy {x0} {y1}))'
        self.body.append(f'(zone (net "{net}") (net_name "{net}") (layer "{layer}") (polygon {c}) (filled_polygon (layer "{layer}") {c}))')
        return self

    def save(self, path):
        lay = ' '.join(f'({i} "{n}" signal)' for i, n in ((0, 'F.Cu'), (4, 'In1.Cu'), (6, 'In2.Cu'), (2, 'B.Cu')))
        with open(path, 'w') as f:
            f.write(f'(kicad_pcb (version 20241229) (layers {lay})\n(gr_rect (start 0 0) (end 40 30) (layer "Edge.Cuts"))\n' + '\n'.join(self.body) + '\n)\n')
        return str(path)


def pads(*nets, pitch=1.0, size=0.5):
    return [(str(i + 1), 0, i * pitch, size, size, n) for i, n in enumerate(nets)]


def usb(d, plane=True, bend=0.0):
    d.part('J1', 5, 10, pads('USB_DP', 'USB_DN')).part('U1', 35, 10, pads('USB_DP', 'USB_DN'))
    d.track('USB_DP', [(5, 10), (35, 10)])
    d.track('USB_DN', [(5, 11), (20, 11)] + ([(20, 11 + bend)] if bend else []) + ([(21, 11 + bend), (21, 11)] if bend else []) + [(35, 11)])
    if plane:
        d.plane('GND', 'In1.Cu', 0.5, 0.5, 39.5, 29.5)
    return d


def checks(found):
    return sorted({f.check for f in found})


def test_a_clean_pair_passes(tmp_path):
    c = Check(usb(Draw()).save(tmp_path / 'a.kicad_pcb'))
    assert c.pairs == [('USB_DP', 'USB_DN')]
    assert c.run()[0] == []


def test_skew_is_found_and_repaired(tmp_path):
    p = usb(Draw(), bend=1.5).save(tmp_path / 'a.kicad_pcb')
    c = Check(p)
    skew = [f for f in c.run()[0] if f.check == 'pair_skew']
    assert len(skew) == 1 and skew[0].value == pytest.approx(3.0, abs=0.01)
    f = Fixer(p)
    f.run(['length'])
    f.save(tmp_path / 'b.kicad_pcb')
    b = Board(tmp_path / 'b.kicad_pcb')
    assert abs(b.graph('USB_DP').length('J1', 'U1') - b.graph('USB_DN').length('J1', 'U1')) < 0.1
    assert not list(Check(b).pair_skew())
    gap = min(t.line.distance(u.line) - (t.width + u.width) / 2 for t in b.of('USB_DP')[0] for u in b.of('USB_DN')[0])
    assert gap >= f.rules['clearance'] - 1e-6


@pytest.mark.parametrize('what', ['track', 'via', 'pad'])
def test_a_branch_stays_on_a_track_that_is_made_longer(tmp_path, what):
    d = usb(Draw(), bend=1.5)
    if what == 'pad':
        d.part('T1', 12, 10, [('1', 0, 0, 0.6, 0.6, 'USB_DP')])
    else:
        d.part('T1', 12, 7, [('1', 0, 0, 0.6, 0.6, 'USB_DP')], layer='F.Cu' if what == 'track' else 'B.Cu')
        if what == 'via':
            d.via('USB_DP', 12, 10)
        d.track('USB_DP', [(12, 10), (12, 7)], layer='F.Cu' if what == 'track' else 'B.Cu')
    p = d.save(tmp_path / 'a.kicad_pcb')
    before = Board(p).graph('USB_DP').length('J1', 'T1')
    f = Fixer(p)
    f.run(['length'])
    f.save(tmp_path / 'b.kicad_pcb')
    b = Board(tmp_path / 'b.kicad_pcb')
    assert before <= b.graph('USB_DP').length('J1', 'T1') < 20
    assert abs(b.graph('USB_DP').length('J1', 'U1') - b.graph('USB_DN').length('J1', 'U1')) < 0.1


def test_slot_in_the_plane(tmp_path):
    d = usb(Draw(), plane=False).plane('GND', 'In1.Cu', 0.5, 0.5, 15, 29.5).plane('GND', 'In1.Cu', 18, 0.5, 39.5, 29.5)
    got = [f for f in Check(d.save(tmp_path / 'a.kicad_pcb')).run()[0] if f.check == 'ref_void']
    assert len(got) == 2 and all(f.value == pytest.approx(3.0, abs=0.4) for f in got)


def layer_change(d):
    d.part('J1', 5, 10, pads('USB_DP', 'USB_DN')).part('U1', 35, 10, pads('USB_DP', 'USB_DN'), layer='B.Cu')
    for n, y in (('USB_DP', 10), ('USB_DN', 11)):
        d.track(n, [(5, y), (20, y)]).via(n, 20, y).track(n, [(20, y), (35, y)], layer='B.Cu')
    return d.plane('GND', 'In1.Cu', 0.5, 0.5, 39.5, 29.5).plane('GND', 'In2.Cu', 0.5, 0.5, 39.5, 29.5)


def test_return_via(tmp_path):
    p = layer_change(Draw()).save(tmp_path / 'a.kicad_pcb')
    assert len(list(Check(p).return_via())) == 2
    f = Fixer(p)
    f.run(['return'])
    assert len(f.vias) == 1                                     # one serves both legs
    f.save(tmp_path / 'b.kicad_pcb')
    assert not list(Check(str(tmp_path / 'b.kicad_pcb')).return_via())


def test_change_between_two_planes_needs_a_capacitor(tmp_path):
    d = usb(Draw(), plane=False).plane('GND', 'In1.Cu', 0.5, 0.5, 20, 29.5).plane('VCC', 'In1.Cu', 20.2, 0.5, 39.5, 29.5)
    assert checks(Check(d.save(tmp_path / 'a.kicad_pcb')).ref_void()) == ['plane_change']
    d.part('C1', 20, 12.5, [('1', -0.5, 0, 0.5, 0.5, 'GND'), ('2', 0.5, 0, 0.5, 0.5, 'VCC')], '100nF')
    assert not list(Check(d.save(tmp_path / 'b.kicad_pcb')).ref_void())


@pytest.mark.parametrize('cuts', [(20.1,), (15, 25), (20.0, 20.15)])
def test_change_of_plane_at_a_joint_of_the_track(tmp_path, cuts):
    d = Draw().part('J1', 5, 10, pads('USB_DP')).part('U1', 35, 10, pads('USB_DP')).track('USB_DP', [(x, 10) for x in (5, *cuts, 35)])
    d.plane('GND', 'In1.Cu', 0.5, 0.5, 20, 29.5).plane('VCC', 'In1.Cu', 20.2, 0.5, 39.5, 29.5)
    c = Check(d.save(tmp_path / 'a.kicad_pcb'), {'fast': ['USB_DP']})
    assert [f.check for f in c.ref_void()] == ['plane_change']


def test_quiet_beside_fast(tmp_path):
    d = usb(Draw()).track('MIC', [(8, 9.6), (30, 9.6)]).part('M1', 8, 9.6 - 3, [('1', 0, 0, 0.3, 0.3, 'MIC')])
    got = list(Check(d.save(tmp_path / 'a.kicad_pcb')).parallel())
    assert [f.key for f in got] == ['MIC USB_DP'] and got[0].value == pytest.approx(22, abs=0.5)


def supply_board(width):
    d = Draw().part('J1', 5, 15, [('1', 0, 0, 1, 1, 'VCC')]).part('U1', 35, 15, [('1', 0, 0, 1, 1, 'VCC'), ('2', 0, 2, 1, 1, 'GND'), ('3', 0, 4, 1, 1, 'GND')])
    return d.track('VCC', [(5, 15), (35, 15)], w=width)


def test_resistance_against_the_formula(tmp_path):
    b = Board(supply_board(0.4).save(tmp_path / 'a.kicad_pcb'))
    way = NetSheet(b, 'VCC', celsius=20).between('J1', 'U1')
    assert way.ohm == pytest.approx(RHO * 29 / (0.4 * 0.035), rel=0.04)
    (_, amps), = way.track_amps(2.0)
    assert amps == pytest.approx(2.0, rel=0.02)
    assert ampacity(1.0, 0.035, True, 10) == pytest.approx(2.4, abs=0.2)        # IPC-2221: 1 mm of 35 um carries about 2.4 A
    with pytest.raises(Open):
        NetSheet(b, 'GND').between('J1', 'U1')


def test_via_joins_layers(tmp_path):
    d = Draw().part('J1', 5, 15, [('1', 0, 0, 1, 1, 'VCC')]).part('U1', 35, 15, [('1', 0, 0, 1, 1, 'VCC')], layer='B.Cu')
    d.track('VCC', [(5, 15), (20, 15)], 0.5).via('VCC', 20, 15).track('VCC', [(20, 15), (35, 15)], 0.5, 'B.Cu')
    way = NetSheet(Board(d.save(tmp_path / 'a.kicad_pcb')), 'VCC').between('J1', 'U1')
    assert way.via_amps(1.5)[0][1] == pytest.approx(1.5, rel=0.01)
    assert way.ohm == pytest.approx(RHO * 1.156 * 29 / (0.5 * 0.035), rel=0.06)


def test_plated_pad_joins_layers(tmp_path):
    d = Draw().part('J1', 5, 15, [('1', 0, 0, 1, 1, 'VCC')]).part('U1', 35, 15, [('1', 0, 0, 1, 1, 'VCC')], layer='B.Cu')
    d.track('VCC', [(5, 15), (20, 15)], 0.5).track('VCC', [(20, 15), (35, 15)], 0.5, 'B.Cu')
    hole = '(footprint "x" (layer "F.Cu") (at 20 15) (property "Reference" "H1") (pad "1" %s circle (at 0 0) (size 1.6 1.6) (drill 0.8) (layers "*.Cu") (net "VCC")))'
    d.body.append(hole % 'thru_hole')
    way = NetSheet(Board(d.save(tmp_path / 'a.kicad_pcb')), 'VCC').between('J1', 'U1')
    assert way.via_amps(1.5)[0][1] == pytest.approx(1.5, rel=0.01)
    d.body[-1] = hole % 'np_thru_hole'
    with pytest.raises(Open):
        NetSheet(Board(d.save(tmp_path / 'b.kicad_pcb')), 'VCC').between('J1', 'U1')


def test_thin_supply_is_found_and_widened(tmp_path):
    cfg = {'supplies': [{'net': 'VCC', 'from': 'J1', 'to': 'U1', 'amps': 1.0}], 'off': ['capacitor', 'open']}
    p = supply_board(0.15).save(tmp_path / 'a.kicad_pcb')
    assert checks(Check(p, cfg).run()[0]) == ['ampacity', 'supply']
    f = Fixer(p, cfg)
    f.run(['supply'])
    f.save(tmp_path / 'b.kicad_pcb')
    b = Board(tmp_path / 'b.kicad_pcb')
    assert not Check(b, cfg).run()[0]
    assert NetSheet(b, 'VCC').between('J1', 'U1').ohm < 0.02


def test_two_supply_ways_do_not_share_a_hole(tmp_path):
    """the second way must keep its vias off those that were laid for the first one"""
    d = Draw().part('J1', 5, 15, [('1', 0, 0, 1, 1, 'VCC')])
    for ref, y in ('U1', 14), ('U2', 16):
        d.part(ref, 35, y, [('1', 0, 0, 1, 1, 'VCC')], layer='B.Cu')
    d.track('VCC', [(5, 15), (20, 15)], 0.15).via('VCC', 20, 15)
    d.track('VCC', [(20, 15), (34, 15), (35, 14)], 0.15, 'B.Cu').track('VCC', [(34, 15), (35, 16)], 0.15, 'B.Cu')
    cfg = {'supplies': [{'net': 'VCC', 'from': 'J1', 'to': u, 'amps': 1.0} for u in ('U1', 'U2')], 'off': ['capacitor']}
    f = Fixer(d.save(tmp_path / 'a.kicad_pcb'), cfg)
    f.run(['supply'])
    f.save(tmp_path / 'b.kicad_pcb')
    vias = Board(tmp_path / 'b.kicad_pcb').vias
    assert len(vias) >= 3
    gaps = [math.hypot(a.x - b.x, a.y - b.y) - (a.drill + b.drill) / 2 for i, a in enumerate(vias) for b in vias[:i]]
    assert min(gaps) >= f.rules['hole_gap'] - 1e-6


def chip(d, cap_x, back='GND'):
    d.part('U1', 20, 15, [('1', 0, 0, 0.4, 0.4, 'VCC'), ('2', 1, 0, 0.4, 0.4, 'GND'), ('3', 2, 0, 0.4, 0.4, 'GND')])
    return d.part('C1', cap_x, 15, [('1', 0, 0, 0.5, 0.5, 'VCC'), ('2', 0, 1, 0.5, 0.5, back)], '100nF')


def test_capacitor(tmp_path):
    assert checks(Check(chip(Draw(), 10).save(tmp_path / 'a.kicad_pcb')).capacitor()) == ['cap_far']
    c = Check(chip(Draw(), 18).save(tmp_path / 'b.kicad_pcb'))
    assert not list(c.capacitor()) and c.pin_targets == {'C1': ('U1', '1')}
    assert checks(Check(chip(Draw(), 18, 'AGND').save(tmp_path / 'c.kicad_pcb')).capacitor()) == ['cap_ground']


def test_exposed_pad(tmp_path):
    ring = [(str(i), x, y, 0.3, 0.3, 'VCC' if i == 1 else f'N{i}') for i, (x, y) in enumerate(((-2, -1), (-2, 0), (-2, 1), (2, -1), (2, 0), (2, 1)), 1)]
    d = Draw().part('U1', 20, 15, ring + [('7', 0, 0, 2.4, 2.4, 'GND')]).plane('GND', 'In1.Cu', 0.5, 0.5, 39.5, 29.5)
    p = d.save(tmp_path / 'a.kicad_pcb')
    assert checks(Check(p).thermal()) == ['thermal']
    f = Fixer(p)
    f.run(['thermal'])
    f.save(tmp_path / 'b.kicad_pcb')
    assert len(f.vias) >= 2 and not list(Check(str(tmp_path / 'b.kicad_pcb')).thermal())


def test_protection_part_gets_its_via(tmp_path):
    d = Draw().part('D1', 20, 15, pads('USB_DP', 'GND'), 'TVS 5 V').plane('GND', 'In1.Cu', 0.5, 0.5, 39.5, 29.5).via('GND', 30, 15)
    p = d.save(tmp_path / 'a.kicad_pcb')
    assert checks(Check(p).esd()) == ['esd']
    f = Fixer(p)
    f.run(['ground'])
    f.save(tmp_path / 'b.kicad_pcb')
    assert not list(Check(str(tmp_path / 'b.kicad_pcb')).esd())


def test_exceptions_and_gate(tmp_path):
    p = usb(Draw(), bend=1.5).save(tmp_path / 'a.kicad_pcb')
    why = {'accept': {'pair_skew USB_DP *': 'full speed only', 'pair_apart *': 'test'}}
    left, ok, stale = Check(p, why).run()
    assert not left and [f.check for f, _ in ok] == ['pair_skew'] and stale == ['pair_apart *']
    with pytest.raises(SystemExit):
        si_pi.gate(p, why, out=lambda s: None)                  # an exception that no longer occurs stops the order too
    si_pi.gate(p, {'accept': {'pair_skew USB_DP *': 'full speed only'}})
    with pytest.raises(SystemExit):
        si_pi.gate(p, {'accept': {'pair_skew USB_DP *': ' '}}, out=lambda s: None)       # no reason, no exception


def test_command_line(tmp_path, capsys):
    p = usb(Draw(), bend=1.5).save(tmp_path / 'a.kicad_pcb')
    assert si_pi.main(['init', p]) == 0
    (tmp_path / 'c.json').write_text(capsys.readouterr().out)
    assert json.loads((tmp_path / 'c.json').read_text())['fast'] == ['USB_DN', 'USB_DP']
    assert si_pi.main(['check', p, str(tmp_path / 'c.json')]) == 1
    assert 'pair_skew' in capsys.readouterr().out


def test_line_impedance():
    def hammerstad(u, er):
        e = (er + 1) / 2 + (er - 1) / 2 / math.sqrt(1 + 12 / u)
        return 60 / math.sqrt(e) * math.log(8 / u + u / 4) if u <= 1 else 120 * math.pi / math.sqrt(e) / (u + 1.393 + 0.667 * math.log(u + 1.444))
    for u in (0.5, 1, 2):
        assert line([0.2 * u], [], 0.2, 4.4, t=0.002).z0() == pytest.approx(hammerstad(u, 4.4), rel=0.04)
    close, far = line([0.15] * 2, [0.15], 0.2, 4.4), line([0.15] * 2, [0.8], 0.2, 4.4)
    assert close.zdiff() < far.zdiff() < 2 * far.z0() * 1.01
    assert close.near_end(0, 1) > 5 * far.near_end(0, 1)


def test_capacitor_values():
    assert [farads(v) for v in ('100nF 16V', '4.7 uF', '4u7', 'u1', '22p')] == pytest.approx([1e-7, 4.7e-6, 4.7e-6, 1e-7, 22e-12])
    assert farads('470R') is None


@pytest.mark.skipif(not shutil.which('ngspice'), reason='needs ngspice')
def test_droop():
    reg, step = Regulator(3.3, 0.01, 30e3), Step(0.1, 0.6, 1e-6, 1e-3)
    caps = [Cap(22e-6, 0.005, 1e-9, 'source')]
    thin, wide = (droop(reg, Path(r, 5e-9), caps, step) for r in (0.2, 0.02))
    assert thin.steady == pytest.approx(3.3 - 0.1 * 0.21, abs=1e-3)
    assert thin.droop - wide.droop == pytest.approx(0.5 * 0.18, abs=0.02)
    more = droop(reg, Path(0.02, 5e-9), caps + [Cap(47e-6, 0.005, 1e-9, 'load')], step)
    assert more.droop < wide.droop
