"""Who a small part belongs to is read from the circuit and the names, never from the place."""
import pytest

from pcb_fast_route import owner
from pcb_fast_route.kicad_board import Board
from pcb_fast_route.si_pi import Check
from test_si_pi import Draw, pads

RAILS = {'GND'}, {'V5', 'V3', 'VBUS'}


def ask(nets, **more):
    nets = {n: [tuple(m.split('.')) for m in s.split()] for n, s in nets.items()}
    return owner.owners(nets, *RAILS, **more)


def test_roles():
    got, _, unknown = ask({
        'V5': 'U1.1 U2.1 L1.1 D2.2 R5.1 C3.1', 'GND': 'U1.2 U2.2 R2.2 TV1.9', 'V3': 'U2.9 R1.1 R3.1 R9.1',
        'LX': 'U1.3 L1.2 D2.1', 'VFB': 'U1.4 R1.2 R2.1',                                # a converter, its catch diode, its divider
        'XI': 'U2.3 Y1.1', 'XO': 'U2.4 Y1.2',
        'DP': 'J1.1 U2.5 TV1.1', 'DN': 'J1.2 U2.6 TV1.2',
        'TX': 'U2.7 R4.1', 'TX_R': 'R4.2 U3.1',
        'RST': 'U2.8 R3.2', 'LED_A': 'R5.2 LED1.1', 'SDA': 'U2.10 U3.2 R9.2',
        'M': 'MK1.1 C4.1', 'M_IN': 'C4.2 U3.3'}, pins={('U2', '7'): ('output', 'TXD'), ('U3', '1'): ('input', 'RXD')})
    assert {r: (o.chip, o.pin, o.role) for r, o in got.items()} == {
        'L1': ('U1', '3', 'inductor'), 'D2': ('U1', '3', 'diode'), 'R1': ('U1', '4', 'feedback'), 'R2': ('U1', '4', 'feedback'),
        'Y1': ('U2', None, 'crystal'), 'TV1': ('J1', None, 'esd'), 'R4': ('U2', '7', 'series'), 'R3': ('U2', '8', 'pull'),
        'R5': ('LED1', '1', 'lamp'), 'C4': ('MK1', '1', 'series')}
    assert unknown == {'R9': 'pull: SDA has 2 chips'}


def test_driver_is_not_guessed_without_pin_types():
    nets = {'A': 'U1.1 R1.1', 'B': 'R1.2 U2.1'}
    assert 'do not say which one drives' in ask(nets)[2]['R1']
    assert ask(nets, pins={('U1', '1'): ('input', ''), ('U2', '1'): ('bidirectional', '')})[0]['R1'].chip == 'U2'
    assert ask(nets, stated={'R1': 'U1'})[0]['R1'] == ('U1', None, 'stated', 'series')
    assert ask(nets, stated={'R1': None}) == ({}, {}, {})
    with pytest.raises(ValueError):
        ask(nets, stated={'R1': 'U2.9'})


def test_light_driver_and_switch():
    lights = {f'L{i}': f'U1.{i} LED{i}.1' for i in range(4)}
    got = ask({**lights, 'SDA': 'U1.9 U2.1'})[1]
    assert got['U1'].role == 'lights' and len(got['U1'].ends) == 4
    lanes = {f'{h}{i}': f'{u}.{i} U9.{h}{i}' for h, u in (('A', 'U2'), ('B', 'U3'), ('S', 'J1')) for i in range(2)}
    assert ask(lanes, values={'U9': '2:1 MIPI switch'})[1]['U9'].ends == (['U2', 'U3'], ['J1'])
    assert 'U9' not in ask(lanes, values={'U9': 'load switch'})[1]


def place(tmp_path, esd_x=6, r_x=30):
    d = Draw().part('J1', 4, 10, pads('USB_DP', 'USB_DN')).part('U1', 34, 10, pads('USB_DP', 'USB_DN', 'FB', 'VCC'))
    d.part('D1', esd_x, 10, pads('USB_DP', 'USB_DN', 'GND'), 'USBLC6 ESD array').part('R1', r_x, 12, pads('FB', 'GND'))
    return d.save(tmp_path / 'a.kicad_pcb')


def test_far_from_its_owner(tmp_path):
    assert not list(Check(place(tmp_path)).owner())
    c = Check(place(tmp_path, esd_x=20, r_x=20))
    assert [(f.key, f.limit) for f in c.owner()] == [('D1', 6.0), ('R1', 5.0)]


def test_open_and_short(tmp_path):
    d = Draw().part('U1', 5, 5, pads('A', 'B')).part('U2', 20, 5, pads('A', 'B'))
    d.track('A', [(5, 5), (20, 5)]).track('B', [(5, 6), (12, 6)]).via('B', 12, 5.2)
    c = Check(d.save(tmp_path / 'a.kicad_pcb'), {'netlist': {'U1.1': 'A', 'U1.2': 'C'}})
    assert [f.key for f in c.open()] == ['B']
    assert [f.key for f in c.short()] in (['A B'], ['B A'])
    assert [f.key for f in c.netlist()] == ['U1.2']


def test_key_contact_drawn_with_arcs(tmp_path):
    """the copper of a key's contact is all in the pad's drawings; its anchor is only a dot in the middle"""
    d = Draw().part('K1', 10, 10, pads('A')).track('A', [(12, 10), (20, 10)]).part('U1', 20, 10, pads('A'))
    d.body[0] = d.body[0].replace('smd rect', 'smd custom').replace('(net "A")', '(net "A") (options (anchor circle)) (primitives '
                                  '(gr_line (start 0 0) (end 2 0) (width 0.2)) (gr_arc (start 2 -2) (mid 2.5 0) (end 2 2) (width 0.2)))')
    b = Board(d.save(tmp_path / 'a.kicad_pcb'))
    assert b.parts['K1'][0].shape.bounds[2] == pytest.approx(12.6, abs=.01)
    assert not list(Check(b).open())
