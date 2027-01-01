"""The proven part of an older board comes over as one block, stays as it is, and is compared with the older board at the end."""
import json
import re

import pytest

from pcb_fast_route import flow
from pcb_fast_route.core import Core
from pcb_fast_route.kicad_board import Board
from pcb_fast_route.si_pi import Check
from test_flow import SUPPLY, no_kicad  # noqa: F401
from test_si_pi import Draw, pads

CORE = {'board': 'old.kicad_pcb', 'parts': ['U1', 'J1', 'C1']}


def draw(routed, j1=(4, 6), u1=(20, 6), c1=(23.2, 6), mic=(8, 20), turn=''):
    d = Draw()
    d.part('J1', *j1, pads('USB_DP', 'USB_DN', 'VCC', 'GND', pitch=1.0))
    d.part('U1', *u1, pads('USB_DP', 'USB_DN', 'VCC', 'GND', 'S0', 'S1'))
    d.part('C1', *c1, [('1', 0, 2, .5, .5, 'VCC'), ('2', 0, 3, .5, .5, 'GND')])
    d.part('J2', *mic, pads('S0', 'S1', 'GND'))
    if turn:
        d.body = [s.replace(f'(at {c1[0]} {c1[1]})', f'(at {c1[0]} {c1[1]} {turn})') for s in d.body]
    if routed:
        d.track('USB_DP', [(4, 6), (20, 6)], .15).track('USB_DN', [(4, 7), (20, 7)], .15)
        d.track('VCC', [(4, 8), (20, 8)], .5).track('VCC', [(20, 8), (23.2, 8)], .5)
        d.track('GND', [(4, 9), (5, 9)], .2).via('GND', 5, 9).track('GND', [(20, 9), (23.2, 9)], .2).track('GND', [(20, 9), (19, 9)], .2).via('GND', 19, 9)
        d.track('S0', [(20, 10), (16, 10), (16, 20), (8, 20)], .15).track('S1', [(20, 11), (17, 11), (17, 21), (8, 21)], .15)
        d.track('GND', [(8, 22), (9, 22)], .2).via('GND', 9, 22)
    return d.plane('GND', 'In1.Cu', .5, .5, 39.5, 29.5)


def go(tmp_path, new, config, *more, out='out.kicad_pcb'):
    draw(True).save(tmp_path / 'old.kicad_pcb')
    path = new.save(tmp_path / 'new.kicad_pcb')
    (tmp_path / 'c.json').write_text(json.dumps({'supplies': SUPPLY, **config}))
    return flow.main(['run', path, str(tmp_path / 'c.json'), '-o', str(tmp_path / out), *more])


def test_the_block_moves_as_one_and_only_the_rest_is_routed(tmp_path, capsys):
    # the block 12 mm further right; C1 was left behind, J2 is somewhere new
    code = go(tmp_path, draw(False, (16, 6), (32, 6), (30, 20), (6, 15)), {'core': CORE})
    said = capsys.readouterr().out
    assert code == 0, said
    assert 'moved by 12, 0 mm and turned 0' in said and 'put in place: C1' in said
    b = Board(tmp_path / 'out.kicad_pcb')
    assert [(t.line.coords[0], t.line.coords[-1]) for t in b.of('USB_DP')[0]] == [((16, 6), (32, 6))]
    assert (b.parts['C1'][0].x, b.parts['C1'][0].y) == (35.2, 8)
    assert {(17, 9), (31, 9)} < {(v.x, v.y) for v in b.of('GND')[1]}            # the two that came along, and new ones
    assert not any(abs(t.line.coords[0][0] - 28) < .01 for t in b.of('S0')[0])  # the old way to J2 did not come along
    assert b.text.count('(locked yes)') == 3 + 7 + 2
    assert 'USB_DP / USB_DN  J1-U1: 16.0 -> 16.0 / 16.0 -> 16.0 mm, vias 0 -> 0 / 0 -> 0' in said


def test_a_turned_block(tmp_path):
    draw(True).save(tmp_path / 'old.kicad_pcb')
    new = Board(draw(False, mic=(30, 20)).save(tmp_path / 'new.kicad_pcb'))
    c = {'core': {**CORE, 'board': str(tmp_path / 'old.kicad_pcb'), 'at': [0, 28, 90]}}
    assert Core(new, c).carry(tmp_path / 'out.kicad_pcb')[0] == ['C1', 'J1', 'U1']
    done = Check(str(tmp_path / 'out.kicad_pcb'), c)
    assert done.run(['core', 'short'])[0] == [] and {n for n, k in done.b._by_net.items() if k[0]} == {'USB_DP', 'USB_DN', 'VCC', 'GND'}
    list(done.open())
    assert [done.pieces[n] for n in ('USB_DP', 'USB_DN', 'VCC')] == [1, 1, 1]
    assert done.b.parts['U1'][0].x == pytest.approx(6) and done.b.parts['U1'][0].y == pytest.approx(8)


def test_whole_nets_and_new_names(tmp_path):
    draw(True).save(tmp_path / 'old.kicad_pcb')
    d = draw(False)
    d.body = [s.replace('"S0"', '"LINE"').replace('"Reference" "J2"', '"Reference" "J9"') for s in d.body]
    new = Board(d.save(tmp_path / 'new.kicad_pcb'))
    core = {'board': str(tmp_path / 'old.kicad_pcb'), 'nets': ['S0'], 'refs': {'J2': 'J9'}}
    Core(new, {'core': core}).carry(tmp_path / 'out.kicad_pcb')
    c = Check(str(tmp_path / 'out.kicad_pcb'), {'core': core})
    assert c.run(['core'])[0] == [] and {n for n, k in c.b._by_net.items() if k[0]} == {'LINE'} and len(c.b.of('LINE')[0]) == 3


def test_what_is_not_as_it_was_is_not_passed(tmp_path):
    old = draw(True).save(tmp_path / 'old.kicad_pcb')
    c = {'core': {**CORE, 'board': old}}
    found = lambda d: sorted(f.key for f in Check(d.save(tmp_path / 'x.kicad_pcb'), c).run(['core', 'core_lines'])[0])
    assert found(draw(True)) == []
    assert 'part U1' in found(draw(True, u1=(20.5, 6)))
    gone = draw(True)
    gone.body = [s for s in gone.body if not ('segment' in s and 'USB_DN' in s)]
    assert found(gone) == ['USB_DN J1-U1', 'copper USB_DN']
    new = draw(True)
    new.body = [re.sub(r'"USB_DN"\)(\)\(pad "3")', r'"OTHER")\1', s) if '"U1"' in s else s for s in new.body]
    assert 'net USB_DN' in found(new)
    assert found(draw(True).part('R9', 10, 6.4, pads('NEW'))) == ['clash USB_DP R9.1']


def test_a_longer_way_than_before_is_not_passed(tmp_path):
    old = draw(True).save(tmp_path / 'old.kicad_pcb')
    d = draw(True)
    d.body = [s for s in d.body if not ('segment' in s and 'USB_DP' in s)]
    d.track('USB_DP', [(4, 6), (4, 3), (12, 3)], .15).via('USB_DP', 12, 3).track('USB_DP', [(12, 3), (20, 3), (20, 6)], .15, 'B.Cu').via('USB_DP', 20, 6)
    c = Check(d.save(tmp_path / 'x.kicad_pcb'), {'core': {'board': old, 'parts': ['C1']}})
    assert sorted(f.key for f in c.run(['core_lines'])[0]) == ['USB_DP J1-U1', 'USB_DP vias']
    assert ('core', 'USB_DP / USB_DN', 'J1-U1: 16.0 -> 22.0 / 16.0 -> 16.0 mm, vias 0 -> 2 / 0 -> 0') in c.table


def test_the_core_must_fit_before_anything_is_routed(tmp_path, capsys):
    new = draw(False).part('R9', 10, 6.4, pads('NEW'))
    assert go(tmp_path, new, {'core': CORE}) == 1
    said = capsys.readouterr().out
    assert 'R9.1 is' in said and '== 1' not in said


def test_a_finding_that_the_older_board_has_too_is_accepted_and_told(tmp_path):
    far = draw(True, c1=(30, 6)).save(tmp_path / 'old.kicad_pcb')
    c = Check(far, {'core': {**CORE, 'board': far}})
    left, ok, _ = c.run(['capacitor'])
    assert not left and [(f.key, why) for f, why in ok] == [('U1.3', 'the same on the board the core came from')]


def test_ground_vias_beside_a_layer_change_come_along_unless_a_new_part_needs_the_place(tmp_path):
    d = draw(True).via('USB_DP', 12, 6).via('GND', 12, 4.5).part('X1', 13, 4.5, pads('GND')).track('GND', [(12, 4.5), (13, 4.5)])
    d.plane('GND', 'In2.Cu', .5, .5, 39.5, 29.5).track('USB_DP', [(12, 6), (20, 6)], .15, 'B.Cu').via('USB_DP', 20, 6)
    c = {'core': {**CORE, 'board': d.save(tmp_path / 'old.kicad_pcb')}}
    there = lambda new: [(x, y) for net, x, y, _ in Core(Board(new.save(tmp_path / 'x.kicad_pcb')), c).laid()[1] if net == 'GND']
    assert (12, 4.5) in there(draw(False)) and (12, 4.5) not in there(draw(False).part('R9', 12, 4.2, pads('NEW')))


def test_a_ground_via_is_not_drilled_twice(tmp_path):
    from pcb_fast_route.autoroute import Job
    d = Draw().part('U1', 10, 10, pads('GND')).part('U2', 20, 10, pads('GND')).via('GND', 10, 12).plane('GND', 'In1.Cu', .5, .5, 39.5, 29.5)
    d.plane('A', 'In2.Cu', .5, .5, 10, 10)                                      # a corner of an inner layer: a plane too
    job = Job(Board(d.save(tmp_path / 'a.kicad_pcb')))
    assert set(job.planes) == {'GND', 'A'}
    job.run()
    at = [(v.x, v.y) for v in job.vias] + [v[1:3] for v in job.new_vias]
    assert len(at) == len({(round(x), round(y)) for x, y in at}) and not job.near() and not job.open
