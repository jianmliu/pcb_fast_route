"""The whole order on a small board: owners, supply, pairs, quiet lines, bundles, and the limits that stop it."""
import json

import pytest

from pcb_fast_route import flow
from pcb_fast_route.kicad_board import Board
from pcb_fast_route.si_pi import Check
from test_si_pi import Draw, pads

SUPPLY = [{'net': 'VCC', 'from': 'J1', 'to': 'U1', 'amps': 0.5}]


def board(path, r1=(13, 20), cap=(33.2, 6)):
    """J1 brings USB and the supply, MK1 a microphone, J2 five slow lines; U1 takes them all"""
    d = Draw()
    d.part('J1', 4, 6, pads('USB_DP', 'USB_DN', 'VCC', 'GND', pitch=1.0))
    d.part('U1', 30, 6, pads('USB_DP', 'USB_DN', 'VCC', 'GND', 'MIC_IN', 'S0', 'S1', 'S2', 'S3', 'S4'))
    d.part('J2', 6, 15, pads('S0', 'S1', 'S2', 'S3', 'S4', 'GND'))
    d.part('MK1', 12, 24, pads('MIC_OUT', 'GND'))
    d.part('R1', *r1, [('1', 0, 0, .5, .5, 'MIC_OUT'), ('2', 1, 0, .5, .5, 'MIC_IN')])
    d.part('C1', *cap, [('1', 0, 2, .5, .5, 'VCC'), ('2', 0, 3, .5, .5, 'GND')])
    return d.plane('GND', 'In1.Cu', .5, .5, 39.5, 29.5).save(path)


@pytest.fixture(autouse=True)
def no_kicad(monkeypatch):
    monkeypatch.setattr(flow.shutil, 'which', lambda name: None)


def run(tmp_path, path, config, *more):
    (tmp_path / 'c.json').write_text(json.dumps(config))
    return flow.main(['run', path, str(tmp_path / 'c.json'), '-o', str(tmp_path / 'out.kicad_pcb'), *more])


def test_a_board_from_placed_to_passed(tmp_path, capsys):
    path = board(tmp_path / 'a.kicad_pcb')
    code = run(tmp_path, path, {'supplies': SUPPLY})
    said = capsys.readouterr().out
    assert code == 0, said
    assert [s for s in said.splitlines() if s.startswith('==')] == [f'== {i + 1} {s}' for i, s in enumerate(flow.STEPS)]
    assert 'together: S0 S1 S2 S3 S4' in said
    c = Check(str(tmp_path / 'out.kicad_pcb'), {'supplies': SUPPLY})
    assert c.run()[0] == []
    assert max(t.width for t in c.b.of('VCC')[0]) >= .3 > max(t.width for t in c.b.of('USB_DP')[0])


def test_nothing_is_routed_while_a_part_stands_at_the_wrong_place(tmp_path, capsys):
    path = board(tmp_path / 'a.kicad_pcb', r1=(33, 20))             # the microphone's resistor beside the chip
    assert run(tmp_path, path, {'supplies': SUPPLY}) == 1
    said = capsys.readouterr().out
    assert 'R1 (series) belongs to MK1' in said and 'not done: supply, fast, quiet, slow, final' in said
    assert not Board(tmp_path / 'out.kicad_pcb').tracks
    assert run(tmp_path, path, {'supplies': SUPPLY, 'accept': {'owner R1': 'no room there'}}, '--until', 'owner') == 0


@pytest.mark.parametrize('config, step, text', [
    ({}, 'supply', 'no "supplies" in the config'),
    ({'supplies': [{**SUPPLY[0], 'max_drop_mv': .5}]}, 'supply', 'mV lost at 0.5 A'),
    ({'supplies': SUPPLY, 'pair_max_mm': {'USB_DP': 20}}, 'fast', '20 mm allowed')])
def test_over_the_limit_is_not_passed(tmp_path, capsys, config, step, text):
    assert run(tmp_path, board(tmp_path / 'a.kicad_pcb'), config) == 1
    said = capsys.readouterr().out
    assert text in said and f'NOT PASSED: {step}' in said


def test_a_failed_run_does_not_touch_the_board(tmp_path):
    path = board(tmp_path / 'a.kicad_pcb')
    before = open(path).read()
    (tmp_path / 'c.json').write_text('{}')
    assert flow.main(['run', path, str(tmp_path / 'c.json'), '-o', path]) == 1
    assert open(path).read() == before


def test_init_asks_for_what_it_does_not_know(tmp_path, capsys):
    d = Draw().part('U1', 5, 5, pads('SDA', 'A')).part('U2', 20, 5, pads('SDA', 'B')).part('R1', 10, 5, pads('SDA', 'VCC'))
    assert flow.main(['init', d.save(tmp_path / 'a.kicad_pcb')]) == 0
    c = json.loads(capsys.readouterr().out)
    assert c['owners'] == {'R1': '?'} and c['route']['clearance'] > 0
    assert list(Check(str(tmp_path / 'a.kicad_pcb'), c).owner()) == []


def test_a_pour_that_was_never_filled_is_not_routed_as_tracks(tmp_path):
    path = board(tmp_path / 'a.kicad_pcb')
    text = open(path).read()
    i = text.index('(filled_polygon')
    open(path, 'w').write(text[:i] + ')' + text[text.index('\n', i):])
    said = []
    f = flow.Flow(path, {'supplies': SUPPLY}, said.append)
    assert f.pours == {'GND'} and 'never filled' in said[0]
    assert all('GND' not in nets for nets in f.classes().values())
    f.close()


def test_each_net_has_its_step(tmp_path):
    d = Draw().part('U1', 5, 5, pads('VCC', 'LX', 'VFB', 'GND', 'SPK_P', 'USB_DP', 'USB_DN', 'LINE', 'SDA'))
    d.part('U2', 30, 5, pads('VCC', 'GND', 'SPK_P', 'USB_DP', 'USB_DN', 'LINE', 'SDA')).part('L1', 8, 5, pads('LX', 'VCC'))
    d.part('R1', 8, 8, pads('VFB', 'VCC')).part('R2', 8, 11, pads('VFB', 'GND'))
    f = flow.Flow(d.save(tmp_path / 'a.kicad_pcb'), {'sensitive': ['LIN*']})
    got = f.classes()
    f.close()
    assert got == {'supply': {'VCC', 'GND', 'LX', 'VFB'}, 'fast': {'USB_DP', 'USB_DN'}, 'quiet': {'SPK_P', 'LINE'}, 'slow': {'SDA'}}
    assert f.feedback == {'VFB'}


@pytest.mark.parametrize('blocked', [False, True])
def test_quiet_lines_move_when_slow_ones_find_no_way(tmp_path, monkeypatch, capsys, blocked):
    f = flow.Flow(board(tmp_path / 'a.kicad_pcb'), {'supplies': SUPPLY})
    steps = f.classes()
    f.quiet = steps['quiet']
    f.route_quiet(sorted(f.quiet))
    before, asked, lay = {n: len(f.b.of(n)[0]) for n in f.quiet}, [], f.job

    def job(nets, groups=None, again=(), **k):
        asked.append(set(again))
        if again and blocked:                                       # takes them away and finds nothing
            f.take(lambda p: f.b.save(p, remove=[t for t in f.b.tracks if t.net in again]))
        elif again:
            lay(nets, groups, again=again, **k)
    monkeypatch.setattr(f, 'job', job)                              # the first go finds no way at all
    f.route_slow(sorted(steps['slow']))
    assert asked[:2] == [set(), f.quiet | steps['slow']]                # and then the ground pads that are left
    assert bool(f.open_nets(steps['slow'])) == blocked and not f.open_nets(f.quiet)
    if blocked:
        assert {n: len(f.b.of(n)[0]) for n in f.quiet} == before and 'as it was' in capsys.readouterr().out
    f.close()
