"""Routing by negotiation: two nets that cross, both on one side, and a pad that must reach its plane."""
import types
from collections import namedtuple

import pytest
from shapely.geometry import LineString

from pcb_fast_route import fast_route as fr
from pcb_fast_route.negotiate import Negotiator

Pad = namedtuple('Pad', 'ref pin net x y w h drill shape')


@pytest.fixture
def board():
    before = fr.NL, {k: getattr(fr, k) for k in ('route', 'D', 'BOARD_W', 'BOARD_H', 'W', 'H', 'CLR', 'TRACK_W', 'VIA_D', 'VIA_DRILL',
                                                 'PLANES', 'PLANE_SHAPES', 'PREWIRE', 'VIA_IN_PAD_OK')}
    fr.NL = 4
    pads = [Pad('A', '1', 'X', 3, 5, .5, .5, 0, 'rect'), Pad('B', '1', 'X', 9, 5, .5, .5, 0, 'rect'),
            Pad('C', '1', 'Y', 6, 2, .5, .5, 0, 'rect'), Pad('D', '1', 'Y', 6, 8, .5, .5, 0, 'rect'),
            Pad('E', '1', 'GND', 9, 8, .5, .5, 0, 'rect')]
    names = ['GND', 'X', 'Y']
    D = types.SimpleNamespace(BOARD_OUTLINE=[(0, 0), (12, 0), (12, 10), (0, 10)], PLANES={'GND': 'In2.Cu'},
                              LAYER_KEEPOUTS=[('In1.Cu', ((0, 0), (12, 0), (12, 10), (0, 10)))])
    yield types.SimpleNamespace(D=D, BOARD_W=12, BOARD_H=10, CLR=.1, TRACK_W=.1, VIA_D=.5, VIA_DRILL=.3, pads=pads, net_names=names,
                                NID={n: i for i, n in enumerate(names)}, POWER_NETS=set(), width=lambda n: .1, G=fr.GRID)
    fr.NL = before[0]
    for k, v in before[1].items():
        setattr(fr, k, v)


def test_crossing_nets_and_a_plane_pad(board):
    r = fr.FastRouter(board)
    n = Negotiator(r, log=lambda s: None)
    assert n.run(laps=20) == []
    assert not any(n.clash(i) for i in n.items)
    assert all(len(r._net_components(board.NID[k])) == 1 for k in 'XY')
    assert len(r.routed_vias[board.NID['GND']]) == 1
    assert not any(L == 2 for t in r.routed_tracks.values() for L, _, _ in t)


def test_via_on_a_cut_off_piece_of_the_plane_moves_to_the_main_piece(board):
    r = fr.FastRouter(board)
    n = Negotiator(r, log=lambda s: None, plane_layer={'GND': 2})
    assert n.run(laps=20) == [] and n.cut_off == []
    tap, other = next(i for i in n.items if i.name == 'GND'), next(i for i in n.items if i.name == 'X')
    x, y = tap.vias[0]
    ring = [(x - .6, y - .6), (x + .6, y - .6), (x + .6, y + .6), (x - .6, y + .6), (x - .6, y - .6)]
    other.tracks.append((2, ring, .1))                          # a track in the plane's layer round that via
    n.islands(0)
    assert n.cut_off == [] and tap.whole
    assert max(abs(tap.vias[0][0] - x), abs(tap.vias[0][1] - y)) > .6


@pytest.mark.parametrize('groups, together', [((), False), ([['X', 'Y']], True)])
def test_mates_run_side_by_side(board, groups, together):
    board.pads = [Pad('A', '1', 'X', 1, 4, .5, .5, 0, 'rect'), Pad('B', '1', 'X', 11, 4, .5, .5, 0, 'rect'),
                  Pad('C', '1', 'Y', 1, 5, .5, .5, 0, 'rect'), Pad('D', '1', 'Y', 11, 5, .5, .5, 0, 'rect')]
    n = Negotiator(fr.FastRouter(board), log=lambda s: None, groups=groups)
    assert n.run(laps=20) == []
    gap = [LineString(p) for i in n.nets for _, p, _ in i.tracks]
    assert (gap[0].intersection(gap[1].buffer(.35)).length > 7) == together


def test_wide_net_keeps_its_width_where_there_is_room(board):
    board.width = lambda k: .4 if k == 'X' else .1
    n = Negotiator(fr.FastRouter(board), log=lambda s: None)
    assert n.run(laps=20) == []
    assert {w for i in n.nets for _, _, w in i.tracks if i.name == 'X'} == {.4}
