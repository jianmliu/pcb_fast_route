"""Bundles: lines that go the same way lie side by side, around what else is on the board."""
import itertools
import math

from shapely.geometry import Point

from pcb_fast_route import bundle as B
from pcb_fast_route.kicad_board import Board
from pcb_fast_route.si_pi import Check


def draw(tmp_path, pads, tracks=(), vias=(), size=(40, 20)):
    """pads (ref, net, x, y), tracks (net, layer, x0, y0, x1, y1), vias (net, x, y); parts on the back"""
    out = ['(kicad_pcb (version 20241229) (generator "test")', '(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal))',
           f'(gr_rect (start 0 0) (end {size[0]} {size[1]}) (layer "Edge.Cuts"))']
    for ref, net, x, y in pads:
        out.append(f'(footprint "p" (layer "B.Cu") (at {x} {y}) (property "Reference" "{ref}") '
                   f'(pad "1" smd rect (at 0 0) (size 0.6 0.3) (layers "B.Cu") (net "{net}")))')
    out += [f'(segment (start {a} {c}) (end {d} {e}) (width 0.127) (layer "{l}") (net "{n}"))' for n, l, a, c, d, e in tracks]
    out += [f'(via (at {x} {y}) (size 0.5) (drill 0.3) (layers "F.Cu" "B.Cu") (net "{n}"))' for n, x, y in vias]
    f = tmp_path / 'b.kicad_pcb'
    f.write_text('\n'.join(out) + '\n)\n')
    return f


NETS = ['BUS0', 'BUS1', 'BUS2', 'BUS3']


def spread(tmp_path):
    """four lines from left to right that wander over the board, and one that goes elsewhere"""
    pads, tracks, vias = [], [], []
    for i, n in enumerate(NETS):
        y, far = 8 + i, (2, 5, 15, 18)[i]
        pads += [('U1', n, 4, y), ('J1', n, 36, y)]
        vias += [(n, 6 + i, y), (n, 34 - i, y)]
        tracks += [(n, 'B.Cu', 4, y, 6 + i, y), (n, 'F.Cu', 6 + i, y, 6 + i, far), (n, 'F.Cu', 6 + i, far, 34 - i, far),
                   (n, 'F.Cu', 34 - i, far, 34 - i, y), (n, 'B.Cu', 34 - i, y, 36, y)]
    pads += [('R1', 'OTHER', 20, 1), ('R2', 'OTHER', 20, 19)]
    return draw(tmp_path, pads, tracks + [('OTHER', 'B.Cu', 20, 1, 20, 19)], vias)


def gaps(b):
    """smallest distance between copper of different nets on each layer"""
    for l in b.layers:
        items = [(t.net, t.line.buffer(t.width / 2)) for t in b.tracks if t.layer == l] + [(p.net, p.shape) for p in b.pads if l in p.layers]
        items += [(v.net, B.Point(v.x, v.y).buffer(v.size / 2)) for v in b.vias]
        for (n, g), (m, h) in itertools.combinations(items, 2):
            if n != m:
                yield g.distance(h)


def test_groups_by_where_lines_go(tmp_path):
    got = B.groups(Check(spread(tmp_path)), B.OPTIONS)
    assert got[0] == NETS and ['OTHER'] not in got[:1]


def test_clocks_and_analog_are_left_out(tmp_path):
    f = draw(tmp_path, [(r, n, x, y) for n, y in (('SPI_CLK', 5), ('MIC1', 6), ('GND', 7), ('A', 8)) for r, x in (('U1', 4), ('J1', 36))],
             [(n, 'B.Cu', 4, y, 36, y) for n, y in (('SPI_CLK', 5), ('MIC1', 6), ('GND', 7), ('A', 8))])
    assert B.groups(Check(f), B.OPTIONS) == [['A']]


def test_lines_lie_side_by_side_and_keep_their_distance(tmp_path):
    f, out = spread(tmp_path), tmp_path / 'new.kicad_pcb'
    was, now = B.run(f, out, skip=['OTHER'])
    assert now['alone'] < 0.3 * was['alone'] and now['mm'] < was['mm'] and now['vias'] <= was['vias']
    b = Board(out)
    for n in NETS:
        assert b.graph(n).length('U1', 'J1') < math.inf
    assert sum(t.net == 'OTHER' for t in b.tracks) == 1            # not touched
    assert min(gaps(b)) >= B.OPTIONS['clearance'] - 1e-6


def test_a_board_that_is_fine_is_not_written(tmp_path):
    pads = [(r, n, x, 8 + i / 2) for i, n in enumerate(NETS) for r, x in (('U1', 4), ('J1', 36))]
    f = draw(tmp_path, pads, [(n, 'B.Cu', 4, 8 + i / 2, 36, 8 + i / 2) for i, n in enumerate(NETS)])
    assert B.run(f, tmp_path / 'new.kicad_pcb', opt={'width': 0.127, 'alone_mm': 0.0}) is None
    assert not (tmp_path / 'new.kicad_pcb').exists()


def test_routes_a_new_board(tmp_path):
    f = draw(tmp_path, [(r, n, x, y0 + i) for i, n in enumerate(NETS) for r, x, y0 in (('U1', 4, 3), ('J1', 36, 13))])
    out = tmp_path / 'new.kicad_pcb'
    _, now = B.run(f, out)
    b = Board(out)
    assert all(B.whole(b, n) for n in NETS) and now['vias'] == 0 and now['alone'] < 0.2 * now['mm']


def test_copper_that_joins_by_its_edge_stays_joined(tmp_path):
    """a track that ends on the rim of a via, and one that runs on past its last branch"""
    f = draw(tmp_path, [('U1', 'A', 4, 10), ('J1', 'A', 20, 14)],
             [('A', 'B.Cu', 4, 10, 9.75, 10), ('A', 'F.Cu', 10, 10, 20, 10), ('A', 'B.Cu', 15, 10, 15, 14), ('A', 'B.Cu', 15, 14, 20, 14), ('A', 'B.Cu', 4, 10, 4, 15)],
             [('A', 10, 10), ('A', 15, 10)])
    b = Board(f)
    ts, vs = B.prune(b.of('A')[2], *b.of('A')[:2], b.layers)
    assert len(B.pieces(b.of('A')[2], ts, vs, b.layers, firm=True)) == 1 and len(vs) == 2
    assert not any(t.line.bounds[3] > 14.01 for t in ts)                    # the spur is gone
    assert max(t.line.bounds[2] for t in ts if t.layer == 'F.Cu') < 15.3    # and the overrun


def test_a_via_on_one_layer_only_goes(tmp_path):
    f = draw(tmp_path, [('U1', 'A', 4, 10), ('J1', 'A', 20, 10)], [('A', 'B.Cu', 4, 10, 10, 10), ('A', 'B.Cu', 10.1, 10.12, 20, 10)], [('A', 10, 10)])
    b = Board(f)
    ts, vs = B.prune(b.of('A')[2], *b.of('A')[:2], b.layers)
    assert not vs and len(B.pieces(b.of('A')[2], ts, vs, b.layers, firm=True)) == 1


def test_few_laps_never_write_crossing_lines(tmp_path):
    """on one layer's worth of room the lines cross at first; giving up early must leave them as they are"""
    pads = [(r, n, x, y) for i, n in enumerate(NETS) for r, x, y in (('U1', 4, 8 + i), ('J1', 36, 11 - i))]
    f = draw(tmp_path, pads)
    for laps in (1, 2):
        c = Check(f)
        grid = B.Grid(c, set(NETS), {**B.OPTIONS, 'laps': laps}, B.OPTIONS['width'])
        ways, clash = B.negotiate(grid, [NETS], {**B.OPTIONS, 'laps': laps}, lambda *a: None)
        crossing = [n for n in ways if grid.clashes(n, ways[n])]
        grid.close()
        assert crossing and clash
        out = tmp_path / f'new{laps}.kicad_pcb'
        if B.run(f, out, opt={'laps': laps}):
            assert min(gaps(Board(out))) >= B.OPTIONS['clearance'] - 1e-6


def test_lines_with_blind_vias_are_left_alone(tmp_path):
    f, out = spread(tmp_path), tmp_path / 'new.kicad_pcb'
    f.write_text(f.read_text().replace('(via (at 6 8) (size 0.5) (drill 0.3) (layers "F.Cu" "B.Cu")', '(via blind (at 6 8) (size 0.5) (drill 0.3) (layers "In2.Cu" "B.Cu")'))
    B.run(f, out, skip=['OTHER'])
    b, was = Board(out), Board(f)
    assert sum(len(v.layers) == 2 for v in b.vias) == 1
    assert [t.line.wkt for t in b.of('BUS0')[0]] == [t.line.wkt for t in was.of('BUS0')[0]]


def test_ring_of_a_custom_pad_is_copper(tmp_path):
    """a microphone's ground ring: a gr_circle in a custom pad.  It used to be missing, and tracks were laid through it."""
    f = tmp_path / 'ring.kicad_pcb'
    f.write_text('''(kicad_pcb (version 20241229) (generator "t") (layers (0 "F.Cu" signal) (2 "B.Cu" signal)) (net 0 "") (net 1 "GND")
 (footprint "mic" (layer "F.Cu") (at 10 10) (property "Reference" "MK1")
  (pad "3" smd custom (at 0.8 0) (size 0.2 0.2) (layers "F.Cu") (net 1 "GND")
   (options (clearance outline) (anchor circle))
   (primitives (gr_circle (center -0.8 0) (end 0 0) (width 0.3) (fill no))))))
''')
    pad, = Board(str(f)).pads
    assert pad.shape.contains(Point(9.2, 10)) and not pad.shape.intersects(Point(10, 10).buffer(0.6))
