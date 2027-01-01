"""EasyEDA Pro boards: read as they are, routed, and written back without touching anything but tracks and vias."""
import json
import math

import pytest
from shapely.geometry import LineString, Point

from pcb_fast_route import autoroute, easyeda
from pcb_fast_route.eng_check import apply_track_widening_to_pcb
from pcb_fast_route.kicad_board import Board
from pcb_fast_route.si_pi import Check

MIL = 0.0254


def rect(w, h, kind='RECT', radius=0):
    return {'padType': kind, 'width': w, 'height': h, 'radius': radius}


def pad(num, x, y, shape, layer=1, hole=None, angle=0, net='', plated=True):
    return {'groupId': 0, 'netName': net, 'layerId': layer, 'num': num, 'centerX': x, 'centerY': y, 'padAngle': angle, 'hole': hole, 'defaultPad': shape,
            'specialPad': [], 'padOffsetX': 0, 'padOffsetY': 0, 'relativeAngle': 0, 'plated': plated, 'padType': 'NORMAL'}


class Epcb:
    """writes an .epcb2 the way EasyEDA does: documents one after the other, | between records"""

    def __init__(self):
        self.lines, self.ticket = [], 0

    def doc(self, kind, uuid):
        self.lines.append(json.dumps({'type': 'DOCHEAD'}) + '||' + json.dumps({'docType': kind, 'uuid': uuid}))
        self.ticket = 0

    def add(self, kind, ident, body):
        self.ticket += 1
        ident = ident if isinstance(ident, str) else json.dumps(ident, separators=(',', ':'))
        self.lines.append(json.dumps({'type': kind, 'ticket': self.ticket, 'id': ident}) + '||' + ('' if body is None else json.dumps(body)))

    def save(self, path):
        path.write_text('|\n'.join(self.lines), encoding='utf-8')
        return path


def board(tmp_path, inner=(), planes=(), parts=None, extra=(), size=(2000, 1200)):
    """size in mil; parts (ref, footprint, x, y, angle, side, {pad: net})"""
    e = Epcb()
    e.doc('FOOTPRINT', 'three')                                                 # not symmetric in any direction
    e.add('PAD', 'a', pad('1', -40, 30, rect(30, 20)))
    e.add('PAD', 'b', pad('2', -40, -30, rect(30, 20)))
    e.add('PAD', 'c', pad('3', 60, 30, rect(20, 50), angle=20))
    e.doc('FOOTPRINT', 'plug')
    e.add('PAD', 'a', pad('1', 0, 0, rect(60, 60, 'ELLIPSE'), 12, {'holeType': 'ROUND', 'width': 36, 'height': 36}))
    e.add('PAD', 'b', pad('2', 100, 0, rect(60, 90, 'OVAL'), 12, {'holeType': 'SLOT', 'width': 30, 'height': 60}))
    e.doc('DEVICE', 'dev')
    e.add('META', 'META', {'title': 'x', 'attributes': {'Footprint': 'three'}})
    e.doc('PCB', 'board')
    for l in (1, 2, *inner):
        e.add('LAYER', ['LAYER', l], {'layerType': 'PLANE' if l in planes else 'SIGNAL', 'layerName': str(l), 'use': True})
    e.add('RULE', ['RULE', 'SAFE', 's'], {'ruleState': 'DEFAULT', 'ruleContext': {'safeSpacing': [{'layerId': 1, 'content': [[6], [6, 6]]}]}})
    e.add('RULE', ['RULE', 'TRACK', 't'], {'ruleState': 'DEFAULT', 'ruleContext': {'track': {'content': [{'stroMin': 5, 'stroDef': 10, 'stroMax': 100}]}}})
    e.add('RULE', ['RULE', 'RADIUS', 'v'], {'ruleState': 'DEFAULT', 'ruleContext': {'defRadius': 12, 'defInner': 6}})
    e.add('POLY', 'edge', {'layerId': 11, 'polyType': 'BOARD_OUTLINE', 'path': ['R', 0, size[1], *size, 0, 0], 'width': 10, 'netName': ''})
    nets = set()
    for ref, foot, x, y, angle, side, on in parts or PARTS:
        e.add('COMPONENT', 'c' + ref, {'layerId': side, 'x': x, 'y': y, 'angle': angle, 'attrs': {}})
        e.add('ATTR', 'r' + ref, {'parentId': 'c' + ref, 'key': 'Designator', 'value': ref})
        by_device = ref == 'U3'                                                 # as EasyEDA does where the footprint is the device's own
        e.add('ATTR', 'f' + ref, {'parentId': 'c' + ref, 'key': 'Device' if by_device else 'Footprint', 'value': 'dev' if by_device else foot})
        for num, net in on.items():
            e.add('PAD_NET', ['PAD_NET', 'c' + ref, num, 'abc'[int(num) - 1]], {'padNet': net})
            nets.add(net)
    for n in sorted(nets):
        e.add('NET', ['NET', n], {})
    for kind, ident, body in extra:
        e.add(kind, ident, body)
    return e.save(tmp_path / 'b.epcb2')


PARTS = [('U1', 'three', 400, 600, 0, 1, {'1': 'A', '2': 'B', '3': 'GND'}), ('U2', 'three', 1500, 500, 90, 1, {'1': 'B', '2': 'A', '3': 'GND'}),
         ('U3', 'three', 1000, 900, 30, 2, {'1': 'A', '2': 'C', '3': 'GND'}), ('J1', 'plug', 900, 300, 0, 1, {'1': 'C', '2': 'GND'})]


def line(net, layer, *xy, width=10):
    return {'groupId': 0, 'netName': net, 'layerId': layer, 'startX': xy[0], 'startY': xy[1], 'endX': xy[2], 'endY': xy[3], 'width': width}


def at(b, ref, num):
    p = next(p for p in b.pads if (p.ref, p.num) == (ref, num))
    return p.x / MIL, -p.y / MIL


def test_reads_parts_on_both_sides(tmp_path):
    b = Board(board(tmp_path))
    assert b.layers == ['F.Cu', 'B.Cu'] and len(b.pads) == 11
    assert at(b, 'U1', '1') == pytest.approx((360, 630), abs=0.01)
    assert at(b, 'U2', '1') == pytest.approx((1470, 460), abs=0.01)             # 90 degrees counter-clockwise
    # on the bottom: y of the footprint turned over, then the same angle.  As measured in EasyEDA Pro 4.1
    c, s = math.cos(math.radians(30)), math.sin(math.radians(30))
    assert at(b, 'U3', '1') == pytest.approx((1000 - 40 * c + 30 * s, 900 - 40 * s - 30 * c), abs=0.01)
    p = next(p for p in b.pads if (p.ref, p.num) == ('U3', '3'))
    assert p.layers == ('B.Cu',) and p.net == 'GND' and p.shape.area == pytest.approx(1000 * MIL ** 2, rel=1e-3)
    q = p.shape.minimum_rotated_rectangle.exterior.coords
    long = max(zip(q, q[1:]), key=lambda e: math.dist(*e))
    turn = math.degrees(math.atan2(long[0][1] - long[1][1], long[1][0] - long[0][0])) % 180
    assert turn == pytest.approx((90 + 30 - 20) % 180, abs=0.1)
    j = next(p for p in b.pads if (p.ref, p.num) == ('J1', '2'))
    assert set(j.layers) == {'F.Cu', 'B.Cu'} and j.drill > 0


def test_last_record_counts_and_no_body_means_deleted(tmp_path):
    f = board(tmp_path, extra=[('LINE', 'x', line('A', 1, 100, 100, 300, 100)), ('LINE', 'y', line('A', 1, 100, 200, 300, 200)),
                               ('LINE', 'x', line('A', 1, 100, 100, 400, 100)), ('LINE', 'y', None)])
    t, = Board(f).tracks
    assert t.line.length == pytest.approx(300 * MIL, abs=1e-4)


def test_poured_copper_is_in_ten_mil(tmp_path):
    pour = {'netName': 'GND', 'layerId': 1, 'path': [['R', 100, 1100, 200, 200, 0, 0]], 'width': 0, 'order': 0}
    fill = {'pourFill': [{'fill': True, 'strokeWidth': 0, 'path': [[10, 110, 'L', 30, 110, 30, 90, 10, 90, 10, 110]]}]}
    b = Board(board(tmp_path, extra=[('POUR', 'p', pour), ('POURED', ['POURED', 'p'], fill)]))
    assert b.fill('F.Cu', 'GND').area == pytest.approx((200 * MIL) ** 2, rel=1e-3)


def test_unchanged_board_comes_back_byte_for_byte(tmp_path):
    f = board(tmp_path, extra=[('LINE', 'x', line('A', 1, 100, 100, 300, 100)),
                               ('ARC', 'y', {**line('A', 1, 300, 100, 400, 200), 'angle': 90}),
                               ('VIA', 'v', {'netName': 'A', 'ruleName': 'v', 'centerX': 100, 'centerY': 100, 'holeDiameter': 12, 'viaDiameter': 24,
                                             'viaType': 'NORMAL'})])
    out = tmp_path / 'c.epcb2'
    assert easyeda.write_back(f, easyeda.to_kicad(f), out) == {'tracks': [0, 0], 'vias': [0, 0], 'pours': 0}
    assert out.read_bytes() == f.read_bytes()


def test_changes_are_only_added_at_the_end(tmp_path):
    pour = {'netName': 'GND', 'layerId': 1, 'path': [['R', 50, 1150, 1900, 1100, 0, 0]], 'width': 0, 'order': 0}
    fill = {'pourFill': [{'fill': True, 'strokeWidth': 0, 'path': [[10, 110, 'L', 30, 110, 30, 90, 10, 90, 10, 110]]}]}
    f = board(tmp_path, extra=[('LINE', 'x', line('A', 1, 100, 100, 300, 100)), ('POUR', 'p', pour), ('POURED', ['POURED', 'p'], fill)])
    b = Board(f)
    out = tmp_path / 'c.epcb2'
    got = b.save(out, tracks=[('A', 'B.Cu', 0.3, [(2, -2), (4, -2), (5, -3)])], vias=[('A', 2, -2, 0.6, 0.3)], remove=b.tracks)
    assert got == {'tracks': [1, 2], 'vias': [0, 1], 'pours': 1}
    old, new = f.read_text(), out.read_text()
    assert new.startswith(old + '|\n') and not new.endswith('|')
    for l in new.split('\n'):
        easyeda.split(l)
    c = Board(out)
    assert sorted(round(t.line.length, 3) for t in c.tracks) == [1.414, 2.0] and {t.layer for t in c.tracks} == {'B.Cu'}
    assert [(v.net, round(v.x, 3), round(v.y, 3), round(v.size, 3), round(v.drill, 3)) for v in c.vias] == [('A', 2, -2, 0.6, 0.3)]


def test_moved_parts_are_refused(tmp_path):
    f = board(tmp_path)
    (tmp_path / 'm').mkdir()
    ref, foot, x, *rest = PARTS[0]
    moved = board(tmp_path / 'm', parts=[(ref, foot, x + 50, *rest)] + PARTS[1:])
    with pytest.raises(ValueError, match='only tracks and vias'):
        easyeda.write_back(f, easyeda.to_kicad(moved), tmp_path / 'c.epcb2')


def test_writing_over_the_source_keeps_a_copy(tmp_path):
    f = board(tmp_path)
    before = f.read_bytes()
    Board(f).save(f, tracks=[('A', 'F.Cu', 0.3, [(2, -2), (4, -2)])])
    assert (tmp_path / 'b.epcb2.bak').read_bytes() == before and len(Board(f).tracks) == 1


@pytest.mark.parametrize('inner, planes', [((), ()), ((15, 16), (16,))])
def test_autoroute(tmp_path, inner, planes, capsys):
    whole = {'fill': [{'netName': 'GND', 'path': [['R', 20, 1180, 1960, 1160, 0, 0]]}]}
    f = board(tmp_path, inner, planes, extra=[('LAYER_FILL', ['LAYER_FILL', l], whole) for l in planes])
    out = tmp_path / 'r.epcb2'
    assert autoroute.main([str(f), '-o', str(out)]) == 0
    b = Board(out)
    assert b.tracks and all(t.net in ('A', 'B', 'C', 'GND') for t in b.tracks)
    if planes:
        assert 'plane of GND' in capsys.readouterr().out
        assert sum(v.net == 'GND' for v in b.vias) >= 3 and not any(t.layer == 'In2.Cu' for t in b.tracks)
    # a second run finds everything connected and changes nothing
    job = autoroute.Job(Board(out)).run()
    assert not job.new_tracks and not job.new_vias and not job.open


def test_autoroute_keeps_off_keepouts_and_reports_open_nets(tmp_path):
    wall = {'layerId': 12, 'prohibitType': ['TRACK', 'VIA'], 'path': [['R', 270, 300, 60, 300, 0, 0]]}
    parts = [('U1', 'three', 150, 150, 0, 1, {'1': 'A'}), ('U2', 'three', 450, 150, 0, 1, {'1': 'A'})]
    f = board(tmp_path, parts=parts, extra=[('REGION', 'k', wall)], size=(600, 300))
    job = autoroute.Job(Board(f)).run(laps=3)
    assert job.open == [('A', 2)] and not job.near()
    no, = (k[0] for k in job.b.keepouts)
    assert not any(LineString(t[3]).intersects(no) for t in job.new_tracks)


def test_checks_read_easyeda_boards(tmp_path, capsys):
    f = board(tmp_path)
    assert Check(str(f)).b.nets == ['A', 'B', 'C', 'GND']
    out = tmp_path / 'wide.epcb2'
    Board(f).save(f, tracks=[('A', 'F.Cu', 0.1, [(2, -2), (4, -2)])])
    apply_track_widening_to_pcb(f, out)
    assert [round(t.width, 3) for t in Board(out).tracks] == [0.127]


@pytest.mark.parametrize('path', [['R', 900, 700, 200, 60, 0, 30], ['R', 900, 700, 200, 60], [900, 700, 'L', 1100, 700, 1100, 640, 900, 640, 900, 700],
                                  ['CIRCLE', 1000, 670, 60]])
def test_slots_cut_planes_and_stop_tracks(tmp_path, path):
    whole = {'fill': [{'netName': 'GND', 'path': [[20, 20, 'L', 20, 1180, 1970, 1180, 'ARC', -900, 1980, 1170, 'L', 1980, 20, 20, 20]]}]}
    slot = {'layerId': 12, 'netName': '', 'fillStyle': 'SOLID', 'width': 0, 'path': [path]}
    f = board(tmp_path, (15, 16), (16,), extra=[('LAYER_FILL', ['LAYER_FILL', 16], whole), ('FILL', 's', slot)],
              parts=[('U1', 'three', 700, 670, 0, 1, {'1': 'A'}), ('U2', 'three', 1300, 670, 0, 1, {'1': 'A'})])
    b = Board(f)
    middle = Point(1000 * MIL, -670 * MIL)
    assert b.fill('In2.Cu', 'GND').area > 1400 and b.fill('In2.Cu', 'GND').distance(middle) > 0.7
    job = autoroute.Job(b).run()
    assert not job.open and not job.near() and all(LineString(t[3]).distance(middle) > 0.7 for t in job.new_tracks)


def test_a_part_without_footprint_stops_the_router(tmp_path):
    f = board(tmp_path, parts=PARTS + [('U9', 'lost', 1700, 900, 0, 1, {'1': 'A'})])
    with pytest.raises(ValueError, match='U9'):
        autoroute.Job(Board(f))


def test_blind_vias_stop_the_router(tmp_path):
    via = {'netName': 'A', 'ruleName': 'v', 'centerX': 100, 'centerY': 100, 'holeDiameter': 12, 'viaDiameter': 24, 'viaType': 'BLIND'}
    with pytest.raises(ValueError, match='blind'):
        autoroute.Job(Board(board(tmp_path, (15, 16), extra=[('VIA', 'v', via)])))


def test_a_skipped_net_stays_open_even_with_loose_tracks(tmp_path):
    f = board(tmp_path, extra=[('LINE', 'x', line('A', 1, 100, 1100, 300, 1100)), ('LINE', 'y', line('A', 1, 1600, 1100, 1800, 1100))])
    job = autoroute.Job(Board(f), skip=['A']).run()
    assert job.new_tracks and not any(t[0] == 'A' for t in job.new_tracks) and not any(v[0] == 'A' for v in job.new_vias)
    assert not job.open and not job.near()


def test_a_gap_beside_a_plane_is_not_a_connection(tmp_path):
    whole = {'fill': [{'netName': 'GND', 'path': [['R', 20, 1180, 1000, 1160, 0, 0]]}]}
    parts = [('J1', 'plug', 960, 600, 0, 1, {'2': 'GND'}), ('J2', 'plug', 200, 600, 0, 1, {'2': 'GND'})]     # J1's pad starts 10 mil beside the plane
    job = autoroute.Job(Board(board(tmp_path, (15, 16), (16,), parts=parts, extra=[('LAYER_FILL', ['LAYER_FILL', 16], whole)])))
    job.new_tracks, job.new_vias = [], []
    assert job.pieces()['GND'] == 2
    job.run()
    assert job.new_tracks and job.pieces()['GND'] == 1 and not job.open


def test_the_whole_order_on_an_easyeda_board(tmp_path, capsys):
    from pcb_fast_route import flow
    f, out = board(tmp_path), tmp_path / 'out.epcb2'
    (tmp_path / 'c.json').write_text('{"supplies": []}')
    code = flow.main(['run', str(f), str(tmp_path / 'c.json'), '-o', str(out)])
    said = capsys.readouterr().out
    assert code == 0, said
    assert 'passed: owner, supply, fast, quiet, slow, final' in said
    assert out.read_text()[:len(f.read_text())] == f.read_text()                # only added to
    assert list(Check(out).open()) == list(Check(out).short()) == []
    assert flow.main(['check', str(out), str(tmp_path / 'c.json')]) == 0


def test_points_of_a_polygon_pad_count_from_the_footprint(tmp_path):
    f = board(tmp_path)
    text = f.read_text()
    poly = {'padType': 'POLYGON', 'path': [-55, 20, 'L', -25, 20, -25, 40, -55, 40, -55, 20]}       # the same 30 x 20 as pad 1 at -40, 30
    assert json.dumps(rect(30, 20)) in text
    before = {(p.ref, p.num): p.shape for p in Board(f).pads}
    f.write_text(text.replace(json.dumps(rect(30, 20)), json.dumps(poly), 1))
    for p in Board(f).pads:
        assert p.shape.symmetric_difference(before[p.ref, p.num]).area < 1e-3


def test_an_outline_in_two_pieces_is_one_ring(tmp_path):
    f = board(tmp_path)
    lines = [l for l in f.read_text().split('|\n') if '"edge"' not in l]
    for i, path in enumerate(([0, 0, 'L', 2000, 0, 2000, 1200], [2000.1, 1200, 'L', 0, 1200, 0, 0.1])):
        lines.append(json.dumps({'type': 'POLY', 'ticket': 900 + i, 'id': f'e{i}'}) + '||'
                     + json.dumps({'layerId': 11, 'polyType': 'BOARD_OUTLINE', 'path': path, 'width': 10, 'netName': ''}))
    f.write_text('|\n'.join(lines))
    from shapely.ops import polygonize
    rings = list(polygonize(Board(f).edges))
    assert len(rings) == 1 and rings[0].area == pytest.approx(2000 * 1200 * MIL ** 2, rel=1e-3)


def test_the_core_of_an_older_easyeda_board(tmp_path, capsys):
    from pcb_fast_route import flow
    f, old, out = board(tmp_path), tmp_path / 'old.epcb2', tmp_path / 'out.epcb2'
    (tmp_path / 'c.json').write_text('{"supplies": []}')
    assert flow.main(['run', str(f), str(tmp_path / 'c.json'), '-o', str(old)]) == 0
    (tmp_path / 'c.json').write_text('{"supplies": [], "core": {"board": "old.epcb2", "parts": ["U1", "U2"]}}')
    assert flow.main(['run', str(f), str(tmp_path / 'c.json'), '-o', str(out)]) == 0
    said = capsys.readouterr().out
    assert '2 parts of old.epcb2 stay together' in said and 'passed: core, owner' in said
    a, z = ({(round(t.line.length, 2), t.layer) for t in Board(p).of('B')[0]} for p in (old, out))
    assert a == z                                                               # the net between the two, as it was
    (tmp_path / 'two').mkdir()
    moved = board(tmp_path / 'two', parts=[(r, k, x + 50 * (r == 'U2'), *more) for r, k, x, *more in PARTS])
    assert flow.main(['run', str(moved), str(tmp_path / 'c.json'), '-o', str(tmp_path / 'no.epcb2')]) == 1
    assert 'the core wants' in capsys.readouterr().out                          # parts cannot be moved from here
