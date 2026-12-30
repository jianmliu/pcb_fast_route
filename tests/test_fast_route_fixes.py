"""Regression & feature tests for FastRouter fixes (Issues #8 & #9) and Phase-2b detour shortening."""
from types import SimpleNamespace

from pcb_fast_route import fast_route as fr


def _make_mock_route(pads, net_names, planes=None, power_nets=None, board_w=30.0, board_h=30.0):
    nid = {n: i for i, n in enumerate(net_names)}
    d = SimpleNamespace(
        PLANES=planes or {},
        PLANE_SHAPES={},
        PREWIRE={"tracks": [], "vias": []},
        VIA_IN_PAD_OK=set(),
        BOARD_OUTLINE=[(0.0, 0.0), (board_w, 0.0), (board_w, board_h), (0.0, board_h)],
        BOARD_CUTOUTS=[],
        HOLES=[],
        KEEPOUTS=[],
        LAYER_KEEPOUTS=[],
        VIA_KEEPOUTS=[],
        PAIRS=(),
        KICAD_RULES={"min_hole_clearance": 0.20, "min_hole_to_hole": 0.25},
        OPTIMIZE_DETOURS=True,
    )
    pwr = set(power_nets or ())
    return SimpleNamespace(
        D=d,
        BOARD_W=board_w,
        BOARD_H=board_h,
        CLR=0.10,
        TRACK_W=0.10,
        VIA_D=0.50,
        VIA_DRILL=0.30,
        pads=pads,
        net_names=net_names,
        NID=nid,
        POWER_NETS=pwr,
        width=lambda n: 0.25 if n in pwr else 0.10,
        G=0.05,
    )


def _pad(ref, pin, net, x, y, w=0.5, h=0.5, drill=-1.0, shape="rect"):
    # drill < 0 => B.Cu SMD, drill == 0 => F.Cu SMD, drill > 0 => PTH
    return SimpleNamespace(ref=ref, pin=pin, net=net, x=x, y=y, w=w, h=h, drill=drill, shape=shape)


def test_issue9_immediate_via_snap_stub_rollback_preserves_foreign_copper():
    """Exact replay of Issue #9: immediate-via start/end off-grid snap stubs must be stamped (+1)
    when added so rolling back `nid` (-1) never underflows overlapping foreign via-exclusion halos."""
    pads = [
        _pad("U1", "1", "AEC_P4", 5.0, 5.0),
        _pad("U2", "1", "REF_P", 10.0, 10.0),
    ]
    rmod = _make_mock_route(pads, ["AEC_P4", "REF_P"], board_w=26.0, board_h=22.0)
    r = fr.FastRouter(rmod)
    try:
        i, j = r.NID["AEC_P4"], r.NID["REF_P"]
        r.routed_tracks[i] = [(1, [(23.45, 18.55), (24.70, 19.80)], 0.10)]
        r.routed_tracks[j] = [(1, [(22.45, 19.70), (24.00, 19.70), (24.85, 20.55)], 0.10)]
        r.routed_vias[i] = []
        r.routed_vias[j] = []

        r._stamp_net(i, +1)
        r._stamp_net(j, +1)
        # Cell (478, 387) = (23.90, 19.35) is inside AEC_P4's track-to-via keepout, so REF_P cannot drop a via here
        assert r.lib.router_via_free(r.r, 478, 387, j + 1) == 0

        # Force an off-grid start snap on layer 1 followed by an immediate via transition (1,481,384)->(0,481,384)
        r._snap_endpoint = lambda nid, lay, pt: (24.051, 19.20) if lay == 1 else None
        saved_tr = list(r.routed_tracks[i])
        r._add_path(i, [(1, 481, 384), (0, 481, 384), (0, 482, 383)], 0.10)

        # Roll back net `i` exactly as FastRouter rip-up does
        r._stamp_net(i, -1)
        r.routed_tracks[i] = saved_tr
        r.routed_vias[i] = []
        r._stamp_net(i, +1)

        # Foreign AEC_P4 copper MUST still block REF_P's via at (478, 387)!
        assert r.lib.router_via_free(r.r, 478, 387, j + 1) == 0

        # Also test trailing immediate-via end snap rollback symmetry
        r._add_path(i, [(0, 482, 383), (0, 481, 384), (1, 481, 384)], 0.10)
        r._stamp_net(i, -1)
        r.routed_tracks[i] = saved_tr
        r.routed_vias[i] = []
        r._stamp_net(i, +1)
        assert r.lib.router_via_free(r.r, 478, 387, j + 1) == 0
    finally:
        r.lib.router_free(r.r)


def test_issue8_find_blockers_never_returns_plane_nets():
    """Issue #8: pre-tapped PLANES nets (GND/AGND) must never enter `_find_blockers()`, so rip-up never
    passes a multi-hundred-pad ground plane into ordinary web `route_net()`."""
    pads = [
        _pad("U1", "1", "SIG_A", 5.0, 10.0),
        _pad("U2", "1", "SIG_A", 15.0, 10.0),
        _pad("J1", "1", "GND", 10.0, 8.0),
        _pad("J1", "2", "GND", 10.0, 12.0),
        _pad("U3", "1", "SIG_BLK", 10.0, 6.0),
        _pad("U4", "1", "SIG_BLK", 10.0, 14.0),
    ]
    rmod = _make_mock_route(pads, ["SIG_A", "GND", "SIG_BLK"], planes={"GND": "In2.Cu"}, board_w=20.0, board_h=20.0)
    r = fr.FastRouter(rmod)
    try:
        nid_a = r.NID["SIG_A"]
        nid_gnd = r.NID["GND"]
        nid_blk = r.NID["SIG_BLK"]

        # Block SIG_A across all 3 layers with both a pre-tapped GND wall and a normal SIG_BLK wall
        for lay in (0, 1, 2):
            r.routed_tracks[nid_gnd].append((lay, [(9.5, 2.0), (9.5, 18.0)], 0.10))
            r.routed_tracks[nid_blk].append((lay, [(10.5, 2.0), (10.5, 18.0)], 0.10))
        r._stamp_net(nid_gnd, +1)
        r._stamp_net(nid_blk, +1)

        blockers, probe, _, _ = r._find_blockers(nid_a)
        assert probe is not None
        assert nid_blk in blockers
        assert nid_gnd not in blockers, "PLANES net GND leaked into rip-up blockers!"
    finally:
        r.lib.router_free(r.r)


def test_optimize_detours_shortens_frozen_detour():
    """Phase-2b `optimize_detours()` replaces a long multi-via frozen detour with a direct clean trace."""
    pads = [
        _pad("U1", "1", "U0TXD", 4.0, 10.0),
        _pad("U2", "1", "U0TXD", 16.0, 10.0),
    ]
    rmod = _make_mock_route(pads, ["U0TXD"], board_w=24.0, board_h=24.0)
    r = fr.FastRouter(rmod)
    try:
        nid = r.NID["U0TXD"]
        # Seed a huge 38 mm detour with 2 unnecessary vias (lower bound is 12.0 mm)
        r.routed_tracks[nid] = [
            (1, [(4.0, 10.0), (4.0, 20.0)], 0.10),
            (0, [(4.0, 20.0), (16.0, 20.0)], 0.10),
            (1, [(16.0, 20.0), (16.0, 10.0)], 0.10),
        ]
        r.routed_vias[nid] = [(4.0, 20.0), (16.0, 20.0)]
        r._stamp_net(nid, +1)
        assert len(r._net_components(nid)) == 1

        saved_eff = r.optimize_detours(detour_ratio=1.30, min_saving_mm=3.0, rounds=2)
        assert saved_eff >= 24.9
        assert len(r._net_components(nid)) == 1
        assert len(r.routed_vias[nid]) == 0
        new_len = sum(
            ((x2 - x1) ** 2 + (y2 - y1) ** 2) ** 0.5
            for _, pts, _ in r.routed_tracks[nid]
            for (x1, y1), (x2, y2) in zip(pts, pts[1:])
        )
        assert 11.5 <= new_len <= 13.0
    finally:
        r.lib.router_free(r.r)


def _joint(end, width=0.10, other_width=0.10, held=False, **kw):
    """a track going right that ends by one diagonal step on a vertical track of its net"""
    tracks = [(0, 0, [(0.0, 0.0), (1.95, 0.0), end], width), (0, 0, [(2.0, -3.0), (2.0, 3.0)], other_width)]
    return tracks, fr.square_joints(tracks, lambda *a: held, **kw)


def test_diagonal_last_step_is_squared_onto_the_track_it_joins():
    before, after = _joint((2.0, 0.05))
    assert after[0][2] == [(0.0, 0.0), (2.0, 0.0)]
    assert after[1] == before[1]
    back = [(n, l, pts[::-1], w) for n, l, pts, w in before]            # the same with the joint at the track's start
    assert fr.square_joints(back, lambda *a: False)[0][2] == [(2.0, 0.0), (0.0, 0.0)]


def test_square_joints_leaves_everything_else_alone():
    before, after = _joint((2.0, 0.05), held=True)                      # a pad or a via holds the end
    assert after == before
    before, after = _joint((2.0, 0.05), other_width=0.02)               # would put copper where there was none
    assert after == before
    for net, layer in (1, 0), (0, 1):                                   # another net, another layer
        tracks = [before[0], (net, layer) + before[1][2:]]
        assert fr.square_joints(tracks, lambda *a: False) == tracks
    long_step = [(0, 0, [(0.0, 0.0), (1.8, 0.0), (2.0, 0.2)], 0.10), before[1]]
    assert fr.square_joints(long_step, lambda *a: False) == long_step
