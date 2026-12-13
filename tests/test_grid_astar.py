"""Self-contained unit tests for the _grid_astar.c native 45-degree Grid A* kernel."""
import ctypes
import pytest

from pcb_fast_route import load_kernel

WALL = 0xFFFF


@pytest.fixture(scope="module")
def lib():
    c = load_kernel()
    c.router_create.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int]
    c.router_create.restype = ctypes.c_void_p
    c.router_free.argtypes = [ctypes.c_void_p]
    c.router_stamp_stat_box.argtypes = [
        ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ctypes.c_int, ctypes.c_int, ctypes.c_uint16, ctypes.c_int,
    ]
    c.router_dyn_seg.argtypes = [
        ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ctypes.c_uint16, ctypes.c_int,
    ]
    c.router_dyn_via.argtypes = [
        ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ctypes.c_int, ctypes.c_uint16, ctypes.c_int,
    ]
    c.router_via_free.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_uint16]
    c.router_via_free.restype = ctypes.c_int
    c.router_check_seg_conflict.argtypes = [
        ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ctypes.c_int, ctypes.c_int, ctypes.c_uint16,
    ]
    c.router_check_seg_conflict.restype = ctypes.c_int
    c.router_check_via_conflict.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_uint16]
    c.router_check_via_conflict.restype = ctypes.c_int
    c.router_astar.argtypes = [
        ctypes.c_void_p, ctypes.c_uint16,
        ctypes.POINTER(ctypes.c_int32), ctypes.c_int,
        ctypes.POINTER(ctypes.c_int32), ctypes.c_int,
        ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ctypes.c_int, ctypes.c_int,
        ctypes.POINTER(ctypes.c_int32), ctypes.c_int,
    ]
    c.router_astar.restype = ctypes.c_int
    return c


def _astar(lib, r, net_val, srcs, tgts, strict=1, rip_cost=200, via_cost=200, max_iter=50000):
    s = (ctypes.c_int32 * (3 * len(srcs)))(*[v for t in srcs for v in t])
    t = (ctypes.c_int32 * (3 * len(tgts)))(*[v for q in tgts for v in q])
    out = (ctypes.c_int32 * (3 * 4096))()
    n = lib.router_astar(r, net_val, s, len(srcs), t, len(tgts), strict, rip_cost, via_cost, 4, max_iter, 0, out, 4096)
    return [(out[3 * i], out[3 * i + 1], out[3 * i + 2]) for i in range(n)]


def test_45deg_route_around_static_wall(lib):
    r = lib.router_create(60, 60, 2)
    try:
        # Block a vertical wall on layer 0 from y=10..50 at x=30
        lib.router_stamp_stat_box(r, 0, 29, 10, 31, 50, WALL, 0)
        path = _astar(lib, r, 1, [(0, 10, 30)], [(0, 50, 30)], strict=1, via_cost=5000)
        assert len(path) > 10
        assert path[0] == (0, 10, 30) and path[-1] == (0, 50, 30)
        # Must stay on layer 0 and never enter the wall box
        assert all(L == 0 for L, _, _ in path)
        assert not any(29 <= x <= 31 and 10 <= y <= 50 for _, x, y in path)
    finally:
        lib.router_free(r)


def test_multilayer_via_jump_over_wall(lib):
    r = lib.router_create(60, 60, 2)
    try:
        # Full-height wall on layer 0 only -> must drop via to layer 1 and return
        lib.router_stamp_stat_box(r, 0, 29, 0, 31, 59, WALL, 0)
        path = _astar(lib, r, 1, [(0, 10, 30)], [(0, 50, 30)], strict=1, via_cost=50)
        assert path[0] == (0, 10, 30) and path[-1] == (0, 50, 30)
        assert any(L == 1 for L, _, _ in path)
    finally:
        lib.router_free(r)


def test_cauchy_schwarz_multinet_conflict_and_refcount(lib):
    r = lib.router_create(60, 60, 2)
    try:
        # Stamp net 1 segment at y=30
        lib.router_dyn_seg(r, 0, 10, 30, 50, 30, 2, 4, 1, +1)
        # Same net (1) has no conflict; net 2 conflicts
        assert lib.router_check_seg_conflict(r, 0, 30, 20, 30, 40, 1) == 0
        assert lib.router_check_seg_conflict(r, 0, 30, 20, 30, 40, 2) == 1
        # Stamp net 2 overlapping -> both net 1 and net 2 now see a conflict!
        lib.router_dyn_seg(r, 0, 30, 20, 30, 40, 2, 4, 2, +1)
        assert lib.router_check_seg_conflict(r, 0, 10, 30, 50, 30, 1) == 1
        assert lib.router_check_seg_conflict(r, 0, 30, 20, 30, 40, 2) == 1
        # Remove net 2 -> net 1 is clean again (exact ref-counting invariance)
        lib.router_dyn_seg(r, 0, 30, 20, 30, 40, 2, 4, 2, -1)
        assert lib.router_check_seg_conflict(r, 0, 10, 30, 50, 30, 1) == 0
    finally:
        lib.router_free(r)


def test_soft_ripup_probe_and_via_keepout(lib):
    r = lib.router_create(60, 60, 2)
    try:
        # Block all of layer 0 and layer 1 with dynamic net 1
        lib.router_dyn_seg(r, 0, 30, 0, 30, 59, 2, 4, 1, +1)
        lib.router_dyn_seg(r, 1, 30, 0, 30, 59, 2, 4, 1, +1)
        # Strict search for net 2 fails; soft rip-up probe (strict=0) succeeds
        assert _astar(lib, r, 2, [(0, 10, 30)], [(0, 50, 30)], strict=1) == []
        probe = _astar(lib, r, 2, [(0, 10, 30)], [(0, 50, 30)], strict=0, rip_cost=200)
        assert len(probe) > 10 and probe[0] == (0, 10, 30) and probe[-1] == (0, 50, 30)

        # Static SMD via-in-pad WALL blocks router_via_free for every net
        assert lib.router_via_free(r, 15, 15, 2) == 1
        lib.router_stamp_stat_box(r, 0, 13, 13, 17, 17, WALL, 1)
        assert lib.router_via_free(r, 15, 15, 2) == 0
    finally:
        lib.router_free(r)


def test_same_net_via_hole_to_hole_spacing(lib):
    r = lib.router_create(60, 60, 2)
    try:
        # Place a dynamic via for net 1 at (20, 20) with via_rad=10 (0.50 mm hole-to-hole keepout)
        lib.router_dyn_via(r, 20, 20, 6, 10, 1, +1)
        # Same-net fresh via within 0.50 mm MUST be rejected by router_via_free (prevents hole_to_hole & holes_co_located)
        assert lib.router_via_free(r, 20, 20, 1) == 0
        assert lib.router_via_free(r, 24, 20, 1) == 0
        # Outside via_rad=10 (> 0.50 mm) is legal
        assert lib.router_via_free(r, 31, 20, 1) == 1
        # Removing the via restores via_hole_cnt cleanly
        lib.router_dyn_via(r, 20, 20, 6, 10, 1, -1)
        assert lib.router_via_free(r, 20, 20, 1) == 1
    finally:
        lib.router_free(r)
