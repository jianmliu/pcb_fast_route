"""Resistance and current of a routed net: tracks, pads, zone fills and vias of all layers as one sheet model.

  net = NetSheet(board, 'VBAT')
  way = net.between('J1', 'U3')          # parts or (part, pad)
  way.ohm, way.volts(point, layer), way.track_amps(amps), way.via_amps(amps)

Finite differences on a square grid.  Copper that covers a cell's edge only in part carries only that part.
"""
import numpy as np
import shapely
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu
from shapely.geometry import Point

RHO = 1.72e-5               # ohm mm, copper at 20 C
TEMPCO = 0.0039
PLATING = 0.020             # mm of copper in a via


class Open(ValueError):
    """The two ends are not joined by copper."""


class NetSheet:
    def __init__(self, board, net, grid=None, celsius=60.0):
        self.board, self.net = board, net
        tracks, vias, pads = board.of(net)
        self.rho = RHO * (1 + TEMPCO * (celsius - 20))
        shapes = {l: [t.line.buffer(t.width / 2) for t in tracks if t.layer == l]
                  + [p.shape for p in pads if l in p.layers]
                  + [Point(v.x, v.y).buffer(v.size / 2) for v in vias if l in v.layers]
                  + [board.fill(l, net)] for l in board.layers}
        self.copper = {l: shapely.union_all(s) for l, s in shapes.items()}
        self.copper = {l: g for l, g in self.copper.items() if not g.is_empty}
        if not self.copper:
            raise Open(f'{net}: no copper')
        x0, y0, x1, y1 = shapely.union_all(list(self.copper.values())).bounds
        if grid is None:                                        # fine for small nets, at most about 400 000 cells a layer
            grid = min(0.2, max(0.05, ((x1 - x0) * (y1 - y0) / 4e5) ** 0.5))
        self.g = g = grid
        self.x0, self.y0 = x0 - g, y0 - g
        self.nx, self.ny = int((x1 - x0) / g) + 3, int((y1 - y0) / g) + 3
        self.layers = list(self.copper)
        self._build(vias + [p for p in pads if p.plated])       # a plated hole joins the layers as a via does

    def _build(self, vias):
        g, nx, ny = self.g, self.nx, self.ny
        cx, cy = self.x0 + (np.arange(nx) + 0.5) * g, self.y0 + (np.arange(ny) + 0.5) * g
        self.index = {}
        rows, cols, vals, n = [], [], [], 0
        for l in self.layers:
            geom = self.copper[l]
            shapely.prepare(geom)
            sheet = self.board.copper[l] / self.rho             # conductance of a square
            # the part of each cell's four edges that is copper
            off = (np.arange(4) + 0.5) / 4 - 0.5
            ex = np.zeros((ny, nx - 1))
            ey = np.zeros((ny - 1, nx))
            for o in off:
                X, Y = np.meshgrid(cx[:-1] + g / 2, cy + o * g)
                ex += shapely.contains_xy(geom, X, Y)
                X, Y = np.meshgrid(cx + o * g, cy[:-1] + g / 2)
                ey += shapely.contains_xy(geom, X, Y)
            used = np.zeros((ny, nx), bool)
            used[:, :-1] |= ex > 0
            used[:, 1:] |= ex > 0
            used[:-1] |= ey > 0
            used[1:] |= ey > 0
            idx = np.full((ny, nx), -1)
            idx[used] = n + np.arange(used.sum())
            n += int(used.sum())
            self.index[l] = idx
            for c, a, b in ((ex, idx[:, :-1], idx[:, 1:]), (ey, idx[:-1], idx[1:])):
                m = c > 0
                rows.append(a[m])
                cols.append(b[m])
                vals.append(c[m] / 4 * sheet)
        self.vias = []
        for v in vias:
            ls = [l for l in v.layers if l in self.index]
            for a, b in zip(ls, ls[1:]):
                ia, ib = self.cells(a, Point(v.x, v.y).buffer(v.drill / 2 + g)), self.cells(b, Point(v.x, v.y).buffer(v.drill / 2 + g))
                if not len(ia) or not len(ib):
                    continue
                h = max(self.board.height(a, b), 0.05)
                s = np.pi * (v.drill + PLATING) * PLATING / (self.rho * h)
                k = max(len(ia), len(ib))                       # spread over the ring's cells
                ra, rb = np.resize(ia, k), np.resize(ib, k)
                rows.append(ra)
                cols.append(rb)
                vals.append(np.full(k, s / k))
                self.vias.append((v, a, b, ra, rb, s / k))
        r, c, w = np.concatenate(rows), np.concatenate(cols), np.concatenate(vals)
        self.n = n
        self.lap = (coo_matrix((np.concatenate([w, w]), (np.concatenate([r, c]), np.concatenate([r, c]))), (n, n))
                    - coo_matrix((np.concatenate([w, w]), (np.concatenate([r, c]), np.concatenate([c, r]))), (n, n))).tocsr()

    def cells(self, layer, shape):
        """numbers of the cells whose centre lies in the shape (at least the nearest cell)"""
        g, idx = self.g, self.index[layer]
        x0, y0, x1, y1 = shape.bounds
        i0, i1 = max(0, int((x0 - self.x0) / g) - 1), min(self.nx, int((x1 - self.x0) / g) + 2)
        j0, j1 = max(0, int((y0 - self.y0) / g) - 1), min(self.ny, int((y1 - self.y0) / g) + 2)
        if i1 <= i0 or j1 <= j0:
            return np.array([], int)
        X, Y = np.meshgrid(self.x0 + (np.arange(i0, i1) + 0.5) * g, self.y0 + (np.arange(j0, j1) + 0.5) * g)
        sub = idx[j0:j1, i0:i1]
        hit = shapely.contains_xy(shape, X, Y) & (sub >= 0)
        if not hit.any() and (sub >= 0).any():
            c = shape.centroid
            hit = np.where(sub >= 0, np.hypot(X - c.x, Y - c.y), np.inf)
            hit = hit == hit.min()
        return np.unique(sub[hit])

    def ends(self, end):
        """cells of the pads of a part, of (part, pad), or of a list of them"""
        if isinstance(end, list):
            return np.unique(np.concatenate([self.ends(e) for e in end]))
        ref, num = end if isinstance(end, tuple) else (end, None)
        got = [self.cells(l, p.shape) for p in self.board.of(self.net)[2] if p.ref == ref and num in (None, p.num)
               for l in p.layers if l in self.index]
        got = [g for g in got if len(g)]
        if not got:
            raise Open(f'{self.net}: no pad of {end} on this net')
        return np.unique(np.concatenate(got))

    def between(self, a, b):
        return Way(self, self.ends(a), self.ends(b), (a, b))


class Way:
    """1 A from a to b, each end at one potential."""

    def __init__(self, sheet, a, b, names):
        from scipy.sparse.csgraph import connected_components
        self.sheet = s = sheet
        if np.intersect1d(a, b).size:
            raise Open(f'{s.net}: the ends touch')
        _, comp = connected_components(s.lap, directed=False)
        if not np.intersect1d(comp[a], comp[b]).size:
            raise Open(f'{s.net}: no copper from {names[0]} to {names[1]}')
        keep = np.isin(comp, comp[np.concatenate([a, b])])
        fixed = np.zeros(s.n, bool)
        fixed[a] = fixed[b] = True
        free = keep & ~fixed
        v = np.zeros(s.n)
        v[a] = 1.0
        L = s.lap
        v[free] = splu(L[free][:, free].tocsc()).solve(-(L[free][:, a] @ np.ones(len(a))))
        amps = float((L[a] @ v).sum())                          # with 1 V across
        self.ohm = 1 / amps
        self.v = v / amps
        self.v[~keep] = np.nan

    def volts(self, layer, x, y):
        c = self.sheet.cells(layer, Point(x, y).buffer(self.sheet.g * 0.6))
        return float(np.nanmean(self.v[c])) if len(c) else float('nan')

    def track_amps(self, amps=1.0, shortest=0.5):
        """[(track, amps in it)] for the net's tracks, from the voltage along their middle half"""
        s, out = self.sheet, []
        for t in s.board.of(s.net)[0]:
            n = t.line.length
            if n < shortest or t.layer not in s.index:
                continue
            p, q = t.line.interpolate(n / 4), t.line.interpolate(3 * n / 4)
            dv = abs(self.volts(t.layer, p.x, p.y) - self.volts(t.layer, q.x, q.y))
            if dv == dv:
                out.append((t, amps * dv / (s.rho / s.board.copper[t.layer] * (n / 2) / t.width)))
        return out

    def via_amps(self, amps=1.0):
        most = {}
        for v, _, _, ia, ib, w in self.sheet.vias:
            i = abs(float(np.nansum((self.v[ia] - self.v[ib]) * w))) * amps
            most[v] = max(i, most.get(v, 0.0))
        return list(most.items())


def ampacity(width, copper, outer=True, rise=10.0):
    """amps that heat a track by `rise` K, IPC-2221"""
    area = width * copper / 0.0254 ** 2                         # square mils
    return (0.048 if outer else 0.024) * rise ** 0.44 * area ** 0.725


def via_ampacity(drill, rise=10.0):
    return ampacity(np.pi * (drill + PLATING), PLATING, False, rise)
