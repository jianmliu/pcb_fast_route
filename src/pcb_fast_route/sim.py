"""Numbers behind the rules: line impedance and crosstalk from a 2D field solution, supply droop with ngspice.

  line(widths=[0.15, 0.15], gaps=[0.2], h=0.21, er=4.4)     -> Lines with .z0(i), .zdiff(), .C, .L
  droop(regulator, path, caps, step)                        -> lowest voltage at the load, needs ngspice
  supply(board, 'V3V3', 'U3', 'U1')                         -> the path and capacitors of a routed supply

The regulator and the load are assumptions of whoever calls; print them beside the result.
"""
import collections
import math
import re
import shutil
import subprocess
import tempfile

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu

EPS0, MU0, C0 = 8.854e-15, 4e-10 * math.pi, 2.998e11           # F/mm, H/mm, mm/s


# ---- cross-section --------------------------------------------------------------------------------------------------
class Lines:
    def __init__(self, C, Cair):
        self.C, self.L = C, EPS0 * MU0 * np.linalg.inv(Cair)    # F/mm (Maxwell), H/mm

    def z0(self, i=0):
        return math.sqrt(self.L[i, i] / self.C[i, i])

    def zdiff(self, i=0, j=1):
        c = (self.C[i, i] + self.C[j, j]) / 2 - self.C[i, j]
        l = (self.L[i, i] + self.L[j, j]) / 2 - self.L[i, j]
        return 2 * math.sqrt(l / c)

    def delay(self, i=0):
        """seconds per mm"""
        return math.sqrt(self.L[i, i] * self.C[i, i])

    def near_end(self, i, j):
        """share of the aggressor's swing that a long parallel run couples back into a matched victim"""
        return (-self.C[i, j] / self.C[i, i] + self.L[i, j] / self.L[i, i]) / 4

    def far_end(self, i, j, length, rise):
        """share that arrives at the victim's far end: length in mm, rise time in s"""
        return length * self.delay(i) / (2 * rise) * (-self.C[i, j] / self.C[i, i] - self.L[i, j] / self.L[i, i])


def line(widths, gaps, h, er, t=0.035, h2=None, er2=None, mask=0.0, mask_er=3.8, fine=24):
    """Tracks side by side over a ground plane at distance h; h2 = a second plane above (stripline).  mm"""
    s = min([h] + list(widths) + list(gaps)) / fine
    total = sum(widths) + sum(gaps)
    side = max(12 * h, 2 * total)
    xs = _axis([0, total], np.cumsum([0] + [v for p in zip(widths, list(gaps) + [0]) for v in p][:-1]), s, side)
    top = h + t + h2 if h2 else h + t + max(15 * h, 3 * total)
    ys = _axis([0, h + t + 2 * s], [0, h, h + t] + ([h + t + mask] if mask else []) + ([top] if h2 else []), s,
               0 if h2 else top - h - t, low=0)
    xm, ym = (xs[1:] + xs[:-1]) / 2, (ys[1:] + ys[:-1]) / 2
    eps = np.ones((len(ym), len(xm)))
    eps[ym < h] = er
    if h2:
        eps[ym >= h] = er2 or er
    elif mask:
        eps[(ym >= h) & (ym < h + t + mask)] = mask_er
    n = len(widths)
    cond = np.full((len(ys), len(xs)), -1)
    x = 0.0
    for i, w in enumerate(widths):
        cond[np.ix_((ys > h - 1e-9) & (ys < h + t + 1e-9), (xs > x - 1e-9) & (xs < x + w + 1e-9))] = i
        x += w + (gaps[i] if i < n - 1 else 0)
    cond[0] = n
    if h2:
        cond[-1] = n
    else:
        cond[-1] = n                                            # far shield
    cond[:, 0] = cond[:, -1] = n
    return Lines(*(_capacitance(xs, ys, e, cond, n) for e in (eps, np.ones_like(eps))))


def _axis(dense, marks, s, side, low=None):
    """grid lines through all marks, step s in the dense part, growing outwards"""
    a, b = dense
    pts = sorted(set(np.round(list(marks) + [a, b], 9)))
    out = []
    for p, q in zip(pts, pts[1:]):
        k = max(1, math.ceil((q - p) / s - 1e-9))
        out += list(np.linspace(p, q, k + 1)[:-1])
    out.append(pts[-1])
    grow = []
    d, at = s, 0.0
    while at < side:
        at += d
        d *= 1.15
        grow.append(at)
    up = [pts[-1] + g for g in grow]
    down = [] if low is not None else [pts[0] - g for g in reversed(grow)]
    return np.array(down + out + up)


def _capacitance(xs, ys, eps, cond, n):
    dx, dy = np.diff(xs), np.diff(ys)
    ny, nx = cond.shape
    num = np.arange(nx * ny).reshape(ny, nx)
    e = np.pad(eps, 1)                                          # nothing outside
    hx, hy = np.pad(dx, 1), np.pad(dy, 1)
    # flux through the dual cell's faces
    gx = (e[:-1, 1:-1] * hy[:-1, None] / 2 + e[1:, 1:-1] * hy[1:, None] / 2) / dx[None, :]
    gy = (e[1:-1, :-1] * hx[None, :-1] / 2 + e[1:-1, 1:] * hx[None, 1:] / 2) / dy[:, None]
    r = np.concatenate([num[:, :-1].ravel(), num[:-1].ravel()])
    c = np.concatenate([num[:, 1:].ravel(), num[1:].ravel()])
    w = np.concatenate([gx.ravel(), gy.ravel()])
    N = nx * ny
    A = (coo_matrix((np.tile(w, 2), (np.concatenate([r, c]), np.concatenate([r, c]))), (N, N))
         - coo_matrix((np.tile(w, 2), (np.concatenate([r, c]), np.concatenate([c, r]))), (N, N))).tocsr()
    k = cond.ravel()
    free = k < 0
    lu = splu(A[free][:, free].tocsc())
    out = np.zeros((n, n))
    for i in range(n):
        v = (k == i).astype(float)
        v[free] = lu.solve(-(A[free] @ v))
        q = A @ v
        for j in range(n):
            out[j, i] = q[k == j].sum() * EPS0
    return (out + out.T) / 2


# ---- supply ---------------------------------------------------------------------------------------------------------
Regulator = collections.namedtuple('Regulator', 'volts ohm crossover_hz')
Path = collections.namedtuple('Path', 'ohm henry')
Cap = collections.namedtuple('Cap', 'farad esr esl at')         # at: 'source' or 'load'
Step = collections.namedtuple('Step', 'low high rise width')
Droop = collections.namedtuple('Droop', 'steady lowest droop times volts')

_VALUE = re.compile(r'(?<![\w.])(\d*)(?:\.(\d+))?\s*([pnuµμ])(\d*)F?(?![a-zA-Z0-9])', re.I)


def farads(value):
    """'100nF', '4.7 uF 25V', '4u7', 'u1' """
    m = next((m for m in _VALUE.finditer(value) if m[1] or m[4]), None)
    return float(f"{m[1] or 0}.{m[2] or m[4] or 0}") * {'p': 1e-12, 'n': 1e-9}.get(m[3].lower(), 1e-6) if m else None


def supply(board, net, source, load, ground=('GND',), near=15.0, derate=0.6):
    """Path and capacitors of a supply, from the layout.  derate: what is left of a ceramic under its voltage."""
    from .pdn import RHO, NetSheet
    way = NetSheet(board, net).between(source, load)
    outer = board.layers[0]
    h = board.height(*board.layers[:2]) if len(board.layers) > 1 else 1.5
    squares = way.ohm / (RHO * 1.156 / board.copper[outer])     # as if all on an outer layer
    caps = []
    for ref, pads in board.parts.items():
        if not ref.startswith('C') or len(pads) != 2 or {p.net for p in pads} - {net} - set(ground) or pads[0].net == pads[1].net:
            continue
        c = farads(pads[0].value)
        if not c:
            continue
        p = next(p for p in pads if p.net == net)
        d = {k: min(p.shape.distance(q.shape) for q in board.of(net)[2] if q.ref == k) for k in (source, load)}
        k = min(d, key=d.get)
        if d[k] <= near:
            caps.append(Cap(c * (derate if c >= 1e-6 else 1), 0.005 if c >= 1e-6 else 0.02,
                            0.5e-9 + MU0 * h * 2 * (d[k] + 1.0), 'source' if k == source else 'load'))
    return Path(way.ohm, MU0 * h * squares), caps


def droop(regulator, path, caps, step, stop=None):
    """Voltage at the load for a load step.  The regulator is its set voltage behind `ohm` and the inductance that
    gives its loop's crossover with the output capacitors."""
    if not shutil.which('ngspice'):
        raise RuntimeError('ngspice is not installed')
    c = max(sum(k.farad for k in caps), 1e-9)
    lreg = 1 / ((2 * math.pi * regulator.crossover_hz) ** 2 * c)
    damp = 1.2 * math.sqrt(lreg / c)                            # a loop with about 60 degrees of phase margin
    stop = stop or step.width * 1.5 + 1e-4
    deck = ['* supply droop', f'V1 set 0 {regulator.volts}', f'R1 set a {max(regulator.ohm, 1e-6)}', f'L1 a src {lreg}',
            f'R1d a src {damp}', f'R2 src b {max(path.ohm, 1e-6)}', f'L2 b load {max(path.henry, 1e-13)}']
    for i, k in enumerate(caps):
        at = 'src' if k.at == 'source' else 'load'
        deck += [f'RC{i} {at} c{i} {k.esr}', f'LC{i} c{i} d{i} {k.esl}', f'CC{i} d{i} 0 {k.farad}']
    deck += [f'I1 load 0 PULSE({step.low} {step.high} 5e-5 {step.rise} {step.rise} {step.width} 1)', '.end']
    dt = min(step.rise / 4, stop / 5000)
    with tempfile.TemporaryDirectory() as d:
        deck[-1:] = ['.control', 'set wr_singlescale', f'tran {dt} {stop} 0 {max(dt, stop / 20000)}', f'wrdata {d}/out v(load)', 'quit',
                     '.endc', '.end']
        with open(f'{d}/d.cir', 'w') as f:
            f.write('\n'.join(deck) + '\n')
        r = subprocess.run(['ngspice', '-b', f'{d}/d.cir'], capture_output=True, text=True, timeout=300)
        try:
            data = np.loadtxt(f'{d}/out.data' if shutil.os.path.exists(f'{d}/out.data') else f'{d}/out')
        except OSError:
            raise RuntimeError('ngspice: ' + (r.stderr + r.stdout)[-800:]) from None
    t, v = data[:, 0], data[:, 1]
    steady = float(v[t < 4.9e-5][-1])
    return Droop(steady, float(v.min()), steady - float(v.min()), t, v)


if __name__ == '__main__':
    import argparse
    p = argparse.ArgumentParser(description='Impedance of a track or a pair over a plane')
    p.add_argument('--width', type=float, required=True)
    p.add_argument('--gap', type=float)
    p.add_argument('--h', type=float, default=0.2104)
    p.add_argument('--er', type=float, default=4.4)
    p.add_argument('--t', type=float, default=0.035)
    p.add_argument('--mask', type=float, default=0.0)
    a = p.parse_args()
    r = line([a.width] * (2 if a.gap else 1), [a.gap] if a.gap else [], a.h, a.er, a.t, mask=a.mask)
    print(f'Z0 {r.z0():.1f} ohm' + (f', Zdiff {r.zdiff():.1f} ohm' if a.gap else '') + f', delay {r.delay() * 1e12:.2f} ps/mm')
