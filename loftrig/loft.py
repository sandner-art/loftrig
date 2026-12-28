# SPDX-License-Identifier: GPL-3.0-or-later
"""Spine + stations loft: stations become edge loops, parameters interpolate monotonically between stations,
end caps are quad grids reached through transition loops (no fans, no n-gons)."""
import math
import bmesh
from mathutils import Vector
from . import profiles as PR
from .spine import Spine, catmull

PARAMS = ('sx', 'sy', 'twist', 'ox', 'oy', 'blend')


def pchip(xs, ys):
    """Monotone cubic (Fritsch-Carlson) interpolator; holds the end values outside the range."""
    n = len(xs)
    if n == 1:
        return lambda x: ys[0]
    h = [xs[i + 1] - xs[i] for i in range(n - 1)]
    d = [(ys[i + 1] - ys[i]) / h[i] if h[i] > 0 else 0.0 for i in range(n - 1)]
    m = [d[0]] + [0.0 if d[i - 1] * d[i] <= 0 else 3 * (h[i - 1] + h[i]) / ((2 * h[i] + h[i - 1]) / d[i - 1] + (h[i] + 2 * h[i - 1]) / d[i])
                  for i in range(1, n - 1)] + [d[-1]]

    def f(x):
        if x <= xs[0]:
            return ys[0]
        if x >= xs[-1]:
            return ys[-1]
        i = max(k for k in range(n - 1) if xs[k] <= x)
        if h[i] <= 0:
            return ys[i]
        s = (x - xs[i]) / h[i]
        return ((2 * s ** 3 - 3 * s * s + 1) * ys[i] + (s ** 3 - 2 * s * s + s) * h[i] * m[i] + (-2 * s ** 3 + 3 * s * s) * ys[i + 1]
                + (s ** 3 - s * s) * h[i] * m[i + 1])
    return f


def default_station(t, **kw):
    s = dict(t=t, sx=1.0, sy=1.0, twist=0.0, ox=0.0, oy=0.0, blend=0.0)
    s.update(kw)
    return s


class Loft:
    """Evaluates a spec dict: spine (points), up, lock (optional fixed section normal), profile_a / profile_b (dense 2D),
    closed, symmetric, points, curvature, stations, segments, cap_start / cap_end (OPEN|FLAT|DOME), cap_depth, support."""

    def __init__(self, spec):
        self.spec = spec
        self.spine = Spine(spec['spine'], spec.get('up', (0, 0, 1)), closed=spec.get('closed_spine', False))
        self.closed = spec.get('closed', True)
        N = int(spec.get('points', 32))
        cur = spec.get('curvature', 0.6)
        if self.closed:
            N += N % 2
            if spec.get('template') == 'WING' and 'max_density' not in spec and N > 32:
                spec = dict(spec, max_density=_ladder_density(spec, N, cur))    # 0.8: thin sections pick the density whose ladder rungs line up
                self.spec = spec
            PR.MAX_DENSITY = spec.get('max_density', 0.0)        # 0 = no cap (cars use 4: no near-coincident points)
            try:
                self.A = PR.resample_closed(spec['profile_a'], N, spec.get('symmetric', False), cur)
                self.B = PR.resample_closed(spec['profile_b'], N, spec.get('symmetric', False), cur) if spec.get('profile_b') else self.A
            finally:
                PR.MAX_DENSITY = 0.0
        else:
            self.A = PR.resample_open(spec['profile_a'], N, cur)
            self.B = PR.resample_open(spec['profile_b'], N, cur) if spec.get('profile_b') else self.A
        if spec.get('character_mode') == 'SUPPORT' and spec.get('creases') and self.closed:
            # support-loop character lines: two extra profile points hug each chosen point (no crease weights needed)
            gap = spec.get('support_gap_profile', 0.18)
            idx = sorted({int(c['index']) % N for c in spec['creases']}, reverse=True)

            def hug(P):
                P = list(P)
                for k in idx:
                    p, a, b = P[k], P[(k - 1) % len(P)], P[(k + 1) % len(P)]
                    after = (p[0] + (b[0] - p[0]) * gap, p[1] + (b[1] - p[1]) * gap)
                    before = (p[0] + (a[0] - p[0]) * gap, p[1] + (a[1] - p[1]) * gap)
                    P[k + 1:k + 1] = [after]
                    P[k:k] = [before]
                return P
            self.A, self.B = hug(self.A), hug(self.B)
            N = len(self.A)
        self.N = N
        st = sorted(spec['stations'], key=lambda s: s['t'])
        if spec.get('symmetric') and self.closed and spec.get('mirror_lock', True):
            # 0.15: a mirror-symmetric rig stays X-mirror exact: no twist (roll) and no sideways offset at any station
            st = [dict(s, twist=0.0, ox=0.0) for s in st]
        self.stations = st
        ts = [s['t'] for s in st]
        self.f = {p: pchip(ts, [s.get(p, 0.0 if p not in ('sx', 'sy') else 1.0) for s in st]) for p in PARAMS}
        # 0.16: per-station shape offsets (radial factor per ring vertex, from Sync Stations from Mesh in shape mode);
        # stations without one count as zero; linear in t between stations; ignored when the point count changed
        self.shapes = [(s['t'], list(s['shape'])) for s in st if isinstance(s.get('shape'), (list, tuple)) and len(s['shape']) == N]
        if self.shapes:
            self._shape_ts = [(s['t'], (list(s['shape']) if isinstance(s.get('shape'), (list, tuple)) and len(s['shape']) == N else None)) for s in st]
        lock = spec.get('lock')
        self.lock = Vector(lock).normalized() if lock else None
        self.xf = spec.get('_matrix')        # 0.18: object transform; the loft is evaluated locally and its points are transformed

    def world_at(self, t):
        """0.18: spine position and unit tangent at t with the object transform applied."""
        P, T, _, _ = self.spine.at(t)
        if self.xf is None:
            return P, T
        return self.xf @ P, (self.xf.to_3x3() @ T).normalized()

    @property
    def scale(self):
        """Mean scale of the object transform (1 without one)."""
        return 1.0 if self.xf is None else abs(self.xf.to_3x3().determinant()) ** (1.0 / 3.0)

    def frame(self, t):
        P, T, N, S = self.spine.at(t)
        if self.lock is None and self.spec.get('symmetric') and not self.spine.closed and self.spec.get('frame', 'UP') == 'UP':
            # 0.15: roll-free frame for symmetric rigs: section up = the rig's up axis projected off the tangent, so
            # ring vertex 0 stays on the symmetry plane and loops never spiral, even on a 3D spine
            up = Vector(self.spec.get('up', (0, 0, 1)))
            n_ = up - up.dot(T) * T
            if n_.length > 0.3:
                N = n_.normalized()
                S = N.cross(T)
            return P, T, N, S
        if self.lock is not None:
            Tl = self.lock
            up = Vector(self.spec.get('up', (0, 0, 1)))
            N = (up - up.dot(Tl) * Tl).normalized()
            S = N.cross(Tl)
        return P, T, N, S

    def section2d(self, t):
        v = {p: self.f[p](t) for p in PARAMS}
        b = max(0.0, min(1.0, v['blend']))
        c, s = math.cos(math.radians(v['twist'])), math.sin(math.radians(v['twist']))
        out = []
        sh = self.shape_at(t) if self.shapes else None
        for k, ((ax, ay), (bx, by)) in enumerate(zip(self.A, self.B)):
            f = 1.0 + (sh[k] if sh else 0.0)
            x = (ax + (bx - ax) * b) * v['sx'] * f
            y = (ay + (by - ay) * b) * v['sy'] * f
            out.append((x, y))
        return out, v, (c, s)

    def shape_at(self, t):
        st = self._shape_ts
        if t <= st[0][0]:
            return st[0][1] or [0.0] * self.N
        for (t0, a), (t1, b) in zip(st, st[1:]):
            if t0 <= t <= t1:
                f = (t - t0) / max(1e-9, t1 - t0)
                a = a or [0.0] * self.N; b = b or [0.0] * self.N
                return [x + (y - x) * f for x, y in zip(a, b)]
        return st[-1][1] or [0.0] * self.N

    def to3d(self, t, pts2d, z=0.0, axial=None):
        P, T, N, S = self.frame(t)
        v = {p: self.f[p](t) for p in ('twist', 'ox', 'oy')}
        c, s = math.cos(math.radians(v['twist'])), math.sin(math.radians(v['twist']))
        ax = axial if axial is not None else T
        out = [P + S * (x * c - y * s + v['ox']) + N * (x * s + y * c + v['oy']) + ax * z for x, y in pts2d]
        return out if self.xf is None else [self.xf @ p for p in out]

    def ring(self, t):
        return self.to3d(t, self.section2d(t)[0])

    def samples(self, t_start=None):
        st = self.stations
        segspec = self.spec.get('segments', 4)
        ts, rows = [], []
        for i in range(len(st) - 1):
            a, b = st[i]['t'], st[i + 1]['t']
            if segspec == 'AUTO' or (isinstance(segspec, (int, float)) and segspec <= 0):
                # square-ish cells: span length / mean ring edge length at the span's middle
                ring = self.ring((a + b) / 2)
                edge = sum((ring[k] - ring[k - 1]).length for k in range(len(ring))) / len(ring) / self.scale
                seg = max(1, round((b - a) * self.spine.length / max(edge, 1e-6) * self.spec.get('density', 1.0)))
            else:
                seg = max(1, int(segspec))
            for k in range(seg):
                if k == 0:
                    rows.append(len(ts))
                ts.append(a + (b - a) * k / seg)
        rows.append(len(ts))
        ts.append(st[-1]['t'])
        if self.spine.closed:
            self.station_ts = [x['t'] for x in st]
            return ts[:-1]
        if self.spec.get('support', True) and self.closed and len(ts) > 2:
            sup = self.spec.get('support_gap', 0.25)
            if self.spec.get('cap_end', 'DOME') != 'OPEN':
                ts.insert(len(ts) - 1, ts[-1] - (ts[-1] - ts[-2]) * sup)
            if self.spec.get('cap_start', 'DOME') != 'OPEN' and t_start is None:
                ts.insert(1, ts[0] + (ts[1] - ts[0]) * sup)
        fixed = set()
        for yv in self.spec.get('extra_y', []):          # zone boundaries: a row exactly at each y
            lo_, hi_ = 0.0, 1.0
            ya, yb = self.spine.at(0.0)[0].y, self.spine.at(1.0)[0].y
            if not (min(ya, yb) < yv < max(ya, yb)):
                continue
            s_ = 1.0 if yb > ya else -1.0
            for _ in range(40):
                mid = 0.5 * (lo_ + hi_)
                if (self.spine.at(mid)[0].y - yv) * s_ < 0:
                    lo_ = mid
                else:
                    hi_ = mid
            tv = 0.5 * (lo_ + hi_)
            k = min(range(1, len(ts) - 1), key=lambda q: abs(ts[q] - tv)) if len(ts) > 2 else None
            if k is None:
                continue
            gap = min(ts[k + 1] - ts[k], ts[k] - ts[k - 1])
            if (abs(ts[k] - tv) < 0.4 * gap or abs(ts[k] - tv) < 1e-4) and ts[k] not in fixed:
                ts[k] = tv
            elif ts[k] in fixed and abs(ts[k] - tv) < 0.25 * gap:
                continue                                  # two boundaries this close share one row (no sliver cells)
            elif abs(ts[k] - tv) > 1e-6:
                ts.insert(k + (1 if tv > ts[k] else 0), tv)
            fixed.add(tv)
        ts = sorted(ts)
        if t_start is not None:
            ts = [t_start] + [t for t in ts if t > t_start + 1e-4]
        self.station_ts = [s['t'] for s in st]
        return ts

    def rings(self, t_start=None):
        ts = self.samples(t_start)
        return ts, [self.ring(t) for t in ts]

    # ---------------------------------------------------------------- caps
    def cap(self, t, outward, depth_frac, kind):
        """Quad cap for the ring at t. Returns (inner loops as 3D lists [transition..., rect boundary], grid nodes dict, a, b)."""
        pts, v, _ = self.section2d(t)
        N = len(pts)
        cx, cy = PR.centroid(pts)
        x0, x1, y0, y1 = PR.bbox(pts)
        w, h = x1 - x0, y1 - y0
        half = N // 2
        best = None
        for a in range(2, half, 2):
            b = half - a
            if b < 1:
                continue
            err = abs(math.log((a / b) / max(1e-6, w / h)))
            if best is None or err < best[0]:
                best = (err, a, b)
        _, a, b = best
        style = self.spec.get('cap_style', 'AUTO')
        if style == 'LADDER' or (style == 'AUTO' and min(w, h) / max(w, h) < self.spec.get('thin_ratio', 0.3)):
            return self._ladder_cap(t, outward, depth_frac, kind, pts, w, h)
        walk = [(i, b) for i in range(a // 2, a)] + [(a, j) for j in range(b, 0, -1)] + [(i, 0) for i in range(a, 0, -1)] + \
               [(0, j) for j in range(0, b)] + [(i, b) for i in range(0, a // 2)]
        shrink = self.spec.get('cap_shrink', 0.55)
        W, H = w * shrink, h * shrink
        rectish = 1.0 if min(w, h) / max(w, h) >= 0.3 else 0.0
        node = {}
        for k, p in zip(walk, pts):
            rx, ry = cx - W / 2 + W * k[0] / a, cy - H / 2 + H * k[1] / b
            sx_, sy_ = cx + (p[0] - cx) * shrink, cy + (p[1] - cy) * shrink
            node[k] = (sx_ + (rx - sx_) * rectish, sy_ + (ry - sy_) * rectish)
        for i in range(1, a):                       # Coons (transfinite) interior from the shrunk boundary
            for j in range(1, b):
                u, w_ = i / a, j / b
                B, T_, L_, R_ = node[(i, 0)], node[(i, b)], node[(0, j)], node[(a, j)]
                c00, ca0, c0b, cab = node[(0, 0)], node[(a, 0)], node[(0, b)], node[(a, b)]
                node[(i, j)] = tuple((1 - w_) * B[q] + w_ * T_[q] + (1 - u) * L_[q] + u * R_[q]
                                     - ((1 - u) * (1 - w_) * c00[q] + u * (1 - w_) * ca0[q] + (1 - u) * w_ * c0b[q] + u * w_ * cab[q])
                                     for q in (0, 1))
        rect = [node[k] for k in walk]
        m = self.spec.get('cap_loops', 2)
        depth = depth_frac * min(w, h) if kind == 'DOME' else 0.0
        lps = []
        for k in range(1, m + 1):
            s = k / (m + 1)
            lps.append([(p[0] + (q[0] - p[0]) * s, p[1] + (q[1] - p[1]) * s) for p, q in zip(pts, rect)])
        it = self.spec.get('cap_relax', 60)
        if it:
            lps, node = _relax_cap(pts, lps, node, walk, a, b, it)
        loops = []
        for k, lp in enumerate(lps, 1):
            e = k / (m + 1) * 0.5
            loops.append(self.to3d(t, lp, depth * math.sin(e * math.pi / 2), outward))
        g3 = {}
        for (i, j), (x, y) in node.items():
            r = max(abs(i - a / 2) / (a / 2), abs(j - b / 2) / (b / 2))
            e = 0.5 + 0.5 * (1 - r)
            g3[(i, j)] = self.to3d(t, [(x, y)], depth * math.sin(e * math.pi / 2), outward)[0]
        quads = [((i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)) for i in range(a) for j in range(b)]
        return loops, g3, walk, quads


def _relax_cap(pts, lps, node, walk, a, b, iters, lam=0.6, wt1=0.05):
    """Corner relaxation of a cap in 2D: umbrella smoothing of the transition loops and grid nodes with the
    section outline fixed (a Tutte-style embedding keeps every quad convex for a convex outline)."""
    N, m = len(pts), len(lps)
    rings = [list(pts)] + [list(l) for l in lps]
    nd = dict(node)
    wk = {k: i for i, k in enumerate(walk)}
    for _ in range(iters):
        new_r = [rings[0]]
        for r in range(1, m + 1):
            row = []
            for i in range(N):
                wt = wt1 if r == 1 else 1.0          # the ring next to the outline stays radial (no slivers at dense points)
                nb = [(rings[r][i - 1], wt), (rings[r][(i + 1) % N], wt), (rings[r - 1][i], 1.0),
                      (rings[r + 1][i] if r < m else nd[walk[i]], 1.0)]
                p = rings[r][i]
                sw = sum(q[1] for q in nb)
                mx_, my_ = sum(q[0][0] * q[1] for q in nb) / sw, sum(q[0][1] * q[1] for q in nb) / sw
                row.append((p[0] + lam * (mx_ - p[0]), p[1] + lam * (my_ - p[1])))
            new_r.append(row)
        new_n = {}
        for (i, j), p in nd.items():
            nb = [nd[(i2, j2)] for i2, j2 in ((i - 1, j), (i + 1, j), (i, j - 1), (i, j + 1)) if 0 <= i2 <= a and 0 <= j2 <= b]
            if (i, j) in wk:
                nb.append(rings[m][wk[(i, j)]])
            mx_, my_ = sum(q[0] for q in nb) / len(nb), sum(q[1] for q in nb) / len(nb)
            new_n[(i, j)] = (p[0] + lam * (mx_ - p[0]), p[1] + lam * (my_ - p[1]))
        rings, nd = new_r, new_n
    return rings[1:], nd


def _ladder_cap_impl(self, t, outward, depth_frac, kind, pts, w, h):
    """Thin sections (aerofoils, plates): transition loops squeeze the thickness towards the mean line, then a ladder
    of rungs joins upper and lower points (no slivers; 4 valence-3 verts at the leading and trailing edge)."""
    N = len(pts)
    q = min(range(N), key=lambda k: pts[k][0])           # leading-edge point
    rung = [((q - k) % N, (q + 1 + k) % N) for k in range(N // 2)]
    mid = {}
    for u, l in rung:
        cyv = 0.5 * (pts[u][1] + pts[l][1])
        mid[u] = mid[l] = cyv
    depth = depth_frac * h * 2.0 if kind == 'DOME' else 0.0
    m = self.spec.get('cap_loops', 2)
    loops = []
    for k in range(1, m + 1):
        f = k / m
        sq = 1.0 - 0.6 * f
        sxq = 1.0 - self.spec.get('ladder_inset', 0.12) * f * min(1.0, 4 * h / w + 0.25)
        xc = 0.5 * (min(p[0] for p in pts) + max(p[0] for p in pts))
        lp = [(xc + (x - xc) * sxq, mid[i] + (y - mid[i]) * sq) for i, (x, y) in enumerate(pts)]
        loops.append(self.to3d(t, lp, depth * math.sin(f * math.pi / 2), outward))
    quads = [(('L', rung[k][0]), ('L', rung[k + 1][0]), ('L', rung[k + 1][1]), ('L', rung[k][1])) for k in range(len(rung) - 1)]
    return loops, {}, None, quads


Loft._ladder_cap = _ladder_cap_impl


def attach_cap(bm, edge, capdata, mx=None, order=None, side=0):
    """Adds a cap patch to an existing ring of BMVerts. capdata = (loops, inner, last_keys, quads) from Loft.cap."""
    loops, inner, last_keys, quads = capdata
    tf = mx or (lambda v: v)
    N = len(edge)
    ordr = order or list(range(N))
    gv = {k: bm.verts.new(tf(p)) for k, p in inner.items()}
    chain = [edge]
    for lp in loops:
        chain.append([bm.verts.new(tf(lp[o])) for o in ordr])
    if last_keys is not None:
        chain.append([gv[last_keys[o]] for o in ordr])
    ct = bm.faces.layers.int.get('lr_cap') or bm.faces.layers.int.new('lr_cap')
    for L0, L1 in zip(chain, chain[1:]):
        for i in range(N):
            f_ = bm.faces.new((L0[i], L0[(i + 1) % N], L1[(i + 1) % N], L1[i]))
            f_[ct] = side * 100000 + 10000 + ordr[i]
    inv = {o: k for k, o in enumerate(ordr)}
    last = chain[-1]

    def V(key):
        return last[inv[key[1]]] if isinstance(key[0], str) else gv[key]
    for qd in quads:
        f_ = bm.faces.new(tuple(V(k) for k in qd))
        if not isinstance(qd[0][0], str):
            f_[ct] = side * 100000 + 20000 + qd[0][0] * 100 + qd[0][1]
        else:
            f_[ct] = side * 100000 + 30000
    return chain


def build_bmesh(loft, *a, **kw):
    """Returns (bm, grid, ts), see _build_bmesh. A loft with an object transform is built locally, then transformed."""
    xf, loft.xf = loft.xf, None
    try:
        bm, grid, ts = _build_bmesh(loft, *a, **kw)
    finally:
        loft.xf = xf
    if xf is not None:
        bm.transform(xf)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
        bm.normal_update()
    return bm, grid, ts


def _build_bmesh(loft, t_start=None, cap_start=None, cap_end=None, rings=None, skip=None):
    """Returns (bm, grid, ts) where grid[row][i] are the tube BMVerts. skip: set of (row, i) cells to leave out."""
    spec = loft.spec
    cs = cap_start if cap_start is not None else spec.get('cap_start', 'DOME')
    ce = cap_end if cap_end is not None else spec.get('cap_end', 'DOME')
    if rings is None:
        ts, rings = loft.rings(t_start)
    else:
        ts = rings[0]
        rings = rings[1]
    if spec.get('belt_snap') and loft.closed:
        rings = snap_belt(spec, rings)
    bm = bmesh.new()
    # 0.15: station number (station index + 1; 0 = none) and ring index per vertex, stored as mesh attributes
    # ('lr_station', 'lr_ring') so each station's loop can be found, selected and read back reliably
    sl = bm.verts.layers.int.new('lr_station')
    rl = bm.verts.layers.int.new('lr_ring')
    grid = [[bm.verts.new(p) for p in r] for r in rings]
    N = len(rings[0])
    sts = getattr(loft, 'station_ts', None) or [s_['t'] for s_ in loft.stations]
    for j, row in enumerate(grid):
        tj = ts[j] if j < len(ts) else None
        k = next((q for q, tv in enumerate(sts) if tj is not None and abs(tv - tj) < 1e-6), -1)
        for i, v in enumerate(row):
            v[sl] = (loft.stations[k].get('idx', k) if k >= 0 else -1) + 1     # 0.18: 'idx' = place in the rig's own list; 1-based: 0 = not on a station loop (caps, joins, rows between stations)
            v[rl] = i
    closed = loft.closed
    skip = skip or set()
    R = len(grid)
    wrap = loft.spine.closed
    for j in range(R if wrap else R - 1):
        for i in range(N if closed else N - 1):
            if (j, i) in skip:
                continue
            i2 = (i + 1) % N
            j2 = (j + 1) % R
            bm.faces.new((grid[j][i], grid[j][i2], grid[j2][i2], grid[j2][i]))
    if closed and wrap:
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    elif closed:
        for which, kind in (('start', cs), ('end', ce)):
            if kind == 'OPEN':
                continue
            t = ts[0] if which == 'start' else ts[-1]
            _, T, _, _ = loft.spine.at(t)
            outward = -T if which == 'start' else T
            edge = grid[0] if which == 'start' else grid[-1]
            attach_cap(bm, edge, loft.cap(t, outward, spec.get('cap_depth', 0.35), kind), side=1 if which == 'start' else 2)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    if spec.get('character_mode', 'CREASE') == 'CREASE':
        apply_creases(bm, grid, spec.get('creases', []), wrap)
    bm.normal_update()
    return bm, grid, ts


def apply_creases(bm, grid, creases, wrap=False):
    """Character lines: crease the longitudinal edges at chosen profile point indices (Subdivision keeps them sharp)."""
    if not creases:
        return 0
    lay = bm.edges.layers.float.get('crease_edge') or bm.edges.layers.float.new('crease_edge')
    n = 0
    R = len(grid)
    for c in creases:
        i, w = int(c['index']) % len(grid[0]), float(c.get('weight', 0.8))
        for j in range(R if wrap else R - 1):
            e = bm.edges.get((grid[j][i], grid[(j + 1) % R][i]))
            if e:
                e[lay] = w
                n += 1
    return n


def revolve(meridian, segments=32, axis_dir=(0, 1, 0), origin=(0, 0, 0), points=24):
    """Surface of revolution of a closed meridian (r, a) loop: torus topology, all quads (nacelles, intakes, rings).
    The meridian is resampled quad-friendly; r is the radius, a the position along the axis."""
    mer = PR.resample_closed(meridian, points, False, 0.6, centre=False)
    bm = bmesh.new()
    ax = Vector(axis_dir).normalized()
    u = ax.orthogonal().normalized()
    v = ax.cross(u)
    o = Vector(origin)
    grid = []
    for k in range(segments):
        ang = 2 * math.pi * k / segments
        d = u * math.cos(ang) + v * math.sin(ang)
        grid.append([bm.verts.new(o + d * r + ax * a) for r, a in mer])
    M = len(mer)
    for k in range(segments):
        for i in range(M):
            bm.faces.new((grid[k][i], grid[k][(i + 1) % M], grid[(k + 1) % segments][(i + 1) % M], grid[(k + 1) % segments][i]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.normal_update()
    return bm, grid


def _cr(p0, p1, p2, p3, s):
    return 0.5 * ((2 * p1) + (-p0 + p2) * s + (2 * p0 - 5 * p1 + 4 * p2 - p3) * s * s + (-p0 + 3 * p1 - 3 * p2 + p3) * s ** 3)


def snap_belt(spec, rings):
    """0.8: one profile column (and its mirror) slides along the section (Catmull-Rom through its neighbours) to sit exactly
    at the beltline height in the door / DLO rows, tapering off over 0.3 m outside them. The column is stored as
    spec['_belt_col'] so zones (DLO base) and panels (belt cut) use it: the beltline hard point moves the glass 1:1."""
    b = spec['belt_snap']
    zb = b['z']
    N = len(rings[0])
    ys = [sum(p.y for p in r) / N for r in rings]
    j0 = min(range(len(rings)), key=lambda j: abs(ys[j] - b['ref_y']))
    ref = rings[j0]
    crease = {int(c['index']) % N for c in spec.get('creases', [])}
    if spec.get('character_mode') == 'SUPPORT':
        crease = set()                                   # indices shift with hug points: avoid the 3 densest columns instead
        for k in range(N):
            if (ref[k] - ref[k - 1]).length < 0.35 * (ref[(k + 1) % N] - ref[k]).length or (ref[(k + 1) % N] - ref[k]).length < 0.35 * (ref[k] - ref[k - 1]).length:
                crease |= {k - 1, k, (k + 1) % N}
    side = [k for k in range(2, N // 2 - 1) if ref[k].x > 0 and k not in crease and (N - k) % N not in crease]
    if not side:
        return rings
    kb = min(side, key=lambda k: abs(ref[k].z - zb))
    spec['_belt_col'] = kb
    out = []
    for j, r in enumerate(rings):
        y = ys[j]
        w = 1.0 if b['y0'] <= y <= b['y1'] else max(0.0, 1.0 - min(abs(y - b['y0']), abs(y - b['y1'])) / 0.3)
        r = list(r)
        if w > 0:
            for k in (kb, N - kb):
                P = [r[(k + d) % N] for d in (-2, -1, 0, 1, 2)]
                best = None
                for seg, (a, c, d_, e) in enumerate(((P[0], P[1], P[2], P[3]), (P[1], P[2], P[3], P[4]))):
                    za, zc = c.z, d_.z
                    if (za - zb) * (zc - zb) <= 0 and abs(zc - za) > 1e-9:
                        lo, hi = 0.0, 1.0
                        for _ in range(30):
                            m = 0.5 * (lo + hi)
                            if (_cr(a, c, d_, e, m).z - zb) * (za - zb) > 0:
                                lo = m
                            else:
                                hi = m
                        s_ = 0.5 * (lo + hi)
                        s_ = max(0.2, s_) if seg == 0 else min(0.8, s_)     # stay clear of the neighbours
                        best = _cr(a, c, d_, e, s_)
                        break
                if best is not None:
                    r[k % N] = r[k % N].lerp(best, w)
        out.append(r)
    return out


def _ladder_density(spec, N, cur):
    """Thin-section (ladder cap) quality: upper and lower points joined by a rung should share their chordwise position.
    Returns the density cap (0 = none) with the smallest worst rung mismatch."""
    best = (9.0, 0.0)
    for md in (0.0, 4.0, 6.0, 3.0, 8.0):
        PR.MAX_DENSITY = md
        try:
            A = PR.resample_closed(spec['profile_a'], N, spec.get('symmetric', False), cur)
        finally:
            PR.MAX_DENSITY = 0.0
        xs = [p[0] for p in A]
        ch = max(xs) - min(xs)
        q = min(range(N), key=lambda k: xs[k])
        mis = max(abs(xs[(q - k) % N] - xs[(q + 1 + k) % N]) for k in range(N // 2)) / max(ch, 1e-9)
        if mis < best[0] - 1e-9:
            best = (mis, md)
    return best[1]
