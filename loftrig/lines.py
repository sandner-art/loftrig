# SPDX-License-Identifier: GPL-3.0-or-later
"""0.19: bodies from design lines.

A body is a net: stations (nose to tail) x lines (top centre to bottom centre, one half). Every net point is a place the
finished surface passes through, so a fender crown, a bonnet valley, a waist or a shoulder is simply a line with its own
path. The loft in loft.py scales one section along the body and cannot do that.

* Net.build    rows and columns between the net points (smooth curves), mirrored, with quad grids at nose and tail
* Mesh.fit     moves the cage so that its subdivision LIMIT surface passes through the wanted points
* Mesh.opening cuts an outline (window, lamp, grille, vent, cockpit) into a patch of cells: quads only, on the old surface
* fan          sections turned round an axis: a fender built round its wheel

Units are metres, the nose points to -Y, Z is up. numpy and mathutils only."""
import math
import numpy as np
from mathutils.bvhtree import BVHTree
from mathutils import Vector


# ------------------------------------------------------------------ curves
def spline(ts, P, t):
    """Natural cubic spline through P (n, k) at parameters ts, read at t (m,)."""
    ts, P, t = np.asarray(ts, float), np.asarray(P, float), np.atleast_1d(np.asarray(t, float))
    n = len(ts)
    if n == 2:
        f = (t - ts[0]) / (ts[1] - ts[0])
        return P[0] + f[:, None] * (P[1] - P[0])
    h = np.diff(ts)
    A = np.zeros((n, n)); r = np.zeros_like(P)
    A[0, 0] = A[-1, -1] = 1.0
    for i in range(1, n - 1):
        A[i, i - 1:i + 2] = h[i - 1], 2 * (h[i - 1] + h[i]), h[i]
        r[i] = 6 * ((P[i + 1] - P[i]) / h[i] - (P[i] - P[i - 1]) / h[i - 1])
    M = np.linalg.solve(A, r)
    k = np.clip(np.searchsorted(ts, t, 'right') - 1, 0, n - 2)
    a, b, H = (ts[k + 1] - t)[:, None], (t - ts[k])[:, None], h[k][:, None]
    return (M[k] * a ** 3 + M[k + 1] * b ** 3) / (6 * H) + (P[k] / H - M[k] * H / 6) * a + (P[k + 1] / H - M[k + 1] * H / 6) * b


def pchip(ts, P, t):
    """Monotone cubic through P: flat at every high and low point, never overshoots."""
    ts, P, t = np.asarray(ts, float), np.asarray(P, float), np.atleast_1d(np.asarray(t, float))
    h = np.diff(ts)[:, None]; d = np.diff(P, axis=0) / h
    m = np.zeros_like(P); m[0], m[-1] = d[0], d[-1]
    w1, w2 = 2 * h[1:] + h[:-1], h[1:] + 2 * h[:-1]
    with np.errstate(divide='ignore', invalid='ignore'):
        q = (w1 + w2) / (w1 / d[:-1] + w2 / d[1:])
    m[1:-1] = np.where(d[:-1] * d[1:] > 0, q, 0.0)
    k = np.clip(np.searchsorted(ts, t, 'right') - 1, 0, len(ts) - 2); s = ((t - ts[k]) / h[k, 0])[:, None]; H = h[k]
    return (2 * s ** 3 - 3 * s * s + 1) * P[k] + (s ** 3 - 2 * s * s + s) * H * m[k] + (3 * s * s - 2 * s ** 3) * P[k + 1] + (s ** 3 - s * s) * H * m[k + 1]


def resample(poly, n, closed=False):
    """n points evenly along a polyline."""
    P = np.asarray(poly, float)
    if closed:
        P = np.vstack([P, P[:1]])
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    q = np.linspace(0, s[-1], n + 1)[:-1] if closed else np.linspace(0, s[-1], n)
    return np.stack([np.interp(q, s, P[:, k]) for k in range(P.shape[1])], 1)


def smooth_closed(poly, n=96, corners=()):
    """Closed smooth curve through a few points; the points listed in corners stay corners."""
    P = np.asarray(poly, float); m = len(P); out = []
    cs = sorted(corners)
    if not cs:
        Q = np.vstack([P[-3:], P, P[:3]]); s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1) ** .5)]
        return resample(spline(s, Q, np.linspace(s[3], s[3 + m], 4 * n + 1)[:-1]), n, True)
    for a, b in zip(cs, cs[1:] + [cs[0] + m]):
        Q = P[[k % m for k in range(a, b + 1)]]; s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1) ** .5)]
        out.append(spline(s, Q, np.linspace(0, s[-1], n))[:-1])
    return resample(np.vstack(out), 4 * n, True)


# ------------------------------------------------------------------ mesh
def subdivide(V, F, C):
    """One Catmull-Clark step on quads. C: {(a, b): sharpness}."""
    n, m = len(V), len(F)
    A = F.ravel(); B = np.roll(F, -1, 1).ravel()
    key = np.minimum(A, B).astype(np.int64) * n + np.maximum(A, B)
    u, inv = np.unique(key, return_inverse=True); inv = inv.ravel(); ne = len(u)
    E = np.stack([u // n, u % n], 1)
    cnt = np.bincount(inv, minlength=ne)
    s = np.zeros(ne)
    if C:
        look = {int(k): i for i, k in enumerate(u)}
        for (a, b), w in C.items():
            i = look.get(min(a, b) * n + max(a, b))
            if i is not None:
                s[i] = w
    s[cnt == 1] = 99
    fp = V[F].mean(1)
    mid = V[E].mean(1); ef = np.zeros((ne, 3)); np.add.at(ef, inv, np.repeat(fp, 4, 0))
    w = np.minimum(s, 1)[:, None]
    ep = w * mid + (1 - w) * (.5 * mid + .25 * ef)
    val = np.maximum(np.bincount(E.ravel(), minlength=n), 1)[:, None].astype(float)
    sf = np.zeros((n, 3)); np.add.at(sf, A, np.repeat(fp, 4, 0))
    sm = np.zeros((n, 3)); np.add.at(sm, E[:, 0], mid); np.add.at(sm, E[:, 1], mid)
    vp = (sf / val + 2 * sm / val + (val - 3) * V) / val
    on = s > 0; Ec = E[on]
    sc = np.bincount(Ec.ravel(), minlength=n); ss = np.bincount(Ec.ravel(), weights=np.repeat(np.minimum(s[on], 10), 2), minlength=n)
    nb = np.zeros((n, 3)); np.add.at(nb, Ec[:, 0], V[Ec[:, 1]]); np.add.at(nb, Ec[:, 1], V[Ec[:, 0]])
    cr = np.where((sc == 2)[:, None], .75 * V + .125 * nb, V)
    vw = np.where(sc >= 2, np.minimum(1, ss / np.maximum(sc, 1)), 0)[:, None]
    P = np.vstack([(1 - vw) * vp + vw * cr, fp, ep])
    ei = inv.reshape(-1, 4) + n + m; fi = np.arange(m) + n
    G = np.stack([np.stack([F[:, k], ei[:, k], fi, ei[:, k - 1]], 1) for k in range(4)], 1).reshape(-1, 4)
    C2 = {}
    for i in np.where(on & (cnt > 1))[0]:
        t = s[i] - 1 if s[i] < 10 else s[i]
        if t > 0:
            for v in E[i]:
                C2[(int(v), n + m + int(i))] = t
    return P, G, C2


def limit_points(V, F, C):
    """Where every cage vertex ends up on the limit surface."""
    n = len(V)
    val = np.maximum(np.bincount(F.ravel(), minlength=n), 1)[:, None].astype(float)
    e, d = np.zeros((n, 3)), np.zeros((n, 3))
    for k in range(4):
        np.add.at(e, F[:, k], V[F[:, (k + 1) % 4]] * .5 + V[F[:, (k + 3) % 4]] * .5)      # every edge is met from two faces
        np.add.at(d, F[:, k], V[F[:, (k + 2) % 4]])
    L = (val ** 2 * V + 4 * e + d) / (val * (val + 5))
    if C:
        K = np.array([(a, b) for a, b in C]); s = np.minimum(np.array(list(C.values()), float), 2) / 2
        sc = np.bincount(K.ravel(), minlength=n); ss = np.bincount(K.ravel(), weights=np.repeat(s, 2), minlength=n)
        nb = np.zeros((n, 3)); np.add.at(nb, K[:, 0], V[K[:, 1]]); np.add.at(nb, K[:, 1], V[K[:, 0]])
        cr = np.where((sc == 2)[:, None], (4 * V + nb) / 6, V)
        w = np.where(sc >= 2, ss / np.maximum(sc, 1), 0)[:, None]
        L = (1 - w) * L + w * cr
    return L


class Mesh:
    """Quads with a material per face, creases, and patches: 2D arrays of vertex numbers that openings can be cut into."""

    def __init__(self):
        self.V, self.F, self.M, self.C, self.patch, self.T = [], [], [], {}, {}, {}

    def add(self, pts):
        k = len(self.V); self.V.extend([tuple(map(float, p)) for p in pts]); return list(range(k, len(self.V)))

    def quad(self, q, mat=0):
        self.F.append(tuple(int(x) for x in q)); self.M.append(mat)

    def crease(self, ids, w, closed=False):
        ids = list(ids)
        for a, b in zip(ids, ids[1:] + ids[:1] if closed else ids[1:]):
            if w > 0 and a != b:
                self.C[(min(a, b), max(a, b))] = max(w, self.C.get((min(a, b), max(a, b)), 0))

    def arrays(self):
        return np.array(self.V, float), np.array(self.F, int)

    def fit(self, iters=12, target=None, step=1.0):
        """Cage whose limit surface passes through the wanted point of every vertex in target (default: self.T)."""
        T = target or self.T
        ids = np.array(sorted(T)); W = np.array([T[i] for i in ids]); V, F = self.arrays()
        C = dict(self.C); V[ids] = W
        d = np.linalg.norm(V[F] - V[np.roll(F, -1, 1)], axis=2); reach = np.full(len(V), 9.0)        # shortest edge at every vertex
        np.minimum.at(reach, F.ravel(), d.ravel()); np.minimum.at(reach, np.roll(F, -1, 1).ravel(), d.ravel()); reach = 0.6 * reach[ids]
        for _ in range(iters):
            m = V[ids] + step * (W - limit_points(V, F, C)[ids]) - W
            m *= np.minimum(1, reach / (np.linalg.norm(m, axis=1) + 1e-12))[:, None]                 # a cage point never leaves its own cell
            V[ids] = W + m
        self.V = [tuple(p) for p in V]
        return float(np.linalg.norm(W - limit_points(V, F, C)[ids], axis=1).max())

    def dense(self, levels=2):
        V, F = self.arrays(); C = dict(self.C)
        for _ in range(levels):
            V, F, C = subdivide(V, F, C)
        return V, F

    def freeze(self, levels=2):
        """Keep the present limit surface: openings are laid on it."""
        V, F = self.dense(levels)
        self.bvh = BVHTree.FromPolygons(V.tolist(), F.tolist())

    def freeze_at(self):
        """Surface through the wanted points themselves (used right after wheel arches, before the first fit)."""
        V, F = self.arrays()
        for i, p in self.T.items():
            V[i] = p
        self.bvh = BVHTree.FromPolygons(V.tolist(), [q for q, m in zip(F.tolist(), self.M) if m == 0])

    def fix_normals(self):
        """All faces of every closed piece turn the same way, outwards."""
        F = [tuple(q) for q in self.F]; at = {}
        for k, q in enumerate(F):
            for a, b in zip(q, q[1:] + q[:1]):
                at.setdefault((min(a, b), max(a, b)), []).append((k, a < b))
        turn = [None] * len(F)
        for s0 in range(len(F)):
            if turn[s0] is not None:
                continue
            turn[s0] = False; todo = [s0]; piece = []
            while todo:
                k = todo.pop(); piece.append(k); q = F[k]
                for a, b in zip(q, q[1:] + q[:1]):
                    for o, d in at[(min(a, b), max(a, b))]:
                        if o != k and turn[o] is None:
                            turn[o] = turn[k] ^ (d == (a < b)); todo.append(o)
            V = np.array([[self.V[v] for v in (F[k][::-1] if turn[k] else F[k])] for k in piece]); V = V - V.reshape(-1, 3).mean(0)
            if np.einsum('ij,ij->', V[:, 0], np.cross(V[:, 1], V[:, 2]) + np.cross(V[:, 2], V[:, 3])) < 0:
                for k in piece:
                    turn[k] = not turn[k]
        self.F = [q[::-1] if t else q for q, t in zip(F, turn)]

    def used(self):
        """Drop vertices no face uses."""
        ids = sorted({v for q in self.F for v in q}); m = {v: k for k, v in enumerate(ids)}
        self.V = [self.V[v] for v in ids]; self.F = [tuple(m[v] for v in q) for q in self.F]
        self.C = {(min(m[a], m[b]), max(m[a], m[b])): w for (a, b), w in self.C.items() if a in m and b in m}
        self.patch, self.T = {}, {}
        return self

    # -------------------------------------------------------------- openings
    def opening(self, patch, outline, view, frame=0.0, frame_h=0.0, depth=0.012, floor='GRID', mats=(0, 1, 2), margin=1, ring=True, crease=(2.0, 2.0),
                spread=0.5, wall_in=0.0, block=None, bow=0.0, clear=None):
        """Cut a closed outline (3D points near the surface) into a patch, seen along the direction view.
        frame: width of a moulding inside the outline, frame_h its height; depth: how deep the floor lies.
        mats: (moulding, floor, wall). Everything new lies on the surface kept by freeze(), so the skin does not dent."""
        G = self.patch[patch]; w = np.array(view, float); w /= np.linalg.norm(w)
        a_ = np.cross((0, 0, 1.), w) if abs(w[2]) < .95 else np.array([1., 0, 0]); a_ /= np.linalg.norm(a_); b_ = np.cross(w, a_)
        two = lambda P: np.stack([np.asarray(P) @ a_, np.asarray(P) @ b_], -1)
        O = np.asarray(outline, float); O2 = two(O); cen = O2.mean(0); V, _ = self.arrays()
        depth0 = float((O @ w).mean())

        def drop(uv, push=0.0):
            """point of the kept surface under uv, moved along its normal by push"""
            org = a_ * uv[0] + b_ * uv[1] + w * (depth0 - 1.5)
            q, n, f, d = self.bvh.ray_cast(Vector(org), Vector(w))
            if q is None:
                q, n, f, d = self.bvh.find_nearest(Vector(a_ * uv[0] + b_ * uv[1] + w * depth0))
            n = np.array(n); n = -n if n @ w > 0 else n
            return np.array(q) + n * push
        R, Cn = G.shape
        P2 = two(V[G]); dd = V[G] @ w - depth0
        O3 = resample(O2, 160, True)
        if block is None:
            inside = np.zeros((R - 1, Cn - 1), bool)
            for j in range(R - 1):
                for i in range(Cn - 1):
                    q = P2[[j, j, j + 1, j + 1], [i, i + 1, i + 1, i]]
                    if abs(dd[j, i]) > .6 or (j, i) in getattr(self, 'cut', {}).get(patch, ()):
                        continue
                    e1, e2 = q[1] - q[0], q[3] - q[0]; ar = e1[0] * e2[1] - e1[1] * e2[0]
                    if abs(ar) < 1e-9:
                        continue
                    n = np.cross(V[G[j, i + 1]] - V[G[j, i]], V[G[j + 1, i]] - V[G[j, i]])
                    if self.face_sign(patch) * (n @ w) > 0:
                        continue
                    inside[j, i] = _in(O3, q.mean(0)[None])[0] or _in(O3, q).any() or _in(q, O3).any()
            js, is_ = np.where(inside)
            if not len(js):
                raise ValueError('the outline does not lie on the patch')
            j0, j1, i0, i1 = js.min(), js.max() + 1, is_.min(), is_.max() + 1
            cut = getattr(self, 'cut', {}).get(patch, set())
            for _ in range(3):                       # the border has to stay clear of the outline, but not run into another opening
                m = clear if clear is not None else .12 * min(np.ptp(O2[:, 0]), np.ptp(O2[:, 1]))
                for side in range(4):
                    row = [G[j0, i0:i1 + 1], G[j1, i0:i1 + 1], G[j0:j1 + 1, i0], G[j0:j1 + 1, i1]][side]
                    q = two(V[row]); near = min(np.linalg.norm(O3 - p, axis=1).min() for p in q)
                    if near < m or _in(O3, q).any():
                        n = [(j0 - 1, j1, i0, i1), (j0, j1 + 1, i0, i1), (j0, j1, i0 - 1, i1), (j0, j1, i0, i1 + 1)][side]
                        if n[0] >= 0 and n[2] >= 0 and n[1] < R and n[3] < Cn and not any(n[0] <= j < n[1] and n[2] <= i < n[3] for j, i in cut):
                            j0, j1, i0, i1 = n
            if any(j0 <= j < j1 and i0 <= i < i1 for j, i in cut):
                raise ValueError('two openings need the same cells: add rows or columns between them')
            j0, i0 = max(j0, 0), max(i0, 0); j1, i1 = min(j1, R - 1), min(i1, Cn - 1)
        else:
            j0, j1, i0, i1 = block
        walk = [(j0, i) for i in range(i0, i1)] + [(j, i1) for j in range(j0, j1)] + [(j1, i) for i in range(i1, i0, -1)] + [(j, i0) for j in range(j1, j0, -1)]
        H = [int(G[k]) for k in walk]; Hq = two(V[H]); NP = len(H)
        area = lambda Q: .5 * np.sum(Q[:, 0] * np.roll(Q[:, 1], -1) - Q[:, 1] * np.roll(Q[:, 0], -1))
        if area(Hq) * area(O3) < 0:
            O3 = O3[::-1]
        A2 = _pair(Hq, O3)
        gone = {(j, i) for j in range(j0, j1) for i in range(i0, i1)}
        kill = {frozenset(int(x) for x in (G[j, i], G[j, i + 1], G[j + 1, i + 1], G[j + 1, i])) for j, i in gone}
        keep = [k for k, q in enumerate(self.F) if frozenset(q) not in kill]
        base = self.M[next(k for k, q in enumerate(self.F) if frozenset(q) in kill)]
        inner_v = {int(G[j, i]) for j in range(j0 + 1, j1) for i in range(i0 + 1, i1)}
        self.F = [self.F[k] for k in keep]; self.M = [self.M[k] for k in keep]
        self.C = {k: s for k, s in self.C.items() if not (set(k) & inner_v)}
        for v in inner_v:
            self.T.pop(v, None)
        if not hasattr(self, 'cut'):
            self.cut = {}
        self.cut.setdefault(patch, set()).update(gone)

        def loop(Q, push, track=True):
            pts = [drop(p, push) for p in Q]; ids = self.add(pts)
            if track:
                self.T.update({i: tuple(p) for i, p in zip(ids, pts)})
            return ids

        def strip(a, b, mat):
            for k in range(NP):
                self.quad((a[k], a[(k + 1) % NP], b[(k + 1) % NP], b[k]), mat)
        last = H
        if ring:                                      # one ring half way keeps the quads near the border square
            mid = loop(Hq * (1 - spread) + A2 * spread, 0); strip(last, mid, base); last = mid; self.fresh = getattr(self, 'fresh', set()) | set(mid)
        A = loop(A2, 0); strip(last, A, base); self.crease(A, crease[0], True); last = A
        if ring:                                      # how far relax() has to keep the skin away from this outline
            PA = np.array([self.T[i] for i in A]); t = np.roll(PA, -1, 0) - np.roll(PA, 1, 0); n = np.cross(t, w); n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
            n = n if np.einsum('ij,ij->', n, PA - PA.mean(0)) > 0 else -n
            if not hasattr(self, 'guard'):
                self.guard = {}
            for h, m, a, k, p in zip(H, mid, A, n, PA):
                gap = max(.006, min(.03, .5 * float((np.array(self.T.get(h, self.V[h])) - p) @ k)))
                self.guard.setdefault(m, []).append((a, k, .8 * gap)); self.guard.setdefault(h, []).append((a, k, 1.6 * gap))

        def shrink(Q, d):
            t = np.roll(Q, -1, 0) - np.roll(Q, 1, 0); n = np.stack([-t[:, 1], t[:, 0]], 1); n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
            if area(Q) < 0:
                n = -n
            return Q + n * d
        Q = A2
        if frame > 0:
            up = loop(shrink(Q, frame * .12), frame_h); strip(last, up, mats[0]); self.crease(up, 1.5, True)
            Q = shrink(Q, frame); inn = loop(Q, frame_h); strip(up, inn, mats[0]); self.crease(inn, 1.5, True); last = inn
        Q = shrink(Q, wall_in + .002); bot = loop(Q, -depth); strip(last, bot, mats[2]); self.crease(bot, crease[1], True)
        self.last_floor = None
        if floor == 'GRID':
            node = {k: v for k, v in zip(walk, bot)}; uv = {k: q for k, q in zip(walk, Q)}
            for j in range(j0 + 1, j1):
                for i in range(i0 + 1, i1):
                    s, t = (j - j0) / (j1 - j0), (i - i0) / (i1 - i0)
                    p = (1 - s) * uv[(j0, i)] + s * uv[(j1, i)] + (1 - t) * uv[(j, i0)] + t * uv[(j, i1)] - ((1 - s) * (1 - t) * uv[(j0, i0)] + s * (1 - t) * uv[(j1, i0)] + (1 - s) * t * uv[(j0, i1)] + s * t * uv[(j1, i1)])
                    pt = drop(p, -depth + bow * 16 * s * (1 - s) * t * (1 - t)); node[(j, i)] = self.add([pt])[0]; self.T[node[(j, i)]] = tuple(pt)
            for j in range(j0, j1):
                for i in range(i0, i1):
                    self.quad((node[(j, i)], node[(j, i + 1)], node[(j + 1, i + 1)], node[(j + 1, i)]), mats[1])
        elif callable(floor):                         # e.g. a cockpit: the caller moves the floor points
            node = {k: v for k, v in zip(walk, bot)}; self.last_floor = (walk, bot, (j0, j1, i0, i1)); floor(self, walk, bot, (j0, j1, i0, i1), strip)
        return A

    def wheel_arch(self, centre, radius, flare=0.02, reach=0.18, lip=0.018, depth=0.24, mats=(0, 4)):
        """Open wheel arch on the body patch (join.wheel_arch cuts it). The flare is a smooth swelling of the whole skin
        round the wheel that ends on a circle, not a ramp that ends on the cut-out block; the limit surface is then fitted."""
        import bmesh
        from . import join as JN
        G = self.patch['body']; V, F = self.arrays(); side = 1.0 if centre[0] > 0 else -1.0
        T = {i: np.array(p) for i, p in self.T.items()}

        def swell(p):
            r = math.hypot(p[1] - centre[1], max(p[2] - centre[2], 0.0)); t = min(1.0, max(0.0, (r - radius) / reach)); h = flare * (1 - t ** 3 * (10 - 15 * t + 6 * t * t))
            k = min(1.0, max(0.0, (p[0] * side - .55 * abs(centre[0])) / (.35 * abs(centre[0]))))
            return np.array(p) + [side * h * k * k * (3 - 2 * k), 0, 0]
        for i, q in T.items():
            V[i] = q
        for i in np.unique(G):
            if V[i][0] * side > 0 and i in T:
                d = swell(T[i]) - T[i]; T[i] = T[i] + d; V[i] = T[i]
        bm = bmesh.new(); key = bm.verts.layers.int.new('id'); mat = bm.faces.layers.int.new('m')
        vs = [bm.verts.new(p) for p in V]
        for k, v in enumerate(vs):
            v[key] = k + 1
        for q, m in zip(self.F, self.M):
            bm.faces.new([vs[i] for i in q])[mat] = m + 1
        N = G.shape[1] - 1; grid = [[vs[int(i)] for i in row[:N]] for row in G]
        info = JN.wheel_arch(bm, grid, tuple(centre), radius, depth=depth, flare=0.0, lip=lip, flange=.05, corner=.5, r1_corner=.95)
        tag = bm.faces.layers.int.get('lr_arch'); new = {}; nv = [None] * len(vs)
        P = [tuple(p) for p in V]
        for v in bm.verts:
            if v[key]:
                new[v] = v[key] - 1; P[v[key] - 1] = tuple(v.co)
            else:
                new[v] = len(P); P.append(tuple(v.co))
        alive = {i for i in new.values()}
        self.V = P; self.F, self.M = [], []; ringA = set(); skin = {}
        for f in bm.faces:
            t = f[tag]; self.F.append(tuple(new[v] for v in f.verts)); self.M.append(f[mat] - 1 if f[mat] else (mats[0] if t <= 4 else mats[1]))
            if t in (1, 2, 3):
                for v in f.verts:
                    skin.setdefault(new[v], set()).add(t)
        T = {i: tuple(p) for i, p in T.items() if i in alive}
        for i, t in skin.items():
            if i >= len(vs):
                T[i] = P[i]
        self.fresh = getattr(self, 'fresh', set()) | {i for i in skin if i >= len(vs)}
        for q, f in zip(self.F, bm.faces):              # the lip is an edge
            if f[tag] == 2:
                for a, b in zip(q, q[1:] + q[:1]):
                    if {2, 3} <= skin.get(a, set()) and {2, 3} <= skin.get(b, set()):
                        self.crease((a, b), 2.5)
        self.C = {k: w for k, w in self.C.items() if k[0] in alive and k[1] in alive}; self.T = T
        j0, j1 = info['rows']; i0, i1 = info['cols']
        if not hasattr(self, 'cut'):
            self.cut = {}
        self.cut.setdefault('body', set()).update((j, i % N) for j in range(j0, j1) for i in range(i0, i1))
        bm.free()
        return info

    def relax(self, paint=0, rings=2, iters=30):
        """Even out the skin cells round the openings: points slide along the kept surface, feature lines and edges stay."""
        nb = {}; ok = {}
        for q, m in zip(self.F, self.M):
            for k in range(4):
                nb.setdefault(q[k], set()).update((q[k - 1], q[(k + 1) % 4])); ok[q[k]] = ok.get(q[k], True) and m == paint
        fixed = {v for k in self.C for v in k}
        near = {v for v in getattr(self, 'fresh', set()) if v in nb}
        for _ in range(rings):
            near |= {w for v in near for w in nb[v]}
        near = [v for v in sorted(near) if ok[v] and v not in fixed and v in self.T]
        P = dict(self.T); P.update({v: self.V[v] for v in nb if v not in P}); P = {k: np.array(p, float) for k, p in P.items()}
        guard = getattr(self, 'guard', {})
        for _ in range(iters):
            Q = {}
            for v in near:
                c = sum(P[w] for w in nb[v]) / len(nb[v]); c = .5 * P[v] + .5 * c
                if abs(P[v][0]) < 1e-6:
                    c[0] = 0
                for a, k, gap in guard.get(v, ()):
                    c = c + k * max(0.0, gap - float((c - P[a]) @ k))
                q = np.array(self.bvh.find_nearest(Vector(c))[0]); q[0] = 0 if abs(P[v][0]) < 1e-6 else q[0]; Q[v] = q
            P.update(Q)
        for v in near:
            self.T[v] = tuple(P[v])

    def face_sign(self, patch):
        """+1 if a patch's (row, column) cells turn outwards the way opening() assumes."""
        if not hasattr(self, '_sign'):
            self._sign = {}
        if patch not in self._sign:
            G = self.patch[patch]; V, _ = self.arrays(); P = V[G]; c = V.mean(0); s = 0
            n = np.cross(P[:-1, 1:] - P[:-1, :-1], P[1:, :-1] - P[:-1, :-1]); m = .25 * (P[:-1, :-1] + P[1:, 1:] + P[:-1, 1:] + P[1:, :-1])
            s = np.einsum('ijk,ijk->', n, m - c); self._sign[patch] = 1 if s > 0 else -1
        return self._sign[patch]


def _pair(H, O):
    """For every border point of a block the outline point it is joined to: matched by place, then spaced evenly."""
    n = len(O); nm = lambda P, R: (P - R.min(0)) / np.ptp(R, 0) - .5
    h, o = nm(H, H), nm(O, O)
    h = h / np.maximum(np.abs(h).max(1), 1e-9)[:, None]; o = o / np.maximum(np.abs(o).max(1), 1e-9)[:, None]      # both pushed out onto a square
    ang = lambda p: np.unwrap(np.arctan2(p[:, 1], p[:, 0]))
    ah, ao = ang(h), ang(o); ao = np.r_[ao, ao[0] + np.sign(ao[-1] - ao[0]) * 2 * np.pi]; sg = 1 if ao[-1] > ao[0] else -1
    ao, ah = np.maximum.accumulate(ao * sg), np.maximum.accumulate(ah * sg); s = np.interp((ah - ao[0]) % (2 * np.pi), ao - ao[0], np.arange(n + 1)); s = np.unwrap(s, period=n)
    for _ in range(6):
        s = .5 * s + .25 * (np.r_[s[1:], s[0] + n] + np.r_[s[-1] - n, s[:-1]])
    L = np.vstack([O, O[:1]]); s = s % n
    return np.stack([np.interp(s, np.arange(n + 1), L[:, k]) for k in (0, 1)], 1)


def _in(poly, pts):
    """Which points lie inside a closed 2D polygon."""
    x, y = pts[:, 0][:, None], pts[:, 1][:, None]; a, b = poly, np.roll(poly, -1, 0)
    c = ((a[:, 1] > y) != (b[:, 1] > y)) & (x < (b[:, 0] - a[:, 0]) * (y - a[:, 1]) / (b[:, 1] - a[:, 1] + 1e-15) + a[:, 0])
    return c.sum(1) % 2 == 1


# ------------------------------------------------------------------ net
class Net:
    """points: (stations, lines, 3), the +X half from top centre to bottom centre. rows / cols: cells between neighbours.
    sharp: {line: [sharpness per station]}, blended along the body, so a feature line can fade out."""

    def __init__(self, points, rows, cols, sharp=None, caps=((0.10, 2.0), (0.10, 2.0)), corner=None):
        self.P = np.array(points, float); self.rows, self.cols, self.sharp, self.caps, self.corner = list(rows), list(cols), sharp or {}, caps, corner

    def surface(self):
        """All rows x half columns, and which column is which line."""
        P = self.P; S, M = P.shape[:2]
        seg = np.linalg.norm(np.diff(P, axis=0), axis=2).mean(1); t = np.r_[0, np.cumsum(seg)]
        q = np.concatenate([np.linspace(t[k], t[k + 1], self.rows[k] + 1)[:-1] for k in range(S - 1)] + [[t[-1]]])
        A = np.stack([spline(t, P[:, m], q) for m in range(M)], 1)
        out = []
        for row in A:
            full = np.vstack([row[[2, 1]] * [-1, 1, 1], row, row[[-2, -3]] * [-1, 1, 1]])      # mirror both ends: smooth over the centre
            s = np.r_[0, np.cumsum(np.maximum(np.linalg.norm(np.diff(full, axis=0), axis=1), 1e-4))]
            qs = np.concatenate([np.linspace(s[2 + k], s[3 + k], self.cols[k] + 1)[:-1] for k in range(M - 1)] + [[s[1 + M]]])
            r = pchip(s, full, qs); r[[0, -1], 0] = 0; out.append(r)
        return np.array(out), np.r_[0, np.cumsum(self.cols)], np.r_[0, np.cumsum(self.rows)]

    def build(self, mat=0):
        me = Mesh(); H, lc, sr = self.surface(); R, K = H.shape[:2]; N = 2 * (K - 1)
        full = np.concatenate([H, (H[:, 1:-1] * [-1, 1, 1])[:, ::-1]], 1)
        ids = np.array([me.add(r) for r in full]); G = np.concatenate([ids, ids[:, :1]], 1)
        for j in range(R - 1):
            for i in range(N):
                me.quad((G[j, i], G[j, i + 1], G[j + 1, i + 1], G[j + 1, i]), mat)
        me.patch['body'] = np.concatenate([ids[:, K - 1:], ids[:, :K]], 1)          # starts at the bottom centre: the top is in one piece
        self.lc, self.sr, self.K = lc, sr, K
        for m, w in self.sharp.items():
            w = np.interp(np.arange(R - 1) + .5, sr, w)
            for j in range(R - 1):
                for c in {lc[m], (N - lc[m]) % N}:
                    if w[j] > .05:
                        me.crease((ids[j, c], ids[j + 1, c]), float(w[j]))
        for which, row in (('nose', 0), ('tail', R - 1)):
            self._cap(me, ids[row], which, mat)
        me.T = {i: p for i, p in enumerate(me.V)}
        me.fix_normals()
        return me

    def _cap(self, me, ring, which, mat):
        """Quad grid over an end: its corners sit on the line self.corner, the middle is pushed out."""
        K = self.K; c = self.lc[self.corner]; a = 2 * c; b = K - 1 - 2 * c + 0
        if c + b + c != K - 1:
            raise ValueError('cap')
        N = len(ring); P = np.array(me.V)[ring]; at = lambda k: ring[k % N]
        node = {}
        for i in range(a + 1):
            node[(i, 0)] = at(i - c); node[(i, b)] = at(c + b + (a - i))
        for j in range(b + 1):
            node[(a, j)] = at(c + j); node[(0, j)] = at(-c - j)
        X = {k: np.array(me.V[v]) for k, v in node.items()}
        depth, ex = self.caps[0 if which == 'nose' else 1]; sg = -1.0 if which == 'nose' else 1.0
        for i in range(1, a):
            for j in range(1, b):
                u, v = i / a, j / b
                p = (1 - v) * X[(i, 0)] + v * X[(i, b)] + (1 - u) * X[(0, j)] + u * X[(a, j)] - ((1 - u) * (1 - v) * X[(0, 0)] + u * (1 - v) * X[(a, 0)] + (1 - u) * v * X[(0, b)] + u * v * X[(a, b)])
                d = depth((2 * u - 1), v) if callable(depth) else depth * (1 - abs(2 * u - 1) ** ex) * (1 - abs(2 * v - 1) ** ex)
                p[1] += sg * d
                if i == a // 2:
                    p[0] = 0
                node[(i, j)] = me.add([p])[0]
        G = np.array([[node[(i, j)] for i in range(a + 1)] for j in range(b + 1)]); me.patch[which] = G
        for j in range(b):
            for i in range(a):
                me.quad((G[j, i], G[j, i + 1], G[j + 1, i + 1], G[j + 1, i]), mat)


class Flow:
    """How space moves when the design lines are moved: the surface of the edited net follows the original one exactly, everything
    around it goes along smoothly (radial basis with a linear part, so stretching the whole net stretches everything)."""
    SOFT = .06

    def __init__(self, base, net):
        A, B = base.surface()[0].reshape(-1, 3), net.surface()[0].reshape(-1, 3)
        self.still = bool(np.abs(A - B).max() < 1e-9)
        if self.still:
            return
        side = A[:, 0] > 1e-6; m = np.array([-1.0, 1, 1])
        A, B = np.vstack([A, A[side] * m]), np.vstack([B, B[side] * m]); n = len(A)
        K = np.zeros((n + 4, n + 4)); K[:n, :n] = self._phi(A, A) - np.eye(n) * 1e-7; K[:n, n] = K[n, :n] = 1; K[:n, n + 1:] = A; K[n + 1:, :n] = A.T
        self.A = A; self.W = np.linalg.solve(K, np.vstack([B - A, np.zeros((4, 3))]))

    def _phi(self, P, Q):
        d2 = np.maximum((P * P).sum(1)[:, None] + (Q * Q).sum(1)[None] - 2 * P @ Q.T, 0.0)
        return np.sqrt(d2 + self.SOFT ** 2)

    def shift(self, P):
        P = np.atleast_2d(np.asarray(P, float))
        if self.still:
            return np.zeros_like(P)
        return np.vstack([self._phi(p, self.A) @ self.W[:-4] + self.W[-4] + p @ self.W[-3:] for p in np.array_split(P, 1 + len(P) // 2000)])

    def __call__(self, P):
        P = np.atleast_2d(np.asarray(P, float)); return P if self.still else P + self.shift(P)

    # what a part does with it
    def bend(self, me):
        """Every point goes along: sheet metal, bumpers, glass."""
        if not self.still:
            me.V = [tuple(p) for p in self(me.V)]
        return me

    def carry(self, me):
        """Each side is moved, turned and scaled as one piece: round lamps stay round."""
        if self.still:
            return me
        V = np.array(me.V, float); Q = self(V)
        for on in (V[:, 0] >= 0, V[:, 0] < 0):
            if not on.any():
                continue
            a, b = V[on].mean(0), Q[on].mean(0); X, Y = V[on] - a, Q[on] - b; U, S, Vt = np.linalg.svd(X.T @ Y)
            d = np.array([1, 1, np.sign(np.linalg.det(U @ Vt))]); k = min(1.4, max(.7, float((S * d).sum() / (X * X).sum())))
            V[on] = b + k * X @ (U * d) @ Vt
        me.V = [tuple(p) for p in V]
        return me

    def hub(self, y, x, z):
        """How far a wheel goes along: sideways and along the car. It keeps its size and stays on the ground."""
        d = self.shift([(x, y, z)])[0]; return np.array([d[0], d[1], 0.0])


# ------------------------------------------------------------------ parts
def closed_loft(rings, mat=0, sharp=None, ends=2.0):
    """Rings of equal count (even) joined by quads and closed with quad grids. sharp: {ring point: sharpness along}."""
    me = Mesh(); ids = [me.add(r) for r in rings]; n = len(rings[0])
    for a, b in zip(ids, ids[1:]):
        for k in range(n):
            me.quad((a[k], a[(k + 1) % n], b[(k + 1) % n], b[k]), mat)
    for k, w in (sharp or {}).items():
        me.crease([r[k % n] for r in ids], w)
    for r in (ids[0], ids[-1]):
        _grid_cap(me, r, mat); me.crease(r, ends, True)
    me.fix_normals()
    return me


def _grid_cap(me, r, mat, a=None):
    n = len(r); h = n // 2; a = a or max(1, h // 2); b = h - a; at = lambda k: r[k % n]; node = {}
    for i in range(a + 1):
        node[(i, 0)] = at(i); node[(i, b)] = at(a + b + a - i)
    for j in range(b + 1):
        node[(a, j)] = at(a + j); node[(0, j)] = at(-j)
    X = {k: np.array(me.V[v]) for k, v in node.items()}
    for i in range(1, a):
        for j in range(1, b):
            u, v = i / a, j / b
            p = (1 - v) * X[(i, 0)] + v * X[(i, b)] + (1 - u) * X[(0, j)] + u * X[(a, j)] - ((1 - u) * (1 - v) * X[(0, 0)] + u * (1 - v) * X[(a, 0)] + (1 - u) * v * X[(0, b)] + u * v * X[(a, b)])
            node[(i, j)] = me.add([p])[0]
    for i in range(a):
        for j in range(b):
            me.quad((node[(i, j)], node[(i + 1, j)], node[(i + 1, j + 1)], node[(i, j + 1)]), mat)


def tube(path, r, n=8, mat=0, flat=1.0, up=(0, 0, 1), ends=2.0, square=0.0):
    """Closed tube along points; r a number or one per point; flat: height over width; square > 0: sharp long edges."""
    P = np.asarray(path, float); r = np.broadcast_to(np.asarray(r, float), (len(P),)); T = np.gradient(P, axis=0); T /= np.linalg.norm(T, axis=1)[:, None]; rings = []
    side0 = None
    for p, t, q in zip(P, T, r):
        s = np.cross(t, up); L = np.linalg.norm(s)
        s = s / L if L > .05 else side0
        side0 = s; u = np.cross(s, t)
        rings.append([p + q * (math.cos(a) * s + flat * math.sin(a) * u) for a in (2 * math.pi * (k + .5) / n for k in range(n))])
    return closed_loft(rings, mat, {k: square for k in range(n)} if square else None, ends)


def revolve(profile, centre, axis, n=24, mat=0, sharp=()):
    """Closed meridian [(radius, along)] turned round an axis. Two open ends on the axis are closed by quad grids."""
    ax = np.array(axis, float); ax /= np.linalg.norm(ax); u = np.cross(ax, (0, 0, 1.) if abs(ax[2]) < .9 else (1., 0, 0)); u /= np.linalg.norm(u); v = np.cross(ax, u); c = np.array(centre, float)
    rings = [[c + ax * a + r * (math.cos(2 * math.pi * k / n) * u + math.sin(2 * math.pi * k / n) * v) for k in range(n)] for r, a in profile]
    me = closed_loft(rings, mat, None, 0)
    for k in sharp:
        me.crease([k * n + i for i in range(n)], 3, True)
    return me


def ring_solid(profile, centre, axis, n=24, mat=0, sharp=()):
    """Closed meridian turned round an axis: tyre, rim, lamp bezel (a torus of quads)."""
    ax = np.array(axis, float); ax /= np.linalg.norm(ax); u = np.cross(ax, (0, 0, 1.) if abs(ax[2]) < .9 else (1., 0, 0)); u /= np.linalg.norm(u); v = np.cross(ax, u); c = np.array(centre, float)
    me = Mesh(); m = len(profile)
    ids = [me.add([c + ax * a + r * (math.cos(2 * math.pi * k / n) * u + math.sin(2 * math.pi * k / n) * v) for r, a in profile]) for k in range(n)]
    for k in range(n):
        for i in range(m):
            me.quad((ids[k][i], ids[k][(i + 1) % m], ids[(k + 1) % n][(i + 1) % m], ids[(k + 1) % n][i]), mat)
    for i in sharp:
        me.crease([r[i] for r in ids], 3, True)
    me.fix_normals()
    return me


def fan(axis_y, axis_z, angles, section, mat=0, sharp=None):
    """Sections turned round a wheel axis (parallel to X). section(a) gives a closed loop of (radius, x), even count."""
    rings = [[(x, axis_y + r * math.cos(a), axis_z + r * math.sin(a)) for r, x in section(a)] for a in angles]
    me = closed_loft(rings, mat, sharp, 2.5); me.T = {i: p for i, p in enumerate(me.V)}
    return me


def mirror(me):
    o = Mesh(); o.V = [(-x, y, z) for x, y, z in me.V]; o.F = [q[::-1] for q in me.F]; o.M = list(me.M); o.C = dict(me.C); return o


def join(*ms):
    o = Mesh()
    for m in ms:
        k = len(o.V); o.V += list(m.V); o.F += [tuple(v + k for v in q) for q in m.F]; o.M += list(m.M); o.C.update({(a + k, b + k): w for (a, b), w in m.C.items()})
    return o
