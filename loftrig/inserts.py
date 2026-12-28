# SPDX-License-Identifier: GPL-3.0-or-later
"""0.11: face style 'INSERTS'. The body leaves simple sockets (support loop + wall + floor) for the grille and the lamps;
the grille (frame + slats / studs), lamp housings and lenses are separate quad-clean solids fitted to the socket outline,
set in by a fixed depth and kept off the walls by a gap. Same quality bar per part as the body.
Deterministic: every loop runs in index order."""
import math
from mathutils import Vector

DEFAULT_STYLE = {'SALOON': ('INSERTS', 'INSERTS'), 'SPORTS': ('CARVED', 'INSERTS'), 'SUV': ('INSERTS', 'INSERTS')}
GRILLE_INSERT = {'WIDE': 'SLATS', 'TALL': 'VERTICAL', 'SPLIT': 'SLATS', 'NARROW_SLOT': 'SLATS'}
P = dict(lamp_depth=0.020, grille_depth=0.024, gap=0.002, setin=0.003, lens_t=0.004, support=0.003, wall=0.003,
         plate_t=0.008, backing_edge=0.0015, seg_w=0.10, slat_t=0.008, slat_h=0.014, slat_n=4, edge=0.0015)


def resolve(preset, style=None):
    """style: None / 'AUTO' (vehicle default), 'INSERTS', 'CARVED', or a (front, rear) pair / dict."""
    d = DEFAULT_STYLE.get(preset, ('INSERTS', 'INSERTS'))
    if style in (None, 'AUTO'):
        f, r = d
    elif isinstance(style, str):
        f = r = style
    elif isinstance(style, dict):
        f, r = style.get('front', 'AUTO'), style.get('rear', 'AUTO')
    else:
        f, r = style
    f = d[0] if f == 'AUTO' else f
    r = d[1] if r == 'AUTO' else r
    return {'front': f, 'rear': r}


def _components(F):
    Fs, out, seen = set(F), [], set()
    for f0 in sorted(F, key=lambda f: f.index):
        if f0 in seen:
            continue
        st, comp = [f0], []
        seen.add(f0)
        while st:
            g = st.pop(); comp.append(g)
            for e in g.edges:
                for h in e.link_faces:
                    if h in Fs and h not in seen:
                        seen.add(h); st.append(h)
        out.append(sorted(comp, key=lambda f: f.index))
    return out


def _simple(F):
    Fs = set(F)
    B = [e for f in F for e in f.edges if sum(1 for g in e.link_faces if g in Fs) == 1]
    VB = {v for e in B for v in e.verts}
    if not B or any(sum(1 for e in B if v in e.verts) != 2 for v in VB):
        return False
    # one loop only (no holes)
    adj = {}
    for e in B:
        a, b = e.verts
        adj.setdefault(a, []).append(b); adj.setdefault(b, []).append(a)
    start = min(VB, key=lambda v: v.index); prev, cur, n = None, start, 0
    while True:
        nx = [w for w in adj[cur] if w is not prev][0]
        prev, cur, n = cur, nx, n + 1
        if cur is start or n > len(VB) + 1:
            break
    return n == len(VB) and all(len(f.verts) == 4 for f in F)


def socket(bm, F, depth, support, wall, tag=None, lay=None, push='AVG'):
    """Body opening: support loop on the surface, a wall, the floor pushed back by depth. Returns floor faces + normals."""
    from . import panels as PN, zones as ZN
    nrm = ZN._normals(bm)
    r1, nv1, F2 = PN._inset_abs(bm, F, support, nrm)
    for vo, vn in nv1.items():
        nrm[vn] = nrm[vo]
    r2, nv2, F3 = PN._inset_abs(bm, F2, wall, nrm)
    for vo, vn in nv2.items():
        nrm[vn] = nrm[vo]
    bm.verts.index_update(); bm.faces.index_update()     # 0.18: the new floor has no indices yet, and the orders below use them
    fv = sorted({v for f in F3 for v in f.verts}, key=lambda v: v.index)
    na = sum((nrm[v] for v in fv), Vector()).normalized()
    for v in fv:                                       # 'AVG': one push direction (a deep flat floor cannot fold);
        if push == 'AVG':                              # 'NORMAL': along the vertex normals (wrap-around lamps)
            v.co -= na * depth
            nrm[v] = na
        else:
            v.co -= nrm[v] * depth
    if lay is not None and tag is not None:
        for f in list(r1) + list(r2) + list(F3):
            f[lay] = tag
    bm.normal_update()
    return F3, {v: nrm[v].copy() for v in fv}


def _patch(F3, nrm, out, gap):
    """Copy of the socket floor as (verts, quads), moved out along the normals and shrunk in-plane by gap at the rim."""
    vs = sorted({v for f in F3 for v in f.verts}, key=lambda v: v.index)
    idx = {v: i for i, v in enumerate(vs)}
    Fs = set(F3)
    rim = {v for f in F3 for e in f.edges if sum(1 for g in e.link_faces if g in Fs) == 1 for v in e.verts}
    c = sum((v.co for v in vs), Vector()) / len(vs)
    pts = []
    for v in vs:
        n = nrm[v]
        p = v.co + n * out
        if v in rim:
            inn = [e.other_vert(v).co for e in v.link_edges if e.other_vert(v) not in rim and any(g in Fs for g in e.link_faces)]
            d = ((sum(inn, Vector()) / len(inn)) if inn else c) - v.co    # 0.12: shrink toward the inner neighbours, not the centroid
            d = d - n * n.dot(d)
            if d.length > 1e-9:
                p = p + d.normalized() * gap
        pts.append(p)
    quads = [[idx[v] for v in f.verts] for f in F3]
    navg = sum((nrm[v] for v in vs), Vector()).normalized()
    return pts, quads, navg


def solid(pts, quads, navg, t, edge):
    """One offset direction first (cleanest caps); per-vertex normals only if that would cross itself (wrap-around lamps)."""
    from . import quality as QC
    bm = _solid(pts, quads, navg, t, edge, False)
    if QC.self_intersections(bm) > 0:
        b2 = _solid(pts, quads, navg, t, edge, True)
        if QC.self_intersections(b2) == 0:
            bm.free(); return b2
        b2.free()
    return bm


def _solid(pts, quads, navg, t, edge, per_vertex):
    """Closed quad solid from a front patch: back = front - navg*t; sides with rings at edge and t-edge (support loops);
    both caps get an inset ring at edge (support loops). Quads only."""
    import bmesh
    bm = bmesh.new()
    rings = [0.0, edge, t - edge, t] if t > 3 * edge else [0.0, t]
    vn = [Vector() for _ in pts]                      # 0.12: offset along per-vertex normals (wrap-around lamps)
    for q in quads:
        fn = (pts[q[2]] - pts[q[0]]).cross(pts[q[3]] - pts[q[1]])
        if fn.dot(navg) < 0:
            fn = -fn
        for i in q:
            vn[i] += fn
    vn = [n.normalized() if n.length > 1e-12 and per_vertex else navg for n in vn]
    V = [[bm.verts.new(p - n * d) for p, n in zip(pts, vn)] for d in rings]
    front = [bm.faces.new([V[0][i] for i in q]) for q in quads]
    back = [bm.faces.new([V[-1][i] for i in reversed(q)]) for q in quads]
    cnt = {}
    for q in quads:
        for k in range(len(q)):
            e = (q[k], q[(k + 1) % len(q)])
            cnt[tuple(sorted(e))] = cnt.get(tuple(sorted(e)), 0) + 1
    for q in quads:
        for k in range(len(q)):
            a, b = q[k], q[(k + 1) % len(q)]
            if cnt[tuple(sorted((a, b)))] == 1:
                for r in range(len(rings) - 1):
                    bm.faces.new([V[r][b], V[r][a], V[r + 1][a], V[r + 1][b]])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    if t > 3 * edge:
        for cap in (front, back):
            bmesh.ops.inset_region(bm, faces=cap, thickness=edge, depth=0.0, use_even_offset=True)
    bm.normal_update()
    return bm


def _box(x0, x1, z0, z1, y, out_sign, t, edge):
    pts = [Vector((x0, y, z0)), Vector((x1, y, z0)), Vector((x1, y, z1)), Vector((x0, y, z1))]
    q = [[0, 1, 2, 3]] if out_sign < 0 else [[0, 3, 2, 1]]
    return pts, q


def _merge(parts):
    import bmesh
    out = bmesh.new()
    for p in parts:
        m = {}
        for v in p.verts:
            m[v] = out.verts.new(v.co)
        for f in p.faces:
            out.faces.new([m[v] for v in f.verts])
        p.free()
    out.normal_update()
    return out


def _loop_xz(pts, quads):
    cnt = {}
    for q in quads:
        for k in range(4):
            e = tuple(sorted((q[k], q[(k + 1) % 4])))
            cnt[e] = cnt.get(e, 0) + 1
    return [(pts[a], pts[b]) for (a, b), n in sorted(cnt.items()) if n == 1]


def _vnb(f):
    return {g for v in f.verts for g in v.link_faces if g is not f}


def erode(F, n=1):
    """Faces of F whose every vertex-neighbour is also in F (n rings): keeps the socket off lamps, shut lines, creases."""
    S = set(F)
    for _ in range(n):
        S = {f for f in S if _vnb(f) <= S}
    return sorted(S, key=lambda f: f.index)


def erode_dist(F, dist):
    """Faces of F with no vertex within dist (m) of the edge of F: a fixed margin from lamps, shut grooves and creases,
    whatever the cell size there (groove cells are a few mm, so a ring count is not a distance)."""
    from mathutils.kdtree import KDTree
    S = set(F)
    edge = sorted({v for f in F for v in f.verts if any(g not in S for g in v.link_faces)}, key=lambda v: v.index)
    if not edge:
        return sorted(S, key=lambda f: f.index)
    kd = KDTree(len(edge))
    for i, v in enumerate(edge):
        kd.insert(v.co, i)
    kd.balance()
    return sorted((f for f in S if all(kd.find(v.co)[2] > dist for v in f.verts)), key=lambda f: f.index)


def fill_holes(F, pool):
    """Add pool faces enclosed by F (all edge neighbours in F), a few passes: one loop instead of a ring with holes."""
    S = set(F)
    for _ in range(4):
        add = {g for f in S for e in f.edges for g in e.link_faces if g not in S and g in pool
               and all(h in S for e2 in g.edges for h in e2.link_faces if h is not g)}
        if not add:
            break
        S |= add
    return sorted(S, key=lambda f: f.index)


def smooth3d(bm, F, iters=8, w=0.5):
    """Lamp patches wrap round the corner: no height-field fit; interior vertices get a 3D umbrella smooth (removes a
    crease fold across the lamp), boundary loop fixed, creases on interior edges cleared (the socket replaces them)."""
    Fs = set(F)
    vs = sorted({v for f in F for v in f.verts}, key=lambda v: v.index)
    rim = {v for f in F for e in f.edges if sum(1 for g in e.link_faces if g in Fs) == 1 for v in e.verts}
    inner = [v for v in vs if v not in rim and all(g in Fs for g in v.link_faces)]
    cl = bm.edges.layers.float.get('crease_edge')
    rimv = sorted((v for v in rim if not v.is_boundary), key=lambda v: v.index)
    for _ in range(iters):
        new = {v: sum((e.other_vert(v).co for e in v.link_edges), Vector()) / len(v.link_edges) for v in inner + rimv}
        for v in inner:
            v.co += w * (new[v] - v.co)
        for v in rimv:                                 # the rim eases too (a quarter step): the crease fold sits on it
            v.co += 0.25 * w * (new[v] - v.co)
    if cl is not None:
        for f in F:
            for e in f.edges:
                if all(g in Fs for g in e.link_faces):
                    e[cl] = 0.0
    bm.normal_update()
    return len(inner)


def regularise(bm, F, end, iters=6):
    """0.12: make the fascia patch a gently curved, even panel before socketing (like a bumper fascia): interior
    vertices are relaxed in x-z (even rows) and put onto a least-squares surface y = c0 + c1 x^2 + c2 z + c3 z^2 + c4 x^2 z;
    the first ring inside the boundary blends 50 %, the boundary loop stays (smooth blend into the body)."""
    Fs = set(F)
    vs = sorted({v for f in F for v in f.verts}, key=lambda v: v.index)
    rim = {v for f in F for e in f.edges if sum(1 for g in e.link_faces if g in Fs) == 1 for v in e.verts}
    inner = [v for v in vs if v not in rim and all(g in Fs for g in v.link_faces)]
    if len(vs) < 8 or not inner:
        return 0
    ring1 = {v for v in inner if any(e.other_vert(v) in rim for e in v.link_edges)}
    rows = [(1.0, v.co.x ** 2, v.co.z, v.co.z ** 2, v.co.x ** 2 * v.co.z) for v in vs]
    # normal equations (5x5) without numpy
    A = [[sum(r[i] * r[j] for r in rows) for j in range(5)] for i in range(5)]
    bvec = [sum(r[i] * v.co.y for r, v in zip(rows, vs)) for i in range(5)]
    for i in range(5):
        A[i][i] += 1e-9
    M = [A[i] + [bvec[i]] for i in range(5)]
    for i in range(5):
        piv = max(range(i, 5), key=lambda k: abs(M[k][i])); M[i], M[piv] = M[piv], M[i]
        if abs(M[i][i]) < 1e-14:
            return 0
        for k in range(5):
            if k != i:
                fct = M[k][i] / M[i][i]
                M[k] = [a - fct * b for a, b in zip(M[k], M[i])]
    c = [M[i][5] / M[i][i] for i in range(5)]

    def ys(x, z):
        return c[0] + c[1] * x * x + c[2] * z + c[3] * z * z + c[4] * x * x * z
    for _ in range(iters):
        new = {}
        for v in inner:
            nb = [e.other_vert(v).co for e in v.link_edges]
            new[v] = (sum(p.x for p in nb) / len(nb), sum(p.z for p in nb) / len(nb))
        for v in inner:
            w = 0.25 if v in ring1 else 0.5
            v.co.x += w * (new[v][0] - v.co.x); v.co.z += w * (new[v][1] - v.co.z)
    for v in inner:
        w = 0.5 if v in ring1 else 1.0
        v.co.y += w * (ys(v.co.x, v.co.z) - v.co.y)
    bm.normal_update()
    return len(inner)


def _inside_fn(pts, quads):
    edges = [((p.x, p.z), (q.x, q.z)) for p, q in _loop_xz(pts, quads)]

    def inside(x, z):
        c = False
        for (xa, za), (xb, zb) in edges:
            if (za > z) != (zb > z) and x < xa + (z - za) * (xb - xa) / (zb - za):
                c = not c
        return c

    def span(z, cx):
        xs = sorted(xa + (z - za) * (xb - xa) / (zb - za) for (xa, za), (xb, zb) in edges if (za > z) != (zb > z))
        best = None
        for k in range(0, len(xs) - 1, 2):
            if xs[k] <= cx <= xs[k + 1]:
                best = (xs[k], xs[k + 1])
        if best is None and len(xs) >= 2:
            best = max(((xs[k], xs[k + 1]) for k in range(0, len(xs) - 1, 2)), key=lambda t: t[1] - t[0])
        return best
    return inside, span


def inscribed_outline(pts, quads, n=4.0, samples=96):
    """0.13: the largest superellipse (exponent n) centred on the opening that fits inside the stepped socket outline:
    shrink both half-axes together until every sample is inside, then grow the width, then the height."""
    inside, span = _inside_fn(pts, quads)
    xs = [p.x for p in pts]; zs = [p.z for p in pts]
    cx, cz = 0.5 * (min(xs) + max(xs)), 0.5 * (min(zs) + max(zs))
    a0, b0 = 0.5 * (max(xs) - min(xs)), 0.5 * (max(zs) - min(zs))

    def ok(a, b):
        for k in range(samples):
            x, z = _se_pt(2 * math.pi * k / samples, a, b, n)
            if not inside(cx + x, cz + z):
                return False
        return inside(cx, cz)
    s = 1.0
    while s > 0.2 and not ok(a0 * s, b0 * s):
        s -= 0.02
    if s <= 0.2:
        return None
    a, b = a0 * s, b0 * s
    for _ in range(25):
        if ok(a * 1.02, b): a *= 1.02
        else: break
    for _ in range(25):
        if ok(a, b * 1.02): b *= 1.02
        else: break
    return cx, cz, a, b, n


def _se_pt(t, a, b, n):
    c, s_ = math.cos(t), math.sin(t)
    return a * math.copysign(abs(c) ** (2.0 / n), c), b * math.copysign(abs(s_) ** (2.0 / n), s_)


def _se_halfw(dz, a, b, n):
    q = 1.0 - abs(dz / b) ** n
    return a * q ** (1.0 / n) if q > 0 else 0.0


def _intervals(edges, c, axis):
    """Intervals of the opening along a line: axis 'x' = horizontal line z=c (x intervals), 'z' = vertical line x=c."""
    out = []
    for (xa, za), (xb, zb) in edges:
        if axis == 'x':
            if (za > c) != (zb > c):
                out.append(xa + (c - za) * (xb - xa) / (zb - za))
        else:
            if (xa > c) != (xb > c):
                out.append(za + (c - xa) * (zb - za) / (xb - xa))
    out.sort()
    return [(out[k], out[k + 1]) for k in range(0, len(out) - 1, 2)]


def _isect(A, B):
    r = []
    for a0, a1 in A:
        for b0, b1 in B:
            lo, hi = max(a0, b0), min(a1, b1)
            if hi > lo:
                r.append((lo, hi))
    return sorted(r)


def strip_solid(a0, a1, b0, b1, yfun, end, t, e, axis='x', step=0.03):
    """0.14: one continuous slat: a box_solid spanning a0..a1 along 'axis' (b0..b1 across it), cut by extra loops every
    ~step and bent so its front follows yfun(position along axis): it stays seated on a curved backing along its length."""
    import bmesh
    yref = yfun(0.5 * (a0 + a1))
    if axis == 'x':
        bm = box_solid(a0, a1, b0, b1, yref, end, t, e)
        no, ax = Vector((1, 0, 0)), 0
    else:
        bm = box_solid(b0, b1, a0, a1, yref, end, t, e)
        no, ax = Vector((0, 0, 1)), 2
    ee = min(e, 0.3 * (a1 - a0))
    n = max(1, int(round((a1 - a0 - 2 * ee) / step)))
    cuts = [a0 + ee + (k + 0.0) * (a1 - a0 - 2 * ee) / n for k in range(1, n)]
    for c in cuts:
        co = Vector((0, 0, 0)); co[ax] = c
        bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], plane_co=co, plane_no=no, dist=1e-6)
    st = sorted(set([a0, a1] + cuts))
    ys = {c: yfun(c) - yref for c in st}
    for v in bm.verts:
        u = min(max(v.co[ax], a0), a1)
        k = max(0, min(len(st) - 2, max(i for i in range(len(st)) if st[i] <= u + 1e-9) if u > st[0] else 0))
        f = (u - st[k]) / max(1e-9, st[k + 1] - st[k])
        v.co.y += ys[st[k]] * (1 - f) + ys[st[k + 1]] * f
    bm.normal_update()
    return bm


def grille_parts(pts, quads, navg, end, kind, prm, plate):
    """0.14: each slat row / column is ONE continuous piece per interval of the opening (all intervals, so side lobes
    get slats too), bent to stay seated on the backing. Studs (MESH) stay discrete by design, laid out over the whole
    opening. Backing = the socket floor shape. Returns (backing, slats, info)."""
    e_ = prm['edge']
    back = solid(plate[0], plate[1], navg, prm['plate_t'], prm.get('backing_edge', prm['plate_t']))
    inside, span = _inside_fn(pts, quads)
    edges = [((p.x, p.z), (q.x, q.z)) for p, q in _loop_xz(pts, quads)]
    ol = inscribed_outline(pts, quads)
    info = {}
    if ol is None:
        return back, None, dict(slat_coverage=0.0, outline=None)
    cx, cz, a, b, n = ol
    m = prm.get('slat_margin', 0.003)
    info['outline_mm'] = (round(2 * (a - m) * 1000), round(2 * (b - m) * 1000))
    sh = prm['slat_h']

    from mathutils.bvhtree import BVHTree
    tree = BVHTree.FromPolygons([tuple(p) for p in plate[0]], [tuple(q) for q in plate[1]])
    yfar = (min(p.y for p in plate[0]) - 1.0) if end < 0 else (max(p.y for p in plate[0]) + 1.0)

    def yfront(xa, xb, za, zb):
        # each slat sits on the backing (1 mm into it) at its most forward point in the sample window
        hits = []
        for x in (xa, 0.5 * (xa + xb), xb):
            for z in (za, 0.5 * (za + zb), zb):
                h = tree.ray_cast(Vector((x, yfar, z)), Vector((0, -end, 0)))
                if h[0] is not None:
                    hits.append(h[0].y)
        if not hits:
            sel = [p.y for p in pts if xa - 0.03 <= p.x <= xb + 0.03 and za - 0.03 <= p.z <= zb + 0.03] or [p.y for p in pts]
            return (max(sel) if end < 0 else min(sel)) - end * prm['slat_back']
        yb = min(hits) if end < 0 else max(hits)
        return yb + end * prm['slat_t'] - end * 0.001
    xs_ = [p.x for p in pts]; zs_ = [p.z for p in pts]
    strips, boxes, cov, lcov = [], [], [], []
    if kind == 'VERTICAL':
        xlo, xhi = min(xs_) + 2 * m, max(xs_) - 2 * m
        nx = max(2, int((xhi - xlo) / 0.05))
        for k in range(nx):
            xc = xlo + (k + 0.5) * (xhi - xlo) / nx
            xa, xb = xc - sh / 2, xc + sh / 2
            for z0, z1 in _isect(_intervals(edges, xa + 1e-4, 'z'), _intervals(edges, xb - 1e-4, 'z')):
                z0, z1 = z0 + m, z1 - m
                if z1 - z0 >= 0.04:
                    strips.append(('z', z0, z1, xa, xb))
    elif kind == 'MESH':
        nx, nz = max(2, int(2 * a / 0.045)), max(2, int(2 * b / 0.045))
        sx, sz = 2 * a / nx, 2 * b / nz
        i0 = int(math.ceil((cx - min(xs_)) / sx)) + 1; j0 = int(math.ceil((cz - min(zs_)) / sz)) + 1
        for i in range(-i0, i0 + 1):
            for j in range(-j0, j0 + 1):
                xc, zc = cx + i * sx, cz + j * sz
                hx, hz = 0.32 * sx, 0.32 * sz
                if all(inside(x, z) for x in (xc - hx - m, xc, xc + hx + m) for z in (zc - hz - m, zc, zc + hz + m)):
                    boxes.append((xc - hx, xc + hx, zc - hz, zc + hz, yfront(xc - hx, xc + hx, zc - hz, zc + hz)))
    else:
        zlo, zhi = min(zs_) + 2 * m, max(zs_) - 2 * m
        def row_iv(zc):
            za, zb = zc - sh / 2, zc + sh / 2
            iv = _isect(_intervals(edges, za + 1e-4, 'x'), _intervals(edges, zb - 1e-4, 'x'))
            return [(x0 + m, x1 - m) for x0, x1 in iv if x1 - x0 - 2 * m >= 0.04]

        def row_fit(zc):
            full = sum(x1 - x0 for x0, x1 in _intervals(edges, zc, 'x'))
            return sum(x1 - x0 for x0, x1 in row_iv(zc)) / max(1e-6, full)
        # 0.14: rows evenly spaced (one pitch for the whole grille); the row count and a shift of the whole stack are
        # chosen so the worst row fits the opening best (a row straddling a step loses width)
        n0 = max(1, min(prm['slat_n'] + 3, int((zhi - zlo) / (sh * 1.9))))
        best = None
        for rows in sorted({max(1, n0 - 1), n0, n0 + 1}):
            pitch = (zhi - zlo) / rows
            for f in (0.0, -0.1, 0.1, -0.2, 0.2, -0.3, 0.3):
                zcs = [zlo + (k + 0.5 + f) * pitch for k in range(rows)]
                zcs = [z for z in zcs if zlo - 1e-6 <= z - sh / 2 and z + sh / 2 <= zhi + 1e-6]
                if not zcs or (len(zcs) > 1 and pitch < sh * 1.8):
                    continue
                fits = [row_fit(z) for z in zcs]
                key = (round(min(fits), 1), len(zcs), round(min(fits), 2), -abs(f))
                if best is None or key > best[0]:
                    best = (key, zcs)
        zsel = list(best[1]) if best else []
        lobe = []
        if zsel:                                   # extend the stack at the same pitch into side lobes above / below
            pitch = (zsel[-1] - zsel[0]) / (len(zsel) - 1) if len(zsel) > 1 else sh * 2.0
            for d in (1, -1):
                z = (zsel[-1] if d > 0 else zsel[0]) + d * pitch
                while zlo - m <= z - sh / 2 and z + sh / 2 <= zhi + m:
                    if row_iv(z):
                        lobe.append(z)
                    z += d * pitch
        lcov = []
        info['rows_z_mm'] = [round(z * 1000, 1) for z in zsel]; info['lobe_z_mm'] = [round(z * 1000, 1) for z in lobe]
        for zc in sorted(zsel + lobe):
            za, zb = zc - sh / 2, zc + sh / 2
            iv = row_iv(zc)
            if not iv:
                continue
            for x0, x1 in iv:
                strips.append(('x', x0, x1, za, zb))
            full = sum(x1 - x0 for x0, x1 in _intervals(edges, zc, 'x'))
            (lcov if zc in lobe else cov).append(round(sum(x1 - x0 for x0, x1 in iv) / max(1e-6, full), 3))
    parts = []
    for ax, a0, a1, b0, b1 in strips:
        if ax == 'x':
            yf = lambda u, b0=b0, b1=b1: yfront(u - 0.006, u + 0.006, b0, b1)
        else:
            yf = lambda u, b0=b0, b1=b1: yfront(b0, b1, u - 0.006, u + 0.006)
        parts.append(strip_solid(a0, a1, b0, b1, yf, end, prm['slat_t'], e_, axis=ax))
    parts += [box_solid(xa, xb, za, zb, y, end, prm['slat_t'], e_) for xa, xb, za, zb, y in boxes]
    info['lobe_rows'] = len(lcov) if kind not in ('VERTICAL', 'MESH') else None
    info['lobe_coverage_rows'] = lcov if kind not in ('VERTICAL', 'MESH') else []
    info['slat_rows'] = len(cov) if kind not in ('VERTICAL', 'MESH') else None
    info['slat_coverage'] = min(cov) if cov else (1.0 if parts else 0.0)
    info['slat_coverage_rows'] = cov
    info['pieces'] = len(parts)
    info['pieces_per_row'] = None if kind in ('VERTICAL', 'MESH') else round(len(strips) / max(1, len(cov) + len(lcov)), 2)
    slats = _merge(parts) if parts else None
    return back, slats, info


def build(bm, spec, ends):
    """Make the sockets in the body and return ({part name: bmesh}, info)."""
    from . import faces as FZ, zones as ZN, panels as PN
    prm = dict(P); prm.update(spec.get('insert_params') or {})
    prm.setdefault('slat_back', 0.012)
    lay = bm.faces.layers.int.get('lr_face') or bm.faces.layers.int.new('lr_face')
    zl = bm.faces.layers.int.get('lr_zone'); pl = bm.faces.layers.int.get('lr_panel')
    L = spec['car']['length']
    parts, info = {}, {}
    jobs = []
    if -1 in ends:
        jobs.append(('grille', -1))
    if spec.get('_insert_lamps', True):
        if -1 in ends:
            jobs.append(('headlamp', -1))
        if 1 in ends:
            jobs.append(('tail_lamp', 1))
    shape = (spec.get('face_params') or {}).get('grille_shape', 'WIDE')
    kind = spec.get('grille_insert') or GRILLE_INSERT.get(shape, 'SLATS')
    for name, end in jobs:
        bm.faces.ensure_lookup_table(); bm.faces.index_update(); bm.verts.index_update()
        if name == 'grille':
            cx_, cz_, a_, b_, n_, _d, _e = FZ.outlines(spec)['grille']
            cl = bm.edges.layers.float.get('crease_edge')

            def prot(v):
                return (v.is_boundary or len({g[pl] for g in v.link_faces}) > 1 or len({g[zl] for g in v.link_faces}) > 1
                        or (cl is not None and any(e[cl] > 0 for e in v.link_edges)))

            def inside(c):
                return (abs(c.x - cx_) / (a_ * 1.05)) ** n_ + (abs(c.z - cz_) / (b_ * 1.05)) ** n_ <= 1.0
            F = [f for f in bm.faces if f[pl] == PN.ID['front_fascia'] and f[zl] == 0 and f.normal.y * end > 0.45 and len(f.verts) == 4
                 and f.calc_center_median().y * end > L / 2 - 0.9 and inside(f.calc_center_median()) and not any(prot(v) for v in f.verts)]
        else:
            z = ZN.NAMES.index('headlights' if name == 'headlamp' else 'taillights')
            F = [f for f in bm.faces if f[zl] == z and len(f.verts) == 4]
        if name == 'grille':                               # 0.12: one ring away from lamps / shut lines / creases, holes filled
            pool = set(F)
            F = erode_dist(F, prm.get('grille_margin', 0.03))
            comps0 = sorted(_components(F), key=lambda c: -len(c))
            F = [f for c in comps0[:2 if shape == 'SPLIT' else 1] for f in c]
            F = fill_holes(F, pool)
        comps = [c for c in _components(F) if len(c) >= 1]
        if name == 'grille' and comps:                    # one grille opening (two for SPLIT): the largest component(s)
            comps.sort(key=lambda c: -len(c))
            comps = comps[:2] if shape == 'SPLIT' else comps[:1]
            if len(comps[0]) < 2:
                info['grille'] = 'skipped: fewer than 2 quads inside the grille outline'
                comps = []
        from . import quality as QC
        keys, good = [], []
        k = 0
        for comp in comps:
            cx = sum(f.calc_center_median().x for f in comp) / len(comp)
            side = '' if abs(cx) < 0.05 else ('.R' if cx > 0 else '.L')
            key = f'{name}{side}' if side or len(comps) == 1 else f'{name}.{k}'
            k += 1
            if not _simple(comp):
                info[key] = 'skipped: opening region is not one simple loop'
                continue
            keys.append(key); good.append(comp)
        if not good:
            continue
        d0 = prm['grille_depth'] if name == 'grille' else prm['lamp_depth']
        # attempts: as is, regularised patch, regularised + shallower; every opening of the job must pass together (symmetry)
        attempts = [(False, d0, 1.0), (True, d0, 1.0), (False, d0, 0.5), (True, d0 * 0.6, 0.5), (True, d0 * 0.4, 0.35), (False, d0, 0.2), (True, d0 * 0.6, 0.2)]
        attempts = [a + ('AVG',) for a in attempts] + [(False, d0, 1.0, 'NORMAL'), (False, d0, 0.5, 'NORMAL'), (True, d0 * 0.6, 0.5, 'NORMAL'), (True, d0 * 0.4, 0.35, 'NORMAL')]   # (regularise, depth, inset scale)
        base = QC.self_intersections(bm)
        chosen, why = None, ''
        regions = [good]
        if name != 'grille':                              # 0.13: second outline for lamps: the zone minus the cells on a crease fold
            cl = bm.edges.layers.float.get('crease_edge')
            alt = []
            for c in good:
                Cs = set(c)

                def folded(f):
                    for e in f.edges:
                        if cl is not None and e[cl] > 0:
                            return True
                        for g in e.link_faces:
                            if g is not f and g in Cs and math.degrees(f.normal.angle(g.normal)) > 30.0:
                                return True
                    return False
                bad_v = {v for f in c if folded(f) for v in f.verts}
                rest = [f for f in c if not any(v in bad_v for v in f.verts)]
                cc = sorted(_components(rest), key=lambda q: -len(q)) if rest else []
                alt.append(cc[0] if cc and len(cc[0]) >= 4 and _simple(cc[0]) else None)
            if all(x is not None for x in alt) and len(alt) == len(good):
                ln = [len(x) for x in alt]
                if max(ln) - min(ln) <= max(2, 0.2 * max(ln)):   # left / right stay comparable (symmetric)
                    regions.append(alt)
        for region in regions:
          if chosen is not None:
              break
          idx = [[f.index for f in c] for c in region]
          for reg, depth, sc, push in attempts:
              test = bm.copy(); test.faces.ensure_lookup_table()
              tf = [[test.faces[i] for i in c] for c in idx]
              if reg:
                  for c in tf:
                      (regularise if name == 'grille' else smooth3d)(test, c) if name != 'grille' else regularise(test, c, end)
              bad_b = bad_p = False
              for c in tf:
                  F3t, nrmt = socket(test, c, depth, prm['support'] * sc, prm['wall'] * sc, None, None, push)
                  pt_ = _patch(F3t, nrmt, depth - prm['setin'], prm['gap'] * sc)
                  ptest = solid(pt_[0], pt_[1], pt_[2], 0.004, 0.004)
                  bad_p |= QC.self_intersections(ptest) > 0; ptest.free()
              bad_b = QC.self_intersections(test) > base
              test.free()
              if not (bad_b or bad_p):
                  chosen = (reg, depth, sc, push); good_used = region; break
              why = 'body' if bad_b else 'part'
        if chosen is None:
            for key in keys:
                info[key] = f'skipped: the opening would self-intersect ({why}) even on a regularised patch'
            continue
        reg, depth, sc, push = chosen
        jp = dict(prm)                                    # parts scale with a shallower socket
        jp['slat_back'] = min(prm['slat_back'], 0.25 * depth); jp['slat_t'] = min(prm['slat_t'], 0.3 * depth)
        jp['lens_t'] = min(prm['lens_t'], 0.3 * (depth - prm['setin']))
        jp['gap'] = prm['gap'] * sc
        crease_clear = good_used is not regions[0]
        good = good_used
        live = [[f for f in c] for c in good]
        if reg:
            for c in live:
                if name == 'grille':
                    regularise(bm, c, end)
                else:
                    smooth3d(bm, c)
        for key, comp in zip(keys, live):
            tag = FZ.ID['grille'] if name == 'grille' else FZ.ID['headlamp_graphic' if name == 'headlamp' else 'tail_lamp_graphic']
            F3, nrm = socket(bm, comp, depth, jp['support'] * sc, jp['wall'] * sc, tag, lay, push)
            out = depth - jp['setin']
            if name == 'grille':
                pts, quads, navg = _patch(F3, nrm, out, jp['gap'])
                pl_ = _patch(F3, nrm, 0.002 + jp['plate_t'], jp['gap'])
                fr, sl, ginfo = grille_parts(pts, quads, navg, end, kind, jp, (pl_[0], pl_[1]))
                parts[f'{key}_backing'] = fr
                if sl is not None:
                    parts[f'{key}_{kind.lower()}'] = sl
                info[key] = dict(regularised=reg, inset_scale=sc, push=push, depth_mm=round(depth * 1000, 1), setin_mm=jp['setin'] * 1000, gap_mm=jp['gap'] * 1000, kind=kind, floor_quads=len(F3), **ginfo)
            else:
                pts, quads, navg = _patch(F3, nrm, out, jp['gap'] + 0.0015)
                parts[f'{key}_lens'] = solid(pts, quads, navg, jp['lens_t'], jp['edge'] * 0.6)
                for g_, e2 in ((jp['gap'], jp['edge'] * 0.6), (jp['gap'], jp['lens_t'])):
                    if QC.self_intersections(parts[f'{key}_lens']) == 0:
                        break                          # thin lens: less rim shrink, then no support rings, rather than cross
                    parts[f'{key}_lens'].free()
                    pts, quads, navg = _patch(F3, nrm, out, g_)
                    parts[f'{key}_lens'] = solid(pts, quads, navg, jp['lens_t'], e2)
                if QC.self_intersections(parts[f'{key}_lens']) > 0:
                    parts.pop(f'{key}_lens').free(); info.setdefault('notes', []).append(f'{key}: lens dropped (would self-intersect)')
                pts2, quads2, _ = _patch(F3, nrm, out - jp['lens_t'] - 0.0005, jp['gap'])
                ht = out - jp['lens_t'] - 0.0025
                if ht > 0.002:
                    parts[f'{key}_housing'] = solid(pts2, quads2, navg, ht, min(jp['edge'], ht / 4))
                info[key] = dict(regularised=reg, inset_scale=sc, push=push, crease_clear=crease_clear, depth_mm=round(depth * 1000, 1), setin_mm=jp['setin'] * 1000, gap_mm=jp['gap'] * 1000, floor_quads=len(F3))
    return parts, info


def box_solid(x0, x1, z0, z1, yf, end, t, e):
    """Slat / stud: a 3x3x3 quad box (cube cut twice per axis) with the inner cuts pulled to e from each face, i.e.
    support loops on all 12 edges. Front face at yf (facing end), depth t behind it. Quads only, valence 3-4."""
    import bmesh
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=2.0)
    bmesh.ops.subdivide_edges(bm, edges=bm.edges[:], cuts=2, use_grid_fill=True)
    ya, yb = (yf, yf - end * t)
    lo_hi = ((x0, x1), (min(ya, yb), max(ya, yb)), (z0, z1))

    def m(u, lo, hi):
        ee = min(e, 0.3 * (hi - lo))
        if u < -0.99: return lo
        if u > 0.99: return hi
        return lo + ee if u < 0 else hi - ee
    for v in bm.verts:
        v.co = Vector(tuple(m(v.co[i], *lo_hi[i]) for i in range(3)))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.normal_update()
    return bm
