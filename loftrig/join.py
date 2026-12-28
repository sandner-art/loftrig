# SPDX-License-Identifier: GPL-3.0-or-later
"""Quad-clean joins on structured host grids (a host loft's station grid, or a revolve grid, is its own surface chart).

* part_join / pylon_join: a block of host cells around the part's footprint is removed; its boundary (2 (rows + cols)
  verts) is matched to the part's ring (equal counts: the block grows, or the part's point count is raised), bridged with
  a Hermite fillet band and relaxed. New poles: 4 valence-5 hole corners per opening. pylon_join does this at both ends of a
  part (wing above, nacelle below).
* conform_join: canopy / cabin / greenhouse loft - host verts under the secondary loft are carried onto it along their
  normals with a smooth fillet falloff. Topology is unchanged, so it is quad-clean by construction.
* blister: smooth raised bump on a host block (same guarantee).
* wheel_arch: arch-shaped opening (round top, flat sill) with a flared rim, a turned-in lip and a closed wheel-well pocket."""
import math
import bmesh
from mathutils import Vector, Matrix
from mathutils.bvhtree import BVHTree
from mathutils.kdtree import KDTree
from . import loft as LF


class JoinError(ValueError):
    pass


class Chart:
    """grid[row][col]: rows run along the host (open), cols around it (wrap)."""

    def __init__(self, bm, grid, faces=None):
        self.bm, self.grid = bm, grid
        self.rows, self.cols = len(grid), len(grid[0])
        self.used = set()          # 0.16: (row, col) of every vert inside / on an opening already cut (mirror pair overlap guard)
        bm.verts.index_update()
        bm.normal_update()
        fs = faces if faces is not None else list(bm.faces)
        vs = sorted({v for f in fs for v in f.verts}, key=lambda v: v.index)
        idx = {v: k for k, v in enumerate(vs)}
        self.tree = BVHTree.FromPolygons([v.co.copy() for v in vs], [[idx[v] for v in f.verts] for f in fs])
        self.kd = KDTree(self.rows * self.cols)
        for j in range(self.rows):
            for i in range(self.cols):
                if grid[j][i].is_valid and grid[j][i].link_faces:
                    self.kd.insert(grid[j][i].co, j * self.cols + i)
        self.kd.balance()

    def sdist(self, p):
        loc, nor, _, d = self.tree.find_nearest(p)
        if loc is None:
            return 1e9
        return d if (p - loc).dot(nor) >= 0 else -d

    def col(self, u, ref):
        return (u + ref) % self.cols


def _match(Wpos, H):
    N = len(H)
    best = None
    for d in (1, -1):
        for s in range(N):
            e = sum((Wpos[(s + d * k) % N] - H[k].co).length_squared for k in range(N))
            if best is None or e < best[0]:
                best = (e, s, d)
    _, s, d = best
    return [(s + d * k) % N for k in range(N)]


def _block(ch, foot, margin):
    f = [ch.kd.find(p)[1] for p in foot]
    fj = [x // ch.cols for x in f]
    fi = [x % ch.cols for x in f]
    ref = fi[0]
    ui = [((i - ref + ch.cols // 2) % ch.cols) - ch.cols // 2 for i in fi]
    return [min(fj) - margin, max(fj) + margin + 1, min(ui) - margin, max(ui) + margin + 1, ref]


def _grow(b, N, prefer_rows=True):
    j0, j1, i0, i1, ref = b
    g = 0
    while 2 * ((j1 - j0) + (i1 - i0)) < N:
        k = g % 4 if prefer_rows else (g + 2) % 4
        if k == 0:
            j0 -= 1
        elif k == 1:
            i0 -= 1
        elif k == 2:
            j1 += 1
        else:
            i1 += 1
        g += 1
    return [j0, j1, i0, i1, ref]


def _cut(ch, b):
    j0, j1, i0, i1, ref = b
    if j0 < 1 or j1 > ch.rows - 2:
        end = 'start (nose)' if j0 < 1 else 'end (tail)'
        raise JoinError(f"The opening reaches the host's {end}: it needs rows {j0}-{j1} of {ch.rows - 1}. "
                        "Fix: keep 'Auto-fix' on (finer host rows, tighter opening), move the part toward the middle, "
                        "or add a host station near the part")
    if (i1 - i0) >= ch.cols - 2:
        raise JoinError(f"The opening wraps right round the host ({i1 - i0} of {ch.cols} columns). "
                        "Fix: raise the host's Points, or make the part thinner than the host")
    g, c = ch.grid, lambda u: ch.col(u, ref)
    cells = {(j, c(u)) for j in range(j0, j1 + 1) for u in range(i0, i1 + 1)}
    if any((jc in ch.used) or not g[jc[0]][jc[1]].is_valid for jc in cells):
        # 0.16: the 0.15 crash ('BMVert has been removed'): this opening overlaps one cut before it - in practice the
        # left / right openings of a mirror pair meeting near the symmetry plane (a part rooted close to the centreline)
        raise JoinError("Two openings overlap on the host (left and right parts meet near the centreline). "
                        "Fix: move the part further out from the centre plane, or turn 'Mirror pair' off for a centreline part (fin)")
    ch.used |= cells
    dead = set()
    for j in range(j0, j1):
        for u in range(i0, i1):
            fa = ch.bm.faces.get((g[j][c(u)], g[j][c(u + 1)], g[j + 1][c(u + 1)], g[j + 1][c(u)]))
            if fa:
                dead.add(fa)
    interior = [g[j][c(u)] for j in range(j0 + 1, j1) for u in range(i0 + 1, i1)]
    bmesh.ops.delete(ch.bm, geom=list(dead), context='FACES_ONLY')
    bmesh.ops.delete(ch.bm, geom=[v for v in interior if v.is_valid and not v.link_faces], context='VERTS')
    walk = [(j0, u) for u in range(i0, i1)] + [(j, i1) for j in range(j0, j1)] + \
           [(j1, u) for u in range(i1, i0, -1)] + [(j, i0) for j in range(j1, j0, -1)]
    return [g[j][c(u)] for j, u in walk], walk


def _relax(loops, iters=8, w=0.5):
    """Laplacian relax of the inner band loops (first and last loops fixed)."""
    N = len(loops[0])
    for _ in range(iters):
        new = {}
        for k in range(1, len(loops) - 1):
            for q in range(N):
                v = loops[k][q]
                avg = (loops[k][(q - 1) % N].co + loops[k][(q + 1) % N].co + loops[k - 1][q].co + loops[k + 1][q].co) / 4
                new[v] = v.co.lerp(avg, w)
        for v, co in new.items():
            v.co = co


def _bridge(bm, H, W, Tw, band, relax):
    """Fillet band from the hole loop H (host verts) to the ring W (BMVerts, same order), arriving along Tw."""
    N = len(H)
    bm.normal_update()
    C = sum((v.co for v in H), Vector()) / N
    loops = [H]
    for k in range(1, band):
        s = k / band
        h00, h10, h01, h11 = 2 * s ** 3 - 3 * s ** 2 + 1, s ** 3 - 2 * s ** 2 + s, -2 * s ** 3 + 3 * s ** 2, s ** 3 - s ** 2
        lp = []
        for q in range(N):
            hv, w = H[q], W[q].co
            n = hv.normal
            th = C - hv.co
            th = (th - th.dot(n) * n).normalized()
            a = (w - hv.co).length
            lp.append(bm.verts.new(h00 * hv.co + h10 * th * a + h01 * w + h11 * Tw * a))
        loops.append(lp)
    loops.append(W)
    for L0, L1 in zip(loops, loops[1:]):
        for q in range(N):
            bm.faces.new((L0[q], L0[(q + 1) % N], L1[(q + 1) % N], L1[q]))
    if relax and band > 1:
        _relax(loops, relax)
    return loops


def _exit_t(ch, ring_at, clearance, reverse=False):
    t_contact = t_out = None
    for k in range(1, 401):
        t = 1 - k / 400 if reverse else k / 400
        md = min(ch.sdist(p) for p in ring_at(t))
        if t_contact is None and md >= 0:
            t_contact = t
        if md >= clearance:
            t_out = t
            break
    if t_contact is None or t_out is None:
        raise JoinError("The part does not leave the host cleanly - move its end inside the host")
    return t_contact, t_out


def _fit(ch, part, ring_at_of, t_contact, margin, auto_points, prefer_rows=True):
    b = _block(ch, ring_at_of(part)(t_contact), margin)
    need = 2 * ((b[1] - b[0]) + (b[3] - b[2]))
    if need > part.N:
        if not auto_points:
            raise JoinError(f"The part needs {need} profile points to match the opening (has {part.N})")
        part.spec['points'] = need
        part = LF.Loft(part.spec)
    return part, _grow(b, part.N, prefer_rows)


def part_join(host_loft, parts, fillet=0.35, band=4, margin=1, auto_points=True, host_hook=None, relax=12, prefer_rows=True, grids=None):
    """parts: list of (part_loft, mirror_x). Returns (bm, report)."""
    bm, grid, ts = LF.build_bmesh(host_loft)
    if host_hook:
        host_hook(bm, grid, ts)
    ch = Chart(bm, grid)
    report = []
    for part, mirror in parts:
        mx = (lambda v: Vector((-v.x, v.y, v.z))) if mirror else (lambda v: Vector(v))
        rof = lambda P: (lambda t: [mx(p) for p in P.ring(t)])
        t_contact, t_out = _exit_t(ch, rof(part), fillet)
        part, b = _fit(ch, part, rof, t_contact, margin, auto_points, prefer_rows)
        H, _ = _cut(ch, b)
        ts_p, rings_p = part.rings(t_out)
        rings_p = [[mx(p) for p in r] for r in rings_p]
        order = _match(rings_p[0], H)
        pv = [[bm.verts.new(r[o]) for o in order] for r in rings_p]
        N = part.N
        tube = []
        for L0, L1 in zip(pv, pv[1:]):
            for q in range(N):
                tube.append(bm.faces.new((L0[q], L0[(q + 1) % N], L1[(q + 1) % N], L1[q])))
        if grids is not None:            # 0.16: the part's own grid, for a later pylon on a joined wing
            grids.append(dict(part=part, mirror=mirror, grid=pv, faces=tube, index=len(report)))
        Tw = part.world_at(t_out)[1]
        _bridge(bm, H, pv[0], mx(Tw) if mirror else Tw, band, relax)
        if part.spec.get('cap_end', 'DOME') != 'OPEN':
            t = ts_p[-1]
            _, T, _, _ = part.spine.at(t)
            LF.attach_cap(bm, pv[-1], part.cap(t, T, part.spec.get('cap_depth', 0.3), part.spec['cap_end']), mx, order)
        report.append(dict(mirror=mirror, t_contact=round(t_contact, 3), t_out=round(t_out, 3), rows=b[:2], cols=b[2:4], points=N))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.normal_update()
    return bm, report


def revolve_into(bm, spec):
    """Nacelle revolve grid built into bm; returns the chart grid (rows = meridian points, cols = around)."""
    from . import profiles as PR
    mer = PR.resample_closed(spec['meridian'], spec['points'], False, 0.6, centre=False)
    ax = Vector(spec['axis']).normalized()
    u = Vector((0, 0, 1)) if abs(ax.z) < 0.9 else Vector((1, 0, 0))
    u = (u - u.dot(ax) * ax).normalized()
    v = ax.cross(u)
    o = Vector(spec['origin'])
    S = spec['segments']
    ring = [[bm.verts.new(o + (u * math.cos(2 * math.pi * k / S) + v * math.sin(2 * math.pi * k / S)) * r + ax * a)
             for r, a in mer] for k in range(S)]
    M = len(mer)
    faces = []
    for k in range(S):
        for i in range(M):
            faces.append(bm.faces.new((ring[k][i], ring[k][(i + 1) % M], ring[(k + 1) % S][(i + 1) % M], ring[(k + 1) % S][i])))
    # chart: rows along the meridian starting at the outer-skin point furthest from the axis... rolled so the outer skin is mid-range
    rr = [r for r, a in mer]
    start = (max(range(M), key=lambda i: rr[i]) + M // 2) % M
    grid = [[ring[k][(start + i) % M] for k in range(S)] for i in range(M)]
    return grid, faces


def pylon_into(bm, wgrid, wfaces, nacelle_spec, pylon_loft, fillet=0.08, band=3, margin=1, relax=12):
    """0.16: pylon + nacelle onto an existing wing grid in bm (a wing rig's own mesh, or the wing part of a joined body)."""
    ngrid, nfaces = revolve_into(bm, nacelle_spec)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    chw, chn = Chart(bm, wgrid, wfaces), Chart(bm, ngrid, nfaces)
    rof = lambda P: P.ring
    tca, toa = _exit_t(chw, pylon_loft.ring, fillet)
    tcb, tob = _exit_t(chn, pylon_loft.ring, fillet, reverse=True)
    if tob <= toa:
        raise JoinError("The pylon is too short for the fillet clearance - raise Drop or lower the nacelle")
    part = pylon_loft
    for _ in range(3):                                      # both openings must match the same point count
        part, ba = _fit(chw, part, rof, tca, margin, True)
        part, bb = _fit(chn, part, rof, tcb, margin, True)
        if 2 * ((ba[1] - ba[0]) + (ba[3] - ba[2])) == part.N == 2 * ((bb[1] - bb[0]) + (bb[3] - bb[2])):
            break
    Ha, _ = _cut(chw, ba)
    Hb, _ = _cut(chn, bb)
    ts = [t for t in part.samples() if toa < t < tob]
    ts = [toa] + ts + [tob]
    rings = [part.ring(t) for t in ts]
    oa = _match(rings[0], Ha)
    pv = [[bm.verts.new(r[o]) for o in oa] for r in rings]
    N = part.N
    for L0, L1 in zip(pv, pv[1:]):
        for q in range(N):
            bm.faces.new((L0[q], L0[(q + 1) % N], L1[(q + 1) % N], L1[q]))
    _bridge(bm, Ha, pv[0], part.world_at(toa)[1], band, relax)
    last = pv[-1]
    ob = _match([v.co for v in last], Hb)
    _bridge(bm, Hb, [last[o] for o in ob], -part.world_at(tob)[1], band, relax)
    return dict(t_root=round(toa, 3), t_tip=round(tob, 3), wing_block=ba[:4], nacelle_block=bb[:4], points=N)


def pylon_join(wing_loft, nacelle_spec, pylon_loft, mirror=False, fillet=0.08, band=3, margin=1, relax=12):
    """Wing + pylon + nacelle as one quad-clean body: the pylon's root joins the wing, its tip joins the nacelle.
    The pylon spine runs from inside the wing (t = 0) down into the nacelle (t = 1)."""
    bm, wgrid, _ = LF.build_bmesh(wing_loft)
    rep = pylon_into(bm, wgrid, list(bm.faces), nacelle_spec, pylon_loft, fillet, band, margin, relax)
    if mirror:
        geom = bm.verts[:] + bm.edges[:] + bm.faces[:]
        d = bmesh.ops.duplicate(bm, geom=geom)
        bmesh.ops.scale(bm, vec=(-1, 1, 1), verts=[g for g in d['geom'] if isinstance(g, bmesh.types.BMVert)])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.normal_update()
    return bm, rep


def conform_join(bm, grid, sec_loft, fillet_cells=2, max_reach=None):
    """Carry host verts onto a secondary loft (canopy, cabin, greenhouse) along their normals; smooth fillet falloff."""
    sb, _, _ = LF.build_bmesh(sec_loft)
    tree = BVHTree.FromBMesh(sb)
    sb.free()
    bm.normal_update()
    R, Cn = len(grid), len(grid[0])
    hit = {}
    for j in range(R):
        for i in range(Cn):
            v = grid[j][i]
            n = v.normal
            loc, hn, _, dist = tree.ray_cast(v.co - n * 1e-4, n, max_reach or 1e9)
            if loc is not None and hn.dot(n) > 0:          # leaving the secondary loft: this vert is under it
                hit[(j, i)] = loc
    if not hit:
        raise JoinError("The secondary loft does not sit over the host - move it onto the host surface")
    # fillet: distance in cells to the nearest un-hit vert
    dist = {}
    for (j, i) in hit:
        best = fillet_cells + 1
        for dj in range(-fillet_cells, fillet_cells + 1):
            for di in range(-fillet_cells, fillet_cells + 1):
                jj, ii = j + dj, (i + di) % Cn
                if 0 <= jj < R and (jj, ii) not in hit:
                    best = min(best, max(abs(dj), abs(di)))
        dist[(j, i)] = best
    moved = 0
    for k, loc in hit.items():
        f = min(1.0, dist[k] / (fillet_cells + 1))
        f = f * f * (3 - 2 * f)
        v = grid[k[0]][k[1]]
        v.co = v.co.lerp(loc, f)
        moved += 1
    bm.normal_update()
    return moved


def blister(bm, grid, t_range, col_half, height, ts, centre_col=0, power=2.0):
    """Raise a smooth canopy / cabin bump on the host grid between spine params t_range, +-col_half columns about centre_col."""
    rows, Nh = len(grid), len(grid[0])
    bm.normal_update()
    nors = {v: v.normal.copy() for r in grid for v in r}
    t0, t1 = t_range
    moved = 0
    for j in range(rows):
        if not (t0 < ts[j] < t1):
            continue
        u = (ts[j] - t0) / (t1 - t0)
        fu = math.sin(math.pi * u) ** (1.0 / power)
        for di in range(-col_half, col_half + 1):
            v = abs(di) / (col_half + 1)
            fv = math.cos(0.5 * math.pi * v) ** power
            vert = grid[j][(centre_col + di) % Nh]
            vert.co += nors[vert] * height * fu * fv
            moved += 1
    bm.normal_update()
    return moved


BOTTOM_LIFT, FLOOR_KEEP, CORNER, R1_CORNER, SQUARE = 1.5, 0.35, 0.35, 0.5, 4.0


def surface_cache(bm, grid):
    """Positions and normals of a host grid before any openings are cut (shared by several arches)."""
    bm.normal_update()
    R, Cn = len(grid), len(grid[0])
    return ({(j, i): grid[j][i].co.copy() for j in range(R) for i in range(Cn)},
            {(j, i): grid[j][i].normal.copy() for j in range(R) for i in range(Cn)})


def swell_side(bm, grid, surface, c, radius, flare, reach):
    """0.19: push the body side outwards round a wheel: by flare at the opening, fading smoothly to nothing at reach
    metres from it. The fade follows circles round the wheel, so the flare has no corners. Updates the surface tables."""
    pos, nrm = surface
    side = 1.0 if c.x >= 0 else -1.0
    R, Cn = len(grid), len(grid[0])

    def push(p):
        t = min(1.0, max(0.0, (math.hypot(p.y - c.y, max(p.z - c.z, 0.0)) - radius) / reach))
        k = min(1.0, max(0.0, (p.x * side - 0.55 * abs(c.x)) / (0.35 * abs(c.x))))
        return side * flare * (1 - t ** 3 * (10 - 15 * t + 6 * t * t)) * k * k * (3 - 2 * k)
    for key, p in list(pos.items()):
        d = push(p)
        if d:
            pos[key] = Vector((p.x + d, p.y, p.z))
            v = grid[key[0]][key[1]]
            if v is not None and v.is_valid:
                v.co.x += d
    for j in range(R):
        for i in range(Cn):
            if (j, i) in pos and pos[(j, i)].x * side > 0:
                a = pos[(min(R - 1, j + 1), i)] - pos[(max(0, j - 1), i)]
                b = pos[(j, (i + 1) % Cn)] - pos[(j, (i - 1) % Cn)]
                n = a.cross(b)
                if n.length > 1e-12:
                    n.normalize()
                    nrm[(j, i)] = n if n.dot(nrm[(j, i)]) > 0 else -n


def wheel_arch(bm, grid, centre, radius, depth=0.22, flare=0.025, lip=0.02, flange=0.07, sill=0.08, margin=1, surface=None, corner=None, r1_corner=None, reach=0.0):
    corner = CORNER if corner is None else corner
    r1_corner = R1_CORNER if r1_corner is None else r1_corner
    """Wheel arch on a host grid: round-topped opening (flat sill at -sill * radius) with a flared rim, a rolled lip,
    a return flange into the body and a closed wheel-well. Every new vertex comes from the host chart (bilinear surface
    in (row, column) parameters), so the opening, the lip and the well never leave the removed block.
    0.19: reach > 0 spreads the flare over that distance round the wheel, as a swelling of the body side that ends on
    a circle; with reach 0 the flare is a ramp inside the removed block, as before."""
    R, Cn = len(grid), len(grid[0])
    bm.normal_update()
    if surface is None:
        surface = surface_cache(bm, grid)
    if reach > 0.0 and flare > 0.0:
        swell_side(bm, grid, surface, Vector(centre), radius, flare, reach)
        flare = 0.0
    pos, nrm = surface
    c = Vector(centre)
    side = 1.0 if c.x >= 0 else -1.0
    xmax = max(abs(p.x) for p in pos.values())
    cand = [k for k, p in pos.items() if p.x * side > 0.6 * xmax]
    jc, ic = min(cand, key=lambda k: abs(pos[k].y - c.y) + abs(pos[k].z - c.z))

    def S(u, v, tab=pos):
        j = max(0, min(R - 2, int(math.floor(u))))
        fu = u - j
        i = int(math.floor(v))
        fv = v - i
        a, b = tab[(j, i % Cn)], tab[(j + 1, i % Cn)]
        cc, d = tab[(j, (i + 1) % Cn)], tab[(j + 1, (i + 1) % Cn)]
        return (a * (1 - fu) + b * fu) * (1 - fv) + (cc * (1 - fu) + d * fu) * fv

    def Nn(u, v):
        return S(u, v, nrm).normalized()
    # metric charts: arc length along the column direction (at row jc) and the row direction (at column ic)
    sgn = 1.0 if pos[(jc, (ic + 1) % Cn)].z > pos[(jc, (ic - 1) % Cn)].z else -1.0
    H2 = Cn // 2 - 1
    vk = list(range(-H2, H2 + 1))
    vs = [0.0]
    for k in range(1, H2 + 1):
        vs.append(vs[-1] + (pos[(jc, (ic + int(sgn) * k) % Cn)] - pos[(jc, (ic + int(sgn) * (k - 1)) % Cn)]).length)
    vneg = [0.0]
    for k in range(1, H2 + 1):
        vneg.append(vneg[-1] - (pos[(jc, (ic - int(sgn) * k) % Cn)] - pos[(jc, (ic - int(sgn) * (k - 1)) % Cn)]).length)
    vtab = list(zip([-k for k in range(H2, 0, -1)] + list(range(0, H2 + 1)), vneg[:0:-1] + vs))   # (offset in 'up' cols, metres up)
    us = [0.0]
    for jj in range(1, R):
        us.append(us[-1] + (pos[(jj, ic)] - pos[(jj - 1, ic)]).length)

    def inv(tab, d):
        for (k0, d0), (k1, d1) in zip(tab, tab[1:]):
            if d0 <= d <= d1 and d1 > d0:
                return k0 + (k1 - k0) * (d - d0) / (d1 - d0)
        return tab[0][0] if d < tab[0][1] else tab[-1][0]
    utab = list(zip(range(R), us))
    ydir = 1.0 if pos[(min(R - 1, jc + 1), ic)].y > pos[(jc, ic)].y else -1.0
    ucm = us[jc] + (c.y - pos[(jc, ic)].y) * ydir           # metres along the rows at the wheel centre
    zs = [(k, pos[(jc, (ic + int(sgn) * k) % Cn)].z) for k in range(-H2, H2 + 1)]
    vtd = dict(vtab)
    best = None
    for (k0, z0), (k1, z1) in zip(zs, zs[1:]):          # the crossing of the wheel-centre height nearest to column ic
        if (z0 - c.z) * (z1 - c.z) <= 0 and z1 != z0:
            kk = k0 + (k1 - k0) * (c.z - z0) / (z1 - z0)
            if best is None or abs(kk) < abs(best):
                best = kk
    if best is None:
        best = 0.0
    k0 = int(math.floor(best))
    vcm = vtd[k0] + (vtd.get(k0 + 1, vtd[k0]) - vtd[k0]) * (best - k0)

    def P(mx, my):
        """metres (along the body, up the side) from the wheel centre -> chart parameters (row, column)."""
        return inv(utab, ucm + mx), ic + int(sgn) * inv(vtab, vcm + my) if sgn > 0 else ic - inv(vtab, vcm + my)
    uc, vc = P(0.0, 0.0)
    ua, ub_ = P(-radius, 0.0)[0], P(radius, 0.0)[0]
    j0, j1 = int(math.floor(min(ua, ub_))) - margin, int(math.ceil(max(ua, ub_))) + margin
    if j0 < 1 or j1 > R - 2:
        raise JoinError("The wheel arch does not fit on the body - check the wheel position and radius")
    # open arch: the cut runs down the side, over the rocker and into the floor up to the inner well wall
    side_x = min(abs(pos[(jj, ic)].x) for jj in range(j0, j1 + 1))
    D = min(depth, 0.45 * side_x)                                   # well depth clamped to the local half-width
    xw = side * (side_x - D)
    def vt(k):
        k0_ = int(math.floor(k))
        return vtd[k0_] + (vtd.get(k0_ + 1, vtd[k0_]) - vtd[k0_]) * (k - k0_)

    def floor_x(u, k):
        """Distance from the centre plane, k columns below the hub column."""
        return S(u, ic - int(sgn) * k).x * side
    kb = None
    for k in range(1, H2):                                          # the wall must clear the floor edge in every row
        i_ = (ic - int(sgn) * k) % Cn
        if nrm[(jc, i_)].z < -0.7 and abs(pos[(jc, i_)].x) <= abs(xw) + 1e-6 \
                and all(floor_x(jj, k - FLOOR_KEEP) <= abs(xw) + 1e-6 for jj in range(j0 + 1, j1)):
            kb = k
            break
    if kb is None:
        raise JoinError("No floor found under the wheel arch")
    ybot = vt(-kb + 0.5) - vcm                                       # metres from the wheel centre to the floor cut edge
    vb = P(0.0, radius)[1]
    if sgn > 0:
        i0, i1 = ic - kb, int(math.ceil(vb)) + margin
    else:
        i0, i1 = int(math.floor(vb)) - margin, ic + kb
    if (i1 - i0) >= Cn // 2:
        raise JoinError("The wheel arch is too tall for the body")
    zfl = min(pos[(jj, (ic - int(sgn) * kb) % Cn)].z for jj in range(j0, j1 + 1))
    ch = Chart(bm, grid)
    H, walk = _cut(ch, [j0, j1, i0, i1, 0])
    ub = i0 if sgn > 0 else i1                       # the floor-side column
    ut = i1 if sgn > 0 else i0
    hgt, wid = (i1 - i0), (j1 - j0)

    rc = corner * min(-ybot, radius)                             # rounded floor corners of the opening outline
    Lv, La = -ybot - rc, math.pi * radius
    Lc = 0.5 * math.pi * rc

    def outline(j, u):
        """walk node -> (metres along, metres up) on the opening outline: rounded floor corners, two drops, the arc,
        and the floor line. Corner nodes sit at 45 degrees on the rounded corners, so no strip quad folds there."""
        if u == ub:
            f = (j - j0) / wid
            if j in (j0, j1):
                sx = 1.0 if j == j1 else -1.0
                return sx * (radius - rc + rc * math.cos(math.pi / 4)), ybot + rc - rc * math.sin(math.pi / 4)
            return (-1 + 2 * f) * (radius - rc), ybot
        tot = 2 * (Lc / 2 + Lv) + La
        s1 = Lc / 2 + Lv + La / 4                                  # walk corners land at 45 / 135 degrees on the arc
        if j == j1:
            lam = abs(u - ub) / hgt * s1
        elif u == ut:
            lam = s1 + (j1 - j) / wid * (La / 2)
        else:
            lam = s1 + La / 2 + abs(ut - u) / hgt * s1
        if lam <= Lc / 2:                                         # second half of the rounded corner (45 -> 0 deg)
            a = math.pi / 4 * (1 - lam / (Lc / 2))
            return radius - rc + rc * math.cos(a), ybot + rc - rc * math.sin(a)
        lam -= Lc / 2
        if lam <= Lv:
            return radius, ybot + rc + lam
        lam -= Lv
        if lam <= La:
            th = lam / radius
            return radius * math.cos(th), radius * math.sin(th)
        lam -= La
        if lam <= Lv:
            return -radius, -lam
        lam -= Lv
        a = math.pi / 4 * min(1.0, lam / (Lc / 2))
        return -(radius - rc + rc * math.cos(a)), ybot + rc - rc * math.sin(a)
    def to_wall(u, v):
        """0.18.1: slide the floor end of the opening so its edge lies under the well wall in every row, not only at
        the wheel centre: a floor edge inboard of the wall made the return flange cut through the wall."""
        k = (ic - v) * int(sgn)
        if k <= 0:
            return u, v
        lo, hi = 0.0, kb - FLOOR_KEEP
        for _ in range(24):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if floor_x(u, mid) > abs(xw) else (lo, mid)
        ke = kb - 0.5
        k += (hi - ke) * min(1.0, k / ke) ** 2
        return u, ic - int(sgn) * k
    OL = [outline(j, u) for j, u in walk]
    Ap = [to_wall(*P(*o)) for o in OL]
    corners = {(j0, i0), (j0, i1), (j1, i0), (j1, i1)}
    R1p = [(j + (q[0] - j) * (r1_corner if (j, u) in corners else 0.5), u + (q[1] - u) * (r1_corner if (j, u) in corners else 0.5))
           for (j, u), q in zip(walk, Ap)]
    cen = S(uc, vc)
    loops = [H]
    R1 = [bm.verts.new(S(*p) + Nn(*p) * flare * 0.5) for p in R1p]
    A = [bm.verts.new(S(*p) + Nn(*p) * flare) for p in Ap]
    lipv, flv = [], []
    rim, base, turn = [], [], []
    for p in Ap:
        s, n = S(*p), Nn(*p)
        inw = cen - s
        inw = (inw - inw.dot(n) * n).normalized()
        rim.append(s + n * (flare + lip * 0.6) + inw * lip)
        base.append(s + inw * lip * 1.6)
        turn.append(max(0.0, min(1.0, -n.z)))                      # 0 on the side, 1 on the floor
    # 0.18.1: the flange lies on the straight lines from the lip to the wall, so it can neither pass the wall nor fold
    # where a tight rocker turns the surface normals; the wall starts above the highest point of the floor edge
    axis_z = c.z + 0.25 * radius
    floor_top = max([b.z for b, w in zip(base, turn) if w > 0.7] or [zfl])
    rise = min(flange, 0.35 * max(0.0, axis_z - floor_top))
    zb = min(max(zfl + flange * BOTTOM_LIFT, floor_top + 1.3 * rise), floor_top + 0.6 * max(0.0, axis_z - floor_top))
    deck = []                                                      # (y, height) of the bonnet or boot above the wall
    for jj in range(j0, j1 + 1):
        for k in range(1, H2):
            q = pos[(jj, (ic + int(sgn) * k) % Cn)]
            if q.z > c.z and abs(q.x) <= abs(xw):
                deck.append((q.y, q.z))
                break
    ztop = c.z + 0.94 * radius
    deck.sort()
    zhub = max(c.z, zb + 0.15 * (ztop - zb))

    def under_deck(y, z):
        if not deck:
            return z
        roof = deck[0][1] if y <= deck[0][0] else deck[-1][1]
        for (y0, z0), (y1, z1) in zip(deck, deck[1:]):
            if y0 <= y <= y1 and y1 > y0:
                roof = z0 + (z1 - z0) * (y - y0) / (y1 - y0)
        return max(zhub, min(z, roof - 0.03))

    def plate_pt(o, sA):
        mx, my = o
        if my >= 0:
            th = math.atan2(my, mx)
            e = 2.0 / SQUARE                                          # squarer liner: real corners at the walk corners
            y = math.copysign(radius * abs(math.cos(th)) ** e, sA.y - c.y)
            y = c.y + 0.94 * y
            return Vector((xw, y, under_deck(y, zhub + (ztop - zhub) * abs(math.sin(th)) ** e)))
        return Vector((xw, c.y + 0.94 * (sA.y - c.y), zb + (zhub - zb) * (1 - my / ybot)))
    plate = {}
    for k, o, p in zip(walk, OL, Ap):
        plate[k] = plate_pt(o, S(*p))
        if k in corners and k[1] == ub:       # liner bottom corners stay square (the body outline is rounded there)
            plate[k] = Vector((xw, c.y + 0.94 * (S(*p).y - c.y) * radius / max(1e-6, abs(o[0])), zb))
    for k, e, b in zip(walk, rim, base):
        lipv.append(bm.verts.new(e))
        flv.append(bm.verts.new(b.lerp(plate[k], min(0.5, flange / max(1e-6, (plate[k] - b).length)))))
    back = [bm.verts.new(plate[k]) for k in walk]
    loops += [R1, A, lipv, flv, back]
    NP = len(H)
    tag = bm.faces.layers.int.get('lr_arch') or bm.faces.layers.int.new('lr_arch')
    for k, (L0, L1) in enumerate(zip(loops, loops[1:])):
        for q in range(NP):
            f = bm.faces.new((L0[q], L0[(q + 1) % NP], L1[(q + 1) % NP], L1[q]))
            f[tag] = k + 1
    node = {k: v for k, v in zip(walk, back)}
    c00, c10, c01, c11 = plate[(j0, i0)], plate[(j1, i0)], plate[(j0, i1)], plate[(j1, i1)]
    for jj in range(j0 + 1, j1):                                  # flat liner wall: Coons patch on the plane x = xw
        for uu in range(i0 + 1, i1):
            s_, t_ = (jj - j0) / wid, (uu - i0) / hgt
            p = ((1 - t_) * plate[(jj, i0)] + t_ * plate[(jj, i1)] + (1 - s_) * plate[(j0, uu)] + s_ * plate[(j1, uu)]
                 - ((1 - s_) * (1 - t_) * c00 + s_ * (1 - t_) * c10 + (1 - s_) * t_ * c01 + s_ * t_ * c11))
            node[(jj, uu)] = bm.verts.new(p)
    for jj in range(j0, j1):
        for uu in range(i0, i1):
            f = bm.faces.new((node[(jj, uu)], node[(jj, uu + 1)], node[(jj + 1, uu + 1)], node[(jj + 1, uu)]))
            f[tag] = 9
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.normal_update()
    return dict(rows=(j0, j1), cols=(i0, i1), opening_points=NP, well_depth=round(D, 3), floor_z=round(zfl, 3))



def is_host_like(spec):
    """0.15: which rig of a selected pair is the host: not a wing/fin template, and the bigger section."""
    return spec.get('template') != 'WING'


def _centreline(ps):
    """0.16: a part whose spine lies on the centre plane (fin, rudder, sail) has no mirror twin."""
    try:
        m = ps.get('_matrix')
        return all(abs((m @ Vector(p) if m is not None else p)[0]) < 1e-4 for p in ps['spine'])
    except Exception:
        return False


def part_join_auto(host_spec, part_specs, mirror=True, fillet=0.3, band=4, margin=1, auto_fix=True, host_hook=None, after=None):
    """0.15: part_join with automatic fixes for the common 'opening reaches the host's ends' case. Attempts, in order:
    as asked; opening grown around the part instead of along the host; no extra margin; host rows refined (segments
    x2, then x3) so the opening fits between the host's end rows. Returns (bm, report, fix) - fix names what was changed."""
    attempts = [('as asked', margin, True, 1)]
    if auto_fix:
        attempts += [('opening grown around the part', margin, False, 1), ('no host margin', 0, False, 1),
                     ('host rows x2', margin, True, 2), ('host rows x2, grown around', 0, False, 2), ('host rows x3', 0, False, 3)]
    last = None
    for name, mg, pr, mult in attempts:
        hs = dict(host_spec)
        seg = hs.get('segments', 4)
        if mult > 1 and isinstance(seg, int) and seg > 0:
            hs['segments'] = seg * mult
        elif mult > 1:
            hs['density'] = hs.get('density', 1.0) * mult
        plist = []
        for ps in part_specs:
            plist.append((LF.Loft(dict(ps)), False))
            if ps.get('_mirror', mirror and not _centreline(ps)):          # 0.16: per-part mirror (a fin on the centreline is never mirrored)
                plist.append((LF.Loft(dict(ps)), True))
        bm = None
        try:
            gr = []
            bm, rep = part_join(LF.Loft(hs), plist, fillet, band, mg, prefer_rows=pr, host_hook=host_hook, grids=gr)
            if after is not None:        # 0.16: later recipe steps on the joined parts (pylons on a joined wing)
                rep = dict(parts=rep, after=after(bm, gr))
            return bm, rep, name, hs
        except JoinError as e:
            if bm is not None:
                bm.free()
            last = e
    raise last
