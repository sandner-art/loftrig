# SPDX-License-Identifier: GPL-3.0-or-later
"""Car zones in the body chart: rows (stations) are placed exactly at each zone's u-boundary before lofting
(spec['extra_y']), and the v-boundaries are whole profile columns, so every zone is a rectangle of loft cells bounded
by real edge loops. On the nose / tail caps, zones continue through the transition rings by profile column, and
bumpers take whole rows of the cap grid, so cap zones are clean shapes too.
Faces get 'lr_zone' and material_index = zone id. Zone operators (inset, bumper split, shut line) work on the
tagged faces and keep everything quads."""
import math
import bmesh
from mathutils import Vector

NAMES = ['body', 'windshield', 'side_glass', 'rear_window', 'headlights', 'taillights', 'front_bumper', 'rear_bumper',
         'front_fender', 'rear_fender']
ID = {n: k for k, n in enumerate(NAMES)}
COLOURS = [(0.72, 0.74, 0.78), (0.25, 0.55, 0.95), (0.35, 0.75, 1.0), (0.2, 0.4, 0.85), (1.0, 0.92, 0.4), (0.95, 0.2, 0.2),
           (0.35, 0.35, 0.38), (0.45, 0.45, 0.48), (0.5, 0.85, 0.45), (0.3, 0.7, 0.35)]
ZONES = {
    'SALOON': dict(windshield=(0.27, 0.41), rear_window=(0.66, 0.80), lights_u=0.07, light_band=(0.28, 0.06), bumper_h=0.30, fender=0.22),
    'SPORTS': dict(windshield=(0.36, 0.50), rear_window=(0.64, 0.90), lights_u=0.07, light_band=(0.26, 0.06), bumper_h=0.26, fender=0.22),
    'SUV': dict(windshield=(0.24, 0.36), rear_window=(0.93, 0.985), lights_u=0.06, light_band=(0.30, 0.06), bumper_h=0.34, fender=0.24),
}


def params(spec):
    Z = dict(ZONES.get(spec.get('preset', 'SALOON'), ZONES['SALOON']))
    Z.update(spec.get('zone_params', {}))
    return Z


def boundary_ys(spec):
    """World y of every zone u-boundary (rows are placed there before lofting)."""
    P, Z = spec['car'], params(spec)
    L = P['length']
    y0 = -L / 2
    yf = y0 + P['front_overhang']
    yr = yf + P['wheelbase']
    us = list(Z['windshield']) + list(Z['rear_window']) + list(Z.get('side_glass', ())) + [x for b in Z.get('pillar_bands', []) for x in b] + [Z['lights_u'], 1 - Z['lights_u'], Z['lights_u'] + 0.05, 0.95 - Z['lights_u']]
    ys = [y0 + u * L for u in us if 0 < u < 1]
    ys += [yf - P['tyre_r'] - Z['fender'], yf + P['tyre_r'] + Z['fender'], yr - P['tyre_r'] - Z['fender'], yr + P['tyre_r'] + Z['fender']]
    return sorted(ys)


def apply_zones(bm, spec, grid, ts):
    P, Z = spec['car'], params(spec)
    L, belt, clr, W = P['length'], P['belt'], P['clearance'], P['width']
    y0 = -L / 2
    yf = y0 + P['front_overhang']
    yr = yf + P['wheelbase']
    lay = bm.faces.layers.int.get('lr_zone') or bm.faces.layers.int.new('lr_zone')
    arch = bm.faces.layers.int.get('lr_arch')
    cap = bm.faces.layers.int.get('lr_cap')
    bm.normal_update()
    Rn, N = len(grid), len(grid[0])
    rowy = []
    for j in range(Rn):
        vs = [v for v in grid[j] if v.is_valid]
        rowy.append(sum(v.co.y for v in vs) / max(1, len(vs)))

    def u_of(j):
        return (rowy[j] - y0) / L

    def ref_row(u):
        return min(range(Rn), key=lambda j: abs(u_of(j) - u))

    def colset(j, pred):
        out = set()
        for i in range(N):
            v = grid[j][i]
            if v.is_valid and pred(v.co, v.normal):
                out.add(i)
        return out
    cab = ref_row(0.5 * (Z['windshield'][1] + Z['rear_window'][0]))
    top = colset(cab, lambda c, n: c.z > belt + 0.04 and abs(n.x) < 0.75)
    sideg = colset(cab, lambda c, n: c.z > belt + 0.04 and abs(n.x) >= 0.75)
    bc = spec.get('_belt_col')
    if bc is not None:                       # 0.8: the snapped belt column is the DLO base (exactly the beltline hard point)
        sideg |= {bc % N, (N - bc) % N}
        for sgn_ in (1, -1):                 # 0.9: the DLO runs contiguously from the belt column up the glass face
            i = bc - 1                       # the belt column itself may sit on the shoulder ledge (normal up): start above it
            while 0 < i < N // 2:
                v = grid[cab][(sgn_ * i) % N]
                if not v.is_valid or (abs(v.normal.x) < 0.6 and i != bc - 1) or v.co.z < belt - 0.01:
                    break
                sideg.add((sgn_ * i) % N)
                i -= 1
    lb = Z['light_band']
    lights_f = colset(ref_row(Z['lights_u'] * 0.5), lambda c, n: belt - lb[0] <= c.z <= belt - lb[1] and abs(c.x) > 0.2 * W)
    lights_r = colset(ref_row(1 - Z['lights_u'] * 0.5), lambda c, n: belt - lb[0] <= c.z <= belt - lb[1] and abs(c.x) > 0.2 * W)
    bump_f = colset(ref_row(Z['lights_u'] * 0.5), lambda c, n: c.z <= clr + Z['bumper_h'] and n.z > -0.7)
    bump_r = colset(ref_row(1 - Z['lights_u'] * 0.5), lambda c, n: c.z <= clr + Z['bumper_h'] and n.z > -0.7)
    jf = ref_row((yf - y0) / L)
    fend = colset(jf, lambda c, n: c.z < belt - 0.02 and abs(n.x) > 0.6 and c.z > clr + 0.03)
    fr = P['tyre_r'] + Z['fender'] + 1e-3

    def cell_zone(j, i):
        u = 0.5 * (u_of(j) + u_of(j + 1))
        cy = 0.5 * (rowy[j] + rowy[j + 1])
        both = lambda s: i in s and (i + 1) % N in s
        if Z['windshield'][0] <= u <= Z['windshield'][1] and both(top):
            return 1
        sg = Z.get('side_glass', (Z['windshield'][1], Z['rear_window'][0]))
        if sg[0] <= u <= sg[1] and both(sideg) and not any(b0 <= u <= b1 for b0, b1 in Z.get('pillar_bands', [])):
            if bc is not None and min(grid[j][i].co.z, grid[j][(i + 1) % N].co.z, grid[j + 1][i].co.z, grid[j + 1][(i + 1) % N].co.z) < belt - 0.002:
                return 0                     # the belt column could not reach the beltline here: keep the DLO base on the belt
            return 2
        if Z['rear_window'][0] <= u <= Z['rear_window'][1] and both(top):
            return 3
        if u <= Z['lights_u'] and both(lights_f):
            return 4
        if u >= 1 - Z['lights_u'] and both(lights_r):
            return 5
        if u <= Z['lights_u'] + 0.05 and both(bump_f):
            return 6
        if u >= 0.95 - Z['lights_u'] and both(bump_r):
            return 7
        if both(fend) and abs(cy - yf) <= fr:
            return 8
        if both(fend) and abs(cy - yr) <= fr:
            return 9
        return 0
    cell = {}
    for j in range(Rn - 1):
        for i in range(N):
            a, b = grid[j][i], grid[j + 1][(i + 1) % N]
            if a.is_valid and b.is_valid:
                fs = set(a.link_faces) & set(b.link_faces)
                for f in fs:
                    cell[f] = (j, i)
    # cap grid: bumper rows (by the grid's centre column)
    capb = {}
    if cap is not None:
        for f in bm.faces:
            k = f[cap]
            if k and (k // 10000) % 10 == 2:
                s, i, jj = k // 100000, (k % 10000) // 100, k % 100
                capb.setdefault(s, []).append((i, jj, f.calc_center_median().z))
    jb = {}
    for s, lst in capb.items():
        imid = sorted({i for i, _, _ in lst})[len({i for i, _, _ in lst}) // 2]
        zs = sorted((jj, z) for i, jj, z in lst if i == imid)
        jb[s] = max([jj + 1 for jj, z in zs if z <= clr + Z['bumper_h']] or [0])
    count = [0] * len(NAMES)
    for f in bm.faces:
        z = 0
        if arch is not None and f[arch]:
            c = f.calc_center_median()
            # the whole arch (rim, lip, flange, well) joins its fender, so the fender is a disc with one outer boundary
            z = 8 if abs(c.y - yf) <= fr else 9 if abs(c.y - yr) <= fr else 0
        elif f in cell:
            z = cell_zone(*cell[f])
        elif cap is not None and f[cap]:
            k = f[cap]
            s, kind = k // 100000, (k // 10000) % 10
            if kind == 1:
                i = k % 10000
                both = lambda S_: i in S_ and (i + 1) % N in S_
                if s == 1:
                    z = 4 if both(lights_f) else 6 if both(bump_f) else 0
                else:
                    z = 5 if both(lights_r) else 7 if both(bump_r) else 0
            elif kind == 2 and (k % 100) < jb.get(s, 0):
                z = 6 if s == 1 else 7
        f[lay] = z
    # zone separation: two different zones never share a vertex, so operator rings never stack poles (valence <= 6)
    for _ in range(6):
        demote = set()
        for v in bm.verts:
            zs = {f[lay] for f in v.link_faces} - {0}
            if len(zs) < 2:
                continue
            fixed = {f[lay] for f in v.link_faces if arch is not None and f[arch]}
            keep = min(fixed) if fixed else min(zs)          # arch faces stay with their fender, else the lower id wins
            demote.update(f for f in v.link_faces if f[lay] not in (0, keep) and not (arch is not None and f[arch]))
        if not demote:
            break
        for f in demote:
            f[lay] = 0
    for f in bm.faces:
        z = f[lay]
        f.material_index = z
        count[z] += 1
    return dict(zip(NAMES, count))


def ensure_materials(ob):
    from .keep import ensure_slots
    return ensure_slots(ob, 'ZONE', NAMES, COLOURS)


# ------------------------------------------------------------------ zone operators
EVEN = True
REL = True


def _zone_faces(bm, zid):
    lay = bm.faces.layers.int.get('lr_zone')
    return [f for f in bm.faces if f[lay] == zid]


def _tag(bm, faces, zid):
    lay = bm.faces.layers.int.get('lr_zone')
    for f in faces:
        f[lay] = zid
        f.material_index = zid


def _inset(bm, F, frac, push=0.0, nrm=None):
    """Loop-cut style inset of a face region: every boundary vertex slides a fraction of the way along its own
    inward edge (or towards the opposite corner of a corner cell), so the new loop always lies inside the boundary
    cells and cannot cross anything. Returns (ring faces, {old boundary vert: new vert})."""
    Fs = set(F)
    B = [e for f in F for e in f.edges if sum(1 for g in e.link_faces if g in Fs) == 1]
    Bs = set(B)
    VB = {v for e in B for v in e.verts}
    nv = {}
    bm.verts.index_update()                  # 0.18: fixed creation order, so equal inputs give equal vertex numbering
    for v in sorted(VB, key=lambda v: v.index):
        tg = [e.other_vert(v) for e in v.link_edges if e not in Bs and any(g in Fs for g in e.link_faces)]
        if not tg:
            for g in v.link_faces:
                if g in Fs:
                    vs = list(g.verts)
                    tg.append(vs[(vs.index(v) + 2) % len(vs)])
        t = sum((w.co for w in tg), Vector()) / len(tg)
        n = nrm[v] if nrm else v.normal
        nv[v] = bm.verts.new(v.co.lerp(t, frac) - n * push)
    lay = bm.faces.layers.int.get('lr_zone')
    ring, newF, todo, rings = [], [], [], []
    pl = bm.faces.layers.int.get('lr_panel')
    rpan = {}
    for f in F:
        vs = list(f.verts)
        for k in range(len(vs)):
            a_, b_ = vs[k], vs[(k + 1) % len(vs)]
            if bm.edges.get((a_, b_)) in Bs:
                rings.append((a_, b_))
                if pl is not None:
                    rpan[(a_, b_)] = f[pl]
        if any(v in VB for v in vs):
            todo.append((vs, f[lay], f.material_index, f.smooth, f[pl] if pl is not None else 0))
        else:
            newF.append(f)
    bmesh.ops.delete(bm, geom=[f for f in F if any(v in VB for v in f.verts)], context='FACES_ONLY')
    for a_, b_ in rings:
        r = bm.faces.new((a_, b_, nv[b_], nv[a_]))
        if pl is not None:
            r[pl] = rpan.get((a_, b_), 0)
        r[lay] = 0
        r.material_index = 0
        ring.append(r)
    for vs, zl, mi, sm, pv in todo:
        g = bm.faces.new([nv.get(v, v) for v in vs])
        if pl is not None:
            g[pl] = pv
        g[lay], g.material_index, g.smooth = zl, mi, sm
        newF.append(g)
    loose = [e for e in bm.edges if not e.link_faces]
    if loose:
        bmesh.ops.delete(bm, geom=loose, context='EDGES')
    return ring, nv, newF


def _normals(bm, rings=2):
    """Area-weighted vertex normals, smoothed over a couple of rings (sliver cells carry no weight)."""
    bm.normal_update()
    n = {}
    for v in bm.verts:
        s = Vector()
        for f in v.link_faces:
            s += f.normal * f.calc_area()
        n[v] = s.normalized() if s.length > 1e-12 else v.normal.copy()
    for _ in range(rings):
        m = {}
        for v in bm.verts:
            s = n[v] * 2
            for e in v.link_edges:
                s += n[e.other_vert(v)]
            m[v] = s.normalized() if s.length > 1e-12 else n[v]
        n = m
    return n


def inset_zone(bm, zone, frame=0.3, depth=0.012, wall=0.25):
    """Glass / light recess: a frame loop, then a short wall down to a recessed panel ('depth' metres), all quads."""
    zid = ID[zone] if isinstance(zone, str) else zone
    F = _zone_faces(bm, zid)
    if not F:
        return dict(faces=0)
    nrm = _normals(bm)
    r1, nv1, F = _inset(bm, F, frame)
    for v_old, v_new in nv1.items():
        nrm[v_new] = nrm[v_old]
    r2, nv2, F = _inset(bm, F, wall)
    for v_old, v_new in nv2.items():
        nrm[v_new] = nrm[v_old]
    inner = {v for f in F for v in f.verts}
    for v in inner:
        v.co -= nrm[v] * depth
    _tag(bm, r2, zid)
    bm.normal_update()
    return dict(faces=len(F), frame=len(r1), wall=len(r2))


def shut_line(bm, zone, width=0.12, depth=0.008):
    """Groove just inside a zone boundary: support loop, groove-bottom loop (pushed in), support loop."""
    zid = ID[zone] if isinstance(zone, str) else zone
    F = _zone_faces(bm, zid)
    if not F:
        return dict(faces=0)
    nrm = _normals(bm)
    r1, nv1, F = _inset(bm, F, width)
    _tag(bm, r1, zid)
    r2, nv2, F = _inset(bm, F, width * 1.2)
    _tag(bm, r2, zid)
    r3, nv3, F = _inset(bm, F, width * 1.5)
    _tag(bm, r3, zid)
    for v_old, v_new in nv1.items():
        v_new.co -= nrm[v_old] * depth
    bm.normal_update()
    return dict(faces=len(F), groove_verts=len(nv1))


def split_bumper(bm, zone, gap=0.2, ret=0.025, recess=0.045, frame=0.1):
    """Bumper as its own part: the body under it is recessed and stays closed; the bumper is a separate quad shell
    shrunk by the shut-line gap, with a return edge folded into the body."""
    zid = ID[zone] if isinstance(zone, str) else zone
    F = _zone_faces(bm, zid)
    if not F:
        return dict(faces=0)
    nrm = _normals(bm)
    vmap = {}
    for f in F:
        for v in f.verts:
            if v not in vmap:
                vmap[v] = bm.verts.new(v.co.copy())
                nrm[vmap[v]] = nrm[v]
    D = []
    lay0 = bm.faces.layers.int.get('lr_zone')
    for f in F:
        g = bm.faces.new([vmap[v] for v in f.verts])
        g[lay0], g.material_index, g.smooth = f[lay0], f.material_index, f.smooth
        D.append(g)
    r, nvb, F = _inset(bm, F, frame)                     # body: wall + recessed floor under the bumper
    for v_old, v_new in nvb.items():
        nrm[v_new] = nrm[v_old]
    for v in {v for f in F for v in f.verts}:
        v.co -= nrm[v] * recess
    _tag(bm, F, 0)
    rg, nvg, D = _inset(bm, D, gap)                       # bumper: shrink by the gap, drop the ring
    for v_old, v_new in nvg.items():
        nrm[v_new] = nrm[v_old]
    loose = {v for f in rg for v in f.verts} - {v for f in D for v in f.verts}
    bmesh.ops.delete(bm, geom=rg, context='FACES_ONLY')
    bmesh.ops.delete(bm, geom=list(loose), context='VERTS')
    le = [e for e in bm.edges if not e.link_faces]
    if le:
        bmesh.ops.delete(bm, geom=le, context='EDGES')
    Ds = set(D)
    B = [(f, k) for f in D for k in range(len(f.verts)) if bm.edges.get((f.verts[k], f.verts[(k + 1) % len(f.verts)])).is_boundary]
    rv = {}
    lay = bm.faces.layers.int.get('lr_zone')
    for f, k in B:
        a_, b_ = f.verts[k], f.verts[(k + 1) % len(f.verts)]
        for v in (a_, b_):
            if v not in rv:
                rv[v] = bm.verts.new(v.co - nrm[v] * ret)
        q = bm.faces.new((b_, a_, rv[a_], rv[b_]))
        q[lay] = zid
        q.material_index = zid
    bm.normal_update()
    return dict(faces=len(D), return_faces=len(B))


THIN, RIM = 0.0, None


def lamp_pocket(bm, zone, depth=0.022, lens_gap=0.006, frame=0.25, wall=0.3, thin=None):
    """Lamp pocket sized to the lamp zone (= the lamp cavity in the structure guide): a recess 'depth' deep and a separate
    lens shell sitting 'lens_gap' under the body skin, with a short return flange back into the pocket."""
    zid = ID[zone] if isinstance(zone, str) else zone
    F = _zone_faces(bm, zid)
    if not F:
        return dict(faces=0)
    if thin == 'AUTO':                                   # 0.8: generic sliver cut-off from the zone's own aspect ratios
        asp = sorted(min(e.calc_length() for e in f.edges) / max(1e-9, max(e.calc_length() for e in f.edges)) for f in F)
        thr = min(0.2, 0.4 * asp[len(asp) // 2]) if asp else 0.0
    else:
        thr = THIN if thin is None else thin
    for _ in range(3):                                   # sliver cells (support loops) stay body: the pocket is a clean block
        slim = set()
        for f in F:
            el = [e.calc_length() for e in f.edges]
            if min(el) < thr * max(el):
                slim.add(f)
        Fs = set(F) - slim
        rim = set() if RIM is None else {f for f in Fs if sum(1 for e in f.edges if not any(g in Fs for g in e.link_faces if g is not f)) >= RIM}
        Fs -= rim
        if slim or rim:
            _tag(bm, [f for f in F if f not in Fs], 0)
        F = [f for f in F if f in Fs]
        if not (slim or rim):
            break
    if not F:
        return dict(faces=0)
    nrm = _normals(bm)
    r1, nv1, F = _inset(bm, F, frame)
    for a, b in nv1.items():
        nrm[b] = nrm[a]
    r2, nv2, F = _inset(bm, F, wall)
    for a, b in nv2.items():
        nrm[b] = nrm[a]
    _tag(bm, r2, zid)
    inner = list(dict.fromkeys(v for f in F for v in f.verts))        # 0.18: fixed order
    for v in inner:
        v.co -= nrm[v] * depth
    lens = {}
    for v in inner:
        lens[v] = bm.verts.new(v.co + nrm[v] * (depth - lens_gap))
        nrm[lens[v]] = nrm[v]
    L_ = []
    for f in F:
        g = bm.faces.new([lens[v] for v in f.verts], f)
        L_.append(g)
    Ls = set(L_)
    B = [(f, k) for f in L_ for k in range(len(f.verts)) if sum(1 for g in bm.edges.get((f.verts[k], f.verts[(k + 1) % len(f.verts)])).link_faces if g in Ls) == 1]
    rv = {}
    for f, k in B:
        a_, b_ = f.verts[k], f.verts[(k + 1) % len(f.verts)]
        for v in (a_, b_):
            if v not in rv:
                rv[v] = bm.verts.new(v.co - nrm[v] * min(0.012, 0.5 * (depth - lens_gap)))
        bm.faces.new((b_, a_, rv[a_], rv[b_]), f)
    bm.normal_update()
    return dict(faces=len(F), lens=len(L_), flange=len(B))


OPS = {'LAMP': lamp_pocket, 'INSET': inset_zone, 'SHUT_LINE': shut_line, 'SPLIT_BUMPER': split_bumper}


def apply_ops(bm, ops):
    out = []
    for o in ops or []:
        kw = {k: v for k, v in o.items() if k not in ('op', 'zone')}
        out.append(OPS[o['op']](bm, o['zone'], **kw))
    return out
