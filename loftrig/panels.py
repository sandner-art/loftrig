# SPDX-License-Identifier: GPL-3.0-or-later
"""Panel breakup the way a body engineer splits a car: bonnet, front wings, doors, boot lid / tailgate, rear quarters,
fascias, roof, body side (pillars and sills), glass, lamps and underbody. Cut lines come from the package hard points
(door shuts at the A-pillar base / B-pillar / C-pillar, bonnet line at the cowl and wing top, sill line, beltline) and run
along existing loft rows and profile columns, so every panel is a set of whole quads. Faces get 'lr_panel'.
Shut lines: the cut-line vertices are pushed in (a V-groove carried by the neighbouring loops, no topology change).
Split: each panel becomes its own shell, shrunk by the shut gap, with a return flange."""
import bmesh
from mathutils import Vector

NAMES = ['body_side', 'roof', 'bonnet', 'front_wing', 'front_door', 'rear_door', 'rear_quarter', 'bootlid', 'front_fascia',
         'rear_fascia', 'glass', 'lamps', 'underbody']
ID = {n: k for k, n in enumerate(NAMES)}
COLOURS = [(0.62, 0.64, 0.68), (0.85, 0.85, 0.9), (0.95, 0.55, 0.15), (0.55, 0.8, 0.35), (0.25, 0.5, 0.95), (0.55, 0.35, 0.9),
           (0.3, 0.7, 0.6), (0.9, 0.35, 0.55), (0.35, 0.35, 0.38), (0.45, 0.45, 0.48), (0.3, 0.75, 1.0), (1.0, 0.9, 0.35), (0.2, 0.2, 0.22)]
CLOSURES = {'bonnet', 'front_wing', 'front_door', 'rear_door', 'bootlid', 'front_fascia', 'rear_fascia'}


def apply_panels(bm, spec, grid, ts):
    from . import package as PK, zones as ZN
    P, pkg, preset = spec['car'], spec['package'], spec.get('preset', 'SALOON')
    H = PK.points(preset, pkg)
    cuts = PK.door_cuts(preset, pkg, ZN.params(spec)['fender'], spec.get('doors'))
    lay = bm.faces.layers.int.get('lr_panel') or bm.faces.layers.int.new('lr_panel')
    zl = bm.faces.layers.int.get('lr_zone')
    arch = bm.faces.layers.int.get('lr_arch')
    Rn, N = len(grid), len(grid[0])
    bm.normal_update()
    rowy = []
    for j in range(Rn):
        vs = [v for v in grid[j] if v.is_valid]
        rowy.append(sum(v.co.y for v in vs) / max(1, len(vs)))
    ref = lambda y: min(range(Rn), key=lambda j: abs(rowy[j] - y))
    dref = ref(0.5 * (cuts['front'] + cuts['b']))
    cab = ref(0.5 * (H['header'][0] + H['rear_roof'][0]))
    d_of = lambda i: min(i, N - i)

    def col_z(j, d):
        v = grid[j][d]
        return v.co.z if v.is_valid else None
    half = N // 2
    zs = [col_z(dref, d) for d in range(half + 1)]
    d_belt = min(range(half + 1), key=lambda d: abs((zs[d] if zs[d] is not None else 9) - P['belt']))
    if spec.get('_belt_col') is not None:
        d_belt = d_of(spec['_belt_col'])
    d_sill = min(range(half + 1), key=lambda d: abs((zs[d] if zs[d] is not None else 9) - (P['clearance'] + 0.16)))
    d_under = min([d for d in range(half + 1) if zs[d] is not None and zs[d] < min(z_ for z_ in zs if z_ is not None) + 0.03] or [half])
    cr = spec.get('creases') or []
    d_crease = d_of(cr[0]['index']) if cr else d_belt
    d_rail = 0
    for d in range(half + 1):
        v = grid[cab][d]
        if v.is_valid and abs(v.normal.x) < 0.75 and v.co.z > P['belt'] + 0.04:
            d_rail = d + 1
    d_sill = max(d_sill, d_belt + 1)
    d_under = max(d_under, d_sill + 1)
    info = dict(d_belt=d_belt, d_sill=d_sill, d_under=d_under, d_crease=d_crease, d_rail=d_rail, cuts=cuts)
    cell = {}
    for j in range(Rn - 1):
        for i in range(N):
            a, b = grid[j][i], grid[j + 1][(i + 1) % N]
            if a.is_valid and b.is_valid:
                for f in set(a.link_faces) & set(b.link_faces):
                    cell[f] = (j, i)
    ZMAP = {1: 'glass', 2: 'glass', 3: 'glass', 4: 'lamps', 5: 'lamps', 6: 'front_fascia', 7: 'rear_fascia'}

    def by_cell(j, i):
        y = 0.5 * (rowy[j] + rowy[j + 1])
        dc = min(d_of(i), d_of((i + 1) % N))
        if dc >= d_under:
            return 'underbody'
        if y < H['cowl'][0]:
            return 'bonnet' if dc < d_crease else 'front_wing'
        if y > H['deck'][0]:
            return 'bootlid' if dc < d_crease else 'rear_quarter'
        if dc < d_belt:
            return 'roof' if (dc < d_rail and H['header'][0] <= y <= H['rear_roof'][0]) else 'body_side'
        if y < cuts['front']:
            return 'front_wing'
        if dc >= d_sill:
            return 'body_side'
        if y < cuts['b']:
            return 'front_door'
        if cuts['rear'] and y < cuts['rear']:
            return 'rear_door'
        return 'rear_quarter'
    count = [0] * len(NAMES)
    for f in bm.faces:
        z = f[zl] if zl is not None else 0
        c = f.calc_center_median()
        if z in ZMAP:
            nm = ZMAP[z]
        elif arch is not None and f[arch]:
            nm = 'front_wing' if c.y < 0 else 'rear_quarter'
        elif f in cell:
            nm = by_cell(*cell[f])
        else:                                   # nose / tail caps
            nm = 'front_fascia' if c.y < 0 else ('bootlid' if c.z > H['deck'][1] - 0.12 else 'rear_fascia')
        f[lay] = ID[nm]
        count[ID[nm]] += 1
    info['count'] = dict(zip(NAMES, count))
    return info


def cut_edges(bm):
    lay = bm.faces.layers.int.get('lr_panel')
    out = []
    for e in bm.edges:
        if len(e.link_faces) != 2:
            continue
        a, b = (NAMES[f[lay]] for f in e.link_faces)
        if a != b and (a in CLOSURES or b in CLOSURES) and not ({a, b} & {'glass', 'lamps'}):
            out.append(e)
    return out


def shut_lines(bm, depth=0.006):
    """Groove every closure cut line: its vertices move in along the smoothed normal; the neighbouring loops carry the groove."""
    from . import zones as ZN
    E = cut_edges(bm)
    nrm = ZN._normals(bm)
    V = {v for e in E for v in e.verts}
    for v in V:
        v.co -= nrm[v] * depth
    bm.normal_update()
    return dict(edges=len(E), verts=len(V))


def split(bm, gap=0.18, ret=0.02):
    """Each panel as its own quad shell: copied, shrunk by the shut gap (fraction of the boundary cell) and given a return flange."""
    from . import zones as ZN
    lay = bm.faces.layers.int.get('lr_panel')
    out = {}
    for pid, nm in enumerate(NAMES):
        F = [f for f in bm.faces if f[lay] == pid]
        if not F:
            continue
        nb = bmesh.new()
        zl = nb.faces.layers.int.new('lr_zone')
        pl = nb.faces.layers.int.new('lr_panel')
        vm = {}
        for f in F:
            for v in f.verts:
                if v not in vm:
                    vm[v] = nb.verts.new(v.co.copy())
        for f in F:
            g = nb.faces.new([vm[v] for v in f.verts])
            g[pl] = pid
            g.smooth = True
        nb.normal_update()
        nrm = ZN._normals(nb)
        D = list(nb.faces)
        if nm not in ('underbody',):
            rg, nv, D = ZN._inset(nb, D, gap)
            for vo, vn in nv.items():
                nrm[vn] = nrm[vo]
            loose = {v for f in rg for v in f.verts} - {v for f in D for v in f.verts}
            bmesh.ops.delete(nb, geom=rg, context='FACES_ONLY')
            bmesh.ops.delete(nb, geom=list(loose), context='VERTS')
            le = [e for e in nb.edges if not e.link_faces]
            if le:
                bmesh.ops.delete(nb, geom=le, context='EDGES')
            B = [(f, k) for f in D for k in range(len(f.verts)) if nb.edges.get((f.verts[k], f.verts[(k + 1) % len(f.verts)])).is_boundary]
            rv = {}
            for f, k in B:
                a_, b_ = f.verts[k], f.verts[(k + 1) % len(f.verts)]
                for v in (a_, b_):
                    if v not in rv:
                        rv[v] = nb.verts.new(v.co - nrm.get(v, v.normal) * ret)
                q = nb.faces.new((b_, a_, rv[a_], rv[b_]))
                q[pl] = pid
        for f in nb.faces:
            f[zl] = 0
            f.material_index = pid
        nb.normal_update()
        out[nm] = nb
    return out


def ensure_materials(ob):
    from .keep import ensure_slots
    return ensure_slots(ob, 'PANEL', NAMES, COLOURS)


# ------------------------------------------------------------------ 0.8: real shut lines (support loops, gap in mm)
def _inset_abs(bm, F, dist, nrm, push=0.0):
    """Inset a face region by an absolute distance (metres) measured perpendicular to its boundary in the tangent plane
    (mitred at corners, clamped to 45% of the inward edge so the new loop stays inside the boundary cells).
    Returns (ring faces, {old boundary vert: new vert}, new inner faces). Ring faces keep the face's panel / zone tags."""
    import math
    Fs = set(F)
    B = [e for f in F for e in f.edges if sum(1 for g in e.link_faces if g in Fs) == 1]
    Bs = set(B)
    VB = {v for e in B for v in e.verts}
    pl = bm.faces.layers.int.get('lr_panel')
    zl = bm.faces.layers.int.get('lr_zone')
    nv = {}
    bm.verts.index_update()                       # 0.18: vertices made by an earlier inset have no index yet
    for v in sorted(VB, key=lambda v: v.index):   # 0.11: creation order fixed
        n = nrm[v]
        fin = [g for g in v.link_faces if g in Fs]
        c = sum((g.calc_center_median() for g in fin), Vector()) / len(fin)
        inward = []
        for e in v.link_edges:
            if e not in Bs:
                continue
            g = next(g for g in e.link_faces if g in Fs)
            b = (e.other_vert(v).co - v.co)
            b = (b - n * n.dot(b)).normalized()
            p = n.cross(b)
            if p.dot(g.calc_center_median() - v.co) < 0:
                p = -p
            inward.append(p)
        if len(inward) >= 2:
            n1, n2 = inward[0], inward[1]
            off = (n1 + n2) / max(0.35, 1.0 + n1.dot(n2))
        elif inward:
            off = inward[0]
        else:
            off = (c - v.co).normalized()
        # slide along the face fan: clamp so the point stays well inside the boundary cells
        tg = [e.other_vert(v) for e in v.link_edges if e not in Bs and any(g in Fs for g in e.link_faces)]
        lim = min([(w.co - v.co).length for w in tg] or [min(e.calc_length() for e in v.link_edges)]) * 0.45
        d = off * dist
        if d.length > lim:
            d = d * (lim / d.length)
        # project onto the chosen inward edge direction when there is one, so the loop runs along existing edges
        if len(tg) == 1:
            ed = (tg[0].co - v.co)
            L = ed.length
            s = d.dot(ed.normalized())
            s = max(min(s, lim), min(dist, lim))
            nv[v] = bm.verts.new(v.co + ed.normalized() * s - n * push)
        else:
            nv[v] = bm.verts.new(v.co + d - n * push)
        nrm[nv[v]] = n
    ring, newF, todo, rings = [], [], [], []
    for f in F:
        vs = list(f.verts)
        for k in range(len(vs)):
            a_, b_ = vs[k], vs[(k + 1) % len(vs)]
            if bm.edges.get((a_, b_)) in Bs:
                rings.append((a_, b_, f[pl] if pl is not None else 0, f[zl] if zl is not None else 0, f.material_index))
        if any(v in VB for v in vs):
            todo.append((vs, f[zl] if zl is not None else 0, f.material_index, f.smooth, f[pl] if pl is not None else 0))
        else:
            newF.append(f)
    bmesh.ops.delete(bm, geom=[f for f in F if any(v in VB for v in f.verts)], context='FACES_ONLY')
    for a_, b_, pv, zv, mi in rings:
        r = bm.faces.new((a_, b_, nv[b_], nv[a_]))
        if pl is not None:
            r[pl] = pv
        if zl is not None:
            r[zl] = 0 if zv in (4, 5) else zv        # lamp zones shrink: the lamp pocket builds its own frame
        r.material_index = 0 if zv in (4, 5) else mi
        r.smooth = True
        ring.append(r)
    for vs, zv, mi, sm, pv in todo:
        g = bm.faces.new([nv.get(v, v) for v in vs])
        if pl is not None:
            g[pl] = pv
        if zl is not None:
            g[zl] = zv
        g.material_index, g.smooth = mi, sm
        newF.append(g)
    loose = [e for e in bm.edges if not e.link_faces]
    if loose:
        bmesh.ops.delete(bm, geom=loose, context='EDGES')
    return ring, nv, newF


def gap_edges(bm, glass=True, closures=True):
    """Every edge where a panel gap runs: closure cut lines, plus the glass (and lamp) edges."""
    lay = bm.faces.layers.int.get('lr_panel')
    out = []
    for e in bm.edges:
        if len(e.link_faces) != 2:
            continue
        a, b = (NAMES[f[lay]] for f in e.link_faces)
        if a == b:
            continue
        if (closures and (a in CLOSURES or b in CLOSURES)) or (glass and 'glass' in (a, b)) or (glass and closures and 'lamps' in (a, b)):
            out.append(e)
    return out


def _patches(bm, E):
    Es = set(E)
    seen, out = set(), []
    for f in bm.faces:
        if f in seen:
            continue
        st, comp = [f], []
        seen.add(f)
        while st:
            g = st.pop()
            comp.append(g)
            for e in g.edges:
                if e in Es:
                    continue
                for h in e.link_faces:
                    if h not in seen:
                        seen.add(h)
                        st.append(h)
        out.append(comp)
    return out


def real_shut_lines(bm, gap=0.004, depth=0.002, support=0.004, glass=True, glass_depth=0.0, closures=True, skip_lamps=False, lamp_edges=True):
    """Real panel gaps: each side of every gap edge gets a lip loop at gap/2 and a support loop 'support' further in;
    the original cut line becomes the groove bottom, pushed in by 'depth'. Glass patches can sit 'glass_depth' lower.
    Returns info with the measured gap (lip to lip across straight cut sections)."""
    from . import zones as ZN
    E = gap_edges(bm, glass, closures)
    if skip_lamps and not lamp_edges:        # lamp pockets frame themselves: no gap edge touches a lamp face
        lay_ = bm.faces.layers.int.get('lr_panel')
        E = [e for e in E if not any(NAMES[f[lay_]] == 'lamps' for f in e.link_faces)]
        for _ in range(3):                   # drop dangling cut ends (same patch on both sides)
            pid = {}
            for k, P_ in enumerate(_patches(bm, E)):
                for f in P_:
                    pid[f] = k
            E2 = [e for e in E if pid[e.link_faces[0]] != pid[e.link_faces[1]]]
            if len(E2) == len(E):
                break
            E = E2
    if not E:
        return dict(edges=0)
    nrm = ZN._normals(bm)
    bottom = {v for e in E for v in e.verts}
    pl = bm.faces.layers.int.get('lr_panel')
    lips = {}
    Es = set(E)
    # straight cut verts (exactly two gap edges, nearly collinear) for the measurement
    straight = set()
    for v in bottom:
        ge = [e for e in v.link_edges if e in Es]
        if len(ge) == 2 and len(v.link_edges) == 4:
            d1 = (ge[0].other_vert(v).co - v.co).normalized()
            d2 = (ge[1].other_vert(v).co - v.co).normalized()
            if d1.dot(d2) < -0.94:
                straight.add(v)
    cl = bm.edges.layers.float.get('crease_edge')
    if cl is not None:                       # the groove carries the line now; a creased groove bottom folds at subdivision
        for e in E:
            e[cl] = 0.0
    for P in _patches(bm, E):
        if not any(e in Es for f in P for e in f.edges):
            continue
        if skip_lamps and NAMES[P[0][pl]] == 'lamps':
            continue                         # the lamp pocket builds its own frame; only the body side gets lips
        isg = glass_depth and NAMES[P[0][pl]] == 'glass'
        r1, nv1, F = _inset_abs(bm, P, gap / 2, nrm)
        for vo, vn in nv1.items():
            if vo in straight:
                lips.setdefault(vo, []).append(vn)
        r2, nv2, F = _inset_abs(bm, F, support, nrm)
        if isg:                              # glass steps down across its support band: lip half way, the rest full depth
            for v in {v for f in F for v in f.verts} | set(nv2.values()):
                v.co -= nrm[v] * glass_depth
            for v in set(nv1.values()) - set(nv2.values()):
                if v.is_valid:
                    v.co -= nrm[v] * glass_depth * 0.5
    for v in bottom:
        v.co -= nrm[v] * (depth + (glass_depth if glass_depth else 0.0) * 0.5)
    gaps = [(a.co - b.co).length for vs in lips.values() if len(vs) == 2 for a, b in [vs]]
    bm.normal_update()
    gaps.sort()
    return dict(edges=len(E), verts=len(bottom), gap_samples=len(gaps), gap_min=gaps[0] if gaps else 0, gap_max=gaps[-1] if gaps else 0,
                gap_median=gaps[len(gaps) // 2] if gaps else 0)



def boundary_chain_verts(bm, name):
    """Vertices on the cut line of panel 'name' with their two neighbours along the line (T-junctions excluded)."""
    pl = bm.faces.layers.int.get('lr_panel')
    pid = ID[name]
    E = [e for e in bm.edges if len(e.link_faces) == 2 and (e.link_faces[0][pl] == pid) != (e.link_faces[1][pl] == pid)]
    adj = {}
    for e in E:
        a, b = e.verts
        adj.setdefault(a, []).append(b); adj.setdefault(b, []).append(a)
    return {v: n for v, n in adj.items() if len(n) == 2}


def _span(ch, v, k=2):
    """Points k steps along the cut line either side of v (None where the line ends)."""
    out = []
    for first in ch[v]:
        prev, cur = v, first
        for _ in range(k - 1):
            if cur not in ch:
                break
            nx = [w for w in ch[cur] if w is not prev]
            if not nx:
                break
            prev, cur = cur, nx[0]
        out.append(cur)
    return out


def _corner(ch, v, turn=50.0):
    import math
    a, b = _span(ch, v)
    d1, d2 = v.co - a.co, b.co - v.co
    if d1.length < 1e-9 or d2.length < 1e-9:
        return True
    return math.degrees(d1.angle(d2)) >= turn          # measured over two cells: a zig-zag is not a corner


def smooth_cut_line(bm, name, iters=12, turn=35.0, w=0.5, fillet=True):
    """0.14: run with the fillet pass and without it; keep the result with the smaller corner wobble."""
    snap = [v.co.copy() for v in bm.verts]
    res_f = _smooth_cut_line(bm, name, iters, turn, w, fillet=fillet)
    last_f = dict(_LAST)
    if not fillet:
        return res_f
    snap_f = [v.co.copy() for v in bm.verts]
    for v, c in zip(bm.verts, snap):
        v.co = c
    bm.normal_update()
    res_n = _smooth_cut_line(bm, name, iters, turn, w, fillet=False)
    if res_n[3] < res_f[3]:
        _LAST['fillet'] = last_f.get('fillet', []) + [f'not kept: corner pass alone gives {res_n[3]} mm < {res_f[3]} mm']
        return res_n
    for v, c in zip(bm.verts, snap_f):
        v.co = c
    bm.normal_update()
    _LAST.clear(); _LAST.update(last_f)
    return res_f


def _smooth_cut_line(bm, name, iters=12, turn=35.0, w=0.5, fillet=True):
    """0.12: the cut line of a panel follows the cells and can wobble across the rows (SUV tailgate). Slide the line's
    vertices toward their neighbours along the line (corners sharper than 'turn' deg stay), project back onto the
    original surface, then ease the first row either side half as much. Returns (moved verts, max wobble mm before, after)."""
    import math
    from mathutils.bvhtree import BVHTree
    bm.normal_update()
    tree = BVHTree.FromBMesh(bm)
    ch = boundary_chain_verts(bm, name)

    def turn_deg(v, n):
        d1, d2 = (v.co - n[0].co), (n[1].co - v.co)
        if d1.length < 1e-9 or d2.length < 1e-9:
            return 180.0
        return math.degrees(d1.angle(d2))
    free = sorted((v for v, n in ch.items() if turn_deg(v, n) < turn and not v.is_boundary), key=lambda v: v.index)   # two-cell corner test (_corner) frees the zig-zag but leaves 174 deg quads: not used
    before = wobble(bm, name)
    for _ in range(iters):
        new = {v: (ch[v][0].co + ch[v][1].co) * 0.5 for v in free}
        for v in free:
            p = v.co + w * (new[v] - v.co)
            hit = tree.find_nearest(p)
            v.co = hit[0] if hit[0] is not None else p
    fs = set(free)
    ring = sorted({e.other_vert(v) for v in free for e in v.link_edges if e.other_vert(v) not in ch}, key=lambda v: v.index)
    for _ in range(iters // 2):
        new = {u: sum((e.other_vert(u).co for e in u.link_edges), u.co * 0) / len(u.link_edges) for u in ring}
        for u in ring:
            p = u.co + 0.5 * w * (new[u] - u.co)
            hit = tree.find_nearest(p)
            u.co = hit[0] if hit[0] is not None else p
    bm.normal_update()
    after1 = wobble(bm, name)
    # 0.13: corners. Zig-zag cells turn > 35 deg per cell but not over two cells: free them too, fair the line over a
    # 5-vertex window, ease two rows either side, and keep the pass only if every touched quad stays inside 11-169 deg.
    from . import quality as QC
    _LAST['fillet'] = fillet_corners(bm, name, tree) if fillet else ['off']
    free2 = sorted((v for v in ch if not _corner(ch, v) and not v.is_boundary), key=lambda v: v.index)
    extra = [v for v in free2 if v not in fs]
    if extra:
        r1 = sorted({e.other_vert(v) for v in free2 for e in v.link_edges if e.other_vert(v) not in ch}, key=lambda v: v.index)
        r2 = sorted({e.other_vert(u) for u in r1 for e in u.link_edges if e.other_vert(u) not in ch and e.other_vert(u) not in set(r1)}, key=lambda v: v.index)
        touched = free2 + r1 + r2
        save = {v: v.co.copy() for v in touched}
        faces = {f for v in touched for f in v.link_faces}
        x0 = QC.self_intersections(bm)
        def band(fs_):
            lo, hi = 360.0, 0.0
            for f in fs_:
                n = f.normal
                for l in f.loops:
                    e1 = l.link_loop_next.vert.co - l.vert.co; e2 = l.link_loop_prev.vert.co - l.vert.co
                    if e1.length < 1e-9 or e2.length < 1e-9:
                        return 0.0, 360.0
                    a_ = math.degrees(math.atan2(n.dot(e1.cross(e2)), e1.dot(e2))); a_ = a_ + 360 if a_ < 0 else a_
                    lo, hi = min(lo, a_), max(hi, a_)
            return lo, hi
        best = None
        for n_it, w2 in ((iters * 2, w), (iters, w), (iters // 2, w), (4, 0.3), (2, 0.3)):
          for v, c in save.items():
              v.co = c.copy()
          for _ in range(n_it):
              new = {}
              for v in free2:
                  a2, b2 = _span(ch, v)
                  new[v] = (ch[v][0].co + ch[v][1].co) * 0.35 + (a2.co + b2.co) * 0.15
              for v in free2:
                  p = v.co + w2 * (new[v] - v.co)
                  hit = tree.find_nearest(p)
                  v.co = hit[0] if hit[0] is not None else p
              for ring, ww in ((r1, 0.5), (r2, 0.3)):
                  nw = {u: sum((e.other_vert(u).co for e in u.link_edges), u.co * 0) / len(u.link_edges) for u in ring}
                  for u in ring:
                      p = u.co + ww * w2 * (nw[u] - u.co)
                      hit = tree.find_nearest(p)
                      u.co = hit[0] if hit[0] is not None else p
          bm.normal_update()
          lo, hi = band(faces)
          if lo >= 11.0 and hi <= 169.0 and QC.self_intersections(bm) <= x0:
              best = (n_it, w2, lo, hi); break
        if best is None:
            for v, c in save.items():
                v.co = c
            bm.normal_update()
            corner_pass = f'undone ({lo:.0f}-{hi:.0f} deg)'
        else:
            corner_pass = f'kept ({best[2]:.0f}-{best[3]:.0f} deg, {len(extra)} corner verts, {best[0]} it)'
    else:
        corner_pass = 'none needed'
    _LAST['corner_pass'] = corner_pass
    return len(free), before, after1, wobble(bm, name, corners=True)


_LAST = {}


def wobble(bm, name, corners=False):
    """Max deviation (mm) of the cut line's vertices from the curve through their neighbours (second difference / 2):
    a straight or evenly curved line reads ~0, a zig-zag across rows reads its amplitude."""
    import math
    ch = boundary_chain_verts(bm, name)
    m = 0.0
    for v, n in ch.items():
        d1, d2 = (v.co - n[0].co), (n[1].co - v.co)
        if d1.length < 1e-6 or d2.length < 1e-6:
            continue
        if (_corner(ch, v) if corners else math.degrees(d1.angle(d2)) >= 35.0):
            continue                                  # corners=True: only turns over two cells count as corners (zig-zags measured)
        mid = (n[0].co + n[1].co) * 0.5
        m = max(m, (v.co - mid).length)
    return round(m * 1000, 2)


def _chain_order(bm, name):
    """The cut line of panel 'name' as one ordered closed loop of vertices, or None (open, branched or several loops)."""
    pl = bm.faces.layers.int.get('lr_panel')
    pid = ID[name]
    E = [e for e in bm.edges if len(e.link_faces) == 2 and (e.link_faces[0][pl] == pid) != (e.link_faces[1][pl] == pid)]
    adj = {}
    for e in E:
        a, b = e.verts
        adj.setdefault(a, []).append(b); adj.setdefault(b, []).append(a)
    if not adj or any(len(n) != 2 for n in adj.values()):
        return None
    start = min(adj, key=lambda v: v.index)
    order, seen, prev, cur = [start], {start}, None, start
    while True:
        nx = sorted((w for w in adj[cur] if w is not prev and w not in seen), key=lambda w: w.index)
        if not nx:
            break
        prev, cur = cur, nx[0]; order.append(cur); seen.add(cur)
    return order if len(order) == len(adj) and order[0] in adj[order[-1]] else None


def _fillet_path(P, legs, r):
    """P: chart points of the window incl. anchors. legs: list of (point, unit dir) lines in path order.
    Returns a dense polyline: anchor A -> legs joined by arcs of radius <= r -> anchor B."""
    from mathutils import Vector
    import math
    def isect(l1, l2):
        (p, d), (q, e) = l1, l2
        den = d.x * e.y - d.y * e.x
        if abs(den) < 1e-9:
            return None
        t = ((q.x - p.x) * e.y - (q.y - p.y) * e.x) / den
        return p + d * t
    C = []
    for i in range(len(legs) - 1):
        c = isect(legs[i], legs[i + 1])
        if c is None:
            return None
        C.append(c)
    a0 = legs[0][0] + legs[0][1] * (P[0] - legs[0][0]).dot(legs[0][1])
    b0 = legs[-1][0] + legs[-1][1] * (P[-1] - legs[-1][0]).dot(legs[-1][1])
    node = [a0] + C + [b0]
    seg = [(node[i + 1] - node[i]).length for i in range(len(node) - 1)]
    for i in range(len(seg)):        # each leg must run forward along its direction
        if (node[i + 1] - node[i]).dot(legs[i][1]) < -1e-6:
            return None
    out = [a0]
    for k, c in enumerate(C):
        u1, u2 = legs[k][1], legs[k + 1][1]
        phi = u1.angle(u2) if (u1 - u2).length > 1e-9 else 0.0
        if phi < 1e-3:
            out.append(c); continue
        t = r * math.tan(phi / 2)
        t = min(t, 0.45 * seg[k], 0.45 * seg[k + 1])
        rr = t / math.tan(phi / 2)
        T1, T2 = c - u1 * t, c + u2 * t
        sgn = 1.0 if u1.x * u2.y - u1.y * u2.x > 0 else -1.0
        nrm = Vector((-u1.y, u1.x)) * sgn
        ctr = T1 + nrm * rr
        v0 = T1 - ctr
        ns = max(4, int(phi / 0.05))
        for j in range(ns + 1):
            al = sgn * phi * j / ns
            ca, sa = math.cos(al), math.sin(al)
            out.append(ctr + Vector((v0.x * ca - v0.y * sa, v0.x * sa + v0.y * ca)))
    out.append(b0)
    return out


def fillet_corners(bm, name, tree, radii=(0.06, 0.045, 0.03, 0.02, 0.012)):
    """0.14: corners of the cut line rebuilt as fitted fillets in the station domain (s = station y, w = angle around
    the body axis x arm length), then projected back onto the original surface by a ray from the axis. For each run of
    turning vertices: fit the leg before and after (and a middle leg when they are near parallel), join them with
    arcs of the largest radius that keeps every touched quad inside 11-169 deg without new self-intersections, and
    space the window's vertices evenly along the arc length. Returns a list of per-corner reports."""
    import math
    from mathutils import Vector
    from . import quality as QC
    L = _chain_order(bm, name)
    if L is None:
        return ['open or branched line: skipped']
    N = len(L)
    def tdeg(i):
        a, v, b = L[i - 1].co, L[i].co, L[(i + 1) % N].co
        d1, d2 = v - a, b - v
        return math.degrees(d1.angle(d2)) if d1.length > 1e-9 and d2.length > 1e-9 else 0.0
    turn = [tdeg(i) for i in range(N)]
    hot = [i for i in range(N) if turn[i] >= 35.0 and not L[i].is_boundary]
    runs = []
    for i in hot:
        if runs and i - runs[-1][-1] <= 3:
            runs[-1].append(i)
        else:
            runs.append([i])
    if len(runs) > 1 and runs[0][0] + N - runs[-1][-1] <= 3:
        runs[0] = runs.pop() + runs[0]
    zc = min(v.co.z for v in L) - 0.4
    rep, jobs = [], []
    for run in runs:
        i0, i1 = run[0], run[-1]
        if i1 < i0:
            i1 += N
        win = [(i0 - 1 + k) % N for k in range(i1 - i0 + 3)]          # vertices that move
        A = [(i0 - 2 - k) % N for k in range(3)][::-1]                 # fixed leg before
        Bk = [(i1 + 2 + k) % N for k in range(3)]                      # fixed leg after
        if len(set(win) | set(A) | set(Bk)) < len(win) + 6:
            rep.append('window too long'); continue
        vs = [L[i] for i in A + win + Bk]
        sx = 1.0 if sum(v.co.x for v in vs) >= 0 else -1.0
        R = sum(math.hypot(v.co.x, v.co.z - zc) for v in vs) / len(vs)
        def chart(co, sx=sx, R=R):
            return Vector((co.y, math.atan2(co.z - zc, sx * co.x) * R))
        def unchart(p, rho, sx=sx, R=R):
            # back to 3D at the vertex's own distance from the axis, then onto the original surface
            th = p.y / R
            q = Vector((sx * rho * math.cos(th), p.x, zc + rho * math.sin(th)))
            hit = tree.find_nearest(q)
            return hit[0]
        def rho_of(co):
            return math.hypot(co.x, co.z - zc)
        P = [chart(v.co) for v in vs]
        nA, nB = len(A), len(Bk)
        def fit(pts):
            c = sum(pts, Vector((0, 0))) / len(pts)
            sxx = sum((p.x - c.x) ** 2 for p in pts); syy = sum((p.y - c.y) ** 2 for p in pts); sxy = sum((p.x - c.x) * (p.y - c.y) for p in pts)
            ang = 0.5 * math.atan2(2 * sxy, sxx - syy)
            d = Vector((math.cos(ang), math.sin(ang)))
            if d.dot(pts[-1] - pts[0]) < 0:
                d = -d
            return c, d
        la, lb = fit(P[:nA]), fit(P[-nB:])
        legs = [la, lb]
        if abs(la[1].dot(lb[1])) > math.cos(math.radians(30)) or (lb[0] - la[0]).dot(la[1]) < 0:
            lm = fit(P[nA - 1:len(P) - nB + 1])
            legs = [la, lm, lb]
        jobs.append(dict(i0=i0, win=win, P=P, nA=nA, nB=nB, legs=legs, chart=chart, unchart=unchart, rho_of=rho_of))
    if not jobs:
        return rep or ['no corners']
    Lset = set(L)
    save = {}
    for j in jobs:
        for i in j['win']:
            save[L[i]] = L[i].co.copy()
    r1 = sorted({e.other_vert(v) for v in list(save) for e in v.link_edges if e.other_vert(v) not in Lset}, key=lambda v: v.index)
    for u in r1:
        save[u] = u.co.copy()
    r2 = sorted({e.other_vert(u) for u in r1 for e in u.link_edges if e.other_vert(u) not in Lset and e.other_vert(u) not in save}, key=lambda v: v.index)
    for u in r2:
        save[u] = u.co.copy()
    faces = {f for v in save for f in v.link_faces}
    before = wobble(bm, name, corners=True)

    def place(j, r, beta, alpha):
        path = _fillet_path(j['P'], j['legs'], r)
        if path is None:
            return False
        acc = [0.0]
        for k in range(1, len(path)):
            acc.append(acc[-1] + (path[k] - path[k - 1]).length)
        def near(q):
            best = (1e9, 0.0)
            for k in range(1, len(path)):
                a_, b_ = path[k - 1], path[k]
                d = b_ - a_
                t = 0.0 if d.length < 1e-12 else max(0.0, min(1.0, (q - a_).dot(d) / d.length_squared))
                dist = (a_ + d * t - q).length
                if dist < best[0]:
                    best = (dist, acc[k - 1] + t * d.length)
            return best[1]
        def at(tt):
            k = next((k for k in range(1, len(acc)) if acc[k] >= tt), len(acc) - 1)
            f = (tt - acc[k - 1]) / max(1e-9, acc[k] - acc[k - 1])
            return path[k - 1] * (1 - f) + path[k] * f
        P, nA, nB = j['P'], j['nA'], j['nB']
        ta, tb = near(P[nA - 1]), near(P[-nB])
        W = [L[i] for i in j['win']]
        for k, v in enumerate(W):
            q = j['chart'](save[v])
            tn = near(q)
            te = ta + (tb - ta) * (k + 1) / (len(W) + 1)
            pp = at((1 - beta) * tn + beta * te)
            h = j['unchart'](q + (pp - q) * alpha, j['rho_of'](save[v]))
            if h is None:
                return False
            v.co = h
        return True
    x0 = QC.self_intersections(bm)
    ok, why = None, []
    best = None                                   # the passing setting with the smallest corner wobble wins
    for r in radii:
        for beta in (1.0, 0.8, 0.6, 0.3, 0.0):
            for alpha in (1.0, 0.8, 0.6, 0.4):
                for v, c in save.items():
                    v.co = c.copy()
                if not all(place(j, r, beta, alpha) for j in jobs):
                    why.append('no path'); continue
                for ring, ww in ((r1, 0.5), (r2, 0.3), (r1, 0.5), (r2, 0.3), (r1, 0.5)):
                    nw = {u: sum((e.other_vert(u).co for e in u.link_edges), u.co * 0) / len(u.link_edges) for u in ring}
                    for u in ring:
                        p = u.co + ww * (nw[u] - u.co)
                        hit = tree.find_nearest(p)
                        u.co = hit[0] if hit[0] is not None else p
                bm.normal_update()
                lo, hi = _band(faces)
                wb = wobble(bm, name, corners=True)
                if lo >= 20.0 and hi <= 160.0 and wb < before and (best is None or wb < best[0]) and QC.self_intersections(bm) <= x0:
                    best = (wb, (r, beta, alpha, lo, hi), {v: v.co.copy() for v in save})
                else:
                    why.append(f'{r*1000:.0f}/{beta}/{alpha}:{lo:.0f}-{hi:.0f},w{wb}')
    if best is not None:
        ok = best[1]
        for v, c in best[2].items():
            v.co = c
        bm.normal_update()
    if ok is None:
        for v, c in save.items():
            v.co = c
        bm.normal_update()
        rep.append(f'{len(jobs)} corners: undone (before {before}; ' + ' '.join(why[:14]) + ')')
    else:
        rep.append(f'{len(jobs)} corners: r={ok[0] * 1000:.0f} mm, spacing {ok[1]}, alpha {ok[2]} ({ok[3]:.0f}-{ok[4]:.0f} deg); wobble {before} -> {wobble(bm, name, corners=True)} mm')
    return rep


def _band(fs_):
    import math
    lo, hi = 360.0, 0.0
    for f in fs_:
        n = f.normal
        for l in f.loops:
            e1 = l.link_loop_next.vert.co - l.vert.co; e2 = l.link_loop_prev.vert.co - l.vert.co
            if e1.length < 1e-9 or e2.length < 1e-9:
                return 0.0, 360.0
            a_ = math.degrees(math.atan2(n.dot(e1.cross(e2)), e1.dot(e2))); a_ = a_ + 360 if a_ < 0 else a_
            lo, hi = min(lo, a_), max(hi, a_)
    return lo, hi
