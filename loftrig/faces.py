# SPDX-License-Identifier: GPL-3.0-or-later
"""0.8: the front mask and the rear face as automotive design areas. In car design the 'mask' is the front face graphic:
grille opening, headlamp graphic tied to it, lower intake, bumper face, licence plate area and splitter / valance. The
rear face: tail lamp graphic (optionally full width), boot / tailgate opening, plate recess, lower bumper / diffuser and
exhaust cutouts. Areas are tagged on whole quads of the nose and tail (face attribute 'lr_face'), measured from the
package hard points (clearance, belt, track), so they move with the package and never change topology."""
import math
NAMES = ['none', 'grille', 'headlamp_graphic', 'lower_intake', 'front_bumper_face', 'front_plate', 'splitter',
         'tail_lamp_graphic', 'tailgate_opening', 'rear_plate', 'rear_bumper', 'diffuser', 'exhaust']
ID = {n: k for k, n in enumerate(NAMES)}
GRILLE_SHAPES = {   # half-width as a fraction of body width, height fraction of the mask band, corner rounding
    'WIDE': (0.30, 0.55), 'TALL': (0.16, 0.85), 'SPLIT': (0.12, 0.55), 'NARROW_SLOT': (0.34, 0.25)}
DEFAULT = dict(grille_shape='WIDE', grille_w=None, grille_h=None, intake_w=0.34, plate_w=0.26, plate_h=0.12,
               tail_full_width=False, exhaust='TWIN', depth=0.6)


def params(spec):
    d = dict(DEFAULT)
    d.update(spec.get('face_params', {}))
    return d


def classify(c, end, P, k, W, prm):
    """Design area of a face centre c on the front (end=-1) or rear (end=+1) face."""
    x, z = abs(c.x), c.z
    clr, belt, tr = P['clearance'], P['belt'], P.get('track_f', P['track'])
    hz = clr + 0.5 * (belt - clr)                      # mask mid band
    if end < 0:
        gw, gh = GRILLE_SHAPES[prm['grille_shape']]
        gw = prm['grille_w'] or gw * W
        band = belt - clr
        gh = prm['grille_h'] or gh * band * 0.5
        if z < clr + 0.06:
            return 'splitter'
        if z < clr + 0.16:
            return 'lower_intake' if x < prm['intake_w'] * W else 'front_bumper_face'
        if x < prm['plate_w'] / 2 and z < clr + 0.16 + prm['plate_h']:
            return 'front_plate'
        if prm['grille_shape'] == 'SPLIT' and x < 0.03:
            return 'front_bumper_face'
        if x < gw and abs(z - (hz + 0.05)) < gh:
            return 'grille'
        if x > 0.55 * tr / 2 and z > belt - 0.30:
            return 'headlamp_graphic'                  # the lamp graphic hangs off the grille line (lamp-grille relationship)
        return 'front_bumper_face'
    if z < clr + 0.08:
        return 'exhaust' if (prm['exhaust'] != 'NONE' and 0.45 * W / 2 < x < 0.7 * W / 2) else 'diffuser'
    if z < clr + 0.25:
        return 'rear_bumper'
    if x < prm['plate_w'] / 2 and z < clr + 0.25 + prm['plate_h']:
        return 'rear_plate'
    if z > belt - 0.30 and (prm['tail_full_width'] or x > 0.55 * tr / 2):
        return 'tail_lamp_graphic'
    return 'tailgate_opening'


def apply_face_zones(bm, spec, keep_cut=False):
    P = spec['car']
    W, L = P['width'], P['length']
    prm = params(spec)
    lay = bm.faces.layers.int.get('lr_face') or bm.faces.layers.int.new('lr_face')
    depth = prm['depth']
    cnt = {}
    cut = {'grille', 'lower_intake', 'front_plate', 'rear_plate', 'diffuser'}
    done = {k for k, v in (spec.get('_face_cuts') or {}).items() if isinstance(v, dict)}
    for f in bm.faces:
        c = f.calc_center_median()
        nm = 'none'
        if keep_cut and NAMES[f[lay]] in cut:          # areas cut into the body keep their own outline
            cnt[NAMES[f[lay]]] = cnt.get(NAMES[f[lay]], 0) + 1
            continue
        if f.normal.length > 0 and abs(f.normal.z) < 0.85:
            if c.y < -L / 2 + depth and f.normal.y < -0.35:
                nm = classify(c, -1, P, None, W, prm)
            elif c.y > L / 2 - depth and f.normal.y > 0.35:
                nm = classify(c, 1, P, None, W, prm)
        if keep_cut and nm in cut and nm in done:
            nm = 'front_bumper_face' if c.y < 0 else ('rear_bumper' if c.z < P['clearance'] + 0.3 else 'tailgate_opening')
        f[lay] = ID[nm]
        cnt[nm] = cnt.get(nm, 0) + 1
    return cnt


COLOURS = [(0.72, 0.74, 0.78), (0.05, 0.05, 0.06), (1.0, 0.9, 0.4), (0.15, 0.15, 0.17), (0.45, 0.45, 0.5), (0.95, 0.95, 0.95),
           (0.1, 0.1, 0.1), (0.95, 0.15, 0.15), (0.55, 0.6, 0.7), (0.95, 0.95, 0.95), (0.4, 0.4, 0.45), (0.12, 0.12, 0.13), (0.3, 0.3, 0.3)]


def ensure_materials(ob):
    from .keep import ensure_slots
    return ensure_slots(ob, 'FACE', NAMES, COLOURS)



# ------------------------------------------------------------------ 0.9: cut the face areas into the body
def outlines(spec):
    """Target outlines (x-centre, z-centre, half-width, half-height, superellipse exponent, depth, end) from the package."""
    P = spec['car']
    prm = params(spec)
    W, clr, belt = P['width'], P['clearance'], P['belt']
    band = belt - clr
    gw, gh = GRILLE_SHAPES[prm['grille_shape']]
    gw = prm['grille_w'] or gw * W
    gh = prm['grille_h'] or gh * band * 0.5
    hz = clr + 0.5 * band + 0.05
    o = {}
    o['grille'] = (0.0, hz, gw, min(gh, 0.45 * band * 0.5), 4.0, 0.035, -1)
    o['lower_intake'] = (0.0, clr + 0.11, prm['intake_w'] * W * 0.9, 0.045, 4.0, 0.025, -1)
    o['front_plate'] = (0.0, clr + 0.20 + prm['plate_h'] / 2, prm['plate_w'] / 2, prm['plate_h'] / 2, 6.0, 0.006, -1)
    o['rear_plate'] = (0.0, clr + 0.25 + prm['plate_h'] / 2 + 0.03, prm['plate_w'] / 2, prm['plate_h'] / 2, 6.0, 0.008, 1)
    o['diffuser'] = (0.0, clr + 0.07, 0.36 * W, 0.05, 4.0, 0.02, 1)
    return o


def _se(t, a, b, n):
    c, s = math.cos(t), math.sin(t)
    return (a * math.copysign(abs(c) ** (2 / n), c), b * math.copysign(abs(s) ** (2 / n), s))


def cut_face_areas(bm, spec, gap=0.003, wall=0.004):
    """Each area: pick the fascia quads inside its outline, slide the region's boundary loop onto the smooth target outline
    (evenly spaced along it, order kept), relax the quads either side and re-project them onto the original surface, then
    inset a support loop and a wall down to a recessed / opening panel. An area whose relaxed quads would leave 10-170 deg
    is restored and reported as skipped (fix rather than break)."""
    from mathutils import Vector
    from mathutils.bvhtree import BVHTree
    from . import panels as PN, zones as ZN
    P = spec['car']
    L = P['length']
    lay = bm.faces.layers.int.get('lr_face') or bm.faces.layers.int.new('lr_face')
    pl = bm.faces.layers.int.get('lr_panel')
    zl = bm.faces.layers.int.get('lr_zone')
    cl = bm.edges.layers.float.get('crease_edge')
    bm.normal_update()
    tree = BVHTree.FromBMesh(bm)
    info = {}
    OK_P = {PN.ID['front_fascia'], PN.ID['rear_fascia'], PN.ID['bootlid'], PN.ID['underbody']}

    def protected(v):
        if v.is_boundary or len({f[pl] for f in v.link_faces}) > 1 or len({f[zl] for f in v.link_faces}) > 1:
            return True
        return cl is not None and any(e[cl] > 0 for e in v.link_edges)

    def surf(x, z, end, yref):
        hit = tree.ray_cast(Vector((x, end * (L / 2 + 2.0), z)), Vector((0, -end, 0)))
        return hit[0].y if hit[0] is not None else yref

    def worst(faces, lo=10.5, hi=169.5):
        w = 0.0
        for f in faces:
            f.normal_update()
            n = f.normal
            for l in f.loops:
                e1 = l.link_loop_next.vert.co - l.vert.co
                e2 = l.link_loop_prev.vert.co - l.vert.co
                if e1.length < 1e-9 or e2.length < 1e-9:
                    return 999.0
                a = math.degrees(math.atan2(n.dot(e1.cross(e2)), e1.dot(e2)))
                a = a + 360 if a < 0 else a
                w = max(w, lo - a, a - hi)
        return w
    for name, (cx, cz, a, b, n, depth, end) in outlines(spec).items():
        inside = lambda c: (abs((c.x - cx) / a) ** n + abs((c.z - cz) / b) ** n) < 1.0
        F = [f for f in bm.faces if f[pl] in OK_P and f[zl] == 0 and f.normal.y * end > 0.45 and f.calc_center_median().y * end > L / 2 - 0.9
             and inside(f.calc_center_median()) and not any(protected(v) for v in f.verts)]
        if 1 <= len(F) < 4 and spec.get('face_refine', False):     # 0.10: too few cells: refine the pick locally (quad-clean) and pick again
            ok_r = _refine(bm, F)
            if ok_r:
                F = [f for f in bm.faces if f[pl] in OK_P and f[zl] == 0 and f.normal.y * end > 0.45 and f.calc_center_median().y * end > L / 2 - 0.9
                     and inside(f.calc_center_median()) and not any(protected(v) for v in f.verts)]
        if len(F) < 4:
            info[name] = 'skipped: fewer than 4 quads inside the outline'
            continue
        Fs, comp = set(F), []
        seed = max(F, key=lambda f: -((f.calc_center_median().x - cx) ** 2 + (f.calc_center_median().z - cz) ** 2))
        st = [seed]; seen = {seed}
        while st:
            g = st.pop(); comp.append(g)
            for e in g.edges:
                for h in e.link_faces:
                    if h in Fs and h not in seen:
                        seen.add(h); st.append(h)
        F = comp
        Fs = set(F)
        B = [e for f in F for e in f.edges if sum(1 for g in e.link_faces if g in Fs) == 1]
        VB = {v for e in B for v in e.verts}
        if any(sum(1 for e in B if v in e.verts) != 2 for v in VB):
            info[name] = 'skipped: region boundary is not a simple loop'
            continue
        bm.verts.index_update()
        loop, prev = [min(VB, key=lambda v: v.index)], None     # 0.10: deterministic start (no set order)
        while True:
            v = loop[-1]
            nxt = [e.other_vert(v) for e in B if v in e.verts and e.other_vert(v) is not prev]
            if not nxt or nxt[0] is loop[0]:
                break
            prev = v
            loop.append(nxt[0])
        if len(loop) != len(VB) or len(loop) < 6:
            info[name] = 'skipped: region has holes'
            continue
        xs_ = [v.co.x for v in loop]; zs_ = [v.co.z for v in loop]
        if spec.get('face_fit', 'REGION') == 'REGION':      # outline fitted to the picked quads: boundary moves < 1 cell
            cx, cz = 0.5 * (max(xs_) + min(xs_)), 0.5 * (max(zs_) + min(zs_))
            a, b = 0.5 * (max(xs_) - min(xs_)) * 0.94, 0.5 * (max(zs_) - min(zs_)) * 0.94
        area = sum((loop[k].co.x - cx) * (loop[(k + 1) % len(loop)].co.z - cz) - (loop[(k + 1) % len(loop)].co.x - cx) * (loop[k].co.z - cz) for k in range(len(loop)))
        sgn = 1.0 if area > 0 else -1.0
        M = len(loop)
        th = [math.atan2(v.co.z - cz, v.co.x - cx) for v in loop]
        best = None
        for q in range(72):
            t0 = 2 * math.pi * q / 72
            cost = 0.0
            for k, v in enumerate(loop):
                x, z = _se(t0 + sgn * 2 * math.pi * k / M, a, b, n)
                cost += (v.co.x - cx - x) ** 2 + (v.co.z - cz - z) ** 2
            if best is None or cost < best[0]:
                best = (cost, t0)
        inner = {v for f in F for v in f.verts} - VB
        outer = set()
        for v in VB:
            for e in v.link_edges:
                w = e.other_vert(v)
                if w not in inner and w not in VB and not protected(w) and min(ee.calc_length() for ee in w.link_edges) > 0.012:
                    outer.add(w)
        outer = set() if spec.get('face_relax_outer') is None else outer
        touched = VB | inner | outer
        save = {v: v.co.copy() for v in touched}
        aff = {f for v in touched for f in v.link_faces}
        w0 = worst(aff)
        ok = False
        a0, b0_ = a, b
        for fit, iters in ((1.0, 10), (1.0, 4), (1.0, 0), (0.9, 10), (0.9, 0), (1.05, 10), (0.8, 10), (0.8, 0)):   # gentler relax / fit until inside the band
            a, b = a0 * fit, b0_ * fit
            for v, c in save.items():
                v.co = c.copy()
            for k, v in enumerate(loop):
                x, z = _se(best[1] + sgn * 2 * math.pi * k / M, a, b, n)
                v.co.x, v.co.z = cx + x, cz + z
                v.co.y = surf(v.co.x, v.co.z, end, v.co.y)
            for _ in range(iters):
                for v in sorted(inner, key=lambda v: v.index) + sorted(outer, key=lambda v: v.index):
                    nb = [e.other_vert(v).co for e in v.link_edges]
                    mx = sum(p.x for p in nb) / len(nb); mz = sum(p.z for p in nb) / len(nb)
                    v.co.x += 0.5 * (mx - v.co.x); v.co.z += 0.5 * (mz - v.co.z)
            for v in inner | outer:
                v.co.y = surf(v.co.x, v.co.z, end, v.co.y)
            if worst(aff) <= max(w0, 0.0) + 1e-6:
                ok = True
                break
        if not ok:
            for v, c in save.items():
                v.co = c
            bm.normal_update()
            info[name] = 'skipped: relaxed quads would leave 10-170 deg (restored)'
            continue
        nrm = ZN._normals(bm)
        from .panels import _inset_abs
        r1, nv1, F2 = _inset_abs(bm, F, gap, nrm)
        r2, nv2, F3 = _inset_abs(bm, F2, wall, nrm)
        for v in {v for f in F3 for v in f.verts}:
            v.co -= nrm[v] * depth
        for f in r1 + r2 + F3:
            f[lay] = ID[name]
        for f in F3:
            f.material_index = f.material_index
        info[name] = dict(faces=len(F3), boundary=M, depth=depth)
        bm.normal_update()
        tree = BVHTree.FromBMesh(bm)
    return info



def _refine(bm, F):
    """0.10: quad-clean local refinement. Each picked quad becomes a 3x3 grid; a neighbour quad that gets one edge
    trisected (a hexagon) is split into two quads along the diagonal from the far cut point. Quads only, valence +1."""
    import bmesh
    Fs = set(F)
    E = sorted({e for f in F for e in f.edges}, key=lambda e: e.index)
    nb = {g for e in E for g in e.link_faces if g not in Fs}
    if any(sum(1 for e in g.edges if e in set(E)) != 1 for g in nb):
        return None                                   # concave pick: a neighbour would get two split edges
    res = bmesh.ops.subdivide_edges(bm, edges=E, cuts=2, use_grid_fill=True, use_only_quads=False)
    new_v = {v for v in res['geom_inner'] if isinstance(v, bmesh.types.BMVert)} | {v for v in res['geom_split'] if isinstance(v, bmesh.types.BMVert)}
    for g in [f for f in bm.faces if len(f.verts) == 6]:
        vs = list(g.verts)
        k = [i for i, v in enumerate(vs) if v in new_v]
        if len(k) != 2:
            continue
        i, j = k
        if (j - i) % 6 != 1:
            i, j = j, i
        if (j - i) % 6 != 1:
            continue
        bmesh.utils.face_split(g, vs[j], vs[(j + 3) % 6])     # A p1 p2 B C D -> (A,p1,p2,D) + (p2,B,C,D)
    bad = [f for f in bm.faces if len(f.verts) != 4]
    bm.verts.index_update(); bm.faces.index_update(); bm.edges.index_update()
    return not bad
