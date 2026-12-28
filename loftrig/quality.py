# SPDX-License-Identifier: GPL-3.0-or-later
"""Quality checks, vendored from Panel Design Lab's quad_kernel (checks.py + templates.mesh_stats), with an open-mesh mode
and a designer-facing green / amber / red grade with fix suggestions."""
import math
import bmesh
from mathutils.bvhtree import BVHTree

MAX_VALENCE = 6


def mesh_stats(bm, closed=True):
    bm.verts.ensure_lookup_table(); bm.edges.ensure_lookup_table(); bm.faces.ensure_lookup_table()
    bm.normal_update()
    st = dict(verts=len(bm.verts), edges=len(bm.edges), faces=len(bm.faces))
    st['tris'] = sum(1 for f in bm.faces if len(f.verts) == 3)
    st['ngons'] = sum(1 for f in bm.faces if len(f.verts) > 4)
    st['quads'] = sum(1 for f in bm.faces if len(f.verts) == 4)
    st['nonmanifold_edges'] = sum(1 for e in bm.edges if len(e.link_faces) > 2)
    st['boundary_edges'] = sum(1 for e in bm.edges if len(e.link_faces) == 1)
    st['wire_edges'] = sum(1 for e in bm.edges if not e.link_faces)
    st['inconsistent_winding'] = sum(1 for e in bm.edges if len(e.link_faces) == 2 and not e.is_contiguous)
    mn, mx, conc = 360.0, 0.0, 0
    for f in bm.faces:
        n = f.normal
        for l in f.loops:
            e1 = l.link_loop_next.vert.co - l.vert.co
            e2 = l.link_loop_prev.vert.co - l.vert.co
            if e1.length < 1e-12 or e2.length < 1e-12:
                mn = 0.0
                continue
            a = math.degrees(math.atan2(n.dot(e1.cross(e2)), e1.dot(e2)))
            if a < 0:
                a += 360.0
            mn, mx = min(mn, a), max(mx, a)
            conc += a > 180.0 + 1e-6
    st.update(min_angle=mn, max_angle=mx, concave_corners=conc)
    seen, dup = set(), 0
    for v in bm.verts:
        k = (round(v.co.x * 1e6), round(v.co.y * 1e6), round(v.co.z * 1e6))
        dup += k in seen
        seen.add(k)
    st['duplicate_verts'] = dup
    st['euler'] = st['verts'] - st['edges'] + st['faces']
    st['volume'] = bm.calc_volume(signed=True) if closed else 0.0
    tree = BVHTree.FromBMesh(bm)
    st['self_intersections'] = sum(1 for i, j in tree.overlap(tree)
                                   if i < j and not ({v.index for v in bm.faces[i].verts} & {v.index for v in bm.faces[j].verts}))
    val = [len(v.link_edges) for v in bm.verts]
    st['max_valence'] = max(val, default=0)
    st['poles'] = sum(1 for v, x in zip(bm.verts, val) if x != 4 and not v.is_boundary)
    st['quad_pct'] = 100.0 * st['quads'] / max(1, st['faces'])
    return st


def subdiv_stats(bpy, bm, levels=2):
    me = bpy.data.meshes.new('lr_cc')
    bm.to_mesh(me)
    ob = bpy.data.objects.new('lr_cc', me)
    bpy.context.scene.collection.objects.link(ob)
    md = ob.modifiers.new('s', 'SUBSURF')
    md.levels = levels
    dg = bpy.context.evaluated_depsgraph_get()
    me2 = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    b2 = bmesh.new()
    b2.from_mesh(me2)
    b2.normal_update()
    dih = 0.0
    for e in b2.edges:
        if len(e.link_faces) == 2:
            try:
                dih = max(dih, math.degrees(e.calc_face_angle()))
            except ValueError:
                pass
    out = dict(faces=len(b2.faces), quads=sum(1 for f in b2.faces if len(f.verts) == 4),
               boundary=sum(1 for e in b2.edges if len(e.link_faces) == 1),
               nonmanifold=sum(1 for e in b2.edges if len(e.link_faces) > 2), max_dihedral=dih)
    v0 = bm.calc_volume(signed=True)
    out['volume_ratio'] = (b2.calc_volume(signed=True) / v0) if abs(v0) > 1e-12 else 0.0
    bpy.data.objects.remove(ob)
    bpy.data.meshes.remove(me)
    bpy.data.meshes.remove(me2)
    b2.free()
    return out


def grade(st, closed=True, sub=None):
    """Returns ('GREEN'|'AMBER'|'RED', [(level, message, fix)])."""
    items = []
    R, A = 'RED', 'AMBER'
    if st['tris'] or st['ngons']:
        items.append((R, f"{st['tris']} tris, {st['ngons']} n-gons", "Use an even point count; caps need N = 2(a + b)."))
    if st['nonmanifold_edges'] or st['wire_edges'] or st['inconsistent_winding']:
        items.append((R, "Non-manifold, wire or flipped edges", "Rebuild the rig; check that profiles do not cross themselves."))
    if closed and st['boundary_edges']:
        items.append((R, f"{st['boundary_edges']} open edges", "Turn on end caps, or switch the check to open mode."))
    if st['self_intersections']:
        items.append((R, f"{st['self_intersections']} self-intersecting face pairs",
                      "Spine bends tighter than the section: smooth the spine, shrink nearby stations or add stations."))
    if st['max_valence'] > MAX_VALENCE:
        items.append((R, f"Pole valence {st['max_valence']} > {MAX_VALENCE}", "Reduce join corners or change the point count."))
    if st['concave_corners']:
        items.append((A, f"{st['concave_corners']} concave quad corners", "Raise segments or smooth the stations near the warning."))
    if st['min_angle'] < 10 or st['max_angle'] > 170:
        items.append((A, f"Quad angles {st['min_angle']:.0f}-{st['max_angle']:.0f} deg", "Even out spacing: raise curvature weighting or segments."))
    if sub:
        if sub['quads'] != sub['faces'] or sub['nonmanifold'] or (closed and sub['boundary']):
            items.append((R, "Subdivision level 2 not clean", "Fix the red items above first."))
        if sub['max_dihedral'] > 80:
            items.append((A, f"Subdivided crease {sub['max_dihedral']:.0f} deg", "Add support loops or more profile points at sharp corners."))
    lv = 'RED' if any(i[0] == R for i in items) else 'AMBER' if items else 'GREEN'
    return lv, items


def angle_relax(bm, lo=11.0, hi=169.0, iters=12, step=0.35, min_edge=0.005, pin_z=None):
    """0.9: generic quad-angle repair. Vertices of corners outside lo..hi (and their 1-ring) slide tangentially towards the
    centroid of their edge neighbours; a step is kept only if no touched corner gets worse. Creased, boundary and tiny-edge
    (gap / support loop) vertices stay put, so character lines and measured gaps are untouched."""
    import math
    cl = bm.edges.layers.float.get('crease_edge')

    def corner(l):
        n = l.face.normal
        e1 = l.link_loop_next.vert.co - l.vert.co
        e2 = l.link_loop_prev.vert.co - l.vert.co
        if e1.length < 1e-12 or e2.length < 1e-12:
            return 0.0
        a = math.degrees(math.atan2(n.dot(e1.cross(e2)), e1.dot(e2)))
        return a + 360.0 if a < 0 else a

    def badness(faces):
        w = 0.0
        for f in faces:
            f.normal_update()
            for l in f.loops:
                a = corner(l)
                w = max(w, lo - a, a - hi)
        return w
    moved = 0
    for _ in range(iters):
        bm.normal_update()
        bad = set()
        for f in bm.faces:
            for l in f.loops:
                a = corner(l)
                if a < lo or a > hi:
                    bad.update(f.verts)
        if not bad:
            break
        ring = set(bad)
        for v in bad:
            for e in v.link_edges:
                ring.add(e.other_vert(v))
        any_ = False
        bm.verts.index_update()             # 0.10: fixed order (set order follows memory addresses -> run-to-run drift)
        for v in sorted(ring, key=lambda v: v.index):
            if v.is_boundary or len(v.link_edges) < 3 or any(e.is_boundary for e in v.link_edges):
                continue
            if cl is not None and any(e[cl] > 0 for e in v.link_edges):
                continue
            if min(e.calc_length() for e in v.link_edges) < min_edge:
                continue
            if pin_z is not None and abs(v.co.z - pin_z) < 5e-4:
                continue                           # the beltline column stays on the hard point
            fs = set(v.link_faces)
            for w_ in list(fs):
                for u in w_.verts:
                    fs.update(u.link_faces)
            b0 = badness(fs)
            c = sum((e.other_vert(v).co for e in v.link_edges), v.co * 0) / len(v.link_edges)
            n = v.normal
            d = (c - v.co)
            d = d - n * n.dot(d)
            old = v.co.copy()
            v.co = old + d * step
            if badness(fs) > b0 - 1e-6 and b0 > 0:
                v.co = old
            elif b0 <= 0 and badness(fs) > 0:
                v.co = old
            else:
                moved += 1
                any_ = True
        if not any_:
            break
    bm.normal_update()
    return moved



def self_intersections(bm):
    """0.10: count of face pairs that overlap without sharing a vertex (same test as mesh_stats)."""
    bm.verts.index_update(); bm.faces.ensure_lookup_table()
    tree = BVHTree.FromBMesh(bm)
    return sum(1 for i, j in tree.overlap(tree) if i < j and not ({v.index for v in bm.faces[i].verts} & {v.index for v in bm.faces[j].verts}))


def loop_alignment(loft):
    """0.15: loop alignment of a loft's rings. Returns mirror error (mm, vertex k vs its X mirror partner N-k; symmetric rigs),
    ring-start offset (mm, vertex 0 off the symmetry plane), non-planarity (mm), station-plane tilt against the station
    axis (deg: the lock axis when set, else the spine tangent) and the spread of vertex 0's angle around the ring (deg)."""
    import math
    ts, rings = loft.rings()
    mirror = start = nonplanar = tilt = 0.0
    ang0 = []
    sym = bool(loft.spec.get('symmetric'))
    for t, r in zip(ts, rings):
        n = len(r)
        P, T, N, S = loft.frame(t)
        ax = loft.lock if loft.lock is not None else T
        c = sum(r, r[0] * 0) / n
        nonplanar = max(nonplanar, max(abs((p - c).dot(ax)) for p in r))
        # best-fit plane normal (area vector) vs the station axis
        nv = r[0] * 0
        for k in range(n):
            nv += (r[k] - c).cross(r[(k + 1) % n] - c)
        if nv.length > 1e-12:
            a_ = math.degrees(nv.normalized().angle(ax))
            tilt = max(tilt, min(a_, 180 - a_))
        if sym:
            for k in range(n):
                q = r[(n - k) % n]
                mirror = max(mirror, math.hypot((r[k] - P).dot(S) + (q - P).dot(S), 0) + abs((r[k] - q).dot(N)) + abs((r[k] - q).dot(ax)))
            start = max(start, abs((r[0] - P).dot(S)))
        d = r[0] - c
        ang0.append(math.degrees(math.atan2(d.dot(S), d.dot(N))))
    spread = max(ang0) - min(ang0) if ang0 else 0.0
    return dict(mirror_mm=round(mirror * 1000, 4), start_mm=round(start * 1000, 4), nonplanar_mm=round(nonplanar * 1000, 4),
                tilt_deg=round(tilt, 3), start_angle_spread_deg=round(spread, 3), rings=len(rings), points=loft.N)
