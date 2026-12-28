# SPDX-License-Identifier: GPL-3.0-or-later
"""0.18: rebuilds that keep the user's work. A rig's mesh is regenerated from its data; everything the user put on top of
it (materials, UV maps, vertex groups, colour attributes, per-face materials, smooth shading) is carried over.

* Same topology: only positions and Loftrig's own attributes are written, so user layers are untouched.
* Changed topology: user layers are moved to the new mesh from the nearest old face / vertex (approximate)."""
import json
import numpy as np
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from mathutils.kdtree import KDTree
from mathutils.interpolate import poly_3d_calc

OWN = ('lr_', 'crease_edge')
GEN = 'lr_mat'                       # generated material index per face: a face that differs from it was set by the user


def _get(coll, attr, n, dtype, width=1):
    a = np.empty(n * width, dtype=dtype)
    coll.foreach_get(attr, a)
    return a


def _topology(me):
    return (_get(me.edges, 'vertices', len(me.edges), np.int32, 2), _get(me.loops, 'vertex_index', len(me.loops), np.int32),
            _get(me.polygons, 'loop_start', len(me.polygons), np.int32))


def _same(a, b):
    if (len(a.vertices), len(a.edges), len(a.loops), len(a.polygons)) != (len(b.vertices), len(b.edges), len(b.loops), len(b.polygons)):
        return False
    return all(np.array_equal(x, y) for x, y in zip(_topology(a), _topology(b)))


def _generated(me, cur):
    """Material indices Loftrig wrote last time (meshes from before 0.18 have no record)."""
    a = me.attributes.get(GEN)
    if a is not None and a.domain == 'FACE' and len(a.data) == len(cur):
        return _get(a.data, 'value', len(cur), np.int32)
    tagged = any(me.attributes.get(k) for k in ('lr_zone', 'lr_panel'))
    return cur.copy() if tagged else np.zeros_like(cur)


def write_mesh(ob, bm, smooth=None, reset_index=False):
    """Write a generated bmesh into ob.data and keep the user's layers. smooth: shading for a new mesh (None = as in bm)."""
    me = ob.data
    lay = bm.faces.layers.int.get(GEN) or bm.faces.layers.int.new(GEN)
    for f in bm.faces:
        f[lay] = f.material_index
    if not len(me.polygons):
        bm.to_mesh(me)
        if smooth is not None:
            me.polygons.foreach_set('use_smooth', np.full(len(me.polygons), smooth, dtype=bool))
        me.update()
        return 'new'
    tmp = bpy.data.meshes.new('lr_tmp')
    try:
        bm.to_mesh(tmp)
        if _same(me, tmp):
            _update_in_place(me, tmp, reset_index)
            return 'kept'
        snap = _snapshot(ob, reset_index)
        bm.to_mesh(me)
        _restore(ob, snap)
        me.update()
        return 'moved'
    finally:
        bpy.data.meshes.remove(tmp)


def _update_in_place(me, tmp, reset_index):
    n = len(me.polygons)
    co = _get(tmp.vertices, 'co', len(tmp.vertices), np.float32, 3)
    cur, new = _get(me.polygons, 'material_index', n, np.int32), _get(tmp.polygons, 'material_index', n, np.int32)
    if reset_index:
        cur = new
    else:
        old = _generated(me, cur)
        cur = np.where(new != old, new, cur)
    me.vertices.foreach_set('co', co)
    names = [a.name for a in tmp.attributes if a.name.startswith(OWN)]
    for nm in names:
        src = tmp.attributes[nm]
        dst = me.attributes.get(nm)
        if dst is not None and (dst.domain != src.domain or dst.data_type != src.data_type):
            me.attributes.remove(dst)
            dst = None
        if dst is None:
            dst = me.attributes.new(nm, src.data_type, src.domain)
            src = tmp.attributes[nm]
        v = _get(src.data, 'value', len(src.data), np.float32 if src.data_type == 'FLOAT' else np.int32)
        dst.data.foreach_set('value', v)
    me.polygons.foreach_set('material_index', cur)
    me.update()


def _snapshot(ob, reset_index):
    me = ob.data
    nv, nl, nf = len(me.vertices), len(me.loops), len(me.polygons)
    co = _get(me.vertices, 'co', nv, np.float32, 3).reshape(nv, 3)
    cur = _get(me.polygons, 'material_index', nf, np.int32)
    s = dict(co=[Vector(c) for c in co.tolist()], polys=[tuple(p.vertices) for p in me.polygons], start=[p.loop_start for p in me.polygons],
             mat=cur, gen=cur if reset_index else _generated(me, cur), smooth=_get(me.polygons, 'use_smooth', nf, bool), uv=[], col=[], weights=None)
    for u in me.uv_layers:
        s['uv'].append((u.name, u.active, u.active_render, _get(u.uv, 'vector', nl, np.float32, 2).reshape(nl, 2)))
    for c in me.color_attributes:
        if c.domain in ('POINT', 'CORNER') and not c.name.startswith(OWN):
            s['col'].append((c.name, c.data_type, c.domain, _get(c.data, 'color', len(c.data), np.float32, 4).reshape(-1, 4)))
    if ob.vertex_groups:
        s['weights'] = [[(g.group, g.weight) for g in v.groups] for v in me.vertices]
    return s


def _restore(ob, s):
    me = ob.data
    nf, nl = len(me.polygons), len(me.loops)
    if not nf:
        return
    tree = BVHTree.FromPolygons(s['co'], s['polys'])
    near = [tree.find_nearest(p.center)[2] for p in me.polygons]
    near = np.array([0 if k is None else k for k in near], dtype=np.int32)
    new = _get(me.polygons, 'material_index', nf, np.int32)
    user = (s['mat'][near] != s['gen'][near]) & (s['gen'][near] == new)
    me.polygons.foreach_set('material_index', np.where(user, s['mat'][near], new).astype(np.int32))
    me.polygons.foreach_set('use_smooth', s['smooth'][near])
    corner = [c for c in s['col'] if c[2] == 'CORNER']
    if s['uv'] or corner:
        uvs = [np.zeros((nl, 2), dtype=np.float32) for _ in s['uv']]
        cols = [np.zeros((nl, 4), dtype=np.float32) for _ in corner]
        for p, k in zip(me.polygons, near.tolist()):
            vs = [s['co'][i] for i in s['polys'][k]]
            a = s['start'][k]
            for li in p.loop_indices:               # one old face per new face: values never smear across a UV seam
                w = np.array(poly_3d_calc(vs, me.vertices[me.loops[li].vertex_index].co), dtype=np.float32)
                for dst, (_, _, _, src) in zip(uvs, s['uv']):
                    dst[li] = w @ src[a:a + len(vs)]
                for dst, (_, _, _, src) in zip(cols, corner):
                    dst[li] = np.clip(w, 0, 1) @ src[a:a + len(vs)]
        for (nm, act, ren, _), d in zip(s['uv'], uvs):
            u = me.uv_layers.get(nm) or me.uv_layers.new(name=nm)
            u.uv.foreach_set('vector', d.ravel())
        for nm, act, ren, _ in s['uv']:
            if act:
                me.uv_layers[nm].active = True
            if ren:
                me.uv_layers[nm].active_render = True
        for (nm, ty, dom, _), d in zip(corner, cols):
            c = me.color_attributes.get(nm) or me.color_attributes.new(nm, ty, dom)
            c.data.foreach_set('color', d.ravel())
    point = [c for c in s['col'] if c[2] == 'POINT']
    if point or s['weights']:
        kd = KDTree(len(s['co']))
        for i, c in enumerate(s['co']):
            kd.insert(c, i)
        kd.balance()
        idx = [kd.find(v.co)[1] for v in me.vertices]
        for nm, ty, dom, src in point:
            c = me.color_attributes.get(nm) or me.color_attributes.new(nm, ty, dom)
            c.data.foreach_set('color', src[idx].ravel())
        if s['weights']:
            groups = list(ob.vertex_groups)
            for i, k in enumerate(idx):
                for g, w in s['weights'][k]:
                    if g < len(groups):
                        groups[g].add([i], w, 'REPLACE')


def ensure_slots(ob, kind, names, colours):
    """Material slots for a colour scheme ('PANEL' / 'ZONE' / 'FACE'). Defaults are added once; the user's materials stay in
    their slots, and each scheme remembers its own set. Returns True when the slots were replaced (indices must be rewritten)."""
    me = ob.data
    pre = f'LR_{kind.lower()}_'
    have = [m.name if m else '' for m in me.materials]
    cur = ob.get('loftrig_slots', '')
    if not cur and len(have) >= len(names) and not any(n.startswith('LR_') and not n.startswith(pre) for n in have):
        cur = kind                                       # file from before 0.18

    def default(k):
        m = bpy.data.materials.get(pre + names[k])
        if m is None:
            m = bpy.data.materials.new(pre + names[k])
            m.diffuse_color = (*colours[k], 1.0)
        return m
    if cur == kind:
        for k in range(len(have), len(names)):
            me.materials.append(default(k))
        ob['loftrig_slots'] = kind
        return False
    if cur:
        ob['loftrig_slots_' + cur] = json.dumps(have)
    try:
        saved = json.loads(ob.get('loftrig_slots_' + kind, '[]'))
    except ValueError:
        saved = []
    me.materials.clear()
    for k in range(max(len(names), len(saved))):
        m = bpy.data.materials.get(saved[k]) if k < len(saved) and saved[k] else None
        me.materials.append(m or (default(k) if k < len(names) else None))
    ob['loftrig_slots'] = kind
    return True


def part_object(col, owner, kind, key, name, bm, mats=None, smooth=True, parent=None):
    """Create or update one generated part ('kind' set, 'key' within it) of owner. Running an operator again updates its
    parts in place instead of adding copies; the user's materials and modifiers on them stay."""
    ob = find_part(owner, kind, key)
    if ob is None:
        ob = bpy.data.objects.new(name, bpy.data.meshes.new(name) if bm is not None else None)
        col.objects.link(ob)
        ob['loftrig_owner'], ob['loftrig_kind'], ob['loftrig_key'] = owner, kind, key
        if parent is not None:
            ob.parent = parent
        for m in (mats or []) if bm is not None else []:
            ob.data.materials.append(m)
    if bm is not None:
        write_mesh(ob, bm, smooth=smooth)
    return ob


def parts_of(owner, kind):
    return [o for o in bpy.data.objects if o.get('loftrig_kind') == kind and o.get('loftrig_owner') == owner and o.users_collection]


def find_part(owner, kind, key):
    return next((o for o in parts_of(owner, kind) if o.get('loftrig_key') == key), None)


def drop_stale(owner, kind, keys):
    """Remove parts of an earlier run that the current shape no longer has."""
    for o in parts_of(owner, kind):
        if o.get('loftrig_key') not in keys:
            remove_object(o)


def remove_object(o):
    me = o.data
    bpy.data.objects.remove(o)
    if isinstance(me, bpy.types.Mesh) and me.users == 0:
        bpy.data.meshes.remove(me)
