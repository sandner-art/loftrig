# SPDX-License-Identifier: GPL-3.0-or-later
"""Wheel creator: tyre, rim, spokes, hub, lug nuts and hubcap as separate all-quad parts.
Axis of rotation = +X (the car's side direction); the outer face of the wheel is at +X. Units are metres."""
import math
import bmesh
from mathutils import Vector, Matrix
from . import loft as LF

STYLES = ('STRAIGHT', 'TWISTED', 'SPLIT', 'DISC')


def defaults(**kw):
    p = dict(tyre_r=0.33, tyre_w=0.225, aspect=0.45, rim_w=0.20, offset=0.03, dish=0.025, spokes=5, style='STRAIGHT',
             spoke_w=0.035, spoke_t=0.022, twist=25.0, lugs=5, hubcap='NONE', tread=True, segments=48)
    p.update(kw)
    p['rim_r'] = p['tyre_r'] - p['aspect'] * p['tyre_w']
    return p


def tyre(p):
    R, W, rr = p['tyre_r'], p['tyre_w'], p['rim_r'] - 0.008
    h = R - rr
    rc = rr + h / 2
    mer = []
    for k in range(64):                                     # superellipse section with a sidewall bulge
        t = 2 * math.pi * k / 64
        c, s = math.cos(t), math.sin(t)
        r = rc + h / 2 * math.copysign(abs(c) ** 0.6, c)
        a = W / 2 * math.copysign(abs(s) ** 0.45, s) * (1 + 0.05 * (1 - abs(c)))
        mer.append((r, a))
    bm, grid = LF.revolve(mer, p['segments'] * 2, (1, 0, 0), (0, 0, 0), 28)
    if p.get('tread'):
        for k, ring in enumerate(grid):
            if k % 2:
                continue
            for v in ring:
                rad = math.hypot(v.co.y, v.co.z)
                if rad > R - 0.12 * h and abs(v.co.x) < 0.4 * W:
                    f = (rad - 0.008) / rad
                    v.co.y *= f
                    v.co.z *= f
        bm.normal_update()
    return bm


def rim(p):
    r, w = p['rim_r'], p['rim_w']
    o = p['offset']
    lp = [(r - 0.004, -w / 2), (r + 0.022, -w / 2 - 0.004), (r + 0.024, -w / 2 + 0.010), (r + 0.002, -w / 2 + 0.022),
          (r - 0.028, -w / 2 + 0.06), (r - 0.028, w / 2 - 0.06), (r + 0.002, w / 2 - 0.022), (r + 0.024, w / 2 - 0.010),
          (r + 0.022, w / 2 + 0.004), (r - 0.004, w / 2), (r - 0.014, w / 2 - 0.012), (r - 0.042, w / 2 - 0.066),
          (r - 0.042, -w / 2 + 0.066), (r - 0.014, -w / 2 + 0.012)]
    mer = []
    for k in range(len(lp)):
        a_, b_ = lp[k], lp[(k + 1) % len(lp)]
        for s in range(6):
            mer.append((a_[0] + (b_[0] - a_[0]) * s / 6, a_[1] + (b_[1] - a_[1]) * s / 6 + o * 0))
    bm, _ = LF.revolve(mer, p['segments'], (1, 0, 0), (0, 0, 0), 40)
    return bm


def face_x(p):
    """X of the spoke face (outer side), set back by the dish."""
    return p['rim_w'] / 2 - 0.03 - p['dish']


def hub_r(p):
    return max(0.06, 0.3 * p['rim_r'])


def hub(p):
    rh, x = hub_r(p), face_x(p)
    loop = [(0.03, x - 0.035), (rh, x - 0.035), (rh, x + 0.012), (rh - 0.01, x + 0.02), (0.03, x + 0.02)]
    mer = []
    for k in range(len(loop)):
        a_, b_ = loop[k], loop[(k + 1) % len(loop)]
        for s in range(5):
            mer.append((a_[0] + (b_[0] - a_[0]) * s / 5, a_[1] + (b_[1] - a_[1]) * s / 5))
    bm, _ = LF.revolve(mer, 32, (1, 0, 0), (0, 0, 0), 16)
    return bm


def nuts(p):
    n, x, pcd = int(p['lugs']), face_x(p) + 0.02, 0.6 * hub_r(p) + 0.012
    bm = bmesh.new()
    for k in range(n):
        ang = 2 * math.pi * k / n
        o = (0, pcd * math.cos(ang), pcd * math.sin(ang))
        b2, _ = LF.revolve([(0.003, x), (0.0105, x), (0.0105, x + 0.016), (0.008, x + 0.02), (0.003, x + 0.02)], 6, (1, 0, 0), o, 12)
        _append(bm, b2)
        b2.free()
    return bm


def _append(dst, src):
    vm = {v: dst.verts.new(v.co) for v in src.verts}
    for f in src.faces:
        dst.faces.new([vm[v] for v in f.verts])


def hubcap(p):
    if p['hubcap'] == 'NONE':
        return None
    rc, x = hub_r(p) * 0.95, face_x(p) + 0.04
    dome = 0.02 if p['hubcap'] == 'DOME' else 0.0
    outer = [(0.012 + (rc - 0.012) * k / 8, x + dome * (1 - ((0.012 + (rc - 0.012) * k / 8) / rc) ** 2)) for k in range(9)]
    inner = [(r_, a_ - 0.006) for r_, a_ in outer[::-1]]
    bm, _ = LF.revolve(outer + inner, 32, (1, 0, 0), (0, 0, 0), 24)
    return bm


def _tube(bm, pts_fn, ns, w, t, twist):
    rings = []
    for k in range(ns + 1):
        s = k / ns
        c, d, tg, ax = pts_fn(s)
        th = math.radians(twist) * s
        e1 = tg * math.cos(th) + ax * math.sin(th)
        e2 = -tg * math.sin(th) + ax * math.cos(th)
        rings.append([bm.verts.new(c + e1 * (sx * w / 2) + e2 * (sy * t / 2)) for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))])
    for k in range(ns):
        for i in range(4):
            bm.faces.new((rings[k][i], rings[k][(i + 1) % 4], rings[k + 1][(i + 1) % 4], rings[k + 1][i]))
    bm.faces.new(rings[0][::-1])
    bm.faces.new(rings[-1])


def spokes(p):
    st = p['style']
    r0, r1 = hub_r(p) - 0.01, p['rim_r'] - 0.018         # ends embed into the hub and the rim barrel
    x0, x1 = face_x(p), p['rim_w'] / 2 - 0.035
    n = max(3, min(12, int(p['spokes'])))
    if st == 'DISC':
        loop = [(r0, x0 - 0.008), (r1, x1 - 0.06), (r1, x1 - 0.045), (r0, x0 + 0.008)]
        mer = []
        for k in range(4):
            a_, b_ = loop[k], loop[(k + 1) % 4]
            m = 10 if k % 2 == 0 else 2
            for s in range(m):
                mer.append((a_[0] + (b_[0] - a_[0]) * s / m, a_[1] + (b_[1] - a_[1]) * s / m))
        bm, _ = LF.revolve(mer, p['segments'], (1, 0, 0), (0, 0, 0), 24)
        bm.normal_update()
        return bm, n
    split = st == 'SPLIT'
    w = min(p['spoke_w'], 0.7 * 2 * math.pi * r0 / n / (2.6 if split else 1.0))
    twist = p['twist'] if st == 'TWISTED' else 0.0
    bm = bmesh.new()
    AX = Vector((1, 0, 0))
    for k in range(n):
        base = 2 * math.pi * k / n
        offs = [(-1, 1), (1, 1)] if split else [(0, 0)]
        for sgn, _ in offs:
            def fn(s, base=base, sgn=sgn):
                r = r0 + (r1 - r0) * s
                da = sgn * (1.3 * w / r0 * (1 - s) + 2.2 * w / r1 * s) / 2 if split else 0.0
                ang = base + da
                d = Vector((0, math.cos(ang), math.sin(ang)))
                tg = AX.cross(d).normalized()
                c = d * r + AX * (x0 + (x1 - x0) * s ** 1.5)
                return c, d, tg, AX
            _tube(bm, fn, 8, w, p['spoke_t'], twist)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.normal_update()
    return bm, n


def build_parts(**kw):
    """Returns ({part name: bmesh}, params)."""
    p = defaults(**kw)
    parts = dict(Tyre=tyre(p), Rim=rim(p), Spokes=spokes(p)[0], Hub=hub(p), Nuts=nuts(p))
    hc = hubcap(p)
    if hc is not None:
        parts['Hubcap'] = hc
    return parts, p


def make_wheel(context, name='Wheel', location=(0, 0, 0), mirror=False, **kw):
    import bpy
    parts, p = build_parts(**kw)
    emp = bpy.data.objects.new(name, None)
    emp.empty_display_type = 'CIRCLE'
    emp.empty_display_size = p['tyre_r']
    emp.rotation_euler = (0, 0, math.pi if mirror else 0.0)
    emp.location = location
    context.collection.objects.link(emp)
    emp['loftrig_wheel'] = repr({k: v for k, v in p.items()})
    obs = []
    for nm, bm in parts.items():
        me = bpy.data.meshes.new(f'{name}_{nm}')
        bm.to_mesh(me)
        bm.free()
        for poly in me.polygons:
            poly.use_smooth = True
        ob = bpy.data.objects.new(f'{name}_{nm}', me)
        context.collection.objects.link(ob)
        ob.parent = emp
        md = ob.modifiers.new('Subdivision', 'SUBSURF')
        md.levels = 1
        md.render_levels = 2
        obs.append(ob)
    return emp, obs
