# SPDX-License-Identifier: GPL-3.0-or-later
"""Body-in-white structure guide and fitted parts, generated from the package hard points.
Members are closed box-section tubes (8-point section, 2 x 2 quad caps): sills, A/B/C(/D) pillars, roof rails,
windscreen header, cowl, front / rear crossmembers and lamp cavities. The mirror is a housing tube, a glass face and a
stalk mounted on the door sail at the A-pillar base."""
import math
import bmesh
from mathutils import Vector

SEC = [(-1, -1), (0, -1), (1, -1), (1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0)]


def _frames(pts, up):
    """Parallel-transport frames (no flips at bends or vertical runs)."""
    out = []
    n = len(pts)
    s = None
    for k in range(n):
        t = (pts[min(k + 1, n - 1)] - pts[max(k - 1, 0)]).normalized()
        if s is None:
            u = Vector(up)
            if abs(t.dot(u)) > 0.95:
                u = Vector((1, 0, 0)) if abs(t.x) < 0.9 else Vector((0, 1, 0))
            s = t.cross(u).normalized()
        else:
            s = (s - t * s.dot(t)).normalized()
        out.append((t, s, s.cross(t).normalized()))
    return out


def tube(bm, path, w, h, up=(0, 0, 1), scale=None, soft=0.12, step=None):
    """Closed quad box tube along a polyline; w across (side axis), h along the up-ish axis."""
    P = [Vector(p) for p in path]
    step = step or max(0.02, 0.9 * min(w, h))
    pts, sc = [], []
    for k in range(len(P) - 1):
        a, b = P[k], P[k + 1]
        m = max(1, int(math.ceil((b - a).length / step)))
        for q in range(m):
            pts.append(a.lerp(b, q / m))
            sc.append(1.0 if not scale else scale[k] + (scale[k + 1] - scale[k]) * q / m)
    pts.append(P[-1])
    sc.append(1.0 if not scale else scale[-1])
    F = _frames(pts, up)
    rings = []
    for p, (t, s, n), f in zip(pts, F, sc):
        r = []
        for x, y in SEC:
            c = 1 - soft if (x and y) else 1.0
            r.append(bm.verts.new(p + s * (x * c * w / 2 * f) + n * (y * c * h / 2 * f)))
        rings.append(r)
    for r0, r1 in zip(rings, rings[1:]):
        for k in range(8):
            bm.faces.new((r0[k], r0[(k + 1) % 8], r1[(k + 1) % 8], r1[k]))
    for r in (rings[0], rings[-1]):
        c = bm.verts.new(sum((v.co for v in r), Vector()) / 8)
        for k in (0, 2, 4, 6):
            bm.faces.new((r[k], r[k + 1], c, r[(k + 7) % 8]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    return rings


def members(spec, body=None):
    from . import package as PK
    preset, pkg = spec.get('preset', 'SALOON'), spec['package']
    H = PK.points(preset, pkg)
    k, S, P = H['k'], H['S'], spec['car']
    W = S['width']
    pw = S['pillar_w']
    xs = W / 2 - 0.12
    xt = P['cabin_top'] * W / 2 - 0.03
    sill_z = k['clearance'] + 0.12
    hz = H['header'][1] - 0.04
    rz = H['rear_roof'][1] - 0.04
    yf, yr = H['yf'], H['yr']
    fr = k['tyre_r'] + 0.24
    M = []
    for sx in (1, -1):
        X = lambda x: x * sx
        M.append(('sill', [(X(xs), yf + fr, sill_z), (X(xs), yr - fr, sill_z)], 0.10, 0.16))
        M.append(('a_pillar', [(X(xs), H['cowl'][0], H['cowl'][1]), (X(xt), H['header'][0], hz)], pw['a'] * 0.8, 0.07))
        M.append(('b_pillar', [(X(xs), H['b'], sill_z + 0.08), (X(xs), H['b'], k['belt']), (X(xt), H['b'], k['roof_h'] - 0.07)], pw['b'] * 0.8, 0.07))
        if H['d']:
            M.append(('c_pillar', [(X(xs), H['c'], sill_z + 0.08), (X(xt), H['c'], k['roof_h'] - 0.07)], pw['c'] * 0.8, 0.07))
            M.append(('d_pillar', [(X(xs), H['deck'][0], H['deck'][1]), (X(xt), H['rear_roof'][0], rz)], pw['d'] * 0.8, 0.07))
        else:
            M.append(('c_pillar', [(X(xs), H['deck'][0], H['deck'][1]), (X(xt), H['rear_roof'][0], rz)], pw['c'] * 0.8, 0.07))
        M.append(('roof_rail', [(X(xt), H['header'][0], hz), (X(xt), H['crown'][0], k['roof_h'] - 0.05), (X(xt), H['rear_roof'][0], rz)], 0.07, 0.06))
    M.append(('header', [(xt, H['header'][0], hz), (-xt, H['header'][0], hz)], 0.08, 0.05))
    M.append(('cowl', [(xs, H['cowl'][0], H['cowl'][1] - 0.06), (-xs, H['cowl'][0], H['cowl'][1] - 0.06)], 0.10, 0.10))
    M.append(('front_crossmember', [(W / 2 - 0.2, H['y0'] + 0.22, k['clearance'] + 0.25), (-(W / 2 - 0.2), H['y0'] + 0.22, k['clearance'] + 0.25)], 0.10, 0.12))
    M.append(('rear_crossmember', [(W / 2 - 0.2, H['y1'] - 0.22, k['clearance'] + 0.27), (-(W / 2 - 0.2), H['y1'] - 0.22, k['clearance'] + 0.27)], 0.10, 0.12))
    if body is not None:
        for name, box in lamp_boxes(body).items():
            M.append(('cavity_' + name, box[0], box[1], box[2]))
    return M, H


def lamp_boxes(bm, depth=0.16):
    """Lamp cavities: a box per lamp zone and side, sized to the lamp's extent, running depth into the body."""
    zl = bm.faces.layers.int.get('lr_zone')
    out = {}
    for zid, nm in ((4, 'head'), (5, 'tail')):
        for side in (1, -1):
            vs = [v.co for f in bm.faces if f[zl] == zid and f.calc_center_median().x * side > 0 for v in f.verts]
            if not vs:
                continue
            x0, x1 = min(v.x for v in vs), max(v.x for v in vs)
            y0, y1 = min(v.y for v in vs), max(v.y for v in vs)
            z0, z1 = min(v.z for v in vs), max(v.z for v in vs)
            if zid == 4:
                path = [((x0 + x1) / 2, y0, (z0 + z1) / 2), ((x0 + x1) / 2, y0 + depth, (z0 + z1) / 2)]
            else:
                path = [((x0 + x1) / 2, y1, (z0 + z1) / 2), ((x0 + x1) / 2, y1 - depth, (z0 + z1) / 2)]
            out[f'{nm}_{"R" if side > 0 else "L"}'] = (path, (x1 - x0) + 0.02, (z1 - z0) + 0.02, (x0, x1, y0, y1, z0, z1))
    return {k: v[:3] for k, v in out.items()}


def build(spec, body=None):
    """name -> bmesh for every member (left / right as separate entries)."""
    M, H = members(spec, body)
    out = {}
    for k_, (name, path, w, h) in enumerate(M):
        bm = bmesh.new()
        tube(bm, path, w, h, up=(0, 0, 1) if name not in ('header', 'cowl') and 'crossmember' not in name else (0, 0, 1))
        bm.normal_update()
        side = '' if abs(path[0][0] + path[-1][0]) < 1e-6 and path[0][0] * path[-1][0] < 0 else ('_R' if path[0][0] > 0 else '_L')
        nm = name + ('' if name.startswith('cavity_') else side)
        out[nm] = bm
    return out, H


def mirror(spec, body=None, side=1, size=1.0):
    """Door mirror on the sail between the A-pillar line and the DLO front, just above the beltline.
    Returns {'housing', 'glass', 'stalk'} bmeshes and the mount point."""
    from . import package as PK
    preset, pkg = spec.get('preset', 'SALOON'), spec['package']
    H = PK.points(preset, pkg)
    k, S = H['k'], H['S']
    zs = k['belt'] + 0.07
    rake = math.tan(math.radians(k['ws_rake']))
    ya = H['cowl'][0] + max(0.0, zs - H['cowl'][1]) * rake
    ys = 0.5 * (ya + H['header'][0] + S['pillar_w']['a'] / 2)
    xb = S['width'] / 2 - 0.05
    if body is not None:
        cand = [v.co.x for v in body.verts if abs(v.co.y - ys) < 0.06 and abs(v.co.z - zs) < 0.06 and v.co.x > 0]
        if cand:
            xb = max(cand)
    s = size
    out = {}
    hb = bmesh.new()
    x0, x1 = xb + 0.06 * s, xb + 0.26 * s
    yc, zc = ys + 0.03 * s, zs + 0.05 * s
    tube(hb, [(x0, yc, zc), ((x0 + x1) / 2, yc, zc), (x1, yc, zc)], 0.09 * s, 0.13 * s, up=(0, 0, 1), scale=[0.8, 1.0, 0.95], soft=0.25, step=0.045 * s)
    out['housing'] = hb
    gb = bmesh.new()
    nx, nz = 4, 3
    gy = yc + 0.045 * s * 0.95 + 0.002
    vs = [[gb.verts.new((x0 + 0.015 * s + (x1 - x0 - 0.03 * s) * a / nx, gy, zc - 0.05 * s + 0.1 * s * b / nz)) for a in range(nx + 1)] for b in range(nz + 1)]
    for b in range(nz):
        for a in range(nx):
            gb.faces.new((vs[b][a], vs[b + 1][a], vs[b + 1][a + 1], vs[b][a + 1]))
    out['glass'] = gb
    sb = bmesh.new()
    tube(sb, [(xb - 0.02, ys, zs), (x0 + 0.01, yc, zc - 0.01)], 0.035 * s, 0.05 * s, up=(0, 0, 1), step=0.03 * s)
    out['stalk'] = sb
    if side < 0:
        for bm in out.values():
            for v in bm.verts:
                v.co.x = -v.co.x
            bmesh.ops.reverse_faces(bm, faces=bm.faces[:])
    for bm in out.values():
        bm.normal_update()
    return out, (xb * side, ys, zs)
