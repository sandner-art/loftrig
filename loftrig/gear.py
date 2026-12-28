# SPDX-License-Identifier: GPL-3.0-or-later
"""Loftrig 0.17: Armour, Helmets & Equipment (weapons + breacher shield) — quad-clean, parameterised, real-world scale.

Coordinate convention matches Loftrig:
  - Front / muzzle / face points along -Y
  - Symmetry across X = 0 (+X = right, -X = left)
  - Up along +Z, units in metres
"""
import math
import bmesh
from mathutils import Vector, Matrix

MAT_PRESETS = {
    'armour_tan':   ((0.46, 0.43, 0.34, 1.0), 0.15, 0.52),
    'armour_olive': ((0.24, 0.28, 0.20, 1.0), 0.18, 0.50),
    'armour_red':   ((0.42, 0.11, 0.09, 1.0), 0.30, 0.42),
    'armour_trim':  ((0.12, 0.13, 0.14, 1.0), 0.45, 0.40),
    'visor_cyan':   ((0.10, 0.55, 0.72, 1.0), 0.10, 0.08),
    'visor_amber':  ((0.78, 0.44, 0.08, 1.0), 0.10, 0.08),
    'visor_glass':  ((0.22, 0.36, 0.42, 1.0), 0.05, 0.06),
    'gunmetal':     ((0.14, 0.15, 0.17, 1.0), 0.80, 0.34),
    'gun_body':     ((0.22, 0.23, 0.24, 1.0), 0.55, 0.42),
    'grip_dark':    ((0.06, 0.06, 0.07, 1.0), 0.05, 0.78),
    'bronze':       ((0.45, 0.31, 0.16, 1.0), 0.65, 0.38),
}

def get_material(bpy, key):
    name = f"LR_Gear_{key}"
    m = bpy.data.materials.get(name)
    if m is not None:
        return m
    col, met, rough = MAT_PRESETS.get(key, ((0.5, 0.5, 0.5, 1.0), 0.2, 0.5))
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    bsdf = m.node_tree.nodes.get('Principled BSDF')
    if bsdf:
        bsdf.inputs['Base Color'].default_value = col
        bsdf.inputs['Metallic'].default_value = met
        bsdf.inputs['Roughness'].default_value = rough
        if key in ('visor_cyan', 'visor_amber') and 'Emission Color' in bsdf.inputs:
            bsdf.inputs['Emission Color'].default_value = col
            bsdf.inputs['Emission Strength'].default_value = 0.35
        if key == 'visor_glass' and 'Alpha' in bsdf.inputs:
            bsdf.inputs['Alpha'].default_value = 0.45
    return m

def _finish_bm(bm):
    bm.normal_update()
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.verts.ensure_lookup_table()
    bm.edges.ensure_lookup_table()
    bm.faces.ensure_lookup_table()
    return bm

def quad_grid_cap(bm, ring_verts, a, b, reverse=False):
    """Fill a closed loop of N = 2*(a + b) vertices with an (a x b) quad grid. Zero poles > 4, 100% quads."""
    n = len(ring_verts)
    assert n == 2 * (a + b), f"Expected {2*(a+b)} verts, got {n}"
    grid = [[None] * (a + 1) for _ in range(b + 1)]
    for i in range(a + 1):
        grid[0][i] = ring_verts[i]
    for j in range(1, b + 1):
        grid[j][a] = ring_verts[a + j]
    for i in range(a - 1, -1, -1):
        grid[b][i] = ring_verts[a + b + (a - i)]
    for j in range(b - 1, 0, -1):
        grid[j][0] = ring_verts[2 * a + b + (b - j)]
    p00, p10, p01, p11 = grid[0][0].co, grid[0][a].co, grid[b][0].co, grid[b][a].co
    for j in range(1, b):
        v = j / b
        for i in range(1, a):
            u = i / a
            c = ((1 - v) * grid[0][i].co + v * grid[b][i].co
                 + (1 - u) * grid[j][0].co + u * grid[j][a].co
                 - ((1 - u) * (1 - v) * p00 + u * (1 - v) * p10
                    + (1 - u) * v * p01 + u * v * p11))
            grid[j][i] = bm.verts.new(c)
    for j in range(b):
        for i in range(a):
            vs = [grid[j][i], grid[j][i + 1], grid[j + 1][i + 1], grid[j + 1][i]]
            if reverse:
                vs.reverse()
            bm.faces.new(vs)

def _ring_center_normal(pts):
    c = sum(pts, Vector()) / len(pts)
    n = Vector()
    m = len(pts)
    for i in range(m):
        n += (pts[i] - c).cross(pts[(i + 1) % m] - c)
    if n.length > 1e-12:
        n.normalize()
    return c, n

def loft_rings(rings, a=None, b=None, cap_start=True, cap_end=True, cap_bevel=0.18, cap_inset=0.18):
    """Build a closed quad tube from a list of 3D point rings (each of length N = 2*(a+b))."""
    bm = bmesh.new()
    n = len(rings[0])
    if a is None or b is None:
        a = n // 4
        b = (n // 2) - a
    all_rings = []
    def _add_bevel(pts, direction_sign):
        c, nrm = _ring_center_normal(pts)
        rad = sum((p - c).length for p in pts) / len(pts)
        step = rad * cap_bevel
        return [c + (p - c) * (1.0 - cap_inset) + nrm * (direction_sign * step) for p in pts]
    if cap_start and len(rings) >= 2:
        c0, n0 = _ring_center_normal(rings[0])
        c1, _ = _ring_center_normal(rings[1])
        sgn = 1.0 if n0.dot(c0 - c1) >= 0 else -1.0
        all_rings.append(_add_bevel(rings[0], sgn))
    # Add crisp hard-surface support loops 8% from start and end (keeps subdiv2 dihedral GREEN ~35-55 deg, no pillowing)
    if len(rings) >= 2:
        r_s = [a_ + (b_ - a_) * 0.10 for a_, b_ in zip(rings[0], rings[1])]
        r_e = [b_ + (a_ - b_) * 0.10 for a_, b_ in zip(rings[-2], rings[-1])]
        all_rings.append(rings[0])
        all_rings.append(r_s)
        for r in rings[1:-1]:
            all_rings.append(r)
        all_rings.append(r_e)
        all_rings.append(rings[-1])
    else:
        for r in rings:
            all_rings.append(r)
    if cap_end and len(rings) >= 2:
        c0, n0 = _ring_center_normal(rings[-1])
        c1, _ = _ring_center_normal(rings[-2])
        sgn = 1.0 if n0.dot(c0 - c1) >= 0 else -1.0
        all_rings.append(_add_bevel(rings[-1], sgn))
    vrings = [[bm.verts.new(p) for p in r] for r in all_rings]
    for k in range(len(vrings) - 1):
        r0, r1 = vrings[k], vrings[k + 1]
        for i in range(n):
            j = (i + 1) % n
            bm.faces.new([r0[i], r0[j], r1[j], r1[i]])
    if cap_start:
        quad_grid_cap(bm, vrings[0], a, b, reverse=True)
    if cap_end:
        quad_grid_cap(bm, vrings[-1], a, b, reverse=False)
    return _finish_bm(bm)

def chamfer_rect_2d(w, h, ch=0.15, a=3, b=3):
    """Return 2*(a+b) 2D points around a symmetric chamfered rectangle of width w, height h."""
    hw, hh = 0.5 * w, 0.5 * h
    c = min(ch, 0.42 * min(hw, hh))
    def lerp(p0, p1, t):
        return (p0[0] + (p1[0] - p0[0]) * t, p0[1] + (p1[1] - p0[1]) * t)
    def side_pts(p_start, p_c0, p_c1, p_end, count):
        segs = [(p_start, p_c0), (p_c0, p_c1), (p_c1, p_end)]
        lens = [math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in segs]
        tot = sum(lens)
        out = []
        for k in range(count):
            d = (k / count) * tot
            acc = 0.0
            for (p, q), L in zip(segs, lens):
                if d <= acc + L + 1e-12 or L < 1e-12:
                    t = 0.0 if L < 1e-12 else max(0.0, min(1.0, (d - acc) / L))
                    out.append(lerp(p, q, t))
                    break
                acc += L
        return out
    bl = (-hw + 0.5 * c, -hh + 0.5 * c)
    br = (hw - 0.5 * c, -hh + 0.5 * c)
    tr = (hw - 0.5 * c, hh - 0.5 * c)
    tl = (-hw + 0.5 * c, hh - 0.5 * c)
    pts = []
    pts += side_pts(bl, (-hw + c, -hh), (hw - c, -hh), br, a)
    pts += side_pts(br, (hw, -hh + c), (hw, hh - c), tr, b)
    pts += side_pts(tr, (hw - c, hh), (-hw + c, hh), tl, a)
    pts += side_pts(tl, (-hw, hh - c), (-hw, -hh + c), bl, b)
    return pts

def circle_2d(rx, ry, a=3, b=3):
    n = 2 * (a + b)
    return [(rx * math.cos(-0.75 * math.pi + 2.0 * math.pi * k / n),
             ry * math.sin(-0.75 * math.pi + 2.0 * math.pi * k / n)) for k in range(n)]

def make_bevelled_slab_y(slices, ch=0.15, a=3, b=3, cap_bevel=0.16, cap_inset=0.16):
    rings = []
    for sl in slices:
        if len(sl) == 5:
            y, w, h, zc, c_ov = sl
        else:
            y, w, h, zc = sl
            c_ov = ch
        pts2 = chamfer_rect_2d(w, h, ch=c_ov, a=a, b=b)
        rings.append([Vector((px, y, zc + pz)) for px, pz in pts2])
    return loft_rings(rings, a=a, b=b, cap_start=True, cap_end=True, cap_bevel=cap_bevel, cap_inset=cap_inset)

def make_thick_grid_shell(pts_grid, thickness, bevel_frac=0.35):
    """Build a closed, manifold, bevel-rimmed quad shell from an open 2D grid pts_grid[nv+1][nu+1]."""
    nv = len(pts_grid) - 1
    nu = len(pts_grid[0]) - 1
    nrms = [[Vector() for _ in range(nu + 1)] for _ in range(nv + 1)]
    for j in range(nv + 1):
        for i in range(nu + 1):
            du = pts_grid[j][min(i + 1, nu)] - pts_grid[j][max(i - 1, 0)]
            dv = pts_grid[min(j + 1, nv)][i] - pts_grid[max(j - 1, 0)][i]
            n = du.cross(dv)
            nrms[j][i] = n.normalized() if n.length > 1e-12 else Vector((0, -1, 0))
    bm = bmesh.new()
    outer = [[bm.verts.new(pts_grid[j][i]) for i in range(nu + 1)] for j in range(nv + 1)]
    inner = [[bm.verts.new(pts_grid[j][i] - nrms[j][i] * thickness) for i in range(nu + 1)] for j in range(nv + 1)]
    for j in range(nv):
        for i in range(nu):
            bm.faces.new([outer[j][i], outer[j][i + 1], outer[j + 1][i + 1], outer[j + 1][i]])
            bm.faces.new([inner[j][i], inner[j + 1][i], inner[j + 1][i + 1], inner[j][i + 1]])
    perim_idx = []
    for i in range(nu): perim_idx.append((0, i))
    for j in range(nv): perim_idx.append((j, nu))
    for i in range(nu, 0, -1): perim_idx.append((nv, i))
    for j in range(nv, 0, -1): perim_idx.append((j, 0))
    mid_verts = []
    m = len(perim_idx)
    for j, i in perim_idx:
        ji = 1 if j == 0 else (nv - 1 if j == nv else j)
        ii = 1 if i == 0 else (nu - 1 if i == nu else i)
        out_dir = pts_grid[j][i] - pts_grid[ji][ii]
        out_dir -= nrms[j][i] * out_dir.dot(nrms[j][i])
        if out_dir.length > 1e-12:
            out_dir.normalize()
        mid_co = pts_grid[j][i] - nrms[j][i] * (0.5 * thickness) + out_dir * (bevel_frac * thickness)
        mid_verts.append(bm.verts.new(mid_co))
    for k in range(m):
        k2 = (k + 1) % m
        j0, i0 = perim_idx[k]
        j1, i1 = perim_idx[k2]
        bm.faces.new([outer[j0][i0], mid_verts[k], mid_verts[k2], outer[j1][i1]])
        bm.faces.new([mid_verts[k], inner[j0][i0], inner[j1][i1], mid_verts[k2]])
    return _finish_bm(bm)

def make_torus_frame(inner_pts, outer_pts, y_front, y_back, bevel=0.004, radial_rings=2):
    """Build a closed manifold quad frame (genus 1) between inner_pts and outer_pts in (X, Z), extruded along Y."""
    m = len(inner_pts)
    assert len(outer_pts) == m
    bm = bmesh.new()
    th = abs(y_back - y_front)
    bev = min(bevel, 0.35 * th)
    yf, yb = min(y_front, y_back), max(y_front, y_back)
    sec = []
    bt = 0.08
    for k in range(radial_rings + 1):
        t = bt + (1.0 - 2.0 * bt) * (k / radial_rings)
        sec.append((t, yf))
    sec.append((1.0, yf + bev))
    sec.append((1.0, yb - bev))
    for k in range(radial_rings + 1):
        t = (1.0 - bt) - (1.0 - 2.0 * bt) * (k / radial_rings)
        sec.append((t, yb))
    sec.append((0.0, yb - bev))
    sec.append((0.0, yf + bev))
    ns = len(sec)
    verts = []
    for i in range(m):
        ix, iz = inner_pts[i]
        ox, oz = outer_pts[i]
        verts.append([bm.verts.new(Vector((ix + (ox - ix) * t, y, iz + (oz - iz) * t))) for t, y in sec])
    for i in range(m):
        i2 = (i + 1) % m
        for s in range(ns):
            s2 = (s + 1) % ns
            bm.faces.new([verts[i][s], verts[i2][s], verts[i2][s2], verts[i][s2]])
    return _finish_bm(bm)

def make_dome_shell(dome_fn, m=4, skirt_rings=6, thickness=0.014, bevel_frac=0.35):
    """Build a closed thickened helmet dome using a spherified-cube (2m x 2m) crown grid plus skirt rings.
    Spherified cube keeps every crown quad angle in ~65-125 deg (0 concave corners, max valence 5)."""
    g = 2 * m
    crown_uv = [[(-1.0 + 2.0 * i / g, -1.0 + 2.0 * j / g) for i in range(g + 1)] for j in range(g + 1)]

    def cube_to_hemi(u, v):
        # Project (u, v, 1.0) onto unit hemisphere: corners sit at 120 deg, never 180 deg!
        inv = 1.0 / math.sqrt(u * u + v * v + 1.0)
        sx, sy, sz = u * inv, v * inv, inv
        r_xy = math.hypot(sx, sy)
        phi = math.acos(max(-1.0, min(1.0, sz)))  # 0 at apex, ~0.955 rad at corners, ~0.785 rad at edge mids
        theta = math.atan2(sx, -sy) if r_xy > 1e-12 else 0.0
        return phi, theta

    c_out = [[dome_fn(*cube_to_hemi(*crown_uv[j][i]), 0.0) for i in range(g + 1)] for j in range(g + 1)]
    perim_coords = []
    for i in range(g): perim_coords.append((0, i))
    for j in range(g): perim_coords.append((j, g))
    for i in range(g, 0, -1): perim_coords.append((g, i))
    for j in range(g, 0, -1): perim_coords.append((j, 0))
    np_ = len(perim_coords)

    skirt_out = []
    for k in range(1, skirt_rings + 1):
        s = k / skirt_rings
        skirt_out.append([dome_fn(*cube_to_hemi(*crown_uv[j][i]), s) for j, i in perim_coords])

    bm_tmp = bmesh.new()
    vc = [[bm_tmp.verts.new(c_out[j][i]) for i in range(g + 1)] for j in range(g + 1)]
    for j in range(g):
        for i in range(g):
            bm_tmp.faces.new([vc[j][i], vc[j][i + 1], vc[j + 1][i + 1], vc[j + 1][i]])
    vs_rings = [[vc[j][i] for j, i in perim_coords]] + [[bm_tmp.verts.new(p) for p in ring] for ring in skirt_out]
    for k in range(len(vs_rings) - 1):
        r0, r1 = vs_rings[k], vs_rings[k + 1]
        for idx in range(np_):
            idx2 = (idx + 1) % np_
            bm_tmp.faces.new([r0[idx], r0[idx2], r1[idx2], r1[idx]])
    bm_tmp.normal_update()
    bmesh.ops.recalc_face_normals(bm_tmp, faces=bm_tmp.faces)
    bm_tmp.normal_update()
    c_nrm = [[vc[j][i].normal.copy() for i in range(g + 1)] for j in range(g + 1)]
    s_nrm = [[v.normal.copy() for v in ring] for ring in vs_rings[1:]]
    bm_tmp.free()

    bm = bmesh.new()
    oc = [[bm.verts.new(c_out[j][i]) for i in range(g + 1)] for j in range(g + 1)]
    ic = [[bm.verts.new(c_out[j][i] - c_nrm[j][i] * thickness) for i in range(g + 1)] for j in range(g + 1)]
    for j in range(g):
        for i in range(g):
            bm.faces.new([oc[j][i], oc[j][i + 1], oc[j + 1][i + 1], oc[j + 1][i]])
            bm.faces.new([ic[j][i], ic[j + 1][i], ic[j + 1][i + 1], ic[j][i + 1]])
    os_rings = [[oc[j][i] for j, i in perim_coords]]
    is_rings = [[ic[j][i] for j, i in perim_coords]]
    for ring, nring in zip(skirt_out, s_nrm):
        os_rings.append([bm.verts.new(p) for p in ring])
        is_rings.append([bm.verts.new(p - n * thickness) for p, n in zip(ring, nring)])
    for k in range(len(os_rings) - 1):
        ro0, ro1 = os_rings[k], os_rings[k + 1]
        ri0, ri1 = is_rings[k], is_rings[k + 1]
        for idx in range(np_):
            idx2 = (idx + 1) % np_
            bm.faces.new([ro0[idx], ro0[idx2], ro1[idx2], ro1[idx]])
            bm.faces.new([ri0[idx], ri1[idx], ri1[idx2], ri0[idx2]])
    ro_end, ro_prev, ri_end = os_rings[-1], os_rings[-2], is_rings[-1]
    mid_rim = []
    for idx in range(np_):
        tang = ro_end[idx].co - ro_prev[idx].co
        if tang.length > 1e-12:
            tang.normalize()
        mid_rim.append(bm.verts.new(0.5 * (ro_end[idx].co + ri_end[idx].co) + tang * (bevel_frac * thickness)))
    for idx in range(np_):
        idx2 = (idx + 1) % np_
        bm.faces.new([ro_end[idx], ro_end[idx2], mid_rim[idx2], mid_rim[idx]])
        bm.faces.new([mid_rim[idx], mid_rim[idx2], ri_end[idx2], ri_end[idx]])
    return _finish_bm(bm)

def build_helmet_parts(preset='TACTICAL', width=0.23, depth=0.26, visor_height=0.062,
                       brim_flare=0.018, respirator=True, side_pods=True):
    heavy = (preset == 'HEAVY')
    parts = {}
    base_mat = 'armour_red' if heavy else 'armour_olive'
    visor_mat = 'visor_amber' if heavy else 'visor_cyan'
    rx, ry = 0.5 * width, 0.5 * depth
    crown_h = 0.135 if not heavy else 0.142
    z_eq = 0.135
    th = 0.016 if heavy else 0.012
    def helmet_dome(phi, theta, s):
        c_front = math.cos(theta)
        if s <= 0.0:
            rad_xy = math.sin(phi)
            z = z_eq + crown_h * math.cos(phi)
            if heavy:
                z += math.exp(-((math.sin(theta) * rad_xy) / 0.18) ** 2) * (0.014 * math.sin(phi))
            return Vector((rx * rad_xy * math.sin(theta), -ry * rad_xy * math.cos(theta), z))
        # First 35% of skirt smoothly completes the hemisphere down to equator (phi -> pi/2);
        # remaining 65% drops down into the flared brim & brow opening.
        if s <= 0.35:
            t = s / 0.35
            phi_cur = phi + (0.5 * math.pi - phi) * t
            rad_xy = math.sin(phi_cur)
            z = z_eq + crown_h * math.cos(phi_cur)
            return Vector((rx * rad_xy * math.sin(theta), -ry * rad_xy * math.cos(theta), z))
        sb = (s - 0.35) / 0.65
        drop_front = 0.008 if not heavy else 0.022
        drop_side = 0.102 if not heavy else 0.114
        drop_rear = 0.112 if not heavy else 0.122
        w_f = max(0.0, c_front) ** 1.6
        w_r = max(0.0, -c_front) ** 1.6
        w_s = max(0.0, 1.0 - w_f - w_r)
        drop = w_f * drop_front + w_s * drop_side + w_r * drop_rear
        flare = brim_flare * (sb ** 1.7) * (0.25 * w_f + 1.0 * w_s + 1.15 * w_r)
        if heavy:
            flare += 0.016 * w_f * (sb ** 1.2)
        return Vector(((rx + flare) * math.sin(theta), -(ry + flare) * math.cos(theta), z_eq - drop * sb))
    parts['Shell'] = (make_dome_shell(helmet_dome, m=4, skirt_rings=6, thickness=th, bevel_frac=0.35), base_mat)
    nu_v, nv_v = 12, 5
    vh = visor_height * (0.72 if heavy else 1.0)
    z_vtop = z_eq - (0.018 if heavy else 0.006)
    z_vbot = z_vtop - vh
    ang_span = math.radians(52.0 if heavy else 62.0)
    vgrid = []
    for j in range(nv_v + 1):
        fv = j / nv_v
        z = z_vbot + (z_vtop - z_vbot) * fv
        bulge = 0.99 + 0.03 * (1.0 - fv)
        vgrid.append([Vector((rx * bulge * math.sin((-1.0 + 2.0 * i / nu_v) * ang_span),
                              -ry * bulge * math.cos((-1.0 + 2.0 * i / nu_v) * ang_span), z)) for i in range(nu_v + 1)])
    parts['Visor'] = (make_thick_grid_shell(vgrid, 0.008, bevel_frac=0.30), visor_mat)
    nu_c, nv_c = 12, 5
    z_ctop, z_cbot = z_vbot + 0.006, 0.018
    ang_c = math.radians(66.0 if heavy else 58.0)
    cgrid = []
    for j in range(nv_c + 1):
        fv = j / nv_c
        z = z_cbot + (z_ctop - z_cbot) * fv
        taper_x = 0.68 + 0.28 * fv
        taper_y = 0.88 + 0.12 * fv + (0.06 * (1.0 - fv) if heavy else 0.0)
        cgrid.append([Vector((rx * taper_x * math.sin((-1.0 + 2.0 * i / nu_c) * ang_c),
                              -ry * taper_y * math.cos((-1.0 + 2.0 * i / nu_c) * ang_c), z)) for i in range(nu_c + 1)])
    parts['ChinGuard'] = (make_thick_grid_shell(cgrid, 0.012 if heavy else 0.010, bevel_frac=0.35),
                          base_mat if heavy else 'armour_trim')
    if respirator:
        snout_y0 = -ry * (0.98 if heavy else 0.92)
        snout_len = 0.048 if not heavy else 0.040
        snout_w = 0.072 if not heavy else 0.088
        snout_h = 0.056 if not heavy else 0.052
        zc_s = 0.056
        slices = [
            (snout_y0 - snout_len, snout_w * 0.72, snout_h * 0.76, zc_s - 0.006, 0.010),
            (snout_y0 - snout_len * 0.65, snout_w * 0.96, snout_h * 0.96, zc_s - 0.003, 0.012),
            (snout_y0, snout_w * 1.05, snout_h * 1.04, zc_s + 0.002, 0.012),
            (snout_y0 + 0.032, snout_w * 0.95, snout_h * 0.95, zc_s + 0.004, 0.010),
        ]
        parts['Respirator'] = (make_bevelled_slab_y(slices, a=3, b=3, cap_bevel=0.16, cap_inset=0.16), 'armour_trim')
    if side_pods:
        for side, tag in ((1.0, 'R'), (-1.0, 'L')):
            if not heavy:
                base_c = Vector((side * 0.056, -ry * 0.86, 0.048))
                axis = Vector((side * 0.55, -0.78, -0.26)).normalized()
                u_ax = Vector((0, 0, 1)).cross(axis).normalized()
                v_ax = axis.cross(u_ax).normalized()
                r_pod = 0.024
                rings = [[base_c + axis * dist + u_ax * px + v_ax * py for px, py in circle_2d(rad, rad, a=3, b=3)]
                         for dist, rad in ((0.0, r_pod * 0.88), (0.012, r_pod), (0.040, r_pod), (0.048, r_pod * 0.86))]
                parts[f'FilterPod_{tag}'] = (loft_rings(rings, a=3, b=3, cap_bevel=0.18, cap_inset=0.18), 'armour_trim')
            else:
                base_c = Vector((side * (rx + 0.002), -0.005, z_eq - 0.032))
                axis, u_ax, v_ax = Vector((side, 0.0, 0.0)), Vector((0.0, 1.0, 0.0)), Vector((0.0, 0.0, 1.0))
                rings = [[base_c + axis * dist + u_ax * px + v_ax * pz for px, pz in chamfer_rect_2d(2 * rw, 2 * rh, ch=0.014, a=3, b=3)]
                         for dist, rw, rh in ((-0.008, 0.038, 0.044), (0.006, 0.040, 0.046), (0.026, 0.034, 0.038), (0.034, 0.026, 0.030))]
                parts[f'EarPod_{tag}'] = (loft_rings(rings, a=3, b=3, cap_bevel=0.18, cap_inset=0.18), 'armour_trim')
    return parts

def build_cuirass_parts(preset='MEDIUM', chest_width=0.40, torso_height=0.44, plate_thickness=0.016):
    heavy = (preset == 'HEAVY')
    parts = {}
    base_mat = 'armour_red' if heavy else 'armour_olive'
    trim_mat = 'armour_trim'
    cw = chest_width * (1.18 if heavy else 1.0)
    cd = 0.28 if heavy else 0.24
    th = plate_thickness * (1.35 if heavy else 1.0)
    torso_stations = [
        (0.00, cw * 0.74, cd * 0.80, 0.005), (0.18, cw * 0.78, cd * 0.84, 0.000),
        (0.45, cw * 0.90, cd * 0.94, -0.008), (0.75, cw * 1.00, cd * 1.00, -0.010),
        (0.92, cw * 0.92, cd * 0.86, -0.004), (1.00, cw * 0.74, cd * 0.68, 0.005),
    ]
    rings = [[Vector((px, yc + py, fz * torso_height)) for px, py in chamfer_rect_2d(w, d, ch=0.048 if heavy else 0.055, a=4, b=3)]
             for fz, w, d, yc in torso_stations]
    parts['TorsoCore'] = (loft_rings(rings, a=4, b=3, cap_bevel=0.14, cap_inset=0.14), trim_mat)
    nu, nv = 10, 8
    fgrid = []
    for j in range(nv + 1):
        fv = j / nv
        z = torso_height * (0.30 + 0.62 * fv)
        wf = 0.64 + 0.38 * math.sin(fv * math.pi * 0.78)
        row = []
        for i in range(nu + 1):
            fu = -1.0 + 2.0 * (i / nu)
            x = (0.5 * cw * 0.94 * wf) * fu
            wrap = 0.055 * (fu * fu)
            ridge = (0.022 if heavy else 0.016) * (1.0 - min(1.0, abs(fu) * 1.25)) * math.sin(fv * math.pi)
            y = -0.5 * cd * (1.04 + 0.10 * math.sin(fv * math.pi)) + wrap * 0.72 - ridge - 0.018
            row.append(Vector((x, y, z)))
        fgrid.append(row)
    parts['ChestPlate'] = (make_thick_grid_shell(fgrid, th, bevel_frac=0.35), base_mat)
    bgrid = []
    for j in range(nv + 1):
        fv = j / nv
        z = torso_height * (0.25 + 0.65 * fv)
        wf = 0.68 + 0.30 * math.sin(fv * math.pi * 0.75)
        row = []
        for i in range(nu + 1):
            fu = -1.0 + 2.0 * (i / nu)
            x = (0.5 * cw * 0.88 * wf) * fu
            wrap = -0.045 * (fu * fu)
            bulk = (0.045 if heavy else 0.020) * math.sin(fv * math.pi)
            y = 0.5 * cd * (1.02 + 0.08 * math.sin(fv * math.pi)) + wrap * 0.72 + bulk + 0.014
            row.append(Vector((x, y, z)))
        bgrid.append(row)
    parts['BackPlate'] = (make_thick_grid_shell(bgrid, th * 1.15, bevel_frac=0.35), base_mat)
    nu_g, nv_g = 14, 4
    z_g0, z_g1 = torso_height * 0.91, torso_height * (1.10 if heavy else 1.05)
    rx_g, ry_g = cw * (0.34 if heavy else 0.30), cd * (0.48 if heavy else 0.44)
    ggrid = []
    for j in range(nv_g + 1):
        fv = j / nv_g
        z = z_g0 + (z_g1 - z_g0) * fv
        flare = 1.0 - 0.12 * fv
        row = []
        for i in range(nu_g + 1):
            ang = (-1.0 + 2.0 * (i / nu_g)) * math.radians(155.0)
            dip = 0.022 * max(0.0, -math.cos(ang)) * fv
            row.append(Vector((rx_g * flare * math.sin(ang), ry_g * flare * math.cos(ang), z - dip)))
        ggrid.append(row)
    parts['Collar'] = (make_thick_grid_shell(ggrid, th * 0.85, bevel_frac=0.35), trim_mat if not heavy else base_mat)
    b_rings = [[Vector((px, py, fz * torso_height)) for px, py in chamfer_rect_2d(cw * 0.78 * sc, cd * 0.84 * sc, ch=0.045, a=4, b=3)]
               for fz, sc in ((-0.03, 0.98), (0.02, 1.04), (0.08, 1.04), (0.11, 0.98))]
    parts['Belt'] = (loft_rings(b_rings, a=4, b=3, cap_bevel=0.14, cap_inset=0.14), trim_mat)
    if not heavy:
        for side, tag in ((1.0, 'R'), (-1.0, 'L')):
            for idx, xoff in enumerate((0.065, 0.135)):
                px, py = side * xoff, -0.5 * cd * 0.88 + 0.012 * idx
                sl = [(py - 0.038, 0.052, 0.082, 0.035, 0.008), (py - 0.018, 0.056, 0.086, 0.035, 0.008), (py + 0.012, 0.054, 0.084, 0.035, 0.008)]
                bm_p = make_bevelled_slab_y(sl, a=3, b=3, cap_bevel=0.16, cap_inset=0.16)
                bmesh.ops.translate(bm_p, verts=bm_p.verts, vec=Vector((px, 0.0, 0.0)))
                parts[f'Pouch_{tag}{idx+1}'] = (bm_p, 'armour_tan')
    return parts

def build_pauldron_parts(preset='MEDIUM', radius=0.115, flare=0.025, thickness=0.014, layered_trim=True):
    heavy = (preset == 'HEAVY')
    parts = {}
    base_mat = 'armour_red' if heavy else 'armour_olive'
    r = radius * (1.28 if heavy else 1.0)
    th = thickness * (1.45 if heavy else 1.0)
    nu, nv = 10, 8
    for side, tag in ((1.0, 'R'), (-1.0, 'L')):
        grid = []
        for j in range(nv + 1):
            fv = j / nv
            phi = math.radians(12.0 + fv * (102.0 if heavy else 88.0))
            fl = flare * (fv ** 1.8)
            row = []
            for i in range(nu + 1):
                ang = (-1.0 + 2.0 * (i / nu)) * math.radians(78.0 if heavy else 68.0)
                rad_h = (r + fl) * math.sin(phi)
                row.append(Vector((side * (rad_h * math.cos(ang * 0.45) * 0.92 + 0.015),
                                   (r + fl) * 0.95 * math.sin(ang) * math.sin(phi),
                                   (r * 0.92) * math.cos(phi))))
            grid.append(row)
        parts[f'Pauldron_{tag}'] = (make_thick_grid_shell(grid, th, bevel_frac=0.35), base_mat)
        if layered_trim:
            tgrid = []
            for j in range(4):
                fv = 0.72 + 0.28 * (j / 3.0)
                phi = math.radians(12.0 + fv * (102.0 if heavy else 88.0))
                fl = flare * (fv ** 1.8) + 0.008
                row = []
                for i in range(nu + 1):
                    ang = (-1.0 + 2.0 * (i / nu)) * math.radians(76.0 if heavy else 66.0)
                    rad_h = (r + fl) * math.sin(phi)
                    row.append(Vector((side * (rad_h * math.cos(ang * 0.45) * 0.92 + 0.015),
                                       (r + fl) * 0.95 * math.sin(ang) * math.sin(phi),
                                       (r * 0.92) * math.cos(phi))))
                tgrid.append(row)
            parts[f'PauldronTrim_{tag}'] = (make_thick_grid_shell(tgrid, th * 0.75, bevel_frac=0.35), 'armour_trim')
    return parts

def build_bracer_parts(preset='MEDIUM', length=0.25, radius=0.055, cuff_flare=0.014, thickness=0.010):
    heavy = (preset == 'HEAVY')
    parts = {}
    base_mat = 'armour_red' if heavy else 'armour_olive'
    r = radius * (1.28 if heavy else 1.0)
    th = thickness * (1.4 if heavy else 1.0)
    nu, nv = 12, 8
    for side, tag in ((1.0, 'R'), (-1.0, 'L')):
        grid = []
        for j in range(nv + 1):
            fv = j / nv
            z = fv * length
            rad = r * (0.76 + 0.28 * fv) + cuff_flare * ((1.0 - fv) ** 3) + cuff_flare * 1.15 * (fv ** 3)
            row = []
            for i in range(nu + 1):
                ang = (-1.0 + 2.0 * (i / nu)) * math.radians(132.0 if heavy else 122.0)
                z_ext = 0.024 * (fv ** 2) * max(0.0, math.cos(ang))
                row.append(Vector((side * rad * math.cos(ang), rad * 1.06 * math.sin(ang), z + z_ext)))
            grid.append(row)
        parts[f'Bracer_{tag}'] = (make_thick_grid_shell(grid, th, bevel_frac=0.35), base_mat)
    return parts

def build_greave_parts(preset='MEDIUM', length=0.38, radius=0.072, ankle_flare=0.018, thickness=0.012):
    heavy = (preset == 'HEAVY')
    parts = {}
    base_mat = 'armour_red' if heavy else 'armour_olive'
    r = radius * (1.28 if heavy else 1.0)
    th = thickness * (1.45 if heavy else 1.0)
    nu, nv = 12, 9
    for side, tag in ((1.0, 'R'), (-1.0, 'L')):
        grid = []
        for j in range(nv + 1):
            fv = j / nv
            z = fv * length
            rad = r * (0.80 + 0.26 * math.sin(fv * math.pi * 0.85)) + ankle_flare * ((1.0 - fv) ** 2.6)
            row = []
            for i in range(nu + 1):
                ang = (-1.0 + 2.0 * (i / nu)) * math.radians(125.0 if heavy else 112.0)
                ridge = (0.014 if heavy else 0.010) * max(0.0, math.cos(ang)) ** 2
                row.append(Vector((rad * 0.94 * math.sin(ang), -(rad + ridge) * math.cos(ang), z)))
            grid.append(row)
        parts[f'Greave_{tag}'] = (make_thick_grid_shell(grid, th, bevel_frac=0.35), base_mat)
        kgrid = []
        nu_k, nv_k = 8, 6
        kr = r * (0.98 if heavy else 0.88)
        kh = 0.115 if heavy else 0.098
        for j in range(nv_k + 1):
            fv = j / nv_k
            z = length + 0.010 + (fv - 0.5) * kh
            rad_k = kr * (0.92 + 0.18 * math.sin(fv * math.pi))
            kgrid.append([Vector((rad_k * math.sin((-1.0 + 2.0 * i / nu_k) * math.radians(64.0)),
                                  -rad_k * math.cos((-1.0 + 2.0 * i / nu_k) * math.radians(64.0)) - 0.014, z))
                          for i in range(nu_k + 1)])
        parts[f'KneePad_{tag}'] = (make_thick_grid_shell(kgrid, th * 0.95, bevel_frac=0.35),
                                   base_mat if heavy else 'armour_trim')
    return parts

def build_rifle_parts(length=0.80, receiver_chunkiness=1.0, barrel_length=0.28, top_rail=True):
    parts = {}
    sc = length / 0.80
    ch = receiver_chunkiness
    rw, rh, zc = 0.056 * ch, 0.082 * ch, 0.0
    y_rec_f, y_rec_r = -0.14 * sc, 0.16 * sc
    y_hg_f = y_rec_f - barrel_length * 0.72
    y_muz = y_rec_f - barrel_length
    y_stk_r = y_rec_r + 0.22 * sc
    parts['Receiver'] = (make_bevelled_slab_y([
        (y_rec_f, rw * 0.92, rh * 0.90, zc + 0.002, 0.010), (y_rec_f + 0.03 * sc, rw, rh, zc, 0.012),
        (0.0, rw * 1.04, rh * 1.02, zc, 0.012), (y_rec_r - 0.04 * sc, rw, rh * 0.96, zc + 0.002, 0.012),
        (y_rec_r, rw * 0.90, rh * 0.86, zc + 0.004, 0.010),
    ], a=3, b=3, cap_bevel=0.14, cap_inset=0.14), 'gun_body')
    parts['Handguard'] = (make_bevelled_slab_y([
        (y_hg_f, rw * 0.76, rh * 0.68, zc + 0.009, 0.009), (y_hg_f + 0.03 * sc, rw * 0.88, rh * 0.84, zc + 0.004, 0.012),
        (y_rec_f - 0.02 * sc, rw * 0.94, rh * 0.90, zc + 0.002, 0.012), (y_rec_f + 0.01 * sc, rw * 0.90, rh * 0.86, zc + 0.002, 0.010),
    ], a=3, b=3, cap_bevel=0.14, cap_inset=0.14), 'gun_body')
    br, bz = 0.013 * math.sqrt(ch), zc + 0.010
    b_rings = [[Vector((px, y, bz + pz)) for px, pz in circle_2d(rad, rad, a=3, b=3)]
               for y, rad in ((y_muz, br * 1.35), (y_muz + 0.012, br * 1.50), (y_muz + 0.048, br * 1.48),
                              (y_muz + 0.056, br * 1.0), (y_hg_f + 0.02, br * 1.05))]
    parts['Barrel'] = (loft_rings(b_rings, a=3, b=3, cap_bevel=0.16, cap_inset=0.16), 'gunmetal')
    if top_rail:
        y_rf, y_rr, z_rail = y_hg_f + 0.015 * sc, y_rec_r - 0.015 * sc, zc + 0.5 * rh - 0.001
        parts['TopRail'] = (make_bevelled_slab_y([
            (y_rf, 0.022, 0.014, z_rail, 0.004), (0.5 * (y_rf + y_rr), 0.022, 0.014, z_rail, 0.004), (y_rr, 0.022, 0.014, z_rail, 0.004),
        ], a=2, b=2, cap_bevel=0.18, cap_inset=0.18), 'gunmetal')
    mag_top = Vector((0.0, y_rec_f + 0.065 * sc, zc - 0.5 * rh + 0.008))
    mag_dir = Vector((0.0, -0.14, -1.0)).normalized()
    mag_u, mag_v = Vector((1.0, 0.0, 0.0)), mag_dir.cross(Vector((1.0, 0.0, 0.0))).normalized()
    mag_len = 0.165 * sc
    m_rings = [[mag_top + mag_dir * (f * mag_len) + mag_u * px + mag_v * py for px, py in chamfer_rect_2d(wm, dm, ch=0.006, a=2, b=3)]
               for f, wm, dm in ((0.0, 0.032 * ch, 0.062), (0.5, 0.032 * ch, 0.062), (0.90, 0.034 * ch, 0.066), (1.0, 0.038 * ch, 0.072))]
    parts['Magazine'] = (loft_rings(m_rings, a=2, b=3, cap_bevel=0.15, cap_inset=0.15), 'gunmetal')
    g_top = Vector((0.0, y_rec_r - 0.055 * sc, zc - 0.5 * rh + 0.008))
    g_dir = Vector((0.0, 0.34, -0.94)).normalized()
    g_u, g_v = Vector((1.0, 0.0, 0.0)), g_dir.cross(Vector((1.0, 0.0, 0.0))).normalized()
    g_len = 0.115 * sc
    g_rings = [[g_top + g_dir * (f * g_len) + g_u * px + g_v * py for px, py in chamfer_rect_2d(wg, dg, ch=0.007, a=2, b=2)]
               for f, wg, dg in ((0.0, 0.030 * ch, 0.046), (0.45, 0.033 * ch, 0.050), (0.85, 0.034 * ch, 0.052), (1.0, 0.036 * ch, 0.055))]
    parts['PistolGrip'] = (loft_rings(g_rings, a=2, b=2, cap_bevel=0.15, cap_inset=0.15), 'grip_dark')
    tg_y0, tg_y1 = y_rec_r - 0.135 * sc, y_rec_r - 0.060 * sc
    tg_z1 = zc - 0.5 * rh + 0.004
    tg_z0 = tg_z1 - 0.042 * sc
    bm_tg = make_torus_frame(
        chamfer_rect_2d(tg_y1 - tg_y0 - 0.016, tg_z1 - tg_z0 - 0.014, ch=0.005, a=3, b=2),
        chamfer_rect_2d(tg_y1 - tg_y0, tg_z1 - tg_z0, ch=0.007, a=3, b=2),
        -0.010, 0.010, bevel=0.0025, radial_rings=1)
    bmesh.ops.rotate(bm_tg, verts=bm_tg.verts, cent=Vector(), matrix=Matrix.Rotation(0.5 * math.pi, 3, 'Z'))
    bmesh.ops.translate(bm_tg, verts=bm_tg.verts, vec=Vector((0.0, 0.5 * (tg_y0 + tg_y1), 0.5 * (tg_z0 + tg_z1))))
    parts['TriggerGuard'] = (_finish_bm(bm_tg), 'gunmetal')
    parts['Stock'] = (make_bevelled_slab_y([
        (y_rec_r - 0.01 * sc, rw * 0.84, rh * 0.78, zc + 0.002, 0.010), (y_rec_r + 0.05 * sc, rw * 0.78, rh * 0.86, zc - 0.004, 0.010),
        (y_stk_r - 0.025 * sc, rw * 0.74, rh * 1.38, zc - 0.022, 0.010), (y_stk_r, rw * 0.78, rh * 1.44, zc - 0.024, 0.010),
    ], a=3, b=3, cap_bevel=0.14, cap_inset=0.14), 'grip_dark')
    return parts

def build_pistol_parts(barrel_length=0.125, slide_height=0.038, grip_angle=15.0, under_rail=True):
    parts = {}
    sw, y_muz, y_rear, z_slide = 0.034, -barrel_length, 0.102, 0.022
    parts['Slide'] = (make_bevelled_slab_y([
        (y_muz + 0.010, sw * 0.88, slide_height * 0.90, z_slide, 0.006), (y_muz + 0.025, sw, slide_height, z_slide, 0.007),
        (0.0, sw * 1.02, slide_height, z_slide, 0.007), (y_rear - 0.012, sw, slide_height * 0.98, z_slide, 0.007),
        (y_rear, sw * 0.92, slide_height * 0.90, z_slide, 0.006),
    ], a=3, b=3, cap_bevel=0.16, cap_inset=0.16), 'gun_body')
    z_fr = z_slide - 0.5 * slide_height - 0.008
    parts['Frame'] = (make_bevelled_slab_y([
        (y_muz + 0.014, sw * 0.82, 0.022, z_fr + 0.002, 0.005), (y_muz + 0.030, sw * 0.90, 0.024, z_fr, 0.005),
        (y_rear - 0.015, sw * 0.92, 0.024, z_fr, 0.005), (y_rear - 0.002, sw * 0.84, 0.020, z_fr + 0.002, 0.005),
    ], a=3, b=2, cap_bevel=0.16, cap_inset=0.16), 'gunmetal')
    br, bz = 0.0095, z_slide + 0.002
    b_rings = [[Vector((px, y, bz + pz)) for px, pz in circle_2d(rad, rad, a=3, b=3)]
               for y, rad in ((y_muz, br * 1.08), (y_muz + 0.012, br * 1.12), (y_muz + 0.035, br), (0.02, br))]
    parts['Barrel'] = (loft_rings(b_rings, a=3, b=3, cap_bevel=0.18, cap_inset=0.18), 'gunmetal')
    ang_r = math.radians(grip_angle)
    g_top = Vector((0.0, y_rear - 0.038, z_fr - 0.004))
    g_dir = Vector((0.0, math.sin(ang_r), -math.cos(ang_r))).normalized()
    g_u, g_v = Vector((1.0, 0.0, 0.0)), g_dir.cross(Vector((1.0, 0.0, 0.0))).normalized()
    g_len = 0.105
    g_rings = [[g_top + g_dir * (f * g_len) + g_u * px + g_v * py for px, py in chamfer_rect_2d(wg, dg, ch=0.006, a=2, b=2)]
               for f, wg, dg in ((0.0, sw * 0.84, 0.044), (0.45, sw * 0.90, 0.046), (0.90, sw * 0.92, 0.048), (1.0, sw * 0.96, 0.052))]
    parts['Grip'] = (loft_rings(g_rings, a=2, b=2, cap_bevel=0.15, cap_inset=0.15), 'grip_dark')
    tg_y0, tg_y1 = y_rear - 0.105, y_rear - 0.052
    tg_z1, tg_z0 = z_fr - 0.006, z_fr - 0.040
    bm_tg = make_torus_frame(
        chamfer_rect_2d(tg_y1 - tg_y0 - 0.012, tg_z1 - tg_z0 - 0.012, ch=0.004, a=3, b=2),
        chamfer_rect_2d(tg_y1 - tg_y0, tg_z1 - tg_z0, ch=0.006, a=3, b=2),
        -0.007, 0.007, bevel=0.002, radial_rings=1)
    bmesh.ops.rotate(bm_tg, verts=bm_tg.verts, cent=Vector(), matrix=Matrix.Rotation(0.5 * math.pi, 3, 'Z'))
    bmesh.ops.translate(bm_tg, verts=bm_tg.verts, vec=Vector((0.0, 0.5 * (tg_y0 + tg_y1), 0.5 * (tg_z0 + tg_z1))))
    parts['TriggerGuard'] = (_finish_bm(bm_tg), 'gunmetal')
    if under_rail:
        parts['UnderRail'] = (make_bevelled_slab_y([
            (y_muz + 0.018, sw * 0.72, 0.014, z_fr - 0.015, 0.003),
            (y_muz + 0.052, sw * 0.76, 0.015, z_fr - 0.015, 0.003),
            (y_muz + 0.082, sw * 0.72, 0.014, z_fr - 0.015, 0.003),
        ], a=2, b=2, cap_bevel=0.18, cap_inset=0.18), 'armour_trim')
    return parts

def build_shield_parts(height=1.22, width=0.58, thickness=0.045, viewport_width=0.28, viewport_height=0.085):
    parts = {}
    z_mid, z_vp = 0.5 * height, height * 0.74
    vw, vh = min(viewport_width, width * 0.65), min(viewport_height, height * 0.16)
    inner_vp = [(px, z_vp + pz) for px, pz in chamfer_rect_2d(vw, vh, ch=0.012, a=6, b=6)]
    outer_sh = [(px, z_mid + pz) for px, pz in chamfer_rect_2d(width, height, ch=min(0.12, 0.22 * width), a=6, b=6)]
    parts['ShieldSlab'] = (make_torus_frame(inner_vp, outer_sh, -0.5 * thickness, 0.5 * thickness, bevel=0.009, radial_rings=3), 'armour_red')
    frame_in = [(px, z_mid + pz) for px, pz in chamfer_rect_2d(width * 0.86, height * 0.90, ch=min(0.10, 0.18 * width), a=6, b=6)]
    frame_out = [(px, z_mid + pz) for px, pz in chamfer_rect_2d(width + 0.028, height + 0.028, ch=min(0.13, 0.23 * width), a=6, b=6)]
    parts['PerimeterFrame'] = (make_torus_frame(frame_in, frame_out, -0.5 * thickness - 0.016, 0.5 * thickness + 0.008, bevel=0.008, radial_rings=2), 'armour_trim')
    vp_in = [(px, z_vp + pz) for px, pz in chamfer_rect_2d(vw - 0.012, vh - 0.010, ch=0.008, a=4, b=3)]
    vp_out = [(px, z_vp + pz) for px, pz in chamfer_rect_2d(vw + 0.044, vh + 0.040, ch=0.014, a=4, b=3)]
    parts['ViewportFrame'] = (make_torus_frame(vp_in, vp_out, -0.5 * thickness - 0.018, 0.5 * thickness + 0.010, bevel=0.006, radial_rings=2), 'armour_trim')
    parts['ViewportGlass'] = (make_bevelled_slab_y([(-0.008, vw + 0.004, vh + 0.004, z_vp, 0.008), (0.008, vw + 0.004, vh + 0.004, z_vp, 0.008)],
                                                   a=3, b=2, cap_bevel=0.14, cap_inset=0.14), 'visor_glass')
    y_back, z_grip = 0.5 * thickness, height * 0.54
    bm_g = make_torus_frame(chamfer_rect_2d(0.055, 0.145, ch=0.010, a=2, b=3), chamfer_rect_2d(0.090, 0.185, ch=0.014, a=2, b=3), -0.015, 0.015, bevel=0.004, radial_rings=1)
    bmesh.ops.rotate(bm_g, verts=bm_g.verts, cent=Vector(), matrix=Matrix.Rotation(0.5 * math.pi, 3, 'Z'))
    bmesh.ops.translate(bm_g, verts=bm_g.verts, vec=Vector((0.085, y_back + 0.035, z_grip)))
    parts['RearGrip'] = (_finish_bm(bm_g), 'grip_dark')
    nu_a, nv_a = 10, 4
    agrid = [[Vector((-0.095 + 0.068 * math.sin((-1.0 + 2.0 * i / nu_a) * math.radians(82.0)),
                      y_back + 0.004 + 0.072 * math.cos((-1.0 + 2.0 * i / nu_a) * math.radians(82.0)),
                      z_grip - 0.055 + 0.110 * (j / nv_a))) for i in range(nu_a + 1)] for j in range(nv_a + 1)]
    parts['ForearmBrace'] = (make_thick_grid_shell(agrid, 0.014, bevel_frac=0.35), 'armour_trim')
    return parts

ARMOUR_SET_LAYOUT = {
    'MEDIUM': {'helmet_preset': 'TACTICAL', 'helmet_z': 1.525, 'cuirass_z': 0.99, 'pauldron_pos': (0.155, 0.00, 1.375), 'bracer_pos': (0.245, -0.015, 0.93), 'greave_pos': (0.108, 0.00, 0.06)},
    'HEAVY':  {'helmet_preset': 'HEAVY',    'helmet_z': 1.535, 'cuirass_z': 0.99, 'pauldron_pos': (0.185, 0.00, 1.385), 'bracer_pos': (0.285, -0.015, 0.92), 'greave_pos': (0.122, 0.00, 0.06)},
}

def spawn_parts(bpy, context, root_name, parts_dict, location=(0.0, 0.0, 0.0), meta=None, subdiv_levels=1):
    import json
    col = context.collection
    root = bpy.data.objects.new(root_name, None)
    root.empty_display_type = 'PLAIN_AXES'
    root.empty_display_size = 0.15
    root.location = location
    col.objects.link(root)
    if meta:
        root['loftrig_gear'] = json.dumps(meta)
    created = []
    for pname, (bm, mat_key) in parts_dict.items():
        me = bpy.data.meshes.new(f"{root.name}.{pname}")
        bm.to_mesh(me)
        bm.free()
        ob = bpy.data.objects.new(me.name, me)
        col.objects.link(ob)
        ob.parent = root
        ob['loftrig_gear_part'] = pname
        ob.data.materials.append(get_material(bpy, mat_key))
        for poly in ob.data.polygons:
            poly.use_smooth = True
        if subdiv_levels > 0:
            md = ob.modifiers.new('Subdivision', 'SUBSURF')
            md.levels = subdiv_levels
            md.render_levels = 2
        created.append(ob)
    for o in list(context.selected_objects):
        o.select_set(False)
    root.select_set(True)
    context.view_layer.objects.active = root
    return root, created

def spawn_armour_set(bpy, context, preset='MEDIUM', location=(0.0, 0.0, 0.0), subdiv_levels=1):
    import json
    lay = ARMOUR_SET_LAYOUT[preset]
    col = context.collection
    root = bpy.data.objects.new(f"ArmourSet_{preset.title()}", None)
    root.empty_display_type = 'PLAIN_AXES'
    root.empty_display_size = 0.25
    root.location = location
    col.objects.link(root)
    root['loftrig_gear'] = json.dumps(dict(kind='ARMOUR_SET', preset=preset))
    all_parts = []
    def _add_group(prefix, parts_dict, offset=(0.0, 0.0, 0.0), mirror_x_offset=0.0):
        for pname, (bm, mat_key) in parts_dict.items():
            me = bpy.data.meshes.new(f"{root.name}.{prefix}_{pname}")
            bm.to_mesh(me)
            bm.free()
            ob = bpy.data.objects.new(me.name, me)
            col.objects.link(ob)
            ob.parent = root
            ob['loftrig_gear_part'] = f"{prefix}_{pname}"
            ox, oy, oz = offset
            if mirror_x_offset != 0.0:
                if pname.endswith('_R'): ox += mirror_x_offset
                elif pname.endswith('_L'): ox -= mirror_x_offset
            ob.location = (ox, oy, oz)
            ob.data.materials.append(get_material(bpy, mat_key))
            for poly in ob.data.polygons:
                poly.use_smooth = True
            if subdiv_levels > 0:
                md = ob.modifiers.new('Subdivision', 'SUBSURF')
                md.levels = subdiv_levels
                md.render_levels = 2
            all_parts.append(ob)
    _add_group('Helmet', build_helmet_parts(preset=lay['helmet_preset']), (0.0, 0.0, lay['helmet_z']))
    _add_group('Cuirass', build_cuirass_parts(preset=preset), (0.0, 0.0, lay['cuirass_z']))
    px, py, pz = lay['pauldron_pos']
    _add_group('Shoulder', build_pauldron_parts(preset=preset), (0.0, py, pz), mirror_x_offset=px)
    bx, by, bz = lay['bracer_pos']
    _add_group('Arm', build_bracer_parts(preset=preset), (0.0, by, bz), mirror_x_offset=bx)
    gx, gy, gz = lay['greave_pos']
    _add_group('Leg', build_greave_parts(preset=preset), (0.0, gy, gz), mirror_x_offset=gx)
    for o in list(context.selected_objects):
        o.select_set(False)
    root.select_set(True)
    context.view_layer.objects.active = root
    return root, all_parts
