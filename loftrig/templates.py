# SPDX-License-Identifier: GPL-3.0-or-later
"""One-click starting forms. Each returns a spec dict for Loft (or a revolve spec); everything stays editable."""
import math
from . import profiles as PR
from .loft import default_station as S
from .spine import catmull


def fuselage(length=10.0, width=1.6, height=1.8, tail_rise=0.35, exponent=2.4, points=32, segments=3):
    L = length
    spine = catmull([(0, -L / 2, -0.05 * height), (0, -L / 6, 0), (0, L / 6, 0), (0, L / 2, tail_rise * height)], 16)
    st = [S(0.0, sx=0.18 * width, sy=0.16 * height, oy=-0.05 * height), S(0.07, sx=0.62 * width, sy=0.58 * height, oy=-0.03 * height),
          S(0.2, sx=0.93 * width, sy=0.92 * height), S(0.4, sx=width, sy=height), S(0.62, sx=width, sy=height),
          S(0.82, sx=0.6 * width, sy=0.62 * height, oy=0.08 * height), S(1.0, sx=0.2 * width, sy=0.22 * height, oy=0.1 * height)]
    return dict(kind='LOFT', template='FUSELAGE', spine=[tuple(p) for p in spine], up=(0, 0, 1), lock=(0, -1, 0),
                profile_a=PR.superellipse(1, 1, exponent), closed=True, symmetric=True, points=points, curvature=0.3,
                stations=st, segments=segments, cap_start='DOME', cap_end='DOME', cap_depth=0.45, support=True)


def wing(span=6.0, root_chord=3.0, taper=0.4, sweep=25.0, dihedral=5.0, twist=-3.0, thickness=0.12, points=28, segments=6,
         root=(0.0, 0.0, 0.0)):
    tip = (root[0] + span, root[1] + span * math.tan(math.radians(sweep)), root[2] + span * math.tan(math.radians(dihedral)))
    spine = [root, tip]
    c0, c1 = root_chord, root_chord * taper
    st = [S(0.0, sx=c0, sy=c0), S(0.5, sx=(c0 + c1) / 2, sy=(c0 + c1) / 2, twist=twist / 2), S(1.0, sx=c1, sy=c1, twist=twist)]
    return dict(kind='LOFT', template='WING', spine=[tuple(p) for p in spine], up=(0, 0, 1), lock=(1, 0, 0),
                profile_a=PR.aerofoil(1.0, thickness), closed=True, symmetric=False, points=points, curvature=0.8,
                stations=st, segments=segments, cap_start='DOME', cap_end='DOME', cap_depth=0.25, support=True, ladder_inset=0.12)


def fin(span=2.0, root_chord=1.8, taper=0.45, sweep=35.0, root=(0.0, 1.6, 0.2), points=28, thickness=0.12):
    """Vertical fin for the fuselage top seam (0.8 audit: 28 points keep the ladder tip cap GREEN; 24 gave 9.3 deg)."""
    f = wing(span=span, root_chord=root_chord, taper=taper, sweep=sweep, dihedral=0, twist=0, points=points, thickness=thickness)
    f.update(up=(-1, 0, 0), lock=(0, 0, 1), template='WING',
             spine=[tuple(root), (root[0], root[1] + span * math.tan(math.radians(sweep)), root[2] + span + 0.2)])
    return f


def nacelle(length=3.0, diameter=1.1, lip=0.12, wall=0.14, origin=(0, 0, 0), segments=32, points=28):
    """Meridian (radius, axial) of a ducted engine pod: outer skin, rounded intake lip, inner duct, rounded exhaust edge."""
    R, L = diameter / 2, length
    out = []
    n = 40
    for k in range(n + 1):                                    # outer skin front -> back (bulged)
        s = k / n
        out.append((R * (0.92 + 0.08 * math.sin(math.pi * min(1, s * 1.6))) - 0.12 * R * s ** 2, -L / 2 + L * s))
    re, ri = out[-1][0], out[-1][0] - wall * 0.7
    for k in range(1, 8):                                     # exhaust edge
        a = math.pi * k / 8
        out.append(((re + ri) / 2 + (re - ri) / 2 * math.cos(a), L / 2 + 0.03 * math.sin(a)))
    for k in range(n, -1, -1):                                # inner duct back -> front
        s = k / n
        out.append((R * 0.92 - wall - 0.05 * R * math.sin(math.pi * s) - 0.12 * R * s ** 2 + wall * 0.3 * s, -L / 2 + L * s))
    r0, r1 = out[-1][0], out[0][0]
    for k in range(1, 10):                                    # rounded intake lip
        a = math.pi * k / 10
        out.append(((r0 + r1) / 2 - (r1 - r0) / 2 * math.cos(a), -L / 2 - lip * math.sin(a)))
    return dict(kind='REVOLVE', template='NACELLE', meridian=out, segments=segments, points=points, axis=(0, 1, 0), origin=tuple(origin))


def duct(length=4.0, width=1.2, height=0.8, bend=0.8, points=24, segments=5):
    spine = catmull([(0, 0, 0), (0, length * 0.35, 0), (0, length * 0.65, bend), (0, length, bend)], 16)
    st = [S(0.0, sx=width, sy=height, blend=0.0), S(0.5, sx=(width + height) / 2, sy=(width + height) / 2 * 0.95, blend=0.6),
          S(1.0, sx=height, sy=height, blend=1.0)]
    return dict(kind='LOFT', template='DUCT', spine=[tuple(p) for p in spine], up=(0, 0, 1),
                profile_a=PR.rounded_rect(1, 1, 0.25), profile_b=PR.circle(1), closed=True, symmetric=True, points=points,
                curvature=0.3, stations=st, segments=segments, cap_start='FLAT', cap_end='FLAT', cap_depth=0.0, support=True)


CAR_PRESETS = {
    # roof: (fraction of length from the nose, height) control points of the top line; sections: cabin top width (tumblehome)
    'SALOON': dict(length=4.70, width=1.84, height=1.45, wheelbase=2.80, front_overhang=0.92, track=1.58, tyre_r=0.33,
                   clearance=0.15, belt=0.90, cabin_top=0.62,
                   roof=[(0.0, 0.52), (0.012, 0.74), (0.05, 0.86), (0.27, 0.93), (0.41, 1.41), (0.47, 1.45), (0.66, 1.43),
                         (0.79, 0.99), (0.96, 0.97), (1.0, 0.72), (1.004, 0.55)]),
    'SPORTS': dict(length=4.40, width=1.90, height=1.22, wheelbase=2.55, front_overhang=0.95, track=1.62, tyre_r=0.33,
                   clearance=0.11, belt=0.80, cabin_top=0.55,
                   roof=[(0.0, 0.42), (0.012, 0.62), (0.05, 0.72), (0.36, 0.80), (0.50, 1.19), (0.56, 1.22), (0.64, 1.18),
                         (0.90, 0.92), (0.985, 0.88), (1.0, 0.66), (1.004, 0.48)]),
    'SUV': dict(length=4.75, width=1.93, height=1.75, wheelbase=2.85, front_overhang=0.90, track=1.65, tyre_r=0.38,
                clearance=0.21, belt=1.12, cabin_top=0.80,
                roof=[(0.0, 0.66), (0.012, 0.92), (0.05, 1.04), (0.24, 1.10), (0.36, 1.68), (0.42, 1.75), (0.93, 1.73),
                      (0.975, 1.62), (0.995, 1.20), (1.0, 0.95), (1.004, 0.70)]),
}


def car_views(preset='SALOON', package=None, **over):
    """Side (y, z) with roofline, plan (y, x) with rounded corners and tumblehome-aware sections A (bonnet / boot) and B (cabin).
    The preset parameters are generated from the vehicle package (hard points), see package.py."""
    from . import package as PK
    P = PK.car_params(preset, package) if preset in PK.SHAPE else dict(CAR_PRESETS[preset])
    P.update(over)
    L, W, clr = P['length'], P['width'], P['clearance']
    y0, y1 = -L / 2, L / 2
    from .spine import catmull
    roof = [(y0 + f * L, z) for f, z in P['roof']]
    top_line = [(p.x, p.y) for p in catmull([(y, z, 0) for y, z in roof], 10)]
    bottom = [(y1 - 0.15, clr + 0.05), (y1 - 0.45, clr), (y0 + 0.45, clr), (y0 + 0.12, clr + 0.06)]
    side = top_line + bottom
    if P.get('section_style', 'V09') == 'V09' and preset in SECTION:
        sec = dict(SECTION[preset]); sec.update(P.get('section', {}))
        plan = car_plan(L, W, sec)
        Hc = P['height'] - clr
        yb = (P['belt'] - (clr + P['height']) / 2) / Hc
        k_t = math.tan(math.radians(P.get('tumblehome_deg', 9.0))) * Hc / W
        P['section'] = sec
        return side, plan, car_section(sec), car_section(sec, (yb, k_t)), P
    plan = []
    for k in range(160):
        a = 2 * math.pi * k / 160
        c, s = math.cos(a), math.sin(a)
        y = math.copysign(abs(c) ** 0.25, c) * L / 2
        x = math.copysign(abs(s) ** 0.35, s) * W / 2 * (1 - 0.03 * math.cos(2 * math.pi * y / L))
        plan.append((y, x))
    sec_a = [(-0.5 + k / 63, 0.5 + 0.02 * math.cos(math.pi * (k / 63 - 0.5))) for k in range(64)]
    sec_a = sec_a[::-1] + [(-0.5, 0.2), (-0.49, -0.42), (-0.44, -0.5), (0.44, -0.5), (0.49, -0.42), (0.5, 0.2)]
    ct = P['cabin_top'] / 2
    sec_b = [(ct, 0.5), (0.0, 0.52), (-ct, 0.5), (-ct - 0.09, 0.38), (-0.47, 0.05), (-0.5, -0.05), (-0.5, -0.4), (-0.45, -0.5),
             (0.45, -0.5), (0.5, -0.4), (0.5, -0.05), (0.47, 0.05), (ct + 0.09, 0.38)]
    return side, plan, sec_a, sec_b, P


def car_wheels(P):
    """Wheel centres (x, y, z) and radius, tied to wheelbase, front overhang and track."""
    yf = -P['length'] / 2 + P['front_overhang']
    yr = yf + P['wheelbase']
    tf, tr = P.get('track_f', P['track']), P.get('track_r', P['track'])
    return [(sx * tr_ / 2, y, P['tyre_r']) for y, tr_ in ((yf, tf), (yr, tr)) for sx in (1, -1)], P['tyre_r']


def car(preset='SALOON', points=40, stations=16, crease=0.7, arches=True, character='CREASE', zones=True, package=None,
        panels=True, shut_lines=False, glass=None, lamps=False, doors=None, shut_gap=0.004, belt_snap=True, section_style='V09', face_style='CARVED', **over):
    """character: 'CREASE' (edge crease weights), 'SUPPORT' (extra profile points either side of the line) or 'NONE'.
    package: hard-point overrides (package.KEYS). panels: tag lr_panel. shut_lines: groove the panel cut lines.
    glass: None / 'FLUSH' / 'INSET'. lamps: recessed lamp pockets with a lens."""
    from . import threeview as TV
    from . import package as PK
    over = dict(over, section_style=section_style)
    side, plan, sa, sb, P = car_views(preset, package=package, **over)
    dense = (lambda poly: poly) if section_style == 'V09' else _dense
    z_belt = P['belt']

    def blend(c, w, h):
        top = c[2] + h / 2
        return max(0.0, min(1.0, (top - z_belt - 0.08) / 0.35))
    sp = TV.build_spec(side, plan, dense(sa), stations=stations, points=points, symmetric=True, front_b=dense(sb), blend_fn=blend,
                       segments='AUTO', spacing='UNIFORM', inset=0.008)
    sp.update(template='CAR', preset=preset, car=P, cap_depth=0.25, curvature=0.9, density=0.8, cap_style='GRID', max_density=4.0)
    from . import profiles as PR
    PR.MAX_DENSITY = sp['max_density']            # same sampling as the loft, so the crease index lands on the shoulder
    try:
        A = PR.resample_closed(sp['profile_a'], points, True, 0.9)
    finally:
        PR.MAX_DENSITY = 0.0
    if section_style == 'V09':                   # the character line runs along the shoulder (bonnet edge -> beltline shoulder)
        xs_, ys_ = 0.5 - P['section']['top_in'], 0.5 - P['section']['crown']
        right = min((k for k in range(points) if A[k][0] > 0), key=lambda k: (A[k][0] - xs_) ** 2 + (A[k][1] - ys_) ** 2)
    else:
        right = max((k for k in range(points) if A[k][1] > -0.1 and A[k][0] > 0), key=lambda k: (A[k][0], A[k][1]))
    if character != 'NONE':
        sp['creases'] = [dict(index=right, weight=crease), dict(index=(points - right) % points, weight=crease)]
        sp['character_mode'] = character
    pkg = PK.merged(preset, package)
    sp['package'] = pkg
    sp['zone_params'] = PK.zone_params(preset, pkg)
    sp['doors'] = int(doors or PK.SHAPE[preset]['doors'])           # per object (0.8), not a module global
    sp['shut_gap'] = float(shut_gap)
    if belt_snap:
        H_ = PK.points(preset, pkg)
        sp['belt_snap'] = dict(z=pkg['belt'], y0=PK.door_cuts(preset, pkg, 0.22, sp['doors'])['front'] - 0.25,
                               y1=H_['rear_roof'][0] + 0.25, ref_y=0.5 * (H_['header'][0] + H_['rear_roof'][0]))
    if zones:
        from . import zones as ZN
        sp['extra_y'] = sorted(set(ZN.boundary_ys(sp) + PK.hard_ys(preset, pkg, ZN.params(sp)['fender'], sp['doors'])))
    sp['panels'] = bool(panels and zones)
    sp['shut_lines'] = bool(shut_lines and zones)
    ops = []
    if glass and zones:
        # 0.8: glass edges get a real gap with support loops; the glass sits flush (4 mm) or inset (12 mm)
        sp['glass_depth'] = 0.004 if glass == 'FLUSH' else 0.012
    from . import inserts as INS
    sp['face_style'] = INS.resolve(preset, face_style)      # 0.11: 'INSERTS' ends get sockets + separate parts instead of pockets
    sp['_insert_lamps'] = bool(lamps)
    if lamps and zones:
        if sp['face_style']['front'] != 'INSERTS':
            ops.append(dict(op='LAMP', zone='headlights', thin='AUTO'))
        if sp['face_style']['rear'] != 'INSERTS':
            ops.append(dict(op='LAMP', zone='taillights', thin='AUTO'))
    if ops:
        sp['zone_ops'] = ops
    sp['zones'] = zones
    wheels, r = car_wheels(P)
    sp['arches'] = [dict(centre=w, r=r + 0.06, reach=0.28) for w in wheels] if arches else []
    if section_style == 'V09' and preset in SECTION:   # 0.9 sections: arch corners matched to the section's rocker
        c_, r1_ = P['section']['arch_corner']
        for a in sp['arches']: a.update(corner=c_, r1_corner=r1_)
    elif preset == 'SUV':                    # tall SUV sill: tighter floor corners keep the arch quads inside 10-170 deg
        for a in sp['arches']: a.update(corner=0.2, r1_corner=0.9)
    return sp


def _dense(poly, n=8):
    out = []
    for k in range(len(poly)):
        a, b = poly[k], poly[(k + 1) % len(poly)]
        for s in range(n):
            out.append((a[0] + (b[0] - a[0]) * s / n, a[1] + (b[1] - a[1]) * s / n))
    return out


def tyre(radius=0.34, width=0.23, wall=0.11, points=20, segments=48):
    sp = [(0.0, radius * math.cos(2 * math.pi * k / 96), radius * math.sin(2 * math.pi * k / 96)) for k in range(96)]
    return dict(kind='LOFT', template='TYRE', spine=sp, closed_spine=True, up=(1, 0, 0), profile_a=PR.rounded_rect(1, 1, 0.3),
                closed=True, symmetric=True, points=points, curvature=0.5, segments=segments // 2,
                stations=[S(0.0, sx=wall, sy=width), S(0.5, sx=wall, sy=width), S(1.0, sx=wall, sy=width)],
                cap_start='OPEN', cap_end='OPEN', support=False)


def pylon(top=(2.4, 1.12, 0.21), bottom=(2.4, 1.0, -0.64), chord=1.4, thickness=0.14, points=20):
    sp = dict(kind='LOFT', template='PYLON', spine=[top, bottom], up=(1, 0, 0), lock=(0, 0, -1),
              profile_a=PR.aerofoil(1.0, thickness), closed=True, symmetric=False, points=points, curvature=0.8,
              stations=[S(0.0, sx=chord, sy=chord), S(1.0, sx=chord * 0.9, sy=chord * 0.9)], segments=6,
              cap_start='OPEN', cap_end='OPEN', support=False)
    return sp


def canopy(start=(0, -3.6, 0.74), end=(0, -0.6, 0.8), width=0.95, height=0.55, points=24):
    """Secondary loft for a conform join: an arch sitting on the host (open at the bottom, bulging above it)."""
    sp = dict(kind='LOFT', template='CANOPY', spine=[start, end], up=(0, 0, 1), lock=(0, -1, 0),
              profile_a=PR.superellipse(1, 1, 2.2), closed=True, symmetric=True, points=points, curvature=0.3,
              stations=[S(0.0, sx=0.2 * width, sy=0.15 * height), S(0.3, sx=width, sy=height), S(0.75, sx=width * 0.95, sy=height * 0.9),
                        S(1.0, sx=0.3 * width, sy=0.2 * height)], segments='AUTO', cap_start='DOME', cap_end='DOME', cap_depth=0.4)
    return sp


ALL = {'FUSELAGE': fuselage, 'WING': wing, 'NACELLE': nacelle, 'DUCT': duct, 'CAR': car, 'TYRE': tyre}


# ------------------------------------------------------------------ 0.9 proportion pass: sections and plan from the package
SECTION = {
    # crown: roof / bonnet camber; top_in: shoulder inboard of the max width (plan-view shoulder); tuck: rocker tuck-under;
    # sill: rocker height (normalised); r_sh: shoulder radius; ledge: glass base inboard of the shoulder; rail: roof-rail radius;
    # draft: side lean (max width sits 'draft' below the shoulder); plan_ex: plan corner exponent (smaller = squarer, flatter sides);
    # taper_f / taper_r: plan-view narrowing at the nose / tail
    'SALOON': dict(crown=0.035, top_in=0.035, tuck=0.035, sill=-0.36, r_sh=0.025, ledge=0.03, rail=0.05, draft=0.16, plan_ex=0.22,
                   taper_f=0.07, taper_r=0.05, lower_in=0.025, arch_corner=(0.5, 0.95)),
    'SPORTS': dict(crown=0.03, top_in=0.05, tuck=0.045, sill=-0.38, r_sh=0.03, ledge=0.05, rail=0.06, draft=0.22, plan_ex=0.26,
                   taper_f=0.10, taper_r=0.03, lower_in=0.025, arch_corner=(0.5, 0.95)),
    'SUV': dict(crown=0.02, top_in=0.02, tuck=0.025, sill=-0.34, r_sh=0.02, ledge=0.02, rail=0.035, draft=0.10, plan_ex=0.18,
                taper_f=0.05, taper_r=0.03, lower_in=0.0, arch_corner=(0.5, 0.95)),
}


def _fillet(pts, radii, n=5):
    """Round each corner of an open polyline with its own radius (quadratic Bezier, no overshoot)."""
    out = [pts[0]]
    for k in range(1, len(pts) - 1):
        p, a, b = pts[k], pts[k - 1], pts[k + 1]
        r = radii[k] if k < len(radii) else 0.0
        da = math.hypot(a[0] - p[0], a[1] - p[1]); db = math.hypot(b[0] - p[0], b[1] - p[1])
        r = min(r, 0.45 * da, 0.45 * db)
        if r <= 1e-6:
            out.append(p)
            continue
        s = (p[0] + (a[0] - p[0]) * r / da, p[1] + (a[1] - p[1]) * r / da)
        e = (p[0] + (b[0] - p[0]) * r / db, p[1] + (b[1] - p[1]) * r / db)
        for i in range(n + 1):
            t = i / n
            out.append(((1 - t) ** 2 * s[0] + 2 * (1 - t) * t * p[0] + t * t * e[0], (1 - t) ** 2 * s[1] + 2 * (1 - t) * t * p[1] + t * t * e[1]))
    out.append(pts[-1])
    return out


def _densify(pts, step=0.02):
    out = []
    for a, b in zip(pts, pts[1:]):
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
        out += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n)]
    return out + [pts[-1]]


def car_section(sec, cabin=None):
    """Closed normalised section ([-0.5, 0.5] square, top centre first, clockwise). Lower body: cambered top, crisp shoulder,
    flat drafted side, rocker tuck-under, flat floor. cabin = (belt_y, glass_dx_per_dy): the shoulder drops to the beltline,
    a short ledge runs to the glass base, the glass leans in at the tumblehome angle up to a radiused roof rail."""
    xs = 0.5 - sec['top_in']
    if cabin is None:
        ys = 0.5 - sec['crown']
        top = [(0.0, 0.5)] + [(xs * k / 8, 0.5 - sec['crown'] * (k / 8) ** 2) for k in range(1, 9)]
        right = top + [(0.5, ys - sec['draft']), (0.5 - sec.get('lower_in', 0.0), sec['sill'] + 0.10), (0.5 - sec['tuck'], sec['sill']),
                       (0.5 - sec['tuck'] - 0.05, -0.5), (0.0, -0.5)]
        rad = [0] * len(top) + [0.0] * 5
        rad[len(top) - 1] = sec['r_sh']
        rad[len(top)] = 0.12
        rad[len(top) + 1] = 0.05
        rad[len(top) + 2] = 0.04
        rad[len(top) + 3] = 0.03
    else:
        yb, k_t = cabin
        yb = max(-0.2, min(0.25, yb))
        xg = 0.5 - sec['top_in'] - sec['ledge']
        yr = 0.5 - sec['crown'] - 0.04
        xr = max(0.18, xg - k_t * (yr - yb))
        top = [(0.0, 0.5)] + [(xr * k / 6, 0.5 - sec['crown'] * (k / 6) ** 2) for k in range(1, 7)]
        right = top + [(xr + 0.01, yr), (xg, yb), (xs, yb - 0.025), (0.5, yb - sec['draft']),
                       (0.5 - sec.get('lower_in', 0.0), sec['sill'] + 0.10), (0.5 - sec['tuck'], sec['sill']), (0.5 - sec['tuck'] - 0.05, -0.5), (0.0, -0.5)]
        n0 = len(top)
        rad = [0.0] * len(right)
        rad[n0 - 1] = sec['rail']
        rad[n0] = sec['rail'] * 0.6
        rad[n0 + 1] = 0.012
        rad[n0 + 2] = sec['r_sh']
        rad[n0 + 3] = 0.12
        rad[n0 + 4] = 0.05
        rad[n0 + 5] = 0.04
        rad[n0 + 6] = 0.03
    half = _densify(_fillet(right, rad))
    left = [(-x, y) for x, y in half[::-1]][1:-1]
    return half + left


def car_plan(L, W, sec, n=200):
    """Plan view (y, x): flat sides, squared corners (exponent plan_ex) and a defined taper towards the nose and tail."""
    out = []
    for k in range(n):
        a = 2 * math.pi * k / n
        c, s = math.cos(a), math.sin(a)
        y = math.copysign(abs(c) ** 0.22, c) * L / 2
        u = y / (L / 2)
        taper = sec['taper_f'] * max(0.0, (-u - 0.35) / 0.65) ** 2 + sec['taper_r'] * max(0.0, (u - 0.45) / 0.55) ** 2
        x = math.copysign(abs(s) ** sec['plan_ex'], s) * W / 2 * (1 - taper)
        out.append((y, x))
    return out


def submarine(length=20.0, diameter=2.0, stern='CROSS', pumpjet=True, points=32):
    """0.16: nuclear submarine. Returns dict of specs: hull (elliptical bow, parallel midbody, tapered tail cone), sail,
    stern planes (CROSS: upper + lower rudder and a horizontal pair; X: two mirrored pairs at +-45 deg), sail planes and a
    pump-jet shroud. Hull loops are symmetric and axis-aligned (lock = the hull axis), like the other templates."""
    L, R = length, diameter / 2
    y = lambda t: -L / 2 + t * L
    bow = [0.0, 0.02, 0.05, 0.09, 0.14]
    rad = [0.10] + [math.sqrt(max(0.0, 1 - (1 - t / 0.14) ** 2)) for t in bow[1:]]
    tail = [(0.66, 1.0), (0.74, 0.9), (0.82, 0.68), (0.89, 0.44), (0.95, 0.24), (1.0, 0.1)]
    st = [S(t, sx=2 * R * max(r, 0.1), sy=2 * R * max(r, 0.1)) for t, r in zip(bow, rad)]
    st += [S(0.40, sx=2 * R, sy=2 * R)] + [S(t, sx=2 * R * r, sy=2 * R * r) for t, r in tail]
    hull = dict(kind='LOFT', template='SUBMARINE', spine=[(0, -L / 2, 0), (0, L / 2, 0)], up=(0, 0, 1), lock=(0, -1, 0),
                profile_a=PR.superellipse(1, 1, 2.0), closed=True, symmetric=True, points=points, curvature=0.0,
                stations=st, segments=2, cap_start='DOME', cap_end='DOME', cap_depth=0.35, support=True)
    ys = y(0.27)
    sail = fin(span=0.62 * diameter, root_chord=0.13 * L, taper=0.8, sweep=4.0, root=(0.0, ys, 0.55 * R), thickness=0.16)
    sail['template'] = 'WING'
    rr = lambda t: R * (1.0 if t < 0.66 else 0.68 + (0.44 - 0.68) * (t - 0.82) / 0.07)
    tst = 0.845
    ystern, rs = y(tst), rr(tst)
    span, chord = 0.75 * diameter, 0.055 * L
    parts = []
    if stern == 'X':
        for dih, nm in ((40.0, 'stern_x_upper'), (-40.0, 'stern_x_lower')):
            w = wing(span=span, root_chord=chord, taper=0.65, sweep=18.0, dihedral=dih, twist=0.0, thickness=0.12, points=28, segments=4,
                     root=(0.0, ystern, 0.0))
            parts.append((nm, w, True))
    else:
        up = fin(span=span * 0.9, root_chord=chord, taper=0.65, sweep=18.0, root=(0.0, ystern, 0.15 * rs), points=28, thickness=0.12)
        lo = fin(span=span * 0.9, root_chord=chord, taper=0.65, sweep=18.0, root=(0.0, ystern, -0.15 * rs), points=28, thickness=0.12)
        a, b = lo['spine']
        lo.update(spine=[a, (b[0], b[1], 2 * a[2] - b[2])], up=(1, 0, 0), lock=(0, 0, -1))
        hz = wing(span=span, root_chord=chord, taper=0.65, sweep=18.0, dihedral=0.0, twist=0.0, thickness=0.12, points=28, segments=4,
                  root=(0.0, ystern, 0.0))
        parts += [('rudder_upper', up, False), ('rudder_lower', lo, False), ('stern_planes', hz, True)]
    sail_top = sail['spine'][1][2]
    sp = wing(span=0.32 * diameter, root_chord=0.045 * L, taper=0.7, sweep=8.0, dihedral=0.0, twist=0.0, thickness=0.12, points=28, segments=4,
              root=(0.0, ys + 0.2, sail_top - 0.42 * diameter))
    sp['template'] = 'PLANE'
    out = dict(hull=hull, sail=sail, parts=parts, sail_planes=sp)
    if pumpjet:
        tp = 0.935
        out['shroud'] = nacelle(length=0.05 * L, diameter=2 * R * 0.62, lip=0.03 * diameter, wall=0.03 * diameter, origin=(0, y(tp) - 0.025 * L, 0))
    return out
