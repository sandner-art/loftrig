# SPDX-License-Identifier: GPL-3.0-or-later
"""0.19: two whole cars from design lines (see lines.py): a round saloon with separate fenders and an open roadster.
Each returns {part name: Mesh}. Material numbers index MATERIALS. The half with x > 0 is described and mirrored."""
import math
import numpy as np
from . import lines as LN

MATERIALS = [('Paint', (0.80, 0.42, 0.03), 0.0, 0.12), ('Chrome', (0.80, 0.80, 0.82), 1.0, 0.10), ('Glass', (0.012, 0.015, 0.018), 0.0, 0.03), ('Rubber', (0.012, 0.012, 0.013), 0.0, 0.65),
             ('Black', (0.015, 0.015, 0.017), 0.0, 0.40), ('Lamp', (0.85, 0.88, 0.90), 0.0, 0.06), ('Amber', (0.85, 0.25, 0.02), 0.0, 0.15), ('Red', (0.45, 0.01, 0.01), 0.0, 0.15), ('Seat', (0.03, 0.03, 0.033), 0.0, 0.55),
             ('Rim', (0.55, 0.56, 0.58), 1.0, 0.25), ('Clear glass', (0.80, 0.86, 0.88), 0.0, 0.02), ('Tinted glass', (0.05, 0.06, 0.065), 0.0, 0.02), ('Glow', (1.0, 0.16, 0.03), 0.0, 0.15)]
PAINT, CHROME, GLASS, RUBBER, BLACK, LAMP, AMBER, RED, SEAT, RIM, CLEAR, TINT, GLOW = range(13)

BEETLE_NET = [
    # 0 centre, 1 inner, 2 windscreen edge, 3 window top, 4 window base / bonnet edge, 5 waist, 6 side, 7 low side, 8 floor edge, 9 floor centre
    [(0, -1.905, 0.44), (0.09, -1.9, 0.44), (0.17, -1.88, 0.43), (0.205, -1.865, 0.41), (0.225, -1.85, 0.39), (0.235, -1.845, 0.37), (0.235, -1.84, 0.34), (0.225, -1.84, 0.31), (0.19, -1.85, 0.285), (0, -1.88, 0.28)],
    [(0, -1.86, 0.66), (0.1, -1.85, 0.655), (0.19, -1.815, 0.62), (0.24, -1.785, 0.57), (0.27, -1.765, 0.52), (0.3, -1.75, 0.47), (0.31, -1.74, 0.4), (0.3, -1.74, 0.32), (0.25, -1.75, 0.27), (0, -1.78, 0.26)],
    [(0, -1.66, 0.85), (0.14, -1.65, 0.835), (0.25, -1.615, 0.78), (0.31, -1.59, 0.72), (0.35, -1.57, 0.65), (0.39, -1.56, 0.58), (0.41, -1.55, 0.46), (0.41, -1.55, 0.33), (0.34, -1.55, 0.25), (0, -1.55, 0.24)],
    [(0, -1.32, 1.013), (0.19, -1.31, 0.995), (0.34, -1.28, 0.935), (0.41, -1.26, 0.88), (0.46, -1.25, 0.82), (0.5, -1.24, 0.76), (0.53, -1.24, 0.58), (0.52, -1.24, 0.36), (0.44, -1.24, 0.25), (0, -1.24, 0.24)],
    [(0, -0.95, 1.07), (0.22, -0.94, 1.055), (0.41, -0.92, 1.01), (0.49, -0.9, 0.97), (0.55, -0.89, 0.925), (0.6, -0.88, 0.86), (0.64, -0.88, 0.62), (0.635, -0.88, 0.36), (0.55, -0.88, 0.24), (0, -0.88, 0.23)],
    [(0, -0.73, 1.1), (0.27, -0.7, 1.09), (0.558, -0.632, 1.022), (0.592, -0.6, 0.998), (0.617, -0.57, 0.955), (0.645, -0.58, 0.9), (0.675, -0.6, 0.64), (0.67, -0.6, 0.36), (0.58, -0.6, 0.24), (0, -0.6, 0.22)],
    [(0, -0.39, 1.445), (0.24, -0.37, 1.435), (0.468, -0.3, 1.378), (0.5, -0.272, 1.335), (0.612, -0.36, 0.96), (0.658, -0.36, 0.9), (0.69, -0.36, 0.64), (0.685, -0.36, 0.36), (0.59, -0.36, 0.24), (0, -0.36, 0.22)],
    [(0, -0.08, 1.525), (0.25, -0.08, 1.512), (0.435, -0.08, 1.455), (0.5, -0.08, 1.4), (0.617, -0.08, 0.955), (0.667, -0.08, 0.895), (0.7, -0.08, 0.64), (0.695, -0.08, 0.36), (0.6, -0.08, 0.24), (0, -0.08, 0.22)],
    [(0, 0.17, 1.535), (0.25, 0.17, 1.522), (0.435, 0.17, 1.462), (0.5, 0.17, 1.398), (0.617, 0.17, 0.952), (0.665, 0.17, 0.89), (0.7, 0.17, 0.64), (0.695, 0.17, 0.36), (0.6, 0.17, 0.24), (0, 0.17, 0.22)],
    [(0, 0.66, 1.525), (0.25, 0.66, 1.51), (0.435, 0.655, 1.45), (0.497, 0.65, 1.375), (0.61, 0.65, 0.948), (0.66, 0.65, 0.885), (0.69, 0.65, 0.64), (0.685, 0.65, 0.36), (0.59, 0.65, 0.24), (0, 0.65, 0.22)],
    [(0, 1.12, 1.424), (0.23, 1.11, 1.411), (0.422, 1.035, 1.375), (0.488, 1.02, 1.283), (0.592, 1.05, 0.935), (0.63, 1.05, 0.87), (0.65, 1.05, 0.62), (0.63, 1.05, 0.37), (0.53, 1.05, 0.26), (0, 1.05, 0.24)],
    [(0, 1.44, 1.125), (0.22, 1.432, 1.118), (0.425, 1.375, 1.082), (0.475, 1.34, 1.02), (0.505, 1.33, 0.86), (0.515, 1.33, 0.79), (0.515, 1.33, 0.6), (0.49, 1.33, 0.38), (0.41, 1.34, 0.29), (0, 1.35, 0.27)],
    [(0, 1.655, 0.945), (0.2, 1.645, 0.935), (0.35, 1.575, 0.88), (0.4, 1.54, 0.81), (0.425, 1.52, 0.73), (0.435, 1.515, 0.67), (0.43, 1.51, 0.55), (0.41, 1.51, 0.4), (0.35, 1.52, 0.31), (0, 1.53, 0.29)],
    [(0, 1.82, 0.755), (0.18, 1.81, 0.745), (0.29, 1.765, 0.69), (0.33, 1.735, 0.635), (0.35, 1.72, 0.585), (0.355, 1.71, 0.54), (0.35, 1.71, 0.47), (0.34, 1.71, 0.385), (0.28, 1.72, 0.325), (0, 1.74, 0.31)],
    [(0, 1.915, 0.5), (0.12, 1.91, 0.495), (0.2, 1.885, 0.48), (0.235, 1.87, 0.46), (0.25, 1.865, 0.445), (0.255, 1.86, 0.43), (0.255, 1.86, 0.41), (0.24, 1.86, 0.385), (0.2, 1.87, 0.365), (0, 1.89, 0.36)],
]
BEETLE_ROWS = [2, 2, 2, 2, 2, 3, 2, 2, 3, 3, 3, 2, 2, 2]
BEETLE_COLS = [2, 2, 2, 3, 1, 2, 2, 1, 4]


def rounded(table, a):
    """value at angle a (degrees) from [(angle, value...)], smooth"""
    t = np.array(table, float); return LN.pchip(t[:, 0], t[:, 1:], [a])[0]


def wheel(centre, r, width, rim_r, style='DISC', mats=(RUBBER, RIM, CHROME)):
    x, y, z = centre; w = width / 2; R, q = r, rim_r
    tyre = LN.ring_solid([(q, -w * .75), (q + .012, -w * .92), ((R + q) / 2, -w), (R - .035, -w * .96), (R - .006, -w * .78), (R, -w * .4), (R, w * .4), (R - .006, w * .78), (R - .035, w * .96), ((R + q) / 2, w), (q + .012, w * .92), (q, w * .75)], centre, (1, 0, 0), 28, mats[0])
    parts = [tyre]
    if style == 'DISC':
        parts.append(LN.revolve([(q * .98, w * .30), (q + .008, w * .80), (q + .004, w * .92), (q - .012, w * .90), (q - .025, w * .62), (q * .80, w * .50), (q * .66, w * .60), (q * .35, w * .62)], centre, (1, 0, 0), 28, mats[1]))
        parts.append(LN.revolve([(q * .66, w * .50), (q * .67, w * .66), (q * .60, w * .88), (q * .42, w * 1.12), (q * .22, w * 1.22), (q * .10, w * 1.24)], centre, (1, 0, 0), 28, mats[2]))
    else:
        parts.append(LN.ring_solid([(q * .99, -w * .8), (q + .006, w * .80), (q + .004, w * .95), (q - .014, w * .93), (q - .022, w * .7), (q - .030, -w * .8)], centre, (1, 0, 0), 32, mats[1]))
        parts.append(LN.revolve([(q * .30, w * .1), (q * .30, w * .62), (q * .24, w * .72), (q * .10, w * .74)], centre, (1, 0, 0), 20, mats[1]))
        parts.append(LN.revolve([(q * .72, -w * .10), (q * .72, w * .02), (q * .3, w * .02)], centre, (1, 0, 0), 24, BLACK))
        for k in range(5):                                       # split spokes
            for s in (-1, 1):
                a0, a1 = 2 * math.pi * k / 5 + math.pi / 2 + s * .10, 2 * math.pi * k / 5 + math.pi / 2 + s * .30
                p = [(x + w * d, y + q * f * math.cos(a), z + q * f * math.sin(a)) for f, a, d in ((.20, a0 - s * .02, .60), (.42, a0 + s * .04, .62), (.70, (a0 + a1) / 2 + s * .03, .72), (.97, a1, .80))]
                parts.append(LN.tube(p, [.021, .020, .017, .019], 8, mats[1], .8, (1, 0, 0), 1.0))
    return LN.join(*parts)


def beetle_shell(points=None):
    net = LN.Net(points or BEETLE_NET, BEETLE_ROWS, BEETLE_COLS, corner=2, caps=((.006, 2.0), (.02, 2.0)))
    me = net.build(PAINT); me.net = net; me.flow = LN.Flow(LN.Net(BEETLE_NET, BEETLE_ROWS, BEETLE_COLS), net); me.gap = me.fit()
    return me


def beetle_fender(front=True, flow=None):
    if front:
        cy, cz, R = -1.235, .32, .388
        ro = [(-11, .625), (9, .605), (34, .566), (60, .535), (90, .543), (120, .575), (150, .615), (172, .625), (186, .60)]
        xl = [(-11, .74), (30, .765), (90, .775), (130, .765), (165, .735), (186, .71)]
        xi = [(-11, .60), (30, .58), (90, .40), (130, .25), (165, .18), (186, .16)]; A = np.linspace(-11, 186, 14)
    else:
        cy, cz, R = 1.20, .27, .415
        ro = [(2, .775), (15, .735), (31, .672), (55, .612), (83, .612), (106, .64), (120, .625), (140, .585), (160, .54), (184, .518)]
        xl = [(2, .735), (20, .757), (60, .772), (110, .775), (160, .765), (184, .75)]
        xi = [(2, .36), (16, .36), (31, .40), (55, .44), (83, .48), (106, .51), (140, .57), (184, .60)]; A = np.linspace(2, 184, 14)

    def section(a):
        d = math.degrees(a); o, l, i = rounded(ro, d)[0], rounded(xl, d)[0], rounded(xi, d)[0]; h = o - R; w = l - i
        return [(R, l - .012), (R + .006, l), (R + .03, l + .002), (R + .30 * h, l - .02 * w), (R + .60 * h, l - .12 * w), (R + .84 * h, l - .30 * w), (R + 1.0 * h, l - .52 * w), (R + .97 * h, l - .78 * w), (R + .82 * h, i),
                (R + .82 * h - .04, i), (R + .80 * h - .03, l - .45 * w), (R + .30 * h, l - .10 * w - .015)]
    me = LN.fan(cy, cz, np.radians(A), section, PAINT, {0: 2.0, 1: 2.0})
    if flow is not None and not flow.still:           # the crown goes along with the body, the opening stays round and goes along with the wheel
        P = np.array(me.V); D = flow.shift(P); H = flow.hub(cy, .70, cz + .1); t = np.clip((np.hypot(P[:, 1] - cy, P[:, 2] - cz) - R) / .15, 0, 1)[:, None]; t = t * t * (3 - 2 * t)
        N = np.hstack([D[:, :1], t * D[:, 1:] + (1 - t) * H[1:]]); me.V = [tuple(p) for p in P + N]; me.T = {i: me.V[i] for i in me.T}
    me.gap = me.fit()
    return me


def both(m):
    return LN.join(m, LN.mirror(m))


# outlines and lines of the Beetle, 3D points close to the surface (they are laid onto it when built)
BEETLE_LINES = dict(
    windscreen=[(0, -.735, 1.095), (.222, -.70, 1.10), (.398, -.655, 1.087), (.495, -.61, 1.064), (.522, -.555, 1.092), (.498, -.465, 1.198), (.457, -.372, 1.321), (.39, -.325, 1.397), (.25, -.35, 1.43), (0, -.39, 1.444)],
    door_window=[(.518, .088, 1.355), (.518, -.09, 1.36), (.513, -.20, 1.335), (.526, -.30, 1.258), (.562, -.43, 1.111), (.585, -.475, 1.028), (.590, -.445, 1.006), (.603, -.16, .994), (.610, .085, .985), (.603, .118, 1.005), (.567, .112, 1.15), (.535, .102, 1.30)],
    quarter_window=[(.572, .965, 1.10), (.545, .935, 1.19), (.522, .82, 1.27), (.510, .62, 1.335), (.510, .36, 1.36), (.514, .25, 1.352), (.535, .215, 1.29), (.575, .222, 1.13), (.608, .235, 1.01), (.613, .27, .985), (.608, .56, .977), (.598, .83, .975), (.588, .93, 1.01)],
    rear_window=[(0, 1.424, 1.123), (.20, 1.418, 1.119), (.35, 1.395, 1.095), (.425, 1.36, 1.092), (.452, 1.29, 1.13), (.455, 1.20, 1.222), (.435, 1.085, 1.325), (.36, 1.13, 1.38), (.20, 1.18, 1.396), (0, 1.192, 1.398)],
    waist=[(.62, 1.114, .872), (.64, .90, .892), (.657, .60, .905), (.663, .25, .912), (.662, -.10, .916), (.641, -.541, .923), (.571, -.868, .911), (.503, -1.085, .883), (.466, -1.204, .849)],
    door_rear=[(.502, .185, 1.40), (.53, .18, 1.213), (.575, .178, 1.051), (.660, .20, .922), (.695, .215, .745), (.70, .235, .519), (.688, .26, .30)],
    door_front=[(.508, -.23, 1.36), (.556, -.40, 1.134), (.603, -.501, .991), (.651, -.556, .891), (.675, -.575, .681), (.678, -.572, .467), (.67, -.565, .30)],
    door_top=[(.502, .185, 1.40), (.502, .10, 1.408), (.501, -.05, 1.402), (.503, -.15, 1.385), (.508, -.23, 1.36)],
    hood=[(0, -.80, 1.09), (.141, -.785, 1.08), (.43, -.70, 1.05), (.555, -.63, 1.005), (.594, -.65, .969), (.585, -.72, .952), (.523, -.908, .943), (.452, -1.153, .902), (.387, -1.366, .828), (.332, -1.555, .719), (.28, -1.698, .588), (.21, -1.80, .49), (.12, -1.87, .45), (0, -1.895, .445)],
    lid=[(0, 1.552, 1.044), (.20, 1.545, 1.037), (.36, 1.46, .985), (.425, 1.41, .92), (.425, 1.47, .80), (.395, 1.585, .68), (.335, 1.72, .54), (.27, 1.835, .44), (.15, 1.90, .40), (0, 1.909, .391)],
    hood_trim=[(0, -.84, 1.07), (0, -1.114, 1.062), (0, -1.322, 1.013), (0, -1.528, .923), (0, -1.702, .825), (0, -1.81, .733), (0, -1.85, .67)])


def laid(me, pts, n=24, push=0.0, sym=False):
    """A smooth line through a few points, laid onto the finished surface of me."""
    P = me.flow(pts)
    if sym:                                       # half outline from centre to centre: closed and mirrored
        P = np.vstack([P, P[1:-1][::-1] * [-1, 1, 1]])
        P = LN.smooth_closed(P, n)
    else:
        s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1) ** .5)]; P = LN.resample(LN.spline(s, P, np.linspace(0, s[-1], 4 * n)), n)
    out = []
    for p in P:
        q, k, f, d = me.bvh.find_nearest(p); k = np.array(k); c = np.array([0, q[1], .7]); k = -k if k @ (np.array(q) - c) < 0 else k
        out.append(np.array(q) + k * push)
    return np.array(out)


def seam(me, pts, r=.0022, mat=BLACK, n=24, push=0.0, sym=False, flat=1.0):
    P = laid(me, pts, n, push, sym)
    if sym:
        P = np.vstack([P, P[:2]])
    return LN.tube(P, r, 6 if r < .004 else 8, mat, flat, (0, 0, 1), 0)


def lamp(centre, axis, r, depth=.09, bezel=CHROME, glass=LAMP, dome=.35):
    a = np.array(axis, float); a /= np.linalg.norm(a)
    b = LN.ring_solid([(r * .84, .012), (r * .90, .020), (r * .985, .010), (r * 1.0, -.012), (r * .98, -depth), (r * .80, -depth), (r * .82, -.01)], centre, a, 28, bezel)
    g = LN.revolve([(r * .86, -.02), (r * .86, .006), (r * .74, .006 + dome * r * .28), (r * .50, .006 + dome * r * .55), (r * .22, .006 + dome * r * .70)], centre, a, 28, glass)
    return LN.join(b, g)


def beetle_rear(sh):
    """Tail lamps on pods, louvres, handle, apron, bumper with two rails, exhausts: read off the rear picture."""
    sh.freeze(); p = {}; tr = lambda q: np.array([q[0], q[1], q[2]], float)
    ell = lambda c, w, h, t, u: [np.array(c) + w * math.cos(a) * np.array(u) + h * math.sin(a) * np.array(t) for a in (2 * math.pi * (k + .5) / 16 for k in range(16))]
    ax = np.array([.22, .93, .28]); ax /= np.linalg.norm(ax); u = np.cross(ax, (0, 0, 1.)); u /= np.linalg.norm(u); t = np.cross(u, ax); c = np.array([.60, 1.765, .605])
    pod = LN.closed_loft([ell(c + ax * d + t * o, 1.13 * w, 1.13 * h, t, u) for d, w, h, o in ((-.20, .050, .085, .015), (-.12, .072, .108, .008), (-.05, .077, .113, 0), (.0, .074, .109, 0), (.012, .066, .101, 0))], PAINT, None, 1.0)
    rim = LN.closed_loft([ell(c + ax * d, w, h, t, u) for d, w, h in ((.0, .068, .103), (.016, .068, .103), (.018, .062, .097))], CHROME, None, 2.0)
    lens = LN.closed_loft([ell(c + ax * d, w, h, t, u) for d, w, h in ((.004, .062, .097), (.024, .061, .096), (.044, .050, .083), (.055, .030, .056))], RED, None, 1.0)
    for k, q in enumerate(lens.F):
        z = (np.mean([lens.V[v] for v in q], 0) - c) @ t; lens.M[k] = AMBER if z > .035 else LAMP if z < -.045 else RED
    p['Tail lamps'] = both(LN.join(pod, rim, lens))
    slot = lambda P, r, n=5: LN.tube(laid(sh, P, n, .0005), r, 6, BLACK, .5, (0, .6, .8), 1.0)
    L = [slot([(x, 1.462 - .10 * x * x, 1.108 - .03 * x * x), (x, 1.485 - .10 * x * x, 1.088 - .03 * x * x), (x, 1.512 - .10 * x * x, 1.067 - .03 * x * x)], .0042) for x in np.linspace(-.36, .36, 37)]
    for k in range(5):
        y, z = 1.625 + .0165 * k, .972 - .0175 * k
        for a, e in ((.045, .135), (.155, .245)):
            m = (a + e) / 2; L += [slot([(sg * a, y - .3 * a * a, z), (sg * m, y - .3 * m * m, z), (sg * e, y - .3 * e * e, z)], .0050) for sg in (1, -1)]
    p['Louvres'] = LN.join(*L)
    hw = [-.15, -.132, -.07, 0, .07, .132, .15]
    hump = LN.closed_loft([[(x, 1.79 + d * (1 - .5 * (abs(x) / .15) ** 3), .775 + q * (1 - .45 * (abs(x) / .15) ** 3)) for d, q in ((-.03, .050), (.022, .056), (.065, .030), (.082, -.004), (.060, -.022), (0, -.026))] for x in hw], PAINT, {3: 2.0}, 1.0)
    p['Lid parts'] = LN.join(hump, LN.revolve([(.018, 0), (.018, .010), (.010, .016)], (0, 1.905, .468), (0, 1, .1), 16, CHROME), LN.tube([(0, 1.915, .466), (0, 1.932, .452), (0, 1.938, .436)], .006, 6, CHROME))
    x = [-.52, -.44, -.30, -.12, 0, .12, .30, .44, .52]
    p['Rear apron'] = LN.closed_loft([[(a, 1.925 - .28 * abs(a) ** 2.2 + d, z) for d, z in ((-.012, .43), (.010, .42), (.018, .34), (.010, .265), (-.012, .255), (-.02, .34))] for a in x], PAINT, None, 2.0)
    x = np.linspace(-.755, .755, 19); y = 2.055 - .27 * np.abs(x / .755) ** 3.2; z0, h = .392, .044
    prof = ((-.010, -h * .7), (.004, -h), (.022, -h * .85), (.036, -h * .3), (.036, h * .3), (.022, h * .85), (.004, h), (-.010, h * .7))
    P = [LN.closed_loft([[(a, b + d - .02, z0 + q) for d, q in prof] for a, b in zip(x, y)], CHROME, None, 1.0)]
    P.append(both(LN.closed_loft([ell((.41, yy, zz), w, d, (0, 1, 0), (1, 0, 0)) for zz, w, d, yy in ((.300, .020, .022, 2.028), (.312, .030, .036, 2.032), (.40, .034, .046, 2.038), (.50, .031, .040, 2.034), (.560, .027, .032, 2.028), (.580, .016, .018, 2.024))], CHROME, None, 1.0)))
    P.append(both(LN.tube([(.625, 1.90, .405), (.622, 1.905, .455), (.600, 1.925, .498), (.555, 1.955, .513), (.47, 1.99, .516), (.41, 2.005, .517), (.30, 2.02, .517), (.20, 2.028, .515), (.155, 2.032, .500), (.130, 2.035, .460), (.128, 2.035, .41)], .0155, 8, CHROME)))
    P.append(both(LN.tube([(.36, 2.02, .39), (.35, 1.90, .40), (.34, 1.78, .41)], .018, 8, BLACK)))
    p['Rear bumper'] = LN.join(*P)
    p['Exhausts'] = both(LN.join(LN.ring_solid([(.021, 0), (.021, -.22), (.017, -.22), (.017, -.004)], (.192, 2.10, .262), (0, 1, -.06), 16, CHROME), LN.revolve([(.0185, -.10), (.0185, -.095), (.010, -.095)], (.192, 2.10, .262), (0, 1, -.06), 16, BLACK)))
    return p


def beetle(points=None):
    sh = beetle_shell(points); sh.freeze(); go = sh.flow; B = BEETLE_LINES; W = {k: go(v) for k, v in B.items()}; fr = dict(frame=.014, frame_h=.004, depth=.006, mats=(CHROME, TINT, RUBBER))
    trims = [seam(sh, B['hood'], .003, n=80, sym=True), seam(sh, B['lid'], .003, n=80, sym=True), seam(sh, B['hood_trim'], .006, CHROME, 24, .002)]
    side = [seam(sh, B[k], .003, n=20) for k in ('door_rear', 'door_front', 'door_top')] + [seam(sh, B['waist'], .008, CHROME, 30, .002, flat=.6)]
    half = lambda k: LN.smooth_closed(np.vstack([W[k], W[k][1:-1][::-1] * [-1, 1, 1]]), 160)
    sh.opening('body', half('windscreen'), (0, 1, -.62), clear=.02, **fr)
    sh.opening('body', half('rear_window'), (0, -1, -.75), clear=.03, **fr)
    for k in ('door_window', 'quarter_window'):
        o = LN.smooth_closed(W[k], 160)
        for sg in (1, -1):
            sh.opening('body', o * [sg, 1, 1], (-sg, 0, -.2), clear=.015, **fr)
    sh.relax(); sh.gap = sh.fit(); sh.fix_normals()
    p = {'Shell': sh, 'Front fenders': both(beetle_fender(True, go)), 'Rear fenders': both(beetle_fender(False, go)), 'Trim': LN.join(*trims, both(LN.join(*side)))}
    p['Wheels'] = both(LN.join(*[wheel(np.array((t / 2, y, .32)) + go.hub(y, .70, .42), .32, .155, .19) for t, y in ((1.316, -1.235), (1.358, 1.165))]))
    p['Headlamps'] = both(lamp((.566, -1.765, .645), (.10, -1, .22), .122, .16))
    ind = LN.closed_loft([[(.592 + r * w * math.cos(a), y, .868 + z0 + h * max(0, math.sin(a)) - .01 * (math.sin(a) < 0)) for a in np.linspace(0, 2 * math.pi, 13)[:-1]] for y, w, h, z0, r in ((-1.50, .6, .022, -.012, .035), (-1.485, 1, .038, -.006, .035), (-1.44, 1, .044, .004, .035), (-1.39, .8, .030, .008, .030), (-1.34, .3, .010, .008, .02))], CHROME)
    amb = LN.closed_loft([[(.592 + w * math.cos(a), y, .885 + h * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 13)[:-1]] for y, w, h in ((-1.515, .020, .014), (-1.505, .029, .021), (-1.47, .031, .024))], AMBER)
    p['Indicators'] = both(LN.join(ind, amb))

    def bumper(sg, y0, ye, z, w=.776):
        x = np.linspace(-w, w, 17); y = y0 + (ye - y0) * np.abs(x / w) ** 3.2; h = .046
        rings = [[(a, b + sg * d, z + c) for d, c in ((-.012, -h * .75), (.004, -h), (.022, -h * .8), (.032, -h * .3), (.032, h * .3), (.022, h * .8), (.004, h), (-.012, h * .75))] for a, b in zip(x, y)]
        blade = LN.closed_loft(rings, CHROME); parts = [blade]
        xr = np.linspace(-.70, .70, 21); f = np.clip((np.abs(xr) - .60) / .10, 0, 1); yr_ = y0 + (ye - y0) * np.abs(xr / w) ** 3.2 + sg * .012; zr = z + .165 - .115 * f ** 1.6
        parts.append(LN.tube(np.stack([xr, yr_, zr], 1), .0165, 8, CHROME))
        ov = LN.closed_loft([[(.383 + k * math.cos(a), y0 + (ye - y0) * .1 + sg * (.028 + q * (1 + math.sin(a)) * .5), zz) for a in np.linspace(0, 2 * math.pi, 9)[:-1]] for zz, k, q in ((z - .062, .022, .03), (z - .05, .033, .045), (z, .035, .055), (z + .11, .031, .05), (z + .19, .027, .042), (z + .21, .017, .025))], CHROME)
        parts.append(both(ov)); parts.append(both(LN.tube([(.30, y0 + .02 * -sg, z), (.29, y0 - sg * .22, z)], .02, 8, BLACK)))
        return LN.join(*parts)
    p['Front bumper'] = bumper(-1, -1.985, -1.80, .39)
    bd = [[(x, y, z) for x, z in ((.60, .262), (.68, .262), (.745, .256), (.752, .235), (.742, .212), (.60, .212))] for y in (-.70, -.4, 0, .4, .80)]
    p['Running boards'] = both(LN.join(LN.closed_loft(bd, BLACK, None, 4), LN.tube([(.755, y, .246) for y in (-.66, -.3, .1, .5, .78)], .009, 8, CHROME)))
    mir = LN.revolve([(.066, .0), (.070, -.010), (.060, -.034), (.036, -.056), (.012, -.064)], (.785, -.50, 1.075), (-.15, 1, .05), 20, CHROME)
    p['Mirrors'] = both(LN.join(mir, LN.tube([(.76, -.485, 1.07), (.70, -.47, 1.02), (.645, -.46, .95)], .008, 8, CHROME)))
    p.update(beetle_rear(sh))
    bench = lambda y, w: LN.join(LN.tube([(-w, y, .60), (-w * .5, y, .61), (w * .5, y, .61), (w, y, .60)], .13, 8, SEAT, .7), LN.tube([(-w, y + .20, .80), (-w * .5, y + .21, .81), (w * .5, y + .21, .81), (w, y + .20, .80)], .16, 8, SEAT, 1.0))
    p['Seats'] = LN.join(both(seat((.29, .02, .48))), bench(.62, .34))
    p['Dashboard'] = LN.join(LN.tube([(-.50, -.50, .93), (-.25, -.545, .945), (0, -.555, .95), (.25, -.545, .945), (.50, -.50, .93)], .075, 8, PAINT, .9),
                             LN.ring_solid([(.180, .009), (.194, 0), (.180, -.009), (.169, 0)], (.29, -.33, .92), (0, 1, .55), 24, RUBBER), LN.tube([(.29, -.52, .82), (.29, -.42, .87), (.29, -.335, .918)], .018, 8, RUBBER),
                             LN.tube([(.12, -.33, .92), (.29, -.325, .925), (.46, -.33, .92)], .010, 6, RUBBER))
    p['Vent window bars'] = both(LN.tube([(.574, -.332, 1.010), (.552, -.292, 1.13), (.530, -.255, 1.262)], .0065, 8, CHROME))
    p['Handles'] = both(LN.tube([(.690, .15, .86), (.717, .12, .865), (.717, .02, .865), (.690, -.01, .86)], .009, 8, CHROME))
    for k in ('Front bumper', 'Rear bumper', 'Running boards', 'Rear apron', 'Lid parts', 'Seats', 'Dashboard', 'Vent window bars', 'Handles'):
        go.bend(p[k])
    for k in ('Headlamps', 'Indicators', 'Tail lamps', 'Exhausts', 'Mirrors'):
        go.carry(p[k])
    return p


ROADSTER_NET = [
    # 0 centre, 1 bonnet bulge, 2 bonnet / cockpit edge, 3 valley, 4 fender crown, 5 shoulder, 6 side, 7 low crease, 8 sill, 9 floor edge, 10 floor centre
    [(0, -2.19, 0.6), (0.25, -2.18, 0.597), (0.5, -2.12, 0.585), (0.64, -2.05, 0.565), (0.76, -1.95, 0.53), (0.8, -1.91, 0.46), (0.82, -1.88, 0.36), (0.82, -1.86, 0.25), (0.78, -1.87, 0.16), (0.7, -1.93, 0.13), (0, -2.12, 0.12)],
    [(0, -2.02, 0.685), (0.25, -2, 0.69), (0.5, -1.95, 0.685), (0.65, -1.88, 0.675), (0.785, -1.79, 0.64), (0.875, -1.78, 0.55), (0.9, -1.75, 0.42), (0.895, -1.74, 0.28), (0.84, -1.74, 0.16), (0.74, -1.75, 0.13), (0, -1.74, 0.12)],
    [(0, -1.72, 0.752), (0.24, -1.71, 0.778), (0.43, -1.68, 0.752), (0.63, -1.65, 0.748), (0.79, -1.6, 0.8), (0.905, -1.57, 0.69), (0.935, -1.56, 0.5), (0.925, -1.56, 0.3), (0.86, -1.56, 0.16), (0.76, -1.56, 0.13), (0, -1.56, 0.12)],
    [(0, -1.38, 0.805), (0.23, -1.37, 0.838), (0.42, -1.36, 0.808), (0.62, -1.355, 0.787), (0.79, -1.35, 0.878), (0.91, -1.35, 0.765), (0.945, -1.35, 0.52), (0.935, -1.35, 0.31), (0.865, -1.35, 0.155), (0.76, -1.35, 0.13), (0, -1.35, 0.12)],
    [(0, -0.98, 0.84), (0.24, -0.97, 0.872), (0.45, -0.96, 0.832), (0.64, -0.95, 0.803), (0.79, -0.95, 0.888), (0.9, -0.95, 0.79), (0.9, -0.95, 0.485), (0.932, -0.95, 0.275), (0.862, -0.95, 0.16), (0.77, -0.95, 0.13), (0, -0.95, 0.12)],
    [(0, -0.72, 0.868), (0.27, -0.7, 0.892), (0.56, -0.6, 0.868), (0.68, -0.55, 0.85), (0.7909, -0.52, 0.8773), (0.8923, -0.5, 0.7831), (0.876, -0.5, 0.446), (0.943, -0.5, 0.312), (0.855, -0.5, 0.17), (0.78, -0.5, 0.13), (0, -0.5, 0.12)],
    [(0, 0, 0.88), (0.32, 0, 0.88), (0.6, 0, 0.87), (0.7, 0, 0.865), (0.7985, 0, 0.8634), (0.8913, 0, 0.7565), (0.882, 0, 0.422), (0.945, 0, 0.336), (0.855, 0, 0.175), (0.78, 0, 0.13), (0, 0, 0.12)],
    [(0, 0.5, 0.92), (0.32, 0.5, 0.9171), (0.6, 0.5, 0.9079), (0.7, 0.5, 0.9014), (0.806, 0.5, 0.8945), (0.9015, 0.5, 0.7763), (0.9, 0.5, 0.401), (0.941, 0.5, 0.365), (0.855, 0.5, 0.18), (0.78, 0.5, 0.13), (0, 0.5, 0.12)],
    [(0, 0.95, 0.9591), (0.3, 0.95, 0.9684), (0.53, 0.95, 0.9657), (0.68, 0.95, 0.9601), (0.8182, 0.95, 0.9523), (0.9293, 0.95, 0.8151), (0.932, 0.95, 0.455), (0.938, 0.95, 0.372), (0.88, 0.95, 0.18), (0.78, 0.95, 0.14), (0, 0.95, 0.13)],
    [(0, 1.36, 0.9696), (0.3, 1.36, 0.9776), (0.54, 1.36, 0.9798), (0.67, 1.36, 0.9818), (0.8146, 1.36, 0.9872), (0.952, 1.36, 0.8388), (0.965, 1.36, 0.6), (0.955, 1.36, 0.36), (0.89, 1.36, 0.18), (0.78, 1.36, 0.15), (0, 1.36, 0.14)],
    [(0, 1.76, 0.9722), (0.29, 1.76, 0.974), (0.53, 1.76, 0.9775), (0.66, 1.755, 0.9801), (0.7861, 1.75, 0.9827), (0.9279, 1.75, 0.8508), (0.955, 1.75, 0.62), (0.935, 1.75, 0.4), (0.87, 1.75, 0.22), (0.77, 1.75, 0.18), (0, 1.75, 0.17)],
    [(0, 2.03, 0.9686), (0.28, 2.028, 0.9687), (0.52, 2.015, 0.9691), (0.65, 2, 0.9668), (0.775, 1.96, 0.9596), (0.865, 1.93, 0.85), (0.9, 1.92, 0.66), (0.9, 1.9, 0.5), (0.85, 1.9, 0.245), (0.74, 1.92, 0.215), (0, 2, 0.2)],
    [(0, 2.12, 0.965), (0.28, 2.117, 0.965), (0.52, 2.105, 0.963), (0.65, 2.09, 0.958), (0.775, 2.06, 0.945), (0.825, 2.045, 0.85), (0.842, 2.035, 0.665), (0.845, 2.02, 0.577), (0.835, 1.98, 0.262), (0.72, 2.01, 0.235), (0, 2.13, 0.215)],
]
ROADSTER_ROWS = [2, 2, 2, 3, 3, 3, 3, 3, 3, 3, 2, 1]
ROADSTER_COLS = [2, 2, 1, 1, 2, 3, 2, 2, 1, 5]


def roadster_shell(points=None):
    net = LN.Net(points or ROADSTER_NET, ROADSTER_ROWS, ROADSTER_COLS, corner=4, caps=((.05, 2.0), (.035, 2.5)),
                 sharp={6: [0, 0, 0, 0, 1.5, 6.0, 6.0, 5.0, 0, 0, 0, 0, 0], 7: [0, 0, 0, 0, 1.5, 6.0, 6.0, 6.0, 1.0, 0, 0, 0, 0], 4: [0, 0, .6, .8, .8, .5, 0, 0, .3, .5, 1.2, 2.5, 3]})
    me = net.build(PAINT); me.net = net; me.flow = LN.Flow(LN.Net(ROADSTER_NET, ROADSTER_ROWS, ROADSTER_COLS), net)
    G = me.patch['tail']; b = len(G) - 1; low = {frozenset(int(v) for v in (G[j, i], G[j, i + 1], G[j + 1, i + 1], G[j + 1, i])) for j in range(b - 2, b) for i in range(G.shape[1] - 1)}
    me.M = [BLACK if frozenset(int(v) for v in q) in low else m for q, m in zip(me.F, me.M)]      # the valance under the tail is black
    me.crease([int(v) for v in G[b - 2]], 5.0); me.crease([int(v) for v in G[b - 4]], 2.0)
    ring = [int(v) for v in G[0]] + [int(v) for v in G[1:, -1]] + [int(v) for v in G[-1, -2::-1]] + [int(v) for v in G[-2:0:-1, 0]]; me.crease(ring, 3.5, True)
    me.gap = me.fit()
    return me


ROADSTER_LINES = dict(
    lamp=[(.86, -1.504, .792), (.79, -1.55, .805), (.69, -1.62, .785), (.63, -1.72, .745), (.619, -1.843, .701), (.612, -1.972, .64), (.604, -2.05, .592), (.626, -2.052, .572), (.694, -1.977, .579), (.764, -1.874, .591), (.805, -1.795, .618), (.838, -1.704, .674), (.866, -1.616, .721), (.874, -1.542, .768)],
    vent=[(.913, -.955, .735), (.912, -.885, .715), (.912, -.797, .637), (.915, -.669, .534), (.92, -.599, .459), (.924, -.537, .405), (.924, -.622, .412), (.919, -.75, .500), (.916, -.86, .607), (.913, -.935, .690)],
    hoodvent=[(0, -1.71, .77), (.15, -1.70, .77), (.225, -1.675, .775), (.215, -1.59, .79), (.19, -1.50, .81), (.12, -1.475, .815), (0, -1.47, .81)],
    grille=[(0, -2.17, .455), (.24, -2.165, .458), (.45, -2.10, .462), (.575, -2.06, .462), (.615, -2.04, .43), (.622, -2.015, .33), (.585, -2.02, .275), (.40, -2.08, .245), (.20, -2.13, .235), (0, -2.14, .232)],
    hoodline=[(.72, -.60, .86), (.735, -1.00, .84), (.735, -1.35, .83), (.70, -1.62, .76), (.60, -1.83, .71), (.45, -1.955, .685), (.25, -1.985, .695), (0, -1.995, .693)],
    door_front=[(.799, -.40, .868), (.893, -.477, .749), (.912, -.492, .518), (.924, -.498, .356), (.9, -.50, .203)],
    door_rear=[(.80, .80, .925), (.862, .827, .907), (.915, .842, .778), (.925, .844, .608), (.926, .783, .455), (.922, .67, .374), (.915, .586, .317), (.91, .407, .271), (.908, -.075, .236), (.904, -.50, .216)],
    taillamp=[(.760, 2.09, .898), (.62, 2.11, .905), (.36, 2.15, .888), (.29, 2.16, .850), (.285, 2.16, .805), (.33, 2.15, .776), (.46, 2.13, .764), (.60, 2.11, .750), (.70, 2.10, .732), (.752, 2.08, .728), (.775, 2.07, .755), (.780, 2.07, .82)],
    cockpit=[(0, -.50, .87), (.35, -.47, .87), (.60, -.40, .868), (.70, -.22, .868), (.705, .10, .87), (.70, .55, .90), (.66, .88, .95), (.55, 1.03, .97), (.38, 1.06, .985), (.20, .92, .98), (0, .88, .97)])


def corvette_rear(b):
    """Spoiler, tail lamps, plate, exhausts and seams of the back, read off the rear picture."""
    p = {}; back = lambda x: 2.155 - .09 * (abs(x) / .8) ** 2.5
    w = [-.80, -.785, -.70, -.50, -.25, 0, .25, .50, .70, .785, .80]
    p['Spoiler'] = LN.closed_loft([[(x, y - .10 * (abs(x) / .8) ** 2.5 - (.03 if abs(x) > .79 else 0), z - (.012 if abs(x) > .79 else 0)) for y, z in
                                    ((1.93, .974), (2.05, .985), (2.160, 1.0), (2.170, .995), (2.200, .912 - .020 * max(0, 1 - abs(x) / .45)), (2.190, .903 - .020 * max(0, 1 - abs(x) / .45)), (2.09, .90), (1.94, .94))] for x in w], PAINT, {2: 3.0, 3: 3.0, 4: 3.0, 5: 3.0}, 3.0)
    p['Fascia fold'] = LN.closed_loft([[(x, back(x) - .035, .668), (x, back(x) + .004, .668), (x, back(x) + .030 - k, .640), (x, back(x) + .024 - k, .612), (x, back(x) + .016 - k, .580), (x, back(x) - .035, .574)] for x, k in
                                        ((-.79, .022), (-.77, .010), (-.60, .0), (-.35, .0), (0, .0), (.35, .0), (.60, .0), (.77, .010), (.79, .022))], PAINT, {1: 2.0, 2: 3.5, 4: 3.5}, 2.0)
    p['Brake light'] = LN.tube([(-.29, 2.172, .955), (-.14, 2.183, .948), (0, 2.187, .944), (.14, 2.183, .948), (.29, 2.172, .955)], .017, 8, BLACK, 1.1)
    def lens(P, mat, d0, d1):
        P = LN.smooth_closed(np.array([(x, back(x), z) for x, z in P]), 16, )
        return LN.closed_loft([P + [0, d0, 0], P + [0, d1, 0], (P - P.mean(0)) * [.93, 1, .90] + P.mean(0) + [0, d1 + .006, 0]], mat, None, 2.0)
    outer = [(.745, .885), (.60, .893), (.525, .890), (.495, .835), (.515, .792), (.66, .787), (.70, .825)]
    inner = [(.475, .888), (.36, .876), (.325, .845), (.335, .796), (.415, .791), (.445, .825)]
    bar = lambda P: LN.tube([(x, back(x) + .010, z) for x, z in P], .0085, 8, GLOW)
    p['Tail lamps'] = both(LN.join(lens(outer, RED, -.022, .000), lens(inner, RED, -.022, .000), bar([(.735, .872), (.690, .815), (.655, .797), (.56, .800), (.515, .803), (.505, .825)]), bar([(.462, .870), (.430, .812), (.405, .800), (.345, .804), (.338, .832), (.360, .862)]),
                                   *[LN.tube([(.768, 2.066, z), (.735 - .3 * (z - .72), 2.082, z)], .004, 6, RUBBER) for z in (.735, .752, .77, .788)]))
    box = lambda x0, x1, y0, y1, z0, z1, mat, k=4.0: LN.closed_loft([[(x, y0, z0), (x, y1, z0), (x, y1, z1), (x, y0, z1)] for x in (x0, x1)], mat, {0: k, 1: k, 2: k, 3: k}, k)
    p['Plate'] = LN.join(LN.closed_loft([[(x, 2.12, z0), (x, 2.185, z0), (x, 2.190, .568), (x, 2.12, .568)] for x, z0 in ((-.315, .43), (-.28, .392), (.28, .392), (.315, .43))], RUBBER, {1: 3.0, 2: 3.0}, 3.0), box(-.165, .165, 2.17, 2.196, .425, .552, SEAT))
    pipe = lambda x: LN.join(LN.ring_solid([(.046, 0), (.047, -.02), (.046, -.12), (.038, -.12), (.037, -.02), (.040, 0)], (x, 2.195, .305), (0, 1, 0), 20, CHROME), LN.revolve([(.040, -.10), (.040, -.09), (.02, -.09)], (x, 2.195, .305), (0, 1, 0), 20, BLACK))
    p['Exhausts'] = LN.join(both(LN.join(pipe(.062), pipe(.188))), LN.closed_loft([[(x, 2.10, z0), (x, 2.172, z0), (x, 2.178, .362), (x, 2.10, .362)] for x, z0 in ((-.285, .27), (-.245, .238), (.245, .238), (.285, .27))], RUBBER, {1: 3.0, 2: 3.0}, 3.0))
    def fairing(y, w, h):                                 # a low cowl behind each seat, laid on the deck
        c = b.flow([(.41 - .05 * (y - .95), y, .97)])[0]; q = b.bvh.ray_cast((c[0], c[1], 2.0), (0, 0, -1))[0]; c = np.array([c[0], c[1], q[2] if q is not None else c[2]])
        return [c + [w * math.cos(t), 0, h * max(0, math.sin(t)) ** .8 - (.02 if math.sin(t) < 0 else .004)] for t in (2 * math.pi * k / 12 for k in range(12))]
    p['Fairings'] = both(LN.join(LN.closed_loft([fairing(*r) for r in ((1.075, .110, .030), (1.09, .122, .040), (1.16, .120, .038), (1.26, .108, .028), (1.38, .085, .013), (1.46, .060, .000))], PAINT, None, 1.5)))
    a = np.linspace(0, 2 * math.pi, 25)[:-1]
    s = [seam(b, [(.80, 2.02, .955), (.88, 1.90, .83), (.93, 1.788, .708)], .003, n=12), seam(b, [(.93, 1.087 + .062 * math.cos(t), .843 + .058 * math.sin(t)) for t in np.r_[a, a[:1]]], .0025, n=40),
         seam(b, [(.875, .885, .895), (.90, .895, .865), (.915, .885, .835)], .014, RUBBER, 6, .001, flat=.4)]
    p['Rear details'] = both(LN.join(*s, seam(b, [(.70, 2.08, .552), (.55, 2.12, .556), (.38, 2.15, .560)], .008, RED, 8, .002, flat=.6), seam(b, [(.952, 1.82, .56), (.945, 1.80, .53), (.94, 1.79, .49)], .007, AMBER, 6, .001, flat=.5)))
    return p


def corvette(points=None):
    b = roadster_shell(points); go = b.flow; B = ROADSTER_LINES; W = {k: go(v) for k, v in B.items()}; hub = {y: go.hub(y, .93, z) for y, z in ((-1.3465, .334), (1.3635, .345))}
    for sg in (1, -1):
        [b.wheel_arch((sg * (.80 + h[0]), y + h[1], .334 if y < 0 else .345), .388, .012) for y, h in hub.items()]
    b.freeze_at(); b.relax(); b.fit(); b.freeze()
    half = lambda k: LN.smooth_closed(np.vstack([W[k], W[k][1:-1][::-1] * [-1, 1, 1]]), 160)
    seams = [seam(b, B[k], .003, n=30) for k in ('door_front', 'door_rear', 'hoodline')]
    b.opening('body', half('cockpit'), (0, 0, -1), frame=.02, frame_h=.004, depth=.32, mats=(BLACK, BLACK, BLACK), clear=.02, wall_in=.02)
    b.opening('body', half('hoodvent'), (0, .2, -1), depth=.03, mats=(BLACK, BLACK, BLACK), clear=.01)
    b.opening('nose', half('grille'), (0, 1, 0), depth=.06, mats=(BLACK, BLACK, BLACK), clear=.008)
    for sg in (1, -1):
        o = lambda k: LN.smooth_closed(W[k] * [sg, 1, 1], 160)
        b.opening('body', o('lamp'), (-sg * .4, .5, -.75), frame=.006, frame_h=0, depth=.004, mats=(BLACK, GLASS, BLACK), clear=.01)
        b.opening('body', o('vent'), (-sg, 0, 0), depth=.04, mats=(BLACK, BLACK, BLACK), clear=.01)
    for sg in (1, -1):
        b.opening('tail', LN.smooth_closed(W['taillamp'] * [sg, 1, 1], 160), (0, -1, 0), depth=.028, mats=(BLACK, BLACK, BLACK), clear=.010)
    b.relax(); b.gap = b.fit(); b.fix_normals(); b.freeze()
    p = {'Body': b, 'Seams': both(LN.join(*seams))}
    p['Wheels'] = both(LN.join(wheel(np.array((.80, -1.3465, .334)) + hub[-1.3465], .334, .245, .245, 'SPOKE'), wheel(np.array((.7835, 1.3635, .345)) + hub[1.3635], .345, .285, .255, 'SPOKE')))
    p['Windscreen'] = windscreen([(0, -.75, .875), (.40, -.70, .872), (.68, -.58, .868), (.80, -.48, .866)], [(0, 0, 1.232), (.30, .015, 1.228), (.54, .06, 1.214), (.635, .11, 1.200)])
    p['Seats'] = both(seat((.40, .43, .46)))
    p['Dashboard'] = LN.join(LN.tube([(-.68, -.33, .80), (-.35, -.40, .83), (0, -.42, .83), (.35, -.40, .83), (.68, -.33, .80)], .085, 8, BLACK, .7), LN.ring_solid([(.165, .012), (.185, 0), (.165, -.012), (.150, 0)], (-.38, -.16, .82), (0, 1, .45), 24, RUBBER))
    p['Mirrors'] = both(LN.join(LN.closed_loft([[(.975 + o + r * .115 * sq(math.cos(t)), y, .945 + r * .058 * sq(math.sin(t)) + .012 * math.cos(t)) for t in (2 * math.pi * k / 12 for k in range(12))] for y, r, o in ((-.265, .50, -.02), (-.245, .80, -.01), (-.20, .97, 0), (-.13, 1.0, 0), (-.125, .92, 0))], PAINT, None, 1.0),
                                LN.tube([(.815, -.26, .85), (.86, -.235, .885), (.91, -.205, .915)], [.034, .027, .03], 8, PAINT, .6)))
    bar = [(-.59, -2.035, .385), (-.40, -2.135, .378), (-.20, -2.175, .374), (0, -2.19, .372), (.20, -2.175, .374), (.40, -2.135, .378), (.59, -2.035, .385)]
    mesh = [LN.tube([(x, y + .035, z + d) for x, y, z in bar], .006, 6, RUBBER) for d in (-.105, -.07, -.035, .035, .07)]
    p['Grille'] = LN.join(LN.tube(bar, .011, 8, CHROME, 1.0), *mesh)
    p['Lights'] = both(LN.join(seam(b, [(.80, -1.60, .78), (.70, -1.70, .74), (.645, -1.84, .69), (.625, -1.98, .625)], .009, LAMP, 16, .004, flat=.6), go.carry(lamp((.735, -1.80, .672), (.2, -.75, .62), .040, .03, CHROME, LAMP)),
                               seam(b, [(.90, -1.735, .57), (.915, -1.745, .47), (.905, -1.76, .37)], .009, AMBER, 12, .001, flat=.5)))
    p['Lip'] = LN.tube([(x, y + .05, z) for x, y, z in [(-.80, -1.76, .125), (-.74, -1.88, .12), (-.58, -1.99, .115), (-.30, -2.07, .11), (0, -2.10, .11), (.30, -2.07, .11), (.58, -1.99, .115), (.74, -1.88, .12), (.80, -1.76, .125)]], .040, 8, BLACK, .5)
    p['Louvres'] = LN.join(*[LN.tube([(-hw, y, z - .004), (0, y - .012, z + .004), (hw, y, z - .004)], .011, 6, BLACK, .5) for y, z, hw in ((-1.66, .765, .19), (-1.615, .774, .20), (-1.57, .783, .20), (-1.525, .792, .18))])
    p.update(corvette_rear(b))
    for k in ('Windscreen', 'Seats', 'Dashboard', 'Grille', 'Lip', 'Louvres', 'Spoiler', 'Fascia fold', 'Brake light', 'Tail lamps', 'Plate', 'Exhausts'):
        go.bend(p[k])
    go.carry(p['Mirrors'])
    return p


def sq(c, e=.75):
    return math.copysign(abs(c) ** e, c)


def windscreen(base, top, r=.022):
    """Raked glass of one bent sheet with a frame: base and top are half lines from the centre to the pillar."""
    f = lambda P, n: (lambda Q: np.vstack([Q[:0:-1] * [-1, 1, 1], Q]))(LN.resample(LN.spline(np.arange(len(P)) * 1.0, np.array(P, float), np.linspace(0, len(P) - 1, 40)), n))
    a, c = f(base, 7), f(top, 7); rows = [a + (c - a) * t + np.array([0, -.03, .02]) * 4 * t * (1 - t) for t in np.linspace(0, 1, 6)]; g = LN.Mesh()
    ids = [[[g.add([p + [0, d, 0]])[0] for p in row] for row in rows] for d in (0, .006)]; m = len(a)
    for j in range(5):
        for i in range(m - 1):
            for q in ((ids[0][j][i], ids[0][j][i + 1], ids[0][j + 1][i + 1], ids[0][j + 1][i]), (ids[1][j][i], ids[1][j + 1][i], ids[1][j + 1][i + 1], ids[1][j][i + 1])):
                g.quad(q, CLEAR)
    edge = [(0, i) for i in range(m)] + [(j, m - 1) for j in range(1, 6)] + [(5, i) for i in range(m - 2, -1, -1)] + [(j, 0) for j in range(4, 0, -1)]
    for (j, i), (k, l) in zip(edge, edge[1:] + edge[:1]):
        g.quad((ids[0][j][i], ids[1][j][i], ids[1][k][l], ids[0][k][l]), CLEAR)
    g.fix_normals()
    side = [r_[0] for r_ in rows]; other = [r_[-1] for r_ in rows]
    return LN.join(g, LN.tube(side + list(c[1:-1]) + other[::-1], r, 8, BLACK, 1.0, (0, .3, 1)), LN.tube(a, r * .7, 8, BLACK))


def seat(at):
    """Bucket seat: a cushion and a back with bolsters and a head rest, each one closed loft."""
    def ring(c, w, d, hollow, along):                 # w wide, d thick, the front face hollowed between two bolsters
        u = np.array([1., 0, 0]); v = np.array(along, float); v /= np.linalg.norm(v)
        P = [(-1, -.2), (-.92, .75), (-.70, 1), (-.42, 1 - hollow), (0, 1 - hollow * 1.15), (.42, 1 - hollow), (.70, 1), (.92, .75), (1, -.2), (.80, -.85), (0, -1), (-.80, -.85)]
        return [np.array(c) + u * a * w + v * b * d for a, b in P]
    x, y, z = at; back = (0, -1, .28)
    B = [ring((x, y + dy, z + dz), w, d, h, back) for dy, dz, w, d, h in ((.10, .02, .20, .07, .3), (.13, .12, .235, .09, .7), (.18, .30, .245, .085, .7), (.225, .43, .22, .065, .6), (.245, .485, .15, .05, .4), (.26, .53, .125, .05, .2), (.27, .59, .12, .05, .1), (.275, .625, .09, .035, .0))]
    C = [ring((x, y + dy, z + dz), w, d, h, (0, 0, 1)) for dy, dz, w, d, h in ((.12, .02, .20, .07, .5), (-.05, .02, .24, .085, .55), (-.25, .04, .24, .085, .45), (-.36, .04, .21, .06, .3))]
    return LN.join(LN.closed_loft(B, SEAT, None, 1.0), LN.closed_loft(C, SEAT, None, 1.0))
