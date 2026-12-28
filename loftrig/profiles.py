# SPDX-License-Identifier: GPL-3.0-or-later
"""Section profiles: built-in shapes, extraction helpers and quad-friendly resampling.

Every resampled closed profile: 2D (x across, y up), exactly N points (N even), point 0 is the top-centre
crossing, walk goes towards +x first (clockwise from the front), optional mirror symmetry, centred on the centroid.
That convention lets profiles blend point by point with no twist."""
import math
TAU = 2.0 * math.pi


def superellipse(w=1.0, h=1.0, exponent=2.0, n=256):
    e = max(0.5, exponent)
    out = []
    for k in range(n):
        a = TAU * k / n
        c, s = math.cos(a), math.sin(a)
        out.append((math.copysign(abs(c) ** (2.0 / e), c) * w / 2, math.copysign(abs(s) ** (2.0 / e), s) * h / 2))
    return out


def circle(d=1.0, n=256):
    return superellipse(d, d, 2.0, n)


def rounded_rect(w=1.0, h=0.6, r=0.15, n_arc=24):
    r = max(1e-4, min(r, w / 2 - 1e-4, h / 2 - 1e-4))
    out = []
    for cx, cy, a0 in ((w / 2 - r, h / 2 - r, 0.0), (-w / 2 + r, h / 2 - r, 90.0), (-w / 2 + r, -h / 2 + r, 180.0),
                       (w / 2 - r, -h / 2 + r, 270.0)):
        for k in range(n_arc + 1):
            a = math.radians(a0 + 90.0 * k / n_arc)
            out.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return out


def aerofoil(chord=1.0, thickness=0.12, camber=0.0, camber_pos=0.4, n=160):
    """NACA-4-digit style section; the trailing edge is closed with a small round (no knife edge, so it subdivides cleanly).
    Leading edge at x = -chord/2."""
    t, m, p = thickness, camber, camber_pos

    def yt(x):
        return 5 * t * (0.2969 * math.sqrt(max(x, 0)) - 0.1260 * x - 0.3516 * x * x + 0.2843 * x ** 3 - 0.1015 * x ** 4)

    def yc(x):
        if m == 0:
            return 0.0
        return m / p ** 2 * (2 * p * x - x * x) if x < p else m / (1 - p) ** 2 * ((1 - 2 * p) + 2 * p * x - x * x)
    xe = 0.97
    up, lo = [], []
    for k in range(n + 1):
        x = xe * 0.5 * (1 - math.cos(math.pi * k / n))
        h = max(yt(x), 0.0)
        up.append((x, yc(x) + h))
        lo.append((x, yc(x) - h))
    (xu, yu), (xl, yl) = up[-1], lo[-1]
    cy, rr = (yu + yl) / 2, max(1e-4, (yu - yl) / 2)
    te = [(xe + rr * math.sin(math.pi * k / 12), cy + rr * math.cos(math.pi * k / 12)) for k in range(1, 12)]
    pts = up[::-1] + lo[1:] + te[::-1]
    return [((x - 0.5) * chord, y * chord) for x, y in pts]


def flat_plate(w=1.0, h=0.08):
    return rounded_rect(w, h, h * 0.49, 12)


BUILTIN = {
    'CIRCLE': lambda q: circle(1.0),
    'SUPERELLIPSE': lambda q: superellipse(1.0, 1.0, q.get('exponent', 3.0)),
    'ROUNDED_RECT': lambda q: rounded_rect(1.0, 1.0, q.get('corner', 0.25)),
    'AEROFOIL': lambda q: aerofoil(1.0, q.get('thickness', 0.12), q.get('camber', 0.0)),
    'FLAT_PLATE': lambda q: flat_plate(1.0, q.get('thickness', 0.08)),
}


def signed_area(pts):
    return sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1] for i in range(len(pts))) / 2


def centroid(pts):
    A = cx = cy = 0.0
    for i in range(len(pts)):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % len(pts)]
        c = x0 * y1 - x1 * y0
        A += c
        cx += (x0 + x1) * c
        cy += (y0 + y1) * c
    if abs(A) < 1e-12:
        return sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
    return cx / (3 * A), cy / (3 * A)


def bbox(pts):
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return min(xs), max(xs), min(ys), max(ys)


def dedupe(pts, closed, eps=1e-9):
    out = []
    for p in pts:
        if not out or math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > eps:
            out.append(tuple(p))
    if closed and len(out) > 2 and math.hypot(out[0][0] - out[-1][0], out[0][1] - out[-1][1]) <= eps:
        out.pop()
    return out


MAX_DENSITY = 0.0


def _weights(pts, closed, curvature):
    n = len(pts)
    segs = n if closed else n - 1
    L = [math.hypot(pts[(i + 1) % n][0] - pts[i][0], pts[(i + 1) % n][1] - pts[i][1]) for i in range(segs)]
    tot = sum(L) or 1.0
    if curvature <= 0:
        return L

    def ang(k):
        if not closed and (k <= 0 or k >= n - 1):
            return 0.0
        a, b, c = pts[(k - 1) % n], pts[k % n], pts[(k + 1) % n]
        u, v = (b[0] - a[0], b[1] - a[1]), (c[0] - b[0], c[1] - b[1])
        return abs(math.atan2(u[0] * v[1] - u[1] * v[0], u[0] * v[0] + u[1] * v[1]))
    turn = [0.5 * (ang(i) + ang(i + 1)) for i in range(segs)]
    tt = sum(turn) or 1.0
    # curvature weighting, with the local sample density capped (no near-coincident points at hard corners)
    w = [L[i] / tot + curvature * turn[i] / tt for i in range(segs)]
    return [min(w[i], MAX_DENSITY * L[i] / tot) for i in range(segs)] if MAX_DENSITY > 0 else w


def _walk(pts, closed, weights, count):
    n, segs = len(pts), len(weights)
    cum = [0.0]
    for w in weights:
        cum.append(cum[-1] + w)
    total, steps, k, out = cum[-1], (count if closed else count - 1), 0, []
    for s in range(count):
        target = total * s / steps
        while k < segs - 1 and cum[k + 1] < target:
            k += 1
        f = min(1.0, max(0.0, (target - cum[k]) / (weights[k] or 1e-12)))
        a, b = pts[k], pts[(k + 1) % n]
        out.append((a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f))
    return out


def _crossing(pts, cx, top=True):
    best, n = None, len(pts)
    for i in range(n):
        (x0, y0), (x1, y1) = pts[i], pts[(i + 1) % n]
        if (x0 - cx) * (x1 - cx) <= 0 and abs(x1 - x0) > 1e-12:
            f = (cx - x0) / (x1 - x0)
            y = y0 + (y1 - y0) * f
            if best is None or (y > best[2] if top else y < best[2]):
                best = (i, f, y)
    if best is None:
        i = (max if top else min)(range(n), key=lambda k: pts[k][1])
        return i, 0.0, pts[i][1]
    return best


def _roll_to(pts, i, f):
    a, b = pts[i], pts[(i + 1) % len(pts)]
    p = (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)
    return dedupe([p] + pts[i + 1:] + pts[:i + 1], True)


def normalise_closed(pts):
    pts = dedupe(list(pts), True)
    if signed_area(pts) > 0:
        pts = pts[::-1]
    cx, _ = centroid(pts)
    i, f, _ = _crossing(pts, cx, True)
    return _roll_to(pts, i, f)


def resample_closed(pts, count, symmetric=False, curvature=0.6, centre=True):
    count = max(4, int(count) + (int(count) % 2))
    loop = normalise_closed(pts)
    cx, cy = centroid(loop)
    if symmetric:
        ib, fb, _ = _crossing(loop, cx, False)
        a, b = loop[ib], loop[(ib + 1) % len(loop)]
        right = dedupe(loop[:ib + 1] + [(a[0] + (b[0] - a[0]) * fb, a[1] + (b[1] - a[1]) * fb)], False)
        half = count // 2
        rs = _walk(right, False, _weights(right, False, curvature), half + 1)
        rs = [(cx if k in (0, half) else max(cx + 1e-6, x), y) for k, (x, y) in enumerate(rs)]
        out = rs + [(2 * cx - x, y) for x, y in rs[1:half][::-1]]
    else:
        out = _walk(loop, True, _weights(loop, True, curvature), count)
    if centre:
        out = [(x - cx, y - cy) for x, y in out]
    return out


def resample_open(pts, count, curvature=0.3):
    pts = dedupe(list(pts), False)
    if pts[0][0] > pts[-1][0]:
        pts = pts[::-1]
    return _walk(pts, False, _weights(pts, False, curvature), max(2, int(count)))


def normalise_size(pts):
    x0, x1, y0, y1 = bbox(pts)
    w, h = max(x1 - x0, 1e-9), max(y1 - y0, 1e-9)
    return [(x / w, y / h) for x, y in pts], (w, h)


def twist_of(a, b):
    """Mean absolute angle (degrees) between matching points of two resampled profiles around their centroids."""
    ca, cb = centroid(a), centroid(b)
    tot = 0.0
    for p, q in zip(a, b):
        d = (math.atan2(q[1] - cb[1], q[0] - cb[0]) - math.atan2(p[1] - ca[1], p[0] - ca[0]) + math.pi) % TAU - math.pi
        tot += abs(d)
    return math.degrees(tot / len(a))
