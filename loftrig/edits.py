# SPDX-License-Identifier: GPL-3.0-or-later
"""0.18: station and spine edits on package-driven rigs. The stored spec holds the stations as generated from the hard points;
the rig's station list holds them as edited. When a hard point changes, the difference is carried onto the new stations."""
import math
from mathutils import Vector
from .loft import pchip
from .spine import Spine

RATIO, DIFF = ('sx', 'sy'), ('twist', 'ox', 'oy', 'blend')
KEYS = ('t',) + RATIO + DIFF
EPS = 1e-5


def _val(s, k):
    return s.get(k, 1.0 if k in RATIO else 0.0)


def _curve(stations, k):
    st = sorted(stations, key=lambda s: s['t'])
    return pchip([s['t'] for s in st], [_val(s, k) for s in st])


def _delta(cur, base):
    d = {}
    for k in RATIO:
        r = _val(cur, k) / max(1e-9, base[k])
        d[k] = 1.0 if abs(r - 1.0) < EPS else r
    for k in DIFF:
        x = _val(cur, k) - base[k]
        d[k] = 0.0 if abs(x) < EPS else x
    return d


def _apply(gen, d):
    out = {k: _val(gen, k) * d[k] for k in RATIO}
    out.update({k: _val(gen, k) + d[k] for k in DIFF})
    out['blend'] = max(0.0, min(1.0, out['blend']))
    return out


def merge_stations(cur, base, new):
    """cur: edited stations with 'sid' (index + 1 of the generated station; -1 = added by the user; 0 = unknown, before 0.18).
    base: stations generated last time. new: stations generated now. Returns the new list, each with its 'sid'."""
    if len(cur) < 2 or len(base) < 2:
        return [dict(s, sid=k + 1) for k, s in enumerate(new)]
    cur = [dict(s) for s in cur]
    if all(s.get('sid', 0) == 0 for s in cur):
        if len(cur) == len(base):
            for k, s in enumerate(cur):
                s['sid'] = k + 1
        else:
            for s in cur:
                k = min(range(len(base)), key=lambda q: abs(base[q]['t'] - s['t']))
                s['sid'] = k + 1 if abs(base[k]['t'] - s['t']) < 1e-3 else -1
    fb, fn = {k: _curve(base, k) for k in RATIO + DIFF}, {k: _curve(new, k) for k in RATIO + DIFF}
    by = {s['sid']: s for s in cur if 0 < s['sid'] <= len(base)}
    out = []
    if len(base) == len(new):
        for k, g in enumerate(new):
            s = by.get(k + 1)
            if s is None:
                continue                                  # the user removed this station
            dt = s['t'] - base[k]['t']
            r = _apply(g, _delta(s, {q: _val(base[k], q) for q in RATIO + DIFF}))
            r.update(t=max(0.0, min(1.0, g['t'] + (dt if abs(dt) > EPS else 0.0))), sid=k + 1, shape=s.get('shape'))
            out.append(r)
    else:                                                 # another station count: carry the edits by position
        pts = sorted(((s['t'], _delta(s, {q: fb[q](s['t']) for q in fb})) for s in cur), key=lambda q: q[0])
        for k, g in enumerate(new):
            d = {q: _lerp([(t, e[q]) for t, e in pts], g['t']) for q in RATIO + DIFF}
            out.append(dict(_apply(g, d), t=g['t'], sid=k + 1, shape=None))
    for s in cur:
        if s['sid'] not in by or by[s['sid']] is not s:
            t = s['t']
            r = _apply({q: fn[q](t) for q in fn}, _delta(s, {q: fb[q](t) for q in fb}))
            out.append(dict(r, t=t, sid=-1, shape=s.get('shape')))
    if len(out) < 2:
        return [dict(s, sid=k + 1) for k, s in enumerate(new)]
    return sorted(out, key=lambda s: s['t'])


def _lerp(pts, t):
    if t <= pts[0][0]:
        return pts[0][1]
    for (t0, a), (t1, b) in zip(pts, pts[1:]):
        if t0 <= t <= t1:
            return a + (b - a) * (t - t0) / max(1e-9, t1 - t0)
    return pts[-1][1]


def merge_spine(cur, base, new):
    """Spine points generated now, plus what the user changed since the last generation."""
    cur, base, new = ([Vector(p) for p in q] for q in (cur, base, new))
    if len(cur) == len(base) and all((a - b).length < EPS for a, b in zip(cur, base)):
        return [tuple(p) for p in new]
    if len(cur) == len(base) == len(new):
        return [tuple(n + (a - b)) for a, b, n in zip(cur, base, new)]
    sc, sb, sn = Spine(cur), Spine(base), Spine(new)
    n = max(len(cur), len(new))
    return [tuple(sn.at(k / (n - 1))[0] + sc.at(k / (n - 1))[0] - sb.at(k / (n - 1))[0]) for k in range(n)]
