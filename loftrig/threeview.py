# SPDX-License-Identifier: GPL-3.0-or-later
"""Form from views. Length runs along Y (nose towards -Y, Blender's front).
side: silhouette (y, z) seen along X; top: silhouette (y, x) seen along Z; front: section (x, z) seen along Y.
Side gives the spine height and the height envelope, top gives the width envelope and lateral spine, front gives the section."""
import math
from . import profiles as PR
from .loft import default_station
from .spine import catmull, Spine


def extent(poly, u):
    """min / max of v where the closed polyline of (u, v) points crosses u."""
    vs = []
    n = len(poly)
    for k in range(n):
        (u0, v0), (u1, v1) = poly[k], poly[(k + 1) % n]
        if (u0 - u) * (u1 - u) <= 0 and abs(u1 - u0) > 1e-12:
            vs.append(v0 + (v1 - v0) * (u - u0) / (u1 - u0))
    return (min(vs), max(vs)) if len(vs) >= 2 else None


def build_spec(side, top, front, stations=12, points=32, inset=0.015, segments=3, symmetric=True, front_b=None, blend_fn=None,
               spacing='COSINE'):
    y0 = max(min(p[0] for p in side), min(p[0] for p in top))
    y1 = min(max(p[0] for p in side), max(p[0] for p in top))
    L = y1 - y0
    sp_ = (lambda k: 0.5 * (1 - math.cos(math.pi * k / (stations - 1)))) if spacing == 'COSINE' else (lambda k: k / (stations - 1))
    ys = [y0 + L * (inset + (1 - 2 * inset) * sp_(k)) for k in range(stations)]
    cen, dims = [], []
    for y in ys:
        ez, ex = extent(side, y), extent(top, y)
        if ez is None or ex is None:
            continue
        cen.append(((ex[0] + ex[1]) / 2, y, (ez[0] + ez[1]) / 2))
        dims.append((max(1e-3, ex[1] - ex[0]), max(1e-3, ez[1] - ez[0])))
    spine = catmull(cen, 8)
    sp = Spine(spine)
    st = []
    for c, (w, h) in zip(cen, dims):
        best = min(range(len(sp.pts)), key=lambda i: (sp.pts[i] - __import__('mathutils').Vector(c)).length)
        st.append(default_station(sp.cum[best] / sp.length, sx=w, sy=h, blend=blend_fn(c, w, h) if blend_fn else 0.0))
    prof, _ = PR.normalise_size(PR.resample_closed(front, 256, symmetric))
    prof_b = PR.normalise_size(PR.resample_closed(front_b, 256, symmetric))[0] if front_b else None
    return dict(kind='LOFT', template='THREE_VIEW', spine=[tuple(p) for p in spine], up=(0, 0, 1), lock=(0, -1, 0),
                profile_a=prof, profile_b=prof_b, closed=True, symmetric=symmetric, points=points, curvature=0.3, stations=st,
                segments=segments, cap_start='DOME', cap_end='DOME', cap_depth=0.4, support=True)
