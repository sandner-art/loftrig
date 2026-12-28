# SPDX-License-Identifier: GPL-3.0-or-later
"""Spine polylines with arc-length parameter and rotation-minimising (parallel-transport, double reflection) frames."""
import math
from mathutils import Vector


def catmull(points, sub=12):
    """Smooth polyline through control points (centripetal-free uniform Catmull-Rom), ends included."""
    P = [Vector(p) for p in points]
    if len(P) < 3:
        return [P[0].lerp(P[-1], k / sub) for k in range(sub + 1)]
    ext = [P[0] * 2 - P[1]] + P + [P[-1] * 2 - P[-2]]
    out = []
    for i in range(1, len(ext) - 2):
        p0, p1, p2, p3 = ext[i - 1], ext[i], ext[i + 1], ext[i + 2]
        for k in range(sub):
            t = k / sub
            out.append(0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t + (-p0 + 3 * p1 - 3 * p2 + p3) * t ** 3))
    out.append(P[-1].copy())
    return out


class Spine:
    def __init__(self, points, up=(0, 0, 1), closed=False):
        pts = [Vector(p) for p in points]
        self.closed = closed
        self.pts = [pts[0]] + [p for a, p in zip(pts, pts[1:]) if (p - a).length > 1e-9]
        if closed:
            if (self.pts[-1] - self.pts[0]).length < 1e-9:
                self.pts.pop()
            self.pts.append(self.pts[0].copy())       # explicit closing point; frames corrected for holonomy below
        if len(self.pts) < 2:
            raise ValueError("The spine needs at least two distinct points")
        self.cum = [0.0]
        for a, b in zip(self.pts, self.pts[1:]):
            self.cum.append(self.cum[-1] + (b - a).length)
        self.length = self.cum[-1]
        n = len(self.pts)
        T = []
        for i in range(n):
            if closed:
                a, b = self.pts[(i - 1) % (n - 1)], self.pts[(i + 1) % (n - 1)]
            else:
                a, b = self.pts[max(0, i - 1)], self.pts[min(n - 1, i + 1)]
            T.append((b - a).normalized())
        up = Vector(up)
        N0 = up - up.dot(T[0]) * T[0]
        if N0.length < 1e-6:
            N0 = Vector((0, 1, 0)) - T[0].y * T[0]
        N0.normalize()
        N = [N0]
        for i in range(n - 1):                      # double reflection (Wang et al. 2008)
            v1 = self.pts[i + 1] - self.pts[i]
            c1 = v1.dot(v1)
            rL = N[i] - (2 / c1) * v1.dot(N[i]) * v1
            tL = T[i] - (2 / c1) * v1.dot(T[i]) * v1
            v2 = T[i + 1] - tL
            c2 = v2.dot(v2)
            Ni = rL - (2 / c2) * v2.dot(rL) * v2 if c2 > 1e-14 else rL
            Ni = Ni - Ni.dot(T[i + 1]) * T[i + 1]
            N.append(Ni.normalized())
        if closed:
            # holonomy: the transported normal comes back rotated about T0; spread the correction along the length
            a = N[-1]
            ang = math.atan2(N[0].cross(a).dot(T[0]), N[0].dot(a))
            from mathutils import Matrix
            for i in range(n):
                f = self.cum[i] / self.length
                N[i] = (Matrix.Rotation(-ang * f, 3, T[i]) @ N[i]).normalized()
        self.T, self.N = T, N

    def at(self, t):
        """Position, tangent, up (N) and side (S = N x T) at normalised arc length t in 0..1."""
        s = max(0.0, min(1.0, t)) * self.length
        i = 0
        lo, hi = 0, len(self.cum) - 2
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if self.cum[mid] <= s:
                lo = mid
            else:
                hi = mid - 1
        i = lo
        seg = self.cum[i + 1] - self.cum[i]
        f = (s - self.cum[i]) / seg if seg > 0 else 0.0
        P = self.pts[i].lerp(self.pts[i + 1], f)
        T = self.T[i].lerp(self.T[i + 1], f).normalized()
        N = self.N[i].lerp(self.N[i + 1], f)
        N = (N - N.dot(T) * T).normalized()
        return P, T, N, N.cross(T)
