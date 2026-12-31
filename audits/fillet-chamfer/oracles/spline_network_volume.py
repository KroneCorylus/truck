#!/usr/bin/env python3
"""Material volume of chamfer/equal_dist_complex/C1, independent of Truck and OCCT.

The block is the degree 7 cap in tests/chamfer-spline-network.fixture (lengths times ten)
swept by one unit of z, with both rims chamfered. Both ends are graphs over the plan, so the
removed volume is the integral over the plan of the deepest bevel. A bevel is ruled between
its two contacts, each the point of a support nearest a step of the requested distance along
that support's tangent plane, perpendicular to the edge. Needs numpy; takes about half a minute.
"""
import json
import pathlib
import numpy as np

FIXTURE = pathlib.Path(__file__).parents[3] / "truck-shapeops/tests/chamfer-spline-network.fixture"
DEGREE = 7
# Sides are (parameter held fixed, its value): outer, inner, left, right.
SIDES = [(0, 0.0), (0, 1.0), (1, 0.0), (1, 4.0)]
DISTANCES = {1: [0.1, 0.1, 0.08, 0.08], -1: [0.1, 0.1, 0.08, 0.15]}  # bottom, top
WIDTH = {0: 0.45, 1: 0.6}  # how far, in parameters, a bevel can reach


def basis(knots, degree, t):
    """Span and nonzero basis functions; the end spans continue past the knot range."""
    span = np.clip(np.searchsorted(knots, t, side="right") - 1, degree, len(knots) - degree - 2)
    values = np.zeros((len(t), degree + 1))
    values[:, 0] = 1
    for j in range(1, degree + 1):
        carry = np.zeros(len(t))
        for r in range(j):
            right, left = knots[span + r + 1] - t, t - knots[span + 1 - j + r]
            weight = values[:, r] / (right + left)
            values[:, r] = carry + right * weight
            carry = left * weight
        values[:, j] = carry
    return span, values


class Surface:
    def __init__(self, points, knots, degrees):
        self.points, self.knots, self.degrees = points, knots, degrees

    def __call__(self, uv):
        (k, a), (l, b) = (basis(self.knots[i], self.degrees[i], uv[i]) for i in (0, 1))
        p, q = self.degrees
        rows = (k[:, None] - p + np.arange(p + 1))[:, :, None]
        columns = (l[:, None] - q + np.arange(q + 1))[:, None, :]
        return np.einsum("ij,ik,ijkm->im", a, b, self.points[rows, columns])

    def derivative(self, axis):
        points, knots, p = np.moveaxis(self.points, axis, 0), self.knots[axis], self.degrees[axis]
        count = len(points) - 1
        gaps = knots[p + 1 : p + 1 + count] - knots[1 : 1 + count]
        points = p * np.diff(points, axis=0) / gaps[:, None, None]
        degrees, kv = list(self.degrees), list(self.knots)
        degrees[axis] -= 1
        kv[axis] = knots[1:-1]
        return Surface(np.moveaxis(points, 0, axis), kv, degrees)


knots, points = json.loads(FIXTURE.read_text())
KNOTS = [np.array(k) for k in knots]
S = Surface(np.array(points) * 10, KNOTS, [DEGREE, DEGREE])
D = [S.derivative(0), S.derivative(1)]
DD = [[D[i].derivative(j) for j in (0, 1)] for i in (0, 1)]


def dot(a, b):
    return (a * b).sum(-1)


def unit(a):
    return a / np.linalg.norm(a, axis=-1, keepdims=True)


def nearest_on_cap(target, uv):
    for _ in range(50):
        r, (du, dv) = S(uv) - target, (D[0](uv), D[1](uv))
        a, c = dot(du, du) + dot(r, DD[0][0](uv)), dot(dv, dv) + dot(r, DD[1][1](uv))
        b, f, g = dot(du, dv) + dot(r, DD[0][1](uv)), dot(r, du), dot(r, dv)
        step = np.stack([c * f - b * g, a * g - b * f]) / (a * c - b * b)
        uv = uv - step
        if abs(step).max() < 1e-13:
            return S(uv)
    raise ArithmeticError("cap contact")


def nearest_on_wall(target, uv, along):
    for _ in range(50):
        r, d = (S(uv) - target)[:, :2], D[along](uv)[:, :2]
        step = dot(r, d) / (dot(d, d) + dot(r, DD[along][along](uv)[:, :2]))
        uv[along] = uv[along] - step
        if abs(step).max() < 1e-13:
            return np.column_stack([S(uv)[:, :2], target[:, 2]])
    raise ArithmeticError("wall contact")


def contacts(fixed, value, distance, inward, t):
    """Wall and cap contacts of the edge at parameters `t`; `inward` is the z direction in."""
    along = 1 - fixed
    uv = np.empty((2, len(t)))
    uv[along], uv[fixed] = t, value
    p, tangent = S(uv), unit(D[along](uv))
    square = lambda v: unit(v - dot(v, tangent)[:, None] * tangent)
    down = square(np.broadcast_to([0, 0, float(inward)], p.shape))
    across = square(D[fixed](uv) * (1 if value == 0 else -1))
    return (
        nearest_on_wall(p + distance * down, uv.copy(), along),
        nearest_on_cap(p + distance * across, uv.copy()),
    )


def hermite(values, slopes, start, step, t):
    i = np.clip(((t - start) / step).astype(int), 0, len(values) - 2)
    x = ((t - start) / step - i)[:, None]
    a, b, p, q = values[i], values[i + 1], slopes[i] * step, slopes[i + 1] * step
    c, d = 3 * (b - a) - 2 * p - q, 2 * (a - b) + p + q
    return a + x * (p + x * (c + x * d)), (p + x * (2 * c + 3 * x * d)) / step


def removed(count):
    """Midpoint rule on `count` by `2 count` cells."""
    grid = [(np.arange(n) + 0.5) * w / n for n, w in ((count, 1.0), (2 * count, 4.0))]
    uv = np.stack([g.ravel() for g in np.meshgrid(*grid, indexing="ij")])
    x, du, dv = S(uv), D[0](uv), D[1](uv)
    cell = abs(du[:, 0] * dv[:, 1] - du[:, 1] * dv[:, 0]) * 4 / (2 * count * count)
    total = 0
    for inward, distances in DISTANCES.items():
        depth = np.zeros(len(x))
        for (fixed, value), distance in zip(SIDES, distances):
            along, margin = 1 - fixed, 0.12 if fixed == 1 else 0.36
            near = np.flatnonzero(abs(uv[fixed] - value) < WIDTH[fixed])
            t = np.linspace(-margin, KNOTS[along][-1] + margin, 2001)
            step = t[1] - t[0]
            rails = [
                (c, np.gradient(c, step, axis=0, edge_order=2))
                for c in contacts(fixed, value, distance, inward, t)
            ]
            s, v, plan = uv[along][near].copy(), np.full(len(near), 0.5), x[near, :2]
            for i in range(16):
                (p, dp), (q, dq) = (hermite(*rail, t[0], step, s) for rail in rails)
                point, ds, across = p + (q - p) * v[:, None], dp + (dq - dp) * v[:, None], q - p
                gap = point[:, :2] - plan
                if i == 15:
                    break
                det = ds[:, 0] * across[:, 1] - ds[:, 1] * across[:, 0]
                a = (gap[:, 0] * across[:, 1] - gap[:, 1] * across[:, 0]) / det
                b = (ds[:, 0] * gap[:, 1] - ds[:, 1] * gap[:, 0]) / det
                s = np.clip(s - np.clip(a, -0.3, 0.3), t[0], t[-1])
                v = np.clip(v - b, -5, 5)
            hit = (abs(gap).max(1) < 1e-9) & (v > -1e-9) & (v < 1)
            below = np.where(hit, inward * (point[:, 2] - x[near, 2]), 0)
            depth[near] = np.maximum(depth[near], below)
        total += (depth * cell).sum()
    return total


if __name__ == "__main__":
    nodes, weights = np.polynomial.legendre.leggauss(16)
    v = np.concatenate([i + (nodes + 1) / 2 for i in range(4)])
    grid = np.meshgrid((nodes + 1) / 2, v, indexing="ij")
    uv = np.stack([g.ravel() for g in grid])
    du, dv = D[0](uv), D[1](uv)
    area = abs(du[:, 0] * dv[:, 1] - du[:, 1] * dv[:, 0]) @ np.outer(weights / 2, np.tile(weights / 2, 4)).ravel()
    print(f"input {area:.12f}")
    coarse, fine = removed(400), removed(800)
    print(f"removed {coarse:.9f} {fine:.9f}, extrapolated {fine + (fine - coarse) / 3:.9f}")
