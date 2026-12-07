import unittest

import numpy as np

import _path  # noqa: F401
from cell.region import (Region, box, capsule, convex_mesh, piece_distance_bounds,
                         separated, sphere)


def random_piece(rng):
    c = rng.uniform(-.3, .3, 3)
    t = rng.integers(4)
    if t == 0:
        return capsule(c, c + rng.normal(0, .1, 3), rng.uniform(0, .05))
    if t == 1:
        return convex_mesh(c + rng.normal(0, .08, (rng.integers(4, 40), 3)), rng.uniform(0, .02))
    if t == 2:
        return box(rng.uniform(.01, .2, 3), t=c, r=rng.uniform(0, .01))
    return sphere(c, rng.uniform(0, .06))


def witness_distance(a, b, rng, n=300):
    """An upper bound on the true distance: closest pair among sampled points
    of both cores (vertices + random convex combinations)."""
    A, B = a.points, b.points
    W = np.vstack([A, rng.dirichlet(np.ones(len(A)), n) @ A])
    V = np.vstack([B, rng.dirichlet(np.ones(len(B)), n) @ B])
    d = np.sqrt(((W[:, None] - V[None]) ** 2).sum(-1)).min()
    return max(d - a.radius - b.radius, 0.0)


class TestRegionSoundness(unittest.TestCase):
    def test_separated_never_lies(self):
        rng = np.random.default_rng(1)
        for _ in range(2000):
            a, b = random_piece(rng), random_piece(rng)
            delta = rng.uniform(0, .1)
            ref = witness_distance(a, b, rng)
            if separated(Region([a]), Region([b]), delta):
                self.assertGreaterEqual(ref, delta - 1e-6)
            lb, ub = piece_distance_bounds(a, b)
            self.assertLessEqual(lb, ref + 1e-6)

    def test_inflate_is_monotone(self):
        rng = np.random.default_rng(2)
        for _ in range(500):
            a, b = Region([random_piece(rng)]), Region([random_piece(rng)])
            d = rng.uniform(0, .05)
            if separated(a.inflate(d), b, 0.01):
                self.assertTrue(separated(a, b, 0.01 + d - 1e-6))

    def test_rejects_shrinking(self):
        with self.assertRaises(ValueError):
            Region([sphere([0, 0, 0], .1)]).inflate(-.01)


if __name__ == "__main__":
    unittest.main()
