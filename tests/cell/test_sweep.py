"""Groupoid laws of paths, functor laws of the sweep, and sweep soundness."""
import math
import unittest

import numpy as np

import _path  # noqa: F401
from cell import region as rg
from cell.algebra import MetricDomain
from cell.sweep import Path, Tether
from toy import PlanarArm, make_sweeper, mount


def rand_path(rng, q0=None, n=None, dof=3):
    n = rng.integers(1, 5) if n is None else n
    w = rng.uniform(-math.pi, math.pi, (n + 1, dof))
    if q0 is not None:
        w[0] = q0
    return Path(w)


def inside(region, x):
    """Is point x provably inside some piece? (capsule/sphere pieces only)"""
    for p in region.pieces:
        a, b = p.points[0], p.points[-1]
        d = b - a
        t = 0.0 if d @ d == 0 else np.clip((x - a) @ d / (d @ d), 0, 1)
        if np.linalg.norm(x - (a + t * d)) <= p.radius + 1e-9:
            return True
    return False


class TestGroupoid(unittest.TestCase):
    def test_laws(self):
        rng = np.random.default_rng(8)
        for _ in range(200):
            p = rand_path(rng)
            q = rand_path(rng, q0=p.end)
            r = rand_path(rng, q0=q.end)
            self.assertEqual(p.then(q).then(r), p.then(q.then(r)))           # associativity
            self.assertEqual(Path.identity(p.start).then(p), p)              # identities
            self.assertEqual(p.then(Path.identity(p.end)), p)
            self.assertEqual(p.inverse().inverse(), p)                       # involution
            self.assertEqual(p.then(q).inverse(), q.inverse().then(p.inverse()))
            for k in range(p.n_segments + 1):
                self.assertEqual(p.prefix(k).then(p.suffix(k)), p)


class TestSweepFunctor(unittest.TestCase):
    def setUp(self):
        self.arm = PlanarArm()
        self.sw = make_sweeper(self.arm, mount(0, 0, 0), h=0.2)

    def test_composition_is_structural(self):
        rng = np.random.default_rng(9)
        for _ in range(30):
            p = rand_path(rng)
            q = rand_path(rng, q0=p.end)
            a, b = self.sw(p.then(q)), self.sw(p).then(self.sw(q))
            self.assertEqual(len(a), len(b))
            for x, y in zip(a.segments, b.segments):
                self.assertEqual(len(x), len(y))
                for px, py in zip(x.pieces, y.pieces):
                    np.testing.assert_allclose(px.points, py.points)
                    self.assertAlmostEqual(px.radius, py.radius)

    def test_sound(self):
        """Every point of the true arm, anywhere on the path, is covered."""
        rng = np.random.default_rng(10)
        for _ in range(15):
            p = rand_path(rng, n=2)
            region = self.sw(p).region()
            for _ in range(60):
                k = rng.integers(p.n_segments)
                s = rng.random()
                q = p.waypoints[k] * (1 - s) + p.waypoints[k + 1] * s
                c = self.arm.centerline(q)
                i = rng.integers(len(c) - 1)
                u = rng.random()
                x = c[i] * (1 - u) + c[i + 1] * u
                off = rng.normal(size=3); off[2] = 0
                x = x + off / np.linalg.norm(off) * self.arm.radius * rng.random()
                self.assertTrue(inside(region, x), f"point at q={q} not covered")

    def test_inverse_covers_same_space(self):
        rng = np.random.default_rng(11)
        D = MetricDomain(0.0)
        far = rg.Region([rg.sphere([5, 5, 0], 0.1)])
        for _ in range(20):
            p = rand_path(rng)
            a, b = self.sw(p).region(), self.sw(p.inverse()).region()
            self.assertEqual(D.separated(a, far), D.separated(b, far))


class TestTether(unittest.TestCase):
    def test_retract_stays_inside(self):
        arm = PlanarArm()
        sw = make_sweeper(arm, mount(0, 0, 0), h=0.2)
        rng = np.random.default_rng(12)
        t = Tether.at_home(np.zeros(3), sw)
        for _ in range(3):
            p = rand_path(rng, q0=t.here, n=1)
            t = t.extended(p, sw(p))
        region = t.region()
        for k in range(t.path.n_segments + 1):
            new, back = t.retract_to(k)
            np.testing.assert_allclose(back.start, t.here)
            np.testing.assert_allclose(back.end, new.here)
            for q in back.waypoints:
                for x in arm.centerline(q):
                    self.assertTrue(inside(region, x))


if __name__ == "__main__":
    unittest.main()
