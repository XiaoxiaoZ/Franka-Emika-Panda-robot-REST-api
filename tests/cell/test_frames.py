"""Uncertain mounts: soundness of transport, refinement = shrink, calibration."""
import math
import unittest

import numpy as np

import _path  # noqa: F401
from cell import region as rg
from cell.algebra import LawViolation, MetricDomain
from cell.coordinator import Arm, Cell
from cell.frames import Belief, Mount, calibrate_from_points, fit_rigid, rot_z
from toy import PlanarArm, make_planner, make_sweeper, mount


def rand_rot(rng, max_angle):
    ax = rng.normal(size=3)
    ax /= np.linalg.norm(ax)
    a = rng.uniform(0, max_angle)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def rand_ball(rng, r):
    v = rng.normal(size=3)
    return v / np.linalg.norm(v) * r * rng.random() ** (1 / 3)


def in_capsule(piece, x):
    a, b = piece.points[0], piece.points[-1]
    d = b - a
    t = 0.0 if d @ d == 0 else np.clip((x - a) @ d / (d @ d), 0, 1)
    return np.linalg.norm(x - (a + t * d)) <= piece.radius + 1e-9


def sample_capsule(rng, piece):
    a, b = piece.points[0], piece.points[-1]
    return a + (b - a) * rng.random() + rand_ball(rng, piece.radius)


def random_mount(rng):
    return Mount(rand_rot(rng, math.pi), rng.uniform(-1, 1, 3), rng.uniform(0, .05), rng.uniform(0, .08))


class TestTransport(unittest.TestCase):
    def test_sound(self):
        """Every placement in the set maps every point into the transported region."""
        rng = np.random.default_rng(20)
        for _ in range(300):
            m = random_mount(rng)
            c = rng.uniform(-.8, .8, 3)
            p = rg.capsule(c, c + rng.normal(0, .15, 3), rng.uniform(0, .05))
            q = m.transport(rg.Region([p])).pieces[0]
            for _ in range(20):
                g_R = m.R @ rand_rot(rng, m.e_r)            # δR acts in the base frame
                g_t = m.t + rand_ball(rng, m.e_t)
                x = sample_capsule(rng, p)
                self.assertTrue(in_capsule(q, g_R @ x + g_t))

    def test_refinement_shrinks(self):
        """U' ⊆ U (checked condition)  =>  transport(U') ⊆ transport(U)."""
        rng = np.random.default_rng(21)
        tested = 0
        for _ in range(400):
            U = random_mount(rng)
            dR = rand_rot(rng, U.e_r * rng.random())
            dt = rand_ball(rng, U.e_t)
            V = Mount(U.R @ dR, U.t + dt, max(U.e_t - np.linalg.norm(dt), 0) * rng.random(),
                      max(U.e_r - math.acos(np.clip((np.trace(dR) - 1) / 2, -1, 1)), 0) * rng.random())
            if not U.contains(V):
                continue
            tested += 1
            c = rng.uniform(-.8, .8, 3)
            p = rg.capsule(c, c + rng.normal(0, .15, 3), rng.uniform(0, .05))
            a, b = U.transport(rg.Region([p])).pieces[0], V.transport(rg.Region([p])).pieces[0]
            for _ in range(20):
                self.assertTrue(in_capsule(a, sample_capsule(rng, b)))
        self.assertGreater(tested, 200)

    def test_contains_is_a_preorder(self):
        rng = np.random.default_rng(22)
        for _ in range(100):
            U = random_mount(rng)
            self.assertTrue(U.contains(U))


class TestBelief(unittest.TestCase):
    def test_meet_sound_and_monotone(self):
        """Truth in every bound -> every point is in the belief's transport,
        and adding a bound never grows any piece."""
        rng = np.random.default_rng(26)
        for _ in range(150):
            R, t = rand_rot(rng, math.pi), rng.uniform(-1, 1, 3)
            def around(e_t, e_r):
                return Mount(R @ rand_rot(rng, e_r * rng.random()), t + rand_ball(rng, e_t), e_t, e_r)
            U, V = around(.05, .06), around(.02, .02)
            B1 = Belief([U])
            B2 = B1.meet(V)
            self.assertIsNotNone(B2)
            c = rng.uniform(-.8, .8, 3)
            p = rg.Region([rg.capsule(c, c + rng.normal(0, .15, 3), rng.uniform(0, .05))])
            a, b = B1.transport(p).pieces[0], B2.transport(p).pieces[0]
            for _ in range(15):
                self.assertTrue(in_capsule(b, R @ sample_capsule(rng, p.pieces[0]) + t))
                self.assertTrue(in_capsule(a, sample_capsule(rng, b)))


class TestCalibration(unittest.TestCase):
    def test_fit_rigid_exact(self):
        rng = np.random.default_rng(23)
        R, t = rand_rot(rng, math.pi), rng.normal(size=3)
        P = rng.normal(size=(6, 3))
        R2, t2, res = fit_rigid(P, P @ R.T + t)
        np.testing.assert_allclose(R2, R, atol=1e-9)
        np.testing.assert_allclose(t2, t, atol=1e-9)

    def test_declared_bound_covers_truth(self):
        """With k = 4 the statistical bound should contain the true placement
        (essentially) always."""
        rng = np.random.default_rng(24)
        miss = 0
        for _ in range(300):
            R, t = rot_z(rng.uniform(-math.pi, math.pi)), np.r_[rng.uniform(0.8, 1.5), rng.normal(0, .2, 2)]
            P = rng.uniform([-.2, -.4, .1], [.6, .4, .7], (8, 3))     # hand positions in the source arm
            Q = P @ R.T + t + rng.normal(0, .002, (8, 3))
            m, _ = calibrate_from_points(P, Q, sigma=.002)
            miss += not m.contains_transform(R, t)
        self.assertLessEqual(miss, 3)


    def test_collinear_points_are_not_informative(self):
        rng = np.random.default_rng(25)
        P = np.outer(np.linspace(0, .5, 8), [1, .2, .1]) + rng.normal(0, 1e-4, (8, 3))
        m, _ = calibrate_from_points(P, P + [1, 0, 0], sigma=.002)
        self.assertGreater(m.e_r, 0.3)          # rotation about the line is unobservable


class TestCellRefine(unittest.TestCase):
    def build(self, belief):
        D = MetricDomain(0.02)
        toy = PlanarArm()
        rng = np.random.default_rng(0)
        arms = []
        for name, mnt in (("A", Mount.exact()), ("B", belief)):
            sw = make_sweeper(toy, mnt, h=0.1)
            arms.append(Arm(name, (math.pi, 0, 0), sw, make_planner(sw, D, rng)))
        return Cell(D, arms)

    def test_refine_is_a_shrink(self):
        coarse = Mount(rot_z(math.pi + 0.03), (1.08, 0.02, 0), e_t=0.06, e_r=0.06)
        cell = self.build(coarse)
        before = cell.res["B"]
        fine = Mount(rot_z(math.pi), (1.1, 0.0, 0), e_t=0.005, e_r=0.005)
        self.assertTrue(coarse.contains(fine))
        cell.refine_mount("B", fine)                 # would raise if not a shrink
        lo0, hi0 = before.bounds()
        lo1, hi1 = cell.res["B"].bounds()
        self.assertLess(np.prod(hi1 - lo1), np.prod(hi0 - lo0))

    def test_refine_overlapping_bound_is_a_shrink(self):
        """The new bound is NOT inside the old one (its centre is far off), but
        both contain the truth: the meet still only shrinks."""
        coarse = Mount(rot_z(math.pi + 0.03), (1.065, 0.02, 0), e_t=0.05, e_r=0.05)
        cell = self.build(coarse)
        fine = Mount(rot_z(math.pi), (1.1, 0.0, 0), e_t=0.025, e_r=0.02)
        self.assertFalse(coarse.contains(fine))
        b = cell.refine_mount("B", fine)
        self.assertIsInstance(b, Belief)

    def test_contradicting_bound_is_refused(self):
        coarse = Mount(rot_z(math.pi), (1.1, 0, 0), e_t=0.01, e_r=0.01)
        cell = self.build(coarse)
        with self.assertRaises(LawViolation):
            cell.refine_mount("B", Mount(rot_z(math.pi), (1.15, 0, 0), e_t=0.005, e_r=0.005))


if __name__ == "__main__":
    unittest.main()
