"""Laws of the spatial domains and of the separation algebra."""
import itertools
import unittest

import numpy as np

import _path  # noqa: F401
from cell.algebra import (Conflict, LawViolation, MetricDomain, Reservations, SetDomain)
from test_region import random_piece
from cell.region import Region


def random_set(rng, universe=30, k=4):
    return frozenset(rng.choice(universe, size=rng.integers(0, k + 1), replace=False).tolist())


class TestDomainLaws(unittest.TestCase):
    def check_laws(self, D, gen, rng, n=300):
        e = D.empty()
        for _ in range(n):
            a, b, c = gen(rng), gen(rng), gen(rng)
            self.assertTrue(D.separated(a, e))                                  # unit is apart from all
            self.assertEqual(D.separated(a, b), D.separated(b, a))              # symmetry
            # downward closure through join: apart from a ∪ c  =>  apart from a
            if D.separated(D.join(a, c), b):
                self.assertTrue(D.separated(a, b))
            # join is the least upper bound for 'apart': apart from both <=> apart from join
            self.assertEqual(D.separated(b, D.join(a, c)),
                             D.separated(b, a) and D.separated(b, c))

    def test_set_domain(self):
        self.check_laws(SetDomain(), random_set, np.random.default_rng(3))

    def test_metric_domain(self):
        self.check_laws(MetricDomain(0.02), lambda r: Region([random_piece(r)]),
                        np.random.default_rng(4), n=150)


class TestSeparationAlgebra(unittest.TestCase):
    D = SetDomain()

    def fam(self, rng, owners):
        return Reservations(self.D, {o: random_set(rng) for o in owners}, _checked=True)

    def test_pcm_laws(self):
        rng = np.random.default_rng(5)
        unit = Reservations(self.D)
        for _ in range(500):
            f, g, h = self.fam(rng, "ab"), self.fam(rng, "cd"), self.fam(rng, "e")
            if not f.compatible() or not g.compatible():
                continue
            self.assertEqual(dict((f * unit)._m), dict(f._m))                    # unit
            fg, gf = f * g, g * f
            self.assertEqual(fg is None, gf is None)                            # commutative
            if fg is not None:
                self.assertEqual(dict(fg._m), dict(gf._m))
            l = None if fg is None else fg * h                                  # associative
            gh = g * h
            r = None if gh is None else f * gh
            self.assertEqual(l is None, r is None)
            if l is not None:
                self.assertEqual(dict(l._m), dict(r._m))
            self.assertIsNone(f * f if f.owners() else None)                    # owners are disjoint

    def test_downward_closed(self):
        """Lemma 1: shrinking any region keeps a defined product defined."""
        rng = np.random.default_rng(6)
        for _ in range(500):
            f = self.fam(rng, "abc")
            if not f.compatible():
                continue
            o = rng.choice(list("abc"))
            smaller = frozenset(x for x in f[o] if rng.random() < .5)
            f.shrunk(o, smaller)                                                # never raises

    def test_shrink_that_grows_is_a_law_violation(self):
        f = Reservations(self.D, {"a": frozenset({1}), "b": frozenset({2})})
        with self.assertRaises(LawViolation):
            f.shrunk("a", frozenset({1, 2}))

    def test_frame(self):
        """Lemma 2: a successful change of one owner leaves the others untouched."""
        rng = np.random.default_rng(7)
        for _ in range(500):
            f = self.fam(rng, "abc")
            if not f.compatible():
                continue
            try:
                g = f.with_region("a", random_set(rng))
            except Conflict as e:
                self.assertTrue(e.blockers)
                continue
            self.assertTrue(g.compatible())
            for o in "bc":
                self.assertEqual(g[o], f[o])

    def test_extended_equals_with_region_of_join(self):
        rng = np.random.default_rng(8)
        for _ in range(500):
            f = self.fam(rng, "abc")
            if not f.compatible():
                continue
            d = random_set(rng)
            try:
                g = f.extended("a", d)
            except Conflict:
                g = None
            try:
                h = f.with_region("a", f["a"] | d)
            except Conflict:
                h = None
            self.assertEqual(g is None, h is None)
            if g is not None:
                self.assertEqual(g["a"], h["a"])

    def test_conflict_names_blockers(self):
        f = Reservations(self.D, {"a": frozenset({1}), "b": frozenset({2}), "c": frozenset({3})})
        with self.assertRaises(Conflict) as cm:
            f.with_region("a", frozenset({2, 3}))
        self.assertEqual(sorted(cm.exception.blockers), ["b", "c"])


if __name__ == "__main__":
    unittest.main()
