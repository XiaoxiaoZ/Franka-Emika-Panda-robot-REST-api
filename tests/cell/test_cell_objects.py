"""Pick and place in the cell: take (ownership transfer), attach (geometry
grows, tether re-swept, checked), detach (shrinks, the arm keeps answering
for the placed object), release (once provably apart). B works concurrently;
the TRUE geometry -- arms, the object where it really is -- is checked at
every tick."""
import math
import unittest

import numpy as np

import _path  # noqa: F401
from cell import region as rg
from cell.algebra import Conflict, LawViolation, MetricDomain
from cell.coordinator import OBJ, Arm, Cell
from toy import PlanarArm, make_planner, make_sweeper, mount, true_min_distance

DELTA, H = 0.02, 0.05
TOOL = (0.10, 0.03)


class Driver:
    """Executes motions of the toy cell and tracks where the object truly is."""

    def __init__(self, test, cell, models, obj_at, speed=0.06):
        self.t, self.cell, self.models, self.speed = test, cell, models, speed
        self.q = {n: cell.here(n) for n in models}
        self.prog = {}
        self.obj_at = obj_at                     # region (cell frame) or ("carried", arm)
        self.min_obj_other = math.inf

    def geo(self, n):
        toy, (R, t) = self.models[n]
        return toy.geometry(self.q[n]).transformed(R, t)

    def obj_region(self):
        if isinstance(self.obj_at, tuple):
            n = self.obj_at[1]
            toy, (R, t) = self.models[n]
            return toy.tool_region(self.q[n]).transformed(R, t)
        return self.obj_at

    def step(self):
        for m in self.cell.tick():
            self.prog[m.arm] = [m, 0, 0.0]
        done = []
        for n, pr in self.prog.items():
            m, k, s = pr
            w = m.path.waypoints
            if m.path.n_segments == 0:
                done.append(n)
                continue
            seg = np.max(np.abs(w[k + 1] - w[k])) or 1e-9
            s += self.speed / seg
            if s >= 1.0:
                k, s = k + 1, 0.0
                if k >= m.path.n_segments:
                    self.q[n] = w[-1]
                    done.append(n)
                    continue
            pr[1], pr[2] = k, s
            self.q[n] = w[k] * (1 - s) + w[k + 1] * s
        # safety on the true geometry
        ga, gb, go = self.geo("A"), self.geo("B"), self.obj_region()
        self.t.assertGreaterEqual(true_min_distance(ga, gb), DELTA - 1e-9, "arms collide")
        d = true_min_distance(gb, go)
        self.min_obj_other = min(self.min_obj_other, d)
        self.t.assertGreaterEqual(d, DELTA - 1e-9, "B hits the object")
        if self.cell.objects["part"] != "A":                         # A no longer may touch it
            self.t.assertGreaterEqual(true_min_distance(ga, go), DELTA - 1e-9, "A hits a released object")
        for n in done:
            del self.prog[n]
            self.cell.arrived(n)

    def run_until(self, pred, max_ticks=4000):
        for _ in range(max_ticks):
            if pred():
                return
            self.step()
        self.t.fail("timeout")


class TestPickAndPlace(unittest.TestCase):
    def test_pick_place_with_a_busy_neighbour(self):
        rng = np.random.default_rng(3)
        D = MetricDomain(DELTA)
        toy, held = PlanarArm(), PlanarArm().with_tool(TOOL)
        mA, mB = mount(-0.55, 0, 0), mount(0.55, 0, math.pi)
        home = (math.pi, 0, 0)
        swA = make_sweeper(toy, mA, h=H)
        swB = make_sweeper(toy, mB, h=H)
        arms = [Arm("A", home, swA, make_planner(swA, D, rng, tries=100), path_ok=lambda p, o: True),
                Arm("B", home, swB, make_planner(swB, D, rng, tries=100), path_ok=lambda p, o: True)]
        q_grasp = np.array([1.2, -0.6, -0.4])        # A's hand above-left of the middle
        q_place = np.array([0.0, -0.5, -0.5])        # in the shared middle, where B also reaches
        part = held.tool_region(q_grasp).transformed(*mA)       # where the part rests initially
        cell = Cell(D, arms, objects={"part": part})
        models = {"A": [toy, mA], "B": [toy, mB]}
        drv = Driver(self, cell, models, obj_at=part)

        # B keeps busy and keeps reaching right next to where the part rests now
        # or will be placed (3-10 cm away): it must wait for A / avoid the part
        placed_future = held.tool_region(q_place).transformed(*mA)

        def near(target, k, lo=0.03, hi=0.10):
            out = []
            for _ in range(20000):
                if len(out) >= k:
                    break
                q = rng.uniform(-math.pi * .9, math.pi * .9, 3)
                g = toy.geometry(q).transformed(*mB)
                d = true_min_distance(g, target)
                if lo <= d <= hi and true_min_distance(g, toy.geometry(home).transformed(*mA)) > 0.1:
                    out.append(q)
            self.assertEqual(len(out), k, "no B pose next to the target")
            return out
        goals_B = near(part, 2) + [rng.uniform(-math.pi * .8, math.pi * .8, 3)] + near(placed_future, 2)
        reqB = [cell.request("B", g) for g in goals_B]

        # A: take the part (no check), move to it, attach (checked growth) ...
        with self.assertRaises(LawViolation):
            cell.attach("A", "part", make_sweeper(held, mA, h=H))      # not taken yet
        cell.take("A", "part")
        r1 = cell.request("A", q_grasp)
        drv.run_until(lambda: r1.status in ("done", "infeasible"))
        self.assertEqual(r1.status, "done")
        while True:
            try:
                swH = make_sweeper(held, mA, h=H)
                cell.attach("A", "part", swH)
                cell.arms["A"].planner = make_planner(swH, D, rng, tries=100)   # the arm plans with the part
                break
            except Conflict:                              # B is in the way of the bigger tether: wait
                drv.step()
        drv.obj_at = ("carried", "A")
        models["A"][0] = held
        # ... carry it, detach (the arm keeps answering for it) ...
        r2 = cell.request("A", q_place)
        drv.run_until(lambda: r2.status in ("done", "infeasible"))
        self.assertEqual(r2.status, "done")
        placed = held.tool_region(q_place).transformed(*mA)
        cell.detach("A", "part", swA, placed)
        cell.arms["A"].planner = make_planner(swA, D, rng, tries=100)
        drv.obj_at, models["A"][0] = placed, toy
        self.assertEqual(cell.objects["part"], "A")
        self.assertEqual(cell.res["obj:part"], placed)
        # ... and go home: once A is provably away, the part is released
        r3 = cell.request("A", home)
        drv.run_until(lambda: r3.status == "done" and all(r.status in ("done", "infeasible") for r in reqB)
                      and cell.objects["part"] is None)
        kinds = [e[0] for e in cell.events]
        for k in ("take", "attach", "detach", "release"):
            self.assertIn(k, kinds)
        self.assertIn(OBJ + "part", cell.res.owners())
        print(f"\n  pick & place: B {sum(r.status == 'done' for r in reqB)}/{len(reqB)} done, "
              f"min B-object distance {drv.min_obj_other * 1000:.1f} mm, events "
              f"{[k for k in kinds if k in ('take', 'attach', 'detach', 'release', 'yield', 'contract')]}")


class TestOwnershipAlgebra(unittest.TestCase):
    D = None

    def setUp(self):
        from cell.algebra import SetDomain
        self.D = SetDomain()
        dyn = {"armA", "armB"}
        self.inter = lambda a, b: a in dyn or b in dyn       # static things never keep apart

    def test_take_part_resting_on_the_table_is_free(self):
        """The counterexample to 'take = merge regions': a part touching the
        table. As a relation change it needs no check and stays well-defined."""
        from cell.algebra import Reservations
        # the part {6, 7} rests on the table {5, 6}: they share cell 6
        f = Reservations(self.D, {"armA": frozenset({1}), "armB": frozenset({9}), "table": frozenset({5, 6}),
                                  "obj:part": frozenset({6, 7})}, interferes=self.inter)
        g = f.relax("armA", "obj:part")
        self.assertTrue(g.compatible())
        g = g.with_region("armA", frozenset({1, 7}))         # A touches its part (away from the table) ...
        with self.assertRaises(Conflict):
            g.with_region("armB", frozenset({7}))            # ... B still may not
        # Reaching the contact zone itself (cell 6) still conflicts with the table:
        # contact tasks vs a safety distance is an open modelling question.
        with self.assertRaises(Conflict):
            g.with_region("armA", frozenset({1, 6}))

    def test_relation_antitone_and_restore_checks_one_pair(self):
        from cell.algebra import Reservations
        rng = np.random.default_rng(9)
        for _ in range(300):
            m = {o: frozenset(rng.choice(20, size=rng.integers(0, 4), replace=False).tolist())
                 for o in ("armA", "armB", "table", "obj:p")}
            try:
                f = Reservations(self.D, m, interferes=self.inter)
            except Conflict:
                continue
            a, b = "armA", ("armB", "table", "obj:p")[rng.integers(3)]
            g = f.relax(a, b)
            self.assertTrue(g.compatible())                  # lemma 3: fewer pairs, still defined
            h = g.with_region(a, g[a] | g[b]) if not g.blockers(a, g[a] | g[b]) else g
            try:
                k = h.restore(a, b)
                self.assertTrue(k.compatible())              # restoring checks exactly that pair
            except Conflict:
                self.assertFalse(self.D.separated(h[a], h[b]))


if __name__ == "__main__":
    unittest.main()
