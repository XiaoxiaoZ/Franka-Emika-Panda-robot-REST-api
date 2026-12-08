"""A scanned-scene update while both arms move: the cell distributes it to
every arm (old ∪ new until all have acknowledged), stops a moving arm whose
way the new object blocks, re-tethers or strands idle arms, and later a
removal frees the space again. The TRUE geometry of both arms is checked
against the new object from the moment it appears."""
import math
import unittest

import numpy as np

import _path  # noqa: F401
from cell import region as rg
from cell.algebra import MetricDomain
from cell.coordinator import SCENE, Arm, Cell
from toy import PlanarArm, make_planner, make_sweeper, mount, true_min_distance

DELTA, H = 0.02, 0.05


class TestSceneUpdate(unittest.TestCase):
    def test_update_stops_retethers_and_commits(self):
        rng = np.random.default_rng(5)
        D = MetricDomain(DELTA)
        toy = PlanarArm()
        mounts = {"A": mount(-0.55, 0, 0), "B": mount(0.55, 0, math.pi)}
        home = (math.pi, 0, 0)
        arms = []
        for n, mnt in mounts.items():
            sw = make_sweeper(toy, mnt, h=H)
            arms.append(Arm(n, home, sw, make_planner(sw, D, rng, tries=100), path_ok=lambda p, o: True))
        cell = Cell(D, arms)
        q = {n: cell.here(n) for n in mounts}
        prog, obstacle, ack_at, t_update, stopped = {}, None, {}, None, []

        def geo(n):
            return toy.geometry(q[n]).transformed(*mounts[n])

        # A goes out and stays (its tether then crosses the middle); B shuttles
        cell.request("A", np.array([0.6, -0.5, -0.3]))
        goals_B = [np.array([-0.7, 0.4, 0.4]), np.array([0.7, -0.4, -0.4]), np.array([-0.6, 0.5, 0.3])]
        reqB = [cell.request("B", g) for g in goals_B]
        removed = False
        for tick in range(6000):
            for m in cell.tick():
                prog[m.arm] = [m, 0, 0.0]
            fin = []
            for n, pr in list(prog.items()):
                m, k, s = pr
                w = m.path.waypoints
                if m.path.n_segments == 0:
                    fin.append(n)
                    continue
                seg = np.max(np.abs(w[k + 1] - w[k])) or 1e-9
                s += 0.05 / seg
                if s >= 1:
                    k, s = k + 1, 0.0
                    if k >= m.path.n_segments:
                        q[n] = w[-1]
                        fin.append(n)
                        continue
                pr[1], pr[2] = k, s
                q[n] = w[k] * (1 - s) + w[k + 1] * s
            for n in fin:
                del prog[n]
                cell.arrived(n)
            # safety: arms apart; arms apart from the scanned object once it exists
            self.assertGreaterEqual(true_min_distance(geo("A"), geo("B")), DELTA - 1e-9)
            if obstacle is not None and not removed:
                for n in mounts:
                    self.assertGreaterEqual(true_min_distance(geo(n), obstacle), DELTA - 1e-9,
                                            f"{n} hits the scanned object")
            # the scan: as soon as B is moving, an object appears AHEAD on B's way
            if obstacle is None and "B" in prog:
                m, k, s = prog["B"]
                for j in range(k + 1, len(m.path.waypoints)):
                    c = toy.centerline(m.path.waypoints[j])
                    x = (c[-1] - [0, 0, 0]) @ mounts["B"][0].T + mounts["B"][1]
                    cand = rg.Region([rg.sphere(x, 0.06)])
                    if all(true_min_distance(geo(n), cand) > DELTA + 0.03 for n in mounts):
                        obstacle, t_update = cand, tick
                        out = cell.update_scene("bin", obstacle)
                        for a in out["stop"]:                  # the driver stops them at once
                            prog.pop(a)
                            cell.halted(a, q[a])
                            stopped.append(a)
                        ack_at = {"A": tick + 7, "B": tick + 23}   # arms receive it at different times
                        break
            for a, t in list(ack_at.items()):
                if tick == t:
                    cell.ack_scene("bin", cell.scene["bin"]["version"], a)
                    del ack_at[a]
            # later the object is taken away: a removal, then everything finishes
            if obstacle is not None and not removed and tick > t_update + 400:
                cell.update_scene("bin", rg.Region())
                for a in mounts:
                    cell.ack_scene("bin", cell.scene["bin"]["version"], a)
                removed = True
            if removed and not prog and cell.idle():
                break
        else:
            self.fail(f"did not finish: {cell.queue} {[r.status for r in reqB]}")
        kinds = [e[0] for e in cell.events]
        self.assertIsNotNone(obstacle)
        self.assertIn("B", stopped)
        self.assertIn("halted", kinds)
        self.assertEqual(kinds.count("scene_committed"), 2)
        self.assertTrue(cell.res[SCENE + "bin"].is_empty())
        self.assertTrue(all(r.status == "done" for r in reqB), [r.status for r in reqB])
        print(f"\n  scene update at tick {t_update}: stopped {stopped}, events "
              f"{[k for k in kinds if k in ('scene', 'halted', 'retether', 'stranded', 'scene_committed', 'yield')]}")

    def test_transition_is_old_join_new(self):
        D = MetricDomain(DELTA)
        toy = PlanarArm()
        rng = np.random.default_rng(0)
        sw = make_sweeper(toy, mount(-0.55, 0, 0), h=H)
        cell = Cell(D, [Arm("A", (math.pi, 0, 0), sw, make_planner(sw, D, rng))])
        old = rg.Region([rg.sphere([0.5, 0.5, 0], 0.05)])
        new = rg.Region([rg.sphere([0.5, -0.5, 0], 0.05)])
        cell.update_scene("bin", old)
        cell.ack_scene("bin", 1, "A")
        self.assertEqual(len(cell.res[SCENE + "bin"]), 1)
        cell.update_scene("bin", new)
        self.assertEqual(len(cell.res[SCENE + "bin"]), 2)          # OLD ∪ NEW until acknowledged
        cell.ack_scene("bin", 2, "A")
        self.assertEqual(len(cell.res[SCENE + "bin"]), 1)          # then just NEW
        np.testing.assert_allclose(cell.res[SCENE + "bin"].pieces[0].points, new.pieces[0].points)


class TestQuarantine(unittest.TestCase):
    def test_scan_on_a_standing_arm_freezes_it_until_cleared(self):
        D = MetricDomain(DELTA)
        toy = PlanarArm()
        rng = np.random.default_rng(1)
        mA = mount(-0.55, 0, 0)
        sw = make_sweeper(toy, mA, h=H)
        cell = Cell(D, [Arm("A", (math.pi, 0, 0), sw, make_planner(sw, D, rng))])
        tip = toy.centerline((math.pi, 0, 0))[-1] @ mA[0].T + mA[1]
        on_arm = rg.Region([rg.sphere(tip + [0, 0.05, 0], 0.03)])        # within delta of the hand
        out = cell.update_scene("bin", on_arm)
        self.assertEqual(out["stop"], [])
        self.assertIn("A", cell.quarantined)
        r = cell.request("A", np.array([2.0, 0.3, 0.2]))
        for _ in range(5):
            self.assertEqual(cell.tick(), [])                   # frozen: nothing is granted
        cell.ack_scene("bin", 1, "A")
        cell.update_scene("bin", rg.Region())                 # cleared
        cell.ack_scene("bin", 2, "A")
        for _ in range(5):
            started = cell.tick()
            if started:
                break
        self.assertNotIn("A", cell.quarantined)
        self.assertTrue(started and started[0].request is r)
        kinds = [e[0] for e in cell.events]
        self.assertIn("quarantine", kinds)
        self.assertIn("quarantine_lifted", kinds)


if __name__ == "__main__":
    unittest.main()
