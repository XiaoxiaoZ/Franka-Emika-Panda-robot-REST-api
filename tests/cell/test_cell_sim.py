"""End-to-end: two planar arms facing each other with overlapping workspaces,
driven concurrently through the Cell. Checks, at every tick, the *true*
geometry (no inflation) of both arms: never closer than delta. Checks that
every request terminates (liveness) -- including a position swap, the
classic geometric deadlock."""
import math
import unittest

import numpy as np

import _path  # noqa: F401
from cell import region as rg
from cell.algebra import MetricDomain
from cell.coordinator import Arm, Cell, LayoutError
from toy import PlanarArm, make_planner, make_sweeper, mount, true_min_distance

DELTA = 0.02
H = 0.05          # sampling step (rad): inflation L*h/2 = 4 cm for the toy arm


def build(rng, eps_joint=0.0, env=None, homes=((math.pi, 0, 0), (math.pi, 0, 0))):
    D = MetricDomain(DELTA)
    toy = PlanarArm()
    mounts = {"A": mount(-0.55, 0, 0), "B": mount(0.55, 0, math.pi)}
    arms, models = [], {}
    for (name, mnt), home in zip(mounts.items(), homes):
        sw = make_sweeper(toy, mnt, h=H, tracking_eps=toy.lipschitz() * eps_joint)
        arms.append(Arm(name, home, sw, make_planner(sw, D, rng),
                        path_ok=lambda path, obstacles: True))      # planar toy: no self-collision
        models[name] = (toy, mnt)
    return Cell(D, arms, env=env), models


def true_region(models, name, q):
    toy, (R, t) = models[name]
    return toy.geometry(q).transformed(R, t)


def run(test, cell, models, tasks, rng, speed=0.06, eps_joint=0.0, env=None, max_ticks=3000):
    """Drive the cell: each arm works through its task list; motions advance
    `speed` rad per tick (inf-norm) with bounded tracking noise."""
    reqs, prog, q = [], {}, {n: cell.here(n) for n in models}
    open_req = {n: None for n in models}
    min_d = math.inf
    for tick in range(max_ticks):
        for n in models:
            r = open_req[n]
            if (r is None or r.status in ("done", "infeasible")) and tasks[n]:
                open_req[n] = cell.request(n, tasks[n].pop(0))
                reqs.append(open_req[n])
        for m in cell.tick():
            prog[m.arm] = [m, 0, 0.0]
        finished = []
        for n, pr in prog.items():
            m, k, s = pr
            w = m.path.waypoints
            if m.path.n_segments == 0:
                finished.append(n); q[n] = w[0]; continue
            seg = np.max(np.abs(w[k + 1] - w[k])) or 1e-9
            s += speed / seg
            if s >= 1.0:
                k, s = k + 1, 0.0
                if k >= m.path.n_segments:
                    finished.append(n); q[n] = w[-1]; continue
            pr[1], pr[2] = k, s
            q[n] = w[k] * (1 - s) + w[k + 1] * s + rng.uniform(-eps_joint, eps_joint, w.shape[1])
        # safety on the true geometry
        geo = {n: true_region(models, n, q[n]) for n in models}
        d = true_min_distance(geo["A"], geo["B"])
        min_d = min(min_d, d)
        test.assertGreaterEqual(d, DELTA - 1e-9, f"collision at tick {tick}: {d:.4f} m")
        if env is not None:
            for n in models:
                test.assertGreaterEqual(true_min_distance(geo[n], env), DELTA - 1e-9)
        for n in finished:
            del prog[n]
            cell.arrived(n)
            q[n] = cell.here(n)
        if not any(tasks.values()) and cell.idle() and not prog:
            return reqs, tick, min_d
    test.fail(f"not finished after {max_ticks} ticks: {cell.queue} busy={list(cell.busy)}")


class TestCellSim(unittest.TestCase):
    def test_layout_check(self):
        with self.assertRaises(LayoutError):
            build(np.random.default_rng(0), homes=((0, 0, 0), (0, 0, 0)))   # both reach to the middle

    def test_swap_is_not_a_deadlock(self):
        """A and B each want to reach into the shared middle, at the same spot:
        one must retract along its tether to let the other through."""
        rng = np.random.default_rng(1)
        cell, models = build(rng)
        reach_mid = np.array([0.0, 0.3, -0.3])
        tasks = {"A": [reach_mid, (math.pi, 0, 0)], "B": [reach_mid, (math.pi, 0, 0)]}
        tasks2 = {"A": [reach_mid], "B": [reach_mid]}
        reqs, ticks, min_d = run(self, cell, models, tasks2, rng)
        self.assertTrue(all(r.status == "done" for r in reqs), reqs)
        kinds = [e[0] for e in cell.events]
        self.assertIn("yield", kinds)
        print(f"\n  swap: {ticks} ticks, min distance {min_d*1000:.1f} mm, events {kinds}")

    def test_random_concurrent(self):
        for seed in range(3):
            rng = np.random.default_rng(100 + seed)
            env = rg.Region([rg.sphere([0.0, 0.55, 0.0], 0.08)])           # a pillar
            eps = 0.01
            cell, models = build(rng, eps_joint=eps, env=env)
            goals = lambda: [rng.uniform(-math.pi * .9, math.pi * .9, 3) for _ in range(6)]
            tasks = {"A": goals(), "B": goals()}
            reqs, ticks, min_d = run(self, cell, models, tasks, rng, eps_joint=eps, env=env)
            self.assertTrue(all(r.status in ("done", "infeasible") for r in reqs))
            done = sum(r.status == "done" for r in reqs)
            yields = sum(e[0] == "yield" for e in cell.events)
            both = 0
            contracts = sum(e[0] == "contract" for e in cell.events)
            print(f"\n  seed {seed}: {done}/{len(reqs)} done, {ticks} ticks, "
                  f"{yields} yields, {contracts} contractions, min distance {min_d*1000:.1f} mm")


if __name__ == "__main__":
    unittest.main()
