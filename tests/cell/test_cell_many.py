"""N arms (N = 3, 4, 6) around a circle, all facing the centre, neighbours
sharing most of their workspace. Safety: the TRUE geometry of every pair is
checked at every tick. Liveness: every request ends (done, or infeasible
for the layout). Scenarios:
  crowd   every arm reaches into the centre at once -- all conflict
  cycle   each arm first reaches out, then wants the place its NEXT
          neighbour holds right now: a circular wait A->B->C->...->A
  random  a few random goals per arm
"""
import math
import time
import unittest

import numpy as np

import _path  # noqa: F401
from cell.algebra import MetricDomain
from cell.coordinator import Arm, Cell
from toy import PlanarArm, make_planner, make_sweeper, mount, true_min_distance

DELTA, H, RADIUS = 0.02, 0.05, 0.75


def ring(n, rng, planner_tries=100):
    D = MetricDomain(DELTA)
    toy = PlanarArm()
    mounts, arms = {}, []
    for i in range(n):
        a = 2 * math.pi * i / n
        name = f"R{i}"
        # base on the circle; x axis of the base points at the centre
        mounts[name] = mount(RADIUS * math.cos(a), RADIUS * math.sin(a), a + math.pi)
        sw = make_sweeper(toy, mounts[name], h=H)
        arms.append(Arm(name, (math.pi, 0, 0), sw, make_planner(sw, D, rng, tries=planner_tries),
                        path_ok=lambda p, o: True))
    return Cell(D, arms), toy, mounts


def run(test, cell, toy, mounts, tasks, speed=0.06, max_ticks=8000):
    names = list(mounts)
    q = {n: cell.here(n) for n in names}
    prog, reqs, open_req = {}, [], {n: None for n in names}
    tick_s, min_d = [], math.inf
    for tick in range(max_ticks):
        for n in names:
            r = open_req[n]
            if (r is None or r.status in ("done", "infeasible")) and tasks[n]:
                open_req[n] = cell.request(n, tasks[n].pop(0))
                reqs.append(open_req[n])
        t0 = time.perf_counter()
        for m in cell.tick():
            prog[m.arm] = [m, 0, 0.0]
        tick_s.append(time.perf_counter() - t0)
        fin = []
        for n, pr in prog.items():
            m, k, s = pr
            w = m.path.waypoints
            if m.path.n_segments == 0:
                fin.append(n)
                continue
            seg = np.max(np.abs(w[k + 1] - w[k])) or 1e-9
            s += speed / seg
            if s >= 1:
                k, s = k + 1, 0.0
                if k >= m.path.n_segments:
                    q[n] = w[-1]
                    fin.append(n)
                    continue
            pr[1], pr[2] = k, s
            q[n] = w[k] * (1 - s) + w[k + 1] * s
        geo = {n: toy.geometry(q[n]).transformed(*mounts[n]) for n in names}
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                d = true_min_distance(geo[a], geo[b])
                min_d = min(min_d, d)
                test.assertGreaterEqual(d, DELTA - 1e-9, f"{a} and {b} collide at tick {tick}")
        for n in fin:
            del prog[n]
            cell.arrived(n)
        if not any(tasks.values()) and not prog and cell.idle():
            return reqs, tick, min_d, tick_s
    test.fail(f"not finished after {max_ticks} ticks: queue {cell.queue}, busy {list(cell.busy)}")


def report(label, n, reqs, ticks, min_d, tick_s, cell):
    done = sum(r.status == "done" for r in reqs)
    kinds = [e[0] for e in cell.events]
    print(f"\n  N={n} {label:6s}: {done}/{len(reqs)} done, {ticks} ticks, min distance {min_d * 1000:.0f} mm, "
          f"yields {kinds.count('yield')}, contractions {kinds.count('contract')}, "
          f"tick mean {np.mean(tick_s) * 1000:.1f} ms / max {np.max(tick_s) * 1000:.0f} ms")
    return done


class TestManyArms(unittest.TestCase):
    def test_crowd_into_the_centre(self):
        for n in (3, 4, 6):
            rng = np.random.default_rng(n)
            cell, toy, mounts = ring(n, rng)
            # every arm: hand near the centre (different spots), then home
            tasks = {}
            for i, name in enumerate(mounts):
                reach = RADIUS - 0.12 * math.cos(2 * math.pi * i / n)       # a little past/short of the centre
                q = toy.ik_down(reach, 0.08 * ((-1) ** i), angle=0.0, elbow=1)
                tasks[name] = [q, np.array((math.pi, 0, 0))] if q is not None else []
            reqs, ticks, min_d, tick_s = run(self, cell, toy, mounts, tasks)
            done = report("crowd", n, reqs, ticks, min_d, tick_s, cell)
            self.assertTrue(all(r.status in ("done", "infeasible") for r in reqs))
            self.assertGreaterEqual(done, n)                               # at least every 'home' is done

    def test_circular_wait(self):
        for n in (3, 4, 6):
            rng = np.random.default_rng(10 + n)
            cell, toy, mounts = ring(n, rng)
            names = list(mounts)
            # phase 1: everybody reaches out to the side (towards the next arm)
            out = {}
            for name in names:
                q = toy.ik_down(0.55, 0.25, angle=0.6, elbow=-1)
                out[name] = q
            reqs1, *_ = run(self, cell, toy, mounts, {nm: [out[nm]] for nm in names})
            # phase 2: each arm wants the spot its NEXT neighbour's hand occupies now
            tasks = {}
            for i, name in enumerate(names):
                nxt = names[(i + 1) % n]
                R1, t1 = mounts[nxt]
                tip = toy.centerline(out[nxt])[-1] @ R1.T + t1            # neighbour's hand (cell frame)
                R0, t0 = mounts[name]
                x, y, _ = R0.T @ (tip - t0)
                q = toy.ik_down(x, y, angle=math.atan2(y, x), elbow=1)
                tasks[name] = [q] if q is not None else []
            reqs2, ticks, min_d, tick_s = run(self, cell, toy, mounts, tasks)
            report("cycle", n, reqs2, ticks, min_d, tick_s, cell)
            self.assertTrue(all(r.status in ("done", "infeasible") for r in reqs2))
            self.assertTrue(any(r.status == "done" for r in reqs2))

    def test_random(self):
        for n in (3, 4, 6):
            rng = np.random.default_rng(20 + n)
            cell, toy, mounts = ring(n, rng)
            tasks = {nm: [rng.uniform(-math.pi * .8, math.pi * .8, 3) for _ in range(3)] for nm in mounts}
            reqs, ticks, min_d, tick_s = run(self, cell, toy, mounts, tasks)
            report("random", n, reqs, ticks, min_d, tick_s, cell)
            self.assertTrue(all(r.status in ("done", "infeasible") for r in reqs))


if __name__ == "__main__":
    unittest.main()
