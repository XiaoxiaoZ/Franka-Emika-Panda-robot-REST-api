#!/usr/bin/env python3
"""N simulated Pandas (sims 0..N-1: masters 11312+i, APIs 5100+i) on a
circle, all facing the centre, composed into one cell through the HTTP
contract. Every arm: its own spot near the centre -> the SAME centre spot
as everybody (all conflict) -> the spot of its next neighbour (a circular
wait) -> home. A monitor checks every pair (declared models, actual
joints, ~10 Hz) against delta.

    for i in 0 1 2; do SIM_ID=$i tests/sim/start_sim.sh; done
    for i in 0 1 2; do SIM_ID=$i FRANKA_ALLOW_EXECUTE=1 FRANKA_VIRTUAL_WALLS=0 tests/sim/restart_server.sh; done
    python3 tests/cell/moveit_n_arms.py --n 3
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
sys.path.insert(0, os.path.dirname(__file__))
from cell import region as rg                                    # noqa: E402
from cell.algebra import MetricDomain                            # noqa: E402
from cell.arm_client import ArmError, HttpArm                    # noqa: E402
from cell.coordinator import Arm, Cell                           # noqa: E402
from cell.frames import Mount                                    # noqa: E402
from moveit_two_arms import HOME, go_home, ik, mount             # noqa: E402


class Monitor(threading.Thread):
    def __init__(self, urls, mounts, delta):
        super().__init__(daemon=True)
        self.arms = {n: HttpArm(u) for n, u in urls.items()}
        self.mounts, self.delta = mounts, delta
        self.stop_flag, self.error, self.min_d, self.samples = False, None, math.inf, 0

    def run(self):
        names = list(self.arms)
        while not self.stop_flag:
            try:
                g = {}
                for n, a in self.arms.items():
                    try:
                        g[n] = a.geometry_batch([a.joints()])[0].transformed(*self.mounts[n])
                    except ArmError:
                        a.reload_model()
                        g[n] = a.geometry_batch([a.joints()])[0].transformed(*self.mounts[n])
                for i, x in enumerate(names):
                    for y in names[i + 1:]:
                        d = rg.distance_bounds(g[x], g[y])[0]
                        self.min_d = min(self.min_d, d)
                        if d < self.delta - 1e-6:
                            self.error = f"{x}-{y} distance {d:.4f} m < delta"
                self.samples += 1
            except Exception as e:
                self.error = self.error or f"monitor: {e}"
            time.sleep(0.05)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=3)
    ap.add_argument("--radius", type=float, default=0.65, help="bases on a circle of this radius (m)")
    ap.add_argument("--delta", type=float, default=0.05)
    ap.add_argument("--max-minutes", type=float, default=15)
    args = ap.parse_args()
    names = [f"R{i}" for i in range(args.n)]
    urls = {n: f"http://127.0.0.1:{5100 + i}" for i, n in enumerate(names)}
    mounts = {}
    for i, n in enumerate(names):
        a = 2 * math.pi * i / args.n
        mounts[n] = mount(args.radius * math.cos(a), args.radius * math.sin(a), a + math.pi)   # facing the centre

    arms = {n: HttpArm(u) for n, u in urls.items()}
    for n, a in arms.items():
        a.push_obstacles(rg.Region())
        a._req("DELETE", "/scene/namespaces/cell.world?force_detach=1")
        a.reload_model()
        go_home(n, a)

    D = MetricDomain(args.delta)
    cell = Cell(D, [Arm(n, HOME, a.sweeper(Mount.exact(*mounts[n])), a.planner(mounts[n]),
                        path_ok=a.path_checker(mounts[n])) for n, a in arms.items()],
                parallel_planning=True, claim_attempts=3)

    # tasks (TCP points in the cell frame, gripper down)
    own = {}
    for i, n in enumerate(names):
        # on the bisector between arm i and arm i+1, so the spot is free while
        # everybody else is home (the layout condition); arm i-1 will want it later
        a = 2 * math.pi * (i + 0.5) / args.n
        own[n] = [0.10 * math.cos(a), 0.10 * math.sin(a), 0.30]
    centre = [0.0, 0.0, 0.35]
    tasks = {}
    for i, n in enumerate(names):
        nxt = names[(i + 1) % args.n]
        goals = []
        for p in (own[n], centre, own[nxt]):
            q = ik(arms[n], mounts[n], p, HOME)
            if q is not None:
                goals.append(q)
            else:
                print(f"{n}: no IK for {np.round(p, 2).tolist()}, skipped")
        tasks[n] = goals + [np.array(HOME)]

    for a in arms.values():
        a.acquire_lease(duration_s=300, watchdog_s=0.5, holder="cell")
    mon = Monitor(urls, mounts, args.delta)
    mon.start()
    t0 = time.time()
    running, reqs, open_req = {}, [], {n: None for n in names}
    busy_time = {n: 0.0 for n in names}
    last = time.time()
    try:
        while time.time() - t0 < args.max_minutes * 60:
            for n in names:
                r = open_req[n]
                if (r is None or r.status in ("moving", "done", "infeasible")) and tasks[n]:
                    open_req[n] = cell.request(n, tasks[n].pop(0))
                    reqs.append(open_req[n])
            for m in cell.tick():
                running[m.arm] = (arms[m.arm].start_in_view(m.path, cell.res.others(m.arm), mounts[m.arm], velocity_scaling=0.5), m)
                print(f"[{time.time() - t0:6.1f}s] {m.arm} {m.kind} ({m.path.n_segments} seg)", flush=True)
            now = time.time()
            for n in running:
                busy_time[n] += now - last
            last = now
            for n, (pid, m) in list(running.items()):
                e = arms[n].execution()
                if e.get("plan_id") == pid and e["state"] in ("succeeded", "failed"):
                    if e["state"] == "failed":
                        raise RuntimeError(f"{n}: {e.get('error')}")
                    del running[n]
                    cell.arrived(n)
            if mon.error:
                raise RuntimeError(mon.error)
            if not any(tasks.values()) and cell.idle() and not running:
                break
            time.sleep(0.05)
        else:
            raise RuntimeError(f"time limit; queue {cell.queue}")
    finally:
        cell.close()
        mon.stop_flag = True
        mon.join(2)
        for a in arms.values():
            a.release_lease()
    elapsed = time.time() - t0
    kinds = [e[0] for e in cell.events]
    summary = {"n": args.n, "elapsed_s": round(elapsed, 1),
               "done": sum(r.status == "done" for r in reqs), "requests": len(reqs),
               "infeasible": sum(r.status == "infeasible" for r in reqs),
               "min_pair_distance_m": round(mon.min_d, 4), "monitor_samples": mon.samples,
               "yields": kinds.count("yield"), "contractions": kinds.count("contract"),
               "yield_by_contraction": kinds.count("yield_by_contraction"),
               "moving_share": {n: round(t / elapsed, 2) for n, t in busy_time.items()}}
    print(json.dumps(summary, indent=1))
    with open(os.path.join(os.environ.get("SIM_DIR", "/tmp/franka_sim"), f"cell_n{args.n}.json"), "w") as f:
        json.dump({**summary, "events": [list(map(str, e)) for e in cell.events]}, f)


if __name__ == "__main__":
    main()
