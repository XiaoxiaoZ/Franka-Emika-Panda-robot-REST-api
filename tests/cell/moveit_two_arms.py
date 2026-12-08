#!/usr/bin/env python3
"""Two simulated Pandas (two MoveIt demo.launch, two FrankaServer dev
servers) composed into one cell, moving concurrently with overlapping
workspaces. The cell only uses the arms' HTTP contract.

Prerequisites (see tests/sim/README.md):
    SIM_ID=0 tests/sim/start_sim.sh; SIM_ID=1 tests/sim/start_sim.sh
    for i in 0 1; do SIM_ID=$i FRANKA_ALLOW_EXECUTE=1 FRANKA_VIRTUAL_WALLS=0 tests/sim/restart_server.sh; done

    python3 tests/cell/moveit_two_arms.py [--fidelity capsule|mesh] [--delta 0.05]

A monitor thread samples both arms' actual joints (~10 Hz) and computes the
distance between their declared collision models in the cell frame; the run
fails if it ever drops below delta.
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
from cell import region as rg                                    # noqa: E402
from cell.algebra import MetricDomain                            # noqa: E402
from cell.arm_client import HttpArm                              # noqa: E402
from cell.coordinator import Arm, Cell                           # noqa: E402
from cell.algebra import LawViolation                           # noqa: E402
from cell.frames import Mount, calibrate_from_points, rot_z      # noqa: E402
from cell.sweep import Path                                      # noqa: E402

HOME = [0, -1.0, 0, -2.6, 0, 1.7, 0.785]       # compact (x <= 0.34 m); joint2 within the planning limit +-1.0
BASE_DISTANCE = 1.2


def mount(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return (np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]), np.array([x, y, 0.0]))


MOUNTS = {"A": mount(0, 0, 0), "B": mount(BASE_DISTANCE, 0, math.pi)}
URLS = {"A": "http://127.0.0.1:5100", "B": "http://127.0.0.1:5101"}


def wait_execution(arm, plan_id, timeout=120):
    t0 = time.time()
    while time.time() - t0 < timeout:
        e = arm.execution()
        if e.get("plan_id") == plan_id and e["state"] in ("succeeded", "failed"):
            return e
        time.sleep(0.1)
    raise RuntimeError("execution timed out")


def go_home(name, arm):
    """Before the cell exists: bring each arm home on its own (one at a time)."""
    q = arm.joints()
    if np.max(np.abs(q - HOME)) < 1e-3:
        return
    r = arm._post("/plan/dry_run", {"target": {"type": "joints", "joints": HOME}, "planner": "RRTConnect"})
    if r.get("success"):
        pts = [p["q"] for p in r["trajectory"]["points"]]
        pts[-1] = HOME
    else:          # e.g. start outside the planning limits: straight joint line, collision-checked by the arm
        pts = [q.tolist(), HOME]
    e = wait_execution(arm, arm.start(Path(pts), velocity_scaling=0.8))
    if e["state"] != "succeeded":
        raise RuntimeError(f"{name}: homing failed: {e}")


def ik(arm, mnt, p_cell, seed):
    """Joint goal for a TCP position in the cell frame, gripper pointing down."""
    R, t = mnt
    p = R.T @ (np.asarray(p_cell) - t)
    r = arm._post("/plan/ik", {"pose": {"frame_id": "panda_link0", "position": p.tolist(),
                                        "orientation": [1.0, 0.0, 0.0, 0.0]},
                               "seeds": [list(seed)], "n_solutions": 4})
    for s in r.get("solutions", []):
        # the installed MoveIt config limits joint2 to +-1.0 rad for planning
        if s["valid"] and s["min_limit_margin_rad"] > 0.05 and abs(s["q"][1]) <= 0.98:
            return np.array(s["q"])
    return None


class Monitor(threading.Thread):
    def __init__(self, arms, delta):
        super().__init__(daemon=True)
        self.arms, self.delta = arms, delta
        self.samples, self.stop_flag, self.min_d, self.error = [], False, math.inf, None
        self.obstacle, self.min_obstacle = None, math.inf      # a scanned box (true pose), if any

    def run(self):
        while not self.stop_flag:
            try:
                geo, moving = {}, {}
                for n, a in self.arms.items():
                    q = a.joints()
                    geo[n] = a.geometry_batch([q])[0].transformed(*MOUNTS[n])
                lb, _ = rg.distance_bounds(geo["A"], geo["B"])
                self.min_d = min(self.min_d, lb)
                ob = self.obstacle
                if ob is not None:
                    d = min(rg.distance_bounds(g, ob)[0] for g in geo.values())
                    self.min_obstacle = min(self.min_obstacle, d)
                    if d < self.delta - 1e-6:
                        self.error = f"an arm is {d:.4f} m from the scanned box"
                self.samples.append((time.time(), lb))
                if lb < self.delta - 1e-6:
                    self.error = f"distance {lb:.4f} m < delta"
            except Exception as e:                     # keep monitoring
                self.error = self.error or f"monitor: {e}"
            time.sleep(0.05)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fidelity", default="capsule", choices=["capsule", "mesh"])
    ap.add_argument("--delta", type=float, default=0.05)
    ap.add_argument("--max-inflation", type=float, default=0.02)
    ap.add_argument("--speed", type=float, default=0.5)
    ap.add_argument("--max-minutes", type=float, default=20)
    ap.add_argument("--b-belief", default="0,0,0",
                    help="cell's belief of B's base minus the truth: dx,dy (m), dyaw (deg)")
    ap.add_argument("--b-uncert", default="0,0", help="declared bound for B: e_t (m), e_r (deg)")
    ap.add_argument("--calibrate-after", type=int, default=-1,
                    help="after this many finished requests, calibrate B from observations of its hand")
    ap.add_argument("--obs-sigma", type=float, default=0.002, help="observation noise (m)")
    ap.add_argument("--calib-poses", type=int, default=4,
                    help="B first visits this many spread poses near its home (a calibration routine)")
    ap.add_argument("--contract", type=int, default=1, help="contract tethers with straight shortcuts")
    ap.add_argument("--parallel", type=int, default=1, help="speculative parallel planning")
    ap.add_argument("--lease", type=int, default=1, help="hold both arms' motion leases (watchdog 0.5 s)")
    ap.add_argument("--scan-at", type=int, default=-1,
                    help="after this many finished requests a scan adds a box in the middle")
    ap.add_argument("--scan-remove-after", type=int, default=4,
                    help="... and this many requests later the box is gone again")
    ap.add_argument("--label", default=None)
    args = ap.parse_args()
    rng = np.random.default_rng(7)
    if 0.02 * math.sqrt(3) >= args.delta:
        sys.exit("delta must exceed the obstacle voxel diagonal (0.035 m)")

    arms = {n: HttpArm(u, fidelity=args.fidelity) for n, u in URLS.items()}
    for n, a in arms.items():
        a.push_obstacles(rg.Region())                                    # clear leftovers
        go_home(n, a)
        print(f"{n}: home, contract {a.contract['contract_version']}, "
              f"L = {[round(x, 2) for x in a.lipschitz]} m/rad, fidelity {args.fidelity}")

    # The cell frame is A's base (A's mount is exact); only B's placement is
    # believed, with a declared bound. MOUNTS holds the truth (monitor only).
    dx, dy, dyaw = [float(v) for v in args.b_belief.split(",")]
    e_t, e_r = [float(v) for v in args.b_uncert.split(",")]
    RB, tB = MOUNTS["B"]
    belief = {"A": Mount.exact(*MOUNTS["A"]),
              "B": Mount(rot_z(math.radians(dyaw)) @ RB, tB + [dx, dy, 0], e_t, math.radians(e_r))}
    if not belief["B"].contains_transform(RB, tB):
        print("WARNING: the declared bound does NOT contain the true placement")
    print("belief B:", belief["B"])
    D = MetricDomain(args.delta)
    cell = Cell(D, [Arm(n, HOME, a.sweeper(belief[n], max_inflation=args.max_inflation),
                        a.planner(lambda n=n: belief[n]),
                        path_ok=a.path_checker(lambda n=n: belief[n]) if args.contract else None)
                    for n, a in arms.items()], parallel_planning=args.parallel)
    calibrations, refusals, seen_B, tried_at = [], [], [], -1
    scan = {"added_at": None, "removed_at": None, "stopped": [], "acks_s": []}

    def push_scene(version):
        """Distribute the cell's view to every arm and acknowledge it."""
        for n, a in arms.items():
            t1 = time.time()
            a.show_obstacles(cell.res.others(n), belief[n])
            cell.ack_scene("scan", version, n)
            scan["acks_s"].append(round(time.time() - t1, 2))

    # tasks: both arms reach into the shared middle -- the first goal is the SAME
    # spot for both (a contest), then different middle and side goals.
    c = BASE_DISTANCE / 2
    mid = [[c, 0.0, 0.25], [c - 0.05, 0.2, 0.3], [c + 0.05, -0.2, 0.3], [c, 0.1, 0.2]]
    goals = {"A": [mid[0], mid[1], [0.3, -0.45, 0.3], mid[3]],
             "B": [mid[0], mid[2], [BASE_DISTANCE - 0.3, 0.45, 0.3], mid[3]]}
    tasks = {}
    for n, a in arms.items():
        tasks[n] = []
        for g in goals[n]:
            q = ik(a, MOUNTS[n], g, HOME)
            if q is None:
                print(f"{n}: no IK for {g}, skipped")
            else:
                tasks[n].append(q)
        tasks[n].append(np.array(HOME))
        print(f"{n}: {len(tasks[n])} tasks")
    # calibration routine for B (same in every run, so runs are comparable):
    # a few spread poses near home, reserved like any other request
    crng = np.random.default_rng(11)
    cal = []
    while len(cal) < args.calib_poses:
        q = np.array(HOME) + crng.uniform(-0.6, 0.6, 7) * [1, 0.5, 1, 0.5, 1, 0.5, 0]
        if abs(q[1]) <= 0.98 and arms["B"]._post("/plan/check_state", {"joints": q.tolist()}).get("valid"):
            cal.append(q)
    tasks["B"] = cal + tasks["B"]

    if args.lease:
        for n, a in arms.items():
            a.acquire_lease(duration_s=120, watchdog_s=0.5, holder=f"cell:{n}")
    mon = Monitor(arms, args.delta)
    mon.start()
    t0 = time.time()
    open_req = {n: None for n in arms}
    running = {}                                                         # arm -> (plan_id, Motion)
    both_moving = 0.0
    phase = {"tick": 0.0, "show_obstacles": 0.0, "start": 0.0, "arrived": 0.0, "poll": 0.0}
    last = time.time()
    reqs = []
    try:
        while time.time() - t0 < args.max_minutes * 60:
            for n in arms:
                r = open_req[n]
                # queue the next task as soon as the previous one is granted, so the
                # cell can plan it while the arm moves (pipelining)
                if (r is None or r.status in ("moving", "done", "infeasible")) and tasks[n]:
                    open_req[n] = cell.request(n, tasks[n].pop(0))
                    reqs.append(open_req[n])
            _t = time.perf_counter()
            started_now = cell.tick()
            phase["tick"] += time.perf_counter() - _t
            for m in started_now:
                if m.arm == "B":
                    seen_B.extend(m.path.waypoints.tolist())       # configurations A's camera saw
                # the arm checks the path against its own scene: show it what the
                # others hold NOW (the grant guarantees separation from it)
                _t = time.perf_counter()
                arms[m.arm].show_obstacles(cell.res.others(m.arm), belief[m.arm])
                phase["show_obstacles"] += time.perf_counter() - _t
                _t = time.perf_counter()
                pid = arms[m.arm].start(m.path, velocity_scaling=args.speed)
                phase["start"] += time.perf_counter() - _t
                running[m.arm] = (pid, m)
                print(f"[{time.time() - t0:6.1f}s] {m.arm} start {m.kind:7s} "
                      f"({m.path.n_segments} seg){'  req#%d' % m.request.id if m.request else ''}")
            now = time.time()
            if len(running) == 2:
                both_moving += now - last
            last = now
            for n, (pid, m) in list(running.items()):
                _t = time.perf_counter()
                e = arms[n].execution()
                phase["poll"] += time.perf_counter() - _t
                if e.get("plan_id") == pid and e["state"] in ("succeeded", "failed"):
                    if e["state"] == "failed":
                        raise RuntimeError(f"{n}: execution failed: {e.get('error')}")
                    del running[n]
                    _t = time.perf_counter()
                    cell.arrived(n)
                    phase["arrived"] += time.perf_counter() - _t
                    print(f"[{now - t0:6.1f}s] {n} arrived ({m.kind})")
            if mon.error:
                raise RuntimeError(mon.error)
            lost = [n for n, a in arms.items() if a.lease_lost]
            if lost:
                raise RuntimeError(f"lost the motion lease of {lost} (watchdog?)")
            ndone = sum(r.status == "done" for r in reqs)
            if args.scan_at >= 0 and scan["added_at"] is None and ndone >= args.scan_at:
                # a plausible scan: a box in the shared middle, but not on top of an arm
                now_geo = {n: a.geometry_batch([a.joints()])[0].transformed(*MOUNTS[n]) for n, a in arms.items()}
                for c in ([0.6, 0.0, 0.12], [0.6, 0.3, 0.12], [0.6, -0.3, 0.12], [0.5, 0.0, 0.5]):
                    box = rg.Region([rg.box([0.14, 0.14, 0.14], t=[BASE_DISTANCE / 2 + c[0] - 0.6, c[1], c[2]])])
                    if all(rg.distance_bounds(g, box)[0] > args.delta + 0.05 for g in now_geo.values()):
                        break
                out = cell.update_scene("scan", box)
                mon.obstacle = box
                for a in out["stop"]:                               # stop the arms in the way
                    arms[a]._get("/control/stop")
                    pid = running.pop(a)[0]
                    wait_execution(arms[a], pid)
                    cell.halted(a, arms[a].joints())
                    scan["stopped"].append(a)
                push_scene(out["version"])
                scan["added_at"], scan["added_ndone"] = round(time.time() - t0, 1), ndone
                print(f"[{time.time() - t0:6.1f}s] scan: box in the middle; stopped {out['stop']}, stranded {out['stranded']}")
            if scan["added_at"] is not None and scan["removed_at"] is None \
                    and ndone >= scan["added_ndone"] + args.scan_remove_after:
                out = cell.update_scene("scan", rg.Region())
                push_scene(out["version"])
                mon.obstacle = None
                scan["removed_at"] = round(time.time() - t0, 1)
                print(f"[{time.time() - t0:6.1f}s] scan: box gone")
            if 0 <= args.calibrate_after <= ndone and ndone > tried_at and len(seen_B) >= 6:
                # Simulated observation: A's wrist camera sees B's hand at the
                # configurations B has passed through -> points in A's base = the
                # cell frame, with noise. No extra motion is needed.
                tried_at = ndone
                Q = np.array(seen_B)
                Q = Q[np.linspace(0, len(Q) - 1, min(len(Q), 40)).astype(int)]
                r = arms["B"]._post("/robot/geometry/poses", {"joints": Q.tolist()})
                hi = r["links"].index("panda_hand")
                P_B = np.array([np.array(P[hi]).reshape(4, 4)[:3, 3] for P in r["poses"]])
                P_cell = P_B @ RB.T + tB + rng.normal(0, args.obs_sigma, P_B.shape)
                new, res = calibrate_from_points(P_B, P_cell, args.obs_sigma)
                info = {"at_s": round(time.time() - t0, 1), "points": len(P_B), "mount": repr(new),
                        "true_error_mm": round(float(np.linalg.norm(new.t - tB)) * 1000, 2),
                        "bound_contains_truth": bool(new.contains_transform(RB, tB))}
                try:
                    belief["B"] = cell.refine_mount("B", new)   # meet with what the cell knew
                except LawViolation:
                    refusals.append(info)
                    print(f"[{time.time() - t0:6.1f}s] calibration refused (contradicts the current bound): {new}")
                    continue
                calibrations.append({**info, "belief": repr(belief["B"])})
                print(f"[{time.time() - t0:6.1f}s] calibration from {len(P_B)} observations: {new} -> {belief['B']}")
            if not any(tasks.values()) and cell.idle() and not running:
                break
            time.sleep(0.05)
        else:
            raise RuntimeError("time limit")
    finally:
        cell.close()
        for a in arms.values():
            a.release_lease()
        mon.stop_flag = True
        mon.join(2)
        for n in running:                                                # leave nothing moving
            try:
                arms[n]._get("/control/stop")
            except Exception:
                pass

    elapsed = time.time() - t0
    summary = {
        "label": args.label, "b_belief": args.b_belief, "b_uncert": args.b_uncert, "calibrations": calibrations,
        "calibration_refusals": refusals, "scan": scan, "min_distance_to_scan_m": round(mon.min_obstacle, 4),
        "fidelity": args.fidelity, "delta_m": args.delta, "elapsed_s": round(elapsed, 1),
        "requests": {r.id: (r.arm, r.status) for r in reqs},
        "done": sum(r.status == "done" for r in reqs), "infeasible": sum(r.status == "infeasible" for r in reqs),
        "yields": sum(e[0] == "yield" for e in cell.events),
        "tightens": sum(e[0] == "tighten" for e in cell.events),
        "contractions": sum(e[0] == "contract" for e in cell.events),
        "min_distance_m": round(mon.min_d, 4), "monitor_samples": len(mon.samples),
        "both_moving_fraction": round(both_moving / elapsed, 3),
        "coordinator_phases_s": {k: round(v, 2) for k, v in phase.items()},
        "arm_stats": {n: a.stats for n, a in arms.items()},
    }
    print(json.dumps(summary, indent=1))
    out = os.path.join(os.environ.get("SIM_DIR", "/tmp/franka_sim"), f"cell_run_{args.label or args.fidelity}.json")
    with open(out, "w") as f:
        json.dump({**summary, "events": [list(map(str, e)) for e in cell.events],
                   "distance_trace": mon.samples}, f)
    print("log:", out)


if __name__ == "__main__":
    main()
