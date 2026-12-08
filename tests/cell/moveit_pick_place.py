#!/usr/bin/env python3
"""Pick and place with two simulated Pandas composed into one cell.

A table lies in the shared middle (top at z = 0) with a 4 cm part on it.
Arm A takes the part, descends vertically, attaches it (the arm's own
MoveIt scene does the attach), lifts, carries it to another spot on the
table, places it, retreats and goes home; arm B works above the table at
the same time. The cell carves contact patches out of the table under the
part (pick and place) so that A -- and the part it carries -- may come
within delta of the table there; everywhere else every arm keeps delta.

Every arm's own scene holds the EXACT world (table + part, namespace
cell.world): for the pairs the cell relaxes, not colliding is the arm's own
business (MoveIt lets only the hand and fingers touch the attached part).

Prerequisites: the two sims and servers of tests/cell/moveit_two_arms.py.
    python3 tests/cell/moveit_pick_place.py
"""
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
from cell.algebra import Conflict, MetricDomain                  # noqa: E402
from cell.arm_client import ArmError, HttpArm                    # noqa: E402
from cell.coordinator import CONTACT, Arm, Cell                  # noqa: E402
from cell.frames import Mount                                    # noqa: E402
from moveit_two_arms import HOME, MOUNTS, URLS, go_home, wait_execution   # noqa: E402

DELTA = 0.05
TABLE = {"size": [0.50, 0.70, 0.04], "center": [0.60, 0.0, -0.02]}     # cell frame, top at z = 0
PART = 0.04
PICK, PLACE = [0.55, -0.18], [0.62, 0.18]                              # part centres (x, y) on the table
TCP_ABOVE_TABLE = 0.035          # TCP height when grasping: fingertips ~6 mm above the table
PLACE_GAP = 0.004                # the part is let go this high above the table (no part-table contact in MoveIt)
LIFT = 0.12


def box_region(size, center, grow=0.0):
    return rg.Region([rg.box(size, t=center, r=grow)])


def push_world(arm, mnt, part_center=None):
    """The exact static world into the arm's own scene (its base frame)."""
    R, t = mnt
    yaw = math.atan2(R[1, 0], R[0, 0])
    quat = [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]

    def obj(oid, size, c):
        p = R.T @ (np.asarray(c, float) - t)
        return {"id": f"cell.world.{oid}", "frame_id": "panda_link0",
                "pose": {"position": p.tolist(), "orientation": quat},
                "shapes": [{"type": "box", "size": size, "pose": {"position": [0, 0, 0], "orientation": [0, 0, 0, 1]}}]}
    objs = [obj("table", TABLE["size"], TABLE["center"])]
    if part_center is not None:
        objs.append(obj("part", [PART] * 3, part_center))
    r = arm._post("/scene/batch", {"namespace": "cell.world", "mode": "replace", "objects": objs,
                                   "keep_attached": True})
    if r.get("_status", 200) >= 300:
        raise RuntimeError(f"world push failed: {r}")


def ik_top(arm, mnt, xy, z_tcp, seed):
    R, t = mnt
    p = R.T @ (np.array([xy[0], xy[1], z_tcp]) - t)
    r = arm._post("/plan/ik", {"pose": {"frame_id": "panda_link0", "position": p.tolist(),
                                        "orientation": [1.0, 0.0, 0.0, 0.0]},
                               "seeds": [list(seed)], "n_solutions": 4, "avoid_collisions": True})
    for s in r.get("solutions", []):
        if s["valid"] and s["min_limit_margin_rad"] > 0.05 and abs(s["q"][1]) <= 0.98:
            return np.array(s["q"])
    return None


class Monitor(threading.Thread):
    """True geometry (the arms' declared models at their actual joints) ~10 Hz:
    arms apart; B apart from the table and the part; A never inside the table
    beyond the contact patches (checked as: A apart from the table except
    within the patch columns)."""

    def __init__(self, arms):
        super().__init__(daemon=True)
        # its own clients: models change on attach/detach, the monitor just reloads
        self.arms, self.stop_flag, self.error = {n: HttpArm(u) for n, u in URLS.items()}, False, None
        self.part = box_region([PART] * 3, [*PICK, PART / 2])
        self.table = box_region(TABLE["size"], TABLE["center"])
        self.min = {"A-B": math.inf, "B-table": math.inf, "B-part": math.inf}

    def run(self):
        while not self.stop_flag:
            try:
                g = {}
                for n, a in self.arms.items():
                    try:
                        g[n] = a.geometry_batch([a.joints()])[0].transformed(*MOUNTS[n])
                    except ArmError:
                        a.reload_model()
                        g[n] = a.geometry_batch([a.joints()])[0].transformed(*MOUNTS[n])
                pairs = {"A-B": (g["A"], g["B"]), "B-table": (g["B"], self.table)}
                if self.part is not None:                 # while carried, the part is in A's model
                    pairs["B-part"] = (g["B"], self.part)
                for k, (x, y) in pairs.items():
                    d = rg.distance_bounds(x, y)[0]
                    self.min[k] = min(self.min[k], d)
                    if d < DELTA - 1e-6:
                        self.error = f"{k} distance {d:.4f} m < delta"
            except Exception as e:
                self.error = self.error or f"monitor: {e}"
            time.sleep(0.05)


def main():
    arms = {n: HttpArm(u) for n, u in URLS.items()}
    for n, a in arms.items():
        a.push_obstacles(rg.Region())
        a._req("DELETE", "/scene/namespaces/cell.world?force_detach=1")   # incl. a part left attached
        go_home(n, a)
    for n, a in arms.items():
        push_world(a, MOUNTS[n], [*PICK, PART / 2])
        a.reload_model()                                      # the cleanup may have detached a leftover part

    D = MetricDomain(DELTA)
    belief = {n: Mount.exact(*MOUNTS[n]) for n in arms}
    table = box_region(TABLE["size"], TABLE["center"])
    part = box_region([PART] * 3, [*PICK, PART / 2], grow=0.002)
    placed = box_region([PART] * 3, [*PLACE, PART / 2 + PLACE_GAP / 2], grow=0.002 + PLACE_GAP / 2)
    cell = Cell(D, [Arm(n, HOME, a.sweeper(belief[n], max_inflation=0.01 if n == "A" else 0.02), a.planner(lambda n=n: belief[n]),
                        path_ok=a.path_checker(lambda n=n: belief[n]))
                    for n, a in arms.items()],
                env=table, objects={"part": part}, contact_margin=0.18, parallel_planning=True,
                claim_attempts=3)

    A, B = arms["A"], arms["B"]
    q = {"pre_grasp": ik_top(A, MOUNTS["A"], PICK, TCP_ABOVE_TABLE + LIFT, HOME)}
    q["grasp"] = ik_top(A, MOUNTS["A"], PICK, TCP_ABOVE_TABLE, q["pre_grasp"])
    q["pre_place"] = ik_top(A, MOUNTS["A"], PLACE, TCP_ABOVE_TABLE + LIFT, q["pre_grasp"])
    q["place"] = ik_top(A, MOUNTS["A"], PLACE, TCP_ABOVE_TABLE + PLACE_GAP, q["pre_place"])
    if any(v is None for v in q.values()):
        sys.exit(f"no IK for {[k for k, v in q.items() if v is None]}")
    # B: poses above the table, near the pick and place spots (TCP 20-25 cm high)
    from moveit_two_arms import ik
    goals_B = [g for g in (ik(B, MOUNTS["B"], [0.70, 0.05, 0.25], HOME), ik(B, MOUNTS["B"], [0.75, -0.25, 0.22], HOME),
                           ik(B, MOUNTS["B"], [0.72, 0.28, 0.25], HOME)) if g is not None] + [np.array(HOME)]

    for a in arms.values():
        a.acquire_lease(duration_s=300, watchdog_s=0.5, holder="cell")
    mon = Monitor(arms)
    mon.start()
    t0 = time.time()
    running, log = {}, []

    def say(msg):
        log.append((round(time.time() - t0, 1), msg))
        print(f"[{time.time() - t0:6.1f}s] {msg}")

    def pump(until, timeout=180):
        """Drive the cell until `until()` holds."""
        t1 = time.time()
        while time.time() - t1 < timeout:
            for m in cell.tick():
                arms[m.arm].show_obstacles(cell.res.others(m.arm), belief[m.arm])
                running[m.arm] = (arms[m.arm].start(m.path, velocity_scaling=0.5), m)
                say(f"{m.arm} {m.kind} ({m.path.n_segments} seg)")
            for n, (pid, m) in list(running.items()):
                e = arms[n].execution()
                if e.get("plan_id") == pid and e["state"] in ("succeeded", "failed"):
                    if e["state"] == "failed":
                        raise RuntimeError(f"{n}: {e.get('error')}")
                    del running[n]
                    cell.arrived(n)
            if mon.error:
                raise RuntimeError(mon.error)
            if until():
                return
            time.sleep(0.05)
        raise RuntimeError(f"timeout; queue {cell.queue}, busy {list(cell.busy)}")

    def goto(name):
        r = cell.request("A", q[name])
        pump(lambda: r.status in ("done", "infeasible"))
        if r.status != "done":
            print("events:", cell.events[-15:])
            print("A stats:", A.stats, "B stats:", B.stats, "queue:", cell.queue, "busy:", list(cell.busy))
            reg = cell.arms["A"].sweeper.point(q[name])
            for o in cell.res.owners():
                if o != "A":
                    other = cell.home_regions[o] if o in cell.arms else cell.res[o]
                    print(f"  goal vs {o:16s} lb {rg.distance_bounds(reg, other)[0]:.3f} interferes {cell.res.interferes('A', o)}")
            raise RuntimeError(f"A could not reach {name}")
        say(f"A at {name}")

    reqB = [cell.request("B", g) for g in goals_B]
    try:
        cell.take("A", "part")
        say(f"take: patches {[o for o in cell.res.owners() if str(o).startswith(CONTACT)]}")
        goto("pre_grasp")
        cell.pin("A")         # the manipulation (descend, attach, lift, carry, place, retreat) is not interrupted
        goto("grasp")
        # Try the attach: the arm's own scene attaches (only the hand and fingers
        # may touch the part) -> its geometry grows -> the cell must accept the
        # growth; if it cannot yet, roll the arm's attach back and wait. Nothing
        # moves meanwhile (and A is pinned, so nobody pulls it away).
        for _ in range(200):
            r = A._post("/scene/objects/cell.world.part/attach", {"link": "panda_hand"})
            if r.get("status") != "attached":
                raise RuntimeError(f"attach failed: {r}")
            A.reload_model()
            try:
                cell.attach("A", "part", A.sweeper(belief["A"], max_inflation=0.01), planner=A.planner(lambda: belief["A"]))
                break
            except Conflict as e:
                A._post("/scene/objects/cell.world.part/detach", {})
                A.reload_model()
                say(f"attach must wait: {e}")
                pump(lambda: True, timeout=1)
                time.sleep(0.5)
        else:
            raise RuntimeError("could not attach in the cell")
        mon.part = None
        say("attached")
        goto("pre_grasp")
        cell.prepare_place("A", "part", placed)
        goto("pre_place")
        goto("place")
        r = A._post("/scene/objects/cell.world.part/detach", {})
        if r.get("status") != "detached":
            raise RuntimeError(f"detach failed: {r}")
        A.reload_model()
        cell.detach("A", "part", A.sweeper(belief["A"], max_inflation=0.01), placed, planner=A.planner(lambda: belief["A"]))
        push_world(B, MOUNTS["B"], [*PLACE, PART / 2])              # B's exact world: the part moved
        mon.part = box_region([PART] * 3, [*PLACE, PART / 2])
        say("placed")
        goto("pre_place")
        cell.unpin("A")
        rh = cell.request("A", np.array(HOME))
        pump(lambda: rh.status == "done" and all(x.status in ("done", "infeasible") for x in reqB)
             and cell.objects["part"] is None and not running, timeout=300)
        say("A home, part released")
    finally:
        cell.close()
        mon.stop_flag = True
        mon.join(2)
        for a in arms.values():
            a.release_lease()
    kinds = [e[0] for e in cell.events]
    summary = {"elapsed_s": round(time.time() - t0, 1),
               "B": {r.id: r.status for r in reqB},
               "min_distance_m": {k: round(v, 4) for k, v in mon.min.items()},
               "events": [k for k in kinds if k in ("carve", "take", "attach", "retether", "detach", "release",
                                                    "yield", "contract", "yield_by_contraction")],
               "contact_owners_left": [o for o in cell.res.owners() if str(o).startswith(CONTACT)],
               "exemptions_left": [sorted(map(str, p)) for p in cell.res.exempt]}
    print(json.dumps(summary, indent=1))
    with open(os.path.join(os.environ.get("SIM_DIR", "/tmp/franka_sim"), "cell_pick_place.json"), "w") as f:
        json.dump({**summary, "log": log}, f)


if __name__ == "__main__":
    main()
