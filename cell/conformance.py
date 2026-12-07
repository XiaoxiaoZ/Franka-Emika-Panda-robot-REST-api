"""Conformance tests of the arm contract (docs/cell_design.md section 3.5),
run against any arm through its HTTP API only -- the arm stays a black box.

    L1  geometry is a sound over-approximation      probes just outside the declared
                                                    model must not collide in the
                                                    arm's OWN collision checker
    L2  executes the given plan within the declared tracking error
    L4  refuses a plan whose start is not where the arm is; unknown plans
    L5  lease, L6 watchdog                          reported as not implemented if absent
    L7  declared Lipschitz bounds hold for the declared model

L1 uses the arm as its own oracle: a probe sphere placed where the declared
model says "free" is pushed into the arm's scene; if the arm then reports a
collision with it at that configuration, the geometry the arm plans with
reaches outside what it declared.

L2/L4 move the robot (execute) -- simulation only.
"""
import math
import time

import numpy as np

from . import region as rg
from .arm_client import HttpArm
from .sweep import Path

PROBE_NS = "conformance"


def _result(law, ok, **evidence):
    return {"law": law, "status": "pass" if ok is True else "fail" if ok is False else ok, **evidence}


def random_configs(arm, n, rng, joint2_max=0.98):
    """Valid configurations (the arm's own check), with joint 2 inside the
    planning limit of this lab's MoveIt config."""
    lo = np.array([-2.7, -joint2_max, -2.7, -2.9, -2.7, 0.2, -2.7])
    hi = np.array([2.7, joint2_max, 2.7, -0.3, 2.7, 3.5, 2.7])
    out, tries = [], 0
    while len(out) < n and tries < 40 * n:
        tries += 1
        q = rng.uniform(lo, hi)
        if arm._post("/plan/check_state", {"joints": q.tolist()}).get("valid"):
            out.append(q)
    return out


def _probes(model, rng, n, probe_r, shell):
    """n probe centres outside `model` (lower bound of the distance > probe_r),
    as close to its surface as possible."""
    lo, hi = model.bounds()
    cand = rng.uniform(lo - shell, hi + shell, (60 * n, 3))
    keep = []
    for x in cand:
        lb, _ = rg.distance_bounds(rg.Region([rg.sphere(x, 0.0)]), model)
        if probe_r + 1e-3 < lb < probe_r + shell:
            keep.append((lb, x))
    keep.sort(key=lambda t: t[0])
    return [x for _, x in keep[:n]]


def check_L1(arm, rng, n_configs=6, n_probes=60, probe_r=0.004, shell=0.03):
    found, tested = [], 0
    try:
        for q in random_configs(arm, n_configs, rng):
            model = arm.geometry_batch([q])[0]
            P = _probes(model, rng, n_probes, probe_r, shell)
            if not P:
                continue
            tested += len(P)
            obj = {"id": f"{PROBE_NS}.probes", "frame_id": "panda_link0",
                   "pose": {"position": [0, 0, 0], "orientation": [0, 0, 0, 1]},
                   "shapes": [{"type": "sphere", "radius": probe_r,
                               "pose": {"position": x.tolist(), "orientation": [0, 0, 0, 1]}} for x in P]}
            r = arm._post("/scene/batch", {"namespace": PROBE_NS, "mode": "replace", "objects": [obj]})
            if r.get("_status", 200) >= 300:
                return _result("L1", "error", msg=f"could not place probes: {r}")
            c = arm._post("/plan/check_state", {"joints": q.tolist()})
            hits = [x for x in c.get("contacts", []) if PROBE_NS in (x["a"] + x["b"])]
            if hits:
                h = hits[0]
                found.append({"joints": np.round(q, 3).tolist(), "link": h["b"] if PROBE_NS in h["a"] else h["a"],
                              "point": np.round(h["point"], 4).tolist(), "depth_m": round(h["depth_m"], 4)})
    finally:
        arm._req("DELETE", f"/scene/namespaces/{PROBE_NS}")
    return _result("L1", not found, probes=tested, probe_radius_m=probe_r, violations=found[:5],
                   n_violating_configs=len(found))


def check_L7(arm, rng, n_configs=8, dq=1e-3):
    """Each joint alone: the farthest-moving model point per rad <= r_j."""
    L = np.asarray(arm.lipschitz, float)
    worst = np.zeros(7)
    for q in random_configs(arm, n_configs, rng):
        Q = [q] + [q + dq * np.eye(7)[j] for j in range(7)]
        G = arm.geometry_batch(Q)
        P0 = np.vstack([p.points for p in G[0].pieces])
        for j in range(7):
            Pj = np.vstack([p.points for p in G[j + 1].pieces])
            worst[j] = max(worst[j], float(np.max(np.linalg.norm(Pj - P0, axis=1))) / dq)
    ratio = worst / np.maximum(L, 1e-12)
    return _result("L7", bool(np.all(ratio <= 1 + 1e-3)), declared_m_per_rad=L.round(3).tolist(),
                   observed_m_per_rad=worst.round(3).tolist(), max_ratio=round(float(ratio.max()), 3))


def _wait(arm, pid, timeout=60, sample=None):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if sample is not None:
            sample.append(arm.joints())
        e = arm.execution()
        if e.get("plan_id") == pid and e["state"] in ("succeeded", "failed"):
            return e
        time.sleep(0.03)
    return {"state": "timeout"}


def _seg_dev(path, q):
    """inf-norm distance from q to the piecewise-linear joint path."""
    W, best = path.waypoints, math.inf
    for a, b in zip(W[:-1], W[1:]):
        d = b - a
        dd = float(d @ d)
        t = 0.0 if dd == 0 else float(np.clip((q - a) @ d / dd, 0, 1))
        best = min(best, float(np.max(np.abs(q - (a + t * d)))))
    return best


def check_L2_L4(arm, rng):
    out = []
    if not arm.contract.get("execute_enabled"):
        return [_result("L2", "not_tested", msg="execute disabled"), _result("L4", "not_tested", msg="execute disabled")]
    _idle(arm)
    q0 = arm.joints()
    # a small out-and-back path with a kink, validated by the arm
    for _ in range(20):
        mid = q0 + rng.uniform(-0.25, 0.25, 7) * [1, .5, 1, .5, 1, .5, 1]
        end = q0 + rng.uniform(-0.25, 0.25, 7) * [1, .5, 1, .5, 1, .5, 1]
        path = Path([q0, mid, end])
        r = arm._post("/plan/from_path", {"points": path.waypoints.tolist()})
        if r.get("valid"):
            break
    else:
        return [_result("L2", "error", msg="no valid test path"), _result("L4", "not_tested")]
    samples = []
    e = _wait(arm, arm._post(f"/plan/{r['plan_id']}/execute", {"velocity_scaling": 0.5})["plan_id"], sample=samples)
    dev = max(_seg_dev(path, q) for q in samples) if samples else math.inf
    tol = float(arm.contract["tracking_error_rad"])
    out.append(_result("L2", e["state"] == "succeeded" and dev <= tol, max_deviation_rad=round(dev, 5),
                       declared_tracking_error_rad=tol, samples=len(samples), execution=e["state"]))
    # L4: a plan that does not start where the arm is must be refused
    here = arm.joints()
    bad = Path([here + [0.1, 0, 0, 0, 0, 0, 0], here])
    r = arm._post("/plan/from_path", {"points": bad.waypoints.tolist()})
    refused_start = None
    if r.get("valid"):
        x = arm._post(f"/plan/{r['plan_id']}/execute", {})
        refused_start = x.get("_status") == 409
        if x.get("executing"):
            _wait(arm, r["plan_id"])
    x = arm._post("/plan/p-does-not-exist/execute", {})
    refused_unknown = x.get("_status") == 404
    out.append(_result("L4", bool(refused_start) and refused_unknown,
                       refuses_wrong_start=refused_start, refuses_unknown_plan=refused_unknown))
    # back to where we started
    r = arm._post("/plan/from_path", {"points": [arm.joints().tolist(), q0.tolist()]})
    if r.get("valid"):
        _wait(arm, arm._post(f"/plan/{r['plan_id']}/execute", {"velocity_scaling": 0.5}).get("plan_id"))
    return out


def _small_plan(arm, rng, scale=0.25, waypoints=3):
    q0 = arm.joints()
    for _ in range(20):
        pts = [q0] + [q0 + rng.uniform(-scale, scale, 7) * [1, .5, 1, .5, 1, .5, 1] for _ in range(waypoints - 1)]
        r = arm._post("/plan/from_path", {"points": [p.tolist() for p in pts]})
        if r.get("valid"):
            return Path(pts), r["plan_id"]
    return None, None


def _idle(arm, timeout=60):
    """Wait until no execution is running (test isolation)."""
    t0 = time.time()
    while time.time() - t0 < timeout and arm.execution().get("state") == "running":
        time.sleep(0.05)


def _go(arm, q, vs=0.5):
    r = arm._post("/plan/from_path", {"points": [arm.joints().tolist(), list(map(float, q))]})
    if r.get("valid"):
        _wait(arm, arm._post(f"/plan/{r['plan_id']}/execute", {"velocity_scaling": vs}).get("plan_id"))


def check_L5(url, rng):
    """While A holds the lease: B's motion requests and lease requests are
    refused, B's stop is not; A's motion works; after release B can lease."""
    a, b = HttpArm(url), HttpArm(url)
    if not a.contract.get("lease", {}).get("supported"):
        return _result("L5", "not_implemented")
    if not a.contract.get("execute_enabled"):
        return _result("L5", "not_tested", msg="execute disabled")
    ev = {}
    _idle(a)
    q0 = a.joints()
    try:
        a.acquire_lease(duration_s=30, watchdog_s=1.0, holder="conformance-A")
        path, pid = _small_plan(b, rng, scale=0.1, waypoints=2)
        xb = b._post(f"/plan/{pid}/execute", {})
        ev["other_execute_refused"] = xb.get("_status") == 409
        if xb.get("executing"):                      # wrongly let through: let it finish, go back
            _wait(a, pid)
            _go(a, q0)
            path, pid = _small_plan(a, rng, scale=0.1, waypoints=2)
        ev["other_lease_refused"] = b._post("/lease", {"duration_s": 5}).get("_status") == 409
        ev["other_stop_allowed"] = b._get("/control/stop").get("_status", 200) < 300
        x = a._post(f"/plan/{pid}/execute", {"velocity_scaling": 0.5})
        ev["holder_execute_ok"] = bool(x.get("executing"))
        if x.get("executing"):
            _wait(a, pid)
            _go(a, path.waypoints[0])
        a.release_lease()
        r = b._post("/lease", {"duration_s": 5})
        ev["lease_after_release"] = "token" in r
        if "token" in r:
            b.lease_token = r["token"]
            b.release_lease()
    finally:
        a.release_lease()
    return _result("L5", all(ev.values()), **ev)


def check_L6(url, rng, watchdog_s=0.5, stop_margin_s=0.6):
    """Stop heartbeating in the middle of a slow motion: the arm must stop
    by itself within watchdog_s (+ a stopping margin) and revoke the lease."""
    a = HttpArm(url)
    if not a.contract.get("lease", {}).get("supported"):
        return _result("L6", "not_implemented")
    if not a.contract.get("execute_enabled"):
        return _result("L6", "not_tested", msg="execute disabled")
    _idle(a)
    q0 = a.joints()
    try:
        a.acquire_lease(duration_s=30, watchdog_s=watchdog_s, holder="conformance-L6")
        path, pid = _small_plan(a, rng, scale=0.6, waypoints=3)
        if pid is None:
            return _result("L6", "error", msg="no valid test path")
        x = a._post(f"/plan/{pid}/execute", {"velocity_scaling": 0.05})
        if not x.get("executing"):
            return _result("L6", "error", msg=f"test motion not accepted: {x}")
        time.sleep(0.8)
        a.stop_heartbeat()
        t_last = time.time()
        prev, still_since, t_stop = a.joints(), None, None
        while time.time() - t_last < 10:
            time.sleep(0.03)
            q = a.joints()
            if np.max(np.abs(q - prev)) < 1e-5:
                still_since = still_since or time.time()
                if time.time() - still_since > 0.3:
                    t_stop = still_since
                    break
            else:
                still_since = None
            prev = q
        e = a.execution()
        reached_end = bool(np.max(np.abs(a.joints() - path.waypoints[-1])) < 1e-3)
        revoked = a._post(f"/lease/{a.lease_token}/heartbeat", {}).get("_status") == 404
        latency = None if t_stop is None else t_stop - t_last
        ok = (latency is not None and latency <= watchdog_s + stop_margin_s and not reached_end and revoked)
        return _result("L6", ok, stop_latency_s=None if latency is None else round(latency, 3),
                       watchdog_s=watchdog_s, reached_end=reached_end, lease_revoked=revoked,
                       execution=e.get("state"), error=e.get("error"))
    finally:
        a.lease_token = None
        _go(a, q0)


def run(url, fidelity="capsule", seed=0, move=True):
    rng = np.random.default_rng(seed)
    arm = HttpArm(url, fidelity=fidelity)
    arm.push_obstacles(rg.Region())
    res = [check_L1(arm, rng), check_L7(arm, rng)]
    if move:
        res += check_L2_L4(arm, rng)
    if move:
        res += [check_L5(url, rng), check_L6(url, rng)]
    return {"url": url, "fidelity": fidelity, "contract": arm.contract.get("contract_version"), "results": res}
