#!/usr/bin/env python3
"""Smoke test of the FrankaServer API against the physics simulation
(Gazebo + franka_gazebo + MoveIt), API on 127.0.0.1:5120.

    python3 tests/sim_physics/check_endpoints.py [URL]

Moves the simulated arm and gripper. Prints one line per endpoint with the
measured numbers (tracking error under physics, gripper widths, F_ext)."""
import json
import sys
import time
import urllib.error
import urllib.request

import numpy as np

URL = sys.argv[1] if len(sys.argv) > 1 else "http://127.0.0.1:5120"


def req(method, path, body=None, timeout=120):
    data = None if body is None else json.dumps(body).encode()
    r = urllib.request.Request(URL + path, data=data, method=method, headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(r, timeout=timeout) as f:
            return f.status, json.load(f)
    except urllib.error.HTTPError as e:
        try:
            return e.code, json.load(e)
        except Exception:
            return e.code, {}


def get(path, **kw):
    return req("GET", path, **kw)


def joints():
    return np.array(get("/joints")[1]["positions"])


def width():
    return get("/joints")[1].get("gripper_width_m")


results = []


def report(name, ok, **info):
    results.append((name, ok))
    print(f"{'OK  ' if ok else 'FAIL'} {name:28s} {json.dumps(info)[:220]}")


st, j = get("/joints")
report("/joints", st == 200, positions=[round(x, 3) for x in j.get("positions", [])], width=j.get("gripper_width_m"))
st, s = get("/state")
report("/state", st == 200, keys=sorted(s)[:8] if isinstance(s, dict) else s)

# plan only
target = [0.3, -0.5, 0.2, -2.2, 0.1, 1.8, 0.6]
st, d = req("POST", "/plan/dry_run", {"target": {"type": "joints", "joints": target}})
report("/plan/dry_run", st == 200 and d.get("success"), planner=d.get("planner"), duration_s=d.get("duration_s"),
       trajectory_valid=d.get("trajectory_valid"))

# real motion under physics
t0 = time.time()
st, g = req("POST", "/control/goto_joints", {"joints": target, "velocity": 0.3})
dt = time.time() - t0
time.sleep(1.0)
err = float(np.max(np.abs(joints() - target)))
report("/control/goto_joints", st == 200 and err < 0.02, http=st, status=g.get("status") or g.get("error"),
       wall_s=round(dt, 1), final_max_err_rad=round(err, 4))

# hold still under gravity: drift over 3 s
q1 = joints()
time.sleep(3.0)
drift = float(np.max(np.abs(joints() - q1)))
report("hold under gravity (3 s)", drift < 0.005, drift_rad=round(drift, 5))

# gripper
st, h = get("/control/gripper_homing", timeout=60)
report("/control/gripper_homing", st == 200 and h.get("success"), width=h.get("gripper_width_m"), msg=h.get("error_msg"))
st, o = get("/control/gripper_open", timeout=60)
time.sleep(1.0)
w_open = width()
# gripper_open/close go through MoveIt's hand group to 0.032 / 0.010 m PER FINGER
# (franka.py caps open at 0.032): total 0.064 / 0.020 m, same as on the real robot
report("/control/gripper_open", st == 200 and w_open and abs(w_open - 0.064) < 0.003, http=st, width=w_open)
st, c = get("/control/gripper_close", timeout=60)
time.sleep(1.0)
w_close = width()
report("/control/gripper_close", st == 200 and w_close is not None and abs(w_close - 0.020) < 0.003, http=st,
       width=w_close)
get("/control/gripper_open", timeout=60)
st, gr = get("/control/gripper_grasp", timeout=60)
time.sleep(1.0)
report("/control/gripper_grasp (empty)", st in (200, 500), http=st, width=width(), resp=str(gr)[:100])

# forces
st, f = get("/force")
report("/force", st == 200, resp=str(f)[:200])

# back home
st, hm = get("/control/home", timeout=120)
report("/control/home", st == 200, http=st, resp=str(hm)[:100])

print(f"\n{sum(ok for _, ok in results)}/{len(results)} OK")
