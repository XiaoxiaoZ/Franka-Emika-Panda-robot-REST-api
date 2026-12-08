#!/usr/bin/env python3
"""Physics demo: pick up a box with the real FrankaServer HTTP API while
Gazebo simulates contact, friction and gravity.

    tests/sim_physics/sh.sh python3 tests/sim_physics/demo_grasp.py

1. spawn a static table and a 5 cm, 50 g box in Gazebo (gazebo_ros);
   the table is also pushed into the MoveIt planning scene (/scene/batch)
   so plans avoid it -- the box is not (the fingers must touch it);
2. via the API: home/open the gripper, move above the box, descend, grasp
   (franka_gripper/grasp with force), lift, hold, release;
3. read the box's true pose from Gazebo (/gazebo/get_model_state) at each
   step: it must rise with the hand, stay in the hand, and fall when released.
"""
import json
import math
import sys
import time
import urllib.error
import urllib.request

import numpy as np
import rospy
from gazebo_msgs.srv import DeleteModel, GetModelState, SpawnModel
from geometry_msgs.msg import Pose, Point, Quaternion

URL = "http://127.0.0.1:5120"
TABLE = {"size": (0.40, 0.40, 0.20), "pos": (0.55, 0.0, 0.10)}       # top at z = 0.20
BOX = {"size": 0.05, "mass": 0.05, "mu": 1.5}
BOX_POS = (0.55, 0.0, 0.20 + BOX["size"] / 2)                          # resting on the table
TCP_ABOVE_CENTER = 0.010    # custom fingers: foam centre 4 mm, tips 29 mm below the TCP
DOWN = [1.0, 0.0, 0.0, 0.0]  # TCP z axis pointing down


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


def box_sdf(name, size, mass=None, static=False, mu=1.0, color="0.8 0.3 0.1 1"):
    sx, sy, sz = size if isinstance(size, (tuple, list)) else (size,) * 3
    inertial = ""
    if mass:
        ixx, iyy, izz = (mass / 12 * (sy * sy + sz * sz), mass / 12 * (sx * sx + sz * sz), mass / 12 * (sx * sx + sy * sy))
        inertial = (f"<inertial><mass>{mass}</mass><inertia><ixx>{ixx}</ixx><iyy>{iyy}</iyy><izz>{izz}</izz>"
                    f"<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>")
    return f"""<?xml version='1.0'?>
<sdf version='1.6'><model name='{name}'><static>{'true' if static else 'false'}</static>
 <link name='link'>{inertial}
  <collision name='c'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
   <surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction>
    <contact><ode><kp>1e6</kp><kd>100</kd><max_vel>0.1</max_vel><min_depth>0.001</min_depth></ode></contact></surface>
  </collision>
  <visual name='v'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
   <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>
 </link></model></sdf>"""


def model_pos(name):
    s = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)(name, "world")
    return np.array([s.pose.position.x, s.pose.position.y, s.pose.position.z])


def tcp_pos():
    p = req("GET", "/state")[1]["position"]
    return np.array([p[k] for k in ("x", "y", "z")])


def ik(p, seed):
    st, r = req("POST", "/plan/ik", {"pose": {"frame_id": "panda_link0", "position": list(p), "orientation": DOWN},
                                     "seeds": [list(seed)], "n_solutions": 4})
    for s in r.get("solutions", []):
        if s["valid"]:
            return s["q"]
    raise RuntimeError(f"no IK for {p}: {r}")


def goto(q, velocity=0.2):
    st, r = req("POST", "/control/goto_joints", {"joints": list(q), "velocity": velocity})
    if st != 200:
        raise RuntimeError(f"goto_joints failed: {st} {r}")
    time.sleep(0.5)


def main():
    rospy.init_node("demo_grasp", anonymous=True)
    rospy.wait_for_service("/gazebo/spawn_sdf_model", 10)
    spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
    delete = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)
    for n in ("demo_table", "demo_box"):
        try:
            delete(n)
        except Exception:
            pass
    req("GET", "/control/home", timeout=120)
    spawn("demo_table", box_sdf("demo_table", TABLE["size"], static=True, mu=1.0, color="0.6 0.6 0.6 1"), "",
          Pose(Point(*TABLE["pos"]), Quaternion(0, 0, 0, 1)), "world")
    spawn("demo_box", box_sdf("demo_box", BOX["size"], mass=BOX["mass"], mu=BOX["mu"]), "",
          Pose(Point(*BOX_POS), Quaternion(0, 0, 0, 1)), "world")
    time.sleep(2.0)
    # the planner must know the table (not the box: the fingers will touch it)
    req("POST", "/scene/batch", {"namespace": "demo", "mode": "replace", "objects": [{
        "id": "demo.table", "frame_id": "panda_link0",
        "pose": {"position": list(TABLE["pos"]), "orientation": [0, 0, 0, 1]},
        "shapes": [{"type": "box", "size": list(TABLE["size"]), "pose": {"position": [0, 0, 0], "orientation": [0, 0, 0, 1]}}]}]})

    log = {}
    b0 = model_pos("demo_box")
    log["box_rest_z"] = round(float(b0[2]), 4)
    st, h = req("GET", "/control/gripper_homing", timeout=60)      # ends fully open
    log["gripper_open_width"] = round(h.get("gripper_width_m") or 0, 4)

    home_q = req("GET", "/joints")[1]["positions"]
    above = b0 + [0, 0, 0.12 + TCP_ABOVE_CENTER]
    at = b0 + [0, 0, TCP_ABOVE_CENTER]
    q_above = ik(above, home_q)
    q_at = ik(at, q_above)
    goto(q_above)
    goto(q_at, velocity=0.05)
    log["tcp_at_grasp"] = [round(v, 4) for v in tcp_pos()]

    st, g = req("GET", f"/control/gripper_grasp?width={BOX['size']}&eps_in=0.01&eps_out=0.01&force=40&speed=0.03",
                timeout=60)
    time.sleep(1.0)
    log["grasp"] = {"http": st, "outcome": g.get("outcome"), "width": req("GET", "/joints")[1].get("gripper_width_m")}

    goto(q_above, velocity=0.1)
    time.sleep(1.0)
    b1, t1 = model_pos("demo_box"), tcp_pos()
    log["lift"] = {"box_dz": round(float(b1[2] - b0[2]), 4), "tcp_z": round(float(t1[2]), 4),
                   "box_minus_tcp_z": round(float(b1[2] - t1[2]), 4)}
    time.sleep(3.0)
    b2 = model_pos("demo_box")
    log["hold_3s_slip_m"] = round(float(np.linalg.norm(b2 - b1)), 5)

    # move sideways while holding
    q_side = ik(above + [0, 0.15, 0], q_above)
    goto(q_side, velocity=0.2)
    time.sleep(1.0)
    b3, t3 = model_pos("demo_box"), tcp_pos()
    log["carry"] = {"box_dy": round(float(b3[1] - b0[1]), 4), "box_vs_tcp_xy_m": round(float(np.linalg.norm(b3[:2] - t3[:2])), 4)}

    # release: the box must fall
    req("GET", "/control/gripper_homing", timeout=60)
    time.sleep(2.0)
    b4 = model_pos("demo_box")
    log["release"] = {"box_z_after": round(float(b4[2]), 4), "fell_m": round(float(b3[2] - b4[2]), 4)}

    req("GET", "/control/home", timeout=120)
    req("DELETE", "/scene/namespaces/demo")
    ok = (log["lift"]["box_dz"] > 0.09 and log["hold_3s_slip_m"] < 0.005 and log["carry"]["box_dy"] > 0.12
          and log["release"]["fell_m"] > 0.05)
    log["verdict"] = "box followed the hand and fell when released" if ok else "CHECK"
    print(json.dumps(log, indent=1))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
