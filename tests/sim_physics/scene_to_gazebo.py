#!/usr/bin/env python3
"""Mirror the planning scene's world objects into Gazebo as static bodies,
so what clients push through the scene API (/scene/batch, e.g. pipeFit's bin
and tubes) also exists physically in the simulation.

    tests/sim_physics/sh.sh python3 tests/sim_physics/scene_to_gazebo.py [--watch] [--url URL]

- every NOT attached object of GET /scene/snapshot becomes one static Gazebo
  model 'scene__<id>' (box / cylinder / sphere / mesh shapes, poses kept);
- meshes are referenced from the server's file store (FRANKA_FILES_ROOT);
- --watch polls the scene version (1 s): changed objects are respawned,
  removed ones deleted. Objects attached to the robot are skipped.
Assumes the robot base (panda_link0) sits at the Gazebo world origin.
The lab's virtual walls/ceiling are legacy MoveIt objects, not in the
snapshot -- they stay virtual (planning only), which is intended.
"""
import argparse
import hashlib
import json
import os
import time
import urllib.request

import rospy
from gazebo_msgs.srv import DeleteModel, SpawnModel
from geometry_msgs.msg import Point, Pose, Quaternion

PREFIX = "scene__"


def get(url):
    with urllib.request.urlopen(url, timeout=10) as f:
        return json.load(f)


def _pose(p):
    x, y, z = p["position"]
    qx, qy, qz, qw = p["orientation"]
    # SDF poses are x y z roll pitch yaw
    import math
    sinr = 2 * (qw * qx + qy * qz)
    cosr = 1 - 2 * (qx * qx + qy * qy)
    sinp = max(-1.0, min(1.0, 2 * (qw * qy - qz * qx)))
    siny = 2 * (qw * qz + qx * qy)
    cosy = 1 - 2 * (qy * qy + qz * qz)
    return f"{x} {y} {z} {math.atan2(sinr, cosr)} {math.asin(sinp)} {math.atan2(siny, cosy)}"


def _geometry(s, files_root):
    t = s["type"]
    if t == "box":
        return "<box><size>{} {} {}</size></box>".format(*s["size"])
    if t == "sphere":
        return f"<sphere><radius>{s['radius']}</radius></sphere>"
    if t == "cylinder":
        return f"<cylinder><radius>{s['radius']}</radius><length>{s['length']}</length></cylinder>"
    if t == "mesh":
        path = os.path.join(files_root, s["file"])
        sc = s.get("scale", 1.0)
        sc = sc if isinstance(sc, list) else [sc] * 3
        return f"<mesh><uri>file://{path}</uri><scale>{sc[0]} {sc[1]} {sc[2]}</scale></mesh>"
    return None


def object_sdf(o, files_root):
    elems = []
    for i, s in enumerate(o["shapes"]):
        g = _geometry(s, files_root)
        if g is None:
            continue
        p = _pose(s["pose"])
        elems.append(f"<collision name='c{i}'><pose>{p}</pose><geometry>{g}</geometry>"
                     "<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>"
                     f"<visual name='v{i}'><pose>{p}</pose><geometry>{g}</geometry>"
                     "<material><ambient>0.3 0.5 0.8 1</ambient><diffuse>0.3 0.5 0.8 1</diffuse></material></visual>")
    name = PREFIX + o["id"].replace(".", "__")
    return name, (f"<?xml version='1.0'?><sdf version='1.6'><model name='{name}'><static>true</static>"
                  f"<link name='link'>{''.join(elems)}</link></model></sdf>")


class Mirror:
    def __init__(self, url, files_root):
        self.url, self.files_root = url.rstrip("/"), files_root
        rospy.wait_for_service("/gazebo/spawn_sdf_model", 10)
        self.spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
        self.delete = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)
        self.have = {}                           # model name -> content hash

    def sync(self):
        snap = get(self.url + "/scene/snapshot")
        want = {}
        for o in snap["objects"]:
            if o.get("attached_link") or o.get("frame_id") not in ("panda_link0", "world"):
                continue
            name, sdf = object_sdf(o, self.files_root)
            want[name] = (hashlib.sha256((sdf + json.dumps(o["pose"])).encode()).hexdigest(), sdf, o["pose"])
        changed = 0
        for name in [n for n in self.have if n not in want or self.have[n] != want[n][0]]:
            try:
                self.delete(name)
            except rospy.ServiceException:
                pass
            del self.have[name]
            changed += 1
        for name, (h, sdf, pose) in want.items():
            if name in self.have:
                continue
            p, q = pose["position"], pose["orientation"]
            r = self.spawn(name, sdf, "", Pose(Point(*p), Quaternion(*q)), "world")
            if r.success:
                self.have[name] = h
                changed += 1
            else:
                rospy.logwarn("could not spawn %s: %s", name, r.status_message)
        return snap["scene_version"], changed


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:5120")
    ap.add_argument("--files-root", default=os.environ.get("FRANKA_FILES_ROOT",
                                                           os.path.join(os.environ.get("SIM_DIR", "/tmp/franka_sim_phys"), "files")))
    ap.add_argument("--watch", action="store_true")
    a = ap.parse_args()
    rospy.init_node("scene_to_gazebo", anonymous=True)
    m = Mirror(a.url, a.files_root)
    # remove leftovers of an earlier run
    try:
        from gazebo_msgs.srv import GetWorldProperties
        names = rospy.ServiceProxy("/gazebo/get_world_properties", GetWorldProperties)().model_names
        for n in names:
            if n.startswith(PREFIX):
                m.delete(n)
    except Exception:
        pass
    last = None
    while True:
        v = get(a.url + "/scene/info")["scene_version"]
        if v != last:
            v, n = m.sync()
            print(f"scene v{v}: {len(m.have)} static bodies in Gazebo ({n} changed)", flush=True)
            last = v
        if not a.watch or rospy.is_shutdown():
            break
        time.sleep(1.0)


if __name__ == "__main__":
    main()
