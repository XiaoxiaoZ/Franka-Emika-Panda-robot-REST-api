#!/usr/bin/env python3
"""Check scene_to_gazebo.py physically: a scene-API box must stop a falling
probe in Gazebo, and deleting the namespace must remove the body.

    tests/sim_physics/sh.sh python3 tests/sim_physics/check_scene_mirror.py
"""
import json
import subprocess
import sys
import time
import urllib.request

import rospy
from gazebo_msgs.srv import DeleteModel, GetModelState, GetWorldProperties, SpawnModel
from geometry_msgs.msg import Point, Pose, Quaternion

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from demo_grasp import box_sdf  # noqa: E402

URL = "http://127.0.0.1:5120"
HERE = __file__.rsplit("/", 1)[0]


def call(method, path, body=None):
    r = urllib.request.Request(URL + path, method=method, data=None if body is None else json.dumps(body).encode(),
                               headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(r, timeout=30) as f:
        return json.load(f)


def models():
    return rospy.ServiceProxy("/gazebo/get_world_properties", GetWorldProperties)().model_names


rospy.init_node("check_scene_mirror", anonymous=True)
watch = subprocess.Popen([sys.executable, f"{HERE}/scene_to_gazebo.py", "--watch"], stdout=subprocess.PIPE, text=True)
try:
    top = 0.10 + 0.025
    call("POST", "/scene/batch", {"namespace": "mirror", "mode": "replace", "objects": [{
        "id": "mirror.slab", "frame_id": "panda_link0",
        "pose": {"position": [0.5, -0.35, 0.10], "orientation": [0, 0, 0, 1]},
        "shapes": [{"type": "box", "size": [0.2, 0.2, 0.05], "pose": {"position": [0, 0, 0], "orientation": [0, 0, 0, 1]}}]}]})
    t0 = time.time()
    while "scene__mirror__slab" not in models() and time.time() - t0 < 10:
        time.sleep(0.2)
    appear = time.time() - t0
    spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
    spawn("probe", box_sdf("probe", 0.03, mass=0.05), "", Pose(Point(0.5, -0.35, 0.40), Quaternion(0, 0, 0, 1)), "world")
    time.sleep(2.5)
    z = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)("probe", "world").pose.position.z
    rest_ok = abs(z - (top + 0.015)) < 0.005
    call("DELETE", "/scene/namespaces/mirror")
    t1 = time.time()
    while "scene__mirror__slab" in models() and time.time() - t1 < 10:
        time.sleep(0.2)
    gone = "scene__mirror__slab" not in models()
    time.sleep(1.5)
    z2 = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)("probe", "world").pose.position.z
    rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)("probe")
    out = {"body_appeared_s": round(appear, 2), "probe_rest_z": round(z, 4), "expected_z": round(top + 0.015, 4),
           "rests_on_mirrored_box": rest_ok, "removed_with_namespace": gone,
           "probe_z_after_removal": round(z2, 4), "probe_fell_to_floor": z2 < 0.03}
    print(json.dumps(out, indent=1))
    sys.exit(0 if rest_ok and gone and z2 < 0.03 else 1)
finally:
    watch.terminate()
