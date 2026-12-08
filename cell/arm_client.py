"""HTTP client for one arm that implements the cell contract
(python/cell_arm_api.py on the arm side; docs/cell_design.md section 5).

Everything the coordinator needs from an arm, built only from that API:

    HttpArm.sweeper(mount, ...)  sound Sweeper from GET /robot/contract,
                                 GET /robot/geometry/model, POST /robot/geometry/poses
    HttpArm.planner(mount)       black-box planner: pushes the obstacles into the
                                 arm's own scene (namespace cell.others), asks
                                 /plan/dry_run, returns the joint path
    HttpArm.start(path)          /plan/from_path + /plan/<id>/execute
    HttpArm.execution()          GET /plan/execution
    HttpArm.joints()             GET /joints
"""
import hashlib
import json
import math
import threading
import time
import urllib.error
import urllib.request

import numpy as np

from . import region as rg
from .frames import Mount
from .sweep import Path, Sweeper

OBSTACLE_NS = "cell.others"


class ArmError(Exception):
    pass


class HttpArm:
    def __init__(self, url, fidelity="capsule", timeout=60):
        self.url, self.fidelity, self.timeout = url.rstrip("/"), fidelity, timeout
        self.lease_token, self.lease_lost, self._hb_stop = None, None, None
        # The arm's own scene holds ONE obstacle view at a time. "push a view,
        # then plan / check / execute against it" must not interleave with
        # another thread doing the same with a different view (background
        # planning vs. starting a motion): one lock per arm.
        self.scene_lock = threading.RLock()
        self.contract = self._get("/robot/contract")
        self._load_model()
        self._last_obstacles = None
        self.stats = {"plans": 0, "plan_ok": 0, "pushes": 0, "pose_calls": 0}

    # ---- transport
    def _req(self, method, path, body=None):
        data = None if body is None else json.dumps(body).encode()
        headers = {"Content-Type": "application/json"}
        if self.lease_token:
            headers["X-Lease-Token"] = self.lease_token
        req = urllib.request.Request(self.url + path, data=data, method=method, headers=headers)
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                return json.load(r)
        except urllib.error.HTTPError as e:
            try:
                return {"_status": e.code, **json.load(e)}
            except Exception:
                raise ArmError(f"{method} {path}: HTTP {e.code}")

    def _get(self, path):
        return self._req("GET", path)

    def _post(self, path, body):
        return self._req("POST", path, body)

    # ---- lease + watchdog (laws L5, L6)
    def acquire_lease(self, duration_s=60.0, watchdog_s=0.5, holder="cell"):
        """Hold the arm's motion lease; a background thread heartbeats every
        watchdog_s/4. If this process stalls or dies, the arm stops itself."""
        r = self._post("/lease", {"duration_s": duration_s, "watchdog_s": watchdog_s, "holder": holder})
        if "token" not in r:
            raise ArmError(f"lease refused: {r}")
        self.lease_token, self.lease_lost = r["token"], None
        stop = self._hb_stop = threading.Event()

        def beat():
            while not stop.wait(watchdog_s / 4):
                h = self._post(f"/lease/{self.lease_token}/heartbeat", {"duration_s": duration_s})
                if h.get("_status", 200) >= 300:
                    self.lease_lost = h
                    return
        threading.Thread(target=beat, daemon=True, name=f"lease-{self.url}").start()
        return r

    def stop_heartbeat(self):
        """Stop heartbeating but keep the token (tests the watchdog)."""
        if self._hb_stop:
            self._hb_stop.set()

    def release_lease(self):
        self.stop_heartbeat()
        if self.lease_token:
            self._req("DELETE", f"/lease/{self.lease_token}")
        self.lease_token = None

    # ---- geometry
    def _load_model(self):
        m = self._get(f"/robot/geometry/model?fidelity={self.fidelity}")
        self.model_hash = m["model_hash"]
        self.lipschitz = m["lipschitz_m_per_rad"]
        self.links = {l: [(np.array(p["points"], float), float(p["radius"]), p["kind"]) for p in ps]
                      for l, ps in m["links"].items()}

    def reload_model(self):
        """After an attach/detach the arm's geometry (and its hash) changed."""
        self._load_model()
        return self.model_hash

    def geometry_batch(self, Q):
        out = []
        Q = [list(map(float, q)) for q in Q]
        for i in range(0, len(Q), 1000):
            r = self._post("/robot/geometry/poses", {"joints": Q[i:i + 1000]})
            self.stats["pose_calls"] += 1
            if r.get("model_hash") != self.model_hash:
                raise ArmError("geometry model changed (attach/detach?) -- tethers must be re-swept")
            links = r["links"]
            for P in r["poses"]:
                pieces = []
                for l, T in zip(links, P):
                    T = np.array(T).reshape(4, 4)
                    for pts, rad, kind in self.links.get(l, ()):
                        pieces.append(rg.Piece(pts @ T[:3, :3].T + T[:3, 3], rad,
                                               "capsule" if kind == "capsule" else
                                               "sphere" if len(pts) == 1 else "mesh"))
                out.append(rg.Region(pieces))
        return out

    def sweeper(self, mount, max_inflation=0.02, mount_error_m=0.0):
        L = np.asarray(self.lipschitz, float)
        eps = float(L.sum() * self.contract["tracking_error_rad"])   # joint error -> metres
        return Sweeper(geometry_batch=self.geometry_batch, lipschitz=L, tracking_eps=eps,
                       mount=mount, mount_error_m=mount_error_m, max_inflation=max_inflation)

    # ---- planning (black box)
    def push_obstacles(self, region_in_base, voxel=0.02):
        """Sound box cover of a region, as objects of <= 1000 boxes each in
        the arm's own scene (namespace cell.others)."""
        boxes = voxel_boxes(region_in_base, voxel)
        key = hashlib.sha256(json.dumps(boxes).encode()).hexdigest()
        if key == self._last_obstacles:
            return
        if boxes:
            objs = [{"id": f"{OBSTACLE_NS}.occupied{i // 1000}", "frame_id": "panda_link0",
                     "pose": {"position": [0, 0, 0], "orientation": [0, 0, 0, 1]},
                     "shapes": [{"type": "box", "size": list(sz),
                                 "pose": {"position": list(c), "orientation": [0, 0, 0, 1]}}
                                for c, sz in boxes[i:i + 1000]]}
                    for i in range(0, len(boxes), 1000)]
            r = self._post("/scene/batch", {"namespace": OBSTACLE_NS, "mode": "replace", "objects": objs})
        else:
            r = self._req("DELETE", f"/scene/namespaces/{OBSTACLE_NS}")
            if r.get("_status") == 400:            # namespace already empty
                r = {}
        if r.get("_status", 200) >= 300:
            raise ArmError(f"obstacle push failed: {r}")
        self._last_obstacles = key
        self.stats["pushes"] += 1

    def show_obstacles(self, region_cell, mount):
        """Make the arm's own scene contain (a cover of) `region_cell`.
        `mount`: the cell's current belief of this arm's placement (a Mount,
        an (R, t) or a callable returning either)."""
        m = Mount.of(mount() if callable(mount) else mount)
        self.push_obstacles(region_cell.transformed(*m.inverse_nominal()))   # cell frame -> arm base

    def planner(self, mount, planning_time=3.0):
        def plan(q0, q1, obstacles):
            with self.scene_lock:
                return _plan(q0, q1, obstacles)

        def _plan(q0, q1, obstacles):
            self.show_obstacles(obstacles, mount)
            self.stats["plans"] += 1
            r = self._post("/plan/dry_run", {
                "target": {"type": "joints", "joints": list(map(float, q1))},
                "start": {"joints": list(map(float, q0))}, "planner": "RRTConnect",
                "allowed_planning_time_s": planning_time, "attempts": 2})
            wbr = r.get("would_be_rejected") or {}
            if not r.get("success") or not r.get("trajectory_valid", False) or any(wbr.values()):
                return None
            pts = np.array([p["q"] for p in r["trajectory"]["points"]], float)
            if np.max(np.abs(pts[0] - q0)) > 1e-3 or np.max(np.abs(pts[-1] - q1)) > 1e-3:
                return None
            pts[0], pts[-1] = q0, q1                 # exact ends (within planner tolerance)
            self.stats["plan_ok"] += 1
            return Path(pts)
        return plan

    def path_checker(self, mount):
        """path_ok for the cell: the arm checks a joint path against its own
        scene (self-collision, its private walls/limits), shown the others."""
        def ok(path, obstacles):
            with self.scene_lock:
                return _ok(path, obstacles)

        def _ok(path, obstacles):
            self.show_obstacles(obstacles, mount)
            # Joint limits need no check: both ends come from the arm's own plans
            # and a box of limits is convex, so the straight line stays inside.
            r = self._post("/plan/check_trajectory", {"points": path.waypoints.tolist(), "max_step_rad": 0.02})
            return bool(r.get("valid"))
        return ok

    # ---- execution
    def start(self, path, velocity_scaling=0.5):
        r = self._post("/plan/from_path", {"points": path.waypoints.tolist()})
        if not r.get("valid"):
            raise ArmError(f"arm refused the path: {r.get('contacts') or r}")
        e = self._post(f"/plan/{r['plan_id']}/execute", {"velocity_scaling": velocity_scaling,
                                                         "acceleration_scaling": velocity_scaling})
        if not e.get("executing"):
            raise ArmError(f"execute refused: {e}")
        return r["plan_id"]

    def start_in_view(self, path, obstacles_cell, mount, velocity_scaling=0.5):
        """Show the arm what the others hold now, then let it check and start
        the path -- atomically with respect to background planning."""
        with self.scene_lock:
            self.show_obstacles(obstacles_cell, mount)
            return self.start(path, velocity_scaling=velocity_scaling)

    def execution(self):
        return self._get("/plan/execution")

    def joints(self):
        return np.array(self._get("/joints")["positions"], float)


def voxel_boxes(region, voxel):
    """Cover a region with axis-aligned boxes ((center), (size)) on a grid.
    Sound (see piece_voxels); the cover extends at most voxel*sqrt(3) beyond
    the region -- keep that below the cell's delta, or the cover can reach
    the planning arm itself. Voxels are merged into runs along x, runs into
    rectangles along y (vectorised)."""
    k = rg.region_voxels(region, voxel)
    if k.size == 0:
        return []
    # runs along x: consecutive keys differ by 1 within one (y, z) row
    start = np.r_[True, np.diff(k) != 1]
    sid = np.cumsum(start) - 1
    first = rg.unkey(k[start])
    length = np.bincount(sid)
    x0, y, z = first[:, 0], first[:, 1], first[:, 2]
    # rectangles: runs with equal (z, x0, length) and consecutive y
    order = np.lexsort((y, length, x0, z))
    x0, y, z, length = x0[order], y[order], z[order], length[order]
    same = np.r_[False, (z[1:] == z[:-1]) & (x0[1:] == x0[:-1]) & (length[1:] == length[:-1]) & (y[1:] == y[:-1] + 1)]
    rid = np.cumsum(~same) - 1
    y0 = y[~same]
    ny = np.bincount(rid)
    x0, z, length = x0[~same], z[~same], length[~same]
    c = np.stack([(x0 + length / 2) * voxel, (y0 + ny / 2) * voxel, (z + 0.5) * voxel], 1)
    sz = np.stack([length * voxel, ny * voxel, np.full(len(z), voxel)], 1)
    return [(tuple(np.round(a, 6)), tuple(np.round(b, 6))) for a, b in zip(c.tolist(), sz.tolist())]
