"""The arm side of the multi-arm cell contract (docs/cell_design.md section 5).

Geometry and planning (never move the robot):
    GET  /robot/contract                 declared constants: base frame, joints,
                                         Lipschitz bounds per fidelity, tracking
                                         error, model hash, execute enabled?
    GET  /robot/geometry/model?fidelity=capsule|mesh
                                         collision pieces per link, link frames (L1)
    POST /robot/geometry/poses           {joints:[[7]...]}
                                         link poses (panda_link0) per configuration
    POST /plan/from_path                 {points:[[7]...]} -> collision-checked plan_id
                                         that executes exactly these waypoints

Execution (moves the robot; ONLY when the server runs with
FRANKA_ALLOW_EXECUTE=1 -- intended for simulation; the operator-enable
safety rule S3 is still open, so the real robot keeps this off):
    POST /plan/<plan_id>/execute         {velocity_scaling?, start_tolerance_rad?}
    GET  /plan/execution                 {state: idle|running|succeeded|failed, ...}

Lease and watchdog (laws L5, L6) -- opt-in: without a lease nothing changes.
    POST   /lease                        {duration_s, watchdog_s, holder} -> {token, ...}
    POST   /lease/<token>/heartbeat      {duration_s?}  keeps the lease (and the watchdog) alive
    DELETE /lease/<token>
    GET    /lease                        who holds it, for how long (no token)
While a lease is held, every motion request (/control/* except /control/stop,
/plan/<id>/execute) must carry the header X-Lease-Token, else 409 leased.
/control/stop is always allowed. If the holder misses heartbeats for longer
than watchdog_s, or the lease runs out, the server stops any motion and
revokes the lease.
"""
import os
import threading
import time

import numpy as np

from flask import Blueprint, jsonify, request

import plan_api
from scene_core import SceneError

bp = Blueprint("cell_arm", __name__)
EXECUTE_ENABLED = os.environ.get("FRANKA_ALLOW_EXECUTE") == "1"
TRACKING_ERROR_RAD = float(os.environ.get("FRANKA_TRACKING_ERROR_RAD", "0.005"))
MAX_POSES = 2000

_geo = None
_robot = None
_lock = None
_exec = {"state": "idle", "plan_id": None, "error": None, "started": None, "finished": None}
_exec_lock = threading.Lock()

LEASE_MAX_S = 300.0
WATCHDOG_RANGE_S = (0.2, 5.0)
_lease = {"token": None, "holder": None, "expires": 0.0, "watchdog_s": None, "beat": 0.0}
_lease_lock = threading.Lock()
_watchdog_log = []                   # recent watchdog / expiry stops (for diagnosis)


def init(robot, geometry, motion_lock):
    global _geo, _robot, _lock
    _geo, _robot, _lock = geometry, robot, motion_lock
    threading.Thread(target=_watchdog_loop, daemon=True, name="lease-watchdog").start()


# ---- lease + watchdog ------------------------------------------------------------

def _active():
    return _lease["token"] is not None and time.time() < _lease["expires"]


def _is_motion(path):
    if path.startswith("/control/") and path != "/control/stop":
        return request.args.get("dry_run", "0") in ("0", "false", "")
    return path.startswith("/plan/") and path.endswith("/execute")


@bp.before_app_request
def _lease_gate():
    if not _is_motion(request.path):
        return None
    with _lease_lock:
        if _active() and request.headers.get("X-Lease-Token") != _lease["token"]:
            return jsonify({"error": "leased", "holder": _lease["holder"],
                            "expires_in_s": round(_lease["expires"] - time.time(), 2),
                            "msg": "another client holds the motion lease (send X-Lease-Token)"}), 409
    return None


def _stop_motion(reason):
    try:
        _robot.move_group.stop()
    except Exception:
        pass
    with _exec_lock:
        if _exec["state"] == "running":
            _exec["error"] = f"stopped: {reason}"
    _watchdog_log.append({"t": time.time(), "reason": reason})
    del _watchdog_log[:-20]


def _watchdog_loop():
    while True:
        time.sleep(0.02)
        reason = None
        with _lease_lock:
            if _lease["token"] is None:
                continue
            now = time.time()
            if now >= _lease["expires"]:
                reason = "lease expired"
            elif _lease["watchdog_s"] and now - _lease["beat"] > _lease["watchdog_s"]:
                reason = f"watchdog: no heartbeat for {now - _lease['beat']:.2f} s"
            if reason:
                _lease.update(token=None, holder=None, expires=0.0, watchdog_s=None)
        if reason:
            _stop_motion(reason)


@bp.route("/lease", methods=["GET"])
def lease_status():
    with _lease_lock:
        a = _active()
        return jsonify({"held": a, "holder": _lease["holder"] if a else None,
                        "expires_in_s": round(_lease["expires"] - time.time(), 2) if a else None,
                        "watchdog_s": _lease["watchdog_s"] if a else None,
                        "recent_stops": _watchdog_log[-5:]}), 200


@bp.route("/lease", methods=["POST"])
def lease_acquire():
    d = plan_api._body()
    try:
        dur = float(d.get("duration_s", 30))
        wd = d.get("watchdog_s")
        wd = None if wd is None else float(wd)
    except (TypeError, ValueError):
        raise SceneError(400, "bad_request", "duration_s / watchdog_s must be numbers")
    if not (0 < dur <= LEASE_MAX_S):
        raise SceneError(400, "bad_request", f"duration_s must be in (0, {LEASE_MAX_S}]")
    if wd is not None and not (WATCHDOG_RANGE_S[0] <= wd <= WATCHDOG_RANGE_S[1]):
        raise SceneError(400, "bad_request", f"watchdog_s must be in {list(WATCHDOG_RANGE_S)}")
    import secrets
    with _lease_lock:
        if _active():
            return jsonify({"error": "leased", "holder": _lease["holder"],
                            "expires_in_s": round(_lease["expires"] - time.time(), 2)}), 409
        now = time.time()
        _lease.update(token=secrets.token_hex(16), holder=str(d.get("holder", "?"))[:64],
                      expires=now + dur, watchdog_s=wd, beat=now)
        return jsonify({"token": _lease["token"], "expires_in_s": dur, "watchdog_s": wd}), 200


@bp.route("/lease/<token>/heartbeat", methods=["POST"])
def lease_heartbeat(token):
    d = plan_api._body()
    with _lease_lock:
        if not _active() or token != _lease["token"]:
            raise SceneError(404, "no_lease", "lease unknown, expired or revoked (watchdog)")
        now = time.time()
        _lease["beat"] = now
        if d.get("duration_s") is not None:
            _lease["expires"] = now + min(float(d["duration_s"]), LEASE_MAX_S)
        return jsonify({"expires_in_s": round(_lease["expires"] - now, 2)}), 200


@bp.route("/lease/<token>", methods=["DELETE"])
def lease_release(token):
    with _lease_lock:
        if token != _lease["token"]:
            raise SceneError(404, "no_lease", "not the current lease")
        _lease.update(token=None, holder=None, expires=0.0, watchdog_s=None)
    return jsonify({"released": True}), 200


@bp.errorhandler(SceneError)
def _on_error(e):
    return jsonify({"error": e.code, "msg": e.msg, **e.extra}), e.status


def _fidelity():
    f = request.args.get("fidelity", "capsule")
    if f not in ("capsule", "mesh"):
        raise SceneError(400, "bad_request", "fidelity must be capsule or mesh")
    return f


@bp.route("/robot/contract", methods=["GET"])
def contract():
    """Constants an integrator may rely on (law L7)."""
    cap, mesh = _geo.model("capsule"), _geo.model("mesh")
    return jsonify({
        "contract_version": "cell-arm/0.1",
        "base_frame": "panda_link0",
        "joint_names": plan_api.ARM_JOINTS,
        "fidelities": {"capsule": {"lipschitz_m_per_rad": cap["lipschitz_m_per_rad"]},
                       "mesh": {"lipschitz_m_per_rad": mesh["lipschitz_m_per_rad"]}},
        "lipschitz_norm": "|dx| <= sum_j r_j |dq_j|",
        "tracking_error_rad": TRACKING_ERROR_RAD,
        "model_hash": cap["model_hash"],
        "execute_enabled": EXECUTE_ENABLED,
        "lease": {"supported": True, "max_duration_s": LEASE_MAX_S, "watchdog_s_range": list(WATCHDOG_RANGE_S),
                  "header": "X-Lease-Token"},
    }), 200


@bp.route("/robot/geometry/model", methods=["GET"])
def geometry_model():
    """Sound collision pieces per link, in that link's frame: each piece is
    conv(points) ⊕ ball(radius). Includes attached objects."""
    m = _geo.model(_fidelity())
    return jsonify({"base_frame": "panda_link0", "fidelity": _fidelity(), **m}), 200


@bp.route("/robot/geometry/poses", methods=["POST"])
def geometry_poses():
    """Link poses (4x4 row-major, relative to panda_link0) for each
    configuration; links = those of the geometry model."""
    d = plan_api._body()
    js = d.get("joints")
    if not isinstance(js, list) or not js or len(js) > MAX_POSES:
        raise SceneError(400, "bad_request", f"joints must be a list of 1..{MAX_POSES} configurations")
    Q = [plan_api._joints7(q, f"joints[{i}]") for i, q in enumerate(js)]
    poses = _geo.fk(Q)          # independent of the gripper width (fingers folded over their travel)
    links = sorted(poses)
    return jsonify({"model_hash": _geo.model("capsule")["model_hash"], "links": links,
                    "poses": [[poses[l][i].reshape(-1).round(9).tolist() for l in links] for i in range(len(Q))]}), 200


@bp.route("/plan/from_path", methods=["POST"])
def from_path():
    """Collision-check a joint path (densified to max_step_rad, default
    0.01) against this arm's scene and, if valid, remember it as a plan
    that executes exactly these waypoints. Never moves the robot."""
    d = plan_api._body()
    plan_api._check_scene_version(d)
    raw = d.get("points")
    if not isinstance(raw, list) or not raw or len(raw) > 5000:
        raise SceneError(400, "bad_request", "points must be a list of 1..5000 [7] lists", path="points")
    pts = [plan_api._joints7(q, f"points[{i}]") for i, q in enumerate(raw)]
    max_step = float(d.get("max_step_rad", 0.01))
    st = plan_api._state(pts[0], plan_api._width(d))
    valid, k, contacts, checked = plan_api._interp_check(pts, st, max_step)
    out = {"valid": valid, "first_invalid_index": k, "contacts": contacts, "states_checked": checked}
    if valid:
        out["plan_id"] = plan_api._remember_plan({"trajectory": {"points": [{"q": q} for q in pts]},
                                                  "planner": "given_path"}, pts[0])
    return jsonify(out), 200


def _trajectory(points, vs, acc):
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    import rospy
    pts = [points[0]] + [q for a, q in zip(points, points[1:]) if np.max(np.abs(np.subtract(q, a))) > 1e-6]
    if len(pts) < 2:
        return None
    rt = RobotTrajectory()
    rt.joint_trajectory.joint_names = list(plan_api.ARM_JOINTS)
    for i, q in enumerate(pts):
        p = JointTrajectoryPoint(positions=list(q))
        p.time_from_start = rospy.Duration(0.1 * i)
        rt.joint_trajectory.points.append(p)
    mg = _robot.move_group
    return mg.retime_trajectory(_robot.robot.get_current_state(), rt,
                                velocity_scaling_factor=vs, acceleration_scaling_factor=acc)


@bp.route("/plan/<plan_id>/execute", methods=["POST"])
def execute(plan_id):
    """Execute a remembered plan exactly (law L4): refused unless enabled,
    unknown/expired plan, start != current joints, or another motion runs.
    Returns at once; poll GET /plan/execution."""
    if not EXECUTE_ENABLED:
        raise SceneError(403, "execute_disabled", "start the server with FRANKA_ALLOW_EXECUTE=1 (simulation only)")
    d = plan_api._body()
    with plan_api._plans_lock:
        rec = plan_api._plans.get(plan_id)
    if rec is None or rec[0] < time.time():
        raise SceneError(404, "unknown_plan", "plan_id unknown or expired")
    rec = rec[1]
    if d.get("expect_scene_version") is not None and d["expect_scene_version"] != rec["scene_version"]:
        raise SceneError(409, "version_conflict", "scene changed since the plan was made")
    tol = float(d.get("start_tolerance_rad", 0.01))
    now = plan_api._arm_of(plan_api._state())
    dev = float(np.max(np.abs(np.subtract(now, rec["points"][0]))))
    if dev > tol:
        raise SceneError(409, "start_mismatch", f"arm is {dev:.4f} rad from the plan start", deviation_rad=dev)
    vs = float(d.get("velocity_scaling", 0.3))
    acc = float(d.get("acceleration_scaling", 0.3))
    if not (0 < vs <= 1 and 0 < acc <= 1):
        raise SceneError(400, "bad_request", "scaling factors must be in (0, 1]")
    if not _lock.acquire(blocking=False):
        raise SceneError(409, "busy", "another motion is running")
    with _exec_lock:
        _exec.update(state="running", plan_id=plan_id, error=None, started=time.time(), finished=None)

    def run():
        ok, err = False, None
        try:
            traj = _trajectory(rec["points"], vs, acc)
            ok = True if traj is None else bool(_robot.move_group.execute(traj, wait=True))
            if not ok:
                with _exec_lock:
                    err = _exec.get("error") or "execution failed"
        except Exception as e:                       # report, never crash the server
            err = f"{type(e).__name__}: {e}"
        finally:
            _lock.release()
            with _exec_lock:
                _exec.update(state="succeeded" if ok else "failed", error=err, finished=time.time())

    threading.Thread(target=run, daemon=True, name=f"execute-{plan_id}").start()
    return jsonify({"executing": True, "plan_id": plan_id}), 202


@bp.route("/plan/execution", methods=["GET"])
def execution():
    with _exec_lock:
        return jsonify(dict(_exec)), 200
