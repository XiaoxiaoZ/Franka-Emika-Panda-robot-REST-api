#!/usr/bin/env python3
"""FrankaServer control panel: start / stop / watch the robot stack.

A small web app that stays up while the robot stack and the API server come
and go. It starts each process in its own session (process group), stops it
by signalling the whole group (SIGINT, then SIGTERM, then SIGKILL) and checks
that its ports are really free afterwards; it shows who holds a port and can
free it; it tails every log; and it gathers the everyday tools (the /ui page,
camera, joints, RViz, error recovery, STOP) on one page.

Run it with sudo (the robot stack runs as root):   sudo tools/panel/start_panel.sh
then open http://<this host>:5050

Environment (all optional):
  FRANKA_PANEL_HOST / FRANKA_PANEL_PORT     where the panel listens (0.0.0.0:5050)
  FRANKA_ROBOT_IP                           robot for franka_control (192.168.1.100)
  FRANKA_PANEL_MASTER_PORT                  ROS master port the stack uses (11311)
  FRANKA_RESTFUL_HOST / FRANKA_RESTFUL_PORT the API server (172.26.0.212:5000), passed on
  FRANKA_PANEL_MODE                         real | sim at start (real)
  FRANKA_PANEL_DISPLAY                      X display for RViz (:0)
"""
import json
import os
import re
import signal
import subprocess
import threading
import time
import urllib.request
import xmlrpc.client
from collections import deque

from flask import Flask, Response, jsonify, request, send_file

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
LOGS = os.path.join(HERE, "logs")
os.makedirs(LOGS, exist_ok=True)

HOST = os.environ.get("FRANKA_PANEL_HOST", "0.0.0.0")
PORT = int(os.environ.get("FRANKA_PANEL_PORT", "5050"))
ROBOT_IP = os.environ.get("FRANKA_ROBOT_IP", "192.168.1.100")
MASTER_PORT = int(os.environ.get("FRANKA_PANEL_MASTER_PORT", "11311"))
SERVER_HOST = os.environ.get("FRANKA_RESTFUL_HOST", "172.26.0.212")
SERVER_PORT = int(os.environ.get("FRANKA_RESTFUL_PORT", "5000"))
DISPLAY = os.environ.get("FRANKA_PANEL_DISPLAY", ":0")
DESKTOP_USER = os.environ.get("SUDO_USER") or os.environ.get("USER") or "franka"
CATKIN = os.environ.get("FRANKA_CATKIN_WS", os.path.expanduser(f"~{DESKTOP_USER}/catkin_ws"))
IS_ROOT = os.geteuid() == 0

state = {"mode": os.environ.get("FRANKA_PANEL_MODE", "real")}
events = deque(maxlen=200)             # what the panel did, newest last
action_lock = threading.Lock()         # one start/stop sequence at a time
busy = {"what": None}


def note(msg):
    events.append({"t": time.strftime("%H:%M:%S"), "msg": msg})


def ros_env():
    env = dict(os.environ)
    env["ROS_MASTER_URI"] = f"http://localhost:{MASTER_PORT}"
    env["PYTHONUNBUFFERED"] = "1"
    return env


def bash_ros(cmd):
    """Run `cmd` in bash with ROS and the catkin workspace sourced."""
    return ["bash", "-c", f"source /opt/ros/noetic/setup.bash && source {CATKIN}/devel/setup.bash && exec {cmd}"]


# ---- managed processes --------------------------------------------------------------

class Proc:
    """A process the panel starts in its own session, so the whole tree can be
    signalled at once and nothing is left holding a port."""

    def __init__(self, name, label, ports=()):
        self.name, self.label, self.ports = name, label, tuple(ports)
        self.p = None
        self.started = None
        self.last_exit = None
        self.lock = threading.Lock()

    def command(self):
        raise NotImplementedError

    def log_path(self):
        return os.path.join(LOGS, f"{self.name}.log")

    def running(self):
        return self.p is not None and self.p.poll() is None

    def start(self):
        with self.lock:
            if self.running():
                return False
            for port in self.ports:                       # a second instance could not bind anyway
                owners = port_owners(port)
                if owners:
                    note(f"{self.label}: not started -- port {port} is held by PID {', '.join(map(str, owners))}"
                         f" (stop it or free the port first)")
                    return False
            log = self.log_path()
            if os.path.exists(log):
                os.replace(log, log + ".prev")
            cmd, env, cwd = self.command()
            f = open(log, "ab", buffering=0)
            f.write(f"### {time.strftime('%F %T')} $ {' '.join(cmd)}\n".encode())
            self.p = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                      env=env, cwd=cwd, start_new_session=True, preexec_fn=_default_signals)
            self.started = time.time()
            note(f"{self.label}: started (pid {self.p.pid})")
            return True

    def stop(self, timeout_int=15, timeout_term=5):
        """SIGINT the group, then SIGTERM, then SIGKILL; external processes on
        this component's ports are stopped the same way."""
        with self.lock:
            groups = set()
            if self.running():
                groups.add(os.getpgid(self.p.pid))
            for pid in self.external_pids():
                try:
                    groups.add(os.getpgid(pid))
                except ProcessLookupError:
                    pass
            groups.discard(os.getpgrp())                 # never ourselves
            if not groups:
                return "not running"
            how = stop_groups(groups, timeout_int, timeout_term)
            if self.p is not None:
                try:
                    self.p.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    pass
                self.last_exit = self.p.returncode
            self.p = None
            for port in self.ports:
                wait_port_free(port, 5)
            note(f"{self.label}: stopped ({how})")
            return how

    def external_pids(self):
        """Processes of this component NOT started by the panel (e.g. from a terminal)."""
        mine = set(descendants(self.p.pid)) | {self.p.pid} if self.running() else set()
        pids = set()
        for port in self.ports:
            pids |= set(port_owners(port))
        return sorted(pids - mine)

    def status(self):
        ext = self.external_pids()
        st = "running" if self.running() else ("external" if ext else "stopped")
        return {"label": self.label, "state": st, "pid": self.p.pid if self.running() else None,
                "external_pids": ext, "uptime_s": round(time.time() - self.started) if self.running() else None,
                "last_exit": self.last_exit, "ports": list(self.ports)}


class RobotStack(Proc):
    def command(self):
        p = "" if MASTER_PORT == 11311 else f" -p {MASTER_PORT}"
        if state["mode"] == "sim":
            cmd = f"roslaunch{p} panda_moveit_config demo.launch use_rviz:=false"
        else:
            cmd = f"roslaunch{p} panda_moveit_config franka_control.launch robot_ip:={ROBOT_IP}"
        return bash_ros(cmd), ros_env(), REPO


class Server(Proc):
    def command(self):
        env = ros_env()
        env["FRANKA_RESTFUL_HOST"], env["FRANKA_RESTFUL_PORT"] = SERVER_HOST, str(SERVER_PORT)
        return bash_ros("python3 restful.py"), env, os.path.join(REPO, "python")


class Rviz(Proc):
    """RViz on this computer's screen, as the desktop user (not root)."""

    def command(self):
        env = ros_env()
        env["DISPLAY"] = DISPLAY
        xauth = find_xauthority()
        if xauth:
            env["XAUTHORITY"] = xauth
        inner = bash_ros("rviz -d $(rospack find panda_moveit_config)/launch/moveit.rviz")
        if IS_ROOT and DESKTOP_USER != "root":
            keep = ["DISPLAY", "XAUTHORITY", "ROS_MASTER_URI", "PYTHONUNBUFFERED"]
            inner = ["runuser", "-u", DESKTOP_USER, "--", "env"] + [f"{k}={env[k]}" for k in keep if k in env] + inner
        return inner, env, REPO

    def external_pids(self):
        return []


def _default_signals():
    """In the child: SIGINT/SIGTERM back to their defaults. A process started
    from a background job inherits 'SIGINT ignored' (bash does that for
    asynchronous commands) -- then Ctrl-C / SIGINT cannot stop it, which is
    one way a server 'cannot be closed'."""
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    signal.signal(signal.SIGTERM, signal.SIG_DFL)


def find_xauthority():
    uid = None
    try:
        import pwd
        uid = pwd.getpwnam(DESKTOP_USER).pw_uid
    except Exception:
        pass
    for p in ([f"/run/user/{uid}/gdm/Xauthority"] if uid else []) + [os.path.expanduser(f"~{DESKTOP_USER}/.Xauthority")]:
        if os.path.exists(p):
            return p
    return None


PROCS = {"robot": RobotStack("robot", "机器人控制 + MoveIt", ports=(MASTER_PORT,)),
         "server": Server("server", "API 服务器", ports=(SERVER_PORT,)),
         "rviz": Rviz("rviz", "RViz")}


# ---- ports and process trees ------------------------------------------------------------

def port_owners(port):
    """PIDs listening on TCP `port` (all users when run as root)."""
    try:
        out = subprocess.run(["ss", "-ltnpH", f"sport = :{port}"], capture_output=True, text=True, timeout=3).stdout
    except Exception:
        return []
    return sorted({int(x) for x in re.findall(r"pid=(\d+)", out)})


def wait_port_free(port, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if not port_owners(port):
            return True
        time.sleep(0.2)
    return False


def descendants(pid):
    try:
        out = subprocess.run(["ps", "-eo", "pid=,ppid="], capture_output=True, text=True, timeout=3).stdout
    except Exception:
        return []
    children = {}
    pairs = [tuple(map(int, l.split())) for l in out.strip().splitlines() if l.strip()]
    for c, p in pairs:
        children.setdefault(p, []).append(c)
    out_l, stack = [], [pid]
    while stack:
        for c in children.get(stack.pop(), []):
            out_l.append(c)
            stack.append(c)
    return out_l


def group_alive(pgid):
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def stop_groups(groups, timeout_int=15, timeout_term=5):
    for sig, wait in ((signal.SIGINT, timeout_int), (signal.SIGTERM, timeout_term), (signal.SIGKILL, 3)):
        for g in groups:
            try:
                os.killpg(g, sig)
            except (ProcessLookupError, PermissionError):
                pass
        t0 = time.time()
        while time.time() - t0 < wait:
            if not any(group_alive(g) for g in groups):
                return {signal.SIGINT: "SIGINT", signal.SIGTERM: "SIGTERM", signal.SIGKILL: "SIGKILL"}[sig]
            time.sleep(0.2)
    return "still alive?"


def proc_info(pid):
    try:
        out = subprocess.run(["ps", "-o", "user=,etime=,args=", "-p", str(pid)], capture_output=True, text=True,
                             timeout=3).stdout.strip()
        user, etime, args = out.split(None, 2)
        return {"pid": pid, "user": user, "etime": etime, "cmd": args[:160]}
    except Exception:
        return {"pid": pid}


# ---- ROS / robot / server probes (cached, refreshed in the background) ----------------------

probe = {"master": False, "nodes": [], "robot_mode": None, "server": None, "t": 0}
ROBOT_MODES = {0: "其他", 1: "空闲", 2: "运动中", 3: "手动引导", 4: "反射（出错）", 5: "急停按钮已按下",
               6: "自动错误恢复中"}


def server_url(path):
    h = "127.0.0.1" if SERVER_HOST in ("0.0.0.0",) else SERVER_HOST
    return f"http://{h}:{SERVER_PORT}{path}"


def http_json(url, timeout=1.5, method="GET"):
    req = urllib.request.Request(url, method=method)
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.load(r)


def prober():
    while True:
        try:
            m = xmlrpc.client.ServerProxy(f"http://localhost:{MASTER_PORT}")
            import socket
            socket.setdefaulttimeout(1.0)
            code, _, sysstate = m.getSystemState("/franka_panel")
            nodes = sorted({n for kind in sysstate for _, ns in kind for n in ns})
            probe["master"], probe["nodes"] = True, nodes
            pubs = {t for t, _ in sysstate[0]}
            if "/franka_state_controller/franka_states" in pubs:
                out = subprocess.run(bash_ros("rostopic echo -n1 /franka_state_controller/franka_states/robot_mode"),
                                     capture_output=True, text=True, timeout=4, env=ros_env()).stdout
                mm = re.search(r"(-?\d+)", out)
                probe["robot_mode"] = int(mm.group(1)) if mm else None
            else:
                probe["robot_mode"] = None
        except Exception:
            probe["master"], probe["nodes"], probe["robot_mode"] = False, [], None
        try:
            probe["server"] = http_json(server_url("/health"), timeout=1.5)
        except Exception:
            probe["server"] = None
        probe["t"] = time.time()
        time.sleep(2)


# ---- sequences ----------------------------------------------------------------------------

def wait_until(pred, timeout, what):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if pred():
            return True
        time.sleep(0.5)
    note(f"timeout waiting for {what}")
    return False


def log_has(name, text):
    try:
        with open(PROCS[name].log_path(), "rb") as f:
            return text.encode() in f.read()
    except FileNotFoundError:
        return False


def seq_start_all():
    p = PROCS["robot"]
    if p.status()["state"] == "stopped" and not p.start():
        return
    if not wait_until(lambda: log_has("robot", "You can start planning now") or "/move_group" in probe["nodes"],
                      90, "MoveIt (move_group)"):
        return
    note("MoveIt ready")
    s = PROCS["server"]
    if s.status()["state"] == "stopped" and not s.start():
        return
    if wait_until(lambda: probe["server"] is not None, 90, "API server"):
        note("API server ready")


def seq_stop_all():
    for n in ("rviz", "server", "robot"):
        PROCS[n].stop()


def run_seq(name, fn):
    if not action_lock.acquire(blocking=False):
        return False
    busy["what"] = name

    def go():
        try:
            fn()
        except Exception as e:
            note(f"{name}: {type(e).__name__}: {e}")
        finally:
            busy["what"] = None
            action_lock.release()
    threading.Thread(target=go, daemon=True).start()
    return True


# ---- web ----------------------------------------------------------------------------------

app = Flask(__name__)


@app.route("/")
def index():
    return send_file(os.path.join(HERE, "panel.html"))


@app.route("/api/status")
def api_status():
    ports, ours = {}, set()
    for p in PROCS.values():
        if p.running():
            ours |= {p.p.pid, *descendants(p.p.pid)}
    for port in sorted({MASTER_PORT, SERVER_PORT}):
        ports[port] = [{**proc_info(pid), "panel": pid in ours} for pid in port_owners(port)]
    return jsonify({
        "mode": state["mode"], "robot_ip": ROBOT_IP, "busy": busy["what"], "root": IS_ROOT,
        "procs": {n: p.status() for n, p in PROCS.items()},
        "ports": ports, "master_port": MASTER_PORT,
        "server_url": f"http://{SERVER_HOST if SERVER_HOST != '0.0.0.0' else request.host.split(':')[0]}:{SERVER_PORT}",
        "ros": {"master": probe["master"], "move_group": "/move_group" in probe["nodes"],
                "franka_control": any("franka_control" in n for n in probe["nodes"]),
                "robot_mode": probe["robot_mode"], "robot_mode_text": ROBOT_MODES.get(probe["robot_mode"])},
        "server": probe["server"], "events": list(events)[-30:],
    })


@app.route("/api/mode", methods=["POST"])
def api_mode():
    m = (request.get_json(silent=True) or {}).get("mode")
    if m not in ("real", "sim"):
        return jsonify({"error": "mode must be real or sim"}), 400
    if PROCS["robot"].status()["state"] != "stopped":
        return jsonify({"error": "stop the robot stack first"}), 409
    state["mode"] = m
    note(f"mode -> {'真机' if m == 'real' else '仿真'}")
    return jsonify({"mode": m})


@app.route("/api/<name>/<action>", methods=["POST"])
def api_proc(name, action):
    if name == "all":
        fn = {"start": seq_start_all, "stop": seq_stop_all}.get(action)
    elif name in PROCS and action in ("start", "stop", "restart"):
        p = PROCS[name]
        fn = {"start": p.start, "stop": p.stop, "restart": lambda: (p.stop(), p.start())}[action]
    else:
        fn = None
    if fn is None:
        return jsonify({"error": "unknown"}), 404
    if not run_seq(f"{name} {action}", fn):
        return jsonify({"error": "busy", "busy": busy["what"]}), 409
    return jsonify({"ok": True})


@app.route("/api/port/<int:port>/free", methods=["POST"])
def api_free(port):
    if port not in (MASTER_PORT, SERVER_PORT):
        return jsonify({"error": "only the stack's own ports"}), 400

    def go():
        groups = set()
        for pid in port_owners(port):
            try:
                groups.add(os.getpgid(pid))
            except ProcessLookupError:
                pass
        groups.discard(os.getpgrp())
        how = stop_groups(groups) if groups else "nothing there"
        ok = wait_port_free(port, 5)
        note(f"port {port}: {how}; {'free' if ok else 'STILL TAKEN'}")
    if not run_seq(f"free {port}", go):
        return jsonify({"error": "busy"}), 409
    return jsonify({"ok": True})


@app.route("/api/log/<name>")
def api_log(name):
    if name not in PROCS:
        return jsonify({"error": "unknown"}), 404
    n = min(int(request.args.get("lines", "300")), 3000)
    path = PROCS[name].log_path() + (".prev" if request.args.get("prev") else "")
    try:
        with open(path, "rb") as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size - 400 * n))
            text = f.read().decode("utf-8", "replace")
    except FileNotFoundError:
        text = ""
    text = re.sub(r"\x1b\[[0-9;]*m", "", text)              # ROS colour codes
    return Response("\n".join(text.splitlines()[-n:]), mimetype="text/plain; charset=utf-8")


# robot shortcuts through the API server (same origin for the page)
SHORTCUTS = {"recover": ("/recover", 20), "stop": ("/control/stop", 5), "gripper_homing": ("/control/gripper_homing", 30),
             "joints": ("/joints", 2), "state": ("/state", 2), "camera_info": ("/camera/info", 3),
             "camera_start": ("/camera/start", 10), "camera_stop": ("/camera/stop", 5)}


@app.route("/api/robot/<what>", methods=["GET", "POST"])
def api_robot(what):
    if what not in SHORTCUTS:
        return jsonify({"error": "unknown"}), 404
    path, timeout = SHORTCUTS[what]
    try:
        with urllib.request.urlopen(server_url(path), timeout=timeout) as r:
            body = r.read()
            if what not in ("joints", "state", "camera_info"):
                note(f"robot: {what} -> {r.status}")
            return Response(body, status=r.status, mimetype="application/json")
    except urllib.error.HTTPError as e:
        note(f"robot: {what} -> HTTP {e.code}")
        return Response(e.read(), status=e.code, mimetype="application/json")
    except Exception as e:
        return jsonify({"error": "server_unreachable", "msg": str(e)}), 503


if __name__ == "__main__":
    signal.signal(signal.SIGINT, signal.default_int_handler)   # Ctrl-C stops the panel (never the robot)
    signal.signal(signal.SIGTERM, lambda *a: os._exit(0))
    if not IS_ROOT:
        print("note: not running as root -- root processes (the real robot stack) cannot be started or stopped")
    threading.Thread(target=prober, daemon=True).start()
    note(f"panel up on {HOST}:{PORT} ({'root' if IS_ROOT else 'user ' + DESKTOP_USER}), mode {state['mode']}")
    app.run(host=HOST, port=PORT, threaded=True)
