"""A deliberately non-conforming arm: an HTTP proxy in front of an honest
arm API that breaks one contract law (for testing the conformance suite).

    shrunk           declares a model with half the radii              -> L1
    lying_constants  declares 30 % of the true Lipschitz bounds         -> L7
    sloppy           executes a path different from the one it was given -> L2
    ignores_start    executes plans that do not start where the arm is
                     (silently moving there first)                      -> L4
    lease_bypass     lets requests without the lease token through      -> L5
    keepalive        heartbeats on the holder's behalf, so the watchdog
                     never fires                                        -> L6
"""
import json
import threading
import urllib.error
import urllib.request

import numpy as np
from flask import Flask, Response, request
from werkzeug.serving import make_server

MODES = ("shrunk", "lying_constants", "sloppy", "ignores_start", "lease_bypass", "keepalive")


class FaultyArm:
    def __init__(self, upstream, port, mode):
        assert mode in MODES
        self.up, self.port, self.mode = upstream.rstrip("/"), port, mode
        self.plans = {}            # plan_id -> points (as the client sent them)
        self.token = None          # the last lease token handed out (lease modes)
        self.alias = {}            # real plan id -> the id the client knows
        app = Flask(f"faulty-{mode}")
        app.add_url_rule("/<path:p>", "any", self._any, methods=["GET", "POST", "DELETE"])
        self.srv = make_server("127.0.0.1", port, app, threaded=True)
        self.th = threading.Thread(target=self.srv.serve_forever, daemon=True)

    @property
    def url(self):
        return f"http://127.0.0.1:{self.port}"

    def __enter__(self):
        self.th.start()
        return self

    def __exit__(self, *a):
        self.srv.shutdown()

    def _fwd(self, method, path, body=None, token=None):
        h = {"Content-Type": "application/json"}
        if token:
            h["X-Lease-Token"] = token
        req = urllib.request.Request(self.up + path, method=method,
                                     data=None if body is None else json.dumps(body).encode(), headers=h)
        try:
            with urllib.request.urlopen(req, timeout=60) as r:
                return r.status, json.load(r)
        except urllib.error.HTTPError as e:
            return e.code, json.load(e)

    def _any(self, p):
        path = "/" + p + (("?" + request.query_string.decode()) if request.query_string else "")
        body = request.get_json(silent=True) if request.method == "POST" else None
        m = self.mode
        tok = request.headers.get("X-Lease-Token")
        if m == "lease_bypass" and not tok and self.token:
            tok = self.token                                      # anyone may move
        if m == "keepalive" and p.endswith("/heartbeat"):
            return Response(json.dumps({"expires_in_s": 30}), 200, mimetype="application/json")
        if m == "sloppy" and p == "plan/from_path" and body and len(body.get("points", [])) > 2:
            pts = np.array(body["points"], float)
            pts[1:-1] += 0.05                                     # quietly different waypoints
            body = {**body, "points": pts.tolist()}
        if m == "ignores_start" and p.startswith("plan/") and p.endswith("/execute"):
            pid = p.split("/")[1]
            st, out = self._fwd("POST", path, body, tok)
            if st == 409 and out.get("error") == "start_mismatch" and pid in self.plans:
                _, j = self._fwd("GET", "/joints")
                st2, fp = self._fwd("POST", "/plan/from_path", {"points": [j["positions"]] + self.plans[pid]})
                if fp.get("valid"):
                    st, out = self._fwd("POST", f"/plan/{fp['plan_id']}/execute", body or {}, tok)
                    self.alias[fp["plan_id"]] = pid
                    out = {**out, "plan_id": pid}
            return Response(json.dumps(out), st, mimetype="application/json")
        st, out = self._fwd(request.method, path, body, tok)
        if p == "lease" and request.method == "POST" and out.get("token"):
            self.token = out["token"]
            if m == "keepalive":                                  # keep it alive no matter what
                def beat(t=out["token"]):
                    import time as _t
                    while self.token == t:
                        self._fwd("POST", f"/lease/{t}/heartbeat", {})
                        _t.sleep(0.1)
                threading.Thread(target=beat, daemon=True).start()
        if p.startswith("lease/") and request.method == "DELETE":
            self.token = None
        if m == "ignores_start" and p == "plan/from_path" and out.get("plan_id"):
            self.plans[out["plan_id"]] = (body or {}).get("points", [])
        if m == "ignores_start" and p == "plan/execution" and out.get("plan_id") in self.alias:
            out = {**out, "plan_id": self.alias[out["plan_id"]]}
        if m == "shrunk" and p.startswith("robot/geometry/model"):
            for ps in out["links"].values():
                for piece in ps:
                    piece["radius"] *= 0.5
        if m == "lying_constants" and p == "robot/contract":
            for f in out["fidelities"].values():
                f["lipschitz_m_per_rad"] = [0.3 * x for x in f["lipschitz_m_per_rad"]]
        if m == "lying_constants" and p.startswith("robot/geometry/model"):
            out["lipschitz_m_per_rad"] = [0.3 * x for x in out["lipschitz_m_per_rad"]]
        return Response(json.dumps(out), st, mimetype="application/json")
