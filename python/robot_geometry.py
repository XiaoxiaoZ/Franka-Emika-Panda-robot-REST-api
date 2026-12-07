"""Collision geometry of this arm for the multi-arm cell contract
(docs/cell_design.md section 5, law L1).

Model = per link, pieces in the link frame, each `conv(points) ⊕ ball(radius)`:
  fidelity "mesh"     every collision element of the URDF (mesh -> convex hull
                      vertices, box -> corners, cylinder -> circumscribed prism,
                      sphere -> centre + radius) plus every attached object
                      move_group knows (wrist camera, adapter, grasped parts);
  fidelity "capsule"  one bounding capsule per link / attached object, fitted
                      around the same elements.
Both cover the geometry MoveIt itself collision-checks with, so they are
sound over-approximations of what the planner reasons about. The *_sc
self-collision capsules are skipped (ACM-allowed against everything else).

FK runs here in numpy straight from the URDF (vectorised over many
configurations); it is cross-checked against move_group's /compute_fk once.

Lipschitz bounds: a point of link k moves by at most r_j·|Δq_j| when joint j
turns, with r_j <= Σ (joint offsets from joint j to link k) + |point in link
k|, a configuration-independent bound by the triangle inequality.
"""
import hashlib
import json
import math
import os
import struct
import threading
import xml.etree.ElementTree as ET

import numpy as np

ARM_JOINTS = [f"panda_joint{i}" for i in range(1, 8)]
BASE = "panda_link0"
_CYL_SIDES = 12


# ---- small geometry helpers ----------------------------------------------------

def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _origin(el):
    T = np.eye(4)
    o = el.find("origin") if el is not None else None
    if o is not None:
        T[:3, 3] = [float(v) for v in o.get("xyz", "0 0 0").split()]
        T[:3, :3] = _rpy(*[float(v) for v in o.get("rpy", "0 0 0").split()])
    return T


def _quat_T(position, orientation):
    x, y, z, w = orientation
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = position
    return T


def _apply(T, pts):
    return np.asarray(pts, float) @ T[:3, :3].T + T[:3, 3]


def _axis_angle(axis, a):
    x, y, z = axis
    c, s, C = math.cos(a), math.sin(a), 1 - math.cos(a)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def read_stl(path):
    with open(path, "rb") as f:
        data = f.read()
    if len(data) >= 84:
        n = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * n == len(data):
            arr = np.frombuffer(data[84:], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
            return arr["v"].reshape(-1, 3).astype(float)
    pts = [[float(x) for x in line.split()[1:4]]
           for line in data.decode("ascii", "ignore").splitlines() if line.strip().startswith("vertex")]
    return np.array(pts, float).reshape(-1, 3)


def hull_vertices(pts):
    pts = np.unique(np.round(np.asarray(pts, float), 9), axis=0)
    if len(pts) <= 4:
        return pts
    try:
        from scipy.spatial import ConvexHull
        return pts[ConvexHull(pts).vertices]
    except Exception:                     # degenerate (flat) sets: all points are still sound
        return pts


def box_points(size):
    sx, sy, sz = np.asarray(size, float) / 2
    return np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)])


def cylinder_points(r, length, sides=_CYL_SIDES):
    """Prism around a cylinder along z (circumscribed: contains it)."""
    R = r / math.cos(math.pi / sides)
    ring = [[R * math.cos(2 * math.pi * k / sides), R * math.sin(2 * math.pi * k / sides)] for k in range(sides)]
    return np.array([[x, y, z] for x, y in ring for z in (-length / 2, length / 2)])


def fit_capsule(elements):
    """Bounding capsule of [(points, radius)], as (p0, p1, R)."""
    P = np.vstack([p for p, _ in elements])
    rho = np.concatenate([np.full(len(p), r) for p, r in elements])
    c = P.mean(axis=0)
    if len(P) > 1 and np.ptp(P, axis=0).max() > 1e-9:
        _, _, vt = np.linalg.svd(P - c, full_matrices=False)
        u = vt[0]
    else:
        u = np.array([0.0, 0.0, 1.0])
    t = (P - c) @ u
    d = np.linalg.norm((P - c) - np.outer(t, u), axis=1)
    R = float(np.max(d + rho))
    w = np.sqrt(np.maximum((R - rho) ** 2 - d ** 2, 0.0))
    a, b = float(np.min(t + w)), float(np.max(t - w))
    if a > b:
        a = b = (a + b) / 2
    return c + a * u, c + b * u, R + 1e-6


# ---- the model --------------------------------------------------------------------

class RobotGeometry:
    def __init__(self, urdf_xml, attached_fn=None, logger=None, padding_fn=None):
        """attached_fn() -> list of (link, [(points_in_link_frame, radius)], id);
        padding_fn() -> {link: padding_m} as move_group applies it (robot vs
        world). Padding grows every piece of that link (and of objects
        attached to it): without it the planner's geometry would exceed the
        declared model (law L1 -- found by the conformance suite)."""
        self.log = logger
        self.attached_fn = attached_fn
        self.padding_fn = padding_fn
        self._lock = threading.Lock()
        root = ET.fromstring(urdf_xml)
        self.joints = {}                     # child link -> joint dict
        for j in root.findall("joint"):
            ax = j.find("axis")
            mim = j.find("mimic")
            self.joints[j.find("child").get("link")] = {
                "name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"),
                "T": _origin(j),
                "axis": np.array([float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()]),
                "mimic": (mim.get("joint"), float(mim.get("multiplier", "1")), float(mim.get("offset", "0")))
                if mim is not None else None,
                "limit": (float(j.find("limit").get("lower", "0")), float(j.find("limit").get("upper", "0")))
                if j.find("limit") is not None else (0.0, 0.0)}
        self.links = [l.get("name") for l in root.findall("link")]
        self.urdf_elements = {}              # link -> [(points, radius)]
        for l in root.findall("link"):
            name = l.get("name")
            if name.endswith("_sc"):
                continue
            els = []
            for c in l.findall("collision"):
                T = _origin(c)
                g = c.find("geometry")[0]
                if g.tag == "mesh":
                    pts = read_stl(self._resolve(g.get("filename")))
                    if g.get("scale"):
                        pts = pts * np.array([float(v) for v in g.get("scale").split()])
                    els.append((_apply(T, hull_vertices(pts)), 0.0))
                elif g.tag == "box":
                    els.append((_apply(T, box_points([float(v) for v in g.get("size").split()])), 0.0))
                elif g.tag == "cylinder":
                    els.append((_apply(T, cylinder_points(float(g.get("radius")), float(g.get("length")))), 0.0))
                elif g.tag == "sphere":
                    els.append((_apply(T, [[0, 0, 0]]), float(g.get("radius"))))
            if els:
                self.urdf_elements[name] = els
        # Fingers: express their geometry in the parent (hand) frame at BOTH ends
        # of the joint travel; the convex hull of the two covers every opening,
        # so the model does not depend on the gripper width at all.
        self.groups = []                     # (frame link, source, elements)
        for name, els in self.urdf_elements.items():
            j = self.joints.get(name)
            if j is not None and j["type"] == "prismatic":
                ends = [j["T"] @ np.vstack([np.c_[np.eye(3), j["axis"] * v], [0, 0, 0, 1]]) for v in j["limit"]]
                folded = [(np.vstack([_apply(E, p) for E in ends]), r) for p, r in els]
                self.groups.append((j["parent"], f"link:{name}", folded))
            else:
                self.groups.append((name, f"link:{name}", els))
        self._models = {}
        self._hash = None

    @staticmethod
    def _resolve(fn):
        if fn.startswith("package://"):
            import rospkg
            pkg, rel = fn[len("package://"):].split("/", 1)
            return os.path.join(rospkg.RosPack().get_path(pkg), rel)
        return fn[len("file://"):] if fn.startswith("file://") else fn

    # -- kinematics
    def chain(self, link):
        """Joints from the root to `link` (root first)."""
        out = []
        while link in self.joints:
            j = self.joints[link]
            out.append((link, j))
            link = j["parent"]
        return out[::-1]

    def fk(self, Q, finger=0.04):
        """Q (n,7) -> {link: (n,4,4)} relative to panda_link0, for every
        link that carries geometry (fingers are folded into the hand)."""
        Q = np.atleast_2d(np.asarray(Q, float))
        n = len(Q)
        values = {name: Q[:, i] for i, name in enumerate(ARM_JOINTS)}
        cache = {}

        def T_of(link):
            if link in cache:
                return cache[link]
            if link not in self.joints:
                cache[link] = np.broadcast_to(np.eye(4), (n, 4, 4)).copy()
                return cache[link]
            j = self.joints[link]
            P = T_of(j["parent"])
            M = np.broadcast_to(j["T"], (n, 4, 4)).copy()
            if j["type"] in ("revolute", "continuous", "prismatic"):
                if j["name"] in values:
                    v = values[j["name"]]
                elif j["mimic"]:
                    src = values.get(j["mimic"][0], np.full(n, finger))
                    v = src * j["mimic"][1] + j["mimic"][2]
                else:
                    v = np.full(n, finger)           # finger joints
                J = np.broadcast_to(np.eye(4), (n, 4, 4)).copy()
                if j["type"] == "prismatic":
                    J[:, :3, 3] = np.outer(v, j["axis"])
                else:
                    for i in range(n):
                        J[i, :3, :3] = _axis_angle(j["axis"], v[i])
                M = M @ J
            cache[link] = P @ M
            return cache[link]

        base_inv = np.linalg.inv(T_of(BASE)[0]) if BASE in self.links else np.eye(4)
        return {l: base_inv @ T_of(l) for l in self.model("capsule")["links"]}

    # -- models
    def _elements(self):
        groups = list(self.groups)
        if self.attached_fn:
            for link, parts, oid in self.attached_fn():
                groups.append((link, f"attached:{oid}", parts))
        return groups

    def model(self, fidelity):
        with self._lock:
            groups = self._elements()
            pad = {}
            if self.padding_fn:
                try:
                    pad = {k: float(v) for k, v in (self.padding_fn() or {}).items()}
                except Exception:
                    pad = {}
            key = json.dumps([[(l, src, [np.round(p, 9).tolist() for p, _ in els]) for l, src, els in groups
                               if src.startswith("attached:")], sorted((k, round(v, 9)) for k, v in pad.items())],
                             sort_keys=True)
            h = "sha256:" + hashlib.sha256(key.encode()).hexdigest()[:16]
            if self._hash != h:
                self._models, self._hash = {}, h
            if fidelity not in self._models:
                links = {}
                for link, src, elements in groups:
                    if not elements:
                        continue
                    own = src.split(":", 1)[1] if src.startswith("link:") else link
                    pd = max(pad.get(own, 0.0), pad.get(link, 0.0))
                    elements = [(p, r + pd) for p, r in elements]
                    if fidelity == "capsule":
                        p0, p1, R = fit_capsule(elements)
                        pieces = [{"kind": "capsule", "points": [p0.tolist(), p1.tolist()], "radius": R, "source": src}]
                    else:
                        pieces = [{"kind": "sphere" if len(p) == 1 else "mesh", "points": np.asarray(p).tolist(),
                                   "radius": r, "source": src} for p, r in elements]
                    links.setdefault(link, []).extend(pieces)
                self._models[fidelity] = {"links": links, "model_hash": h,
                                          "lipschitz_m_per_rad": self._lipschitz(links)}
            return self._models[fidelity]

    def _lipschitz(self, links):
        """r_j for the 7 arm joints (m of point travel per rad)."""
        ext = {l: max(np.linalg.norm(np.asarray(p["points"]), axis=1).max() for p in ps)
               for l, ps in links.items()}
        out = []
        for jn in ARM_JOINTS:
            r = 0.0
            for link, e in ext.items():
                ch = self.chain(link)
                names = [j["name"] for _, j in ch]
                if jn not in names:
                    continue
                k = names.index(jn)
                d = sum(float(np.linalg.norm(j["T"][:3, 3])) + (0.04 if j["type"] == "prismatic" else 0.0)
                        for _, j in ch[k + 1:])
                r = max(r, d + e)
            out.append(round(r + 1e-4, 6))
        return out


def attached_from_scene(get_scene_srv):
    """attached_fn for RobotGeometry: every object attached in move_group's
    planning scene, as (link, [(points in link frame, radius)], id)."""
    from moveit_msgs.msg import PlanningSceneComponents
    from shape_msgs.msg import SolidPrimitive

    def fn():
        res = get_scene_srv(PlanningSceneComponents(components=PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS))
        out = []
        for aco in res.scene.robot_state.attached_collision_objects:
            o = aco.object
            p = o.pose
            T_obj = _quat_T([p.position.x, p.position.y, p.position.z],
                            [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])
            parts = []
            for prim, pp in zip(o.primitives, o.primitive_poses):
                T = T_obj @ _quat_T([pp.position.x, pp.position.y, pp.position.z],
                                    [pp.orientation.x, pp.orientation.y, pp.orientation.z, pp.orientation.w])
                d = list(prim.dimensions)
                if prim.type == SolidPrimitive.BOX:
                    parts.append((_apply(T, box_points(d[:3])), 0.0))
                elif prim.type == SolidPrimitive.SPHERE:
                    parts.append((_apply(T, [[0, 0, 0]]), float(d[0])))
                elif prim.type == SolidPrimitive.CYLINDER:
                    parts.append((_apply(T, cylinder_points(d[1], d[0])), 0.0))
                elif prim.type == SolidPrimitive.CONE:
                    parts.append((_apply(T, cylinder_points(d[1], d[0])), 0.0))
            for mesh, mp in zip(o.meshes, o.mesh_poses):
                T = T_obj @ _quat_T([mp.position.x, mp.position.y, mp.position.z],
                                    [mp.orientation.x, mp.orientation.y, mp.orientation.z, mp.orientation.w])
                V = np.array([[v.x, v.y, v.z] for v in mesh.vertices]) if mesh.vertices else np.zeros((1, 3))
                parts.append((_apply(T, hull_vertices(V)), 0.0))
            if parts:
                out.append((aco.link_name, parts, o.id))
        return out
    return fn
