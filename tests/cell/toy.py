"""Toy planar arms for testing the cell without ROS.

A PlanarArm has revolute joints about z, links of given lengths and capsule
collision geometry of radius r in the z = 0 plane. Its planner is a black box
in the sense of the design: straight line, else random via points, checked
against the obstacles with its own sweeper."""
import math

import numpy as np

import _path  # noqa: F401
from cell import region as rg
from cell.sweep import Path, Sweeper


class PlanarArm:
    """tool = (length, radius): a held object, a capsule continuing the last link."""

    def __init__(self, lengths=(0.4, 0.3, 0.2), radius=0.035, tool=None):
        self.lengths, self.radius, self.tool = tuple(lengths), radius, tool

    def with_tool(self, tool):
        return PlanarArm(self.lengths, self.radius, tool)

    def tool_region(self, q):
        """The held object alone (base frame), or an empty region."""
        if not self.tool:
            return rg.Region()
        c = self.centerline(q)
        d = c[-1] - c[-2]
        d = d / np.linalg.norm(d)
        return rg.Region([rg.capsule(c[-1] + d * self.tool[1], c[-1] + d * (self.tool[0] - self.tool[1]), self.tool[1])])

    def centerline(self, q):
        pts, ang, p = [np.zeros(3)], 0.0, np.zeros(3)
        for qi, li in zip(q, self.lengths):
            ang += qi
            p = p + li * np.array([math.cos(ang), math.sin(ang), 0.0])
            pts.append(p)
        return pts

    def geometry(self, q):
        c = self.centerline(q)
        return rg.Region([rg.capsule(c[i], c[i + 1], self.radius) for i in range(len(c) - 1)]).join(self.tool_region(q))

    def ik_down(self, x, y, angle=-math.pi / 2, elbow=1):
        """Joint angles that put the end of the last link at (x, y) (base
        frame) with the last link pointing in direction `angle`, or None."""
        l1, l2, l3 = self.lengths
        wx, wy = x - l3 * math.cos(angle), y - l3 * math.sin(angle)
        c = (wx * wx + wy * wy - l1 * l1 - l2 * l2) / (2 * l1 * l2)
        if abs(c) > 1:
            return None
        q2 = elbow * math.acos(c)
        q1 = math.atan2(wy, wx) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
        q3 = angle - q1 - q2
        q3 = (q3 + math.pi) % (2 * math.pi) - math.pi
        return np.array([q1, q2, q3])

    def lipschitz(self):
        """Centerline points move <= sum_j (reach beyond joint j) * |dq_j|;
        the ball part of a capsule moves rigidly with its centerline."""
        L = list(self.lengths)
        if self.tool:
            L[-1] += self.tool[0]
        return float(sum(sum(L[j:]) for j in range(len(L))))


def mount(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return (np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]), np.array([x, y, 0.0]))


def make_sweeper(arm, mnt, h=0.15, tracking_eps=0.0):
    return Sweeper(arm.geometry, arm.lipschitz(), tracking_eps, h, mount=mnt)


def make_planner(sweeper, domain, rng, tries=25, limit=math.pi):
    def ok(p, obstacles):
        return domain.separated(sweeper(p).region(), obstacles)

    def plan(q0, q1, obstacles):
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
        if np.any(np.abs(q1) > limit):
            return None
        p = Path([q0, q1])
        if ok(p, obstacles):
            return p
        # one joint at a time, in every order (gets around 'walls' in the plane)
        import itertools
        for order in itertools.permutations(range(q0.size)):
            w, cur = [q0], q0.copy()
            for j in order:
                cur = cur.copy()
                cur[j] = q1[j]
                w.append(cur)
            p = Path(w)
            if ok(p, obstacles):
                return p
        for i in range(tries):
            vias = [rng.uniform(-limit, limit, q0.size) for _ in range(1 + i % 2)]
            p = Path([q0] + vias + [q1])
            if ok(p, obstacles):
                return p
        return None
    return plan


def true_min_distance(a, b):
    """Exact distance between two regions made of capsules/spheres."""
    return min(max(rg._seg_seg_dist(pa.points[0], pa.points[-1], pb.points[0], pb.points[-1])
                   - pa.radius - pb.radius, 0.0)
               for pa in a.pieces for pb in b.pieces)
