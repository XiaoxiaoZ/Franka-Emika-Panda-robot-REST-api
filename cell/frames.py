"""Uncertain mounts and calibration: docs/cell_design.md section 3.9.

A calibration is not one rigid motion but a SET of them,

    U(n, e_t, e_r) = { (R_n·δR, t_n + δt) : |δt| <= e_t, angle(δR) <= e_r }

(δR acts in the arm's base frame, about its origin). SE(3) acts on regions;
the action lifts to sets, U·X = ⋃_{g∈U} g·X, and a sound abstraction of it is
"move by the nominal n, then grow each piece by e_t + e_r·ρ", where ρ is the
piece's largest distance from the base origin: a point p moves by at most
|δt| + 2·sin(angle/2)·|p| <= e_t + e_r·|p| (hulls and balls are preserved).

Refinement is a MEET. The old bound U and a new measurement's bound V are
both trusted to contain the truth, so the truth lies in U ∩ V: calibration
knowledge forms a meet-semilattice. A Belief keeps the trusted bounds as a
list (an intersection); transporting a piece starts from the first bound's
image and takes a later bound's image only where it is *provably inside*
the current one (region.piece_within). Every candidate is sound, so the
result is sound; adding a bound can only shrink every piece, so refining is
a *shrink* of the reservations -- by lemma 1 it needs no check and can
happen while the arms move. If the bounds are disjoint, one of them is
false: reported (LawViolation in the cell), never silently accepted.

A sufficient, checkable condition for V ⊆ U (triangle inequality):

    |t_V - t_U| + e_t(V) <= e_t(U)   and   angle(R_U^T R_V) + e_r(V) <= e_r(U)

Only relative placements matter (distances are invariant under a common
rigid motion), so the cell frame can be one arm's base: that arm's mount is
exact and n arms need n-1 calibrated edges.
"""
import math

import numpy as np

from . import region as rg


def rotation_angle(R):
    """Geodesic angle of a rotation; atan2 form, accurate near 0 and pi."""
    s = 0.5 * math.sqrt((R[2, 1] - R[1, 2]) ** 2 + (R[0, 2] - R[2, 0]) ** 2 + (R[1, 0] - R[0, 1]) ** 2)
    return float(math.atan2(s, (np.trace(R) - 1) / 2))


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


class Mount:
    """Nominal placement (R, t) of an arm base in the cell frame, with error
    bounds e_t (m) and e_r (rad). Immutable."""
    __slots__ = ("R", "t", "e_t", "e_r")

    def __init__(self, R=np.eye(3), t=(0, 0, 0), e_t=0.0, e_r=0.0):
        R = np.asarray(R, float)
        if R.shape != (3, 3) or abs(np.linalg.det(R) - 1) > 1e-6 or not np.allclose(R.T @ R, np.eye(3), atol=1e-6):
            raise ValueError("R must be a rotation")
        if e_t < 0 or e_r < 0 or e_r > math.pi:
            raise ValueError("bad error bounds")
        self.R, self.t, self.e_t, self.e_r = R, np.asarray(t, float), float(e_t), float(e_r)

    @staticmethod
    def exact(R=np.eye(3), t=(0, 0, 0)):
        return Mount(R, t)

    @staticmethod
    def of(m):
        """Accept a Mount, a Belief or a legacy (R, t) tuple."""
        return m if isinstance(m, (Mount, Belief)) else Mount(m[0], m[1])

    def contains(self, other):
        """Sufficient check that other's set ⊆ self's set."""
        dt = float(np.linalg.norm(other.t - self.t))
        da = rotation_angle(self.R.T @ other.R)
        return dt + other.e_t <= self.e_t + 1e-12 and da + other.e_r <= self.e_r + 1e-12

    def contains_transform(self, R, t):
        return self.contains(Mount(R, t))

    def inverse_nominal(self):
        return self.R.T, -self.R.T @ self.t

    def transport(self, region_in_base):
        """Sound image of a region (arm base frame) under every placement in
        the set: nominal motion + per-piece growth e_t + e_r·ρ."""
        if self.e_t == 0 and self.e_r == 0:
            return region_in_base.transformed(self.R, self.t)
        return _transport(region_in_base, self)

    def __repr__(self):
        return (f"Mount(t={np.round(self.t, 4).tolist()}, yaw~{math.degrees(math.atan2(self.R[1, 0], self.R[0, 0])):.2f}°, "
                f"e_t={self.e_t:.4f} m, e_r={math.degrees(self.e_r):.2f}°)")


class Belief:
    """Intersection of trusted placement bounds (Mounts), oldest first.

    transport() in two modes, both sound (the truth is in every bound, so
    every bound's image of a piece covers the true piece):
      monotone  start from the first bound's image, take a later one only
                where provably inside -> adding a bound only shrinks
                (lemma 1: no check needed);
      tightest  per piece the bound with the smallest growth -> smallest
                result, but not necessarily inside the old one (the cell
                checks compatibility before using it)."""
    __slots__ = ("bounds", "tight")

    def __init__(self, bounds, tight=False):
        self.bounds = tuple(bounds)
        self.tight = bool(tight)
        if not self.bounds:
            raise ValueError("a belief needs at least one bound")

    def with_mode(self, tight):
        return Belief(self.bounds, tight)

    @staticmethod
    def of(m):
        return m if isinstance(m, Belief) else Belief([Mount.of(m)])

    @property
    def best(self):
        """The tightest single bound (its nominal is used to place obstacles)."""
        return min(self.bounds, key=lambda b: b.e_t + b.e_r)

    R = property(lambda self: self.best.R)
    t = property(lambda self: self.best.t)
    e_t = property(lambda self: self.best.e_t)
    e_r = property(lambda self: self.best.e_r)

    def inverse_nominal(self):
        return self.best.inverse_nominal()

    def consistent_with(self, m):
        """False if m's set provably misses some trusted bound's set."""
        for b in self.bounds:
            if np.linalg.norm(b.t - m.t) > b.e_t + m.e_t + 1e-12 or \
                    rotation_angle(b.R.T @ m.R) > b.e_r + m.e_r + 1e-12:
                return False
        return True

    def meet(self, m):
        """Belief with one more trusted bound, or None if they contradict."""
        return Belief(self.bounds + (Mount.of(m),), self.tight) if self.consistent_with(Mount.of(m)) else None

    def contains_transform(self, R, t):
        return all(b.contains_transform(R, t) for b in self.bounds)

    def transport(self, region_in_base):
        if len(self.bounds) == 1:
            return self.bounds[0].transport(region_in_base)
        if region_in_base.parts:
            return rg.join_all([self.transport(r) for r in region_in_base.parts])
        imgs = [b.transport(region_in_base).pieces for b in self.bounds]
        out = []
        for cands in zip(*imgs):
            if self.tight:
                cur = min(cands, key=lambda c: c.radius)       # same core shape, least growth
            else:
                cur = cands[0]
                for c in cands[1:]:
                    if rg.piece_within(c, cur):
                        cur = c
            out.append(cur)
        return rg.Region(out)

    def __repr__(self):
        return f"Belief({len(self.bounds)} bounds, {'tightest' if self.tight else 'monotone'}, best {self.best})"


def _transport(region, m):
    if region.parts:
        return rg.join_all([_transport(r, m) for r in region.parts])
    out = []
    for p in region.pieces:
        key = ("transport", m.R.tobytes(), m.t.tobytes(), m.e_t, m.e_r)
        q = p.cache.get(key)
        if q is None:
            rho = float(np.max(np.linalg.norm(p.points, axis=1)))
            q = p.cache[key] = rg.Piece(p.points @ m.R.T + m.t, p.radius + m.e_t + m.e_r * rho, p.kind)
        out.append(q)
    return rg.Region(out)


# ---- estimating a placement from point correspondences ---------------------------

def fit_rigid(P_src, P_dst):
    """Least-squares (R, t) with P_dst ≈ R·P_src + t (Kabsch/Umeyama, no
    scale). Returns R, t and the residuals."""
    P, Q = np.asarray(P_src, float), np.asarray(P_dst, float)
    if len(P) < 3:
        raise ValueError("need >= 3 correspondences")
    cp, cq = P.mean(0), Q.mean(0)
    H = (P - cp).T @ (Q - cq)
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    t = cq - R @ cp
    res = np.linalg.norm(Q - (P @ R.T + t), axis=1)
    return R, t, res


def calibrate_from_points(P_src, P_dst, sigma, k=4.0):
    """Placement + error bounds from correspondences with per-point noise
    sigma (m, isotropic). Bounds are statistical (k standard deviations of
    the first-order estimate):

        e_r ≈ k·s / (sqrt(n)·d_min)      d_min = RMS distance of the points from
                                          the WORST rotation axis through their
                                          centroid = sqrt(sum of the two smallest
                                          eigenvalues of their covariance)
        e_t ≈ k·s / sqrt(n) + e_r·|centroid|

    so nearly collinear points (a rotation about their line is unobservable)
    give a huge e_r -- and the cell then refuses the 'refinement'. The bound
    is a *declaration*; the cell checks it against the previous one."""
    R, t, res = fit_rigid(P_src, P_dst)
    P = np.asarray(P_src, float)
    n = len(P)
    ev = np.sort(np.linalg.eigvalsh(np.cov((P - P.mean(0)).T, bias=True)))
    d_min = math.sqrt(max(ev[0] + ev[1], 0.0))
    s = max(sigma, float(np.sqrt(np.mean(res ** 2))))
    e_r = min(k * s / (math.sqrt(n) * max(d_min, 1e-9)), math.pi)
    e_t = k * s / math.sqrt(n) + e_r * float(np.linalg.norm(P.mean(0)))
    return Mount(R, t, e_t, e_r), res
