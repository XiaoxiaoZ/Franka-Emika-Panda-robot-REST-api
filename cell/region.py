"""Regions: the abstract domain of docs/cell_design.md section 3.1.

Every piece is a *core* -- the convex hull of a finite point set -- grown by
a ball of radius r (Minkowski sum):

    sphere   = 1 point  + r
    capsule  = 2 points + r
    box      = 8 points (+ r)
    mesh     = vertices of a convex hull (+ r); non-convex meshes are split
               into convex pieces by the caller (convex hull per link is the
               usual sound choice)

A Region is a finite union of pieces, so both fidelities (capsule and mesh)
share one implementation:

    join(a, b)          exact union                      (sound)
    a.inflate(d)        every radius += d                (exact)
    a.transformed(T)    rigid motion                     (exact)
    separated(a, b, δ)  True  => dist(a, b) >= δ, proven by a certificate
                        False => unknown or too close    (may be pessimistic)

Soundness of `separated` does not depend on how well the search converges:
it only returns True after exhibiting a direction v along which the
projections of the two cores are at least δ + r_a + r_b apart, which is a
proof of the distance bound for convex sets. The iterative search
(Gilbert / Frank-Wolfe on the Minkowski difference) only *finds* v.
"""
import math

import numpy as np

_EPS = 1e-9          # numeric slack, always applied in the pessimistic direction
_MAX_ITER = 64


class Piece:
    """conv(points) ⊕ ball(radius). Immutable."""
    __slots__ = ("points", "radius", "lo", "hi", "kind", "cache")

    def __init__(self, points, radius=0.0, kind="convex"):
        p = np.asarray(points, dtype=float).reshape(-1, 3)
        if p.shape[0] == 0:
            raise ValueError("a piece needs at least one point")
        if not np.all(np.isfinite(p)) or not np.isfinite(radius) or radius < 0:
            raise ValueError("bad piece geometry")
        p.setflags(write=False)
        self.points, self.radius, self.kind = p, float(radius), kind
        self.lo = p.min(axis=0) - self.radius        # axis-aligned bounds,
        self.hi = p.max(axis=0) + self.radius        # used as a broad phase
        self.cache = {}                              # derived data (e.g. voxel cover), per piece

    def inflate(self, d):
        return Piece(self.points, self.radius + d, self.kind)

    def transformed(self, R, t):
        R, t = np.asarray(R, float), np.asarray(t, float)
        key = ("tf", R.tobytes(), t.tobytes())       # same rigid motion -> same (cached) piece
        p = self.cache.get(key)
        if p is None:
            p = self.cache[key] = Piece(self.points @ R.T + t, self.radius, self.kind)
        return p

    def __repr__(self):
        return f"Piece({self.kind}, n={len(self.points)}, r={self.radius:.4f})"


# ---- constructors ---------------------------------------------------------

def sphere(center, r):
    return Piece([center], r, "sphere")


def capsule(p0, p1, r):
    return Piece([p0, p1], r, "capsule")


def box(size, R=np.eye(3), t=(0, 0, 0), r=0.0):
    sx, sy, sz = np.asarray(size, float) / 2
    corners = np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)])
    return Piece(corners @ np.asarray(R).T + np.asarray(t), r, "box")


def convex_mesh(vertices, r=0.0):
    """Convex hull of the vertices. Interior vertices are harmless (the hull
    is the same) but cost time, so callers should pass hull vertices."""
    return Piece(vertices, r, "mesh")


# ---- distance between two pieces -------------------------------------------

def _seg_seg_dist(p0, p1, q0, q1):
    """Exact distance between segments [p0,p1] and [q0,q1] (Ericson 5.1.9)."""
    d1, d2, r = p1 - p0, q1 - q0, p0 - q0
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    if a <= _EPS and e <= _EPS:
        return float(np.linalg.norm(r))
    if a <= _EPS:
        s, t = 0.0, np.clip(f / e, 0, 1)
    else:
        c = d1 @ r
        if e <= _EPS:
            t, s = 0.0, np.clip(-c / a, 0, 1)
        else:
            b = d1 @ d2
            den = a * e - b * b
            s = np.clip((b * f - c * e) / den, 0, 1) if den > _EPS else 0.0
            t = (b * s + f) / e
            if t < 0:
                t, s = 0.0, np.clip(-c / a, 0, 1)
            elif t > 1:
                t, s = 1.0, np.clip((b - c) / a, 0, 1)
    return float(np.linalg.norm((p0 + d1 * s) - (q0 + d2 * t)))


def core_distance_bounds(A, B, stop_lb=np.inf, stop_ub=-np.inf):
    """Lower and upper bounds on dist(conv A, conv B) for point sets A, B.

    Gilbert's algorithm on the Minkowski difference D = conv(A) - conv(B):
    x is always a point of D, so |x| is an upper bound; for any x != 0,
    min_{d in D} d·x/|x| = (min_a a·x - max_b b·x)/|x| is a lower bound
    (support-function certificate). Stops early once lb >= stop_lb or
    ub <= stop_ub. Returns (lb, ub)."""
    x = A[0] - B[0]
    lb, ub = 0.0, float(np.linalg.norm(x))
    for _ in range(_MAX_ITER):
        n = np.linalg.norm(x)
        if n <= _EPS:
            return 0.0, 0.0
        ub = min(ub, float(n))
        pa, pb = A @ x, B @ x
        ia, ib = int(np.argmin(pa)), int(np.argmax(pb))
        s = A[ia] - B[ib]                        # support point of D toward -x
        lb = max(lb, float((pa[ia] - pb[ib]) / n))
        if lb >= stop_lb or ub <= stop_ub or ub - lb <= 1e-7:
            break
        dvec = s - x
        dd = dvec @ dvec
        if dd <= _EPS * _EPS:
            break
        lam = np.clip(-(x @ dvec) / dd, 0.0, 1.0)
        x = x + lam * dvec
    return max(lb, 0.0), ub


def piece_distance_bounds(a, b, need=None):
    """(lower, upper) bounds on dist(a, b); 0 lower bound means maybe touching."""
    if a.kind in ("sphere", "capsule") and b.kind in ("sphere", "capsule"):
        pa, pb = a.points, b.points
        d = _seg_seg_dist(pa[0], pa[-1], pb[0], pb[-1])
        exact = d - a.radius - b.radius
        return max(exact - _EPS, 0.0), max(exact + _EPS, 0.0)
    rr = a.radius + b.radius
    stop_lb = np.inf if need is None else need + rr + _EPS
    stop_ub = -np.inf if need is None else need + rr
    lb, ub = core_distance_bounds(a.points, b.points, stop_lb, stop_ub)
    return max(lb - rr - _EPS, 0.0), max(ub - rr, 0.0)


def piece_within(a, b):
    """True only if piece a ⊆ piece b provably. b is convex, so it suffices
    that the ball of radius r_a around every core point of a lies in b:
    dist(x, core b) + r_a <= r_b, using an upper bound of the distance."""
    if a.radius > b.radius + _EPS:
        return False
    if b.kind in ("sphere", "capsule"):
        p0, p1 = b.points[0], b.points[-1]
        d = p1 - p0
        dd = float(d @ d)
        X = a.points
        t = np.zeros(len(X)) if dd == 0 else np.clip((X - p0) @ d / dd, 0, 1)
        dist = np.linalg.norm(X - (p0 + np.outer(t, d)), axis=1)
        return bool(np.all(dist + a.radius <= b.radius + _EPS))
    for x in a.points:
        _, ub = core_distance_bounds(x[None, :], b.points, stop_ub=b.radius - a.radius)
        if ub + a.radius > b.radius + _EPS:
            return False
    return True


def _aabb_gap(a, b):
    """Euclidean distance between the two axis-aligned boxes: a cheap, sound
    lower bound on the piece distance."""
    g = np.maximum(0.0, np.maximum(a.lo - b.hi, b.lo - a.hi))
    return float(np.linalg.norm(g))


# ---- regions ----------------------------------------------------------------

class Region:
    """Finite union of pieces in one frame (the cell frame by convention).

    A region made by join_all remembers the regions it was joined from
    (`parts`, flattened to leaves): the separation test uses their bounding
    boxes as a second broad-phase level (a swept tether is a few hundred
    pieces per segment, thousands in total)."""
    __slots__ = ("pieces", "_arr", "parts", "_bounds", "_leafb")

    def __init__(self, pieces=(), parts=None):
        self.pieces = tuple(pieces)
        self._arr = None
        self.parts = parts
        self._bounds = None
        self._leafb = None

    def arrays(self):
        """Stacked per-piece data for the vectorised tests (cached):
        lo, hi (n,3); is_seg (n,) for spheres/capsules; p0, p1 (n,3); r (n,)."""
        if self._arr is None:
            ps = self.pieces
            seg = np.array([p.kind in ("sphere", "capsule") for p in ps], bool)
            self._arr = (np.array([p.lo for p in ps]).reshape(-1, 3),
                         np.array([p.hi for p in ps]).reshape(-1, 3),
                         seg,
                         np.array([p.points[0] for p in ps]).reshape(-1, 3),
                         np.array([p.points[-1] for p in ps]).reshape(-1, 3),
                         np.array([p.radius for p in ps], float))
        return self._arr

    @staticmethod
    def empty():
        return Region()

    def is_empty(self):
        return not self.pieces

    def join(self, other):
        return join_all((self, other))

    __or__ = join

    def inflate(self, d):
        if d < 0:
            raise ValueError("inflate only grows (shrinking is not sound)")
        if self.parts:
            return join_all([r.inflate(d) for r in self.parts])
        return Region(p.inflate(d) for p in self.pieces)

    def transformed(self, R, t):
        if self.parts:
            return join_all([r.transformed(R, t) for r in self.parts])
        return Region(p.transformed(R, t) for p in self.pieces)

    def bounds(self):
        if not self.pieces:
            return None
        if self._bounds is None:
            lo, hi = self.arrays()[:2]
            self._bounds = (lo.min(axis=0), hi.max(axis=0))
        return self._bounds

    def leaves(self):
        return self.parts if self.parts else (self,)

    def chunks(self):
        """Consecutive leaves grouped into flat regions of >= _CHUNK pieces,
        with their bounding boxes (cached): big enough to vectorise well,
        small enough for their boxes to prune."""
        if self._leafb is None:
            groups, cur, n = [], [], 0
            for r in self.leaves():
                cur.append(r)
                n += len(r.pieces)
                if n >= _CHUNK:
                    groups.append(cur)
                    cur, n = [], 0
            if cur:
                groups.append(cur)
            regs = []
            for g in groups:
                r = Region([p for l in g for p in l.pieces])
                if all(l._arr is not None for l in g):
                    r._arr = tuple(np.concatenate([l._arr[i] for l in g]) for i in range(6))
                regs.append(r)
            self._leafb = (regs, np.array([r.bounds() for r in regs]))
        return self._leafb

    def __len__(self):
        return len(self.pieces)

    def __repr__(self):
        kinds = {}
        for p in self.pieces:
            kinds[p.kind] = kinds.get(p.kind, 0) + 1
        return f"Region({kinds})"


def join_all(regions):
    leaves = [l for r in regions if r.pieces for l in r.leaves()]
    if len(leaves) == 1:
        return leaves[0]
    out = Region([p for r in leaves for p in r.pieces], parts=tuple(leaves) or None)
    if out.pieces and all(r._arr is not None for r in leaves):     # reuse cached arrays
        out._arr = tuple(np.concatenate([r._arr[i] for r in leaves]) for i in range(6))
    return out


def seg_seg_dist_batch(P0, P1, Q0, Q1):
    """Vectorised exact distances between segments [P0,P1] and [Q0,Q1] (m,3)."""
    d1, d2, r = P1 - P0, Q1 - Q0, P0 - Q0
    a = np.einsum("ij,ij->i", d1, d1)
    e = np.einsum("ij,ij->i", d2, d2)
    f = np.einsum("ij,ij->i", d2, r)
    c = np.einsum("ij,ij->i", d1, r)
    b = np.einsum("ij,ij->i", d1, d2)
    pa, pe = a <= _EPS, e <= _EPS
    sa, se = np.where(pa, 1.0, a), np.where(pe, 1.0, e)
    with np.errstate(divide="ignore", invalid="ignore"):
        den = a * e - b * b
        s = np.where(den > _EPS, np.clip((b * f - c * e) / np.where(den > _EPS, den, 1.0), 0, 1), 0.0)
        t = (b * s + f) / se
        lo, hi = t < 0, t > 1
        s = np.where(lo, np.clip(-c / sa, 0, 1), np.where(hi, np.clip((b - c) / sa, 0, 1), s))
        t = np.clip(t, 0, 1)
    # degenerate segments (points)
    s = np.where(pa, 0.0, s)
    t = np.where(pa & ~pe, np.clip(f / se, 0, 1), t)
    s = np.where(pe & ~pa, np.clip(-c / sa, 0, 1), s)
    t = np.where(pe, 0.0, t)
    diff = (P0 + d1 * s[:, None]) - (Q0 + d2 * t[:, None])
    return np.sqrt(np.einsum("ij,ij->i", diff, diff))


_BLOCK = 512
_TWO_LEVEL_MIN = 50000          # piece pairs above which chunk boxes are tested first
_CHUNK = 256                    # pieces per chunk


def closest_pair(a, b, delta):
    """None if a and b are proven >= delta apart, else an offending pair
    (i, j, lower_bound, upper_bound) -- useful for error reports.

    Broad phase: axis-aligned box gaps, vectorised. Narrow phase: exact
    closed form for sphere/capsule pairs (vectorised), the certified
    convex search for everything else."""
    if a.is_empty() or b.is_empty():
        return None
    if (a.parts or b.parts) and len(a.pieces) * len(b.pieces) > _TWO_LEVEL_MIN:
        (la, A), (lb_, B) = a.chunks(), b.chunks()  # second broad-phase level: chunk boxes
        gap = np.maximum(0.0, np.maximum(A[:, None, 0] - B[None, :, 1], B[None, :, 0] - A[:, None, 1]))
        I, J = np.nonzero(np.einsum("ijk,ijk->ij", gap, gap) < delta * delta)
        offa = np.cumsum([0] + [len(r.pieces) for r in la])
        offb = np.cumsum([0] + [len(r.pieces) for r in lb_])
        for i, j in zip(I, J):
            hit = _closest_flat(la[i], lb_[j], delta)
            if hit is not None:
                return (int(offa[i] + hit[0]), int(offb[j] + hit[1]), hit[2], hit[3])
        return None
    return _closest_flat(a, b, delta)


def _closest_flat(a, b, delta):
    alo, ahi, aseg, ap0, ap1, ar = a.arrays()
    blo, bhi, bseg, bp0, bp1, br = b.arrays()
    g = np.maximum(0.0, np.maximum(alo.min(0) - bhi.max(0), blo.min(0) - ahi.max(0)))
    if float(np.linalg.norm(g)) >= delta:
        return None
    for i0 in range(0, len(alo), _BLOCK):
        sl = slice(i0, i0 + _BLOCK)
        gap = np.maximum(0.0, np.maximum(alo[sl, None] - bhi[None], blo[None] - ahi[sl, None]))
        I, J = np.nonzero(np.einsum("ijk,ijk->ij", gap, gap) < delta * delta)
        if I.size == 0:
            continue
        I = I + i0
        both = aseg[I] & bseg[J]
        if both.any():
            Ic, Jc = I[both], J[both]
            d = seg_seg_dist_batch(ap0[Ic], ap1[Ic], bp0[Jc], bp1[Jc]) - ar[Ic] - br[Jc]
            bad = np.nonzero(d - _EPS < delta)[0]
            if bad.size:
                k = bad[np.argmin(d[bad])]
                return (int(Ic[k]), int(Jc[k]), max(float(d[k]) - _EPS, 0.0), max(float(d[k]) + _EPS, 0.0))
        for i, j in zip(I[~both], J[~both]):
            lb, ub = piece_distance_bounds(a.pieces[i], b.pieces[j], need=delta)
            if lb < delta:
                return (int(i), int(j), lb, ub)
    return None


def separated(a, b, delta):
    """True only if every pair of pieces is provably >= delta apart."""
    return closest_pair(a, b, delta) is None


def distance_bounds(a, b):
    """(lower, upper) bounds on the distance between two regions."""
    if a.is_empty() or b.is_empty():
        return np.inf, np.inf
    lo, hi = np.inf, np.inf
    for pa in a.pieces:
        for pb in b.pieces:
            l, u = piece_distance_bounds(pa, pb)
            lo, hi = min(lo, l), min(hi, u)
    return lo, hi


# ---- voxel covers ---------------------------------------------------------------------

_OFF = 1 << 20                                     # voxel index offset (keys stay positive)


def _key(ix):
    ix = ix.astype(np.int64) + _OFF
    return (ix[:, 2] << 42) | (ix[:, 1] << 21) | ix[:, 0]


def unkey(k):
    m = (1 << 21) - 1
    return np.stack([k & m, (k >> 21) & m, k >> 42], axis=1) - _OFF


def piece_voxels(p, voxel):
    """Voxel keys a piece may touch (cached on the piece). A voxel is dropped
    only if the piece provably cannot touch it: capsules/spheres by exact
    distance from the voxel centre, other convex pieces by a
    separating-direction certificate."""
    ck = ("voxels", voxel)
    if ck in p.cache:
        return p.cache[ck]
    half = voxel * math.sqrt(3) / 2
    lo = np.floor((p.lo - half) / voxel).astype(int)
    hi = np.floor((p.hi + half) / voxel).astype(int)
    ix = np.stack(np.meshgrid(*[np.arange(a, b + 1) for a, b in zip(lo, hi)], indexing="ij"), -1).reshape(-1, 3)
    c = (ix + 0.5) * voxel
    if p.kind in ("capsule", "sphere"):
        a, b = p.points[0], p.points[-1]
        d = b - a
        dd = float(d @ d)
        t = np.zeros(len(c)) if dd == 0 else np.clip((c - a) @ d / dd, 0, 1)
        keep = np.linalg.norm(c - (a + np.outer(t, d)), axis=1) <= p.radius + half
    else:
        u = c - p.points.mean(axis=0)
        n = np.linalg.norm(u, axis=1, keepdims=True)
        u = np.divide(u, n, out=np.zeros_like(u), where=n > 0)
        lb = np.einsum("ij,ij->i", u, c) - (u @ p.points.T).max(axis=1)   # certified gap along u
        keep = lb <= p.radius + half
    k = _key(ix[keep])
    p.cache[ck] = k
    return k


def region_voxels(region, voxel):
    """Voxelisation is a homomorphism from (regions, ∪) to (voxel sets, ∪):
    the cover of a union is the union of the (cached) covers of its pieces."""
    if region.is_empty():
        return np.zeros(0, np.int64)
    return np.unique(np.concatenate([piece_voxels(p, voxel) for p in region.pieces]))


def volume_estimate(region, voxel=0.05):
    """Volume of the voxel cover (m^3): an over-estimate used to compare sizes."""
    return float(region_voxels(region, voxel).size) * voxel ** 3



# ---- carving a contact patch out of a support -------------------------------------------

def box_frame(p):
    """(centre, unit axes (3x3, columns), half sizes) of a piece built by box()."""
    P = p.points
    e = np.stack([P[4] - P[0], P[2] - P[0], P[1] - P[0]], axis=1)     # x, y, z edges
    L = np.linalg.norm(e, axis=0)
    return P.mean(axis=0), e / np.where(L > 0, L, 1), L / 2


def carve(piece, around, margin):
    """Split a support piece into (rest pieces, patch piece) such that their
    union is exactly the piece: the patch is the part of the box under
    `around` (its extent along the box's two longest axes, grown by
    `margin`), full thickness along the third. Boxes are cut into up to 9
    boxes; any other kind of piece cannot be cut -- the whole piece becomes
    the patch (a coarser exemption, still sound)."""
    if piece.kind != "box" or len(piece.points) != 8:
        return [], piece
    c, A, h = box_frame(piece)
    i, j = np.argsort(h)[-2:]                     # the two longest axes = the support surface
    k = 3 - i - j
    pts = np.vstack([q.points for q in around.pieces])
    rad = max(q.radius for q in around.pieces)
    lo = [max(-h[a], float(((pts - c) @ A[:, a]).min()) - rad - margin) for a in (i, j)]
    hi = [min(h[a], float(((pts - c) @ A[:, a]).max()) + rad + margin) for a in (i, j)]
    if lo[0] >= hi[0] or lo[1] >= hi[1]:
        return [piece], None                      # `around` is not above this piece
    cuts = [[-h[i], lo[0], hi[0], h[i]], [-h[j], lo[1], hi[1], h[j]]]
    rest, patch = [], None
    for u in range(3):
        for v in range(3):
            a0, a1 = cuts[0][u], cuts[0][u + 1]
            b0, b1 = cuts[1][v], cuts[1][v + 1]
            if a1 - a0 <= 1e-9 or b1 - b0 <= 1e-9:
                continue
            size = np.zeros(3)
            size[[i, j, k]] = [a1 - a0, b1 - b0, 2 * h[k]]
            off = np.zeros(3)
            off[[i, j]] = [(a0 + a1) / 2, (b0 + b1) / 2]
            b = box(size, R=A, t=c + A @ off, r=piece.radius)
            if u == 1 and v == 1:
                patch = b
            else:
                rest.append(b)
    return rest, patch
