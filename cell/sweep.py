"""Paths, sweeps and tethers: docs/cell_design.md sections 3.3 and 3.8.

Path      a morphism q0 -> q1 of the path groupoid of one arm: a piecewise
          linear joint path. Composition `p.then(q)`, inverse `p.inverse()`,
          identity `Path.identity(q)`, prefixes.

Swept     the image of a Path under the sweep functor, kept *per segment*
          so that the functor laws hold structurally:
              sweep(p ; q)   = sweep(p) ++ sweep(q)
              sweep(p⁻¹)     = reverse(sweep(p))
              sweep(prefix)  = prefix(sweep)
          and `region()` folds it into the semilattice with join. Because
          join is idempotent, sweep(p⁻¹) and sweep(p) denote the same space:
          walking a path backwards never needs more room.

Sweeper   computes sound sweeps from an arm's contract: geometry(q)
          (a sound over-approximation, law L1), the Lipschitz constant L
          (m of point travel per rad of joint motion, inf-norm) and the
          tracking error eps. Sampling every segment so that consecutive
          samples are <= h apart (inf-norm) and inflating by L*h/2 + eps
          covers every configuration the arm can actually pass through.

Tether    an arm's reservation is always the sweep of a path from its home
          to where it is now. Retracting along the tether stays inside the
          arm's own region, so it is always possible and needs nobody's
          permission -- the basis of deadlock freedom.
"""
import math

import numpy as np

from . import region as rg

_ATOL = 1e-9


class Path:
    """Piecewise-linear joint path through waypoints (n >= 1 rows)."""
    __slots__ = ("waypoints",)

    def __init__(self, waypoints):
        w = np.array(waypoints, dtype=float)
        if w.ndim == 1:
            w = w[None, :]
        if w.ndim != 2 or w.shape[0] < 1 or not np.all(np.isfinite(w)):
            raise ValueError("a path needs >= 1 finite waypoint")
        w.setflags(write=False)
        self.waypoints = w

    @staticmethod
    def identity(q):
        return Path([q])

    @property
    def start(self):
        return self.waypoints[0]

    @property
    def end(self):
        return self.waypoints[-1]

    @property
    def n_segments(self):
        return len(self.waypoints) - 1

    def then(self, other):
        """Composition self ; other (self first). Ends must meet."""
        if not np.allclose(self.end, other.start, atol=1e-6):
            raise ValueError("paths do not compose: end != start")
        return Path(np.vstack([self.waypoints, other.waypoints[1:]]))

    def inverse(self):
        return Path(self.waypoints[::-1])

    def prefix(self, k):
        """The first k segments (k = 0 gives the identity at the start)."""
        return Path(self.waypoints[:k + 1])

    def suffix(self, k):
        """Everything after the first k segments, so prefix(k).then(suffix(k)) == self."""
        return Path(self.waypoints[k:])

    def __eq__(self, other):
        return (isinstance(other, Path) and self.waypoints.shape == other.waypoints.shape
                and np.allclose(self.waypoints, other.waypoints, atol=_ATOL))

    def __repr__(self):
        return f"Path({self.n_segments} segments)"


class Swept:
    """Per-segment sweep of a Path: `at_start` covers the start configuration,
    segment k covers every configuration on segment k (including both ends)."""
    __slots__ = ("at_start", "segments")

    def __init__(self, at_start, segments=()):
        self.at_start, self.segments = at_start, tuple(segments)

    def then(self, other):
        return Swept(self.at_start, self.segments + other.segments)

    def inverse(self):
        start = self.segments[-1] if self.segments else self.at_start
        return Swept(start, self.segments[::-1])

    def prefix(self, k):
        return Swept(self.at_start, self.segments[:k])

    def suffix(self, k):
        start = self.segments[k - 1] if k > 0 else self.at_start
        return Swept(start, self.segments[k:])

    def region(self):
        return rg.join_all((self.at_start,) + self.segments)

    def __len__(self):
        return len(self.segments)


class Sweeper:
    """Sound sweeps for one arm, in the cell frame.

    geometry(q) -> Region in the arm's base frame (contract law L1);
    mount = (R, t) places the base in the cell; lipschitz L and tracking
    error eps come from the arm's declared contract (law L7); h is the
    sampling step in rad (inf-norm)."""

    def __init__(self, geometry, lipschitz, tracking_eps=0.0, h=0.05,
                 mount=(np.eye(3), np.zeros(3)), mount_error_m=0.0):
        if lipschitz < 0 or tracking_eps < 0 or h <= 0 or mount_error_m < 0:
            raise ValueError("bad sweeper constants")
        self.geometry, self.L, self.eps, self.h = geometry, lipschitz, tracking_eps, h
        self.R, self.t = np.asarray(mount[0], float), np.asarray(mount[1], float)
        self.mount_error = mount_error_m

    def _at(self, q):
        return self.geometry(np.asarray(q, float)).transformed(self.R, self.t)

    def point(self, q):
        """Every configuration within the tracking error of q."""
        return self._at(q).inflate(self.eps + self.mount_error)

    def segment(self, q0, q1):
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
        span = float(np.max(np.abs(q1 - q0))) if q0.size else 0.0
        n = max(1, int(math.ceil(span / self.h)))
        step = span / n
        samples = [self._at(q0 + (q1 - q0) * (i / n)) for i in range(n + 1)]
        return rg.join_all(samples).inflate(self.L * step / 2 + self.eps + self.mount_error)

    def __call__(self, path):
        w = path.waypoints
        return Swept(self.point(w[0]), [self.segment(w[i], w[i + 1]) for i in range(len(w) - 1)])


class Tether:
    """Path from home to the current configuration, with its sweep.
    Invariant: the arm's reservation is (a superset of) swept.region()."""
    __slots__ = ("path", "swept")

    def __init__(self, path, swept):
        if len(swept) != path.n_segments:
            raise ValueError("sweep does not match path")
        self.path, self.swept = path, swept

    @staticmethod
    def at_home(home, sweeper):
        p = Path.identity(home)
        return Tether(p, sweeper(p))

    @property
    def home(self):
        return self.path.start

    @property
    def here(self):
        return self.path.end

    def extended(self, path, swept):
        """Tether after moving along `path` (which must start here)."""
        return Tether(self.path.then(path), self.swept.then(swept))

    def region(self):
        return self.swept.region()

    def retract_to(self, k):
        """(new tether, path to execute): go back to the end of segment k."""
        return (Tether(self.path.prefix(k), self.swept.prefix(k)),
                self.path.suffix(k).inverse())

    def longest_prefix_separated(self, domain, other):
        """Largest k such that the first k segments (with home) are separated
        from `other`, or None if even home is not."""
        acc = self.swept.at_start
        if not domain.separated(acc, other):
            return None
        k = 0
        for seg in self.swept.segments:
            if not domain.separated(seg, other):
                break
            k += 1
        return k
