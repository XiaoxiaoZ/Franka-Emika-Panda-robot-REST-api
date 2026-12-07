"""The cell coordinator: docs/cell_design.md section 3.8.

A pure state machine (no I/O): `request()` queues work, `tick()` returns the
motions to start, `arrived()` reports that a motion finished. A driver -- a
simulator in the tests, an HTTP client of the arm APIs later -- executes
the motions.

State
  res        Reservations over owners = arms + 'env'      (I1: compatible)
  tethers    per arm, a path home -> here and its sweep    (res[arm] = tether.region())
  queue      waiting requests in ticket order

Rules, each a one-liner over the algebra
  grant      res := res.with_region(arm, tether.then(path).region)   -- a defined product or nothing
  no overtaking
             a younger request must be separated from the *claims* of all older
             waiting requests (independence in the trace monoid)
  claim      a blocked request plans as if every other arm were at home; that
             plan is its claim
  yield      the oldest request makes each idle arm in its way retract along its
             tether to the longest prefix separated from the claim
             (inside that arm's own region: needs nobody's permission)
  tighten    after a move, replace the tether by a fresh path home -> here if it
             is compatible (keeps reservations from growing without bound)

Guarantees (proof sketches in the design doc)
  safety     every motion lies inside its owner's region and regions are
             pairwise separated
  no lock deadlock
             grants are atomic: a request holds nothing while it waits
  no starvation, no geometric deadlock
             the oldest request is never overtaken by a conflicting one, and
             every arm in its way can always retract (at worst to home, and
             the claim was planned against the homes)
"""
import collections
import itertools

import numpy as np

from .algebra import Conflict, LawViolation, Reservations, join_all
from .sweep import Tether

ENV = "env"


class LayoutError(Exception):
    """Homes (and the environment) are not pairwise separated."""


class Arm:
    """What the cell needs from one arm: a home configuration, a sound
    Sweeper built from its contract, and its (black-box) planner
    planner(q_from, q_to, obstacles) -> Path | None, obstacles in the cell frame."""

    def __init__(self, name, home, sweeper, planner):
        self.name, self.home = name, np.asarray(home, float)
        self.sweeper, self.planner = sweeper, planner


class Request:
    _ids = itertools.count(1)

    def __init__(self, arm, goal):
        self.id = next(Request._ids)
        self.arm, self.goal = arm, np.asarray(goal, float)
        self.ticket = None
        self.claim = None             # (Path, Swept) planned against the homes
        self.tried = None             # what the world looked like at the last failed attempt
        self.status = "pending"       # pending | waiting | moving | done | infeasible

    def __repr__(self):
        return f"Request#{self.id}({self.arm}, ticket={self.ticket}, {self.status})"


class Motion:
    def __init__(self, arm, path, kind, request=None, tether=None):
        self.arm, self.path, self.kind = arm, path, kind      # kind: move | retract
        self.request, self.tether = request, tether            # tether after arrival

    def __repr__(self):
        return f"Motion({self.arm}, {self.kind}, {self.path.n_segments} seg)"


class Cell:
    def __init__(self, domain, arms, env=None, tighten=True):
        self.domain, self.tighten = domain, tighten
        self.arms = {a.name: a for a in arms}
        if ENV in self.arms:
            raise ValueError(f"'{ENV}' is reserved")
        self.env = domain.empty() if env is None else env
        self.tethers = {n: Tether.at_home(a.home, a.sweeper) for n, a in self.arms.items()}
        self.home_regions = {n: t.region() for n, t in self.tethers.items()}
        try:
            self.res = Reservations(domain, {**self.home_regions, ENV: self.env})
        except Conflict as e:
            raise LayoutError(f"homes/environment overlap: {e}") from e
        self.busy = {}                                   # arm -> Motion
        self.local = {n: collections.deque() for n in self.arms}
        self.queue = []                                  # waiting, ticket order
        self._tickets = itertools.count(1)
        self.events = []                                 # (kind, details) for logs/tests

    # ---- interface for the driver ------------------------------------------------

    def request(self, arm, goal):
        r = Request(arm, goal)
        self.local[arm].append(r)
        return r

    def here(self, arm):
        """Configuration of an idle arm (None while it moves)."""
        return None if arm in self.busy else self.tethers[arm].here

    def idle(self):
        return not self.busy and not self.queue and not any(self.local.values())

    def tick(self):
        """Admit, grant, claim and yield. Returns the motions to start now."""
        started = []
        self._admit()
        older_claims, older_sig = self.domain.empty(), ()
        for i, req in enumerate(list(self.queue)):
            if req.arm in self.busy:                     # being yielded right now
                if req.claim:
                    older_claims = self.domain.join(older_claims, req.claim[1].region())
                    older_sig += ((req.id, id(req.claim)),)
                continue
            m = self._try_grant(req, older_claims, head=(i == 0), older_sig=older_sig)
            if m:
                started.append(m)
                continue
            if not self._ensure_claim(req):
                continue
            claim_region = req.claim[1].region()
            older_claims = self.domain.join(older_claims, claim_region)
            older_sig += ((req.id, id(req.claim)),)
            if i == 0:
                started.extend(self._yield_for(req.arm, claim_region))
        return started

    def arrived(self, arm):
        """The motion of `arm` finished (the arm is at motion.path.end)."""
        m = self.busy.pop(arm)
        if m.kind == "retract":
            self.res = self.res.shrunk(arm, m.tether.region())     # lemma 1
            self.tethers[arm] = m.tether
            for r in self.queue:                                   # start moved
                if r.arm == arm:
                    r.claim = None
            self.events.append(("retracted", arm))
        else:
            m.request.status = "done"
            self.events.append(("done", arm, m.request.id))
            if self.tighten:
                self._tighten(arm)

    # ---- rules ----------------------------------------------------------------------

    def _admit(self):
        waiting = {r.arm for r in self.queue}
        for n, q in self.local.items():
            if q and n not in self.busy and n not in waiting:
                r = q.popleft()
                r.ticket, r.status = next(self._tickets), "waiting"
                self.queue.append(r)

    def _grant(self, req, path, swept):
        n = req.arm
        new = self.tethers[n].extended(path, swept)
        try:
            self.res = self.res.extended(n, swept.region())     # only the new part is checked
        except Conflict:
            return None
        self.tethers[n] = new
        self.queue.remove(req)
        req.status = "moving"
        m = Motion(n, path, "move", request=req)
        self.busy[n] = m
        self.events.append(("grant", n, req.id, req.ticket))
        return m

    def _try_grant(self, req, older_claims, head, older_sig=()):
        n, arm = req.arm, self.arms[req.arm]
        here = self.tethers[n].here
        if head and req.claim is not None:               # the yields may have cleared the way
            return self._grant(req, *req.claim)
        # Event-driven: re-plan only if what this request must avoid changed since
        # its last failed attempt (others' regions, older claims, its own start).
        seen = (tuple((o, id(r)) for o, r in sorted(self.res._m.items(), key=lambda kv: str(kv[0])) if o != n),
                older_sig, tuple(here))
        if req.tried == seen:
            return None
        obstacles = self.domain.join(self.res.others(n), older_claims)
        path = arm.planner(here, req.goal, obstacles)
        if path is None or not np.allclose(path.start, here, atol=1e-6) \
                or not np.allclose(path.end, req.goal, atol=1e-6):
            req.tried = seen
            return None
        swept = arm.sweeper(path)                        # our own sweep, not the planner's word
        if not self.domain.separated(swept.region(), older_claims):
            req.tried = seen
            return None
        m = self._grant(req, path, swept)
        if m is None:
            req.tried = seen
        return m

    def _ensure_claim(self, req):
        if req.claim is not None:
            return True
        n, arm = req.arm, self.arms[req.arm]
        here = self.tethers[n].here
        homes = join_all(self.domain, [r for o, r in self.home_regions.items() if o != n] + [self.env])
        path = arm.planner(here, req.goal, homes)
        if path is not None:
            swept = arm.sweeper(path)
            if self.domain.separated(swept.region(), homes):
                req.claim = (path, swept)
                return True
        req.status = "infeasible"                        # not reachable even with everyone home
        self.queue.remove(req)
        self.events.append(("infeasible", n, req.id))
        return False

    def _yield_for(self, arm, claim_region):
        out = []
        for j in self.res.blockers(arm, claim_region):
            if j == ENV:
                raise LawViolation("a claim was verified against the environment")
            if j in self.busy:
                continue                                 # finishes first, then yields
            k = self.tethers[j].longest_prefix_separated(self.domain, claim_region)
            if k is None:
                raise LawViolation(f"claim of {arm} overlaps the home of {j}")
            tether, back = self.tethers[j].retract_to(k)
            m = Motion(j, back, "retract", tether=tether)
            self.busy[j] = m
            self.events.append(("yield", j, arm, k))
            out.append(m)
        return out

    def _tighten(self, n):
        arm, t = self.arms[n], self.tethers[n]
        if t.path.n_segments <= 1:
            return
        claims = join_all(self.domain, [r.claim[1].region() for r in self.queue if r.claim])
        avoid = self.domain.join(self.res.others(n), claims)     # tightening must not overtake either
        path = arm.planner(t.home, t.here, avoid)
        if path is None or not np.allclose(path.start, t.home, atol=1e-6) \
                or not np.allclose(path.end, t.here, atol=1e-6) \
                or path.n_segments >= t.path.n_segments:
            return
        new = Tether(path, arm.sweeper(path))
        if not self.domain.separated(new.region(), claims):
            return
        try:
            self.res = self.res.with_region(n, new.region())
        except Conflict:
            return
        self.tethers[n] = new
        self.events.append(("tighten", n, path.n_segments))
