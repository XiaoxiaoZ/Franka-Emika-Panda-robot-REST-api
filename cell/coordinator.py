"""The cell coordinator: docs/cell_design.md section 3.8.

A pure state machine (no I/O): `request()` queues work, `tick()` returns the
motions to start, `arrived()` reports that a motion finished. A driver -- a
simulator in the tests, an HTTP client of the arm APIs later -- executes
the motions.

State
  res        Reservations over owners = arms + 'env' + 'obj:<name>'   (I1: compatible)
  tethers    per arm, a path home -> here and its sweep
             res[arm] = tether.region() ∪ placed objects it still answers for
  objects    take (merge, free) / attach (growth, checked) / detach (shrink, free)
             / release (split, once provably apart)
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
from .frames import Belief
from .sweep import Tether

ENV = "env"
OBJ = "obj:"
_PENDING = object()          # _try_grant: the plan is still being computed


class LayoutError(Exception):
    """Homes (and the environment) are not pairwise separated."""


class Arm:
    """What the cell needs from one arm: a home configuration, a sound
    Sweeper built from its contract, its (black-box) planner
    planner(q_from, q_to, obstacles) -> Path | None (obstacles in the cell
    frame), and optionally path_ok(path, obstacles) -> bool: the arm's own
    check (self-collision, limits, its private constraints) of a joint path
    the cell made up -- needed to contract tethers with straight shortcuts."""

    def __init__(self, name, home, sweeper, planner, path_ok=None):
        self.name, self.home = name, np.asarray(home, float)
        self.sweeper, self.planner, self.path_ok = sweeper, planner, path_ok


class Request:
    _ids = itertools.count(1)

    def __init__(self, arm, goal):
        self.id = next(Request._ids)
        self.arm, self.goal = arm, np.asarray(goal, float)
        self.ticket = None
        self.claim = None             # (Path, Swept) planned against the homes
        self.future = None            # background plan (parallel mode); verified before use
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
    def __init__(self, domain, arms, env=None, tighten=True, parallel_planning=False, objects=None):
        self.domain, self.tighten, self.parallel = domain, tighten, parallel_planning
        self._pool = None
        if parallel_planning:
            from concurrent.futures import ThreadPoolExecutor
            self._pool = ThreadPoolExecutor(max_workers=2 * len(arms), thread_name_prefix="cell-plan")
        self._maintained = set()                         # ids of tethers already contracted/tightened
        self._maint_job = None                           # (arm, tether, future) in parallel mode
        self.arms = {a.name: a for a in arms}
        if ENV in self.arms:
            raise ValueError(f"'{ENV}' is reserved")
        self.env = domain.empty() if env is None else env
        self.tethers = {n: Tether.at_home(a.home, a.sweeper) for n, a in self.arms.items()}
        self.home_regions = {n: t.region() for n, t in self.tethers.items()}
        self.objects = {}                                # object -> owner currently responsible
        self.held = {}                                   # arm -> {object: region} it carries or must still leave
        owned = {**self.home_regions, ENV: self.env}
        for name, reg in (objects or {}).items():
            owned[OBJ + name] = reg
            self.objects[name] = OBJ + name
        try:
            self.res = Reservations(domain, owned)
        except Conflict as e:
            raise LayoutError(f"homes/environment/objects overlap: {e}") from e
        self.busy = {}                                   # arm -> Motion
        self.local = {n: collections.deque() for n in self.arms}
        self.queue = []                                  # waiting, ticket order
        self.deferred = []                               # infeasible w.r.t. the current knowledge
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
        """Admit, grant, claim and yield. Returns the motions to start now.
        In parallel mode planning runs in the background: a request whose
        plan is not ready is simply skipped this tick (pending, not blocked).
        When nothing starts, idle arms' tethers are contracted (maintenance)."""
        started = []
        self._admit()
        if self.parallel:
            self._speculate()
        older_claims, older_sig = self.domain.empty(), ()
        for i, req in enumerate(list(self.queue)):
            if req.arm in self.busy:                     # being yielded right now
                if req.claim:
                    older_claims = self.domain.join(older_claims, req.claim[1].region())
                    older_sig += ((req.id, id(req.claim)),)
                continue
            m = self._try_grant(req, older_claims, head=(i == 0), older_sig=older_sig)
            if m is _PENDING:
                if req.claim:
                    older_claims = self.domain.join(older_claims, req.claim[1].region())
                    older_sig += ((req.id, id(req.claim)),)
                continue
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
        if not started:
            self._maintain()
        return started

    def close(self):
        if self._pool is not None:
            self._pool.shutdown(wait=False)

    def arrived(self, arm):
        """The motion of `arm` finished (the arm is at motion.path.end)."""
        m = self.busy.pop(arm)
        if m.kind == "retract":
            self.res = self.res.shrunk(arm, self._region_of(arm, m.tether))     # lemma 1
            self.tethers[arm] = m.tether
            for r in self.queue:                                   # start moved
                if r.arm == arm:
                    r.claim = None
            self.events.append(("retracted", arm))
        else:
            m.request.status = "done"
            self.events.append(("done", arm, m.request.id))
            # tether contraction happens off the critical path (_maintain) or on
            # demand (_yield_for), not here

    def refine_mount(self, name, measured):
        """Combine a new calibration of `name`'s placement with what the cell
        already knows, live. The truth lies in both bounds, so the belief
        becomes their meet (frames.Belief). Two ways to use it:

          tightest  every piece from the bound that grows it least: smallest,
                    sound, but maybe not inside the old regions -> installed
                    only if compatible (checked like a grant);
          monotone  otherwise: a later bound only where provably inside, a
                    pure shrink -> by lemma 1 no check (shrunk() raises
                    LawViolation if that were ever false).

        Bounds that contradict each other mean one of them is false: refused
        with LawViolation. Returns the installed belief."""
        arm = self.arms[name]
        met = Belief.of(arm.sweeper.mount).meet(measured)
        if met is None:
            raise LawViolation(f"calibration of {name} contradicts its previous bound: "
                               f"{arm.sweeper.mount} vs {measured}")
        for tight in (True, False):
            belief = met.with_mode(tight)
            sw = arm.sweeper.with_mount(belief)
            tether = Tether(self.tethers[name].path, sw(self.tethers[name].path))
            try:
                res = self.res.with_region(name, self._region_of(name, tether)) if tight \
                    else self.res.shrunk(name, self._region_of(name, tether))
            except Conflict:
                continue
            break
        arm.sweeper, self.res, self.tethers[name] = sw, res, tether
        self.home_regions[name] = sw.point(arm.home)
        m = self.busy.get(name)
        if m is not None and m.kind == "retract":
            m.tether = Tether(m.tether.path, sw(m.tether.path))
        for r in self.queue:
            if r.arm == name and r.claim:
                r.claim = (r.claim[0], sw(r.claim[0]))
        self.events.append(("refine", name, "tightest" if belief.tight else "monotone",
                            round(belief.best.e_t, 4), round(belief.best.e_r, 5)))
        # Feasibility is monotone in knowledge: smaller regions can only make
        # more requests plannable, so give the deferred ones another chance.
        for r in self.deferred:
            r.status, r.claim, r.tried = "pending", None, None
            self.local[r.arm].append(r)
            self.events.append(("retry", r.arm, r.id))
        self.deferred = []
        return belief

    # ---- objects: take, attach, detach, release --------------------------------------

    def take(self, arm, obj):
        """Ownership transfer obj -> arm (Reservations.merge: no check). From
        now on the arm may touch the object; everybody else still avoids it."""
        owner = self.objects[obj]
        if owner == arm:
            return
        if owner != OBJ + obj:
            raise LawViolation(f"{obj} is held by {owner}")
        self.held.setdefault(arm, {})[obj] = self.res[owner]
        self.res = self.res.merge(arm, owner)
        self.objects[obj] = arm
        self.events.append(("take", arm, obj))

    def _region_of(self, arm, tether=None):
        """The arm's tether plus every placed object it must still answer for."""
        t = self.tethers[arm] if tether is None else tether
        regs = [t.region()] + [r for r in self.held.get(arm, {}).values() if r is not None]
        return join_all(self.domain, regs)

    def _object_regions(self, except_arm=None):
        """Every object resting somewhere: free ones and placed ones an arm
        still answers for (claims must avoid them: retraction does not move them)."""
        regs = [self.res[o] for o in self.res.owners() if str(o).startswith(OBJ)]
        regs += [r for a, h in self.held.items() if a != except_arm for r in h.values() if r is not None]
        return regs

    def attach(self, arm, obj, sweeper):
        """The arm's geometry now includes `obj` (`sweeper` describes it):
        re-sweep the whole tether -- retracting carries the object along --
        a GROWTH, so it is checked like a grant. Raises Conflict (nothing
        changed) if it does not fit yet."""
        if self.objects.get(obj) != arm:
            raise LawViolation(f"{arm} must take {obj} before attaching it")
        if arm in self.busy:
            raise LawViolation(f"{arm} is moving")
        t = self.tethers[arm]
        new = Tether(t.path, sweeper(t.path))
        held = {o: r for o, r in self.held[arm].items() if o != obj}     # now part of the geometry
        res = self.res.with_region(arm, join_all(self.domain, [new.region()] + list(held.values())))
        self.res, self.tethers[arm] = res, new
        self.held[arm] = {**held, obj: None}
        self.arms[arm].sweeper = sweeper
        self.home_regions[arm] = sweeper.point(self.arms[arm].home)
        for r in self.queue:
            if r.arm == arm:
                r.claim, r.tried = None, None
        self._maintained.discard(id(t))
        self.events.append(("attach", arm, obj))

    def detach(self, arm, obj, sweeper, placed):
        """The arm let go of `obj`, which now rests in `placed` (cell frame);
        `sweeper` describes the arm without it. The tether is re-swept with the
        smaller geometry -- but the arm stays responsible for `placed` until
        it has provably left it (release happens in maintenance)."""
        if self.held.get(arm, {}).get(obj, 0) is not None:
            raise LawViolation(f"{arm} does not carry {obj}")
        t = self.tethers[arm]
        new = Tether(t.path, sweeper(t.path))
        self.held[arm][obj] = placed
        self.tethers[arm] = new
        self.arms[arm].sweeper = sweeper
        self.home_regions[arm] = sweeper.point(self.arms[arm].home)
        # g ⊆ g' gives sweep_g ⊆ sweep_g'; `placed` lies inside the old last
        # segment's sweep: a shrink (lemma 1) -- shrunk() would raise otherwise
        self.res = self.res.shrunk(arm, self._region_of(arm))
        self.events.append(("detach", arm, obj))

    def _try_release(self, arm):
        """Hand placed objects back to their own owner once the arm's region
        (tether + other held things) is provably apart from them."""
        for obj, placed in list(self.held.get(arm, {}).items()):
            if placed is None:
                continue
            rest_held = [r for o, r in self.held[arm].items() if o != obj and r is not None]
            rest = join_all(self.domain, [self.tethers[arm].region()] + rest_held)
            try:
                self.res = self.res.split(arm, rest, OBJ + obj, placed)
            except Conflict:
                continue
            del self.held[arm][obj]
            self.objects[obj] = OBJ + obj
            self.events.append(("release", arm, obj))

    # ---- rules ----------------------------------------------------------------------

    def _speculate(self):
        """Start background plans (parallel mode), never waiting for them:
          - each waiting request of an idle arm, from where the arm is, unless
            nothing it must avoid changed since its last failed attempt;
          - the next request of an arm that is still MOVING, from where its
            motion will end (pipelining: the plan is ready on arrival).
        A plan is only a proposal: it is swept and checked by the algebra
        before anything is granted, so planning against a slightly stale
        picture can cost a retry but never safety."""
        older, sig = self.domain.empty(), ()
        for i, req in enumerate(self.queue):
            n = req.arm
            if n not in self.busy and req.future is None and not (i == 0 and req.claim is not None) \
                    and req.tried != self._seen(n, sig):
                req.future = self._pool.submit(self.arms[n].planner, self.tethers[n].here, req.goal,
                                               self.domain.join(self.res.others(n), older))
            if req.claim is not None:
                older = self.domain.join(older, req.claim[1].region())
                sig += ((req.id, id(req.claim)),)
        for n, m in self.busy.items():
            if m.kind == "move" and self.local[n] and self.local[n][0].future is None:
                req = self.local[n][0]
                req.future = self._pool.submit(self.arms[n].planner, m.path.end, req.goal,
                                               self.domain.join(self.res.others(n), older))
                self.events.append(("prefetch", n, req.id))

    def _maintain(self):
        """Idle time: contract (or tighten) the tether of one idle arm that
        has not been looked at since it last changed. In parallel mode the
        candidate is computed in the background and only verified and
        installed here (it must still be this arm's tether, stay clear of
        every waiting claim, and be compatible)."""
        for n in self.arms:
            if n not in self.busy and self.held.get(n):
                self._try_release(n)
        if not self.tighten:
            return
        if self._maint_job is not None:
            n, t, f = self._maint_job
            if not f.done():
                return
            self._maint_job = None
            try:
                new = f.result()
            except Exception:
                new = None
            if new is not None and n not in self.busy and self.tethers[n] is t:
                self._install_contraction(n, t, new)
            return
        for n in self.arms:
            t = self.tethers[n]
            if n in self.busy or id(t) in self._maintained or t.path.n_segments <= 1:
                continue
            self._maintained.add(id(t))
            if self.parallel and self.arms[n].path_ok is not None:
                self._maint_job = (n, t, self._pool.submit(self._contraction_candidate, n, t,
                                                           self.res.others(n), None))
            elif not self._contract(n):
                self._tighten(n)
            return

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

    def _seen(self, n, older_sig):
        """What a request of arm n must avoid, as a cheap signature."""
        return (tuple((o, id(r)) for o, r in sorted(self.res._m.items(), key=lambda kv: str(kv[0])) if o != n),
                older_sig, tuple(self.tethers[n].here))

    def _try_grant(self, req, older_claims, head, older_sig=()):
        n, arm = req.arm, self.arms[req.arm]
        here = self.tethers[n].here
        if head and req.claim is not None:               # the yields may have cleared the way
            return self._grant(req, *req.claim)
        # Event-driven: re-plan only if what this request must avoid changed since
        # its last failed attempt (others' regions, older claims, its own start).
        seen = self._seen(n, older_sig)
        if req.tried == seen:
            return None
        if self.parallel:
            f = req.future
            if f is None or not f.done():
                return _PENDING                          # planning in the background
            req.future = None
            try:
                path = f.result()
            except Exception:
                path = None
            if path is not None and not np.allclose(path.start, here, atol=1e-6):
                return _PENDING                          # planned from a stale start: replan
        else:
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
        homes = join_all(self.domain, [r for o, r in self.home_regions.items() if o != n] + [self.env]
                         + self._object_regions(except_arm=n))
        path = arm.planner(here, req.goal, homes)
        if path is not None:
            swept = arm.sweeper(path)
            if self.domain.separated(swept.region(), homes):
                req.claim = (path, swept)
                return True
        req.status = "infeasible"                        # not reachable even with everyone home
        self.queue.remove(req)
        self.deferred.append(req)
        self.events.append(("infeasible", n, req.id))
        return False

    def _yield_for(self, arm, claim_region):
        out = []
        for j in self.res.blockers(arm, claim_region):
            if j == ENV or str(j).startswith(OBJ):
                raise LawViolation("a claim was verified against the environment and the objects")
            if j in self.busy:
                continue                                 # finishes first, then yields
            if self._contract(j, avoid=claim_region):    # a yield without moving
                self.events.append(("yield_by_contraction", j, arm))
                continue
            k = self.tethers[j].longest_prefix_separated(self.domain, claim_region)
            if k is None:
                raise LawViolation(f"claim of {arm} overlaps the home of {j}")
            tether, back = self.tethers[j].retract_to(k)
            m = Motion(j, back, "retract", tether=tether)
            self.busy[j] = m
            self.events.append(("yield", j, arm, k))
            out.append(m)
        return out

    @staticmethod
    def _size(tether):
        """Cheap size proxy (only used to choose, never for safety): summed
        bounding-box volumes of the per-segment regions (cached)."""
        regs = (tether.swept.at_start,) + tether.swept.segments
        return sum(float(np.prod(hi - lo)) for lo, hi in (r.bounds() for r in regs if not r.is_empty()))

    def _contraction_candidate(self, n, t, others, avoid):
        """A shorter tether for arm n: its first k segments, then straight
        from waypoint k to here. The prefix's sweep is reused (functor:
        sweep(prefix) = prefix(sweep)); only the shortcut is swept, and the
        arm checks it (path_ok). k = 0 (straight from home) first. Returns a
        Tether or None; changes nothing (safe to run in the background)."""
        from .sweep import Path
        arm = self.arms[n]
        if arm.path_ok is None or t.path.n_segments <= 1:
            return None
        size, W = self._size(t), t.path.waypoints
        for k in sorted({0, t.path.n_segments // 2}):
            if k >= t.path.n_segments - 1:
                continue
            line = Path([W[k], t.here])
            new = Tether(t.path.prefix(k).then(line), t.swept.prefix(k).then(arm.sweeper(line)))
            if avoid is None and self._size(new) >= size:
                continue
            if avoid is not None and not self.domain.separated(new.region(), avoid):
                continue
            if not self.domain.separated(new.region(), others):
                continue
            if arm.path_ok(line, others):
                return new
        return None

    def _install_contraction(self, n, t, new):
        """Verify against the CURRENT state and install."""
        claims = join_all(self.domain, [r.claim[1].region() for r in self.queue if r.claim and r.arm != n])
        reg = new.region()
        if not self.domain.separated(reg, claims):          # never into space promised to a waiting request
            return False
        try:
            self.res = self.res.with_region(n, self._region_of(n, new))
        except Conflict:
            return False
        self.tethers[n] = new
        self.events.append(("contract", n, int(new.path.n_segments), int(t.path.n_segments)))
        return True

    def _contract(self, n, avoid=None):
        """Synchronous contraction (on demand, or without a thread pool)."""
        t = self.tethers[n]
        new = self._contraction_candidate(n, t, self.res.others(n), avoid)
        return new is not None and self._install_contraction(n, t, new)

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
            self.res = self.res.with_region(n, self._region_of(n, new))
        except Conflict:
            return
        self.tethers[n] = new
        self.events.append(("tighten", n, path.n_segments))
