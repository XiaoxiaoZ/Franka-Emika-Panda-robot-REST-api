"""The cell coordinator: docs/cell_design.md section 3.8.

A pure state machine (no I/O): `request()` queues work, `tick()` returns the
motions to start, `arrived()` reports that a motion finished. A driver -- a
simulator in the tests, an HTTP client of the arm APIs later -- executes
the motions.

State
  res        Reservations over owners = arms + 'env' + 'obj:<name>'   (I1: well-defined)
             interference: arms with everything, static owners never with each other
  tethers    per arm, a path home -> here and its sweep;  res[arm] = tether.region()
  objects    take = relax (arm ⋈ part)  free;  attach = part region -> ∅ (free) and
             re-sweep the tether with the part (checked);  detach = part region :=
             where it rests (free: inside the arm's region);  release = restore
             (arm ⋈ part), checking that one pair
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
SCENE = "scene:"
CONTACT = "contact:"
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
    def __init__(self, domain, arms, env=None, tighten=True, parallel_planning=False, objects=None,
                 contact_margin=0.03, claim_attempts=1):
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
        self.scene = {}                                  # ns -> {"version", "new", "acks", "pending"}
        self.stranded = set()                            # arms whose tether no longer reaches home
        self.quarantined = {}                            # arm -> scene owners it is too close to (frozen)
        self.pinned = set()                              # arms in a critical step: never asked to yield
        self._pending_starts = []                        # motions decided outside tick(), handed out by it
        self.objects = {}                                # object -> arm that took it, or None
        self.patches = {}                                # object -> [(contact owner, support owner)]
        self.put_down = set()                            # objects detached, waiting to be released
        self.contact_margin = contact_margin
        self.claim_attempts = claim_attempts           # a randomized planner may fail by chance
        self._patch_seq = 0
        self.carrying = {}                               # arm -> object attached to it
        owned = {**self.home_regions, ENV: self.env}
        for name, reg in (objects or {}).items():
            owned[OBJ + name] = reg
            self.objects[name] = None
        arm_names = set(self.arms)

        def interferes(a, b):                            # static things never keep apart from each other
            return a in arm_names or b in arm_names
        try:
            self.res = Reservations(domain, owned, interferes=interferes)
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
        started, self._pending_starts = list(self._pending_starts), []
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
            self.res = self.res.shrunk(arm, m.tether.region())     # lemma 1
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
                res = self.res.with_region(name, tether.region()) if tight \
                    else self.res.shrunk(name, tether.region())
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
        self._retry_deferred()
        return belief

    def _retry_deferred(self):
        """Feasibility is antitone in what is in the way: smaller regions
        (sharper calibration, a scanned object gone) can only make more
        requests plannable, so give the deferred ones another chance."""
        for r in self.deferred:
            r.status, r.claim, r.tried = "pending", None, None
            self.local[r.arm].append(r)
            self.events.append(("retry", r.arm, r.id))
        self.deferred = []

    # ---- scanned scene: one update, every arm ------------------------------------------
    #
    # A namespace of scanned objects is one static owner 'scene:<ns>'. Arms
    # see an update at different moments, so while it propagates the cell
    # treats the namespace as OLD ∪ NEW: whichever version an arm has, it is
    # inside that join. When every arm has acknowledged, it shrinks to NEW
    # (lemma 1: free). Growing to OLD ∪ NEW is checked against the arms --
    # but the scan is reality, so a conflict is never a refusal: a moving
    # arm in the way is stopped (driver: stop, then halted()), an idle arm
    # gets a new tether that avoids the objects, or is stranded at where it
    # is. Until that is resolved, no grant may enter OLD ∪ NEW.

    def update_scene(self, ns, region):
        """New content of namespace `ns` (cell frame). Returns
        {"version", "stop": [arms the driver must stop now], "stranded": [...]}"""
        owner = SCENE + ns
        st = self.scene.setdefault(ns, {"version": 0, "new": None, "acks": set(), "pending": None})
        if owner not in self.res:                                 # a new owner with ∅: free
            self.res = self.res._new({**self.res._m, owner: self.domain.empty()})
        old = self.res[owner]
        st["version"] += 1
        st["new"], st["acks"] = region, set()
        st["pending"] = self.domain.join(old, region)            # OLD ∪ NEW while it propagates
        self.events.append(("scene", ns, st["version"]))
        out = self._settle_scene(ns)
        out["version"] = st["version"]
        return out

    def ack_scene(self, ns, version, arm):
        """Arm `arm` has version `version` of namespace `ns` in its own scene."""
        st = self.scene[ns]
        if version != st["version"]:
            return
        st["acks"].add(arm)
        self._maybe_commit(ns)

    def _settle_scene(self, ns):
        """Install OLD ∪ NEW if no arm is in the way; resolve idle arms that are."""
        st = self.scene[ns]
        owner, T = SCENE + ns, st["pending"]
        stop, stranded = [], []
        for a in [o for o in self.res.blockers(owner, T) if o in self.arms]:
            if a in self.busy:
                stop.append(a)
            elif not self._retether_around(a, T):
                stranded.append(a)
                if self.res.blockers(owner, T).count(a):
                    # the scan reaches where the arm STANDS: reality cannot be
                    # refused and the arm cannot get away by itself. Quarantine:
                    # relax (arm ⋈ scene) -- lemma 3, free -- and freeze the arm
                    # (no grants, never asked to yield) until restore() succeeds.
                    self.res = self.res.relax(a, owner)
                    self.quarantined.setdefault(a, set()).add(owner)
                    self.events.append(("quarantine", a, ns))
        if not stop:
            try:
                self.res = self.res.with_region(owner, T)
                st["pending_installed"] = True
                self._maybe_commit(ns)
            except Conflict as e:
                raise LawViolation(f"scan {ns} still conflicts with {e.blockers}") from e
        for a in stranded:
            self.events.append(("stranded", a, ns))
        return {"stop": stop, "stranded": stranded}

    def _maybe_commit(self, ns):
        st = self.scene[ns]
        if st.get("pending_installed") and st["acks"] >= set(self.arms):
            self.res = self.res.shrunk(SCENE + ns, st["new"], why="NEW ⊆ OLD ∪ NEW")
            st["pending"], st["pending_installed"] = None, False
            self.events.append(("scene_committed", ns, st["version"]))
            self._retry_deferred()

    def _pending_scenes(self):
        return join_all(self.domain, [st["pending"] for st in self.scene.values() if st.get("pending") is not None])

    def _retether_around(self, a, T):
        """Give idle arm `a` a tether that avoids T: keep the longest prefix of
        its tether that is clear of T and plan from there to here (shorter
        than from home, so likelier to succeed); else from home. If neither
        works the arm is STRANDED: its tether shrinks to where it is. A
        stranded arm cannot retract, so for everybody else it counts as a
        static obstacle (claims avoid it, it is never asked to yield) until
        maintenance finds it a way home again."""
        arm, t = self.arms[a], self.tethers[a]
        avoid = self.domain.join(self.res.others(a), T)
        k = t.longest_prefix_separated(self.domain, T)
        for start in ([] if k is None else [k]) + ([0] if k != 0 else []):
            prefix = Tether(t.path.prefix(start), t.swept.prefix(start))
            if start == t.path.n_segments:
                new = prefix
            else:
                path = arm.planner(prefix.here, t.here, avoid)
                if path is None or not np.allclose(path.start, prefix.here, atol=1e-6) \
                        or not np.allclose(path.end, t.here, atol=1e-6):
                    continue
                new = prefix.extended(path, arm.sweeper(path))
            if self.domain.separated(new.region(), T) and not self.res.blockers(a, new.region()):
                self.res = self.res.with_region(a, new.region())
                self.tethers[a] = new
                self.events.append(("retether", a, start))
                return True
        self._strand(a)
        return False

    def pin(self, arm):
        """The arm is in a step it must not be pulled out of (e.g. between
        reaching a grasp and attaching the part). Like a stranded arm it then
        counts as a static obstacle for other requests' claims and is never
        asked to yield -- the no-deadlock argument holds as long as pins are
        temporary."""
        self.pinned.add(arm)
        for r in self.queue:
            if r.arm != arm:
                r.claim = None                        # claims assumed it could yield

    def unpin(self, arm):
        self.pinned.discard(arm)
        for r in self.queue:
            r.claim = None
        self._retry_deferred()                        # fewer obstacles: try again

    def _strand(self, a):
        from .sweep import Path
        arm, t = self.arms[a], self.tethers[a]
        here = Path.identity(t.here)
        new = Tether(here, arm.sweeper(here))
        self.res = self.res.shrunk(a, new.region())
        self.tethers[a] = new
        self.stranded.add(a)
        for r in self.queue:                              # claims assumed it could go home
            r.claim = None
        self.events.append(("stranded", a))

    def _unstrand(self, a):
        """Maintenance: a way home for a stranded arm (checked like a grant,
        and clear of every waiting claim)."""
        arm, t = self.arms[a], self.tethers[a]
        path = arm.planner(arm.home, t.here, self.domain.join(self.res.others(a), self._pending_scenes()))
        if path is None or not np.allclose(path.start, arm.home, atol=1e-6) \
                or not np.allclose(path.end, t.here, atol=1e-6):
            return False
        new = Tether(path, arm.sweeper(path))
        claims = join_all(self.domain, [r.claim[1].region() for r in self.queue if r.claim and r.arm != a])
        if not self.domain.separated(new.region(), self.domain.join(claims, self._pending_scenes())):
            return False
        try:
            self.res = self.res.with_region(a, new.region())
        except Conflict:
            return False
        self.tethers[a] = new
        self.stranded.discard(a)
        self.events.append(("unstranded", a))
        return True

    def halted(self, arm, q):
        """The driver stopped `arm`'s motion; it stands at q. Cut the tether
        there (the part beyond q was never travelled), put an interrupted
        request back at the front, and settle pending scene updates."""
        from .sweep import Path
        m = self.busy.pop(arm)
        t, sw = self.tethers[arm], self.arms[arm].sweeper
        W = t.path.waypoints
        first = t.path.n_segments - m.path.n_segments if m.kind == "move" else 0
        best, bi = np.inf, first
        for i in range(first, t.path.n_segments):
            a, b = W[i], W[i + 1]
            d = b - a
            dd = float(d @ d)
            s = 0.0 if dd == 0 else float(np.clip((q - a) @ d / dd, 0, 1))
            e = float(np.max(np.abs(q - (a + s * d))))
            if e < best:
                best, bi = e, i
        line = Path([W[bi], q])
        new = Tether(t.path.prefix(bi).then(line), t.swept.prefix(bi).then(sw(line)))
        self.res = self.res.with_region(arm, new.region())
        self.tethers[arm] = new
        if m.request is not None:
            m.request.status, m.request.claim, m.request.tried, m.request.future = "pending", None, None, None
            self.local[arm].appendleft(m.request)
        self.events.append(("halted", arm, m.kind))
        stranded = []
        for ns, st in self.scene.items():
            if st.get("pending") is not None and not st.get("pending_installed"):
                stranded += self._settle_scene(ns)["stranded"]
        return stranded

    # ---- objects: take, attach, detach, release --------------------------------------
    #
    # Ownership is a change of the interference relation, not of regions:
    # the part stays its own (static) owner 'obj:<name>' all along.

    def take(self, arm, obj):
        """The arm may now touch the part: relax (arm ⋈ part) -- lemma 3,
        free. Everybody else still keeps apart from it."""
        if self.objects[obj] not in (None, arm):
            raise LawViolation(f"{obj} was taken by {self.objects[obj]}")
        self.res = self.res.relax(arm, OBJ + obj)
        self.objects[obj] = arm
        self._carve_supports(arm, obj, self.res[OBJ + obj])
        self.events.append(("take", arm, obj))

    def prepare_place(self, arm, obj, placed):
        """Before carrying `obj` to where it will rest (`placed`): carve the
        contact patch out of the support there and let the arm touch it."""
        if self.objects.get(obj) != arm:
            raise LawViolation(f"{arm} has not taken {obj}")
        self._carve_supports(arm, obj, placed)

    def _carve_supports(self, arm, obj, around):
        """Contact with supports (table, bin floor) is inevitable when picking
        or placing. Carve a patch -- the support right under the part, grown
        by contact_margin -- out of every static support within reach of the
        part (partition: free) and relax (arm ⋈ patch) (lemma 3: free). The
        rest of the support still keeps every arm at delta. Inside the patch
        and the part, collisions are the arm's own business: its scene holds
        the exact world and allows only its fingers to touch the part."""
        from . import region as rg
        if not isinstance(around, rg.Region) or around.is_empty():
            return
        for owner in [o for o in self.res.owners() if o == ENV or str(o).startswith(SCENE)]:
            reg = self.res[owner]
            if reg.is_empty() or self.domain.separated(reg, around):
                continue
            keep, patch = [], []
            for p in reg.pieces:
                if self.domain.separated(rg.Region([p]), around):
                    keep.append(p)
                    continue
                rest, pt = rg.carve(p, around, self.contact_margin)
                keep += rest
                if pt is not None:
                    patch.append(pt)
            if not patch:
                continue
            self._patch_seq += 1
            name = f"{CONTACT}{obj}#{self._patch_seq}"
            self.res = self.res.partition(owner, rg.Region(keep), name, rg.Region(patch))
            self.res = self.res.relax(arm, name)
            self.patches.setdefault(obj, []).append((name, owner))
            self.events.append(("carve", arm, obj, owner))

    def attach(self, arm, obj, sweeper, planner=None):
        """The arm's geometry now includes the part (`sweeper` describes it).
        The part leaves its resting place (its region -> ∅: a shrink, free)
        and travels with the arm: the whole tether is re-swept with the part
        -- retracting carries it along -- a growth, checked like a grant.
        Raises Conflict (nothing changed) if it does not fit yet."""
        if self.objects.get(obj) != arm:
            raise LawViolation(f"{arm} must take {obj} before attaching it")
        if arm in self.busy:
            raise LawViolation(f"{arm} is moving")
        t = self.tethers[arm]
        res = self.res.shrunk(OBJ + obj, self.domain.empty())
        new = Tether(t.path, sweeper(t.path))
        try:
            res = res.with_region(arm, new.region())
        except Conflict as first:
            self._yield_for_attach(arm, first.blockers, new.region())
            # Carrying the part back along the old tether would hit something
            # (e.g. the approach was not vertical): plan a new way home WITH the
            # part, like a re-tether after a scan; still checked.
            if planner is None:
                raise
            path = planner(self.arms[arm].home, t.here, self.domain.join(res.others(arm), self._pending_scenes()))
            if path is None or not np.allclose(path.start, self.arms[arm].home, atol=1e-6) \
                    or not np.allclose(path.end, t.here, atol=1e-6):
                raise
            new = Tether(path, sweeper(path))
            res = res.with_region(arm, new.region())
            self.events.append(("retether", arm, "attach"))
        self.res, self.tethers[arm], self.carrying[arm] = res, new, obj
        self._new_geometry(arm, sweeper)
        if planner is not None:
            self.arms[arm].planner = planner
        self.events.append(("attach", arm, obj))

    def _yield_for_attach(self, arm, blockers, region):
        """An attach is a growth like a grant, so idle arms in its way retract
        along their tethers until clear of it (handed to the driver by the
        next tick()). It jumps the ticket queue -- a short, deliberate
        exception: the attaching arm is pinned with the part in its hand."""
        for j in blockers:
            if j not in self.arms or j in self.busy or j in self.pinned or j in self.stranded:
                continue
            k = self.tethers[j].longest_prefix_separated(self.domain, region)
            if k is None or k == self.tethers[j].path.n_segments:
                continue
            tether, back = self.tethers[j].retract_to(k)
            m = Motion(j, back, "retract", tether=tether)
            self.busy[j] = m
            self._pending_starts.append(m)
            self.events.append(("yield", j, arm, k))

    def detach(self, arm, obj, sweeper, placed, planner=None):
        """The arm let go of the part, which now rests in `placed` (cell
        frame); `sweeper` describes the arm without it. Both steps are free:
        - part := placed: placed lies inside the arm's region (its last
          configuration carried it) and every owner interfering with the part
          interferes with the arm, so it is already apart from placed;
        - the tether re-swept without the part: g ⊆ g' gives a shrink.
        (arm ⋈ part) stays relaxed until the arm has provably left (release)."""
        if self.carrying.get(arm) != obj:
            raise LawViolation(f"{arm} does not carry {obj}")
        t = self.tethers[arm]
        self.res = self.res.shrunk(OBJ + obj, placed, why="the placed part lies inside the arm's region")
        for r in self.queue:                     # a part now rests there: claims made before may cross it
            if r.arm != arm:
                r.claim = None
        new = Tether(t.path, sweeper(t.path))
        self.res = self.res.shrunk(arm, new.region())
        self.tethers[arm] = new
        del self.carrying[arm]
        self.put_down.add(obj)
        self._new_geometry(arm, sweeper)
        if planner is not None:
            self.arms[arm].planner = planner
        self.events.append(("detach", arm, obj))

    def _try_release(self, arm):
        """Once the arm is provably away: restore (arm ⋈ part) and (arm ⋈
        patch) -- one pair each -- and coalesce the patches back into their
        supports (free: same interferers again)."""
        for obj, holder in self.objects.items():
            if holder != arm or obj not in self.put_down:     # only parts it has put down
                continue
            pairs = [OBJ + obj] + [pt for pt, _ in self.patches.get(obj, [])]
            res = self.res
            try:
                for o in pairs:
                    res = res.restore(arm, o)
            except Conflict:
                continue
            for pt, support in self.patches.pop(obj, []):
                res = res.coalesce(support, pt)
            self.res = res
            self.objects[obj] = None
            self.put_down.discard(obj)
            self.events.append(("release", arm, obj))

    def untake(self, arm, obj):
        """Give up a part that was taken but not attached: release it now
        (restores checked; Conflict if the arm is still too close)."""
        if self.objects.get(obj) != arm or self.carrying.get(arm) == obj:
            raise LawViolation(f"{arm} cannot untake {obj}")
        self.put_down.add(obj)
        self._try_release(arm)
        if self.objects.get(obj) is not None:
            self.put_down.discard(obj)
            raise Conflict(OBJ + obj, [arm])

    def _new_geometry(self, arm, sweeper):
        self.arms[arm].sweeper = sweeper
        self.home_regions[arm] = sweeper.point(self.arms[arm].home)
        for r in self.queue:
            if r.arm == arm:
                r.claim, r.tried = None, None
        self._maintained.discard(id(self.tethers[arm]))

    def _object_regions(self, arm):
        """Static things arm must avoid that retraction does not move: every
        static owner it interferes with (environment, parts, scans, contact
        patches of others), plus scan updates still propagating."""
        regs = [self.res[o] for o in self.res.owners() if o not in self.arms and self.res.interferes(arm, o)]
        regs.append(self._pending_scenes())
        return regs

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
            if n not in self.busy and any(self.objects.get(o) == n for o in self.put_down):
                self._try_release(n)
        for n, owners in list(self.quarantined.items()):
            for o in list(owners):
                try:
                    self.res = self.res.restore(n, o)       # checks exactly this pair
                except Conflict:
                    continue
                owners.discard(o)
                self.events.append(("quarantine_lifted", n, o))
            if not owners:
                del self.quarantined[n]
        for n in list(self.stranded):
            if n not in self.busy and n not in self.quarantined and self._unstrand(n):
                return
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
            if n in self.busy or n in self.stranded or id(t) in self._maintained or t.path.n_segments <= 1:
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
        if n in self.quarantined:
            return _PENDING                              # frozen: waits, holds nothing new
        here = self.tethers[n].here
        if head and req.claim is not None:               # the yields may have cleared the way
            if not self.domain.separated(req.claim[1].region(), self._pending_scenes()):
                req.claim = None                          # the world changed: claim again
                return None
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
        if not self.domain.separated(swept.region(), self.domain.join(older_claims, self._pending_scenes())):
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
        homes = join_all(self.domain, [(self.res[o] if (o in self.stranded or o in self.pinned) else r)
                                       for o, r in self.home_regions.items() if o != n]
                         + self._object_regions(n))
        for _ in range(self.claim_attempts):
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
            if j not in self.arms:
                # a static owner appeared/grew after this claim was planned
                # (a part put down, a scan): the claim is stale, plan it again
                self._requeue_claims()
                return out
            if j in self.busy:
                continue                                 # finishes first, then yields
            if j in self.stranded or j in self.pinned:  # claimed before it was stranded/pinned: claim again
                self._requeue_claims()
                return out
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

    def _requeue_claims(self):
        for r in self.queue:
            r.claim = None

    def _install_contraction(self, n, t, new):
        """Verify against the CURRENT state and install."""
        claims = join_all(self.domain, [r.claim[1].region() for r in self.queue if r.claim and r.arm != n])
        reg = new.region()
        if not self.domain.separated(reg, claims):          # never into space promised to a waiting request
            return False
        try:
            self.res = self.res.with_region(n, new.region())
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
            self.res = self.res.with_region(n, new.region())
        except Conflict:
            return
        self.tethers[n] = new
        self.events.append(("tighten", n, path.n_segments))
