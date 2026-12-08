"""Ownership of space: docs/cell_design.md sections 3.2 and 3.8.

Generic over a *spatial domain* -- any object with

    empty()            -> the unit element
    join(a, b)         -> a ∪ b (idempotent, commutative, associative)
    separated(a, b)    -> True only if a and b are provably apart
                          (symmetric; anything is separated from empty();
                          downward closed: shrinking keeps it True)

satisfying the laws checked in tests/cell/test_algebra.py. Two domains ship
here: MetricDomain (geometric Regions, 'apart' = distance >= delta) and
SetDomain (finite sets, 'apart' = disjoint); the latter is exact, so the
laws can be tested against it without numerical noise.

A Reservations value is an owner-indexed family of regions ρ together with
a symmetric INTERFERENCE relation ⋈ on owners. It is well-defined iff

        for every pair a ⋈ b:   ρ(a) and ρ(b) are separated.

⋈ = (a base relation given by the cell: arms interfere with everything,
static things -- environment, scanned objects, parts -- never with each
other, a tube may lie in a bin) minus explicit exemptions (an arm may touch
the part it has taken). The partial product `f * g` of families over
disjoint owners is defined iff the union is well-defined: a partial
commutative monoid (a separation algebra), unit the empty family.

Definedness is MONOTONE in the regions and ANTITONE in ⋈:

  lemma 1  shrinking a region keeps it defined       -> releasing space is free
  lemma 2  changing a's region touches only pairs a ⋈ x  (frame property)
  lemma 3  removing pairs from ⋈ keeps it defined     -> taking a part is free;
           adding a pair back needs a check of that one pair (releasing it)

Every transition below is one of: grow (checked), shrink (free), replace
(checked), relax ⋈ (free), restore ⋈ (one pair checked).
"""
from functools import reduce

from . import region as rg


# ---- spatial domains ----------------------------------------------------------

class MetricDomain:
    """Geometric regions (cell/region.py); apart = provably >= delta."""

    def __init__(self, delta):
        if delta < 0:
            raise ValueError("delta must be >= 0")
        self.delta = float(delta)

    def empty(self):
        return rg.Region.empty()

    def join(self, a, b):
        return a.join(b)

    def separated(self, a, b):
        return rg.separated(a, b, self.delta)


class SetDomain:
    """Finite sets (e.g. occupied grid cells); apart = disjoint. Exact."""

    def empty(self):
        return frozenset()

    def join(self, a, b):
        return frozenset(a) | frozenset(b)

    def separated(self, a, b):
        return frozenset(a).isdisjoint(b)


def join_all(domain, regions):
    return reduce(domain.join, regions, domain.empty())


# ---- the separation algebra -------------------------------------------------------

class Conflict(Exception):
    """A requested region is not separated from the regions of `blockers`."""

    def __init__(self, owner, blockers):
        super().__init__(f"{owner}: blocked by {sorted(map(str, blockers))}")
        self.owner, self.blockers = owner, tuple(blockers)


class LawViolation(Exception):
    """Something that the algebra (or an arm's contract) guarantees did not
    hold -- a bug or a misbehaving black box, never a normal outcome."""


def _always(a, b):
    return True


class Reservations:
    """Immutable (owner -> region, interference relation), well-defined:
    regions of interfering owners are separated."""
    __slots__ = ("domain", "_m", "base", "exempt")

    def __init__(self, domain, owned=None, _checked=False, interferes=None, exempt=frozenset()):
        self.domain = domain
        self._m = dict(owned or {})
        self.base = interferes or _always
        self.exempt = frozenset(exempt)
        if not _checked:
            bad = self.conflicting_pairs()
            if bad:
                raise Conflict(bad[0][0], [bad[0][1]])

    def _new(self, m=None, exempt=None):
        return Reservations(self.domain, self._m if m is None else m, _checked=True, interferes=self.base,
                            exempt=self.exempt if exempt is None else exempt)

    def interferes(self, a, b):
        return a != b and self.base(a, b) and frozenset((a, b)) not in self.exempt

    # -- reading
    def owners(self):
        return tuple(self._m)

    def __getitem__(self, owner):
        return self._m.get(owner, self.domain.empty())

    def __contains__(self, owner):
        return owner in self._m

    def others(self, owner):
        """Join of the regions `owner` must stay away from (interfering owners)."""
        return join_all(self.domain, (r for o, r in self._m.items() if o != owner and self.interferes(owner, o)))

    def blockers(self, owner, region):
        """Owners other than `owner` whose region is not separated from `region`."""
        return [o for o, r in self._m.items()
                if o != owner and self.interferes(owner, o) and not self.domain.separated(region, r)]

    def conflicting_pairs(self):
        items = list(self._m.items())
        return [(a, b) for i, (a, ra) in enumerate(items) for b, rb in items[i + 1:]
                if self.interferes(a, b) and not self.domain.separated(ra, rb)]

    def compatible(self):
        return not self.conflicting_pairs()

    # -- the partial product
    def __mul__(self, other):
        """f * g: defined (returns the union family) iff the owner sets are
        disjoint and every cross pair is separated; otherwise None."""
        if set(self._m) & set(other._m):
            return None
        for a, ra in self._m.items():
            for b, rb in other._m.items():
                if self.interferes(a, b) and not self.domain.separated(ra, rb):
                    return None
        return self._new({**self._m, **other._m})

    # -- transitions (each returns a new value; the old one is untouched)
    def with_region(self, owner, region):
        """Give `owner` exactly `region` (grow, shrink or replace).
        Raises Conflict naming the blockers if that is not compatible."""
        b = self.blockers(owner, region)
        if b:
            raise Conflict(owner, b)
        m = dict(self._m)
        m[owner] = region
        return self._new(m)

    def extended(self, owner, delta):
        """with_region(owner, self[owner] ∪ delta), checking only `delta`:
        the family is already compatible, and by the join law
        (b apart from x ∪ y  <=>  b apart from x and from y) only the new
        part can conflict. Raises Conflict naming the blockers."""
        b = self.blockers(owner, delta)
        if b:
            raise Conflict(owner, b)
        m = dict(self._m)
        m[owner] = self.domain.join(self[owner], delta)
        return self._new(m)

    def shrunk(self, owner, region, why="the new region is inside the old one"):
        """with_region for a change the caller can PROVE harmless (`why`):
        a shrink (lemma 1), or a region inside another owner's whose
        interferers include all of this owner's. A conflict here means the
        proof's premise was false: LawViolation."""
        try:
            return self.with_region(owner, region)
        except Conflict as e:
            raise LawViolation(f"{owner}: conflicts with {e.blockers} although {why}") from e

    def relax(self, a, b):
        """a and b need no longer keep apart (lemma 3: free)."""
        return self._new(exempt=self.exempt | {frozenset((a, b))})

    def restore(self, a, b):
        """a and b must keep apart again: checks that one pair, raises
        Conflict if they are not (yet) separated."""
        pair = frozenset((a, b))
        if pair not in self.exempt:
            return self
        if self.base(a, b) and not self.domain.separated(self[a], self[b]):
            raise Conflict(b, [a])
        return self._new(exempt=self.exempt - {pair})

    def partition(self, owner, keep, new_owner, part):
        """Split `owner`'s region into `keep` (stays) and `part` (a new owner
        with the same interferers -- no exemptions yet). The caller claims
        keep ∪ part = the old region. Free: every interferer was apart from
        the whole, hence (join law) from each piece; and `owner` and
        `new_owner` must interfere with nobody but the same owners (callers
        use it for static owners, which never interfere with each other)."""
        if new_owner in self._m:
            raise KeyError(f"{new_owner} exists")
        if self.interferes(owner, new_owner):
            raise LawViolation("partition is for owners that do not interfere with each other")
        m = dict(self._m)
        m[owner], m[new_owner] = keep, part
        return self._new(m)

    def coalesce(self, into, frm):
        """Inverse of partition: `frm` rejoins `into`. Free when both have the
        same interferers (no exemption touches either): every interferer is
        apart from both, hence from their union."""
        ex_into = {p for p in self.exempt if into in p}
        ex_frm = {p for p in self.exempt if frm in p}
        if ex_into or ex_frm or self.interferes(into, frm):
            raise LawViolation(f"cannot coalesce {frm} into {into}: exemptions {ex_into | ex_frm}")
        m = dict(self._m)
        r = m.pop(frm)
        m[into] = self.domain.join(m[into], r)
        return self._new(m)

    def without(self, owner):
        m = dict(self._m)
        m.pop(owner, None)
        return self._new(m)

    def __repr__(self):
        return f"Reservations({sorted(map(str, self._m))})"
