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

A Reservations value is an owner-indexed family of regions. The partial
product `f * g` of two families over disjoint owner sets is defined iff
every region of f is separated from every region of g. This is a partial
commutative monoid (a separation algebra): the unit is the empty family,
and definedness is downward closed -- shrinking a region can never make a
defined product undefined, which is why releasing space needs no
permission (lemma 1) and why changing one owner's region never affects
another owner's guarantees (lemma 2, the frame property).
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


class Reservations:
    """Immutable owner -> region family whose regions are pairwise separated."""
    __slots__ = ("domain", "_m")

    def __init__(self, domain, owned=None, _checked=False):
        self.domain = domain
        self._m = dict(owned or {})
        if not _checked:
            bad = self.conflicting_pairs()
            if bad:
                raise Conflict(bad[0][0], [bad[0][1]])

    # -- reading
    def owners(self):
        return tuple(self._m)

    def __getitem__(self, owner):
        return self._m.get(owner, self.domain.empty())

    def __contains__(self, owner):
        return owner in self._m

    def others(self, owner):
        """Join of everybody else's regions: what `owner` must stay away from."""
        return join_all(self.domain, (r for o, r in self._m.items() if o != owner))

    def blockers(self, owner, region):
        """Owners other than `owner` whose region is not separated from `region`."""
        return [o for o, r in self._m.items()
                if o != owner and not self.domain.separated(region, r)]

    def conflicting_pairs(self):
        items = list(self._m.items())
        return [(a, b) for i, (a, ra) in enumerate(items) for b, rb in items[i + 1:]
                if not self.domain.separated(ra, rb)]

    def compatible(self):
        return not self.conflicting_pairs()

    # -- the partial product
    def __mul__(self, other):
        """f * g: defined (returns the union family) iff the owner sets are
        disjoint and every cross pair is separated; otherwise None."""
        if set(self._m) & set(other._m):
            return None
        for ra in self._m.values():
            for rb in other._m.values():
                if not self.domain.separated(ra, rb):
                    return None
        return Reservations(self.domain, {**self._m, **other._m}, _checked=True)

    # -- transitions (each returns a new value; the old one is untouched)
    def with_region(self, owner, region):
        """Give `owner` exactly `region` (grow, shrink or replace).
        Raises Conflict naming the blockers if that is not compatible."""
        b = self.blockers(owner, region)
        if b:
            raise Conflict(owner, b)
        m = dict(self._m)
        m[owner] = region
        return Reservations(self.domain, m, _checked=True)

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
        return Reservations(self.domain, m, _checked=True)

    def shrunk(self, owner, region):
        """Like with_region, for a region the caller claims is contained in
        the current one. By downward closure that can never conflict, so a
        conflict here means the claim was false: LawViolation."""
        try:
            return self.with_region(owner, region)
        except Conflict as e:
            raise LawViolation(f"shrinking {owner} conflicts with {e.blockers}: "
                               "the new region was not inside the old one") from e

    def merge(self, into, frm):
        """Ownership transfer: `frm`'s region becomes part of `into`'s and
        `frm` disappears. Needs NO check: every third owner is apart from
        both, hence (join law) from their union; and the pair itself is no
        longer required to be apart -- one owner may touch its own things
        (a gripper its part)."""
        if frm not in self._m or into == frm:
            raise KeyError(frm)
        m = dict(self._m)
        r = m.pop(frm)
        m[into] = self.domain.join(m.get(into, self.domain.empty()), r)
        return Reservations(self.domain, m, _checked=True)

    def split(self, owner, rest, new_owner, part):
        """Inverse of merge: `owner` keeps `rest`, `new_owner` gets `part`.
        The caller claims rest ∪ part ⊆ the old region, so third owners need
        no check; only rest vs part must now be apart (they are different
        owners again). Raises Conflict if they are not (yet)."""
        if new_owner in self._m:
            raise KeyError(f"{new_owner} exists")
        if not self.domain.separated(rest, part):
            raise Conflict(new_owner, [owner])
        m = dict(self._m)
        m[owner], m[new_owner] = rest, part
        return Reservations(self.domain, m, _checked=True)

    def without(self, owner):
        m = dict(self._m)
        m.pop(owner, None)
        return Reservations(self.domain, m, _checked=True)

    def __repr__(self):
        return f"Reservations({sorted(map(str, self._m))})"
