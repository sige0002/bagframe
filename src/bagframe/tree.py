"""Fixed-topology lookup dependencies. No pose synthesis or extrapolation."""

from __future__ import annotations

from bisect import bisect_left
from dataclasses import dataclass, field
from typing import Generic, TypeVar

from .cdr import Transform

T = TypeVar("T")


class MissingTransform(ValueError):
    """The source does not establish the requested transform at this stamp."""


@dataclass(slots=True)
class Link(Generic[T]):
    parent: str
    static: bool
    stamps: list[int] = field(default_factory=list)
    ids: list[T] = field(default_factory=list)
    conflicts: set[int] = field(default_factory=set)

    before: int | None = None
    after: int | None = None
    count: int = 0

    def sample(self, child: str, i: int) -> T:
        stamp = self.stamps[i]
        if stamp in self.conflicts:
            raise MissingTransform(f"Conflicting poses for {child} (at {stamp} ns)")
        return self.ids[i]

    def supports(self, child: str, t: int) -> tuple[T, ...]:
        if self.static:
            return (self.ids[0],)
        pos = bisect_left(self.stamps, t)
        if pos < len(self.stamps) and self.stamps[pos] == t:
            return (self.sample(child, pos),)
        if pos == 0 or pos == len(self.stamps):
            side = "earlier" if not pos else "later"
            raise MissingTransform(
                f"{self.parent} <- {child} needs a sample on the {side} side at {t} ns. "
                f"Retained bounds [{self.stamps[0]}, {self.stamps[-1]}] ns"
            )
        return self.sample(child, pos - 1), self.sample(child, pos)


class Tree(Generic[T]):
    def __init__(self, bounds=None):
        self.bounds = bounds
        self.links: dict[str, Link[T]] = {}
        self.pending: dict[str, dict[int, tuple]] = {}
        self.shared = {}
        self.paths: dict[tuple[str, str], tuple[str, ...]] = {}

    def add(self, tf: Transform, static: bool, index: T):
        child = tf.child
        if not static and tf.stamp < 0:
            raise MissingTransform(
                f"Negative dynamic TF timestamp for {child} at {tf.stamp} ns"
            )
        link = self.links.get(child)
        if link is None:
            self.links[child] = link = Link(tf.parent, static)
            self.pending[child] = {}
        if link.parent != tf.parent or link.static != static:
            raise MissingTransform(f"Parent or static/dynamic conflict for {child}")
        stamp = 0 if static else tf.stamp
        series = self.pending[child]
        # At either end of the query interval, a nearer sample makes all
        # more distant ones irrelevant, even if log time runs backwards.
        link.count += 1
        if self.bounds and not static:
            lo, hi = self.bounds
            if stamp < lo:
                if link.before is not None:
                    if stamp < link.before:
                        return
                    if stamp > link.before:
                        del series[link.before]
                        link.conflicts.discard(link.before)
                link.before = stamp
            elif stamp > hi:
                if link.after is not None:
                    if stamp > link.after:
                        return
                    if stamp < link.after:
                        del series[link.after]
                        link.conflicts.discard(link.after)
                link.after = stamp
        old_pose, _ = series.setdefault(stamp, (tf.pose, index))
        if old_pose != tf.pose:
            if static:
                raise MissingTransform(f"Conflicting poses for {child} (static)")
            # A closer bracket may still arrive later. Validate conflicts
            # when a lookup uses the sample, independent of insertion order.
            link.conflicts.add(stamp)

    def seal(self):
        for child, link in self.links.items():
            items = self.pending.pop(child)
            link.stamps = sorted(items)
            link.ids = [items[t][1] for t in link.stamps]
            self.ancestors(child)

    def ancestors(self, frame):
        result = [frame]
        while frame in self.links:
            frame = self.links[frame].parent
            if frame in result or len(result) > 1000:
                raise MissingTransform(f"Cycle or excessive TF depth at {frame}")
            result.append(frame)
        return result

    def path(self, source, target) -> tuple[str, ...]:
        key = source, target
        if key not in self.paths:
            left, right = self.ancestors(source), self.ancestors(target)
            if left[-1] != right[-1]:
                raise MissingTransform(
                    f"No path from {source} to {target}. Roots are {left[-1]} and {right[-1]}"
                )
            shared = []
            while left and right and left[-1] == right[-1]:
                shared.append(left.pop())
                right.pop()
            # BufferCore evaluates sibling branches through the highest
            # temporally available ancestor. Preserve the same operations,
            # even though shared links cancel in exact arithmetic.
            self.shared[key] = tuple(reversed(shared[1:])) if left and right else ()
            self.paths[key] = tuple(left + right[::-1])
        return self.paths[key]

    def required(self, source: str, target: str, t: int, until: int | None = None) -> set[T]:
        """Retain all supporting samples throughout a closed interval."""
        end = t if until is None else until
        if end < t:
            raise ValueError("TF interval runs backwards")
        ids: set[T] = set()

        def include(key, left, right):
            link = self.links[key]
            ids.update(link.supports(key, left))
            if not link.static and right > left:
                ids.update(link.supports(key, right))
                lo = bisect_left(link.stamps, left)
                hi = bisect_left(link.stamps, right)
                ids.update(link.sample(key, i) for i in range(lo, hi))

        for key in self.path(source, target):
            include(key, t, end)
        for key in self.shared[source, target]:
            # The common-ancestor chain can extend beyond the required
            # path over only part of the interval.
            link = self.links[key]
            if not link.static:
                t, end = max(t, link.stamps[0]), min(end, link.stamps[-1])
                if t > end:
                    break
            include(key, t, end)
        return ids
