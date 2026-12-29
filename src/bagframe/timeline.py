"""Offline timestamp selection for any number of streams on one clock."""

from __future__ import annotations

import itertools
from bisect import bisect_left, bisect_right
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from decimal import ROUND_HALF_EVEN, Decimal, DecimalException
from heapq import heapify, heapreplace
from operator import index

from .seek import NoMatch


@dataclass(frozen=True)
class Sample:
    source: str
    index: int
    time_ns: int
    delta_ns: int
    nearest_index: int
    nearest_delta_ns: int


@dataclass(frozen=True)
class Moment:
    requested_ns: int
    span_ns: int
    nearest_span_ns: int
    matches: tuple[Sample, ...]


def _integer(value, field):
    try:
        if not isinstance(value, bool):
            return index(value)
    except TypeError:
        pass
    raise ValueError(f"{field} must be an integer in nanoseconds")


def _nonnegative(value, field):
    value = _integer(value, field)
    if value < 0:
        raise ValueError(f"{field} must be non-negative")
    return value


def _seconds_ns(value, *, interval=False):
    """Convert decimal seconds once, without multiplying floats at epoch scale."""
    try:
        seconds = Decimal(str(value))
        if seconds.is_finite() and (not interval or seconds >= 0):
            return int(seconds.scaleb(9).quantize(Decimal(1), rounding=ROUND_HALF_EVEN))
    except DecimalException:
        pass
    raise ValueError("Expected finite seconds and non-negative tolerances")


def _nearest(ts, t, lo, hi):
    """Index of the closest timestamp in [lo, hi], preferring earlier, then first."""
    right = bisect_left(ts, t, lo, hi + 1)
    if right > hi or (right > lo and t - ts[right - 1] <= ts[right] - t):
        return bisect_left(ts, ts[right - 1], lo, right)
    return right


def _interval(series, bounds, t, limit):
    """Find the closest feasible interval without enumerating tuples of samples."""
    # At each possible lower endpoint, take each series' first timestamp at or
    # after it. Advancing any of these can only keep or increase the right edge,
    # hence cannot improve either the worst query error or the span.
    queue = [(ts[lo], i, lo) for i, (ts, (lo, _)) in enumerate(zip(series, bounds))]
    heapify(queue)
    end = max(item[0] for item in queue)
    narrowest = None
    best = None
    while True:
        start, i, pos = queue[0]
        span = end - start
        if narrowest is None or span < narrowest:
            narrowest = span
        if span <= limit:
            rank = max(t - start, end - t), span, start
            if best is None or rank < best:
                best = rank
        ts = series[i]
        hi = bounds[i][1]
        next_pos = bisect_right(ts, start, pos + 1, hi + 1)
        if next_pos > hi:
            break
        end = max(end, ts[next_pos])
        heapreplace(queue, (ts[next_pos], i, next_pos))

    if best is None:
        raise NoMatch(
            f"At {t} ns, the smallest available span is {narrowest} ns "
            f"inside the requested window (limit {limit} ns)"
        )
    _, span, start = best
    return start, start + span


class Timeline:
    """Index sorted timestamps in integer ns. Equal times keep their original order.

    Each query is independent and returns indices into the caller's streams.
    Nothing is interpolated. All timestamp arrays must already use the same clock.
    """

    def __init__(self, streams: Mapping[str, Iterable[int]]):
        if not streams:
            raise ValueError("At least one stream is required")
        self._streams = {}
        for name, values in streams.items():
            if not isinstance(name, str) or not name:
                raise ValueError("Stream names must be nonempty strings")
            ts = tuple(_integer(t, name) for t in values)
            if any(b < a for a, b in itertools.pairwise(ts)):
                raise ValueError(f"{name} timestamps must be sorted")
            self._streams[name] = ts

    @classmethod
    def from_seconds(cls, streams):
        """Build from decimal seconds, rounding to nearest ns. Preserve ns arrays via Timeline()."""
        return cls({name: map(_seconds_ns, values) for name, values in streams.items()})

    def at_seconds(self, t, *, within=0.05, sync_within=None, past=False) -> Moment:
        """Query in seconds. Report indices and integer nanoseconds as in at()."""
        return self.at(
            _seconds_ns(t),
            within_ns=_seconds_ns(within, interval=True),
            sync_within_ns=None
            if sync_within is None
            else _seconds_ns(sync_within, interval=True),
            past=past,
        )

    def at(
        self,
        requested_ns: int,
        *,
        within_ns: int = 50_000_000,
        sync_within_ns: int | None = None,
        past: bool = False,
    ) -> Moment:
        """Select one item per stream. Both time bounds are inclusive.

        By default, select independently nearest samples. With a span limit,
        minimize maximum absolute time error, then span, then the start time.
        Within that interval prefer the nearest sample per stream.
        """
        t = _integer(requested_ns, "requested_ns")
        width = _nonnegative(within_ns, "within_ns")
        if not isinstance(past, bool):
            raise TypeError("past must be a boolean")
        if sync_within_ns is not None:
            sync_within_ns = _nonnegative(sync_within_ns, "sync_within_ns")
        start, end = t - width, t if past else t + width
        nearest = []
        bounds = []
        for name, ts in self._streams.items():
            lo, hi = bisect_left(ts, start), bisect_right(ts, end) - 1
            if lo > hi:
                raise NoMatch(f"No sample for {name} in [{start}, {end}] ns at {t} ns")
            nearest.append(_nearest(ts, t, lo, hi))
            bounds.append((lo, hi))

        selected = nearest
        if sync_within_ns is not None and len(nearest) > 1:
            series = list(self._streams.values())
            low, high = _interval(series, bounds, t, sync_within_ns)
            selected = [
                _nearest(ts, t, bisect_left(ts, low), bisect_right(ts, high) - 1)
                for ts in series
            ]

        matches = tuple(
            Sample(name, i, ts[i], ts[i] - t, j, ts[j] - t)
            for (name, ts), i, j in zip(self._streams.items(), selected, nearest)
        )
        chosen = [m.delta_ns for m in matches]
        independent = [m.nearest_delta_ns for m in matches]
        return Moment(
            t, max(chosen) - min(chosen), max(independent) - min(independent), matches
        )
