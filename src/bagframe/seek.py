"""Nearest message on each topic with an explicit distance limit."""

from __future__ import annotations

from bisect import bisect_left
from dataclasses import dataclass

from . import cdr


@dataclass(frozen=True)
class Match:
    topic: str
    clock: str
    requested_ns: int
    log_ns: int
    stamp_ns: int
    delta_ns: int
    tf_until_ns: int


def _by_stamp(reader, topics, requested, cache):
    # A header can be logged far from its own timestamp. Cache only the
    # earliest log time at each distinct stamp, never the payload.
    fresh = {t: {} for t in topics if t not in cache}
    if fresh:
        for _, ch, msg in reader.iter_messages(topics=list(fresh)):
            stamp, _ = cdr.header(msg.data)
            fresh[ch.topic].setdefault(stamp, msg.log_time)
        cache.update({k: sorted(stamps.items()) for k, stamps in fresh.items()})

    # Read tied topics together so that same-time records retain reader order.
    reads = {}
    for topic in topics:
        pairs = cache[topic]
        if pairs:
            i = bisect_left(pairs, (requested,))
            _, log = min(
                pairs[max(i - 1, 0) : i + 1],
                key=lambda p: (abs(p[0] - requested), p[0]),
            )
            reads.setdefault(log, []).append(topic)
    for log, selected in sorted(reads.items()):
        yield from reader.iter_messages(topics=selected, starting_at=log, ending_before=log + 1)


def nearest(reader, topics, requested, tolerance, clock, row, header_cache=None):
    low = max(0, requested - tolerance)
    high = min(1 << 64, requested + tolerance + 1)
    if clock == "log":
        records = reader.iter_messages(topics=topics, starting_at=low, ending_before=high)
    elif header_cache is not None:
        records = _by_stamp(reader, topics, requested, header_cache)
    else:
        records = reader.iter_messages(topics=topics)
    best = {}
    for i, (_, ch, msg) in enumerate(records):
        t = msg.log_time if clock == "log" else cdr.header(msg.data)[0]
        if not low <= t < high:
            continue
        rank = (abs(t - requested), t, msg.log_time, i)
        if ch.topic not in best or rank < best[ch.topic][0]:
            best[ch.topic] = rank, row(msg, i)
    if missing := set(topics) - best.keys():
        raise ValueError(
            f"No observation within {tolerance} ns of {clock} {requested} ns for {sorted(missing)}"
        )
    return sorted((item[1] for item in best.values()), key=lambda r: (r.log, r.order))
