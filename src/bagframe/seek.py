"""Nearest message on each topic with an explicit distance limit."""

from __future__ import annotations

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


def nearest(reader, topics, requested, tolerance, clock, row):
    low = max(0, requested - tolerance)
    high = min(1 << 64, requested + tolerance + 1)
    options = {}
    if clock == "log":
        options.update(starting_at=low, ending_before=high)
    # Header stamps may run backwards relative to log order. An indexed log
    # query alone cannot rule out a closer header elsewhere in the bag.
    best = {}
    for i, (_, ch, msg) in enumerate(reader.iter_messages(topics=topics, **options)):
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
