"""Select one original message per topic with explicit clock rules."""

from __future__ import annotations

from bisect import bisect_left
from dataclasses import dataclass
from itertools import groupby
from operator import itemgetter

from . import cdr


@dataclass(frozen=True)
class Match:
    topic: str
    clock: str
    requested_ns: int
    log_ns: int
    stamp_ns: int | None
    delta_ns: int
    tf_until_ns: int | None
    frame_id: str | None
    publish_ns: int
    source_channel_id: int
    sequence: int
    schema: str
    payload_sha256: str
    anchor_frame: int | None = None


@dataclass(frozen=True)
class Selection:
    mode: str
    within_ns: int
    sync_within_ns: int | None
    max_stamp_age_ns: int | None
    log_span_ns: int
    stamp_span_ns: int | None
    tf_logged_after_query: int | None
    query_minus_oldest_stamp_ns: int | None
    headers_after_query: tuple[str, ...]
    same_log_as_anchor: tuple[str, ...]


def summarize(matches, tf, past, within, sync_within, max_stamp_age):
    """Bounds describe the chosen data only. An explicit anchor stands on its own."""
    group = [m for m in matches if m.anchor_frame is None]
    logs = [m.log_ns for m in group]
    stamps = [m.stamp_ns for m in group if m.stamp_ns is not None and m.stamp_ns > 0]
    complete = len(stamps) == len(group)
    log_clock = group[0].clock == "log"
    requested = group[0].requested_ns
    return Selection(
        mode="sync" if sync_within is not None else "past" if past else "nearest",
        within_ns=within,
        sync_within_ns=sync_within,
        max_stamp_age_ns=max_stamp_age,
        log_span_ns=max(logs) - min(logs),
        stamp_span_ns=max(stamps) - min(stamps) if complete else None,
        tf_logged_after_query=sum(r.log > requested for r in tf) if log_clock else None,
        query_minus_oldest_stamp_ns=requested - min(stamps) if log_clock and complete else None,
        headers_after_query=tuple(
            m.topic
            for m in group
            if log_clock and m.stamp_ns is not None and m.stamp_ns > requested
        ),
        same_log_as_anchor=tuple(
            m.topic for m in group if len(group) < len(matches) and m.log_ns == requested
        ),
    )


def frame_message(reader, topic, index, cache=None):
    """Select the exact ordinal, even when several messages share its log timestamp."""
    if cache is not None:
        if topic not in cache:
            cache[topic] = [m.log_time for _, _, m in reader.iter_messages(topics=[topic])]
        times = cache[topic]
        if index >= len(times):
            raise ValueError(f"No frame {index} on {topic}")
        t = times[index]
        records = reader.iter_messages(topics=[topic], starting_at=t, ending_before=t + 1)
        ordinal = index - bisect_left(times, t)
    else:
        records = reader.iter_messages(topics=[topic])
        ordinal = index
    previous = None
    tie = 0
    for i, (_, _, msg) in enumerate(records):
        tie = tie + 1 if previous == msg.log_time else 0
        if i == ordinal:
            return msg, tie
        previous = msg.log_time
    raise ValueError(f"No frame {index} on {topic}")


class NoMatch(ValueError):
    """The requested topics cannot meet the time constraints."""


def _by_stamp(reader, topics, requested, cache):
    # A header can be logged far from its own timestamp. Cache only the
    # earliest log time at each distinct stamp, never the payload.
    fresh = {t: {} for t in topics if t not in cache}
    if fresh:
        for _, ch, msg in reader.iter_messages(topics=list(fresh)):
            stamp, _ = cdr.raw_header(msg.data)
            if stamp > 0:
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


def _synchronize(candidates, n_topics, limit, requested):
    """Maximize the oldest stamp, minimize span, then take fresh samples inside it."""
    # At each possible oldest stamp S, keep each topic's smallest stamp >= S.
    # If any of those exceeds S+limit, no group starting at S can fit. Descend
    # by log time and reader order on ties so the earliest copy wins.
    candidates.sort(key=lambda c: (c[0], c[2].log, c[2].order), reverse=True)
    closest = {}
    best_span = None
    for start, same_stamp in groupby(candidates, key=itemgetter(0)):
        for stamp, topic, sample in same_stamp:
            closest[topic] = stamp, sample
        if len(closest) < n_topics:
            continue
        span = max(stamp for stamp, _ in closest.values()) - start
        if span <= limit:
            # The optimal endpoints are now fixed. Upgrade any intermediate
            # topic independently. Ascending ties preserve the first log copy.
            for stamp, topic, sample in reversed(candidates):
                if stamp > start + span:
                    break
                if stamp > closest[topic][0]:
                    closest[topic] = stamp, sample
            return [sample for _, sample in closest.values()]
        best_span = span if best_span is None else min(span, best_span)
    raise NoMatch(
        f"No group with header span <= {limit} ns at log {requested} ns. "
        f"Smallest available span was {best_span} ns"
    )


def select(
    reader,
    topics,
    requested,
    tolerance,
    clock,
    row,
    header_cache=None,
    *,
    anchor=None,
    anchor_tie=0,
    past=False,
    sync_within=None,
    max_stamp_age=None,
):
    low = max(0, requested - tolerance)
    high = min(1 << 64, requested + (0 if past else tolerance) + 1)
    anchor_row = None
    if clock == "log":
        # Read the exact anchor alongside data so equal-log messages preserve
        # MCAP reader order, even if anchor messages share a time and payload.
        streams = [*topics, anchor] if anchor else topics
        records = reader.iter_messages(topics=streams, starting_at=low, ending_before=high)
    elif header_cache is not None:
        records = _by_stamp(reader, topics, requested, header_cache)
    else:
        records = reader.iter_messages(topics=topics)
    best = {}
    candidates = []
    need_stamp = sync_within is not None or max_stamp_age is not None
    for i, (_, ch, msg) in enumerate(records):
        if ch.topic == anchor:
            if msg.log_time == requested:
                if anchor_tie == 0:
                    anchor_row = row(msg, i)
                anchor_tie -= 1
            continue
        t = msg.log_time if clock == "log" else cdr.raw_header(msg.data)[0]
        if clock == "header" and t <= 0:
            continue
        if not low <= t < high:
            continue
        if need_stamp:
            stamp, _ = cdr.raw_header(msg.data)
            if stamp <= 0:
                continue
            if (
                max_stamp_age is not None
                and not requested - max_stamp_age <= stamp <= requested
            ):
                continue
            if sync_within is not None:
                candidates.append((stamp, ch.topic, row(msg, i)))
                continue
        rank = (abs(t - requested), t, msg.log_time, i)
        if ch.topic not in best or rank < best[ch.topic][0]:
            best[ch.topic] = rank, row(msg, i)
    found = {topic for _, topic, _ in candidates} if sync_within is not None else best.keys()
    if missing := set(topics) - found:
        detail = " with a positive header" if need_stamp else ""
        if max_stamp_age is not None:
            detail += f" in [{requested - max_stamp_age}, {requested}] ns"
        raise NoMatch(
            f"No observation{detail} in {clock} range [{low}, {high}) ns "
            f"for {sorted(missing)} (query {requested} ns)"
        )
    if sync_within is not None:
        selected = _synchronize(candidates, len(topics), sync_within, requested)
    else:
        selected = [item[1] for item in best.values()]
    if anchor is not None:
        if anchor_row is None:
            raise ValueError("Anchor disappeared while reading the recording")
        selected.append(anchor_row)
    return sorted(selected, key=lambda r: (r.log, r.order))
