"""Copy exactly the requested sensor observations and their TF dependencies."""

from __future__ import annotations

import heapq
import os
import re
import tempfile
from collections import Counter
from dataclasses import dataclass, field
from hashlib import sha256
from pathlib import Path
from typing import NamedTuple

from mcap.reader import make_reader
from mcap.writer import Writer

from . import cdr
from .seek import Match, Selection, frame_message, select, summarize
from .tree import MissingTransform, Tree

TF = "tf2_msgs/TFMessage"
LASER = "sensor_msgs/LaserScan"


class Row(NamedTuple):
    channel: int
    log: int
    publish: int
    seq: int
    data: bytes
    order: int


def _row(message, order=0):
    return Row(
        message.channel_id,
        message.log_time,
        message.publish_time,
        message.sequence,
        bytes(message.data),
        order,
    )


@dataclass
class Report:
    start_ns: int
    end_ns: int
    target: str | None
    sensors: dict[str, int]
    paths: list[dict]
    tf_messages: int
    before: int
    after: int
    needs_context: int
    first_log_ns: int
    last_log_ns: int
    matches: list[Match] = field(default_factory=list)
    coverage_end_ns: int | None = None
    selection: Selection | None = None


def _metadata(reader):
    if reader.get_header().profile != "ros2":
        raise ValueError("Expected an MCAP with the ros2 profile")
    meta = reader.get_summary()
    if not meta or not meta.chunk_indexes or not meta.channels or not meta.statistics:
        raise ValueError("Need a chunk-indexed MCAP with channels and statistics")
    return meta


def _wire(meta, channel):
    schema = meta.schemas.get(channel.schema_id)
    if channel.message_encoding != "cdr" or not schema:
        raise ValueError(f"{channel.topic} needs a schema and cdr encoding")
    return schema


def _message_type(schema):
    """MCAP writers use both pkg/msg/Type and pkg/Type names."""
    return schema.name.replace("/msg/", "/")


def _has_header(schema):
    if schema.encoding == "ros2msg":
        for line in schema.data.splitlines():
            line = line.partition(b"#")[0].strip()
            if not line or re.match(rb"^\w+\s+[A-Z][A-Z0-9_]*\s*=", line):
                continue
            fields = line.split()
            if (
                len(fields) >= 2
                and fields[0] in (b"std_msgs/Header", b"std_msgs/msg/Header")
                and fields[1] == b"header"
            ):
                return True
            break
    return False


def _sensor(meta, channel):
    if not _has_header(_wire(meta, channel)):
        raise ValueError(f"{channel.topic} needs ros2msg with a leading std_msgs/Header header")


def _names(topics):
    names = [topics] if isinstance(topics, str) else list(dict.fromkeys(topics))
    if not all(isinstance(name, str) and name for name in names):
        raise ValueError("Expected nonempty names")
    return names


def _by_type(meta, keep_types, excluded):
    """Choose complete topics. Do not let an unrequested schema slip into a clip."""
    wanted = {name.replace("/msg/", "/") for name in keep_types}
    available = {}
    for ch in meta.channels.values():
        if ch.topic in excluded:
            continue
        schema = meta.schemas.get(ch.schema_id)
        name = _message_type(schema) if schema else None
        available.setdefault(ch.topic, set()).add(name)
    found = set()
    selected = []
    for topic, names in available.items():
        if names & wanted:
            if len(names) != 1:
                raise ValueError(f"Multiple schemas on --keep-type topic {topic}")
            selected.append(topic)
            found.update(names)
    if wanted - found:
        raise ValueError(f"No topics of type {sorted(wanted - found)}")
    return selected


def _index(reader, meta, dynamic, static, bounds):
    if dynamic == static:
        raise ValueError("TF topics must be distinct")
    links = Tree[Row](bounds)
    for ch in meta.channels.values():
        if ch.topic in (dynamic, static) and _message_type(_wire(meta, ch)) != TF:
            raise ValueError(f"Expected {TF} on {ch.topic}")
    records = reader.iter_messages(topics=[dynamic, static], log_time_order=False)
    for i, (_, ch, msg) in enumerate(records):
        row = _row(msg, i)
        for tf in cdr.transforms(msg.data):
            links.add(tf, ch.topic == static, row)
    links.seal()
    return links


def _write(stream, meta, records):
    writer = Writer(stream)
    writer.start(profile="ros2")
    channel_ids = {}
    schema_ids = {}
    for row in records:
        if row.channel not in channel_ids:
            channel = meta.channels[row.channel]
            schema = meta.schemas[channel.schema_id]
            if schema.id not in schema_ids:
                schema_ids[schema.id] = writer.register_schema(
                    schema.name, schema.encoding, schema.data
                )
            channel_ids[row.channel] = writer.register_channel(
                channel.topic, channel.message_encoding, schema_ids[schema.id], channel.metadata
            )
        writer.add_message(channel_ids[row.channel], row.log, row.data, row.publish, row.seq)
    writer.finish()


def _version(file):
    s = os.fstat(file.fileno())
    return s.st_dev, s.st_ino, s.st_size, s.st_mtime_ns, s.st_ctime_ns


def _publish(path, reader_file, version, meta, records):
    # Keep an existing path (including a symlink) intact even in a race.
    with tempfile.TemporaryDirectory(dir=path.parent, prefix=".bagframe-") as folder:
        stage = Path(folder) / "clip.mcap"
        with stage.open("xb") as staged:
            _write(staged, meta, records)
        if _version(reader_file) != version:
            raise ValueError("Source changed while reading")
        os.link(stage, path)


def _ns(value, label):
    if type(value) is not int or not 0 <= value <= 1 << 64:
        raise ValueError(f"Expected non-negative integer {label}")


def describe(source, *, dynamic="/tf", static="/tf_static"):
    """List topics and the frame tree without decoding any sensor data."""
    with open(source, "rb") as f:
        reader = make_reader(f, validate_crcs=True)
        meta = _metadata(reader)
        tree = _index(reader, meta, dynamic, static, (0, 0))
        stat = meta.statistics
        topics = Counter()
        keepable = {}
        for ch in meta.channels.values():
            if ch.topic not in (dynamic, static):
                try:
                    schema = _wire(meta, ch)
                except ValueError:
                    continue
                n = stat.channel_message_counts.get(ch.id, 0)
                keepable.setdefault(ch.topic, []).append(
                    {"schema": schema.name, "messages": n, "header": _has_header(schema)}
                )
                if _has_header(schema):
                    topics[ch.topic] += n
        return {
            "start_ns": stat.message_start_time,
            "last_ns": stat.message_end_time,
            "topics": dict(topics),
            "keepable": keepable,
            "frames": {
                k: {"parent": v.parent, "static": v.static, "samples": v.count}
                for k, v in sorted(tree.links.items())
            },
        }


class Recording:
    """Reuse a full TF history for repeated queries on one closed, local file.

    The first TF query indexes whole TF messages. No sensor payloads or open
    file are kept between calls. Queries using only keep do not scan TF.
    Use the standalone cut() for one-off queries or limited memory.
    """

    def __init__(self, source, *, dynamic="/tf", static="/tf_static"):
        self._source = Path(source).absolute()
        self._topics = dynamic, static
        self._headers = {}
        self._anchors = {}
        self._tree = None
        if dynamic == static:
            raise ValueError("TF topics must be distinct")
        with self._source.open("rb") as f:
            self._version = _version(f)
            reader = make_reader(f, validate_crcs=True)
            _metadata(reader)
            self._check(f)

    def _check(self, f):
        if self._version != _version(f):
            raise ValueError("Source changed since indexing. Rebuild the Recording")

    def cut(self, output=None, **selection) -> Report:
        """Use the same selection arguments as cut(), with TF topics set at construction."""
        dynamic, static = self._topics
        return cut(self, output, dynamic=dynamic, static=static, **selection)


def cut(
    source,
    output=None,
    *,
    topics=(),
    target=None,
    keep=(),
    keep_types=(),
    anchor=None,
    start_ns=None,
    end_ns=None,
    frame=None,
    offset_ns=None,
    duration_ns=None,
    at_ns=None,
    at_offset_ns=None,
    stamp_ns=None,
    within_ns=None,
    past=False,
    sync_within_ns=None,
    max_stamp_age_ns=None,
    span_ns=None,
    laser_span=False,
    dynamic="/tf",
    static="/tf_static",
) -> Report:
    """Cut [start_ns, end_ns) in log time or select one zero-based message.

    Use at_offset_ns (relative to first log time), at_ns (absolute log),
    or stamp_ns (absolute sensor time) for one nearest message per topic.
    within_ns is an inclusive tolerance, default 50 ms. The earlier time wins.
    For log queries, keep and keep_types copy additional topics without TF.
    With anchor and frame, keep the exact indexed anchor message and query
    other topics at its log time. Header bounds apply only to those other topics.
    past=True restricts data to [query-within_ns, query] by MCAP log time.
    sync_within_ns jointly chooses a group with bounded ROS header span.
    max_stamp_age_ns also bounds header ages against the request. These two
    options require past=True and valid, comparable ROS header timestamps.
    span_ns extends TF coverage after each header. laser_span derives it from
    the number of rays and time_increment of each LaserScan.

    The sensor header selects TF samples. All time arguments are integer
    nanoseconds. Omitting output performs the exact same dependency analysis.
    """
    topics, keep, keep_types = _names(topics), _names(keep), _names(keep_types)
    if (
        not (topics or keep or keep_types)
        or {dynamic, static}.intersection(topics + keep)
        or dynamic == static
    ):
        raise ValueError("Select sensor topics distinct from the two TF topics")
    if topics:
        if target is None:
            raise ValueError("Set --target for transformed topics, or use --keep without TF")
        target = cdr.name(target)
    elif target is not None or span_ns is not None or laser_span:
        raise ValueError("A TF target or span requires at least one transformed topic")
    if type(past) is not bool:
        raise ValueError("Expected a boolean for past")
    if anchor is not None:
        if not isinstance(anchor, str) or not anchor or anchor in (dynamic, static):
            raise ValueError("Select a non-TF anchor topic")
        if frame is None or any(x is not None for x in (stamp_ns, at_ns, at_offset_ns)):
            raise ValueError("--anchor requires --frame and no other time selector")
        _ns(frame, "frame index")
    elif (past or keep or keep_types) and at_ns is None and at_offset_ns is None:
        raise ValueError("--past, --keep and --keep-type require --at, --at-ns or --anchor")
    need_stamp = sync_within_ns is not None or max_stamp_age_ns is not None
    if need_stamp and not past:
        raise ValueError("--sync-within and --max-stamp-age require --past")
    if sync_within_ns is not None:
        _ns(sync_within_ns, "maximum header span")
    if max_stamp_age_ns is not None:
        _ns(max_stamp_age_ns, "maximum header age")
    path = Path(output) if output is not None else None
    if path is not None and os.path.lexists(path):
        raise FileExistsError(f"Refusing to replace {path}")
    cached = source if isinstance(source, Recording) else None
    if cached and cached._topics != (dynamic, static):
        raise ValueError("TF topics differ from the Recording")
    with open(cached._source if cached else source, "rb") as f:
        version = _version(f)
        if cached:
            cached._check(f)
        reader = make_reader(f, validate_crcs=True)
        meta = _metadata(reader)
        if keep_types:
            keep = _names(keep + _by_type(meta, keep_types, (dynamic, static, anchor)))
        if duplicate := set(topics) & set(keep):
            raise ValueError(f"Select either --topic or --keep for {sorted(duplicate)}")
        all_topics = topics + keep
        if anchor in all_topics:
            raise ValueError("Choose an anchor distinct from the requested observations")
        if sync_within_ns is not None and len(all_topics) < 2:
            raise ValueError("--sync-within requires at least two topics")
        requested_topics = all_topics + ([anchor] if anchor else [])
        unknown = set(requested_topics) - {c.topic for c in meta.channels.values()}
        if unknown:
            raise ValueError(f"Missing topics: {sorted(unknown)}")
        for ch in meta.channels.values():
            if ch.topic in topics or (need_stamp and ch.topic in keep):
                _sensor(meta, ch)
            elif ch.topic in keep or ch.topic == anchor:
                _wire(meta, ch)
        if cached and topics and cached._tree is None:
            cached._tree = _index(reader, meta, dynamic, static, None)
        selected = None
        matches = []
        clock = "header" if stamp_ns is not None else "log"
        requested = None
        anchor_tie = 0
        if anchor is not None:
            anchor_index = frame
            msg, anchor_tie = frame_message(
                reader, anchor, frame, cached._anchors if cached else None
            )
            at_ns, frame = msg.log_time, None
        seeks = [v for v in (at_ns, at_offset_ns, stamp_ns) if v is not None]
        if span_ns is not None:
            _ns(span_ns, "TF span")
        if type(laser_span) is not bool or (laser_span and span_ns is not None):
            raise ValueError("Choose either a fixed TF span or LaserScan timing")
        if laser_span and not any(
            ch.topic in topics and _message_type(_wire(meta, ch)) == LASER
            for ch in meta.channels.values()
        ):
            raise ValueError("--laser-span needs a sensor_msgs/msg/LaserScan topic")
        if within_ns is not None:
            _ns(within_ns, "tolerance")
            if not seeks:
                raise ValueError("--within requires an at or stamp query")
        if seeks:
            if len(seeks) != 1 or any(
                x is not None for x in (frame, start_ns, end_ns, offset_ns, duration_ns)
            ):
                raise ValueError("Choose a single nearest time, frame index or time window")
            _ns(seeks[0], "query time")
            requested = seeks[0]
            if at_offset_ns is not None:
                requested += meta.statistics.message_start_time
            if requested >= 1 << 64 or (clock == "header" and not requested):
                raise ValueError("Query time outside the supported clock range")
            within_ns = 50_000_000 if within_ns is None else within_ns
            selected = select(
                reader,
                all_topics,
                requested,
                within_ns,
                clock,
                _row,
                cached._headers if cached else None,
                anchor=anchor,
                anchor_tie=anchor_tie,
                past=past,
                sync_within=sync_within_ns,
                max_stamp_age=max_stamp_age_ns,
            )
            start_ns, end_ns = selected[0].log, selected[-1].log + 1
        elif frame is not None:
            _ns(frame, "frame index")
            if len(topics) != 1 or any(
                x is not None for x in (start_ns, end_ns, offset_ns, duration_ns)
            ):
                raise ValueError("A frame index needs exactly one topic and no time window")
            message, _ = frame_message(reader, topics[0], frame)
            selected = [_row(message)]
            start_ns, end_ns = selected[0].log, selected[0].log + 1
        else:
            if offset_ns is not None:
                if start_ns is not None:
                    raise ValueError("Choose an absolute start or an offset")
                _ns(offset_ns, "offset")
                start_ns = meta.statistics.message_start_time + offset_ns
            if start_ns is None:
                start_ns = meta.statistics.message_start_time
            _ns(start_ns, "start")
            if duration_ns is not None:
                if end_ns is not None:
                    raise ValueError("Choose a duration or an absolute end")
                _ns(duration_ns, "duration")
                end_ns = start_ns + duration_ns
            _ns(end_ns, "end or duration")
            if end_ns <= start_ns:
                raise ValueError("The requested interval must have positive duration")

        def observations():
            if selected is not None:
                yield from selected
                return
            for _, _, msg in reader.iter_messages(
                topics=topics, starting_at=start_ns, ending_before=end_ns
            ):
                yield _row(msg)

        needed: set[Row] = set()
        counts = Counter()
        paths = {}
        context = 0
        first, last = end_ns, start_ns
        queries = []
        for row in observations():
            channel = meta.channels[row.channel]
            topic = channel.topic
            counts[topic] += 1
            first, last = min(first, row.log), max(last, row.log)
            schema = _wire(meta, channel)
            if topic in keep or topic == anchor:
                stamp, sensor = (
                    cdr.raw_header(row.data) if _has_header(schema) else (None, None)
                )
                until = None
            else:
                stamp, sensor = cdr.header(row.data)
                duration = span_ns or 0
                if laser_span and _message_type(schema) == LASER:
                    duration = cdr.laser_span(row.data)
                until = stamp + duration
                _ns(until, "end of TF interval")
                queries.append((stamp, sensor, topic, until))
            if requested is not None:
                delta = (stamp if clock == "header" else row.log) - requested
                matches.append(
                    Match(
                        topic,
                        clock,
                        requested,
                        row.log,
                        stamp,
                        delta,
                        until,
                        sensor,
                        row.publish,
                        row.channel,
                        row.seq,
                        schema.name,
                        sha256(row.data).hexdigest(),
                        anchor_frame=anchor_index if topic == anchor else None,
                    )
                )
        if empty := set(requested_topics) - set(counts):
            raise ValueError(f"No observations in this window for {sorted(empty)}")
        coverage_end = None
        if queries:
            coverage_end = max(q[3] for q in queries)
            bounds = min(queries)[0], coverage_end
            tree = cached._tree if cached else _index(reader, meta, dynamic, static, bounds)
        for stamp, sensor, topic, until in queries:
            try:
                ids = tree.required(sensor, target, stamp, until)
            except MissingTransform as e:
                raise MissingTransform(f"{topic}, {sensor} at {stamp} ns: {e}") from e
            needed.update(ids)
            if any(not start_ns <= tf_row.log < end_ns for tf_row in ids):
                context += 1
            if sensor not in paths:
                paths[sensor] = {
                    "source": sensor,
                    "edges": [
                        {
                            "child": k,
                            "parent": tree.links[k].parent,
                            "static": tree.links[k].static,
                        }
                        for k in tree.path(sensor, target)
                    ],
                }
        tf = sorted(needed, key=lambda r: (r.log, r.order))
        selection = None
        if requested is not None:
            selection = summarize(
                matches, tf, past, within_ns, sync_within_ns, max_stamp_age_ns
            )
        if tf:
            first, last = min(first, tf[0].log), max(last, tf[-1].log)
        if path is not None:
            records = heapq.merge(tf, observations(), key=lambda r: r.log)
            _publish(path, f, version, meta, records)
        elif _version(f) != version:
            raise ValueError("Source changed while reading")
        return Report(
            start_ns,
            end_ns,
            target,
            dict(counts),
            list(paths.values()),
            len(tf),
            sum(r.log < start_ns for r in tf),
            sum(r.log >= end_ns for r in tf),
            context,
            first,
            last,
            matches,
            coverage_end,
            selection,
        )
