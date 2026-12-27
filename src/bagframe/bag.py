"""Copy exactly the requested sensor observations and their TF dependencies."""

from __future__ import annotations

import heapq
import os
import re
import tempfile
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path
from typing import NamedTuple

from mcap.reader import make_reader
from mcap.writer import Writer

from . import cdr
from .seek import Match, nearest
from .tree import MissingTransform, Tree

TF = "tf2_msgs/msg/TFMessage"
LASER = "sensor_msgs/msg/LaserScan"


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
    target: str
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


def _sensor(meta, channel):
    schema = _wire(meta, channel)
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
                return
            break
    raise ValueError(f"{channel.topic} needs ros2msg with a leading std_msgs/Header header")


def _index(reader, meta, dynamic, static, bounds):
    if dynamic == static:
        raise ValueError("TF topics must be distinct")
    links = Tree[Row](bounds)
    for ch in meta.channels.values():
        if ch.topic in (dynamic, static) and _wire(meta, ch).name != TF:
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
        for ch in meta.channels.values():
            if ch.topic not in (dynamic, static):
                try:
                    _sensor(meta, ch)
                except ValueError:
                    continue
                topics[ch.topic] += stat.channel_message_counts.get(ch.id, 0)
        return {
            "start_ns": stat.message_start_time,
            "last_ns": stat.message_end_time,
            "topics": dict(topics),
            "frames": {
                k: {"parent": v.parent, "static": v.static, "samples": v.count}
                for k, v in sorted(tree.links.items())
            },
        }


class Recording:
    """Reuse a full TF history for repeated queries on one closed, local file.

    The index retains whole TF messages, but no sensor payloads or open file.
    Use the standalone cut() for one-off queries or limited memory.
    """

    def __init__(self, source, *, dynamic="/tf", static="/tf_static"):
        self._source = Path(source).absolute()
        self._topics = dynamic, static
        self._headers = {}
        with self._source.open("rb") as f:
            self._version = _version(f)
            reader = make_reader(f, validate_crcs=True)
            self._tree = _index(reader, _metadata(reader), dynamic, static, None)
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
    topics,
    target,
    start_ns=None,
    end_ns=None,
    frame=None,
    offset_ns=None,
    duration_ns=None,
    at_ns=None,
    at_offset_ns=None,
    stamp_ns=None,
    within_ns=None,
    span_ns=None,
    laser_span=False,
    dynamic="/tf",
    static="/tf_static",
) -> Report:
    """Cut [start_ns, end_ns) in log time or select one zero-based message.

    Use at_offset_ns (relative to first log time), at_ns (absolute log),
    or stamp_ns (absolute sensor time) for one nearest message per topic.
    within_ns is an inclusive tolerance, default 50 ms. The earlier time wins.
    span_ns extends TF coverage after each header. laser_span derives it from
    the number of rays and time_increment of each LaserScan.

    The sensor header selects TF samples. All time arguments are integer
    nanoseconds. Omitting output performs the exact same dependency analysis.
    """
    target = cdr.name(target)
    topics = [topics] if isinstance(topics, str) else list(dict.fromkeys(topics))
    if (
        not topics
        or not all(isinstance(t, str) and t for t in topics)
        or {dynamic, static}.intersection(topics)
        or dynamic == static
    ):
        raise ValueError("Select sensor topics distinct from the two TF topics")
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
        unknown = set(topics) - {c.topic for c in meta.channels.values()}
        if unknown:
            raise ValueError(f"Missing topics: {sorted(unknown)}")
        for ch in meta.channels.values():
            if ch.topic in topics:
                _sensor(meta, ch)
        selected = None
        matches = []
        clock = "header" if stamp_ns is not None else "log"
        requested = None
        seeks = [v for v in (at_ns, at_offset_ns, stamp_ns) if v is not None]
        if span_ns is not None:
            _ns(span_ns, "TF span")
        if type(laser_span) is not bool or (laser_span and span_ns is not None):
            raise ValueError("Choose either a fixed TF span or LaserScan timing")
        if laser_span and not any(
            ch.topic in topics and _wire(meta, ch).name == LASER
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
            selected = nearest(
                reader,
                topics,
                requested,
                50_000_000 if within_ns is None else within_ns,
                clock,
                _row,
                cached._headers if cached else None,
            )
            start_ns, end_ns = selected[0].log, selected[-1].log + 1
        elif frame is not None:
            _ns(frame, "frame index")
            if len(topics) != 1 or any(
                x is not None for x in (start_ns, end_ns, offset_ns, duration_ns)
            ):
                raise ValueError("A frame index needs exactly one topic and no time window")
            for i, (_, _, msg) in enumerate(reader.iter_messages(topics=topics)):
                if i == frame:
                    selected = [_row(msg)]
                    break
            if selected is None:
                raise ValueError(f"No frame {frame} on {topics[0]}")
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
            topic = meta.channels[row.channel].topic
            stamp, sensor = cdr.header(row.data)
            counts[topic] += 1
            first, last = min(first, row.log), max(last, row.log)
            duration = span_ns or 0
            if laser_span and _wire(meta, meta.channels[row.channel]).name == LASER:
                duration = cdr.laser_span(row.data)
            until = stamp + duration
            _ns(until, "end of TF interval")
            if requested is not None:
                delta = (stamp if clock == "header" else row.log) - requested
                matches.append(Match(topic, clock, requested, row.log, stamp, delta, until))
            queries.append((stamp, sensor, topic, until))
        if empty := set(topics) - set(counts):
            raise ValueError(f"No observations in this window for {sorted(empty)}")
        bounds = min(queries)[0], max(q[3] for q in queries)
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
            bounds[1],
        )
