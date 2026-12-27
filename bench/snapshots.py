"""Check the CLI and API on four real bimanual recordings. See snapshots.md."""

import argparse
import csv
import json
import math
import os
import re
import struct
import subprocess
import sys
import tempfile
from bisect import bisect_left, bisect_right
from collections import Counter
from hashlib import file_digest, sha256
from itertools import pairwise, product
from pathlib import Path
from statistics import median
from typing import NamedTuple

from mcap.reader import make_reader

from bagframe import NoMatch, Recording

SAMPLES = {
    "251110_173213": "43ec38b592b95bfa7cbdedf490b379dc8d11030a5911bfb7e07da008e313b69b",
    "251107_094727": "fb927e9d8685b2a77c98570bbd896fea221c177e550ebd98b4e776af1a3ba0e9",
    "251110_114131": "3006006a2f1e8793d9b8edf8ede93c6130e9bdb105a62d9b0085e1a43c40f43c",
    "260130_095315": "486ac0747e4b9e1efc880edd17ab33c174095991877cba9fae4b3a5722f03d59",
}
TOPICS = [
    f"/camera_{camera}/color/image_raw/compressed"
    for camera in ("high", "low", "left_wrist", "right_wrist")
] + ["io_teleop/joint_states"]
COMMAND = "io_teleop/joint_cmd"
AGE = 100_000_000
SPAN = 40_000_000
ROS = (
    "ros:jazzy-ros-base@sha256:87607f86c5b50042f4f0c966554e0e0b8ebf31b95834b7fd37855a81995be363"
)


class Sample(NamedTuple):
    log: int
    stamp: int
    topic: int
    sha: str
    publish: int
    sequence: int


def streams(path):
    """The pinned files all have little-endian CDR with a leading std_msgs/Header."""
    by_topic = [[] for _ in TOPICS]
    commands, events = [], []
    with path.open("rb") as stream:
        reader = make_reader(stream, validate_crcs=True)
        for _, ch, m in reader.iter_messages():
            if ch.topic not in TOPICS and ch.topic != COMMAND:
                continue
            assert m.data[:2] == b"\0\1"
            sec, ns = struct.unpack_from("<iI", m.data, 4)
            idx = -1 if ch.topic == COMMAND else TOPICS.index(ch.topic)
            record = Sample(
                m.log_time,
                sec * 10**9 + ns,
                idx,
                sha256(m.data).hexdigest(),
                m.publish_time,
                m.sequence,
            )
            if idx == -1:
                commands.append(record)
                continue
            by_topic[idx].append(record)
            events.append(record)
    # No ambiguity about which original log message a tuple refers to here.
    for series in by_topic:
        assert all(a.log < b.log for a, b in pairwise(series))
        assert all(s.stamp > 0 for s in series)
    return by_topic, events, commands


def ros_groups(events):
    """Reuse the newest emitted group for subsequent command lookups."""
    path = Path(__file__).with_name("native_sync.py").resolve()
    cmd = [
        "docker",
        "run",
        "--rm",
        "-i",
        "--network",
        "none",
        "--user",
        f"{os.getuid()}:{os.getgid()}",
        "--mount",
        f"type=bind,source={path},target=/sync.py,readonly",
        ROS,
        "python3",
        "/sync.py",
    ]
    payload = [[(s.topic, s.stamp) for s in events], len(TOPICS), SPAN]
    output = subprocess.check_output(cmd, input=json.dumps(payload).encode())
    callbacks = [[events[i] for i in group] for group in json.loads(output)]
    assert all([x.topic for x in group] == list(range(len(TOPICS))) for group in callbacks)
    assert all(skew(group) <= SPAN for group in callbacks)
    return callbacks


def seed(path, cli, t, dest):
    """An empty interval at t+1 with last-per-channel gives log_time <= t."""
    pattern = "^(" + "|".join(map(re.escape, TOPICS)) + ")$"
    cmd = [
        cli,
        "filter",
        str(path),
        "-y",
        pattern,
        "-l",
        pattern,
        "-S",
        str(t + 1),
        "-E",
        str(t + 1),
        "-o",
        str(dest),
    ]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    actual, _, _ = streams(dest)
    dest.unlink()
    return actual


def skew(group):
    return max(r.stamp for r in group) - min(r.stamp for r in group)


def exhaustive(window):
    """Enumerate the product of five streams. Cost grows quickly with topic count."""
    ans = best = None
    for group in product(*window):
        stamps = [r.stamp for r in group]
        low, high = min(stamps), max(stamps)
        if high - low <= SPAN:
            # Newest lower endpoint, narrowest span, latest per-topic
            # stamps then earliest log copies.
            key = -low, high, tuple((-r.stamp, r.log) for r in group)
            if best is None or key < best:
                best, ans = key, list(group)
    return ans


def lagging(window):
    """Select the nearest stamp on each topic to the slowest latest header."""
    if not all(window):
        return None
    stamp = min(max(r.stamp for r in series) for series in window)
    return [min(w, key=lambda x: (abs(x.stamp - stamp), x.stamp, x.log)) for w in window]


def batch(log, i, command, dest, guard=False):
    """Exercise the installed bagframe package, including occasional round trips."""
    t = command.log
    selector = (
        {"at_ns": t, "max_stamp_age_ns": AGE} if guard else {"anchor": COMMAND, "frame": i}
    )
    try:
        result = log.cut(
            dest,
            keep=TOPICS,
            **selector,
            past=True,
            within_ns=AGE,
            sync_within_ns=SPAN,
        )
    except NoMatch:
        assert dest is None or not dest.exists()
        return None
    data = {m.topic: m for m in result.matches}
    if not guard:
        m = data[COMMAND]
        assert m.anchor_frame == i
        assert (
            Sample(m.log_ns, m.stamp_ns, -1, m.payload_sha256, m.publish_ns, m.sequence)
            == command
        )
    rows = [
        Sample(m.log_ns, m.stamp_ns, i, m.payload_sha256, m.publish_ns, m.sequence)
        for i, m in enumerate(data[k] for k in TOPICS)
    ]
    assert len(data) == len(result.matches) == len(TOPICS) + int(not guard)
    assert result.selection.stamp_span_ns == skew(rows)
    assert result.selection.query_minus_oldest_stamp_ns == t - min(r.stamp for r in rows)
    assert all(0 <= t - x.log <= AGE for x in rows) and skew(rows) <= SPAN
    if dest is not None:
        actual, _, commands = streams(dest)
        assert actual == [[s] for s in rows]
        assert commands == [command]
        dest.unlink()
    return rows


class Score:
    def __init__(self):
        self.counts = Counter()
        self.header_ages = []
        self.groups = set()
        self.cameras = set()

    def add(self, t, rows):
        if not rows:
            self.counts["absent"] += 1
        elif not all(t - AGE <= r.log <= t for r in rows):
            self.counts["age"] += 1
        elif skew(rows) > SPAN:
            self.counts["span"] += 1
        else:
            self.counts["hit"] += 1
            self.header_ages.append((t - min(r.stamp for r in rows)) / 1e6)
            self.groups.add(tuple(r.log for r in rows))
            self.cameras.add(tuple(r.log for r in rows[:-1]))

    def summary(self):
        ages = sorted(self.header_ages)
        return {
            "queries": self.counts.total(),
            **{key: self.counts[key] for key in ("hit", "age", "span", "absent")},
            "sets": len(self.groups),
            "camera_sets": len(self.cameras),
            "header_within_100ms": sum(0 <= age <= 100 for age in ages),
            "oldest_header_ms_p50": round(median(ages), 3) if ages else "",
            "oldest_header_ms_p95": round(ages[math.ceil(len(ages) * 0.95) - 1], 3)
            if ages
            else "",
        }


def compare_ties(window, rows):
    """Ablate the final choice of sample inside the optimal header interval."""
    lo, hi = min(x.stamp for x in rows), max(x.stamp for x in rows)
    early = [
        min((r for r in stream if lo <= r.stamp <= hi), key=lambda r: (r.stamp, r.log))
        for stream in window
    ]
    assert min(x.stamp for x in early) == lo and max(x.stamp for x in early) == hi
    assert all(new.stamp >= old.stamp for new, old in zip(rows, early, strict=True))
    return (
        rows[-1].stamp - early[-1].stamp,
        rows[-1].log - early[-1].log,
        rows[:-1] != early[:-1],
    )


def run(path, cli, dest, native, deltas):
    streams_by_topic, events, commands = streams(path)
    assert all(0 < r.stamp <= r.log for r in events)
    callbacks = ros_groups(events) if native else []
    callback_times = [max(r.log for r in group) for group in callbacks]
    assert callback_times == sorted(callback_times)
    log = Recording(path)
    scores = {name: Score() for name in ["latest", "lagging", "exhaustive", "bagframe"]}
    if native:
        scores["ros"] = Score()
    checks = {(2 * i + 1) * len(commands) // 200 for i in range(100)}
    verified = 0
    for i, command in enumerate(commands):
        t = command.log
        window = []
        latest = []
        for stream in streams_by_topic:
            end = bisect_right(stream, (t + 1,))
            window.append(stream[bisect_left(stream, (t - AGE,)) : end])
            latest.append(stream[end - 1 : end] if end else [])
        scores["latest"].add(t, [x[0] for x in latest] if all(latest) else None)
        scores["lagging"].add(t, lagging(window))
        if native:
            idx = bisect_right(callback_times, t)
            scores["ros"].add(t, callbacks[idx - 1] if idx else None)
        oracle = exhaustive(window)
        actual = batch(log, i, command, dest if i in checks else None)
        if actual != oracle:
            raise AssertionError(f"{path.stem} command {i} at {t}: {actual} vs {oracle}")
        scores["exhaustive"].add(t, oracle)
        scores["bagframe"].add(t, actual)
        if actual:
            deltas.append(compare_ties(window, actual))
        # On these files every stamp precedes its log time. Maximizing
        # the oldest stamp means another group cannot rescue a stale one.
        fresh = oracle if oracle and t - min(r.stamp for r in oracle) <= AGE else None
        assert batch(log, i, command, None, guard=True) == fresh
        if i in checks:
            if cli:
                assert seed(path, cli, t, dest) == latest
            verified += int(actual is not None)
    print(
        f"{path.stem} · {verified} clips checked, {len(checks) if cli else 0} CLI checks",
        file=sys.stderr,
        flush=True,
    )
    for name, score in scores.items():
        yield {
            "episode": path.stem,
            "span_ms": SPAN // 1_000_000,
            "method": name,
            **score.summary(),
        }


def main():
    global SPAN
    if not __debug__:
        sys.exit("Assertions are required")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", type=Path)
    parser.add_argument(
        "--mcap", help="Also compare the official 0.4.0 CLI on 100 queries per run"
    )
    parser.add_argument(
        "--ros", action="store_true", help="Run Jazzy message_filters via Docker"
    )
    parser.add_argument("--episode", choices=SAMPLES, action="append")
    parser.add_argument("--span-ms", type=int, choices=[20, 40, 60], default=40)
    args = parser.parse_args()
    SPAN = args.span_ms * 1_000_000
    if args.mcap:
        version = subprocess.check_output([args.mcap, "--version"], text=True).split()
        assert version[:2] == ["mcap", "0.4.0"]
    with tempfile.TemporaryDirectory() as tmp:
        out = None
        deltas = []
        for stem in args.episode or SAMPLES:
            path = args.inputs / f"{stem}.mcap"
            with path.open("rb") as stream:
                assert file_digest(stream, "sha256").hexdigest() == SAMPLES[stem]
            for row in run(path, args.mcap, Path(tmp) / "test.mcap", args.ros, deltas):
                if out is None:
                    out = csv.DictWriter(sys.stdout, fieldnames=list(row), lineterminator="\n")
                    out.writeheader()
                out.writerow(row)
                sys.stdout.flush()
        if deltas:
            headers, logs, changed = zip(*deltas, strict=True)
            print(
                f"Compared {len(deltas)} groups against earliest samples in the same interval. "
                f"Camera tuples changed {sum(changed)}. Medians include unchanged groups. "
                f"Newer joint headers {sum(x > 0 for x in headers)} (median {median(headers)} ns). "
                f"Newer joint logs {sum(x > 0 for x in logs)} (median {median(logs)} ns).",
                file=sys.stderr,
            )


if __name__ == "__main__":
    main()
