"""Reproduce the timestamp comparison in video.md (Python 3.12)."""

import argparse
import csv
import itertools
import sys
import tarfile
from bisect import bisect_left, bisect_right
from collections import defaultdict
from decimal import Decimal
from hashlib import file_digest
from math import prod
from pathlib import Path
from statistics import median

import pandas as pd
from mcap.reader import make_reader

from bagframe import NoMatch, Timeline

MS = 1_000_000
WIDTH = 50 * MS
BAGS = {
    "192838": "a487fe2c4cd00e979bf4357f30e7b3bd2061a71d34e6dd0d076f63aae8523825",
    "200859": "a2e0da8ed4d37a2ef3402418914f8dc06f6002f7094f56b2b1a80d06d385731c",
    "204822": "0bfe8974d21c9d68f667931d04429528d4b85ea4d6765c6f1a45a9528029ade1",
    "0": "d3ed7893ce5c4e539e5b81fddd670089056df693085cdeea771e45548ccc7bad",
    "32": "54a66839614a9b1a72f75fd03b4949a1f80d347f251fef857b8f55ff2e80bbfe",
    "9": "c24e357416007b3493aa294a9b7f2a86fd3b464e5b746312626a2fd1e2c8804b",
}
TUM = {
    "xyz": "a0236d97b8c30cd93b653656d2b6c293ff7c982a4130ef2a1a8beecdb124ef98",
    "desk": "e983d6830916e66dc4a46a71368046b149b283de87769690e7aa4e0b9483530c",
    "rpy": "78103722a25873dbbb4de027eaa8c810a6382100691f02b6cf95c3adc91c4ac1",
}


def check(path, digest):
    with path.open("rb") as stream:
        assert file_digest(stream, "sha256").hexdigest() == digest, path


def recorded(folder, key):
    """Use *one* clock for all data, including the query joint stream."""
    path = folder / f"{key}.mcap"
    check(path, BAGS[key])
    streams = defaultdict(list)
    with path.open("rb") as f:
        for schema, channel, msg in make_reader(f, validate_crcs=True).iter_messages():
            if channel.topic == "/joint_states" or (
                schema.name == "sensor_msgs/msg/CompressedImage"
                and channel.topic.endswith("/compressed")
            ):
                streams[channel.topic].append(msg.log_time)
    queries = streams.pop("/joint_states")
    assert len(streams) == (2 if len(key) == 6 else 3)
    return dict(sorted(streams.items())), queries


def freiburg(folder, key):
    path = folder / f"rgbd_dataset_freiburg1_{key}.tgz"
    check(path, TUM[key])
    series = {}
    with tarfile.open(path, "r|gz") as data:
        for entry in data:
            name = Path(entry.name).name
            if name in ("rgb.txt", "depth.txt", "groundtruth.txt"):
                series[name] = [
                    int(Decimal(line.split()[0].decode()) * 10**9)
                    for line in data.extractfile(entry)
                    if line.strip() and not line.startswith(b"#")
                ]
    queries = series.pop("groundtruth.txt")
    return dict(sorted(series.items())), queries


def nearest_rows(streams, queries):
    """pandas.merge_asof. Look up row IDs so missing values never cast large times."""
    keys = pd.DataFrame({"ns": queries})
    nearest = []
    for ts in streams.values():
        rows = pd.DataFrame({"ns": ts, "i": range(len(ts))})
        matches = pd.merge_asof(keys, rows, on="ns", direction="nearest", tolerance=WIDTH)
        nearest.append([None if pd.isna(i) else ts[int(i)] for i in matches.i])
    return list(zip(*nearest))


def spread(row):
    return max(row) - min(row)


def center(row, t):
    return max(abs(v - t) for v in row)


def score(row, t):
    return (
        center(row, t),
        spread(row),
        min(row),
        tuple((abs(x - t), x) for x in row),
    )


def best(rows, t, span):
    valid = (row for row in rows if spread(row) <= span)
    return min(valid, key=lambda row: score(row, t), default=None)


def exhaustive(windows, t, span):
    return best(itertools.product(*windows), t, span)


def by_reference(windows, anchor):
    return tuple(min(w, key=lambda x: (abs(x - anchor), x)) for w in windows)


def all_references(windows, direct, t, span):
    # Also keep independent nearest as an option. Try all frames, even
    # when it already passed. Use the same ranking as exhaustive search.
    anchors = itertools.chain.from_iterable(windows)
    candidate_rows = (by_reference(windows, anchor) for anchor in anchors)
    return best(itertools.chain((direct,), candidate_rows), t, span)


def check_reference_control():
    # Four-camera illustration in video.md. Every reference leads to a
    # different frame in the third or fourth stream than the feasible tuple.
    windows = [[2], [12], [0, 11], [3, 14]]
    t, span = 2, 10
    assert all_references(windows, by_reference(windows, t), t, span) is None
    exact = exhaustive(windows, t, span)
    assert exact == (2, 12, 11, 3)
    line = Timeline({str(i): row for i, row in enumerate(windows)})
    result = line.at(t, within_ns=12, sync_within_ns=span)
    assert tuple(m.time_ns for m in result.matches) == exact


def measure(label, streams, queries):
    timeline = Timeline(streams)
    nearest = nearest_rows(streams, queries)
    for ms in (10, 20, 40):
        span = ms * MS
        joined = anchored = accepted = possible = 0
        added_errors, worst, baseline_worst, unique = [], [], [], set()
        candidate_bound = combinations = 0
        same = tie_break = narrower = 0
        gaps = []
        for t, direct in zip(queries, nearest):
            windows = [
                ts[bisect_left(ts, t - WIDTH) : bisect_right(ts, t + WIDTH)]
                for ts in streams.values()
            ]
            assert all(windows) == (None not in direct)
            if all(windows):
                candidate_bound += sum(map(len, windows))
                combinations += prod(map(len, windows))
            expected = exhaustive(windows, t, span)
            try:
                match = timeline.at(t, within_ns=WIDTH, sync_within_ns=span)
            except NoMatch:
                assert expected is None
            else:
                assert tuple(m.time_ns for m in match.matches) == expected
                assert tuple(m.nearest_delta_ns + t for m in match.matches) == direct
                unique.add(expected)
                accepted += 1
                worst.append(center(expected, t))
                baseline_worst.append(center(direct, t))
            if None in direct:
                assert expected is None
                continue
            possible += 1
            expanded = all_references(windows, direct, t, span)
            if expanded is not None:
                assert expected is not None and score(expected, t) <= score(expanded, t)
                if expected == expanded:
                    same += 1
                elif center(expected, t) == center(expanded, t):
                    tie_break += 1
                else:
                    gaps.append(center(expanded, t) - center(expected, t))
                    narrower += int(spread(expanded) < spread(expected))
            if spread(direct) <= span:
                joined += 1
                anchored += 1
                continue

            # Try *every* independently nearest camera as reference. Keep each
            # other camera's closest sample to it inside the same outer window.
            if any(spread(by_reference(windows, a)) <= span for a in direct):
                anchored += 1
            if expected is not None:
                added_errors.append(center(expected, t) - center(direct, t))

        expanded_count = same + tie_break + len(gaps)
        assert joined <= anchored <= expanded_count <= accepted <= possible
        yield {
            "recording": label,
            "cameras": len(streams),
            "queries": len(queries),
            "span_ms": ms,
            "in_window": possible,
            "pandas_nearest": joined,
            "nearest_plus_references": anchored,
            "all_references": expanded_count,
            "all_references_same_tuple": same,
            "all_references_farther": len(gaps),
            "all_references_narrower_when_farther": narrower,
            "all_references_tie_break": tie_break,
            "all_references_total_extra_ns": sum(gaps),
            "all_references_max_extra_ns": max(gaps, default=0),
            "bagframe_and_exhaustive": accepted,
            "distinct_groups": len(unique),
            "nearest_median_on_accepted_ms": round(median(baseline_worst) / MS, 3)
            if worst
            else "",
            "median_max_distance_ms": round(median(worst) / MS, 3) if worst else "",
            "max_distance_ns": max(worst, default=""),
            "heap_steps_upper": candidate_bound,
            "exhaustive_tuples": combinations,
            "extra_median_cost_ms": round(median(added_errors) / MS, 3) if added_errors else "",
        }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("--tum", action="store_true")
    args = parser.parse_args()
    check_reference_control()
    out = None
    for key in [*BAGS, *(TUM if args.tum else {})]:
        if key in TUM:
            label = f"TUM-{key}"
            data = freiburg(args.folder, key)
        else:
            label = ("Franka-" if len(key) == 6 else "ROBOTIS-") + key
            data = recorded(args.folder, key)
        for row in measure(label, *data):
            if out is None:
                out = csv.DictWriter(sys.stdout, row.keys(), lineterminator="\n")
                out.writeheader()
            out.writerow(row)


if __name__ == "__main__":
    main()
