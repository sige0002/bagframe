"""Prepare command-anchored RoboRacer snapshots for the native TF oracle."""

import argparse
import re
import subprocess
from bisect import bisect_right
from collections import Counter
from hashlib import file_digest
from pathlib import Path

from prepare import SAMPLES, TF_TOPICS, read_messages, record_key, write_padded

from bagframe import Recording

ANCHOR = "/commands/motor/speed"
OBS = ["/scan", "/odom", "/drive"]
DATA = [ANCHOR, *OBS]
PAD = 50_000_000


def prepare(source, dest, cli):
    with source.open("rb") as stream:
        assert file_digest(stream, "sha256").hexdigest() == SAMPLES["roboracer"][2]
    assert subprocess.check_output([cli, "--version"], text=True).startswith("mcap 0.4.0 ")
    methods = {name: dest / f"1-{name}" for name in ("batch", "pad50", "seed")}
    dest.mkdir()
    for folder in methods.values():
        folder.mkdir()
    selected = {t: [] for t in [*DATA, *TF_TOPICS]}
    for row in read_messages(source, list(selected)):
        selected[row[1].topic].append(row)
    times = {t: [m.log_time for _, _, m in selected[t]] for t in DATA}
    pattern = "^(" + "|".join(map(re.escape, selected)) + ")$"
    history = Recording(source)
    totals = Counter()
    sizes = Counter()
    after = 0
    for n in range(100):
        idx = (2 * n + 1) * len(times[ANCHOR]) // 200
        t = times[ANCHOR][idx]
        # Separately selected most recent data per topic plus padded TF.
        records = [selected[topic][bisect_right(times[topic], t) - 1] for topic in DATA]
        assert records[0] == selected[ANCHOR][idx]
        assert all(0 <= t - m.log_time <= 100_000_000 for _, _, m in records)
        expected = Counter(map(record_key, records))
        paths = {k: folder / f"{n + 1:04d}.mcap" for k, folder in methods.items()}
        start = records[1][2].log_time
        write_padded(
            paths["pad50"],
            [*records, *selected["/tf"], *selected["/tf_static"]],
            "/scan",
            start,
            start + 1,
            PAD,
            True,
        )
        subprocess.run(
            [
                cli,
                "filter",
                str(source),
                "-y",
                pattern,
                "-l",
                pattern,
                "-S",
                str(t + 1),
                "-E",
                str(t + 1),
                "-o",
                str(paths["seed"]),
            ],
            check=True,
        )
        report = history.cut(
            paths["batch"],
            anchor=ANCHOR,
            frame=idx,
            past=True,
            within_ns=100_000_000,
            topics="/scan",
            target="odom",
            laser_span=True,
            keep=["/drive", "/odom"],
        )
        after += report.selection.tf_logged_after_query > 0
        for method, path in paths.items():
            rows = read_messages(path)
            data = Counter(record_key(r) for r in rows if r[1].topic in DATA)
            assert data == expected
            sizes[method] += path.stat().st_size
            totals[method] += len(rows) - sum(data.values())
    print(f"{after}/100 need offline TF after the command log time")
    print(f"TF message counts {dict(totals)}")
    print(f"MCAP bytes {dict(sizes)}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("dest", type=Path)
    parser.add_argument("--mcap", default="mcap")
    args = parser.parse_args()
    if not __debug__:
        parser.error("Assertions must be enabled")
    prepare(args.source, args.dest, args.mcap)
