"""Time one hundred playhead cuts on the pinned RoboRacer drive, Linux, Python 3.11+."""

import argparse
import csv
import io
import json
import subprocess
import sys
import time
from bisect import bisect_left, bisect_right
from contextlib import redirect_stdout
from pathlib import Path

TIMES = [i * 500_000_000 for i in range(1, 101)]
PAD = 50_000_000
MODES = ["single", "batch", "pad50"]


def padded(source, out):
    """Fast control for data small enough to keep all selected payloads in memory."""
    from mcap.reader import make_reader
    from prepare import write_padded

    rows = {"/scan": [], "/tf": [], "/tf_static": []}
    with source.open("rb") as f:
        reader = make_reader(f, validate_crcs=True)
        origin = reader.get_summary().statistics.message_start_time
        for row in reader.iter_messages(topics=list(rows)):
            rows[row[1].topic].append(row)
    scans = [m.log_time for _, _, m in rows["/scan"]]
    tf = [m.log_time for _, _, m in rows["/tf"]]
    for n, dt in enumerate(TIMES, 1):
        t = origin + dt
        j = bisect_left(scans, t)
        best = min(
            scans[max(0, j - 1) : j + 1],
            key=lambda stamp: (abs(stamp - t), stamp),
        )
        if abs(best - t) > PAD:
            raise ValueError("No scan in range")
        scan = rows["/scan"][bisect_left(scans, best)]
        dynamic = rows["/tf"][bisect_left(tf, best - PAD) : bisect_right(tf, best + PAD)]
        support = [scan, *dynamic, *rows["/tf_static"]]
        write_padded(out / f"{n:04d}.mcap", support, "/scan", best, best + 1, PAD, True)


def run(source, folder, method):
    if method == "batch":
        from bagframe.cli import main

        args = [str(source), "--out-dir", str(folder), "-t", "/scan", "--target", "odom"]
        for t in TIMES:
            args.extend(["--at", f"{t // 1000000}ms"])
        with redirect_stdout(io.StringIO()):
            if main(args + ["--laser-span", "--json"]):
                raise ValueError("Batch failed")
    else:
        folder.mkdir()
        if method == "single":
            from bagframe import cut

            for n, t in enumerate(TIMES, 1):
                cut(
                    source,
                    folder / f"{n:04d}.mcap",
                    topics="/scan",
                    target="odom",
                    at_offset_ns=t,
                    laser_span=True,
                )
        else:
            padded(source, folder)
    # Read this executable's own high-water mark. The parent's message
    # validation pass may have inflated the inherited pre-exec RSS.
    lines = Path("/proc/self/status").read_text().splitlines()
    print(int(next(line for line in lines if line.startswith("VmHWM:")).split()[1]))


def check(source, folders):
    from collections import Counter

    from mcap.reader import make_reader
    from prepare import check_cut, read_messages, record_key

    tf = Counter(map(record_key, read_messages(source, ["/tf", "/tf_static"])))
    sensors = read_messages(source, ["/scan"])

    with source.open("rb") as f:
        start = make_reader(f).get_summary().statistics.message_start_time
    manifest = json.loads((folders["batch"] / "manifest.json").read_text())
    if [r["selection_ns"] for r in manifest["clips"]] != TIMES:
        raise ValueError("Wrong batch manifest")
    totals = {k: [0, 0] for k in MODES}
    for n, dt in enumerate(TIMES, 1):
        name = f"{n:04d}.mcap"
        if (folders["single"] / name).read_bytes() != (folders["batch"] / name).read_bytes():
            raise ValueError(f"Different MCAP output for query {n}")
        t = start + dt
        row = min(sensors, key=lambda r: (abs(r[2].log_time - t), r[2].log_time))
        stamp = row[2].log_time
        if abs(t - stamp) > PAD or manifest["clips"][n - 1]["report"]["start_ns"] != stamp:
            raise ValueError("Out of range or unexpected log time")
        for k, path in folders.items():
            r = check_cut(
                path / name, "/scan", Counter([record_key(row)]), tf, stamp, stamp + 1
            )
            totals[k][0] += r["tf"]
            totals[k][1] += r["bytes"]
    return totals


def benchmark(source, work):
    if not sys.platform.startswith("linux"):
        raise SystemExit("Linux required for peak RSS in KiB")
    work.mkdir()
    log = csv.writer(sys.stdout, lineterminator="\n")
    log.writerow(["round", "method", "process_s", "peak_rss_kib", "tf_messages", "clip_bytes"])
    for i in range(-1, 3):
        order = MODES[i:] + MODES[:i]
        data, folders = {}, {}
        for mode in order:
            dest = work / f"{i + 1}-{mode}"
            cmd = [sys.executable, __file__, source, dest, "--child", mode]
            start = time.perf_counter()
            rss = int(subprocess.check_output(cmd))
            data[mode] = [round(time.perf_counter() - start, 6), rss]
            folders[mode] = dest
        totals = check(source, folders)
        if i >= 0:
            for k in order:
                log.writerow([i + 1, k, *data[k], *totals[k]])
            sys.stdout.flush()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--child", choices=MODES)
    args = parser.parse_args()
    if args.child:
        run(args.source, args.output, args.child)
    else:
        benchmark(args.source, args.output)
