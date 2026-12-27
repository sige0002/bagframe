"""Verify single vs repeated header searches on two fixed ROS 2 inputs."""

import argparse
import csv
import struct
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter

from mcap.reader import make_reader
from prepare import SAMPLES

from bagframe import Recording, cut


def stamps(source, topic, count):
    with source.open("rb") as f:
        times = []
        for _, _, m in make_reader(f, validate_crcs=True).iter_messages(topics=[topic]):
            if m.data[:2] != b"\x00\x01":
                raise ValueError("Expected little-endian CDR")
            sec, ns = struct.unpack_from("<iI", m.data, 4)
            times.append(10**9 * sec + ns)
    return [times[(2 * i + 1) * len(times) // (2 * count)] for i in range(count)]


def trial(source, topic, target, times, dst, mode):
    dst.mkdir()
    results = []
    start = perf_counter()
    if mode == "cached":
        method = Recording(source).cut
    else:
        from functools import partial

        method = partial(cut, source)
    for i, t in enumerate(times):
        result = method(
            dst / f"{i}.mcap",
            topics=topic,
            target=target,
            stamp_ns=t,
            within_ns=0,
            laser_span=topic == "/scan",
        )
        results.append(result)
    return perf_counter() - start, results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sample", choices=["plant", "roboracer"])
    parser.add_argument("source", type=Path)
    args = parser.parse_args()
    topic, target, _ = SAMPLES[args.sample]
    times = stamps(args.source, topic, 100 if args.sample == "roboracer" else 20)
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(["sample", "queries", "round", "method", "seconds", "identical_files"])
    for i in range(4):
        with TemporaryDirectory() as folder:
            outputs, reports = {}, {}
            for mode in ("single", "cached") if i % 2 else ("cached", "single"):
                seconds, reports[mode] = trial(
                    args.source, topic, target, times, Path(folder) / mode, mode
                )
                outputs[mode] = round(seconds, 6)
            if reports["cached"] != reports["single"]:
                raise ValueError("Different reports")
            for j, t in enumerate(times):
                if reports["cached"][j].matches[0].stamp_ns != t:
                    raise ValueError("Unexpected header")
                a, b = (Path(folder) / k / f"{j}.mcap" for k in ("single", "cached"))
                if a.read_bytes() != b.read_bytes():
                    raise ValueError("Different MCAP bytes")
            if i:
                for name, value in outputs.items():
                    writer.writerow([args.sample, len(times), i, name, value, len(times)])
                sys.stdout.flush()


if __name__ == "__main__":
    main()
