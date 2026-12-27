"""Command-line interface. All files stay local."""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict
from decimal import Decimal, InvalidOperation

from . import cut, describe


def seconds(value: str) -> int:
    try:
        x = Decimal(value)
        if x.is_finite() and 0 <= x < 2**35:
            if x == 0:
                return 0
            if x.adjusted() < -9 or x.as_tuple().exponent < -100:
                raise InvalidOperation
            n, d = x.as_integer_ratio()
            if (n * 10**9) % d == 0:
                return n * 10**9 // d
    except InvalidOperation:
        pass
    raise argparse.ArgumentTypeError("Expected non-negative seconds with nanosecond precision")


def main(argv=None):
    p = argparse.ArgumentParser(
        prog="bagframe",
        description="Extract ROS 2 MCAP sensor data with its original TF samples.",
    )
    p.add_argument("source", metavar="IN.mcap")
    p.add_argument("output", nargs="?", metavar="OUT.mcap", help="Omit for a dry run")
    p.add_argument("--list", action="store_true", help="List eligible topics and frame links")
    p.add_argument(
        "-t",
        "--topic",
        dest="topics",
        action="append",
        help="Observation topic. Repeat to select more.",
    )
    p.add_argument("--target", help="Frame to transform observations into, e.g. odom")
    a = p.add_mutually_exclusive_group()
    a.add_argument("--frame", type=int, help="Single message index (from zero, one topic)")
    a.add_argument(
        "--start",
        type=seconds,
        dest="offset_ns",
        metavar="SECONDS",
        help="From the first log time in this file",
    )
    a.add_argument("--start-ns", type=int, help="Absolute log time, inclusive")
    b = p.add_mutually_exclusive_group()
    b.add_argument("--duration", type=seconds, dest="duration_ns", metavar="SECONDS")
    b.add_argument("--end-ns", type=int, help="Absolute log time, exclusive")
    p.add_argument("--tf", dest="dynamic", default="/tf")
    p.add_argument("--tf-static", dest="static", default="/tf_static")
    p.add_argument("--json", action="store_true", help="Print machine-readable results")
    args = vars(p.parse_args(argv))
    listing, machine = args.pop("list"), args.pop("json")
    try:
        if listing:
            if any(
                v is not None
                for k, v in args.items()
                if k not in {"source", "dynamic", "static"}
            ):
                p.error("--list only accepts an input, TF topic overrides and --json")
            report = describe(args["source"], dynamic=args["dynamic"], static=args["static"])
            if not machine:
                print("Sensor topics")
                for k, n in report["topics"].items():
                    print(f"  {k}  ({n:,} messages)")
                print("TF links")
                for child, link in report["frames"].items():
                    desc = "static" if link["static"] else f"{link['samples']:,} samples"
                    print(f"  {link['parent']} <- {child}  ({desc})")
        else:
            if not args["topics"] or not args["target"]:
                p.error("Set --topic and --target, or inspect the input with --list")
            r = cut(**args)
            report = asdict(r)
            if not machine:
                print(
                    "Wrote " + args["output"] if args["output"] else "Dry run. No file written."
                )
                print(
                    f"{sum(r.sensors.values()):,} observations → {r.target}  ·  {r.tf_messages:,} TF messages"
                )
                print(f"{r.needs_context:,} observations use context outside the window")
                print(
                    f"{r.before:,} TF messages before the cut, {r.after:,} at or beyond its end"
                )
                print(f"Retained log times {r.first_log_ns} to {r.last_log_ns} ns")
        if machine:
            print(json.dumps(report, sort_keys=True))
    except Exception as e:  # noqa: BLE001 - optional compression backends raise unrelated errors
        msg = str(e) or type(e).__name__
        print(json.dumps({"error": msg}) if machine else f"bagframe: {msg}", file=sys.stderr)
        return 1
    return 0
