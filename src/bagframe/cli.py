"""Command-line interface. All files stay local."""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
import tempfile
from dataclasses import asdict
from decimal import Decimal, InvalidOperation
from pathlib import Path

from . import Recording, cut, describe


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


def timecode(value: str) -> int:
    """Relative seconds, decimal milliseconds or a video-style playhead."""
    if value.endswith("ms"):
        number = value[:-2]
        if re.fullmatch(r"[0-9]+(?:[.][0-9]{1,6})?", number):
            return seconds(number + "e-3")
        raise argparse.ArgumentTypeError("Expected milliseconds, e.g. 2.5ms")
    if ":" not in value:
        return seconds(value)
    m = re.fullmatch(r"(?:(\d{1,8}):)?(\d{1,9}):([0-5]\d(?:[.]\d{1,9})?)", value)
    if not m or (m[1] is not None and int(m[2]) >= 60):
        raise argparse.ArgumentTypeError("Expected seconds, M:SS.sss or H:MM:SS.sss")
    return seconds(str(int(m[1] or 0) * 3600 + int(m[2]) * 60)) + seconds(m[3])


def _batch(args, key, times, folder):
    if args.pop("output") is not None:
        raise ValueError("Use --out-dir for multiple clips, or omit output for a dry run")
    if folder is not None and os.path.lexists(folder):
        raise FileExistsError(f"Refusing to replace {folder}")
    recording = Recording(
        args.pop("source"), dynamic=args.pop("dynamic"), static=args.pop("static")
    )

    def collect(staging):
        reports = []
        for index, t in enumerate(times, 1):
            name = f"{index:04d}.mcap"
            result = recording.cut(staging / name if staging else None, **args, **{key: t})
            reports.append({"file": name, "selection_ns": t, "report": asdict(result)})
        return {"selector": key, "clips": reports}

    if folder is None:
        return collect(None)
    # Never publish a partial set because a later query lacks an observation
    # or transform. Do not replace a concurrently created directory or file.
    with tempfile.TemporaryDirectory(dir=folder.parent, prefix=".bagframe-") as tmp:
        stage = Path(tmp)
        summary = collect(stage)
        manifest = "manifest.json"
        (stage / manifest).write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        folder.mkdir()
        for name in [c["file"] for c in summary["clips"]] + [manifest]:
            os.link(stage / name, folder / name)
        return summary


def main(argv=None):
    p = argparse.ArgumentParser(
        prog="bagframe",
        description="Extract ROS 2 MCAP sensor data with its original TF samples.",
    )
    p.add_argument("source", metavar="IN.mcap")
    p.add_argument("output", nargs="?", metavar="OUT.mcap", help="Omit for a dry run")
    p.add_argument(
        "--out-dir", type=Path, help="New directory for nearest queries and a JSON manifest"
    )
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
    a.add_argument(
        "--at",
        dest="at_offset_ns",
        action="append",
        type=timecode,
        metavar="TIME",
        help="Nearest per topic from first log time, e.g. 1:23.456. Repeat for a batch",
    )
    a.add_argument(
        "--at-ns", action="append", type=int, help="Nearest per topic to absolute log time"
    )
    a.add_argument(
        "--stamp-ns",
        action="append",
        type=int,
        help="Nearest per topic to an absolute Header stamp",
    )
    p.add_argument(
        "--within",
        dest="within_ns",
        type=timecode,
        metavar="TIME",
        help="Maximum distance per topic for nearest queries, inclusive (default 50ms)",
    )
    span = p.add_mutually_exclusive_group()
    span.add_argument(
        "--span",
        dest="span_ns",
        type=timecode,
        metavar="TIME",
        help="Keep TF through this duration after each Header stamp",
    )
    span.add_argument(
        "--laser-span",
        action="store_true",
        default=None,
        help="Keep TF through the last ray for selected LaserScan messages",
    )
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
            args["laser_span"] = bool(args["laser_span"])
            folder = args.pop("out_dir")
            key = next((k for k in ("at_offset_ns", "at_ns", "stamp_ns") if args[k]), None)
            if folder is not None and key is None:
                p.error("--out-dir requires --at, --at-ns or --stamp-ns")
            if key:
                times = args.pop(key)
                if len(times) > 1 or folder is not None:
                    batch = _batch(args, key, times, folder)
                    if machine:
                        print(json.dumps(batch, sort_keys=True))
                    else:
                        print(f"Wrote {folder}" if folder else "Dry run. No files written.")
                        for clip in batch["clips"]:
                            detail = ", ".join(
                                f"{m['topic']} {m['delta_ns']:+d} ns"
                                for m in clip["report"]["matches"]
                            )
                            print(f"{clip['file']} · {clip['selection_ns']} ns · {detail}")
                    return 0
                args[key] = times[0]
            r = cut(**args)
            report = asdict(r)
            if not machine:
                print(
                    "Wrote " + args["output"] if args["output"] else "Dry run. No file written."
                )
                print(
                    f"{sum(r.sensors.values()):,} observations → {r.target}  ·  {r.tf_messages:,} TF messages"
                )
                for m in r.matches:
                    print(
                        f"{m.topic} · {m.clock} delta {m.delta_ns:+d} ns · "
                        f"log {m.log_ns} · header {m.stamp_ns} · TF through {m.tf_until_ns}"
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
