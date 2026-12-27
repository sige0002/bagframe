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


def _batch(args, key, times, folder, preview):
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
            query = result.matches[0].requested_ns if key == "frame" else t
            reports.append({"file": name, "selection_ns": query, "report": asdict(result)})
        return {"selector": key, "clips": reports}

    if folder is None:
        return collect(None)
    # Never publish a partial set because a later query lacks an observation
    # or transform. Do not replace a concurrently created directory or file.
    with tempfile.TemporaryDirectory(dir=folder.parent, prefix=".bagframe-") as tmp:
        stage = Path(tmp)
        summary = collect(stage)
        if preview:
            from .preview import review

            review(stage, summary)
        manifest = "manifest.json"
        (stage / manifest).write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        folder.mkdir()
        for path in stage.iterdir():
            if path.name != manifest:
                os.link(path, folder / path.name)
        os.link(stage / manifest, folder / manifest)
        return summary


def main(argv=None):
    p = argparse.ArgumentParser(
        prog="bagframe",
        description="Extract ROS 2 MCAP snapshots and their original TF samples.",
    )
    p.add_argument("source", metavar="IN.mcap")
    p.add_argument("output", nargs="?", metavar="OUT.mcap", help="Omit for a dry run")
    p.add_argument(
        "--out-dir", type=Path, help="New directory for time queries and a JSON manifest"
    )
    p.add_argument(
        "--preview",
        action="store_true",
        default=None,
        help="Add an offline index.html and JPEG/PNG files to --out-dir",
    )
    p.add_argument("--list", action="store_true", help="List eligible topics and frame links")
    p.add_argument(
        "-t",
        "--topic",
        dest="topics",
        action="append",
        help="Observation requiring TF. Repeat to select more.",
    )
    p.add_argument("--target", help="Frame to transform observations into, e.g. odom")
    p.add_argument(
        "--keep",
        action="append",
        metavar="TOPIC",
        help="Copy one message without TF per log query. Repeatable.",
    )
    p.add_argument(
        "--keep-type",
        action="append",
        dest="keep_types",
        metavar="TYPE",
        help="Like --keep for every topic of a type, e.g. sensor_msgs/CompressedImage",
    )
    a = p.add_mutually_exclusive_group()
    p.add_argument(
        "--anchor",
        metavar="TOPIC",
        help="Keep the exact --frame on this topic and use its log time to query the others",
    )
    a.add_argument(
        "--frame",
        type=int,
        action="append",
        help="Message index from zero. Repeat with --anchor for a batch",
    )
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
        help="Time from first log record, e.g. 1:23.456. Repeat for a batch",
    )
    a.add_argument(
        "--at-ns", action="append", type=int, help="Absolute MCAP log time in nanoseconds"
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
        help="Maximum distance per topic, inclusive (default 50ms)",
    )
    p.add_argument(
        "--past",
        action="store_true",
        default=None,
        help="Only data logged by --at, --at-ns or --anchor. Offline TF can be later.",
    )
    p.add_argument(
        "--sync-within",
        type=timecode,
        dest="sync_within_ns",
        metavar="TIME",
        help="With --past, jointly select topics whose Header stamps fit this span",
    )
    p.add_argument(
        "--max-stamp-age",
        type=timecode,
        dest="max_stamp_age_ns",
        metavar="TIME",
        help="With --past, bound Header age at query time (requires a shared clock)",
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
                print("Topics for --keep (* declares a leading ROS Header)")
                for topic, channels in report["keepable"].items():
                    for ch in channels:
                        marker = "*" if ch["header"] else " "
                        print(
                            f" {marker} {topic}  {ch['schema']}  ({ch['messages']:,} messages)"
                        )
                print("TF links")
                for child, link in report["frames"].items():
                    desc = "static" if link["static"] else f"{link['samples']:,} samples"
                    print(f"  {link['parent']} <- {child}  ({desc})")
        else:
            if not (args["topics"] or args["keep"] or args["keep_types"]):
                p.error("Set --topic with --target, or --keep, --keep-type or --list")
            if bool(args["topics"]) != bool(args["target"]):
                p.error("Use --topic and --target together. Use --keep without TF.")
            for name in ("topics", "keep", "keep_types"):
                args[name] = args[name] or ()
            args["past"] = bool(args["past"])
            args["laser_span"] = bool(args["laser_span"])
            folder = args.pop("out_dir")
            preview = args.pop("preview")
            if preview and folder is None:
                p.error("--preview requires --out-dir")
            key = next((k for k in ("at_offset_ns", "at_ns", "stamp_ns") if args[k]), None)
            if args["frame"] is not None:
                if args["anchor"] is not None:
                    key = "frame"
                elif len(args["frame"]) > 1:
                    p.error("Repeating --frame requires --anchor")
                else:
                    args["frame"] = args["frame"][0]
            if folder is not None and key is None:
                p.error("--out-dir requires --at, --at-ns, --stamp-ns or --anchor with --frame")
            if key:
                times = args.pop(key)
                if len(times) > 1 or folder is not None:
                    batch = _batch(args, key, times, folder, preview)
                    if machine:
                        print(json.dumps(batch, sort_keys=True))
                    else:
                        print(f"Wrote {folder}" if folder else "Dry run. No files written.")
                        if preview:
                            print(f"Open {folder / 'index.html'}")
                        for clip in batch["clips"]:
                            detail = ", ".join(_detail(m) for m in clip["report"]["matches"])
                            print(f"{clip['file']} · {clip['selection_ns']} ns · {detail}")
                            _summary(clip["report"]["selection"])
                    return 0
                args[key] = times[0]
            r = cut(**args)
            report = asdict(r)
            if not machine:
                print(
                    "Wrote " + args["output"] if args["output"] else "Dry run. No file written."
                )
                print(f"{sum(r.sensors.values()):,} data messages")
                for m in report["matches"]:
                    tf = (
                        f" · TF through {m['tf_until_ns']}"
                        if m["tf_until_ns"] is not None
                        else ""
                    )
                    print(
                        f"{_detail(m)} · log {m['log_ns']} · "
                        f"header {m['stamp_ns'] if m['stamp_ns'] is not None else '—'}{tf}"
                    )
                if r.selection:
                    _summary(report["selection"])
                if r.target:
                    print(f"{r.tf_messages:,} TF messages for lookups into {r.target}")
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


def _detail(m):
    if m["anchor_frame"] is not None:
        return f"{m['topic']} #{m['anchor_frame']} (anchor)"
    return f"{m['topic']} · {m['clock']} delta {m['delta_ns']:+d} ns"


def _summary(selection):
    print(f"  {selection['mode']} · log span {selection['log_span_ns']} ns", end="")
    if selection["stamp_span_ns"] is not None:
        print(f" · header span {selection['stamp_span_ns']} ns", end="")
    if selection["query_minus_oldest_stamp_ns"] is not None:
        print(
            f" · query − oldest header {selection['query_minus_oldest_stamp_ns']:+,} ns", end=""
        )
    if selection["tf_logged_after_query"]:
        print(
            f" · {selection['tf_logged_after_query']} supporting TF logged after query", end=""
        )
    print()
    if topics := selection["same_log_as_anchor"]:
        print(f"  Same log time as anchor, availability unknown · {', '.join(topics)}")
    if topics := selection["headers_after_query"]:
        print(f"  Header later than query, check clocks · {', '.join(topics)}")
