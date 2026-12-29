"""CLI for local video snapshots."""

import argparse
import json
import sys
from pathlib import Path

from .preview import _ms
from .video import snapshot_videos


def video_main(argv, timecode):
    parser = argparse.ArgumentParser(
        prog="bagframe video",
        description="Find the nearest frames to a moment in one or more local videos.",
        epilog="Without --align, the first video frames are assumed simultaneous.",
    )
    parser.add_argument("paths", metavar="VIDEO", nargs="+", help="One local file per camera")
    parser.add_argument(
        "--at",
        action="append",
        type=timecode,
        dest="at_ns",
        required=True,
        metavar="TIME",
        help="From the first frame of the first video, e.g. 0:03.42. Repeat for a batch",
    )
    parser.add_argument(
        "--within",
        type=timecode,
        dest="within_ns",
        default=50_000_000,
        metavar="TIME",
        help="Maximum absolute distance from --at per camera, inclusive (default 50ms)",
    )
    parser.add_argument(
        "--sync-within",
        type=timecode,
        dest="sync_within_ns",
        metavar="TIME",
        help="Find the closest group whose times fit in this span",
    )
    parser.add_argument("--past", action="store_true", help="Only use times at or before --at")
    parser.add_argument(
        "--align",
        action="append",
        nargs="+",
        type=timecode,
        dest="align_ns",
        default=[],
        metavar="TIME",
        help="Times of one shared event, one per video. Repeat for linear drift",
    )
    output = parser.add_mutually_exclusive_group()
    output.add_argument(
        "--html", type=Path, help="One portable .html with embedded images and JSON"
    )
    output.add_argument(
        "--out-dir",
        type=Path,
        help="New directory for separate PNG, HTML and JSON files",
    )
    parser.add_argument(
        "--allow-gaps",
        action="store_true",
        help="Report unmatched times and continue. Input errors still stop the batch.",
    )
    parser.add_argument("--json", action="store_true", help="Print machine-readable results")
    args = vars(parser.parse_args(argv))
    machine = args.pop("json")
    try:
        result = snapshot_videos(**args)
    except Exception as exc:  # noqa: BLE001 - PyAV also raises codec-specific errors
        msg = str(exc) or type(exc).__name__
        print(
            json.dumps({"error": msg}) if machine else f"bagframe video: {msg}", file=sys.stderr
        )
        return 1
    if machine:
        print(json.dumps(result, sort_keys=True))
        return 0
    if len(result["videos"]) > 1:
        print(
            "Video presentation times only. "
            + (
                "First frames assumed simultaneous."
                if not result["align_ns"]
                else "Using your shared event times."
            )
        )
    for event in result["snapshots"]:
        if event["status"] == "missing":
            print(f"No match · {event['reason']}")
            continue
        span = _ms(event["span_ns"])
        nearest = _ms(event["nearest_span_ns"])
        print(f"At {_ms(event['requested_ns'])} · span {span} · independent nearest {nearest}")
        for match in event["matches"]:
            name = result["videos"][match["camera"]]["name"]
            print(
                f"  {match['camera']} {name} · PTS {match['pts']} · {_ms(match['delta_ns'], True)}"
            )
    folder = args["out_dir"]
    report = folder / "index.html" if folder else args["html"]
    print(f"Open {report}" if report else "Dry run. No files written.")
    return 0
