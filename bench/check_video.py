"""Exercise the video decoder and matching together. See video.md."""

import argparse
import json
import subprocess
from collections import defaultdict
from contextlib import ExitStack
from fractions import Fraction
from io import BytesIO
from pathlib import Path
from tempfile import TemporaryDirectory

import av
from mcap.reader import make_reader
from PIL import Image
from times import MS, WIDTH, check, exhaustive, recorded

from bagframe import snapshot_videos
from bagframe.cdr import compressed_image

MOVIES = {
    "top": "7c7f2674c7af4ac9fde4c0301ad25325ef8c655f0bd455b4b3b8a9ece1965d73",
    "wrist": "f605a80ca6d299231aebec49c945768a18a1207f30bd9dce4add0ab535478e7c",
}


def probe(path):
    packet_info = subprocess.check_output(
        [
            "ffprobe",
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "packet=pts:stream=time_base",
            "-of",
            "json",
            str(path),
        ]
    )
    info = json.loads(packet_info)
    tb = Fraction(info["streams"][0]["time_base"])
    return tb, sorted(int(p["pts"]) for p in info["packets"])


def so100(folder, tmp):
    paths = [folder / f"{name}.mp4" for name in MOVIES]
    for path, digest in zip(paths, MOVIES.values()):
        check(path, digest)
    times = [(2 * i + 1) * 654 * 10**9 // 128 for i in range(64)]
    dest = tmp / "review"
    report = snapshot_videos(paths, at_ns=times, sync_within_ns=20 * MS, out_dir=dest)
    for i, path in enumerate(paths):
        tb, pts = probe(path)
        rows = [r["matches"][i] for r in report["snapshots"]]
        expected = {p: round((p - pts[0]) * tb * 10**9) for p in pts}
        for row, t in zip(rows, times):
            closest = min(pts, key=lambda p, t=t: abs(expected[p] - t))
            assert row["pts"] == row["nearest_pts"] == closest
            assert row["delta_ns"] == expected[closest] - t
        # Compare the sparse seek output with a complete decode in presentation order.
        selected = {r["pts"]: r["file"] for r in rows}
        seen = []
        with av.open(str(path)) as src:
            src.streams.video[0].codec_context.thread_count = 2
            for frame in src.decode(video=0):
                seen.append(frame.pts)
                if frame.pts in selected:
                    with Image.open(dest / selected[frame.pts]) as img:
                        assert frame.to_image().tobytes() == img.tobytes()
        assert seen == pts
        print(path.name, len(seen), "frames,", len(selected), "nearest PTS and pixels verified")


def write_movies(path, tmp, streams):
    # Preserve the original JPEG packets. File-local PTS are elapsed logger time.
    outputs = {}
    results = {}
    counts = defaultdict(int)
    with ExitStack() as stack, path.open("rb") as f:
        for _, channel, m in make_reader(f).iter_messages(topics=list(streams)):
            key = channel.topic
            kind, payload = compressed_image(m.data)
            assert kind == "jpg"
            if key not in outputs:
                target = tmp / f"camera{len(outputs)}.mov"
                results[key] = target
                out = stack.enter_context(av.open(str(target), "w"))
                stream = out.add_stream("mjpeg", rate=30)
                codec = stream.codec_context
                with Image.open(BytesIO(payload)) as image:
                    codec.width, codec.height = image.size
                codec.pix_fmt = "yuvj420p"
                codec.time_base = stream.time_base = Fraction(1, 10**9)
                outputs[key] = out, stream
            dest, s = outputs[key]
            pkt = av.Packet(payload)
            pkt.stream = s
            pkt.pts = pkt.dts = m.log_time - streams[key][0]
            pkt.is_keyframe = True
            pkt.time_base = s.time_base
            dest.mux(pkt)
            counts[key] += 1
    for key, target in results.items():
        tb, pts = probe(target)
        assert tb == Fraction(1, 10**9)
        assert [p + streams[key][0] for p in pts] == streams[key]
        assert len(pts) == counts[key]
    return results


def robotis(folder, tmp):
    streams, queries = recorded(folder, "0")
    outputs = write_movies(folder / "0.mcap", tmp, streams)
    starts = [ts[0] for ts in streams.values()]
    origin = starts[0]
    times = [t - origin for t in queries]
    marks = [max(starts) - s for s in starts]
    report = snapshot_videos(
        [outputs[k] for k in streams],
        at_ns=times,
        align_ns=[marks],
        within_ns=WIDTH,
        sync_within_ns=20 * MS,
        allow_gaps=True,
    )
    accepted = 0
    for t, row in zip(queries, report["snapshots"], strict=True):
        windows = [[v for v in ts if abs(t - v) <= WIDTH] for ts in streams.values()]
        expected = exhaustive(windows, t, 20 * MS)
        assert row["requested_ns"] == t - origin
        if expected is None:
            assert row["status"] == "missing"
        else:
            assert tuple(m["time_ns"] + origin for m in row["matches"]) == expected
            assert tuple(m["pts"] + s for m, s in zip(row["matches"], starts)) == expected
            accepted += 1
    print("ROBOTIS 0", accepted, "matches and", len(times) - accepted, "gaps verified")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    with TemporaryDirectory() as tmp:
        robotis(args.folder, Path(tmp))
        so100(args.folder, Path(tmp))
