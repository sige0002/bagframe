"""Query local video presentation times without relying on average FPS."""

from __future__ import annotations

import os
import tempfile
from collections import deque
from contextlib import ExitStack
from dataclasses import dataclass
from fractions import Fraction
from hashlib import sha256
from pathlib import Path

from .output import batch
from .seek import NoMatch
from .timeline import Timeline, _nonnegative


@dataclass(frozen=True)
class _Clock:
    scale: Fraction = Fraction(1)
    shift: Fraction = Fraction(0)

    def to_reference(self, elapsed_ns):
        return round(self.shift + self.scale * elapsed_ns)


def _clocks(count, marks):
    if not marks:
        return [_Clock()] * count
    if count < 2 or len(marks) > 2 or any(len(row) != count for row in marks):
        raise ValueError(
            "Use one or two --align rows with a time for each video, in input order"
        )
    if len(marks) == 2 and any(b <= a for a, b in zip(*marks)):
        raise ValueError("Second --align must be later in every video")
    clocks = []
    for i, start in enumerate(marks[0]):
        scale = Fraction(1)
        if len(marks) == 2:
            scale = Fraction(marks[1][0] - marks[0][0], marks[1][i] - start)
        clocks.append(_Clock(scale, marks[0][0] - scale * start))
    return clocks


class _Reader:
    """Monotone queries with one lookahead and a rolling window of candidate frames."""

    def __init__(self, stack, path, clock):
        try:
            import av
        except ImportError as exc:
            raise ValueError("Install bagframe with the [video] extra") from exc

        self.av = av
        self.path = Path(path)
        if not self.path.is_file():
            raise ValueError(f"Expected a local video file: {self.path}")
        self.stack = stack
        self.clock = clock
        self.buffer = deque()
        self.can_seek = True
        self._open()

    def _open(self):
        src = self.av.open(str(self.path.resolve()), options={"protocol_whitelist": "file"})
        self.src = self.stack.enter_context(src)
        streams = [
            s
            for s in src.streams.video
            if not s.disposition & self.av.stream.Disposition.attached_pic
        ]
        if len(streams) != 1:
            raise ValueError(f"Expected one video stream in {self.path.name}")
        self.stream = streams[0]
        self.stream.codec_context.thread_count = 2
        self.it = self.src.decode(self.stream)
        first = next(self.it, None)
        if first is None or first.pts is None or not first.time_base:
            raise ValueError(f"No timestamped first frame in {self.path.name}")
        self.offset = first.pts
        self.tick_ns = first.time_base * 1_000_000_000
        self.buffer.clear()
        self._append(first)
        self.eof = False

    def _append(self, frame):
        if (
            frame.pts is None
            or frame.time_base != self.stream.time_base
            or frame.is_corrupt
            or (self.buffer and frame.pts <= self.buffer[-1][1].pts)
        ):
            raise ValueError(f"Invalid frame or non-increasing PTS in {self.path.name}")
        elapsed = (frame.pts - self.offset) * self.tick_ns
        self.buffer.append((self.clock.to_reference(elapsed), frame))

    def _seek_keyframe(self, pts):
        self.src.seek(pts, backward=True, any_frame=False, stream=self.stream)
        self.it = self.src.decode(self.stream)
        return next(self.it, None)

    def _seek_before(self, low):
        # Aim strictly before the lower edge, allowing for rounding to the nearest ns.
        tick = self.tick_ns * self.clock.scale
        pts = self.offset + (low - 1 - self.clock.shift) // tick
        try:
            first = self._seek_keyframe(pts)
        except self.av.FFmpegError:
            first = None
        if first is not None:
            self.buffer.clear()
            self._append(first)
            if self.buffer[0][0] < low:
                return
        # An imprecise index could skip the best frame. Restart once, then scan.
        self.can_seek = False
        self._open()

    def window(self, low, high):
        if not self.eof and self.can_seek and low - self.buffer[-1][0] > 1_000_000_000:
            self._seek_before(low)
        while not self.eof and self.buffer[-1][0] <= high:
            frame = next(self.it, None)
            if frame is None:
                self.eof = True
                break
            self._append(frame)
            # Bound retained frames even when seeking falls back to a long scan.
            while len(self.buffer) > 1 and self.buffer[0][0] < low:
                self.buffer.popleft()
        while len(self.buffer) > 1 and self.buffer[0][0] < low:
            self.buffer.popleft()
        return [(t, f) for t, f in self.buffer if low <= t <= high]

    def metadata(self):
        return {
            "name": self.path.name,
            "stream_index": self.stream.index,
            "first_pts": self.offset,
            "time_base": str(self.stream.time_base),
            "clock_scale": str(self.clock.scale),
            "clock_shift_ns": str(self.clock.shift),
        }


def _save_frame(stage, images, key, frame):
    filename = f"{key}-{frame.pts}.png"
    if filename not in images:
        dest = stage / filename
        frame.to_image().save(dest, compress_level=1)
        images[filename] = sha256(dest.read_bytes()).hexdigest()
    return filename, images[filename]


def _snapshot(readers, t, width, sync, past, stage, images):
    frames = {
        key: reader.window(t - width, t if past else t + width)
        for key, reader in readers.items()
    }
    line = Timeline({k: [ns for ns, _ in rows] for k, rows in frames.items()})
    group = line.at(t, within_ns=width, sync_within_ns=sync, past=past)
    matches = []
    for match in group.matches:
        key = match.source
        reader = readers[key]
        frame = frames[key][match.index][1]
        row = {
            "camera": key,
            "pts": frame.pts,
            "elapsed_ns": round((frame.pts - reader.offset) * reader.tick_ns),
            "time_ns": match.time_ns,
            "delta_ns": match.delta_ns,
            "nearest_pts": frames[key][match.nearest_index][1].pts,
            "nearest_delta_ns": match.nearest_delta_ns,
        }
        if stage is not None:
            row["file"], row["png_sha256"] = _save_frame(stage, images, key, frame)
            if match.index != match.nearest_index:
                other = frames[key][match.nearest_index][1]
                row["nearest_file"], row["nearest_png_sha256"] = _save_frame(
                    stage, images, key, other
                )
        matches.append(row)
    return {
        "status": "selected",
        "requested_ns": t,
        "span_ns": group.span_ns,
        "nearest_span_ns": group.nearest_span_ns,
        "matches": matches,
    }


def snapshot_videos(
    paths,
    *,
    at_ns,
    out_dir=None,
    html=None,
    within_ns=50_000_000,
    sync_within_ns=None,
    past=False,
    align_ns=(),
    allow_gaps=False,
):
    """Pick frames from ordinary local videos, with an optional offline report.

    `at_ns` is a series of playhead times measured from the first video frame.
    Each optional row of `align_ns` marks one shared event in all videos.
    Zero rows assume simultaneous starts. One row corrects an offset and two
    assume constant clock drift. Video times do not prove sensor synchronization.
    With allow_gaps=True, record missing matches and continue to the next request.
    Set html for one portable report or out_dir for separate PNG and JSON files.
    """
    from .preview import video_review

    if isinstance(paths, (str, Path)):
        paths = [paths]
    paths = list(paths)
    times = [_nonnegative(t, "at_ns") for t in at_ns]
    if not paths or not times:
        raise ValueError("At least one video and one time are required")
    marks = [[_nonnegative(t, "align_ns") for t in row] for row in align_ns]
    clocks = _clocks(len(paths), marks)
    width = _nonnegative(within_ns, "within_ns")
    sync = None if sync_within_ns is None else _nonnegative(sync_within_ns, "sync_within_ns")
    if not isinstance(past, bool):
        raise TypeError("past must be a boolean")

    if not isinstance(allow_gaps, bool):
        raise TypeError("allow_gaps must be a boolean")

    def collect(stage):
        with ExitStack() as stack:
            readers = {
                f"cam{i}": _Reader(stack, path, clock)
                for i, (path, clock) in enumerate(zip(paths, clocks), 1)
            }
            images = {}
            snapshots = {}
            for t in sorted(set(times)):
                try:
                    snapshots[t] = _snapshot(readers, t, width, sync, past, stage, images)
                except NoMatch as exc:
                    if not allow_gaps:
                        raise
                    snapshots[t] = {"requested_ns": t, "status": "missing", "reason": str(exc)}
            return {
                "clock": "Elapsed presentation time from the first video frame, in ns",
                "align_ns": marks,
                "alignment": ("first_frames", "one_event", "two_events")[len(marks)],
                "within_ns": width,
                "allow_gaps": allow_gaps,
                "sync_within_ns": sync,
                "past": past,
                "videos": {k: reader.metadata() for k, reader in readers.items()},
                "snapshots": [snapshots[t] for t in times],
            }

    if html is None:
        return batch(out_dir, collect, video_review)
    if out_dir is not None:
        raise ValueError("Choose either html or out_dir")
    dest = Path(html)
    if dest.suffix.lower() not in (".html", ".htm"):
        raise ValueError("Expected an .html or .htm output file")
    if os.path.lexists(dest):
        raise FileExistsError(f"Refusing to replace {dest}")
    with tempfile.TemporaryDirectory(dir=dest.parent, prefix=".bagframe-") as tmp:
        stage = Path(tmp)
        summary = collect(stage)
        video_review(stage, summary, inline=True)
        os.link(stage / "index.html", dest)
        return summary
