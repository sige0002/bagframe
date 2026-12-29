# Review a moment in camera videos

Use one local video per view. You can also pass timestamp arrays directly to [`Timeline`](../../README.md#already-have-timestamps) when the original data lives in an application, another container or a sensor log.

## Open the sample

[Open the example in your browser](https://sige0002.github.io/bagframe/) or download [example.html](example.html) using GitHub's **Download raw file** button and open it in a browser. The file contains five still images, the selected timestamps and a JSON download. No installation is required.

Each solid dot marks a selected frame. A ring marks an independently nearest alternative. Expand the comparison beneath the overhead view to see that alternative. Both wrist and overhead have a frame at 5.4 s, so the second query needs no change.

![Two SO100 camera views at 3.7 s with the overhead alternative](preview.png)

We made the wrist view 15 Hz for this example. Both public source videos are 30 Hz. The [evaluation](../../bench/video.md) uses the unmodified source videos and separate robot recordings.

## Use your own videos

```sh
# Single camera, no files written
bagframe video table.mp4 --at 0:07.250 --json

# A shared event appears at 2.0 seconds in the first video and 2.35 in the second
bagframe video table.mp4 wrist.mov --align 2.0 2.35 --at 7.25 --html event.html

# Use a second shared event to account for a constant difference in clock rates
bagframe video table.mp4 wrist.mov --align 2 2.35 --align 62 62.38 \
  --at 7.25 --at 8.1 --within 35ms --sync-within 20ms --allow-gaps --out-dir moments
```

A video time means elapsed **presentation time** from that file's first decoded frame. Use the same visible event in every file, in command-line order. Positive signed differences mean a chosen frame is later than the request. `--past` restricts results to the requested time or earlier. This restriction applies to presentation time only.

| Shared events | Assumption |
| --- | --- |
| None | All first video frames coincide. Container start times and file creation dates are ignored. |
| One | The first camera defines time. With `--align 2 2.35`, subtract 350 ms from the second camera's elapsed time. |
| Two | Map each pair of marks onto the first camera's marks by a straight line. This also extrapolates outside the marks. |

These assumptions are supplied by the caller. Errors in the marks carry into the result. A clock reset, skipped section or changing drift can invalidate the mapping. Split such recordings first. Matching timestamps never establishes simultaneous exposures. For measured latencies or hardware acquisition timestamps, use the original times with `Timeline`.

### Outputs

- `--html report.html` embeds PNGs and downloadable JSON in one script-free page. Repeated images can make large batches expensive. Use a small set of times for sharing.
- `--out-dir moments` saves `index.html`, `manifest.json` and separate PNGs. Images with the same camera and PTS are reused. Both output modes require a new path.
- `--json` prints the same report data to stdout. Omit both output paths to inspect timestamps without exporting frames.
- By default any missing group stops the batch before publication. `--allow-gaps` includes a `missing` row with its reason instead. File errors still stop the batch.

The JSON includes basenames, first PTS, stream indices, rational time bases, supplied marks and the time mapping. Each successful request reports the selected frames, signed differences, nearest alternatives and both spans in integer nanoseconds. PNG exports include SHA-256 digests. In single-file mode the PNG names identify embedded images. The images are 8-bit RGB views of decoded pixels, with no rotation metadata applied. Keep original videos for depth, HDR, orientation or forensic work. Review private content, including alternatives, before sharing.

### Python

```python
from bagframe import snapshot_videos

report = snapshot_videos(
    ["table.mp4", "wrist.mov"],
    at_ns=[7_250_000_000, 8_100_000_000],
    align_ns=[[2_000_000_000, 2_350_000_000]],
    within_ns=35_000_000,
    sync_within_ns=20_000_000,
    allow_gaps=True,
    html="check.html",
)
for row in report["snapshots"]:
    print(row["requested_ns"], row["status"], row.get("span_ns"))
```

For in-memory arrays, use `Timeline.from_seconds(streams).at_seconds(t, within=0.05, sync_within=0.02)`. Decimal seconds are rounded to the nearest ns with ties to even. Any precision already lost in floating-point timestamps cannot be recovered. Use `Timeline(streams).at(t_ns, within_ns=50_000_000, sync_within_ns=20_000_000)` directly for integer ns.

### How frames are chosen

1. [PyAV](https://pyav.basswood.io/docs/stable/api/time.html) decodes each camera in presentation order. We multiply the original PTS difference by the frame time base, apply the clock mapping using rational arithmetic, then round once to integer nanoseconds with ties to even. Average FPS is never used for selection.
2. Within the inclusive query window, the default nearest search prefers earlier times on ties. For an equal timestamp in an array we return the first row. Independent queries can reuse the same frame.
3. With a span bound, [the selector](../../src/bagframe/timeline.py) finds the group that minimizes the **largest absolute difference** from the request. Ties favor the smallest span, then earliest start. Within that interval each source contributes its closest sample.
4. For each possible start, the earliest available timestamp from each stream gives the smallest possible right edge. Pushing that edge later cannot improve either objective. A heap advances the stream at the left edge until one stream runs out. Each heap step consumes at least one candidate. The algorithm never builds a Cartesian product. If the limit is impossible but every camera contributed a candidate, the error gives the smallest feasible span at that time.

For example, at 10 ms, cameras with times `[6, 13]` and `[7, 15]` ms would normally return 13 and 7. Under a 4 ms query window and 2 ms span, only 6 and 7 work. Tightening the span to zero reports a minimum possible span of 1 ms.

### Decode limits

Use trusted local files with one playable video stream each. Codec and container support follows the installed PyAV build. We require strictly increasing frame PTS and a stable time base. A file without valid timestamps cannot be matched using frame rate alone.

Queries are processed in time order and restored to request order, including duplicates. For distant windows the reader attempts a backward keyframe seek. If the seek fails or starts too late, it reopens and scans from the start. Only decoded segments are checked. A damaged index, inaccurate source PTS, dropped exposures or resets inside skipped portions can still defeat a lookup. This tool does not detect those reliably.

## Example provenance and reproduction

The five images in [example.html](example.html) and the screenshot come from [LeRobot's SO100 pick-and-place data](https://huggingface.co/datasets/lerobot/svla_so100_pickplace/tree/728583b5eaf9e739a7f119e2def466fa1d552402), distributed under the [Apache License 2.0](../dual/LICENSE). We cropped the work area from the first seven seconds, re-encoded it without audio and kept every other wrist frame. We added a source and license notice to the sample report. No videos are redistributed here.

To reproduce the clips, first install Bagframe from the repository root with `pip install '.[video]'`. The following commands require curl and FFmpeg with libx264. They download about 470 MB to a temporary directory.

```sh
d="$(mktemp -d)"
base=https://huggingface.co/datasets/lerobot/svla_so100_pickplace/resolve/728583b5eaf9e739a7f119e2def466fa1d552402/videos
for view in top wrist; do
  curl -fL "$base/observation.images.$view/chunk-000/file-000.mp4" -o "$d/$view.mp4"
done
mkdir "$d/demo"
ffmpeg -threads 2 -i "$d/top.mp4" -t 7 -an -vf "crop=480:288:80:120" \
  -c:v libx264 -crf 24 -threads 2 -movflags +faststart "$d/demo/top.mp4"
ffmpeg -threads 2 -i "$d/wrist.mp4" -t 7 -an -vf "crop=480:288:80:120,select='not(mod(n,2))'" \
  -r 15 -c:v libx264 -crf 24 -threads 2 -movflags +faststart "$d/demo/wrist.mp4"
bagframe video "$d/demo/top.mp4" "$d/demo/wrist.mp4" \
  --at 3.7 --at 5.4 --sync-within 20ms --html "$d/demo/review.html"
```
