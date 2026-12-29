# Choosing frames near an event

A failure happens at time T. Is there a set of frames, one from each camera, that stays close to T **and** close together? Selecting each closest frame independently can miss a valid set. Seeking each video at the same playback time also cannot recover unknown clock offsets.

[Per-recording results](times.csv) · [Time comparison](times.py) · [Video checks](check_video.py) · [Run the small example](../docs/video/)

## Real recording times

We used three recordings each from the [Franka task collection](https://huggingface.co/datasets/SLAI-scientific-embodied-2026/Franka1_mcap_short_task1_0520/tree/3b8ff870ac6961b1c998c2b58a3060367ed632df) and [ROBOTIS button-push collection](https://huggingface.co/datasets/RobotisAI/evButtonPush-260608-0-MCAP/tree/bff78f9fc0dcffcbdc3905c99c719d016e28e9a8). The files are the first, middle (zero-based `n // 2`) and last .mcap paths in lexicographic order at the pinned revisions. The first file in each collection was inspected during development.

Every `/joint_states` **log time** requests an image from each color camera, using each image's **log time** too. Each camera must fall within **±50 ms**. We separately bound the time from the earliest to the latest image in the group. Later images are allowed for this offline task. No procedure estimates a camera clock, exposure time or controller latency. The MCAP command path with `--past` and a separate Header clock has its [own benchmark](snapshots.md).

| Maximum span | Queries | Nearest | Nearest frames as references | All frames as references | Bagframe and exhaustive | Distinct Bagframe groups | Worst Bagframe distance |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 10 ms | 17,310 | 2,901 | 4,375 | 6,345 | 6,345 | 1,707 | 49.914 ms |
| 20 ms | 17,310 | 9,642 | 14,870 | 15,859 | 15,859 | 4,417 | 49.994 ms |
| 40 ms | 17,310 | 15,835 | 16,565 | 16,588 | 16,588 | 7,162 | 49.989 ms |

**Trying every eligible frame as a reference matched Bagframe’s count at all three spans.** The 989 extra matches at 20 ms apply only when the reference choices are restricted to each camera’s nearest frame. All 989 came from the three-camera ROBOTIS files. The two-camera Franka files tie at 2,338 of 2,396 queries. At 40 ms the gap over the restricted control drops to 23. We added the broader control during review after seeing the initial results.

363 queries lack any candidate on at least one camera. Each row reuses the same queries. Adjacent joint samples often reuse a camera group.

The trade-off is distance to T. For each accepted query we measured the farthest selected image's absolute difference from T. On ROBOTIS file 0 at 20 ms span, the median over the same 4,807 queries was **14.079 ms** for independent nearest and **16.465 ms** for Bagframe. Among queries that passed with Bagframe but failed with nearest, that distance increased by a median of **6.557 ms**. A case can meet a 20 ms span while using images almost 50 ms from the requested instant. Lower `--within` if that is unacceptable.

### Controls

1. [pandas.merge_asof](https://pandas.pydata.org/docs/reference/api/pandas.merge_asof.html) with `direction="nearest"` and a 50 ms tolerance, once per camera. We check the group span after joining. The right table returns integer row IDs to avoid rounding large nanosecond timestamps.
2. If independent nearest fails the span test, try **each independently nearest camera frame** as a reference. Pick the nearest image to that reference on the other cameras inside the original ±50 ms window. Count the query if any reference works.
3. Try **every eligible frame** from every camera as the reference, including when independent nearest passed. Again take the nearest image to the reference on each other camera. Prefer earlier times on ties. Add the independent nearest group as another choice. Rank all feasible groups by the same objective as Bagframe.
4. [Bagframe](../src/bagframe/timeline.py) minimizes the largest absolute query distance among feasible sets. Ties favor the shortest span and then the earliest start. Inside the chosen interval pick each camera’s closest sample to T, preferring earlier times. The [selection details](../docs/video/#how-frames-are-chosen) explain the heap scan.
5. Enumerate every tuple of eligible camera samples and rank feasible groups with the same objective. [The script](times.py) asserts exact agreement with Bagframe on the selected timestamp tuple or the absence of a match, for every query and span.

For each tested span the exhaustive control inspected **389,716 tuples** in the six recording sets. The stronger reference control tried **141,607 eligible frames** across the queries with complete windows, plus the independent nearest groups. That frame count also bounds the number of heap steps in Bagframe since each step consumes at least one candidate. Constructing groups, checking tuples, heap operations and binary searches have different costs. This is a search-size comparison only. Small windows are practical to enumerate.

### When every eligible frame can be the reference

What changes when the stronger control and Bagframe both find a group? We compare each group’s **worst distance**, the largest absolute difference between a selected timestamp and T. Both methods use the original window and span limit. The mean reduction includes all equal results.

| Span | Both found a group | Same timestamps | Bagframe closer | Of those, wider span | Tie-break only | Mean reduction | Largest reduction |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 10 ms | 6,345 | 6,329 | 16 | 16 | 0 | 0.008 ms | 4.305 ms |
| 20 ms | 15,859 | 15,693 | 165 | 160 | 1 | 0.070 ms | 15.637 ms |
| 40 ms | 16,588 | 16,341 | 84 | 82 | 163 | 0.027 ms | 16.307 ms |

At 20 ms, 15,693 of 15,859 timestamp tuples were identical. Among the 165 closer results, 160 had a wider span. The biggest reduction occurred at zero-based query 4,017 in ROBOTIS 9. Trying every reference gave offsets of [−33.958, −17.181, −18.321] ms. Bagframe selected [+0.131, −17.181, −18.321] ms, increasing the span from 16.777 to 18.452 ms. The tie-break at query 3,579 in ROBOTIS 0 left the worst distance at 10.495 ms and reduced the span from 10.983 to 9.599 ms. These are recorder timestamp differences. Physical timing accuracy was never measured.

In [times.csv](times.csv), `all_references` counts the matches for the stronger control. Its `same_tuple`, `farther` and `tie_break` columns partition those matches. `narrower_when_farther` counts the subset where choosing closer frames widened the span. For each span, sum `all_references_total_extra_ns` across the six files and divide by the sum of `all_references` and by one million to obtain the mean reduction in ms. Use the largest `all_references_max_extra_ns` for the maximum.

The observed tie in counts need not hold on other inputs. For a small constructed example in ms, query 2 with four cameras at `[2]`, `[12]`, `[0, 11]` and `[3, 14]`. A 12 ms window on either side admits every frame. The group (2, 12, 11, 3) meets a 10 ms span. A reference at 0, 2 or 3 picks 0 from camera three. A reference at 11, 12 or 14 picks 14 from camera four. Either choice breaks the span bound. This example is separate from the recordings.

### What the controls represent

[MV-UMI](https://arxiv.org/html/2509.18757v1) matches views by closest time after a shared event. [UMI-3D](https://arxiv.org/html/2604.14089v1) uses nearest observations with a tolerance for sensor alignment. [LeRobot's PyAV path](https://github.com/huggingface/lerobot/blob/bba596a450a12705ae1641bd7e42354af137d54f/src/lerobot/datasets/video_utils.py#L190-L300) selects by distance to a requested time within one file. The table tests timestamp selection rules using pandas and explicit controls. We did not run those full data pipelines. If your task is the frame being displayed during playback, [TorchCodec](https://github.com/meta-pytorch/torchcodec/blob/b9e7bfe769a3ff6f55a86194de5f491c7ae67b66/src/torchcodec/decoders/_video_decoder.py#L424-L471) provides that operation. [VidAlign](https://github.com/ashwhall/vidalign/tree/1e9ebccbe79149148ed9d0462cb77ee1cdc4ce20) supports visual alignment and clip extraction.

### A second timestamp source

We also ran the same selection rules on three [TUM RGB-D](https://portal.fis.tum.de/en/publications/a-benchmark-for-the-evaluation-of-rgb-d-slam-systems/) Freiburg 1 sequences. Every line of pose data in `groundtruth.txt` requests an RGB timestamp and a depth timestamp. We convert decimal timestamps to integer ns, keep out-of-range queries and never load a pose value.

| Maximum span | Queries | Nearest | Nearest frames as references | All frames as references | Bagframe and exhaustive | Distinct groups | Worst Bagframe distance |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 10 ms | 8,077 | 3,060 | 3,837 | 4,445 | 4,445 | 1,113 | 49.999 ms |
| 20 ms | 8,077 | 5,915 | 7,028 | 7,028 | 7,028 | 2,693 | 49.304 ms |
| 40 ms | 8,077 | 7,026 | 7,028 | 7,028 | 7,028 | 3,695 | 49.304 ms |

Trying every eligible frame as a reference produced **identical selected timestamps** to Bagframe at every tested span. At 20 and 40 ms, restricting references to independently nearest frames already matched the counts. This evaluation checks timestamps only. No image or pose accuracy is inferred.

## Check the video path

The time-array comparisons above bypass video decoding. We made two further checks on the actual `snapshot_videos` API.

- **ROBOTIS 0.** We put the original JPEG packets from each camera into a separate MOV file. We assigned variable-rate presentation timestamps from the MCAP log with a 1 ns time base and supplied the known start offsets using `align_ns`. [ffprobe](https://ffmpeg.org/ffprobe.html) confirmed every packet time. At a 20 ms span, Bagframe's frames matched the exhaustive timestamps on **4,807 queries**, with all **443 other queries** reported missing. This is a controlled remux of one file from the first table.
- **SO100.** We used the original [two AV1 files](https://huggingface.co/datasets/lerobot/svla_so100_pickplace/tree/728583b5eaf9e739a7f119e2def466fa1d552402) from LeRobot. Both have 19,631 frames at 30 Hz. We sampled the midpoints of 64 equal bins across the first 654 seconds. The result **tied independent nearest** at all times. All 128 exported images matched the nearest presentation timestamp from ffprobe. Their RGB pixels matched a full sequential decode with the same PyAV build. The [small demo](../docs/video/) uses modified excerpts and is excluded here.

### Reproduce

Run from the repository root. We used Python 3.12.12 on Linux ARM64 and ffprobe 6.1.1. The script verifies the SHA-256 of every download. The data stay outside the checkout.

```sh
python3.12 -m venv .venv
. .venv/bin/activate
pip install -e '.[video]' mcap==1.7.0 pandas==3.1.2 av==19.1.0 Pillow==13.0.0
d="$(mktemp -d)"
base=https://huggingface.co/datasets/SLAI-scientific-embodied-2026/Franka1_mcap_short_task1_0520/resolve/3b8ff870ac6961b1c998c2b58a3060367ed632df
for id in 192838 200859 204822; do
  stem="task101-bag_20260517_$id"
  curl -fL "$base/$stem/$stem"_0.mcap -o "$d/$id.mcap"
done
base=https://huggingface.co/datasets/RobotisAI/evButtonPush-260608-0-MCAP/resolve/bff78f9fc0dcffcbdc3905c99c719d016e28e9a8
for id in 0 32 9; do
  curl -fL "$base/$id/$id"_0.mcap -o "$d/$id.mcap"
done
python bench/times.py "$d" > "$d/robots.csv"
```

For the optional TUM comparison and the complete CSV, continue in the same shell.

```sh
base=https://webshare.cvg.cit.tum.de/g/rgbd/dataset/freiburg1
for id in xyz desk rpy; do
  name="rgbd_dataset_freiburg1_$id.tgz"
  curl -fL "$base/$name" -o "$d/$name"
done
python bench/times.py "$d" --tum > "$d/times.csv"
diff -u bench/times.csv "$d/times.csv"
```

The decoder checks use `0.mcap` from the first block, ffprobe on PATH and two original MP4s.

```sh
base=https://huggingface.co/datasets/lerobot/svla_so100_pickplace/resolve/728583b5eaf9e739a7f119e2def466fa1d552402/videos
for view in top wrist; do
  curl -fL "$base/observation.images.$view/chunk-000/file-000.mp4" -o "$d/$view.mp4"
done
python bench/check_video.py "$d"
```
