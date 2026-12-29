# Bagframe

**Find the same moment in several videos. Share one offline HTML file with the frames, their timing and any alternatives.**

[![CI](https://github.com/sige0002/bagframe/actions/workflows/ci.yml/badge.svg)](https://github.com/sige0002/bagframe/actions/workflows/ci.yml) · [View the example](https://sige0002.github.io/bagframe/) · [Video guide](docs/video/) · [Timestamp comparison](bench/video.md) · [ROS 2 MCAP](#try-two-arm-snapshots) · [日本語](docs/ja.md)

A grasp looks wrong around 3.7 seconds. Which wrist and overhead frames belong in the bug report? Use your own video paths below or download the [offline sample HTML](docs/video/example.html).

```sh
pip install 'bagframe[video] @ git+https://github.com/sige0002/bagframe.git'
bagframe video top.mp4 wrist.mp4 --at 3.7 --at 5.4 --sync-within 20ms --html slip.html
```

Open `slip.html`. The images and downloadable JSON are embedded. Expand **Compare independent nearest** to inspect a frame that changed. The report includes filenames and images, so review it before sharing. A single video works too.

[![A gripper approaches a block. Two camera views at the selected time, with the nearest alternative marked on the timeline.](docs/video/preview.png)](https://sige0002.github.io/bagframe/)

For this [SO100 demo](docs/video/), we cropped the images and kept every other wrist frame to illustrate different frame rates. At 3.7 s the independently closest frames are 33.33 ms apart. The closest pair within 20 ms uses the overhead frame one step earlier. Both frames are now **33.33 ms before** the request. The original videos have matching presentation times.

- `--at 1:23.456` uses the first camera's elapsed time. Repeat for a batch. Times start at the first displayed frame of each video. **If recordings started separately**, mark a shared event, e.g. `--align 2.0 2.35`. Two events can model constant drift. Camera exposure times remain unknown.
- By default each camera contributes its closest frame within ±50 ms. `--past` excludes later frames. `--sync-within 20ms` searches all cameras jointly, minimizing the largest distance from the request while respecting the span. Set `--within` to control that trade-off.
- Omit output options for a dry run, or use `--out-dir case` for separate PNG, JSON and HTML files. If a time cannot be matched, the batch fails. `--allow-gaps` marks the missing times and keeps going. Limits stay fixed.

On [six robot recordings](bench/video.md), we queried **17,310** joint-state log times with a ±50 ms window and a 20 ms span. **Trying every frame in the window as a reference, Bagframe and exhaustive search tied at 15,859 matches.** Independent nearest found 9,642. Trying only each camera’s nearest frame as a reference found 14,870. The 989 extra matches apply only to that narrower comparison, all on three-camera recordings.

Bagframe and the method using every reference selected identical timestamps 15,693 times. Bagframe brought the farthest frame closer to the request 165 times, widening the camera span in 160 of those cases. One more group differed on a tie-break. **Across all 15,859 matches the mean reduction in worst distance was 0.070 ms.** Bagframe selected 4,417 distinct groups. These are offline comparisons using recorder time. Camera exposure times remain unknown.

## Already have timestamps?

Give `Timeline` sorted timestamp arrays on a shared clock. It returns the indices into your original data. No video or ROS files are required.

```python
from bagframe import Timeline

line = Timeline.from_seconds({"wrist": [0.006, 0.013], "overhead": [0.007, 0.015]})
moment = line.at_seconds(0.010, within=0.004, sync_within=0.002)
for sample in moment.matches:
    print(sample.source, sample.index, sample.delta_ns)
# wrist 0 -4000000
# overhead 0 -3000000
```

For integer nanoseconds use `Timeline(streams).at(t_ns, within_ns=..., sync_within_ns=...)` directly to preserve the original precision.

[Clock assumptions, time selection and video API](docs/video/) · [Comparison code and datasets](bench/video.md)

## Inspect a ROS 2 command

**Pick a command or playhead time in a ROS 2 MCAP. Get the original camera messages, joint states and a small recording you can open offline.**

[Dual-arm comparison](bench/snapshots.md) · [Native ROS 2 TF tests](bench/) · [How it works](docs/method.md)

Python 3.10+, one indexed MCAP and no ROS installation. Bagframe keeps original messages. You choose which topics need transforms and how far apart their timestamps may be.

[**Download two dual-arm snapshots**](https://github.com/sige0002/bagframe/raw/main/docs/dual/snapshots.zip) and open `index.html` after extraction. Inspect four cameras and joint readings for commands 2100 and 3500. Each snapshot includes a playable MCAP and a record of the selected source messages. [Sample and license](docs/dual/)

[![Four camera views and their timing at command 2100 of a T-shirt folding recording](docs/dual/preview.png)](docs/dual/)

## Try two arm snapshots

This [small SO-100 simulation](https://huggingface.co/datasets/hanminhyeong/so100-rosbag2-mcap-lerobot-v3-reference/tree/c9ba5e7965e51ffc6b74da357bb16b30cd3ab659) includes two cameras, joint states and a command stream with no ROS Header.

```sh
pip install 'git+https://github.com/sige0002/bagframe.git'
curl -fL 'https://huggingface.co/datasets/hanminhyeong/so100-rosbag2-mcap-lerobot-v3-reference/resolve/c9ba5e7965e51ffc6b74da357bb16b30cd3ab659/fixture/rosbag2_so100_sim/rosbag2_so100_sim.mcap' -o arm.mcap
bagframe arm.mcap --anchor /arm_controller/commands --frame 50 --frame 90 \
  --keep-type sensor_msgs/CompressedImage --keep /joint_states \
  --past --within 100ms --sync-within 20ms --preview --out-dir review
```

Open **`review/index.html`**. Each command has its own images, numerical values, timestamp table and MCAP. The [manifest](docs/method.md#snapshot-evidence) also gives the original channel, sequence, payload SHA-256 and timestamps in integer nanoseconds. To start from a time on a player, replace `--anchor … --frame …` with `--at 1.8`. Use `--keep /arm_controller/commands` to include that headerless topic in a plain `--past` query without a header constraint.

## Find a group that fits

In a real [DualArxR5a folding demonstration](bench/snapshots.md), four cameras and the latest joint state span **54.04 ms** by header time at command 2100. Keeping the pictures and choosing a joint sample **30 ms earlier** brings the span down to **32 ms**. This is the newest joint sample that fits that 32 ms interval.

![Two choices at command 2100. The joint state changes and the header span falls from 54.04 to 32 ms.](docs/group.svg)

```sh
bagframe dual.mcap --anchor io_teleop/joint_cmd --frame 2100 \
  --keep-type sensor_msgs/CompressedImage --keep io_teleop/joint_states \
  --past --within 100ms --sync-within 40ms --preview --out-dir command
```

| Option | What it constrains |
| --- | --- |
| `--anchor TOPIC --frame N` | Keeps that exact zero-based message. Its **log time** becomes the query time for the other topics. |
| `--keep TOPIC` or `--keep-type TYPE` | Copies one message per selected topic without requiring a TF frame. Repeat either option. |
| `--past --within 100ms` | Only data **logged** in the preceding 100 ms, including both endpoints. Without further constraints, takes the latest per topic. |
| `--sync-within 40ms` | Searches for observations whose **Header stamps** span at most 40 ms. Maximizes the oldest stamp, minimizes the span, then takes the newest stamp per topic in that interval. |
| `--max-stamp-age 160ms` | Also requires each Header stamp to be within 160 ms before the query. Only meaningful if recorder and header clocks agree. |

Both header constraints require `--past` and positive, comparable stamps on the selected observations. They exclude the anchor and supporting TF. A recording timestamp cannot establish when a policy received an image. In two of four tested recordings, even well-grouped observations had header times hundreds of milliseconds or more behind the command log. Check the clocks before treating that difference as latency.

The preview and manifest flag observations logged at the same time as the command. Their availability to the controller is unknown. A Header can also be ahead of the query even when its record is in the past. Bagframe flags these observations and `--max-stamp-age` excludes them.

On [27,292 recorded commands](bench/snapshots.md), 10,853 independent latest-message snapshots met the 100 ms log and 40 ms header limits. Bagframe, an exhaustive script and holding the last result from ROS 2 Jazzy's Python ApproximateTimeSynchronizer each reached 27,037. The groups differ and neighboring commands often share frames. Use ROS message filters when you need a live callback. Bagframe makes an offline artifact at a particular command, with optional transform context.

```python
from bagframe import NoMatch, Recording

log = Recording("arm.mcap")
try:
    event = log.cut(
        "case.mcap",
        anchor="/arm_controller/commands",
        frame=50,
        keep_types="sensor_msgs/CompressedImage",
        keep="/joint_states",
        past=True,
        within_ns=100_000_000,
        sync_within_ns=20_000_000,
    )
except NoMatch as error:
    print(error)
else:
    print(event.selection.stamp_span_ns)
```

## Keep a scan in its world frame

A LiDAR scan looks wrong. A time filter drops the static mounting transform. Even if you save the last message on `/tf`, the sensor timestamp can sit between two odometry updates. Bagframe finds the original records needed on every edge of the frame tree.

![One IMU sample needs transforms from both sides of the cut](docs/window.svg)

```sh
curl -fL 'https://raw.githubusercontent.com/TUM-AVS/RoboRacer-Dynamics/d3745069ffa6704dbf827c14bb61d634589c92f0/DataAcquisition/bags/stanley_0.6/rosbag2_2025_05_16-11_18_23_0.mcap' -o lap.mcap
bagframe lap.mcap --list
bagframe lap.mcap scan.mcap -t /scan --frame 430 --target odom
```

This [RoboRacer recording](https://github.com/TUM-AVS/RoboRacer-Dynamics) yields one laser scan and three TF messages. Two were logged before the observation and one after. Load the **whole** small file into an offline TF buffer. A [native ROS reader](bench/oracle.py) shows the exact steps.

Mix transformed sensors with raw state and command messages. Only the scan requests a transform here.

```sh
bagframe lap.mcap braking.mcap --anchor /commands/motor/speed --frame 2100 \
  -t /scan --target odom --laser-span --keep /drive --keep /odom --past --within 100ms
```

In [100 command snapshots](bench/snapshots.md#command-snapshots-with-tf), 95 used supporting TF logged **after** the command. The report counts these separately. Load the clip offline for pose queries.

## Cut at a playhead time

You spotted a problem at 1.969 seconds in the recording. Collect one scan near that instant and retain enough transforms for **every ray**.

```sh
bagframe lap.mcap rays.mcap -t /scan --at 0:01.969 --within 2ms --target odom --laser-span
```

Here the nearest scan is **52,424 ns later** than requested. Its next scan arrives before one required TF message. A single longer log window would include that next observation too.

| Time you know | Selector |
| --- | --- |
| Elapsed time from the first log record across all topics | `--at 1.969`, `--at 1969ms` or `--at 0:01.969` |
| Absolute MCAP log time | `--at-ns 1747387105901847927 --within 0` |
| ROS sensor header time | `--stamp-ns 1747387105903702745 --within 0` |
| A full interval of logged messages | `--start 1.90 --duration 0.10` |

Nearest queries pick one observation per requested topic. The inclusive limit defaults to **50 ms per topic**. Set `--within 0` for an exact match. Ties prefer the earlier time, then the earlier log record and reader order. If any topic misses the limit or lacks TF, no file is written. Different topics may select different instants. Use `--json` to inspect signed differences, both clocks and the end of TF coverage in integer nanoseconds. Header searches scan the selected topics in full.

For a known exposure or acquisition duration, add `--span 15ms` to retain all TF samples needed through that interval after each header. For a standard LaserScan, `--laser-span` uses the number of ranges and the message's time increment. A multi-ray scan without timing is rejected. Other selected sensor types keep header-only coverage.

```python
from bagframe import cut

case = cut(
    "lap.mcap",
    topics="/scan",
    target="odom",
    at_offset_ns=1_969_000_000,
    within_ns=2_000_000,
    laser_span=True,
)
print(case.matches[0].delta_ns, case.matches[0].tf_until_ns)
```

In [22 RoboRacer scans](bench/#laser-ray-queries), native ROS 2 matched the source pose at **23,782 / 23,782** ray times with `--laser-span`, compared with 12,198 using header-only TF. All static transforms plus ±50 ms of dynamic TF also matched every pose, using 132 TF messages versus 87. The difference in total bytes was about 1%.

## Extract several moments at once

Copy the times you marked while reviewing a recording. Put each moment in its own file, with the TF it needs.

```sh
bagframe lap.mcap -t /scan --target odom --laser-span \
  --at 0:01.969 --at 10.81 --at 20500ms --out-dir moments
```

This writes `moments/0001.mcap`, `0002.mcap`, `0003.mcap` and `manifest.json`. The manifest pairs each request with the signed timing error, both timestamps and the path through the TF tree. Request order and duplicates are preserved. Repeat one selector type per batch (`--at`, `--at-ns` or `--stamp-ns`). Omit the output directory and use `--json` to inspect the plan. The directory must be new. If any query lacks a match or TF context, the directory is never published.

```python
from bagframe import Recording

log = Recording("lap.mcap")
for i, t in enumerate([1_969_000_000, 10_810_000_000, 20_500_000_000]):
    event = log.cut(
        f"sample-{i}.mcap", topics="/scan", target="odom", at_offset_ns=t, laser_span=True
    )
    print(event.matches[0].delta_ns)
```

`Recording` indexes the full TF history once, on the first query that needs it. Absolute sensor-time searches also build a timestamp index per requested topic on first use. No sensor payloads are held between calls. Use ordinary `cut` for a single query or when TF history is too large for memory. Inputs must be closed and unchanged.

On [100 cuts from the drive above](bench/#repeated-queries), writing individual files took **3.785 s** with separate Python calls and **0.276 s** with the batch CLI. Every output MCAP was byte-identical. A custom script that kept all scan payloads in memory and assumed ±50 ms of dynamic TF was enough took **0.110 s** and matched every pose too. The batch approach determines context from the data and used less peak memory than this control on this recording.

## Use your own bag

```sh
# Inspect the plan without writing a file.
bagframe drive.mcap -t /scan --target odom --start 8.25 --duration 0.5 --json

# Keep two sensor topics. Select by log time, resolve transforms by header stamp.
bagframe drive.mcap corner.mcap -t /scan -t /imu --target odom --start 8.25 --duration 0.5
```

- `--frame` counts from zero within one topic in log-time order. Equal log times use MCAP reader order. A tie still selects exactly one message.
- `--start` and `--duration` are decimal seconds from the start of the file. `--start-ns` and `--end-ns` take absolute log times. Intervals include the start and exclude the end.
- Set `--tf` and `--tf-static` for namespaced streams. Output paths must be new. The command fails if any requested topic is absent or any selected stamp cannot be resolved.

```python
from bagframe import cut

report = cut("lap.mcap", "case.mcap", topics=["/scan"], target="odom", frame=430)
print(report.paths, report.before, report.after)
```

## What it saves

On **80 cuts from four public recordings**, we loaded the original and each clip with ROS 2 Jazzy and compared poses at 419 sensor timestamps. The two window sizes overlap. These are 419 lookup attempts.

| Selection | Matching poses | TF messages retained |
| --- | ---: | ---: |
| MCAP 0.4.0 time filter | 124 / 419 | 1,087 |
| Also keep the latest message per TF channel | 296 / 419 | 1,205 |
| Keep every static transform and ±50 ms of dynamic TF | 419 / 419 | 3,285 |
| **Bagframe** | **419 / 419** | **460** |

All-static padding also works here. Bagframe picked the context automatically and wrote 12.2% fewer total bytes than that control. For static-only GreenBot the last-message option already sufficed. The [benchmark](bench/) includes two longer padding controls, every per-window result and reproduction commands. A direct indexed filter can be faster. Bagframe scans the full TF history.

## MCAP scope

Each MCAP contains the selected data messages and whole supporting TF envelopes, with their original payloads, log and publish times, sequence numbers, schemas and channel metadata. A single TF message may contain unrelated transforms. Check the contents before sharing. File-level metadata, attachments, robot descriptions and unselected topics are omitted.

An optional [offline preview](docs/method.md#snapshot-evidence) includes camera images and values from the selected messages. Inspect it before sharing.

This is for offline lookups with sufficient buffer history. A supporting message can arrive after the sensor or minutes earlier. A live subscriber or real-time player can therefore observe a different sequence. The tool does not repair missing data, regenerate QoS configuration or deskew a point cloud. See [supported inputs and failure cases](docs/method.md).

## Develop

```sh
pip install -e '.[test,video]'
pytest -q
ruff check .
```

MIT · Original recordings retain their own terms.
