# Bagframe

**Cut one observation out of a ROS 2 recording and keep the transforms needed to put it back in the world.**

[![CI](https://github.com/sige0002/bagframe/actions/workflows/ci.yml/badge.svg)](https://github.com/sige0002/bagframe/actions/workflows/ci.yml) · [Native ROS 2 comparison](bench/) · [How it works](docs/method.md) · [日本語](docs/ja.md)

A LiDAR scan looks wrong. You need a small file for a teammate or a regression test. A time filter drops the static mounting transform. Even if you save the last message on `/tf`, the sensor timestamp can sit between two odometry updates. Bagframe finds the original records needed on every edge of the frame tree.

![One IMU sample needs transforms from both sides of the cut](docs/window.svg)

## Try a real recording

Python 3.10+ and a local, indexed ROS 2 MCAP. No ROS installation needed.

```sh
pip install 'git+https://github.com/sige0002/bagframe.git'
curl -fL 'https://raw.githubusercontent.com/TUM-AVS/RoboRacer-Dynamics/d3745069ffa6704dbf827c14bb61d634589c92f0/DataAcquisition/bags/stanley_0.6/rosbag2_2025_05_16-11_18_23_0.mcap' -o lap.mcap
bagframe lap.mcap --list
bagframe lap.mcap scan.mcap -t /scan --frame 430 --target odom
```

This [RoboRacer recording](https://github.com/TUM-AVS/RoboRacer-Dynamics) yields one laser scan and three TF messages. Two were logged before the observation and one after. Load the **whole** small file into an offline TF buffer. A [native ROS reader](bench/oracle.py) shows the exact steps.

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

`Recording` indexes the full TF history once. Absolute sensor-time searches also build a timestamp index per requested topic on first use. No sensor payloads are held between calls. Use ordinary `cut` for a single query or when TF history is too large for memory. Inputs must be closed and unchanged.

On [100 cuts from the drive above](bench/#repeated-queries), writing individual files took **3.785 s** with separate Python calls and **0.276 s** with the batch CLI. Every output MCAP was byte-identical. A custom script that kept all scan payloads in memory and assumed ±50 ms of dynamic TF was enough took **0.110 s** and matched every pose too. The batch approach determines context from the data and used less peak memory than this control on this recording.

## Use your own bag

```sh
# Inspect the plan without writing a file.
bagframe drive.mcap -t /scan --target odom --start 8.25 --duration 0.5 --json

# Keep two sensor topics. Select by log time, resolve transforms by header stamp.
bagframe drive.mcap corner.mcap -t /scan -t /imu --target odom --start 8.25 --duration 0.5
```

- `--frame` counts from zero within one topic in log-time order. A tie still selects exactly one message.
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

## Scope

The output contains the selected sensor messages and whole supporting TF envelopes, with their original payloads, log and publish times, sequence numbers, schemas and channel metadata. A single TF message may contain unrelated transforms. Check the contents before sharing. File-level metadata, attachments, robot descriptions and unselected topics are omitted.

This is for offline lookups with sufficient buffer history. A supporting message can arrive after the sensor or minutes earlier. A live subscriber or real-time player can therefore observe a different sequence. The tool does not repair missing data, regenerate QoS configuration or deskew a point cloud. See [supported inputs and failure cases](docs/method.md).

## Develop

```sh
pip install -e '.[test]'
pytest -q
ruff check .
```

MIT · Original recordings retain their own terms.
