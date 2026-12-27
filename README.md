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

This is for offline lookups with sufficient buffer history. A supporting message can arrive after the sensor or minutes earlier. A live subscriber or real-time player can therefore observe a different sequence. The tool does not repair missing data, regenerate QoS configuration or resolve per-point LiDAR times. See [supported inputs and failure cases](docs/method.md).

## Develop

```sh
pip install -e '.[test]'
pytest -q
ruff check .
```

MIT · Original recordings retain their own terms.
