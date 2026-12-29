# Offline TF benchmark

[Video and timestamp matching](video.md) includes the pandas, reference-camera and exhaustive controls.

[New command-time tests](snapshots.md) cover four cameras, joint states, exact commands and 100 scans with mobile-robot controls.

Each recording contributes ten sensor messages at the centers of the chronological deciles. At each anchor we cut `[log_time, log_time + width)` at widths of 1 ms and 100 ms. We query its target frame for every retained sensor message at that message's `header.stamp`, using its `header.frame_id` as the source frame. The widths overlap, so a message can contribute a query to each width.

Every method gets the same sensor topic and log-time window.

- **Filter** uses Foxglove MCAP CLI 0.4.0 with `-S`, `-E`, and exact topic filters for the sensor, `/tf`, and `/tf_static`. [MCAP CLI release](https://github.com/foxglove/mcap/releases/tag/releases%2Fmcap-cli%2Fv0.4.0)
- **Last** adds `-l '^/tf(_static)?$'`, retaining the latest message before the window start per `/tf` and `/tf_static` channel.
- **±100 ms** and **±1 s** pad both ends for `/tf` and `/tf_static`, plus the latest `/tf_static` message before the padded start per channel. The sensor window keeps its original bounds.
- **All static** keeps every static message throughout the recording and pads only dynamic TF by 50 ms or 100 ms on both sides. We added these stronger controls after observing the late static message in OomWoo.
- **Bagframe** calls `bagframe.cut` with the sensor topic, target frame, and window.

The preparation script verifies each output's exact sensor record multiset and checks every retained TF message against the source, comparing topic, CDR bytes, log time, publish time, and sequence number. The oracle deserializes each MCAP with ROS 2 Jazzy `rosbag2_py` and loads its entire TF stream into a fresh `tf2_py.BufferCore` before querying. It compares translations and quaternion components to results from the full source buffer with absolute and relative tolerances of `1e-9`, accounting for equivalent quaternion signs. The 24-hour cache covers the full TF stamp span of each recording.

## Results

Cells show pose matches over full-source lookups, followed by total TF messages across the cuts. Every source lookup succeeded. Every method passed the record integrity checks.

| Recording | Filter | Last | ±100 ms | ±1 s | All static + 50 ms | All static + 100 ms | Bagframe |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| ETH3D Plant 1 | 124/230 · 966 | 132/230 · 986 | 230/230 · 4,678 | 230/230 · 31,214 | 230/230 · 2,864 | 230/230 · 4,678 | 230/230 · 296 |
| GreenBot | 0/114 · 0 | 114/114 · 20 | 114/114 · 20 | 114/114 · 20 | 114/114 · 20 | 114/114 · 20 | 114/114 · 20 |
| TUM RoboRacer | 0/55 · 49 | 40/55 · 89 | 55/55 · 270 | 55/55 · 2,070 | 55/55 · 171 | 55/55 · 270 | 55/55 · 104 |
| OomWoo M2 | 0/20 · 72 | 10/20 · 110 | 18/20 · 360 | 18/20 · 2,788 | 20/20 · 230 | 20/20 · 362 | 20/20 · 40 |
| Total | 124/419 · 1,087 | 296/419 · 1,205 | 417/419 · 5,328 | 417/419 · 36,092 | 419/419 · 3,285 | 419/419 · 5,330 | 419/419 · 460 |

Plant uses `/sensor/imu_01` → `root`, GreenBot uses `/ouster/imu` → `base_link`, and both laser recordings use `/scan` → `odom`. With all static transforms retained, both padding widths recovered every tested lookup. The leaner of these two controls wrote 835,802 bytes. Bagframe wrote 733,865 bytes using the same Python MCAP writer. This is 12.2% less across these cuts. Sensor payloads and container overhead account for most of the bytes. The number of TF messages is a different measure.

The two earlier-message padding controls missed the same OomWoo scan in both window widths. Its required `/tf_static` message was logged 1.269 s after the anchor. Last, both padding methods, and Bagframe tied on poses and TF counts in every GreenBot window, where a single static message sufficed. Last also tied Bagframe on those measures in nine windows across the laser recordings and used fewer TF messages in aggregate on RoboRacer, where it matched 40 of 55 poses. [Per-window results](results.csv)

In the CSV, `wrong` counts differing poses and `extra` counts cut-only successes. Both were zero in every cut. `<method>_outside_tf` counts TF messages logged outside the sensor window. `<method>_bytes` includes compression and MCAP container overhead, including metadata and attachments when copied by the CLI. The recorded run used Linux arm64 and Python 3.12.12.

## Reproduce

Use Python 3.12, Docker, and the Foxglove `mcap` 0.4.0 binary on `PATH`. Run from the repository root. `prepare.py` verifies the SHA-256 of each pinned recording. The Docker command mounts both data directories and the oracle read-only.

```sh
bench_dir="$(mktemp -d)"
mkdir "$bench_dir/inputs"
curl -fL 'https://huggingface.co/datasets/gpdaniels/slam-datasets/resolve/0aa4102e426c0f12c9dcefb772579199cc30c8e2/eth3d-slam/plant_1.mcap' -o "$bench_dir/inputs/plant.mcap"
curl -fL 'https://huggingface.co/datasets/MOLAorg/greenbot-dataset/resolve/fbf78f264a16a458de72d98a9ab709e8c7e4cfc1/sequences/2022-10-26/2022-10-26_2.mcap' -o "$bench_dir/inputs/green.mcap"
curl -fL 'https://raw.githubusercontent.com/TUM-AVS/RoboRacer-Dynamics/d3745069ffa6704dbf827c14bb61d634589c92f0/DataAcquisition/bags/stanley_0.6/rosbag2_2025_05_16-11_18_23_0.mcap' -o "$bench_dir/inputs/roboracer.mcap"
curl -fL 'https://raw.githubusercontent.com/makerspet/oomwoo-ros2-tools/71a81fd286cc16803e82527f9f0eb29f5194dad1/deploy/pi_runtime/scan_bag/m2_scan_bag_clean_0.mcap' -o "$bench_dir/inputs/oomwoo.mcap"
python3.12 -m venv "$bench_dir/venv"
"$bench_dir/venv/bin/pip" install 'mcap==1.7.0' 'lz4==4.4.5' 'zstandard==0.26.0'
PYTHONPATH="$PWD/src" "$bench_dir/venv/bin/python" bench/prepare.py "$bench_dir/inputs" "$bench_dir/cuts"
docker run --rm --network none --user "$(id -u):$(id -g)" \
    --mount "type=bind,source=$bench_dir/inputs,target=/inputs,readonly" \
    --mount "type=bind,source=$bench_dir/cuts,target=/cuts,readonly" \
    --mount "type=bind,source=$PWD/bench/oracle.py,target=/oracle.py,readonly" \
    ros:jazzy-ros-base@sha256:87607f86c5b50042f4f0c966554e0e0b8ebf31b95834b7fd37855a81995be363 \
    python3 /oracle.py /inputs /cuts > "$bench_dir/results.csv"
diff -u bench/results.csv "$bench_dir/results.csv"
```

## Laser ray queries

The [LaserScan definition](https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/LaserScan.msg) timestamps the first ray. We tested scans 77, 430 and every hundredth scan from 100 to 2000 (zero-based) from the RoboRacer file above. For each ray, ROS 2 Jazzy deserialized the original time increment from the clip and looked up the pose from laser to odom at the header time plus the rounded ray offset. The same native BufferCore and pose comparator scored the complete source and each clip.

| One scan per file | Matching ray poses / 23,782 | TF messages | Total bytes |
| --- | ---: | ---: | ---: |
| Header only | 12,198 | 66 | 256,088 |
| All static + ±25 ms dynamic TF | 14,084 | 77 | 256,788 |
| All static + ±50 ms dynamic TF | 23,782 | 132 | 260,102 |
| `--laser-span` | 23,782 | 87 | 257,467 |

The two padded controls use log time around the selected observation. Ray queries within one scan are correlated. This tests dependency retention on one drive, with no estimate of downstream deskew accuracy. To repeat, reuse the environment and inputs above.

```sh
PYTHONPATH="$PWD/src" "$bench_dir/venv/bin/python" bench/rays.py prepare "$bench_dir/inputs/roboracer.mcap" "$bench_dir/rays"
docker run --rm --network none --user "$(id -u):$(id -g)" \
  --mount "type=bind,source=$bench_dir/inputs/roboracer.mcap,target=/lap.mcap,readonly" \
  --mount "type=bind,source=$bench_dir/rays,target=/clips,readonly" \
  --mount "type=bind,source=$PWD/bench,target=/bench,readonly" \
  ros:jazzy-ros-base@sha256:87607f86c5b50042f4f0c966554e0e0b8ebf31b95834b7fd37855a81995be363 \
  python3 /bench/rays.py verify /lap.mcap /clips
```

## Repeated queries

We selected 100 playhead times spaced 0.5 s apart from 0.5 to 50 s on the same 23.2 MB RoboRacer drive. Each cut gets one nearest scan, with an inclusive 50 ms **selection** tolerance. That tolerance is separate from the padding used by the control.

| Method | Time, median | Peak RSS, median | TF messages | MCAP bytes | Matching ray poses |
| --- | ---: | ---: | ---: | ---: | ---: |
| 100 calls to cut, one Python process | 3.785 s | 25.9 MiB | 396 | 1,171,121 | 108,100 / 108,100 |
| CLI batch with manifest, one TF index | 0.276 s | 28.2 MiB | 396 | 1,171,121 | 108,100 / 108,100 |
| In-memory control with all static TF and ±50 ms dynamic TF | 0.110 s | 37.1 MiB | 599 | 1,183,483 | 108,100 / 108,100 |

[Raw measurements](many.csv) include one fresh process per method per round, startup, reading, indexing and writing the outputs. Three measured rounds used rotating order after an unmeasured warm-up per method, on Linux arm64, Python 3.12, CPUs 12–19, warm caches. Peak memory uses Linux VmHWM. MCAP bytes exclude the batch JSON manifest. The [control script](many.py) keeps **every** scan and TF record in memory and uses binary search. It neither validates the TF tree nor checks coverage. It was the fastest method on this small input. This is a local script comparison, not a speed measurement of the Foxglove CLI.

For every round we checked the selected observations and TF records outside the timer. All single and batch MCAP outputs were byte-identical. ROS 2 Jazzy's native tf2 verified every ray pose on the first measured batch and the padded control. The single-method count follows from byte equality. These are correlated queries on one drive. The speed ratio to the single-call path depends on both the number of cuts and the amount of TF to scan. The batch holds more history and can reject conflicting records that a single small window would discard.

For an independent [header-time test](stamps.py) we picked the center message of each of 100 equal-count groups on RoboRacer and 20 on the Plant IMU. Each query required an exact sensor stamp. We timed the Python calls, including construction of a new Recording for each shared-index trial, file output and sensor indexing. Imports and selection of the query list were excluded. Reports and output bytes matched in all trials. After a warm-up pair, the [three alternating rounds](stamps.csv) gave the following medians.

| Input | Queries | One-shot calls | Shared index |
| --- | ---: | ---: | ---: |
| RoboRacer laser, full scan interval | 100 | 7.254 s | 0.227 s |
| ETH3D Plant IMU, header instant | 20 | 0.295 s | 0.082 s |

Use a new output directory, the same Linux setup as above and available CPU IDs.

```sh
export PYTHONPATH="$PWD/src"
taskset -c 12-19 "$bench_dir/venv/bin/python" bench/many.py "$bench_dir/inputs/roboracer.mcap" "$bench_dir/many"
taskset -c 12-19 "$bench_dir/venv/bin/python" bench/stamps.py roboracer "$bench_dir/inputs/roboracer.mcap"
taskset -c 12-19 "$bench_dir/venv/bin/python" bench/stamps.py plant "$bench_dir/inputs/plant.mcap"
docker run --rm --network none --user "$(id -u):$(id -g)" \
  --mount "type=bind,source=$bench_dir/inputs/roboracer.mcap,target=/lap.mcap,readonly" \
  --mount "type=bind,source=$bench_dir/many,target=/clips,readonly" \
  --mount "type=bind,source=$PWD/bench,target=/bench,readonly" \
  ros:jazzy-ros-base@sha256:87607f86c5b50042f4f0c966554e0e0b8ebf31b95834b7fd37855a81995be363 \
  python3 /bench/rays.py many /lap.mcap /clips
```
