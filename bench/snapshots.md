# Command-time snapshots on two robots

## Four cameras and a joint stream

We used four public [DualArxR5a T-shirt folding recordings](https://huggingface.co/datasets/io-intelligence/FoldingTShirt_DualArxR5a_Samples/tree/8b69c5b0fea2f6d923380416244dd47709ff3430). Each query fixes one original `io_teleop/joint_cmd` message, including its payload and log time T. Find one message from each of the four camera topics and `io_teleop/joint_states`. Every selected message must be **logged in [T − 100 ms, T]** and the five ROS header stamps must fit in a **40 ms span**. The command is separate. We chose these limits after looking at the smallest file and repeated the test on three more files and at two other spans.

**Source availability.** The anonymous download of the pinned DualArxR5a source returned HTTP 401 at the latest recheck. The [two bundled snapshots](../docs/dual/) remain available. The [separate timestamp benchmark](video.md) uses different public sources.

### Try one real command

Download just the pilot file (145 MB). Run the second command without `--out-dir` and `--preview` for a dry run.

```sh
base=https://huggingface.co/datasets/io-intelligence/FoldingTShirt_DualArxR5a_Samples/resolve/8b69c5b0fea2f6d923380416244dd47709ff3430/data
curl -fL "$base/livingroom_T-shirt_folding_DualArxR5a_251110_173213_0.mcap" -o dual.mcap
bagframe dual.mcap --anchor io_teleop/joint_cmd --frame 2100 \
  --keep-type sensor_msgs/CompressedImage --keep io_teleop/joint_states \
  --past --within 100ms --sync-within 40ms --preview --out-dir command
```

Open `command/index.html`. Removing `--sync-within 40ms` and changing the output directory gives the independent latest sample on each topic. Both clips have the same command at log time 1762767154552472795 ns and the same four images. The joint header moves **29,999,733 ns earlier**, from 1762767154483042955 to 1762767154453043222 ns. The group span falls from 54,043,019 ns to 32,000,000 ns. Neither cut estimates the input actually seen by a controller.

### Results

All 27,292 command log times were queried. Three extra recordings are the first, 50th and last in the sorted list of 100 filenames at the pinned revision. Camera rates measured from recorded counts vary between about 15 and 30 Hz. Neighboring commands can use the very same records.

| Episode | Commands | Latest | Lagging reference | ROS Jazzy | Exhaustive | Bagframe | Bagframe + 100 ms header age |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 251110_173213 (pilot) | 6,076 | 1,329 | 5,876 | 6,062 | 6,062 | 6,062 | 534 |
| 251107_094727 | 7,243 | 995 | 6,886 | 7,226 | 7,226 | 7,226 | 0 |
| 251110_114131 | 6,458 | 1,042 | 6,238 | 6,238 | 6,238 | 6,238 | 4,712 |
| 260130_095315 | 7,515 | 7,487 | 7,511 | 7,511 | 7,511 | 7,511 | 0 |
| **Total** | **27,292** | **10,853** | **26,511** | **27,037** | **27,037** | **27,037** | **5,246** |

**Clock check.** For the accepted Bagframe groups in table order, median T minus the oldest header was 127.204, 732.683, 83.550 and 2,809.787 ms. On two recordings, even a 100 ms log bound and small header spread leave large differences between the two clocks. The extra column applies `--max-stamp-age 100ms`, treating both clocks as comparable for a sensitivity check. Confirm clock synchronization and the meaning of each stamp before interpreting such a number as a physical age. The files alone cannot establish transport delay, policy input time, faults or task success.

### Methods and limits

- **Latest** takes the last log record per topic at or before T. We checked that implementation against [Foxglove MCAP CLI 0.4.0](https://github.com/foxglove/mcap/blob/4b0a12b0e419468a1d0eff24a78bd1ec2fc0aad0/rust/cli/src/rewrite/single.rs#L109-L168) on the 100 midpoint percentiles of the commands in each recording. We use an empty interval starting at T+1 ns and `-l` for the five channels. All 400 selections matched.
- **Lagging reference** finds the smallest of the latest available header times. It picks each stream's closest header to that time within the log window. This is a short script, without interpolation.
- **ROS Jazzy** feeds each observed header in recorder order to the [Python ApproximateTimeSynchronizer](https://github.com/ros2/message_filters/blob/jazzy/src/message_filters/__init__.py). It uses a queue of 100 per topic and one nanosecond of extra slop for its strict comparison. We hold the last emitted group and recheck age and span at each command. This exercises the native matching code on the original timestamps, using message IDs for payloads. It does not simulate scheduling or networking.
- **Exhaustive** checks all combinations of records within the log window. We compare the exact timestamps, topic, payload SHA-256, sequence and publish times to Bagframe, including rejection when there is no feasible tuple. We also verify the header-age gate at every query. We reread the clips for feasible queries among the same 400 sampled command indices (398 files at 40 ms). The remaining checks use the Python dry run.
- **Bagframe** selects the freshest feasible group by [oldest header time](../docs/method.md#choosing-a-group). In the 40 ms test it used 8,468 distinct observation tuples for 27,037 hits. ROS emitted 5,230 distinct tuples used in valid hits. The lagging-reference method used 13,346. This measures reuse, with no implication that more distinct pictures improve a policy.

**Why choose the newest sample inside the interval?** The four cameras can fix both ends of the group while several joint samples fit between them. At 40 ms, taking each topic's newest header instead of its earliest within the same optimal interval gave a newer joint sample in 26,943 of 27,037 groups. Across all 27,037 groups, the median gain was 19.994 ms by header and 19.955 ms by log. No camera choices changed. The benchmark prints this comparison to standard error.

| Allowed header span | Latest | Lagging reference | ROS at matching slop | Exhaustive and Bagframe | Bagframe + 100 ms header age |
| --- | ---: | ---: | ---: | ---: | ---: |
| 20 ms | 38 | 2,923 | 7,508 | 7,508 | 0 |
| 40 ms | 10,853 | 26,511 | 27,037 | 27,037 | 5,246 |
| 60 ms | 23,032 | 26,951 | 25,261 | 27,279 | 6,989 |

At 20 ms only the final recording contributed hits. Relaxing the span changes which messages a streaming synchronizer consumes. The 40 ms ROS configuration already meets the 60 ms criterion on at least 27,037 commands. A user can tune their own callback policy. Bagframe supports random-access queries with record reuse, independent per-command bounds and inspectable outputs. An exhaustive script suffices for these small windows.

[Detailed measurements](snapshots.csv) report first-failing checks, counts of distinct log-time tuples and conditional percentiles of T minus the oldest header. The `absent` column includes queries where a method did not produce a group. For these particular recordings the observed header stamps never exceed their log times. The extra header-age column checks whether the chosen group additionally fits a 100 ms header window.

### Reproduce

Use a checkout with Python 3.12, [MCAP CLI 0.4.0](https://github.com/foxglove/mcap/releases/tag/releases%2Fmcap-cli%2Fv0.4.0) and Docker. The benchmark checks source SHA-256 values and uses a pinned ROS 2 Jazzy image. For the offline methods only, omit `--ros` and `--mcap mcap`. Data, clips and traces are kept outside the repository.

```sh
python3.12 -m venv .venv
.venv/bin/python -m pip install -e . mcap==1.7.0
d="$(mktemp -d)"
base=https://huggingface.co/datasets/io-intelligence/FoldingTShirt_DualArxR5a_Samples/resolve/8b69c5b0fea2f6d923380416244dd47709ff3430/data
for id in 251110_173213 251107_094727 251110_114131 260130_095315; do
  curl -fL "$base/livingroom_T-shirt_folding_DualArxR5a_${id}_0.mcap" -o "$d/$id.mcap"
done
for ms in 20 40 60; do
  .venv/bin/python bench/snapshots.py "$d" --span-ms "$ms" --mcap mcap --ros > "$d/$ms.csv"
done
awk 'FNR == 1 && NR != 1 { next } { print }' "$d/20.csv" "$d/40.csv" "$d/60.csv" > "$d/results.csv"
diff -u bench/snapshots.csv "$d/results.csv"
```

## Command snapshots with TF

We also selected 100 motor commands at the midpoint percentiles in the [TUM RoboRacer drive](https://github.com/TUM-AVS/RoboRacer-Dynamics/tree/d3745069ffa6704dbf827c14bb61d634589c92f0/DataAcquisition/bags/stanley_0.6). All three tools retained identical data for each command, the latest `/scan`, `/odom` and `/drive`. The log bound was 100 ms with no header span constraint. We loaded each complete clip with the [native Jazzy TF oracle](README.md#laser-ray-queries) and compared the transform to odom at each ray time with the full recording.

| Method | Poses matching source | TF messages | MCAP bytes |
| --- | ---: | ---: | ---: |
| MCAP CLI 0.4.0 last per channel for data and both TF topics | 0 / 108,100 | 200 | 2,138,362 |
| Python latest data + all static TF + dynamic TF ±50 ms around the selected scan | 108,100 / 108,100 | 601 | 2,170,269 |
| Bagframe with `--past --laser-span` | 108,100 / 108,100 | 394 | 2,156,218 |

The single latest dynamic TF cannot supply the interpolation brackets for these rays. On this drive the hand-tuned padding works just as well and the total size difference is under 1%. **95 of the 100 Bagframe clips include supporting TF logged after the command**. That is offline geometry context. None of the four selected data records is logged later than the command. The ray queries in a scan are strongly correlated.

```sh
curl -fL 'https://raw.githubusercontent.com/TUM-AVS/RoboRacer-Dynamics/d3745069ffa6704dbf827c14bb61d634589c92f0/DataAcquisition/bags/stanley_0.6/rosbag2_2025_05_16-11_18_23_0.mcap' -o "$d/lap.mcap"
.venv/bin/python bench/commands.py "$d/lap.mcap" "$d/commands"
docker run --rm --network none --user "$(id -u):$(id -g)" \
  --mount "type=bind,source=$d/lap.mcap,target=/lap.mcap,readonly" \
  --mount "type=bind,source=$d/commands,target=/clips,readonly" \
  --mount "type=bind,source=$PWD/bench,target=/bench,readonly" \
  ros:jazzy-ros-base@sha256:87607f86c5b50042f4f0c966554e0e0b8ebf31b95834b7fd37855a81995be363 \
  python3 /bench/rays.py many /lap.mcap /clips
```

The tests used Linux arm64, Python 3.12.12, `mcap` 1.7.0, `lz4` 4.4.5 and `zstandard` 0.26.0. Container sizes can vary by writer and compression version.
