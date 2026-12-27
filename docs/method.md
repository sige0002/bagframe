# Why a time window loses transforms

The [TF paper, section on transform listening](https://mirrors.osuosl.org/pub/ros/ros_wiki_mirror/attachments/Papers%282f%29TePRA2013_Foote/TePRA2013_Foote.pdf) explains interpolation between samples from unsynchronized publishers. The [Jazzy time cache](https://github.com/ros2/geometry2/blob/jazzy/tf2/src/cache.cpp) accepts an exact time or interpolates between its nearest neighbors. Zero requests the latest value. For a transformed topic Bagframe rejects zero and negative sensor stamps to avoid a clip-dependent lookup.

## Procedure

1. Select observations using log time, frame index, or nearest header time. Collect their `Header.frame_id` and exact integer `stamp`.
2. Scan both TF topics. Track the parent and static status of every child. Keep transforms within the range of requested stamps plus the nearest one on each side for each child. Record order can differ from stamp order. No outside sample further from the range can be a closer interpolation neighbor.
3. Find the path to the target. For a static edge keep one supporting message. For a dynamic edge keep an exact sample or both bracketing samples. On sibling branches also preserve reachable shared ancestors used by [BufferCore](https://github.com/ros2/geometry2/blob/jazzy/tf2/src/buffer_core.cpp) to preserve the numerical composition order.
4. Write the union of whole original TF envelopes with selected sensor records in log-time order. Nothing is extrapolated, restamped or synthesized. Multiple useful samples can share a single envelope. The method does not solve a minimum set-cover problem.

The implementation rejects changing parents, cycles, invalid transforms, conflicting static poses, conflicting duplicate stamps retained for a lookup, disconnections and incomplete brackets. It assumes a stable tree and one coherent time domain per input. A clock reset in a concatenated file can violate those assumptions. [PhysFrame §4.2.3](https://arxiv.org/pdf/2106.11266) describes related classes of frame errors in ROS programs.

Negative dynamic TF stamps fail the TF scan even on unrelated branches. They can cross the signed time boundary in the [Jazzy Python bindings](https://github.com/ros2/geometry2/blob/jazzy/tf2_py/src/tf2_py.cpp#L287-L295), changing interpolation neighbors. A dynamic sample at zero can support a later, positive lookup.

## Input and cost

Use a trusted, closed, chunk-indexed MCAP with the `ros2` profile, summary channels, statistics and plain CDR v1. Observations requiring TF or header constraints must start with `std_msgs/Header header` in a ROS 2 message schema. The two TF topics must contain `tf2_msgs/msg/TFMessage`. No schema code is generated. The default path reads only the sensor header. With `--laser-span` the [standard LaserScan layout](https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/LaserScan.msg) also provides the range count N and time_increment. The first ray has the header stamp. The last has offset (N − 1) × time_increment, rounded outward to an integer nanosecond. The tool keeps both endpoint brackets and every interior transform on the required path. A fixed `--span` requests the same closed interval with a user-supplied duration. This preserves lookup data for downstream processing. The sensor payload stays unchanged.

A transformed topic requires one complete TF scan. A static transform might be recorded anywhere. MCAP chunks often interleave video and transforms, so the scan can decompress large amounts of data. Memory scales with selected observations, TF samples inside their stamp span, frame count and the MCAP reader's working set. The output is staged beside the destination and installed via a hard link without replacing an existing file.

## Related tools

- [MCAP filter](https://github.com/foxglove/mcap/blob/4b0a12b0e/rust/cli/src/rewrite/single.rs#L109-L168) has an indexed reverse search for the latest message per channel. Use it for ordinary time cropping and simple latched data.
- [bagwiz trim](https://github.com/tier4/bagwiz/blob/main/docs/commands/trim.md) supports header and receive-time windows. [PhysicalFleet](https://physicalfleet.io/ros-tools/rosbag-editor) includes earlier latched topics. The published benchmark exercises the official CLI and the specified padding strategies.
- [rosbag2 #2333](https://github.com/ros2/rosbag2/issues/2333) discusses the cost of recovering prior state during seeks. [Recording-time repetition](https://github.com/ros2/rosbag2#repeating-transient-local-messages-on-split-and-snapshot) is useful when you control collection.

Only the offline reproduction test quantifies this project's behavior. These references do not establish how often users encounter a broken lookup.

## Repeated queries

For a batch or a Python `Recording`, the first request for TF builds one index of all TF envelopes that support the frame tree, independent of the selected range. This requires memory proportional to the whole TF history. The ordinary one-shot path can discard more distant samples while reading. Both paths reject different poses for the same dynamic edge at the same stamp if that stamp is needed as an exact sample, bracket or interior point. A conflict beyond a closer bracket has no effect.

Log-time selections use the MCAP chunk index. Header-time selections can be out of order. A `--stamp-ns` query skips nonpositive stamps, including zero-stamped startup records. The first such query on a topic records the earliest log time at each distinct positive header timestamp, then sorts by header time. Only the neighboring timestamps around the requested value are candidates. The reader retrieves their chosen log records in order, resolving ties exactly as in a full search. The index stores timestamps and log times only. It can still be large. It lives in memory for the lifetime of one `Recording`.

Use immutable, closed files. File identity, size and change timestamps are checked on reuse to catch common cases of stale data. This is not a content hash. A CLI batch stages all queries beside the requested directory before creating it. It links the manifest last. A storage or OS failure during linking can leave an incomplete output directory without that manifest.

## Choosing a group

An investigation can start with an exact motor command even when that message has no ROS header. For example, the observed time of `/commands/motor/speed` comes from the MCAP log. This is a different measurement from the time at which a camera was exposed or a policy received a frame. The [MCAP specification](https://mcap.dev/spec#message-op0x05) defines separate log and publish fields and permits copying the log value when publish time is unavailable. [UMI §III-B](https://arxiv.org/html/2402.10329v2) explains why real observation and execution latencies need measurement. Bagframe performs no latency calibration.

1. `--anchor TOPIC --frame N` fixes the original Nth message in log order (zero-based). Its log time T becomes the request. For repeated queries, the first lookup indexes just the anchor log times and preserves the ordinal within a tie. Alternatively, supply T with `--at` or `--at-ns`.
2. `--past --within A` selects observations logged in [T − A, T]. This limits the log clock only. An anchor stays separate. `--keep` and `--keep-type` add data without TF. A standard JointState often has an empty frame ID. A plain Float64 command has no header at all. Either is eligible for log-only selection. Type selection expands all matching declared topics except the anchor and TF. Even a declared empty channel can cause a miss. Use `--keep` for a subset.
3. With `--sync-within S` or `--max-stamp-age H`, every observation topic needs a declared leading Header. Nonpositive stamps are ineligible. With H, each stamp must lie in [T − H, T]. This comparison assumes the header clocks share the recorder's time domain. With S alone, the observation clocks must be comparable to each other. A Header field does not prove synchronization.
4. Without S, choose the latest eligible log record on each topic. With S, maximize the **oldest header stamp** among groups spanning at most S. For that oldest stamp, minimize the span. In this shortest interval, take each topic's newest available stamp. Equal stamps prefer earlier log time and then reader order. Different queries can reuse the same records.
5. Resolve TF for `-t` observations only, using their original header times and spans. If TF is missing, the cut fails. There is no fallback to a different group. A TF envelope may be logged after T. Supporting TF never participates in data selection.

The search descends through distinct candidate stamps. At each possible lower endpoint L it knows each topic's smallest stamp at least L. If a topic has no such stamp or that stamp exceeds L + S, no complete group with that lower endpoint can fit. The first feasible L therefore maximizes the oldest stamp. The largest of these smallest stamps is the least possible upper endpoint U. A final pass takes the newest stamp in [L, U] per topic. Moving every sample past L would contradict the maximality of L, so both endpoints stay fixed. With N candidates on K topics, the work is O(N log N + NK). During a joint search the payloads within the bounded log window are held in memory. Very wide windows and raw camera streams can be expensive.

The MCAP reader sorts by log time. File order can differ, especially across chunks. A clock reset can mix different runs in the same log window. At equal log times, the clip preserves reader order among the selected observations and anchor. All observations logged exactly at T are eligible, even if they follow the command in that order. This tie gives no evidence of availability before the command.

ROS [message_filters](https://github.com/ros2/message_filters/blob/jazzy/src/message_filters/__init__.py) approximate synchronization consumes queued messages when issuing a callback. [Mcapture](https://github.com/Ry0/mcapture) also offers latest-time sampling for dictionaries. Both can be good fits for a sampling pipeline. Here the output is an original command, observations selected at that query, and optional TF context in a reusable MCAP. See the [comparison and failure cases](../bench/snapshots.md).

## Snapshot evidence

`--json` and `--out-dir` report the following fields for a time query.

| Field | Meaning |
| --- | --- |
| `matches[].anchor_frame` | Zero-based ordinal of the command on its own topic. Null for observations. |
| `requested_ns`, `clock`, `delta_ns` in each match | Signed difference of the chosen selection clock minus the requested time. Zero for the anchor. |
| `log_ns`, `publish_ns`, `stamp_ns`, `frame_id` | Original clocks and frame name. The last two are null without a declared leading ROS Header. |
| `source_channel_id`, `sequence`, `schema`, `payload_sha256` | Source channel ID, original message sequence and schema name, and SHA-256 of the full CDR payload. Channel IDs in the new MCAP can differ. |
| `tf_until_ns` | End of required TF coverage. Null for an anchor or a topic selected without TF. |
| `selection` | Mode and limits, spans of the chosen observations, T minus their oldest positive stamp for log queries, and the number of supporting TF messages logged after T. Header metrics are null without a complete set of positive stamps. |
| `selection.same_log_as_anchor` | Observation topics logged at exactly the command time, where availability is ambiguous. |
| `selection.headers_after_query` | Observation topics with a Header later than the requested log time. Check the clocks or apply `--max-stamp-age` when comparable. |

Time values are integer nanoseconds. Read JSON in a tool that preserves large integers. The manifest does not hash the whole source file. Keep an immutable original and identify its version separately when reproducibility matters.

### Offline preview

`--preview --out-dir DIR` adds a local HTML page and camera files. It uses only selected clips, with no JavaScript or external resources. The MCAP remains authoritative. The preview supports these standard ROS layouts.

- [CompressedImage](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/CompressedImage.msg) payloads with JPEG or PNG signatures are extracted byte for byte. There is no codec validation or compressed-depth decoding.
- [Image](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/Image.msg) with mono8, rgb8, bgr8, rgba8 or bgra8 is written as lossless PNG. Row padding is removed and BGR ordering is converted to RGB. Depth and Bayer images remain in the MCAP.
- [JointState](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/JointState.msg) displays up to 1,024 named joints with position, velocity and effort. A JointState anchor can be compared to another JointState with the same unique names and complete positions. These are raw values at separate times. Units, wraparound and actuator delay are not inferred.
- Float32, Float64 and Int32 scalars and flat MultiArray variants with no layout dimensions, zero offset and up to 1,024 values are shown numerically. Unsupported records retain their timestamps and original MCAP payloads.

Review outputs for sensitive information before sharing. Time limits constrain which messages are copied. A single payload can itself contain history or other data.
