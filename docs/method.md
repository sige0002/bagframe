# Why a time window loses transforms

The [TF paper, section on transform listening](https://mirrors.osuosl.org/pub/ros/ros_wiki_mirror/attachments/Papers%282f%29TePRA2013_Foote/TePRA2013_Foote.pdf) explains interpolation between samples from unsynchronized publishers. The [Jazzy time cache](https://github.com/ros2/geometry2/blob/jazzy/tf2/src/cache.cpp) accepts an exact time or interpolates between its nearest neighbors. Zero requests the latest value. Bagframe rejects zero and negative sensor stamps to avoid a clip-dependent lookup.

## Procedure

1. Select observations using log time, frame index, or nearest header time. Collect their `Header.frame_id` and exact integer `stamp`.
2. Scan both TF topics. Track the parent and static status of every child. Keep transforms within the range of requested stamps plus the nearest one on each side for each child. Record order can differ from stamp order. No outside sample further from the range can be a closer interpolation neighbor.
3. Find the path to the target. For a static edge keep one supporting message. For a dynamic edge keep an exact sample or both bracketing samples. On sibling branches also preserve reachable shared ancestors used by [BufferCore](https://github.com/ros2/geometry2/blob/jazzy/tf2/src/buffer_core.cpp) to preserve the numerical composition order.
4. Write the union of whole original TF envelopes with selected sensor records in log-time order. Nothing is extrapolated, restamped or synthesized. Multiple useful samples can share a single envelope. The method does not solve a minimum set-cover problem.

The implementation rejects changing parents, cycles, invalid transforms, conflicting static poses, conflicting duplicate stamps retained for a lookup, disconnections and incomplete brackets. It assumes a stable tree and one coherent time domain per input. A clock reset in a concatenated file can violate those assumptions. [PhysFrame §4.2.3](https://arxiv.org/pdf/2106.11266) describes related classes of frame errors in ROS programs.

## Input and cost

Use a trusted, closed, chunk-indexed MCAP with the `ros2` profile, summary channels, statistics and plain CDR v1. Observations must start with `std_msgs/Header header` in a ROS 2 message schema. The two TF topics must contain `tf2_msgs/msg/TFMessage`. No schema code is generated. The default path reads only the sensor header. With `--laser-span` the [standard LaserScan layout](https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/LaserScan.msg) also provides the range count N and time_increment. The first ray has the header stamp. The last has offset (N − 1) × time_increment, rounded outward to an integer nanosecond. The tool keeps both endpoint brackets and every interior transform on the required path. A fixed `--span` requests the same closed interval with a user-supplied duration. This preserves lookup data for downstream processing. The sensor payload stays unchanged.

One complete TF scan is necessary for this implementation. A static transform might be recorded anywhere. MCAP chunks often interleave video and transforms, so the scan can decompress large amounts of data. Memory scales with selected observations, TF samples inside their stamp span, frame count and the MCAP reader's working set. The output is staged beside the destination and installed via a hard link without replacing an existing file.

## Related tools

- [MCAP filter](https://github.com/foxglove/mcap/blob/4b0a12b0e/rust/cli/src/rewrite/single.rs#L109-L168) has an indexed reverse search for the latest message per channel. Use it for ordinary time cropping and simple latched data.
- [bagwiz trim](https://github.com/tier4/bagwiz/blob/main/docs/commands/trim.md) supports header and receive-time windows. [PhysicalFleet](https://physicalfleet.io/ros-tools/rosbag-editor) includes earlier latched topics. The published benchmark exercises the official CLI and the specified padding strategies.
- [rosbag2 #2333](https://github.com/ros2/rosbag2/issues/2333) discusses the cost of recovering prior state during seeks. [Recording-time repetition](https://github.com/ros2/rosbag2#repeating-transient-local-messages-on-split-and-snapshot) is useful when you control collection.

Only the offline reproduction test quantifies this project's behavior. These references do not establish how often users encounter a broken lookup.

## Repeated queries

For a batch or a Python `Recording`, the tool retains one index of all TF envelopes that support the frame tree, independent of the selected range. This requires memory proportional to the whole TF history and rejects conflicting duplicate transforms even outside the requested windows. The ordinary one-shot path can discard more distant samples while reading.

Log-time selections use the MCAP chunk index. Header-time selections can be out of order. The first such query on a topic records the earliest log time at each distinct header timestamp, then sorts by header time. Only the neighboring timestamps around the requested value are candidates. The reader retrieves their chosen log records in order, resolving ties exactly as in a full search. The index stores timestamps and log times only. It can still be large. It lives in memory for the lifetime of one `Recording`.

Use immutable, closed files. File identity, size and change timestamps are checked on reuse to catch common cases of stale data. This is not a content hash. A CLI batch stages all queries beside the requested directory before creating it. It links the manifest last. A storage or OS failure during linking can leave an incomplete output directory without that manifest.
