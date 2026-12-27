"""Compare point-time and full-scan dependencies on the pinned RoboRacer bag."""

import argparse
from pathlib import Path


def prepare(source, clips):
    from mcap.reader import make_reader
    from prepare import read_messages, write_padded

    from bagframe import cut

    clips.mkdir(exist_ok=False)
    with source.open("rb") as f:
        reader = make_reader(f, validate_crcs=True)
        times = [m.log_time for _, _, m in reader.iter_messages(topics=["/scan"])]
    indices = [77, 430, *range(100, 2001, 100)]
    data = read_messages(source, ["/tf", "/tf_static", "/scan"])
    for i in indices:
        for ms in (25, 50):
            write_padded(
                clips / f"{i}-pad{ms}.mcap",
                data,
                "/scan",
                times[i],
                times[i] + 1,
                ms * 10**6,
                True,
            )
        for key in ("header", "span"):
            cut(
                source,
                clips / f"{i}-{key}.mcap",
                topics="/scan",
                target="odom",
                at_ns=times[i],
                within_ns=0,
                laser_span=key == "span",
            )

    for method in ("header", "pad25", "pad50", "span"):
        files = list(clips.glob(f"*-{method}.mcap"))
        n = sum(len(read_messages(f, ["/tf", "/tf_static"])) for f in files)
        print(method, n, "TF messages", sum(f.stat().st_size for f in files), "bytes")


def verify(source, clips, many=False):
    import rosbag2_py
    from oracle import load, pose, same_pose
    from rclpy.serialization import deserialize_message
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan

    def scan(path):
        reader = rosbag2_py.SequentialReader()
        reader.open(
            rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
            rosbag2_py.ConverterOptions("", ""),
        )
        reader.set_filter(rosbag2_py.StorageFilter(topics=["/scan"]))
        payload = reader.read_next()[1]
        if reader.has_next():
            raise ValueError("Expected exactly one scan")
        return deserialize_message(payload, LaserScan)

    original, _ = load(source)
    total = 0
    if many:
        counts = {"pad50": 0, "batch": 0}
        if (clips / "1-seed").is_dir():
            counts["seed"] = 0
        files = sorted((clips / "1-batch").glob("*.mcap"))
        required = "batch"
    else:
        counts = {"header": 0, "pad25": 0, "pad50": 0, "span": 0}
        files = sorted(clips.glob("*-span.mcap"))
        required = "span"
    if len(files) != (100 if many else 22):
        raise ValueError("Incomplete set of benchmark clips")
    for path in files:
        buffers = {}
        for k in counts:
            other = (
                clips / f"1-{k}" / path.name
                if many
                else path.with_name(path.name.replace("-span", "-" + k))
            )
            buffers[k] = load(other)[0]
        msg = scan(path)
        t = Time.from_msg(msg.header.stamp).nanoseconds
        for j in range(len(msg.ranges)):
            stamp = Time(nanoseconds=t + round(j * msg.time_increment * 1e9))
            args = "odom", msg.header.frame_id, stamp
            ref = pose(original, *args)
            if ref is None:
                raise ValueError("Unresolvable ray in source")
            total += 1
            for name, buf in buffers.items():
                counts[name] += int(same_pose(ref, pose(buf, *args)))
    print(f"{len(files)} scans, {total} ray timestamps, matching poses {counts}")
    if not total or counts[required] != total:
        raise ValueError("Full-scan dependency mismatch")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["prepare", "verify", "many"])
    parser.add_argument("source", type=Path)
    parser.add_argument("clips", type=Path)
    args = parser.parse_args()
    if args.mode == "prepare":
        prepare(args.source, args.clips)
    else:
        verify(args.source, args.clips, args.mode == "many")
