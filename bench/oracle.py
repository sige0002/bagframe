"""Score benchmark cuts offline with ROS 2 Jazzy's native tf2 BufferCore."""

import argparse
import csv
import json
import sys
from math import isclose
from pathlib import Path

import rosbag2_py
import tf2_py
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from tf2_msgs.msg import TFMessage

TF_TOPICS = ("/tf", "/tf_static")
METHODS = ("filter", "last", "padded", "padded1s", "static50", "static100", "bagframe")
CACHE_SECONDS = 86_400


def load(path, sensor_topic=None):
    """Load all TF into a single offline buffer, with an optional sensor index."""
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    type_names = {item.name: item.type for item in reader.get_all_topics_and_types()}
    selected = set(TF_TOPICS).intersection(type_names)
    buffer = tf2_py.BufferCore(Duration(seconds=CACHE_SECONDS))
    sensors = []
    if sensor_topic:
        selected.add(sensor_topic)
        sensor_type = get_message(type_names[sensor_topic])
    if not selected:
        return buffer, sensors

    reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(selected)))
    minimum_stamp, maximum_stamp = None, None
    while reader.has_next():
        topic, data, time = reader.read_next()[:3]
        if topic == sensor_topic:
            header = deserialize_message(data, sensor_type).header
            stamp = Time.from_msg(header.stamp)
            if not header.frame_id or stamp.nanoseconds == 0:
                raise ValueError(f"{path} has an empty sensor frame or a zero stamp")
            sensors.append((time, stamp, header.frame_id))
            continue
        for transform in deserialize_message(data, TFMessage).transforms:
            if topic == "/tf_static":
                buffer.set_transform_static(transform, "benchmark")
            else:
                buffer.set_transform(transform, "benchmark")
                stamp = Time.from_msg(transform.header.stamp).nanoseconds
                minimum_stamp = stamp if minimum_stamp is None else min(minimum_stamp, stamp)
                maximum_stamp = stamp if maximum_stamp is None else max(maximum_stamp, stamp)
    if (
        minimum_stamp is not None
        and maximum_stamp - minimum_stamp >= CACHE_SECONDS * 1_000_000_000
    ):
        raise ValueError(f"TF stamp span exceeds the offline cache in {path}")
    return buffer, sensors


def pose(buffer, target, frame, stamp):
    try:
        transform = buffer.lookup_transform_core(target, frame, stamp).transform
    except tf2_py.TransformException:
        return None
    t, q = transform.translation, transform.rotation
    return (t.x, t.y, t.z), (q.x, q.y, q.z, q.w)


def same_pose(reference, actual):
    if actual is None:
        return False
    reference_t, reference_q = reference
    actual_t, actual_q = actual
    sign = -1 if sum(a * b for a, b in zip(reference_q, actual_q)) < 0 else 1
    comparison = zip(reference_t + reference_q, actual_t + tuple(sign * q for q in actual_q))
    return all(isclose(a, b, rel_tol=1e-9, abs_tol=1e-9) for a, b in comparison)


def score(inputs, cuts, stream):
    windows = json.loads((cuts / "windows.json").read_text())
    sources = {}
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(
        [
            "sample",
            "anchor",
            "width_ms",
            "start_ns",
            "queries",
            "source_ok",
            *[
                f"{method}_{metric}"
                for method in METHODS
                for metric in ("match", "wrong", "extra", "tf", "outside_tf", "bytes")
            ],
        ]
    )
    for window in windows:
        sample, topic, target = (window[key] for key in ("sample", "topic", "target"))
        if sample not in sources:
            sources[sample] = load(inputs / f"{sample}.mcap", topic)
        source, sensors = sources[sample]
        queries = [
            (stamp, frame)
            for arrival, stamp, frame in sensors
            if window["start_ns"] <= arrival < window["end_ns"]
        ]
        if len(queries) != window["sensors"]:
            raise ValueError(f"ROS and MCAP readers disagreed on sensor count for {window}")
        reference = [pose(source, target, frame, stamp) for stamp, frame in queries]
        row = [
            sample,
            window["anchor"],
            window["width_ms"],
            window["start_ns"],
            len(queries),
            sum(p is not None for p in reference),
        ]
        for method in METHODS:
            cut = window["cuts"][method]
            buffer, _ = load(cuts / cut["path"])
            observed = [pose(buffer, target, frame, stamp) for stamp, frame in queries]
            pairs = [
                (expected, actual)
                for expected, actual in zip(reference, observed)
                if actual is not None
            ]
            match = sum(
                expected is not None and same_pose(expected, actual)
                for expected, actual in pairs
            )
            extra = sum(expected is None for expected, actual in pairs)
            wrong = len(pairs) - match - extra
            row.extend((match, wrong, extra, cut["tf"], cut["outside_tf"], cut["bytes"]))
        writer.writerow(row)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", type=Path)
    parser.add_argument("cuts", type=Path)
    args = parser.parse_args()
    score(args.inputs, args.cuts, sys.stdout)
