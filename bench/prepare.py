"""Build benchmark cuts and check their MCAP records against the originals."""

import argparse
import json
import re
import subprocess
from collections import Counter
from hashlib import file_digest
from pathlib import Path

from mcap.reader import make_reader
from mcap.writer import Writer

SAMPLES = {
    "plant": (
        "/sensor/imu_01",
        "root",
        "9c6bef9887566acb09b9c108d5ad42a1e8fb1cf5e0911bfbbe1503c00d7c71fc",
    ),
    "green": (
        "/ouster/imu",
        "base_link",
        "b9344d247b50f164809cc192083f43fa8f7359f55bf62c15901b70b9589bf0fa",
    ),
    "roboracer": (
        "/scan",
        "odom",
        "506e1bf0b7253549d14ae6228508090290e5807390a3090dc6d452c609b2de1f",
    ),
    "oomwoo": (
        "/scan",
        "odom",
        "ccf2af5fa9e2c633c115b19a023b348d6a9a8584c6b4df6464d928899b59158a",
    ),
}
TF_TOPICS = ("/tf", "/tf_static")
WIDTHS_MS = (1, 100)
ANCHORS = 10
PADDING_NS = {
    "padded": 100_000_000,
    "padded1s": 1_000_000_000,
    "static50": 50_000_000,
    "static100": 100_000_000,
}


def read_messages(path, topics=None):
    with path.open("rb") as stream:
        return list(make_reader(stream).iter_messages(topics=topics))


def record_key(record):
    _, channel, message = record
    return (
        channel.topic,
        message.log_time,
        message.publish_time,
        message.sequence,
        message.data,
    )


def write_padded(path, original, topic, start, end, pad_ns, all_static):
    """Keep sensors in the window, padded TF, and earlier static channel seeds."""
    static_seeds = {}
    selected = []
    for schema, channel, message in original:
        row = (schema, channel, message)
        time = message.log_time
        if channel.topic == topic:
            if start <= time < end:
                selected.append(row)
        elif (
            all_static and channel.topic == "/tf_static"
        ) or start - pad_ns <= time < end + pad_ns:
            selected.append(row)
        elif channel.topic == "/tf_static" and time < start - pad_ns:
            static_seeds[channel.id] = row

    schemas, channels = {}, {}
    with path.open("wb") as stream:
        writer = Writer(stream)
        writer.start(profile="ros2")
        records = sorted([*static_seeds.values(), *selected], key=lambda row: row[2].log_time)
        for schema, channel, message in records:
            if schema.id not in schemas:
                schemas[schema.id] = writer.register_schema(
                    schema.name, schema.encoding, schema.data
                )
            if channel.id not in channels:
                channels[channel.id] = writer.register_channel(
                    channel.topic,
                    channel.message_encoding,
                    schemas[schema.id],
                    channel.metadata,
                )
            writer.add_message(
                channels[channel.id],
                message.log_time,
                message.data,
                message.publish_time,
                message.sequence,
            )
        writer.finish()


def check_cut(path, topic, expected_sensor, expected_tf, start, end):
    rows = read_messages(path)
    sensors = Counter(record_key(row) for row in rows if row[1].topic == topic)
    transforms = [row for row in rows if row[1].topic in TF_TOPICS]
    if sum(sensors.values()) + len(transforms) != len(rows):
        raise ValueError(f"{path} contains an unexpected topic")
    if sensors != expected_sensor:
        raise ValueError(f"{path} changed the sensor message set")
    if Counter(map(record_key, transforms)) - expected_tf:
        raise ValueError(f"{path} added or changed TF records")
    return {
        "path": str(path.name),
        "tf": len(transforms),
        "outside_tf": sum(not start <= row[2].log_time < end for row in transforms),
        "bytes": path.stat().st_size,
    }


def prepare(inputs, output, mcap, cut):
    version = subprocess.check_output([mcap, "--version"], text=True).split()
    if version[:2] != ["mcap", "0.4.0"]:
        raise ValueError("The comparison requires Foxglove MCAP CLI 0.4.0.")

    output.mkdir()
    windows = []
    for sample, (topic, target, expected_hash) in SAMPLES.items():
        source = inputs / f"{sample}.mcap"
        with source.open("rb") as stream:
            if file_digest(stream, "sha256").hexdigest() != expected_hash:
                raise ValueError(f"{source} did not match the pinned SHA-256")
        rows = read_messages(source, [topic, *TF_TOPICS])
        sensors = [row for row in rows if row[1].topic == topic]
        expected_tf = Counter(record_key(row) for row in rows if row[1].topic in TF_TOPICS)
        for anchor in range(ANCHORS):
            start = sensors[(2 * anchor + 1) * len(sensors) // (2 * ANCHORS)][2].log_time
            for width_ms in WIDTHS_MS:
                end = start + width_ms * 1_000_000
                expected = Counter(
                    record_key(row) for row in sensors if start <= row[2].log_time < end
                )
                prefix = f"{sample}-{anchor + 1:02d}-{width_ms}ms"
                paths = {
                    method: output / f"{prefix}-{method}.mcap"
                    for method in ("filter", "last", *PADDING_NS, "bagframe")
                }
                cli = [
                    mcap,
                    "filter",
                    str(source),
                    "-S",
                    str(start),
                    "-E",
                    str(end),
                    "-y",
                    rf"^{re.escape(topic)}$",
                    "-y",
                    r"^/tf(_static)?$",
                ]
                subprocess.run([*cli, "-o", str(paths["filter"])], check=True)
                subprocess.run(
                    [*cli, "-l", r"^/tf(_static)?$", "-o", str(paths["last"])], check=True
                )
                for method, pad_ns in PADDING_NS.items():
                    write_padded(
                        paths[method],
                        rows,
                        topic,
                        start,
                        end,
                        pad_ns,
                        method.startswith("static"),
                    )
                cut(
                    source,
                    paths["bagframe"],
                    topics=[topic],
                    target=target,
                    start_ns=start,
                    end_ns=end,
                )
                windows.append(
                    {
                        "sample": sample,
                        "topic": topic,
                        "target": target,
                        "anchor": anchor + 1,
                        "width_ms": width_ms,
                        "start_ns": start,
                        "end_ns": end,
                        "sensors": sum(expected.values()),
                        "cuts": {
                            method: check_cut(path, topic, expected, expected_tf, start, end)
                            for method, path in paths.items()
                        },
                    }
                )
    (output / "windows.json").write_text(json.dumps(windows, indent=2) + "\n")


if __name__ == "__main__":
    from bagframe import cut

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", type=Path, help="Directory containing the pinned MCAP inputs")
    parser.add_argument("output", type=Path, help="New directory for generated cuts")
    parser.add_argument("--mcap", default="mcap", help="Path to Foxglove MCAP CLI 0.4.0")
    args = parser.parse_args()
    prepare(args.inputs, args.output, args.mcap, cut)
