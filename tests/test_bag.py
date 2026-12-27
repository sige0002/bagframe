"""Use an independent ROS 2 serializer for the input and read back the output."""

import json

import pytest
from mcap.reader import make_reader
from mcap_ros2.writer import Writer

from bagframe import cut, describe
from bagframe.cli import main, seconds

HEADER = """
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
"""
TF_MSG = (
    """geometry_msgs/TransformStamped[] transforms
================================================================================
MSG: geometry_msgs/TransformStamped
std_msgs/Header header
string child_frame_id
geometry_msgs/Transform transform
================================================================================
MSG: geometry_msgs/Transform
geometry_msgs/Vector3 translation
geometry_msgs/Quaternion rotation
================================================================================
MSG: geometry_msgs/Vector3
float64 x
float64 y
float64 z
================================================================================
MSG: geometry_msgs/Quaternion
float64 x
float64 y
float64 z
float64 w
"""
    + HEADER
)
SENSOR_MSG = "# demo\nuint8 OK=1\nstd_msgs/Header header\nuint8 value\n" + HEADER


def h(frame, t):
    return {"stamp": {"sec": 0, "nanosec": t}, "frame_id": frame}


def tf(parent, child, t, x=1.0):
    return {
        "header": h(parent, t),
        "child_frame_id": child,
        "transform": {
            "translation": {"x": x, "y": 0.0, "z": 0.0},
            "rotation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        },
    }


@pytest.fixture
def bag(tmp_path):
    f = tmp_path / "input.mcap"
    with Writer(str(f), chunk_size=512) as w:
        link = w.register_msgdef("tf2_msgs/msg/TFMessage", TF_MSG)
        observation = w.register_msgdef("demo_msgs/msg/Reading", SENSOR_MSG)
        other = w.register_msgdef("std_msgs/msg/String", "string data")
        events = [
            (1, "/tf_static", [tf("/base", "/cam", 0), tf("base", "depth", 0)]),
            (2, "/tf_static", [tf("chassis", "gripper", 0)]),
            (7, "/tf", [tf("world", "base", 400, 2)]),
            (10, "/tf", [tf("world", "base", 200)]),
            (11, "/tf", [tf("base", "slider", 200)]),
            (18, "/tf", [tf("world", "chassis", 100)]),
            (20, "/image", h("cam", 300)),
            (20, "/image", h("cam", 200)),
            (21, "/depth", h("depth", 310)),
            (22, "/image", h("cam", 400)),
            (25, "/other", h("missing", 100)),
            (28, "/zero", h("cam", 0)),
            (29, "/late", h("cam", 401)),
            (30, "/tf", [tf("world", "base", 350)]),
            (31, "/tf", [tf("world", "chassis", 500)]),
        ]
        for seq, (log, topic, obj) in enumerate(events):
            is_tf = isinstance(obj, list)
            w.write_message(
                topic,
                link if is_tf else observation,
                {"transforms": obj} if is_tf else {"header": obj, "value": seq},
                log_time=log,
                publish_time=log + 5,
                sequence=seq,
            )
        w.write_message("/string", other, {"data": "hello"}, log_time=24)
    return f


def payloads(path):
    with path.open("rb") as f:
        return [
            (c.topic, x.sequence, x.log_time, x.publish_time, bytes(x.data), c.metadata, s.data)
            for s, c, x in make_reader(f, validate_crcs=True).iter_messages()
        ]


def test_clip(bag, tmp_path):
    out = tmp_path / "mini.mcap"
    report = cut(bag, out, topics=["/image", "/depth"], target="world", start_ns=20, end_ns=22)
    assert report.sensors == {"/image": 2, "/depth": 1}
    assert (report.tf_messages, report.before, report.after, report.needs_context) == (
        3,
        2,
        1,
        3,
    )
    assert (report.first_log_ns, report.last_log_ns) == (1, 30)
    rows = payloads(out)
    assert rows == [
        x for x in payloads(bag) if x[0] != "/string" and x[1] in (0, 3, 6, 7, 8, 13)
    ]
    assert cut(out, topics="/image", target="world", start_ns=20, end_ns=22).tf_messages == 3


def test_one_frame_even_on_duplicate_log_time(tmp_path, bag):
    out = tmp_path / "one.mcap"
    assert cut(bag, out, topics="/image", target="world", frame=1).tf_messages == 2
    assert [x[1] for x in payloads(out)] == [0, 3, 7]


def test_relative_end_and_reversed_target(bag):
    r = cut(bag, topics="/image", target="gripper", offset_ns=19, duration_ns=1)
    assert r.tf_messages == 6 and r.after == 2
    assert r.start_ns == 20 and r.end_ns == 21
    assert cut(bag, topics="/image", frame=0, target="depth").tf_messages == 3
    assert cut(bag, topics="/image", frame=0, target="cam").tf_messages == 0


@pytest.mark.parametrize(
    "kwargs,message",
    [
        ({"frame": -1}, "index"),
        ({"frame": 3}, "No frame"),
        ({"start_ns": 20, "end_ns": 20}, "positive"),
        ({"offset_ns": -1, "duration_ns": 3}, "offset"),
        ({"start_ns": 1, "end_ns": 2}, "No observations"),
        ({"topics": ["/image", "/depth"], "frame": 1}, "one topic"),
        ({"topics": "/late", "frame": 0}, "later"),
        ({"topics": "/zero", "frame": 0}, "positive"),
        ({"topics": "/other", "frame": 0}, "No path"),
        ({"topics": "/tf", "frame": 0}, "distinct"),
        ({"topics": "/bad", "frame": 0}, "Missing topics"),
        ({"topics": "/string", "frame": 0}, "Header"),
        ({"frame": 0, "target": "other"}, "No path"),
        ({"frame": 0, "offset_ns": 1}, "window"),
        ({"start_ns": 1.0, "end_ns": 22}, "integer"),
    ],
)
def test_no_partial_file(bag, tmp_path, kwargs, message):
    dst = tmp_path / "out"
    with pytest.raises(ValueError, match=message):
        cut(bag, dst, **({"topics": "/image", "target": "world"} | kwargs))
    assert not dst.exists()


def test_no_clobber(bag, tmp_path):
    original = bag.read_bytes()
    other = tmp_path / "symlink"
    other.symlink_to(bag)
    for file in (bag, other):
        with pytest.raises(FileExistsError):
            cut(bag, file, topics=["/image"], target="world", frame=1)
    assert original == bag.read_bytes()


def test_list_dry_run_and_cli(bag, capsys):
    assert describe(bag)["topics"]["/image"] == 3
    assert main([str(bag), "--list", "--json"]) == 0
    assert "/string" not in json.loads(capsys.readouterr().out)["topics"]
    args = [str(bag), "-t", "/image", "--target", "world", "--frame", "0", "--json"]
    assert main(args) == 0
    assert json.loads(capsys.readouterr().out)["before"] == 2
    assert main(args[:-2] + ["9", "--json"]) == 1
    assert "No frame" in json.loads(capsys.readouterr().err)["error"]
    assert seconds("0.123456789") == 123456789


def test_atomic_error(monkeypatch, bag, tmp_path):
    from bagframe import bag as module

    def fail(*_):
        raise OSError("disk full")

    monkeypatch.setattr(module, "_write", fail)
    with pytest.raises(OSError):
        cut(bag, tmp_path / "fail", topics="/image", target="world", frame=0)
    assert list(tmp_path.iterdir()) == [bag]


@pytest.mark.parametrize(
    "prefix",
    ["Header header", "uint8[<=4] data", "string<=16 name", "===\nMSG: sensor_msgs/MySensor"],
)
def test_bounded_fields_are_not_constants(prefix, tmp_path):
    from mcap.writer import Writer as RawWriter

    source = tmp_path / "bounded.mcap"
    with source.open("wb") as stream:
        w = RawWriter(stream)
        w.start(profile="ros2")
        sid = w.register_schema(
            "demo_msgs/msg/A", "ros2msg", (prefix + "\nstd_msgs/Header header").encode()
        )
        ch = w.register_channel("/sensor", "cdr", sid)
        w.add_message(ch, 100, b"", 100)
        w.finish()
    with pytest.raises(ValueError, match="leading std_msgs"):
        cut(source, topics="/sensor", target="x", frame=0)
