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


def test_nearest_per_topic_and_duplicate_tie(bag, tmp_path):
    out = tmp_path / "near.mcap"
    r = cut(bag, out, topics=["/depth", "/image"], target="world", at_offset_ns=20, within_ns=1)
    assert r.sensors == {"/image": 1, "/depth": 1}
    assert [(m.topic, m.log_ns, m.stamp_ns, m.delta_ns) for m in r.matches] == [
        ("/image", 20, 300, -1),
        ("/depth", 21, 310, 0),
    ]
    assert [p for p in payloads(out) if p[0] in r.sensors] == [
        p for p in payloads(bag) if p[1] in (6, 8)
    ]
    assert r.start_ns == 20 and r.end_ns == 22
    assert (
        cut(bag, topics="/image", target="world", at_ns=22, within_ns=0).matches[0].stamp_ns
        == 400
    )


def test_stamp_nearest_and_tf_span(bag, tmp_path):
    # The second image in log order has the earliest stamp.
    r = cut(bag, topics="/image", target="world", stamp_ns=250, within_ns=50)
    assert (r.matches[0].stamp_ns, r.matches[0].delta_ns) == (200, -50)
    assert r.tf_messages == 2
    r = cut(bag, topics="/image", target="world", stamp_ns=200, within_ns=0, span_ns=200)
    assert r.coverage_end_ns == r.matches[0].tf_until_ns == 400
    assert r.tf_messages == 4
    with pytest.raises(ValueError, match="later"):
        cut(bag, topics="/image", target="world", stamp_ns=200, span_ns=201)
    out = tmp_path / "missing.mcap"
    with pytest.raises(ValueError, match="/depth"):
        cut(bag, out, topics=["/image", "/depth"], target="world", stamp_ns=300, within_ns=9)
    assert not out.exists()


@pytest.mark.parametrize(
    "options",
    [
        {"within_ns": 1},
        {"at_ns": 20, "stamp_ns": 300},
        {"at_offset_ns": 0, "duration_ns": 1},
        {"frame": 0, "at_ns": 20},
        {"at_ns": 1 << 64},
        {"stamp_ns": 0},
        {"at_ns": True},
        {"frame": 0, "span_ns": -1},
        {"frame": 0, "laser_span": True},
        {"at_ns": 20, "within_ns": -1},
        {"at_ns": 21, "within_ns": 0},
    ],
)
def test_invalid_seek(bag, options):
    with pytest.raises(ValueError):
        cut(bag, topics="/image", target="world", **options)


def test_playhead_cli(bag, capsys):
    import argparse

    from bagframe.cli import timecode

    assert timecode("1:20:02.123456789") == 4802123456789
    assert timecode("3:12.1") == 192100000000
    assert timecode("2.000001ms") == 2000001
    for invalid in ["12:60", "1:72:03", "2.0000001ms", "1:02.0000000001", "-1ms"]:
        with pytest.raises(argparse.ArgumentTypeError):
            timecode(invalid)
    assert (
        main(
            [
                str(bag),
                "-t",
                "/image",
                "--target",
                "world",
                "--at",
                "0:00.000000020",
                "--within",
                "0.000001ms",
                "--json",
            ]
        )
        == 0
    )
    data = json.loads(capsys.readouterr().out)
    assert data["matches"][0]["delta_ns"] == -1


LASER_MSG = (
    """std_msgs/Header header
float32 angle_min
float32 angle_max
float32 angle_increment
float32 time_increment
float32 scan_time
float32 range_min
float32 range_max
float32[] ranges
float32[] intensities
"""
    + HEADER
)


@pytest.mark.parametrize(
    "dt, count, ns",
    [
        (1 / 1024, 3, 1953125),
        (1 / 1024, 2, 976563),
        (0, 1, 0),
        (0, 2, None),
        (-1, 2, None),
        (1, 0, None),
    ],
)
@pytest.mark.parametrize("segment", ["msg/", ""])
def test_laser_timing(tmp_path, dt, count, ns, segment):
    path = tmp_path / "scan.mcap"
    with Writer(str(path), chunk_size=512) as w:
        schema = w.register_msgdef(f"sensor_msgs/{segment}LaserScan", LASER_MSG)
        w.write_message(
            "/scan",
            schema,
            {
                "header": h("laser", 200),
                "time_increment": dt,
                "ranges": [1.0] * count,
                "intensities": [],
            },
            log_time=1,
        )
        link = w.register_msgdef(f"tf2_msgs/{segment}TFMessage", TF_MSG)
        for i, stamp in enumerate([100, 200, 500_000, 1_000_000, 2_000_000]):
            w.write_message(
                "/tf", link, {"transforms": [tf("map", "laser", stamp)]}, log_time=2 + i
            )
    kwargs = {"topics": "/scan", "target": "map", "at_ns": 1, "laser_span": True}
    if ns is None:
        with pytest.raises(ValueError, match="LaserScan"):
            cut(path, **kwargs)
    else:
        r = cut(path, **kwargs)
        assert r.coverage_end_ns == 200 + ns
        assert r.tf_messages == {1: 1, 2: 3, 3: 4}[count]


def test_recording_reuses_history_and_matches_single_clips(tmp_path, bag, monkeypatch):
    from bagframe import Recording
    from bagframe import bag as impl

    index = impl._index
    scans = []

    def count(*args):
        scans.append(args[-1])
        return index(*args)

    options = [
        {"frame": 1},
        {"at_ns": 21, "within_ns": 1},
        {"stamp_ns": 300, "span_ns": 75},
        {"start_ns": 20, "end_ns": 23},
    ]
    params = {"target": "world", "topics": "/image"}
    expected = []
    for i, opt in enumerate(options):
        path = tmp_path / f"single{i}.mcap"
        expected.append((cut(bag, path, **params, **opt), path.read_bytes()))
    monkeypatch.setattr(impl, "_index", count)
    recording = Recording(bag)
    for i, opt in enumerate(options):
        path = tmp_path / f"cached{i}.mcap"
        report = recording.cut(path, **params, **opt)
        assert (report, path.read_bytes()) == expected[i]
    assert scans == [None]
    with pytest.raises(ValueError, match="TF topics"):
        cut(recording, **params, frame=0, static="/other")


def test_recording_rejects_changed_source(tmp_path, bag):
    from bagframe import Recording

    recording = Recording(bag)
    # A replacement at the same path with the same byte length must fail too.
    before = bag.read_bytes()
    bag.rename(tmp_path / "original.mcap")
    bag.write_bytes(before)
    dst = tmp_path / "result.mcap"
    with pytest.raises(ValueError, match="changed"):
        recording.cut(dst, topics="/image", target="world", frame=1)
    assert not dst.exists()


@pytest.mark.parametrize(
    "flag,first,second,expected",
    [
        ("--at", "0.000000021", "0.000000019", [22, 20]),
        ("--at-ns", "22", "20", [22, 20]),
        ("--stamp-ns", "200", "400", [20, 22]),
    ],
)
def test_batch_cli(tmp_path, bag, capsys, flag, first, second, expected):
    folder = tmp_path / "clips"
    args = [
        str(bag),
        "-t",
        "/image",
        "--target",
        "world",
        flag,
        first,
        flag,
        second,
        flag,
        second,
        "--within",
        "0",
        "--json",
    ]
    assert main(args) == 0
    dry = json.loads(capsys.readouterr().out)
    assert main(args + ["--out-dir", str(folder)]) == 0
    doc = json.loads(capsys.readouterr().out)
    assert doc == dry == json.loads((folder / "manifest.json").read_text())
    assert [c["file"] for c in doc["clips"]] == ["0001.mcap", "0002.mcap", "0003.mcap"]
    for clip, stamp in zip(doc["clips"], expected + [expected[-1]], strict=True):
        rows = [x for x in payloads(folder / clip["file"]) if x[0] == "/image"]
        assert len(rows) == 1 and rows[0][2] == stamp
        assert clip["report"]["matches"][0]["delta_ns"] == 0
    assert main(args + ["--out-dir", str(folder)]) == 1
    assert json.loads((folder / "manifest.json").read_text()) == doc


def test_invalid_batch_does_not_publish_prefix(tmp_path, bag):
    out = tmp_path / "clips"
    args = [str(bag), "-t", "/image", "--target", "world", "--at-ns", "20", "--within", "0"]
    assert main(args + ["--at-ns", "21", "--out-dir", str(out)]) == 1
    assert main([args[0], str(out), *args[1:], "--at-ns", "22"]) == 1
    assert not out.exists()
    assert not list(tmp_path.glob(".bagframe-*"))


def test_header_index_matches_out_of_order_stamps(bag, monkeypatch):
    from bagframe import Recording
    from bagframe import bag as impl

    actual_reader = impl.make_reader
    passes = []

    def instrument(*args, **kwargs):
        reader = actual_reader(*args, **kwargs)
        original = reader.iter_messages

        def observe(**opts):
            if "starting_at" not in opts:
                passes.append(opts["topics"])
            return original(**opts)

        reader.iter_messages = observe
        return reader

    opt = {"topics": ["/image", "/depth"], "target": "world"}
    stamps = [300, 250, 199, 400, 410, 201, 310]
    expected = [cut(bag, stamp_ns=t, **opt) for t in stamps]
    monkeypatch.setattr(impl, "make_reader", instrument)
    recording = Recording(bag)
    assert (
        recording.cut(topics="/image", target="world", stamp_ns=250).matches[0].stamp_ns == 200
    )
    assert [recording.cut(stamp_ns=t, **opt) for t in stamps] == expected
    with pytest.raises(ValueError, match="No observation"):
        recording.cut(stamp_ns=250, within_ns=49, **opt)
    assert passes == [["/tf", "/tf_static"], ["/image"], ["/depth"]]


def test_repeated_header_prefers_first_log_then_reader_order(tmp_path):
    from bagframe import Recording

    source = tmp_path / "ties.mcap"
    with Writer(str(source), chunk_size=128) as writer:
        sensor = writer.register_msgdef("demo_msgs/msg/Reading", SENSOR_MSG)
        for n, (stamp, log) in enumerate([(30, 90), (10, 80), (30, 70), (30, 70), (40, 70)]):
            writer.write_message(
                "/sensor",
                sensor,
                {"header": h("base", stamp), "value": n},
                log_time=log,
                publish_time=log,
                sequence=n,
            )
    recording = Recording(source)
    opts = {"target": "base", "topics": "/sensor"}
    for t, expected in [(30, 2), (20, 1), (39, 4), (35, 2)]:
        a = tmp_path / f"a{t}.mcap"
        b = tmp_path / f"b{t}.mcap"
        assert recording.cut(a, stamp_ns=t, **opts) == cut(source, b, stamp_ns=t, **opts)
        assert a.read_bytes() == b.read_bytes()
        assert payloads(a)[0][1] == expected


def test_past_selection_allows_only_tf_after_the_cutoff(bag, tmp_path):
    options = {
        "topics": "/image",
        "target": "world",
        "keep": "/string",
        "at_ns": 24,
        "within_ns": 4,
        "past": True,
    }
    result = cut(bag, tmp_path / "clip", **options)
    assert result.selection.mode == "past"
    assert [(m.topic, m.log_ns, m.stamp_ns) for m in result.matches] == [
        ("/image", 22, 400),
        ("/string", 24, None),
    ]
    assert result.matches[1].frame_id is None
    assert result.matches[1].tf_until_ns is None
    assert result.selection.stamp_span_ns is None
    assert result.selection.log_span_ns == 2
    assert result.selection.tf_logged_after_query == 0
    assert {x[0] for x in payloads(tmp_path / "clip")} == {
        "/image",
        "/string",
        "/tf",
        "/tf_static",
    }
    # Both selected observations precede a supporting TF message.
    options.update(keep="/depth", at_ns=21, within_ns=1, sync_within_ns=10)
    result = cut(bag, tmp_path / "early", **options)
    assert all(m.delta_ns <= 0 for m in result.matches)
    assert result.selection.tf_logged_after_query == 1
    assert result.selection.stamp_span_ns == 10
    assert result.selection.query_minus_oldest_stamp_ns == -279
    assert [x[0] for x in payloads(tmp_path / "early") if x[2] > 21] == ["/tf"]
    # Adding a shared-clock constraint makes this input impossible.
    with pytest.raises(ValueError, match="header"):
        cut(bag, **options, max_stamp_age_ns=10**9)


def test_keep_alone_does_not_decode_tf(bag, monkeypatch):
    from bagframe import Recording
    from bagframe import bag as impl

    def fail(*args):
        raise AssertionError("TF read on --keep-only path")

    monkeypatch.setattr(impl, "_index", fail)
    plain = cut(bag, keep="/string", at_ns=25)
    assert plain == Recording(bag).cut(keep="/string", at_ns=25)
    assert plain.target is None and plain.tf_messages == 0
    assert plain.paths == [] and plain.coverage_end_ns is None
    assert plain.matches[0].log_ns == 24
    assert plain.selection.mode == "nearest"
    assert plain.selection.query_minus_oldest_stamp_ns is None


def test_anchored_cuts_preserve_same_time_ordinal_and_skip_anchor_stamp(bag, tmp_path):
    from bagframe import Recording

    shared = {"anchor": "/image", "keep": "/tf_static", "past": True}
    with pytest.raises(ValueError, match="distinct"):
        cut(bag, **shared, frame=1)
    # Even though the anchor has a header, it does not participate in the span.
    shared.update(keep="/string", anchor="/string")
    with pytest.raises(ValueError, match="anchor"):
        cut(bag, **shared, frame=0)
    opts = {
        "anchor": "/string",
        "topics": "/image",
        "target": "world",
        "keep": "/depth",
        "past": True,
        "within_ns": 4,
        "sync_within_ns": 10,
        "frame": 0,
    }
    result = cut(bag, **opts)
    assert [m.stamp_ns for m in result.matches] == [300, 310, None]
    assert result.selection.stamp_span_ns == 10
    assert result.selection.log_span_ns == 1
    assert result.matches[-1].anchor_frame == 0 and result.matches[-1].log_ns == 24
    recording = Recording(bag)
    for frame, first, stamp in [(1, 7, 200), (0, 6, 300), (1, 7, 200)]:
        out = tmp_path / f"{first}-{len(list(tmp_path.iterdir()))}.mcap"
        args = {"anchor": "/image", "frame": frame, "keep": "/depth", "within_ns": 1}
        result = recording.cut(out, **args)
        assert result == cut(bag, **args)
        assert [x[1] for x in payloads(out)] == [first, 8]
        anchor, depth = result.matches
        assert anchor.stamp_ns == stamp and anchor.anchor_frame == frame
        assert depth.requested_ns == anchor.log_ns and depth.anchor_frame is None
    with pytest.raises(ValueError, match="No frame 3"):
        recording.cut(**(args | {"frame": 3}))


@pytest.mark.parametrize(
    "selection",
    [
        {"keep": "/string", "stamp_ns": 100},
        {"keep": "/string", "start_ns": 10, "end_ns": 25},
        {"keep": "/string", "at_ns": 20, "target": "world"},
        {"keep": "/string", "at_ns": 20, "span_ns": 5},
        {"keep": "/string", "at_ns": 20, "past": 1},
        {"keep": "/string", "at_ns": 20, "sync_within_ns": 5},
        {"keep": "/string", "at_ns": 20, "max_stamp_age_ns": 5},
        {"keep": "/string", "at_ns": 20, "past": True, "max_stamp_age_ns": 5},
        {"keep": "/image", "at_ns": 20, "past": True, "sync_within_ns": 5},
        {"keep": ["/string", "/image"], "at_ns": 24, "past": True, "sync_within_ns": 5},
        {"keep": "/image", "at_ns": 20, "past": True, "max_stamp_age_ns": -1},
        {"keep": "/image", "at_ns": 20, "anchor": "/string"},
        {"keep": "/image", "at_ns": 20, "frame": 0, "anchor": "/string"},
        {"keep": "/image", "frame": 0, "anchor": "/tf"},
        {"keep": "/image", "frame": 0, "anchor": "/not-found"},
        {"keep": "/image", "frame": 0, "anchor": "/string", "end_ns": 21},
        {"keep": "/image", "at_ns": 20, "topics": "/image", "target": "world"},
        {"keep_types": "imaginary_msgs/Imaginary", "at_ns": 20},
    ],
)
def test_invalid_snapshots_publish_nothing(bag, tmp_path, selection):
    destination = tmp_path / "out.mcap"
    with pytest.raises(ValueError):
        cut(bag, destination, **selection)
    assert not destination.exists()


def test_stamp_query_skips_zero_startup_in_scan_and_cache(tmp_path):
    from bagframe import Recording

    source = tmp_path / "startup.mcap"
    with Writer(str(source)) as w:
        schema = w.register_msgdef("demo_msgs/msg/Reading", SENSOR_MSG)
        for i, (stamp, frame) in enumerate([(0, ""), (10, "cam"), (15, "cam")]):
            w.write_message(
                "/image", schema, {"header": h(frame, stamp), "value": i}, log_time=10 + i
            )
    log = Recording(source)
    opts = {"topics": "/image", "target": "cam"}
    for t, d in [(10, 0), (1, 20), (15, 0)]:
        args = opts | {"stamp_ns": t, "within_ns": d}
        report = cut(source, **args)
        assert report == log.cut(**args)
        assert report.matches[0].stamp_ns == max(10, t)
    # Explicitly choosing the invalid frame for TF still fails.
    with pytest.raises(ValueError, match="positive"):
        log.cut(**opts, frame=0)


def timing_recording(file, samples):
    with Writer(str(file), chunk_size=128) as w:
        t = w.register_msgdef("tf2_msgs/msg/TFMessage", TF_MSG)
        s = w.register_msgdef("demo_msgs/msg/Reading", SENSOR_MSG)
        for i, (stamp, x) in enumerate(samples):
            sec, ns = divmod(stamp, 10**9)
            obj = tf("world", "cam", ns, x)
            obj["header"]["stamp"]["sec"] = sec
            w.write_message("/tf", t, {"transforms": [obj]}, log_time=20 + i, sequence=i)
        w.write_message("/image", s, {"header": h("cam", 10), "value": 1}, log_time=100)


@pytest.mark.parametrize("stamp", [-10, 0])
def test_dynamic_tf_epoch_boundary(tmp_path, stamp):
    from bagframe import MissingTransform, Recording

    source = tmp_path / "epochs.mcap"
    timing_recording(source, [(stamp, 0), (20, 3)])
    args = {"topics": "/image", "target": "world", "at_ns": 100, "within_ns": 0}
    for i, log in enumerate([source, Recording(source)]):
        dest = tmp_path / f"result{i}.mcap"
        if stamp < 0:
            with pytest.raises(MissingTransform, match="Negative dynamic TF"):
                cut(log, dest, **args)
            assert not dest.exists()
        else:
            assert cut(log, dest, **args).tf_messages == 2


@pytest.mark.parametrize(
    "samples,ok,span",
    [
        ([(5, 0), (5, 1), (9, 0), (20, 3)], True, 0),
        ([(9, 0), (5, 0), (5, 1), (20, 3)], True, 0),
        ([(20, 3), (20, 4), (11, 2), (5, 0)], True, 0),
        ([(5, 0), (5, 1), (20, 3)], False, 0),
        ([(5, 0), (10, 2), (10, 3), (20, 3)], False, 0),
        ([(5, 0), (15, 1), (15, 2), (20, 3)], False, 10),
        ([(5, 0), (11, 1), (15, 1), (15, 2), (20, 3)], False, 10),
    ],
)
def test_tf_duplicate_conflicts_are_checked_only_when_used(tmp_path, samples, ok, span):
    from bagframe import MissingTransform, Recording

    source = tmp_path / "times.mcap"
    timing_recording(source, samples)
    opts = {"topics": "/image", "target": "world", "at_ns": 100, "span_ns": span}
    for i, log in enumerate([source, Recording(source)]):
        dest = tmp_path / f"case{i}.mcap"
        if ok:
            assert cut(log, dest, **opts).tf_messages == 2
        else:
            with pytest.raises(MissingTransform, match="Conflicting poses"):
                cut(log, dest, **opts)
            assert not dest.exists()
