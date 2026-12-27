"""One command, raw data streams and stamps on deliberately different clocks."""

import json
import random
import struct
from hashlib import sha256
from itertools import product

import pytest
from mcap.reader import make_reader
from mcap.writer import Writer as RawWriter
from mcap_ros2.writer import Writer

from bagframe import NoMatch, Recording, cdr, cut, describe
from bagframe.bag import Row
from bagframe.cli import main
from bagframe.seek import _synchronize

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
IMAGE = "std_msgs/Header header\nstring format\nuint8[] data\n" + HEADER
JOINTS = (
    """std_msgs/Header header
string[] name
float64[] position
float64[] velocity
float64[] effort
"""
    + HEADER
)

# Opaque bytes with recognizable signatures. No pixel decoding is required.
JPEG = b"\xff\xd8\xfftest\xff\xd9"
PNG = b"\x89PNG\r\n\x1a\npayload"
LEFT = "/left"
RIGHT = "/right"
TOPICS = [LEFT, RIGHT, "/joints"]


def stamped(t, frame=""):
    return {"header": {"stamp": {"sec": 0, "nanosec": t}, "frame_id": frame}}


@pytest.fixture()
def episode(tmp_path):
    file = tmp_path / "arm.mcap"
    with Writer(str(file), chunk_size=128) as w:
        left = w.register_msgdef("sensor_msgs/CompressedImage", IMAGE)
        right = w.register_msgdef("sensor_msgs/msg/CompressedImage", IMAGE)
        joint = w.register_msgdef("sensor_msgs/msg/JointState", JOINTS)
        cmd = w.register_msgdef("std_msgs/msg/Float64", "float64 data")
        records = [
            (LEFT, 21, 0),
            (LEFT, 35, 5),
            (RIGHT, 44, 6),
            ("/joints", 46, 6),
            (RIGHT, 63, 49),
            (LEFT, 66, 48),
            ("/joints", 67, 48),
            ("/joints", 67, 48),
            ("/joints", 69, 50),
            ("/joints", 70, 48),
            ("/cmd", 75, None),
            (LEFT, 76, 70),
            ("/joints", 77, 79),
            ("/cmd", 79, None),
        ]
        for i, (topic, log, stamp) in enumerate(records):
            if topic in (LEFT, RIGHT):
                schema = left if topic == LEFT else right
                val = stamped(stamp, "camera") | {
                    "format": "jpeg" if topic == LEFT else "png",
                    "data": JPEG if topic == LEFT else PNG,
                }
            elif topic == "/joints":
                schema = joint
                val = stamped(stamp) | {
                    "name": ["<joint>", "grip"],
                    "position": [float(i), 0.5],
                    "velocity": [],
                    "effort": [1.5, 2.5],
                }
            else:
                schema, val = cmd, {"data": 1.25}
            w.write_message(topic, schema, val, log_time=log, publish_time=log + 2, sequence=i)
    return file


def test_latest_is_inclusive_and_separate_from_header(episode):
    opts = {"keep": TOPICS, "at_ns": 75, "within_ns": 12}
    near = cut(episode, **opts)
    assert any(m.log_ns > 75 for m in near.matches)
    result = cut(episode, **opts, past=True)
    assert [m.log_ns for m in result.matches] == [63, 66, 70]
    assert result.selection.log_span_ns == 7
    assert result.selection.stamp_span_ns == 1
    assert result.selection.query_minus_oldest_stamp_ns == 27
    assert result.matches[-1].frame_id == ""
    assert cut(episode, keep="/cmd", past=True, at_ns=75, within_ns=0).matches[0].sequence == 10
    with pytest.raises(NoMatch, match=RIGHT):
        cut(episode, **(opts | {"past": True, "within_ns": 11}))


def test_group_can_reuse_an_older_frame_and_preserves_original_payloads(episode, tmp_path):
    opts = {"keep": TOPICS, "anchor": "/cmd", "frame": 1, "past": True, "within_ns": 16}
    latest = cut(episode, **opts)
    assert latest.selection.stamp_span_ns == 30
    out = tmp_path / "case.mcap"
    result = Recording(episode).cut(out, **opts, sync_within_ns=1)
    assert result.selection.mode == "sync"
    assert result.selection.stamp_span_ns == 1
    assert result.selection.log_span_ns == 4
    assert result.selection.query_minus_oldest_stamp_ns == 31
    assert [m.sequence for m in result.matches] == [4, 5, 6, 13]
    assert result.matches[-1].anchor_frame == 1 and result.matches[-1].stamp_ns is None
    assert result.matches[-1].publish_ns > 79
    with episode.open("rb") as src, out.open("rb") as clip:
        expected = {
            m.sequence: (c.id, s.name, sha256(m.data).hexdigest(), m.publish_time, m.log_time)
            for s, c, m in make_reader(src).iter_messages()
        }
        for m in result.matches:
            assert expected[m.sequence] == (
                m.source_channel_id,
                m.schema,
                m.payload_sha256,
                m.publish_ns,
                m.log_ns,
            )
        actual = [(m.sequence, m.data) for _, _, m in make_reader(clip).iter_messages()]
    assert [i for i, _ in actual] == [4, 5, 6, 13]
    assert [sha256(d).hexdigest() for _, d in actual] == [
        m.payload_sha256 for m in result.matches
    ]
    with pytest.raises(NoMatch, match="Smallest available span was 1 ns"):
        cut(episode, **opts, sync_within_ns=0)
    with pytest.raises(NoMatch, match="header"):
        cut(episode, **opts, sync_within_ns=1, max_stamp_age_ns=30)
    tight = cut(episode, **opts, sync_within_ns=1, max_stamp_age_ns=31)
    assert tight.matches == result.matches


def test_tie_prefers_newest_floor_then_smallest_span():
    rng = random.Random(1982)
    for _ in range(300):
        streams = []
        for k in range(rng.randrange(2, 6)):
            series = []
            for i in range(rng.randrange(1, 5)):
                stamp = rng.randrange(1, 7)
                msg = Row(k, rng.randrange(0, 6), 0, 0, b"", i)
                series.append((stamp, k, msg))
            streams.append(series)
        limit = rng.randrange(0, 5)

        def rank(rows, limit=limit):
            stamps = [r[0] for r in rows]
            if max(stamps) - min(stamps) > limit:
                return None
            return -min(stamps), max(stamps), tuple((-s, m.log, m.order) for s, _, m in rows)

        oracle = min(
            (r for r in product(*streams) if rank(r) is not None), key=rank, default=None
        )
        candidates = [r for seq in streams for r in seq]
        rng.shuffle(candidates)
        if oracle is None:
            with pytest.raises(NoMatch):
                _synchronize(candidates, len(streams), limit, 0)
        else:
            actual = _synchronize(candidates, len(streams), limit, 0)
            assert sorted(actual) == [x[2] for x in oracle]


def test_headerless_and_invalid_clocks(episode):
    listing = describe(episode)
    assert "/cmd" in listing["keepable"] and "/cmd" not in listing["topics"]
    opts = {"keep": LEFT, "past": True, "at_ns": 21}
    assert cut(episode, **opts).matches[0].stamp_ns == 0
    with pytest.raises(NoMatch, match="positive"):
        cut(episode, **opts, max_stamp_age_ns=100)
    opts = {"keep": "/joints", "at_ns": 77, "past": True}
    assert cut(episode, **opts).matches[0].stamp_ns == 79
    assert cut(episode, **opts, max_stamp_age_ns=30).matches[0].stamp_ns == 48
    with pytest.raises(NoMatch):
        cut(episode, **opts, max_stamp_age_ns=20)


def test_offline_camera_and_values(episode, tmp_path, capsys):
    folder = tmp_path / "report"
    args = [
        str(episode),
        "--anchor",
        "/cmd",
        "--frame",
        "1",
        "--frame",
        "0",
        "--past",
        "--within",
        "0.000000016",
        "--sync-within",
        "0.000000001",
        "--keep-type",
        "sensor_msgs/CompressedImage",
        "--keep",
        "/joints",
        "--out-dir",
        str(folder),
        "--preview",
        "--json",
    ]
    assert main(args) == 0
    data = json.loads(capsys.readouterr().out)
    assert data == json.loads((folder / "manifest.json").read_text(encoding="utf8"))
    assert data["selector"] == "frame"
    assert [c["selection_ns"] for c in data["clips"]] == [79, 75]
    for clip in data["clips"]:
        assert (folder / clip["images"][LEFT]).read_bytes() == JPEG
        assert (folder / clip["images"][RIGHT]).read_bytes() == PNG
    doc = (folder / data["preview"]).read_text(encoding="utf8")
    assert "&lt;joint&gt;" in doc and "<joint>" not in doc and "<script" not in doc
    assert doc.count("<img ") == 4 and "1.25" in doc and "1.5" in doc
    assert "query" in doc.lower() and "(anchor)" in doc
    assert 'href="#s2"' in doc and 'href="0002.mcap"' in doc
    assert main(args) == 1


def test_duplicate_types_and_frame_bounds(episode, tmp_path, capsys):
    report = cut(episode, keep_types="sensor_msgs/msg/CompressedImage", keep=LEFT, at_ns=75)
    assert set(report.sensors) == {LEFT, RIGHT}
    folder = tmp_path / "bad"
    args = [
        str(episode),
        "--anchor",
        "/cmd",
        "--frame",
        "1",
        "--frame",
        "9",
        "--keep",
        LEFT,
        "--out-dir",
        str(folder),
        "--preview",
        "--json",
    ]
    assert main(args) == 1
    assert "No frame" in json.loads(capsys.readouterr().err)["error"]
    assert not folder.exists() and not list(tmp_path.glob(".bagframe-*"))


def test_type_expansion_rejects_mixed_topics(tmp_path):
    source = tmp_path / "two.mcap"
    with source.open("wb") as f:
        w = RawWriter(f)
        w.start(profile="ros2")
        for kind in ("Int32", "Float32"):
            schema = w.register_schema(
                f"std_msgs/msg/{kind}", "ros2msg", f"{kind.lower()} data".encode()
            )
            channel = w.register_channel("/v", "cdr", schema)
            w.add_message(channel, 10, b"\0\1\0\0" + b"\0" * 4, 10)
        w.finish()
    with pytest.raises(ValueError, match="Multiple schemas"):
        cut(source, keep_types="std_msgs/Float32", at_ns=10)


def test_numeric_arrays_are_flat_and_bounded():
    prefix = b"\0\1\0\0"
    name = "std_msgs/Float64MultiArray"
    payload = prefix + struct.pack("<4I2d", 0, 0, 2, 0, 1.5, 2.5)
    assert cdr.numeric_values(payload, name) == (1.5, 2.5)
    for broken in (payload[:-1], payload + b"extra", prefix + struct.pack("<3I", 0, 0, 5000)):
        with pytest.raises(ValueError):
            cdr.numeric_values(broken, name)


RAW = (
    """std_msgs/Header header
uint32 height
uint32 width
string encoding
uint8 is_bigendian
uint32 step
uint8[] data
"""
    + HEADER
)


@pytest.mark.parametrize(
    "encoding, raw, expected, color",
    [
        ("mono8", [9, 8], [9, 8], 0),
        ("bgr8", [1, 2, 3, 4, 5, 6], [3, 2, 1, 6, 5, 4], 2),
        ("rgb8", [1, 2, 3, 4, 5, 6], [1, 2, 3, 4, 5, 6], 2),
        ("bgra8", [1, 2, 3, 4, 5, 6, 7, 8], [3, 2, 1, 4, 7, 6, 5, 8], 6),
        ("rgba8", [1, 2, 3, 4, 5, 6, 7, 8], [1, 2, 3, 4, 5, 6, 7, 8], 6),
        ("32FC1", [0] * 8, [], None),
        ("mono8", [9], [], None),  # malformed row
    ],
)
def test_image_preview_copies_original_pixels(tmp_path, encoding, raw, expected, color):
    import zlib

    path = tmp_path / "images.mcap"
    with Writer(str(path)) as w:
        image = w.register_msgdef("sensor_msgs/msg/Image", RAW)
        msg = stamped(10, "cam") | {
            "height": 2,
            "width": 2,
            "encoding": encoding,
            "is_bigendian": 1,
            "step": len(raw) + 1,
            "data": (raw + [247]) * 2,
        }
        if len(raw) == 1:
            msg["step"] = 1
        w.write_message("/cam", image, msg, log_time=10)
    folder = tmp_path / "before"
    assert (
        main(
            [
                str(path),
                "--at-ns",
                "10",
                "--keep",
                "/cam",
                "--preview",
                "--out-dir",
                str(folder),
            ]
        )
        == 0
    )
    assert (folder / "0001.mcap").is_file()
    doc = json.loads((folder / "manifest.json").read_text(encoding="utf8"))
    clip = doc["clips"][0]
    if color is None:
        assert "images" not in clip
        return
    data = (folder / clip["images"]["/cam"]).read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    off = 8
    parts = {}
    while off < len(data):
        n, kind = struct.unpack_from(">I4s", data, off)
        parts[kind] = data[off + 8 : off + 8 + n]
        assert zlib.crc32(kind + parts[kind]) == struct.unpack_from(">I", data, off + 8 + n)[0]
        off += 12 + n
    assert list(parts) == [b"IHDR", b"IDAT", b"IEND"]
    assert struct.unpack(">IIBBBBB", parts[b"IHDR"]) == (2, 2, 8, color, 0, 0, 0)
    assert zlib.decompress(parts[b"IDAT"]) == bytes([0, *expected]) * 2


@pytest.mark.parametrize(
    "names,compare", [(["a", "b"], True), (["a", "a"], False), (["x", "y"], False)]
)
def test_joint_anchor_preview_aligns_by_name(tmp_path, names, compare):
    path = tmp_path / "arms.mcap"
    with Writer(str(path)) as w:
        schema = w.register_msgdef("sensor_msgs/msg/JointState", JOINTS)
        for topic, t, keys, vals in [
            ("/obs", 3, ["b", "a"], [8.0, 4.0]),
            ("/cmd", 4, names, [7.0, 2.0]),
        ]:
            msg = stamped(t) | {"name": keys, "position": vals, "velocity": [], "effort": []}
            w.write_message(topic, schema, msg, log_time=t)
    folder = tmp_path / "preview"
    assert (
        main(
            [
                str(path),
                "--anchor",
                "/cmd",
                "--frame",
                "0",
                "--past",
                "--keep-type",
                "sensor_msgs/JointState",
                "--preview",
                "--out-dir",
                str(folder),
            ]
        )
        == 0
    )
    page = (folder / "index.html").read_text(encoding="utf8")
    assert ("Anchor − obs." in page) == compare
    if compare:
        assert "<td>a</td><td>4</td><td>7</td><td>3</td>" in page
        assert "<td>b</td><td>8</td><td>2</td><td>-6</td>" in page


def test_newest_joint_inside_optimal_span_with_identical_copies():
    # The two cameras force [10, 20]. The state at 21 would widen the
    # interval. Of the three copies at 19, take the earliest log and order.
    rows = [
        (10, "left", Row(1, 20, 0, 0, b"", 1)),
        (20, "right", Row(2, 21, 0, 0, b"", 2)),
        (11, "state", Row(3, 13, 0, 0, b"", 3)),
        (19, "state", Row(3, 24, 0, 0, b"", 4)),
        (19, "state", Row(3, 22, 0, 0, b"", 5)),
        (19, "state", Row(3, 22, 0, 0, b"", 6)),
        (21, "state", Row(3, 27, 0, 0, b"", 7)),
    ]
    assert {m.order for m in _synchronize(rows, 3, 15, 30)} == {1, 2, 5}


@pytest.mark.parametrize("chunk_size", [100, 100_000])
def test_identical_log_anchor_keeps_order_and_marks_ties(tmp_path, chunk_size):
    # Commands at log 100 are completely identical, including sequence
    # and payload. The file starts with a later log time on purpose.
    source = tmp_path / "equal.mcap"
    with Writer(str(source), chunk_size=chunk_size) as w:
        schema = w.register_msgdef("std_msgs/msg/Int32", "int32 data")
        for name, log in [
            ("/cmd", 101),
            ("/cmd", 99),
            ("/cmd", 100),
            ("/left", 100),
            ("/cmd", 100),
            ("/right", 100),
            ("/cmd", 100),
        ]:
            w.write_message(
                name, schema, {"data": 1}, log_time=log, publish_time=log, sequence=0
            )
    cached = Recording(source)
    for frame, expected in [
        (2, ["/left", "/cmd", "/right"]),
        (3, ["/left", "/right", "/cmd"]),
        (1, ["/cmd", "/left", "/right"]),
    ]:
        opts = {
            "anchor": "/cmd",
            "frame": frame,
            "keep": [RIGHT, LEFT],
            "past": True,
            "within_ns": 0,
        }
        for idx, call in enumerate((cut, cached.cut)):
            output = tmp_path / f"case{frame}-{idx}.mcap"
            result = call(source, output, **opts) if idx == 0 else call(output, **opts)
            assert [m.topic for m in result.matches] == expected
            assert result.selection.same_log_as_anchor == ("/left", "/right")
            assert result.selection.headers_after_query == ()
            with output.open("rb") as f:
                assert [c.topic for _, c, _ in make_reader(f).iter_messages()] == expected


def test_mixed_stamps_warn_on_later_header_and_anchor_tie(tmp_path, capsys):
    source = tmp_path / "mixed.mcap"
    with Writer(str(source)) as w:
        schema = w.register_msgdef("sensor_msgs/msg/JointState", JOINTS)
        cmd = w.register_msgdef("std_msgs/msg/Int32", "int32 data")
        for topic, log, stamp in [(LEFT, 90, 95), (RIGHT, 100, 103)]:
            data = stamped(stamp) | {
                "name": ["joint"],
                "position": [1.0],
                "velocity": [],
                "effort": [],
            }
            w.write_message(topic, schema, data, log_time=log)
        w.write_message("/cmd", cmd, {"data": 42}, log_time=100)
    opts = {
        "anchor": "/cmd",
        "frame": 0,
        "past": True,
        "keep": [LEFT, RIGHT],
        "within_ns": 30,
        "sync_within_ns": 20,
    }
    sel = cut(source, **opts).selection
    assert sel.query_minus_oldest_stamp_ns == 5 and sel.stamp_span_ns == 8
    assert sel.headers_after_query == (RIGHT,)
    assert sel.same_log_as_anchor == (RIGHT,)
    with pytest.raises(NoMatch, match=RIGHT):
        cut(source, **opts, max_stamp_age_ns=30)
    out = tmp_path / "case"
    args = [
        str(source),
        "--anchor",
        "/cmd",
        "--frame",
        "0",
        "--keep",
        LEFT,
        "--keep",
        RIGHT,
        "--past",
        "--sync-within",
        "0.000000020",
        "--out-dir",
        str(out),
        "--preview",
    ]
    assert main(args) == 0
    text = capsys.readouterr().out
    html = (out / "index.html").read_text(encoding="utf8")
    info = json.loads((out / "manifest.json").read_text(encoding="utf8"))
    for notice in ["Header later than query", "Same log time as anchor"]:
        assert notice in text and notice in html
    selection = info["clips"][0]["report"]["selection"]
    assert selection["headers_after_query"] == [RIGHT]
    assert selection["same_log_as_anchor"] == [RIGHT]
