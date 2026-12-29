import json
from fractions import Fraction
from hashlib import sha256

import pytest

from bagframe import NoMatch, snapshot_videos
from bagframe.cli import main

av = pytest.importorskip("av")
image = pytest.importorskip("PIL.Image")
MS = 1_000_000


def clip(path, pts_ms, codec="ffv1"):
    # Encode variable-rate frames with a visible ID and a nonzero starting PTS.
    with av.open(str(path), "w") as src:
        stream = src.add_stream(codec, rate=30)
        ctx = stream.codec_context
        ctx.width, ctx.height, ctx.pix_fmt = 48, 32, "yuv420p"
        ctx.thread_count = 1
        stream.time_base = ctx.time_base = Fraction(1, 1000)
        for i, t in enumerate(pts_ms):
            frame = av.VideoFrame.from_image(image.new("RGB", (48, 32), (i * 18 + 7, 30, 230)))
            frame.pts = t
            frame.time_base = Fraction(1, 1000)
            src.mux(stream.encode(frame))
        src.mux(stream.encode(None))
    return path


@pytest.fixture
def pair(tmp_path):
    return [
        clip(tmp_path / "a & b.mkv", [100, 106, 113, 190, 1100, 2100]),
        clip(tmp_path / "wrist.mkv", [500, 507, 515, 598, 1600, 2700]),
    ]


def test_cli_preview_and_png_match_full_decode(tmp_path, pair, capsys):
    folder = tmp_path / "case"
    assert (
        main(
            [
                "video",
                *map(str, pair),
                "--at",
                "10ms",
                "--at",
                "0:00",
                "--at",
                "10ms",
                "--within",
                "4ms",
                "--sync-within",
                "1ms",
                "--out-dir",
                str(folder),
                "--json",
            ]
        )
        == 0
    )
    doc = json.loads(capsys.readouterr().out)
    assert json.loads((folder / "manifest.json").read_text()) == doc
    assert doc["alignment"] == "first_frames"
    first, zero, repeat = doc["snapshots"]
    assert first == repeat
    assert zero["span_ns"] == 0
    assert first["nearest_span_ns"] == 6 * MS
    assert first["span_ns"] == MS
    assert [m["pts"] for m in first["matches"]] == [106, 507]
    assert [m["nearest_pts"] for m in first["matches"]] == [113, 507]
    assert len(list(folder.glob("*.png"))) == 5
    other = first["matches"][0]
    assert other["nearest_file"] == "cam1-113.png"
    assert "Compare independent nearest" in (folder / "index.html").read_text()
    for match, path in zip(first["matches"], pair):
        chosen = folder / match["file"]
        assert sha256(chosen.read_bytes()).hexdigest() == match["png_sha256"]
        with av.open(str(path)) as src:
            expected = [f.to_image() for f in src.decode(video=0) if f.pts == match["pts"]]
        with image.open(chosen) as actual:
            assert actual.tobytes() == expected[0].tobytes()
    html = (folder / "index.html").read_text()
    assert "a &amp; b.mkv" in html and "assumed simultaneous" in html
    with pytest.raises(FileExistsError):
        snapshot_videos(pair, at_ns=[0], out_dir=folder)


def test_cli_dry_run_and_past(pair, capsys):
    assert main(["video", *map(str, pair), "--at", "0.01", "--past", "--within", "4ms"]) == 0
    text = capsys.readouterr().out
    assert "Dry run" in text and "PTS 106" in text and "-4 ms" in text
    assert main(["video", *map(str, pair), "--at", "1", "--within", "0", "--json"]) == 1
    assert "cam2" in json.loads(capsys.readouterr().err)["error"]


def test_one_mark_and_two_marks(pair, capsys):
    assert (
        main(
            [
                "video",
                *map(str, pair),
                "--align",
                "6ms",
                "7ms",
                "--at",
                "6ms",
                "--within",
                "0",
                "--json",
            ]
        )
        == 0
    )
    doc = json.loads(capsys.readouterr().out)
    assert doc["alignment"] == "one_event"
    assert doc["videos"]["cam2"]["clock_shift_ns"] == "-1000000"
    assert doc["snapshots"][0]["span_ns"] == 0
    report = snapshot_videos(
        pair,
        at_ns=[2_000 * MS],
        within_ns=0,
        align_ns=[[0, 0], [1_000 * MS, 1_100 * MS]],
    )
    right = report["snapshots"][0]["matches"][1]
    assert report["videos"]["cam2"]["clock_scale"] == "10/11"
    assert right["time_ns"] == 2000 * MS and right["elapsed_ns"] == 2200 * MS


def test_sparse_seek_and_frame_reordering(tmp_path):
    pts = [134, 147, 212, 280, 1087, 2555, 2890, 3210, 4480]
    path = clip(tmp_path / "variable.mp4", pts, "mpeg4")
    times = [(t - pts[0]) * MS for t in pts]
    queries = [times[i] for i in (8, 0, 5, 7, 2, 0)]
    doc = snapshot_videos(path, at_ns=queries, within_ns=0)
    assert [s["matches"][0]["elapsed_ns"] for s in doc["snapshots"]] == queries
    assert all("file" not in s["matches"][0] for s in doc["snapshots"])


def test_missing_or_failed_seek_scans_from_start(pair, monkeypatch):
    def fail(*args, **kwargs):
        raise av.error.InvalidDataError(-1, "no usable seek index")

    monkeypatch.setattr("bagframe.video._Reader._seek_keyframe", fail)
    doc = snapshot_videos(pair[0], at_ns=[2_000 * MS], within_ns=0)
    assert doc["snapshots"][0]["matches"][0]["pts"] == 2100


def test_invalid_batch_no_partial_output(tmp_path, pair):
    folder = tmp_path / "case"
    with pytest.raises(NoMatch, match="smallest available span"):
        snapshot_videos(
            pair, at_ns=[0, 10 * MS], out_dir=folder, within_ns=4 * MS, sync_within_ns=0
        )
    assert not folder.exists()
    with pytest.raises(ValueError, match="local video"):
        snapshot_videos("https://invalid.example/", at_ns=[0])
    for invalid in ([[0]], [[0, 0], [2, 0]], [[1, 1]] * 3, [[0, -1]]):
        with pytest.raises(ValueError):
            snapshot_videos(pair, at_ns=[0], align_ns=invalid)


def test_optional_gaps_never_relax_bounds(tmp_path, pair, capsys):
    folder = tmp_path / "review"
    assert (
        main(
            [
                "video",
                *map(str, pair),
                "--at",
                "0",
                "--at",
                "10ms",
                "--at",
                "2.2",
                "--at",
                "0",
                "--within",
                "4ms",
                "--sync-within",
                "0",
                "--allow-gaps",
                "--out-dir",
                str(folder),
                "--json",
            ]
        )
        == 0
    )
    rows = json.loads(capsys.readouterr().out)["snapshots"]
    assert [r["status"] for r in rows] == ["selected", "missing", "missing", "selected"]
    assert "smallest available span" in rows[1]["reason"]
    assert "cam1" in rows[2]["reason"]
    assert (folder / "index.html").read_text().count("No match") == 2
    assert len(list(folder.glob("*.png"))) == 2
    with pytest.raises(ValueError, match="local video"):
        snapshot_videos(tmp_path / "missing", at_ns=[0], allow_gaps=True)


def test_portable_report_embeds_images_and_manifest(tmp_path, pair, capsys):
    import base64
    import re

    target = tmp_path / "review.html"
    assert (
        main(
            [
                "video",
                *map(str, pair),
                "--at",
                "10ms",
                "--sync-within",
                "1ms",
                "--html",
                str(target),
                "--json",
            ]
        )
        == 0
    )
    expected = json.loads(capsys.readouterr().out)
    html = target.read_text()
    assert "img-src data:" in html
    data = re.search('data:application/json;base64,([^"]+)', html)[1]
    assert json.loads(base64.b64decode(data)) == expected
    images = re.findall('data:image/png;base64,([^"]+)', html)
    assert len(images) == 3
    assert all(base64.b64decode(im).startswith(b"\x89PNG") for im in images)
    assert not list(tmp_path.glob("*.png"))
    with pytest.raises(FileExistsError):
        snapshot_videos(pair, at_ns=[0], html=target)
    with pytest.raises(ValueError, match="either"):
        snapshot_videos(pair, at_ns=[0], html=target, out_dir=tmp_path)
    with pytest.raises(NoMatch):
        snapshot_videos(pair, at_ns=[0, 9999 * MS], html=tmp_path / "bad.html")
    assert not (tmp_path / "bad.html").exists()
