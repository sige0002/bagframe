"""Local review pages for MCAP clips and video frames."""

from __future__ import annotations

import json
import struct
import zlib
from base64 import b64encode
from html import escape

from mcap.reader import make_reader

from . import cdr

_PAGE = """<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; img-src 'self'; style-src 'unsafe-inline'; base-uri 'none'">
<title>Bagframe · Snapshot review</title>
<style>
*{box-sizing:border-box}
body{margin:0 auto;padding:1.5rem;max-width:1160px;background:#f5f6f4;color:#152f3b;
 font:16px/1.5 system-ui,sans-serif}
header,section{padding-block:1rem}
h1,h2,h3,p{margin:.4rem 0}
header,h2{letter-spacing:-.02em}
h2{overflow-wrap:anywhere}
header p,p,small{color:#395265}
a{color:#006951;text-underline-offset:.2em}
section{border-top:2px solid #b9c8c8;scroll-margin-top:1rem;margin-bottom:2.5rem}
nav,.line{display:flex;align-items:center;gap:1rem;flex-wrap:wrap;justify-content:space-between}
nav{justify-content:start}
.pill{display:inline-block;border-radius:.4rem;padding:.4rem .8rem;background:#006951;
 color:#fff;text-decoration:none;font-weight:600}
.grid{display:grid;gap:1rem;grid-template-columns:repeat(auto-fit,minmax(min(100%,245px),1fr))}
figure,details,.stats{background:#fff;margin:1rem 0 0;padding:.8rem;border-radius:.6rem;
 border:1px solid #d1ddda;min-width:0}
img{width:100%;height:auto;display:block;border-radius:.3rem}
figcaption{padding-top:.55rem}
code,td,th{font:14px/1.5 ui-monospace,monospace;font-variant-numeric:tabular-nums}
code{overflow-wrap:anywhere}
figcaption code{font-size:13px}
.scroll{overflow:auto}
table{border-collapse:collapse;width:100%}
th,td{padding:.45rem .5rem;text-align:right;border-bottom:1px solid #e2e7e4;white-space:nowrap}
th{font-weight:bold;color:#395265}
th:first-child,td:first-child{text-align:left}
summary{cursor:pointer;font-weight:600}
.warn{color:#8f4000}
@media(min-width:621px) and (max-width:1080px){.grid{grid-template-columns:repeat(2,minmax(0,1fr))}}
@media(max-width:620px){body{padding:.75rem;font-size:15px}nav{gap:.6rem}}
</style>
<body>"""

_HEAD = (
    _PAGE
    + """
<header><div class="line"><strong>Bagframe</strong><a href="manifest.json">JSON manifest</a></div>
<h1>Snapshot review</h1>
<p>Times come from the recording. A log timestamp does not establish when the controller
received a message. Header stamps can use a different clock.</p></header>"""
)

_NUMERIC = {
    f"std_msgs/{kind}{suffix}"
    for kind in ("Float32", "Float64", "Int32")
    for suffix in ("", "MultiArray")
}


def _number(x):
    return "—" if x is None else format(x, ".8g")


def _ms(ns, signed=False):
    sign = "-" if ns < 0 else "+" if signed and ns else ""
    whole, frac = divmod(abs(ns), 1_000_000)
    precision = f"{whole}.{frac:06}".rstrip("0").rstrip(".")
    return f"{sign}{precision} ms"


def _png(data):
    """Write 8-bit ROS Image pixels losslessly with PNG row filter zero."""
    raw = cdr.raw_image(data)
    if raw is None:
        return None
    width, height, step, channels, bgr, pixels = raw

    def chunk(kind, payload):
        crc = zlib.crc32(payload, zlib.crc32(kind))
        return struct.pack(">I", len(payload)) + kind + payload + struct.pack(">I", crc)

    color = {1: 0, 3: 2, 4: 6}[channels]
    header = struct.pack(">IIBBBBB", width, height, 8, color, 0, 0, 0)
    compressor = zlib.compressobj(level=1)
    body = bytearray()
    for start in range(0, len(pixels), step):
        row = bytearray(pixels[start : start + width * channels])
        if bgr:
            row[0::channels], row[2::channels] = row[2::channels], row[0::channels]
        body.extend(compressor.compress(b"\0" + row))
    body.extend(compressor.flush())
    return "png", b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) + chunk(b"IDAT", body) + chunk(
        b"IEND", b""
    )


def _joint_comparison(joints, by_topic):
    """Line up a JointState anchor and observations by name, never by column index."""
    anchor = next((k for k in joints if by_topic[k]["anchor_frame"] is not None), None)
    if anchor is None:
        return ""
    reference = {name: p for name, p, _, _ in joints[anchor]}
    if len(reference) != len(joints[anchor]) or None in reference.values():
        return ""
    comparisons = []
    for topic, entries in joints.items():
        if topic == anchor or len(entries) != len(reference):
            continue
        current = {name: p for name, p, _, _ in entries}
        if current.keys() != reference.keys() or None in current.values():
            continue
        rows = "".join(
            f"<tr><td>{escape(name)}</td><td>{_number(current[name])}</td>"
            f"<td>{_number(p)}</td><td>{_number(p - current[name])}</td></tr>"
            for name, p in reference.items()
        )
        comparisons.append(
            '<div class="stats"><b>Joint positions</b>'
            f"<p><code>{escape(topic)}</code> and anchor <code>{escape(anchor)}</code>. "
            "Raw values at their own timestamps. Check units before comparing.</p>"
            '<div class="scroll"><table><tr><th>Joint</th><th>Observation</th>'
            f"<th>Anchor</th><th>Anchor − obs.</th></tr>{rows}</table></div></div>"
        )
    return "".join(comparisons)


def _panels(stage, clip):
    """Use local, generated filenames only. Never interpolate a topic into a path."""
    pictures, values, joints = {}, [], {}
    by_topic = {m["topic"]: m for m in clip["report"]["matches"]}
    with (stage / clip["file"]).open("rb") as f:
        reader = make_reader(f, validate_crcs=True)
        for i, (schema, ch, msg) in enumerate(reader.iter_messages(), 1):
            if ch.topic not in by_topic:
                continue
            label = "<code>" + escape(ch.topic).replace("/", "/<wbr>") + "</code>"
            name = schema.name.replace("/msg/", "/")
            try:
                if name in ("sensor_msgs/CompressedImage", "sensor_msgs/Image"):
                    image = (
                        _png(msg.data)
                        if name == "sensor_msgs/Image"
                        else cdr.compressed_image(msg.data)
                    )
                    if image is None:
                        values.append(
                            f"<p>{label} · Image format unavailable. See the MCAP.</p>"
                        )
                        continue
                    ext, payload = image
                    path = f"{clip['file'][:-5]}-{i:02d}.{ext}"
                    with (stage / path).open("xb") as dst:
                        dst.write(payload)
                    match = by_topic[ch.topic]
                    clip.setdefault("images", {})[ch.topic] = path
                    pictures[ch.topic] = (
                        f'<figure><a href="{path}"><img src="{path}" loading="lazy" '
                        f'alt="{escape(ch.topic)}"></a><figcaption>{label}<br>'
                        f"<small>{match['clock']} Δ {_ms(match['delta_ns'], True)}</small>"
                        "</figcaption></figure>"
                    )
                elif name == "sensor_msgs/JointState":
                    entries = list(cdr.joint_values(msg.data))
                    joints[ch.topic] = entries
                    rows = "".join(
                        f"<tr><td>{escape(joint)}</td><td>{_number(p)}</td>"
                        f"<td>{_number(v)}</td><td>{_number(e)}</td></tr>"
                        for joint, p, v, e in entries
                    )
                    values.append(
                        f'<details><summary>{label}</summary><div class="scroll"><table>'
                        "<tr><th>Joint</th><th>Position</th><th>Velocity</th><th>Effort</th></tr>"
                        f"{rows}</table></div></details>"
                    )
                elif name in _NUMERIC:
                    vec = cdr.numeric_values(msg.data, name)
                    values.append(
                        f'<div class="stats">{label}<br><code>'
                        f"{', '.join(map(_number, vec))}</code></div>"
                    )
            except ValueError:
                values.append(f"<p>{label} · Values unavailable. See the MCAP.</p>")
    gallery = "".join(pictures[t] for t in sorted(pictures))
    comparison = _joint_comparison(joints, by_topic)
    panels = "".join(values)
    if not comparison:
        panels = panels.replace("<details>", "<details open>")
    return '<div class="grid">' + gallery + "</div>" + comparison + panels


def _section(stage, selector, i, clip, total):
    mode = clip["report"]["selection"]
    matches = clip["report"]["matches"]
    first = matches[0]
    title = f"{first['clock']} {first['requested_ns']} ns"
    if selector == "frame":
        anchor = next(m for m in matches if m["anchor_frame"] is not None)
        title = f"{escape(anchor['topic'])} #{anchor['anchor_frame']}"
    if selector == "at_offset_ns":
        sec, nanos = divmod(clip["selection_ns"], 10**9)
        title = f"+{sec}.{nanos:09d}".rstrip("0").rstrip(".") + " s"
    prev = f'<a href="#s{i - 1}">Previous</a>' if i > 1 else ""
    nxt = f'<a href="#s{i + 1}">Next</a>' if i < total else ""
    yield (
        f'<section id="s{i}"><div class="line"><h2>{title}</h2>'
        f"<nav>{i} / {total} {prev}{nxt}"
        f'<a class="pill" href="{clip["file"]}" download>{clip["file"]}</a></nav></div>'
    )
    yield (
        f"<p>{mode['mode']} · {len(matches) - int(selector == 'frame')} observation topics · "
        f"log span {_ms(mode['log_span_ns'])}"
    )
    if mode["stamp_span_ns"] is not None:
        yield f" · header span {_ms(mode['stamp_span_ns'])}"
    if mode["sync_within_ns"] is not None:
        yield f" (limit {_ms(mode['sync_within_ns'])})"
    if mode["max_stamp_age_ns"] is not None:
        yield f" · header age limit {_ms(mode['max_stamp_age_ns'])}"
    yield "</p>"
    if mode["query_minus_oldest_stamp_ns"] is not None:
        yield (
            f"<p>Query − oldest observation header "
            f"<b>{_ms(mode['query_minus_oldest_stamp_ns'], True)}</b>. "
            "Interpret as age only with a shared clock.</p>"
        )
    if n := mode["tf_logged_after_query"]:
        yield f'<p class="warn">Offline lookup includes {n} TF messages logged after the query.</p>'
    if topics := mode["same_log_as_anchor"]:
        yield (
            '<p class="warn">Same log time as anchor. Availability at the controller '
            f"is unknown for <code>{escape(', '.join(topics))}</code>.</p>"
        )
    if topics := mode["headers_after_query"]:
        yield (
            '<p class="warn">Header later than query. Check the clocks for '
            f"<code>{escape(', '.join(topics))}</code>.</p>"
        )
    yield _panels(stage, clip)
    yield (
        f'<div class="stats"><b>Requested {first["clock"]} time</b> '
        f'<code>{first["requested_ns"]} ns</code><div class="scroll"><table>'
        f"<tr><th>Topic</th><th>{first['clock']} Δ (ns)</th>"
        "<th>Header − query (ms)</th><th>Log (ns)</th><th>Header (ns)</th>"
        "<th>Publish (ns)</th></tr>"
    )
    for m in matches:
        stamp = m["stamp_ns"] if m["stamp_ns"] is not None else "—"
        delta = _ms(m["stamp_ns"] - m["requested_ns"], True) if m["stamp_ns"] else "—"
        role = " (anchor)" if m["anchor_frame"] is not None else ""
        yield (
            f"<tr><td>{escape(m['topic'])}{role}</td><td>{m['delta_ns']:+,}</td>"
            f"<td>{delta}</td><td>{m['log_ns']}</td><td>{stamp}</td><td>{m['publish_ns']}</td></tr>"
        )
    yield "</table></div></div></section>"


def review(stage, summary):
    summary["preview"] = "index.html"
    with (stage / "index.html").open("x", encoding="utf8") as out:
        print(_HEAD, file=out)
        for i, clip in enumerate(summary["clips"], 1):
            for part in _section(stage, summary["selector"], i, clip, len(summary["clips"])):
                print(part, file=out)
        print("</body></html>", file=out)


def _frame_plot(matches, width):
    if not width or len(matches) < 2:
        return ""
    parts = [
        (
            '<div class="plot"><small>Offsets · solid = selected · ring = independent nearest '
            "· center = request</small>"
        )
    ]
    for match in matches:
        parts.append(
            f'<div class="offset"><code>{match["camera"]}</code>'
            '<div class="track" aria-hidden="true">'
        )
        for kind, field in (("other", "nearest_delta_ns"), ("chosen", "delta_ns")):
            if kind == "other" and match["pts"] == match["nearest_pts"]:
                continue
            x = 50 + 50 * match[field] / width
            parts.append(f'<i class="{kind}" style="left:{x:.4f}%"></i>')
        parts.append(f"</div><code>{_ms(match['delta_ns'], True)}</code></div>")
    return "".join(parts) + "</div>"


_VIDEO_STYLE = """
<style>
.plot{margin-top:.8rem;background:#fff;border:1px solid #d1ddda;border-radius:.6rem;
 padding:.45rem .85rem .7rem}
.offset{display:grid;grid-template-columns:4rem minmax(0,1fr) 9rem;
 align-items:center;gap:1rem;margin-top:.25rem}
.offset code:last-child{text-align:right}
.track{height:1rem;background:linear-gradient(transparent 45%,#cbd7d4 45% 55%,transparent 55%);
 position:relative}
.track::before{content:'';position:absolute;left:50%;height:100%;border-left:1px dashed #8f4000}
.track i{position:absolute;top:50%;transform:translate(-50%,-50%);width:.8rem;height:.8rem;
 border-radius:50%;border:2px solid #006951;background:#fff}
.track .chosen{background:#006951}
@media(max-width:620px){.offset{grid-template-columns:2.7rem minmax(0,1fr) 7rem;gap:.65rem}
.offset code{font-size:12px}}
</style>"""


def video_review(stage, report, inline=False):
    """Show the clock assumptions, signed differences and actual alternative frames."""
    head = _PAGE.replace("<body>", _VIDEO_STYLE + "\n<body>")
    manifest = "manifest.json"
    if inline:
        head = head.replace("img-src 'self'", "img-src data:")
        data = json.dumps(report, indent=2).encode()
        manifest = "data:application/json;base64," + b64encode(data).decode("ascii")

    def picture(filename, label):
        if inline:
            data = b64encode((stage / filename).read_bytes()).decode("ascii")
            return f'<img src="data:image/png;base64,{data}" alt="{escape(label)}">'
        return (
            f'<a href="{filename}"><img src="{filename}" '
            f'loading="lazy" alt="{escape(label)}"></a>'
        )

    lines = [
        head,
        (
            '<header><div class="line"><strong>Bagframe</strong>'
            f'<a href="{manifest}" download="manifest.json">Download JSON</a></div>'
        ),
        "<h1>Video snapshots</h1>",
        "<p>Times start at each file’s first frame. Sensor capture times are unknown.</p>",
    ]
    if len(report["videos"]) > 1:
        if report["align_ns"]:
            for i, row in enumerate(report["align_ns"], 1):
                times = " · ".join(f"cam{j} {_ms(t)}" for j, t in enumerate(row, 1))
                lines.append(f"<p>Shared event {i} · {times}</p>")
            if len(report["align_ns"]) == 2:
                lines.append(
                    "<p>Constant clock drift assumed, including outside these events.</p>"
                )
        else:
            lines.append('<p class="warn">First frames assumed simultaneous.</p>')
    mode = "Earlier or equal" if report["past"] else "Either side"
    limit = report["sync_within_ns"]
    constraint = f" · span ≤ {_ms(limit)}" if limit is not None else ""
    lines.append(
        f"<p>Reference cam1 · {mode} · within {_ms(report['within_ns'])}{constraint}</p></header>"
    )
    for i, snapshot in enumerate(report["snapshots"], 1):
        t = snapshot["requested_ns"]
        playhead = f"{t // 10**9}.{t % 10**9:09}".rstrip("0").rstrip(".")
        lines.append(
            f'<section id="moment-{i}"><div class="line"><h2>#{i} · {playhead} s</h2><nav>'
        )
        if i > 1:
            lines.append(f'<a href="#moment-{i - 1}">Previous</a>')
        if i < len(report["snapshots"]):
            lines.append(f'<a href="#moment-{i + 1}">Next</a>')
        lines.append("</nav></div>")
        if snapshot["status"] == "missing":
            lines.append(
                f'<p class="warn">No match · {escape(snapshot["reason"])}</p></section>'
            )
            continue
        lines.append(
            f"<p>Selected span <strong>{_ms(snapshot['span_ns'])}</strong>"
            f" · Independent nearest {_ms(snapshot['nearest_span_ns'])}</p>"
        )
        lines.append(_frame_plot(snapshot["matches"], report["within_ns"]))
        lines.append('<div class="grid">')
        for m in snapshot["matches"]:
            key = m["camera"]
            name = report["videos"][key]["name"]
            delta = _ms(m["delta_ns"], True)
            image = picture(m["file"], f"{name} at PTS {m['pts']}")
            alternative = ""
            if "nearest_file" in m:
                nearest = picture(
                    m["nearest_file"], f"Nearest {name} at PTS {m['nearest_pts']}"
                )
                alternative = (
                    "<details><summary>Compare independent nearest "
                    f"{_ms(m['nearest_delta_ns'], True)}</summary>{nearest}</details>"
                )
            lines.append(
                f"<figure>{image}<figcaption>"
                f"<strong>{key} · {delta}</strong> · <code>{escape(name)}</code><br>"
                f"<small>Local {_ms(m['elapsed_ns'])} · PTS {m['pts']}</small>"
                f"</figcaption>{alternative}</figure>"
            )
        lines.append("</div></section>")
    lines.append("</body></html>")
    (stage / "index.html").write_text("\n".join(lines), encoding="utf-8")
