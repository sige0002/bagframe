"""Read a few known CDR layouts. Never execute a bag's schema."""

from __future__ import annotations

import math
import struct
from typing import NamedTuple


class Transform(NamedTuple):
    stamp: int
    parent: str
    child: str
    pose: tuple[float, ...]


def name(value: str) -> str:
    if not value or value == "NO_PARENT" or value.startswith("/") or "\0" in value:
        raise ValueError(
            f"Invalid TF frame ID {value!r}. Use a nonempty ID without a leading slash"
        )
    return value


class _Reader:
    def __init__(self, data):
        enc = bytes(data[:2])
        if enc not in (b"\0\0", b"\0\1") or len(data) < 4:
            raise ValueError("Expected a ROS 2 plain CDR v1 payload")
        self.order = ">" if enc[1] == 0 else "<"
        self.pos = 0
        self.data = memoryview(data)[4:]

    def unpack(self, fmt, alignment=4):
        start = (self.pos + alignment - 1) & -alignment
        fmt = self.order + fmt
        self.pos = start + struct.calcsize(fmt)
        if self.pos > len(self.data):
            raise ValueError("Truncated CDR field")
        return struct.unpack_from(fmt, self.data, start)

    def string(self):
        (size,) = self.unpack("I")
        start = self.pos
        self.pos += size
        if not size or self.pos > len(self.data) or self.data[self.pos - 1] != 0:
            raise ValueError("Invalid CDR frame string")
        return bytes(self.data[start : self.pos - 1]).decode("utf8")

    def header(self):
        sec, ns = self.unpack("iI")
        if ns >= 1_000_000_000:
            raise ValueError("Invalid header.stamp.nanosec")
        return sec * 1_000_000_000 + ns, self.string()


def raw_header(data) -> tuple[int, str]:
    """Read a declared ROS Header. A JointState can legitimately have no frame ID."""
    return _Reader(data).header()


def header(data) -> tuple[int, str]:
    stamp, frame = raw_header(data)
    if stamp <= 0:
        raise ValueError("Need a positive header.stamp. A zero lookup requests the latest TF")
    return stamp, name(frame)


def transforms(data):
    r = _Reader(data)
    (size,) = r.unpack("I")
    for _ in range(size):
        stamp, parent = r.header()
        # BufferCore strips a slash when *inserting* a transform, not on queries.
        parent = name(parent.removeprefix("/"))
        child = name(r.string().removeprefix("/"))
        pose = r.unpack("7d", 8)
        if parent == child or not all(map(math.isfinite, pose)):
            raise ValueError(f"Invalid transform {parent} <- {child}")
        if abs(sum(x * x for x in pose[3:]) - 1.0) >= 0.01:
            raise ValueError(f"Invalid quaternion for {child}")
        yield Transform(stamp, parent, child, pose)
    if len(r.data) - r.pos > 3:
        raise ValueError("Unexpected trailing TFMessage fields")


def laser_span(data) -> int:
    """Time through the last LaserScan ray, rounded up to a nanosecond."""
    r = _Reader(data)
    r.header()
    _, _, _, increment, _, _, _, count = r.unpack("7fI")
    if not count or not math.isfinite(increment) or increment < 0:
        raise ValueError("Invalid LaserScan range count or time_increment")
    if count > 1 and not increment:
        raise ValueError("LaserScan has no timing for individual rays")
    r.pos += count * 4
    (intensities,) = r.unpack("I")
    if not 0 <= len(r.data) - r.pos - intensities * 4 <= 3:
        raise ValueError("Invalid LaserScan intensity data")
    num, den = increment.as_integer_ratio()
    return ((count - 1) * num * 1_000_000_000 + den - 1) // den


def compressed_image(data) -> tuple[str, bytes] | None:
    """Return the original JPEG/PNG byte array for the optional offline preview."""
    r = _Reader(data)
    r.header()
    encoding = r.string()
    if "compressedDepth" in encoding:
        return None
    (n,) = r.unpack("I")
    if not 0 <= len(r.data) - r.pos - n <= 3:
        raise ValueError("Invalid CompressedImage length")
    image = bytes(r.data[r.pos : r.pos + n])
    if image.startswith(b"\xff\xd8\xff"):
        return "jpg", image
    if image.startswith(b"\x89PNG\r\n\x1a\n"):
        return "png", image
    return None


def raw_image(data):
    """Return 8-bit Image fields and padded rows without changing the original bytes."""
    r = _Reader(data)
    r.header()
    height, width = r.unpack("2I")
    encoding = r.string()
    r.unpack("B", 1)  # Endianness does not affect single-byte components.
    step, n = r.unpack("2I")
    channels = {"mono8": 1, "rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}.get(encoding)
    if not channels:
        return None
    if (
        not height
        or not width
        or step < width * channels
        or n != height * step
        or not 0 <= len(r.data) - r.pos - n <= 3
    ):
        raise ValueError("Invalid Image dimensions or stride")
    return width, height, step, channels, encoding.startswith("bgr"), r.data[r.pos : r.pos + n]


def joint_values(data):
    """Read named JointState values for display only."""
    r = _Reader(data)
    r.header()
    (count,) = r.unpack("I")
    if not 0 < count <= 1024:
        raise ValueError("Expected 1–1024 joint names for preview")
    names = [r.string() for _ in range(count)]
    fields = []
    for _ in range(3):
        (n,) = r.unpack("I")
        if n not in (0, count):
            raise ValueError("Inconsistent JointState length")
        fields.append(r.unpack(f"{n}d", 8) if n else [None] * count)
    if len(r.data) - r.pos > 3:
        raise ValueError("Unexpected trailing JointState fields")
    return zip(names, *fields)


def numeric_values(data, schema):
    """A few common scalar topics and flat, unlabelled command arrays."""
    r = _Reader(data)
    kind = schema.removeprefix("std_msgs/")
    fmt = {"Float64": "d", "Float32": "f", "Int32": "i"}[kind.removesuffix("MultiArray")]
    n = 1
    if kind.endswith("MultiArray"):
        dimensions, offset, n = r.unpack("3I")
        if dimensions or offset or not 0 < n <= 1024:
            raise ValueError("Preview supports only flat arrays of 1–1024 values")
    values = r.unpack(f"{n}{fmt}", struct.calcsize(fmt))
    if len(r.data) - r.pos > 3:
        raise ValueError("Unexpected trailing numeric fields")
    return values
