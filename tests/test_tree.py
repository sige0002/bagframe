import struct

import pytest

from bagframe import MissingTransform
from bagframe.cdr import Transform, header, transforms
from bagframe.tree import Tree


def link(parent="a", child="b", stamp=10, x=0):
    return Transform(stamp, parent, child, (x, 0, 0, 0, 0, 0, 1))


@pytest.mark.parametrize(
    "case", ["cycle", "multiple", "same_time", "static_dynamic", "static_change"]
)
def test_conflicts(case):
    t = Tree()
    t.add(link(), case.startswith("static"), 0)
    with pytest.raises(MissingTransform):
        t.add(
            {
                "cycle": link("b", "a"),
                "multiple": link("c"),
                "same_time": link(x=2),
                "static_dynamic": link(),
                "static_change": link(stamp=20, x=2),
            }[case],
            case == "static_change",
            1,
        )
        t.seal()
        t.required("b", "a", 10)


def test_earliest_and_latest():
    t = Tree()
    for i, v in enumerate([10, 5, 20, 5]):
        t.add(link(stamp=v), False, i)
    t.seal()
    assert t.required("a", "b", 5) == {1}
    assert t.required("a", "b", 20) == {2}
    assert t.required("a", "b", 6) == {1, 0}
    with pytest.raises(MissingTransform):
        t.required("b", "a", 4)


def test_big_endian():
    assert header(b"\0" * 4 + struct.pack(">iII", 12, 123, 2) + b"x\0") == (12000000123, "x")


@pytest.mark.parametrize(
    "data", [b"", b"\0\x07\0\0", b"\0" * 5, b"\0" * 7 + b"\x01", b"\0" * 12]
)
def test_bad_tf(data):
    with pytest.raises(ValueError):
        list(transforms(data))


def test_siblings_keep_common_ancestors_available_at_query_time():
    t = Tree()
    for i, v in enumerate(
        [link("a", "b", x=1e16), link("b", "c"), link("b", "d"), link("r", "a", stamp=20)]
    ):
        t.add(v, False, i)
    t.seal()
    assert t.required("c", "d", 10) == {0, 1, 2}
    assert t.required("d", "b", 10) == {2}
    assert t.required("b", "d", 10) == {2}


def test_window_retains_nearest_brackets_in_unsorted_logs():
    t = Tree((10, 20))
    for i, stamp in enumerate([1, 40, 30, 2, 35, 0, 25, 15, 9, 8, 21, 23]):
        t.add(link(stamp=stamp), False, i)
    t.seal()
    assert t.links["b"].stamps == [9, 15, 21]
    assert t.required("b", "a", 10) == {8, 7}
    assert t.required("b", "a", 20) == {7, 10}


def test_interval_keeps_interior_and_partial_shared_chain():
    t = Tree()
    for i, tick in enumerate([10, 15, 20, 30, 50]):
        t.add(link(stamp=tick), False, i)
    t.add(link("b", "c"), True, 5)
    t.add(link("b", "d"), True, 6)
    t.seal()
    assert t.required("a", "b", 11, 42) == set(range(5))
    assert t.required("c", "d", 1, 60) == set(range(7))
    assert t.required("c", "d", 11, 19) == {0, 1, 2, 5, 6}
    with pytest.raises(ValueError, match="backwards"):
        t.required("a", "b", 50, 10)
