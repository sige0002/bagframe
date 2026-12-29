import itertools
import random

import pytest

from bagframe import NoMatch, Timeline


def test_another_sample_fits():
    streams = {"wrist": [6, 13], "table": [7, 15], "arm": [5, 6, 9, 12]}
    line = Timeline(streams)
    assert line.at(10).span_ns == 6
    fit = line.at(10, within_ns=4, sync_within_ns=2)
    assert fit.span_ns == 1
    assert fit.nearest_span_ns == 6
    assert [(m.index, m.nearest_index) for m in fit.matches] == [(0, 1), (0, 0), (1, 2)]
    with pytest.raises(NoMatch, match="smallest available span is 1 ns"):
        line.at(10, within_ns=4, sync_within_ns=0)
    with pytest.raises(NoMatch, match="wrist"):
        line.at(10, within_ns=3, past=True)


def test_whole_ns_no_interpolation():
    base = 1_752_900_000_000_000_000
    line = Timeline({"camera": [base - 1, base - 1, base + 1]})
    assert line.at(base, within_ns=1).matches[0].index == 0
    assert line.at(base - 1, within_ns=0).matches[0].delta_ns == 0
    assert line.at(base + 1, within_ns=0).matches[0].index == 2
    with pytest.raises(NoMatch):
        line.at(base, within_ns=0)


@pytest.mark.parametrize("streams", [{}, {"": [0]}, {"s": [1, 0]}, {"s": [True]}, {"s": [0.1]}])
def test_bad_streams(streams):
    with pytest.raises((ValueError, TypeError)):
        Timeline(streams)


def test_bad_bounds():
    for kwargs in ({"past": 1}, {"within_ns": -1}, {"sync_within_ns": -1}, {"within_ns": 1.0}):
        with pytest.raises((ValueError, TypeError)):
            Timeline({"arm": [0]}).at(0, **kwargs)
    with pytest.raises(NoMatch):
        Timeline({"arm": []}).at(0)


def test_exhaustive_random_order_ties_duplicates_and_gaps():
    rng = random.Random(836)
    for _ in range(1500):
        streams = {
            f"s{i}": sorted(rng.choices(range(-6, 7), k=rng.randint(1, 5)))
            for i in range(rng.randint(1, 4))
        }
        t, width, sync = rng.randrange(-5, 6), rng.randrange(0, 10), rng.randrange(0, 10)
        past = rng.choice([True, False])
        line = Timeline(streams)
        groups = [
            row
            for row in itertools.product(*streams.values())
            if min(row) >= t - width
            and max(row) <= (t if past else t + width)
            and max(row) - min(row) <= sync
        ]

        def rank(row, t=t):
            return (
                max(abs(x - t) for x in row),
                max(row) - min(row),
                min(row),
                tuple((abs(x - t), x) for x in row),
            )

        if groups:
            result = line.at(t, within_ns=width, sync_within_ns=sync, past=past)
            assert tuple(s.time_ns for s in result.matches) == min(groups, key=rank)
            assert all(streams[s.source].index(s.time_ns) == s.index for s in result.matches)
        else:
            with pytest.raises(NoMatch):
                line.at(t, within_ns=width, sync_within_ns=sync, past=past)


def test_seconds_direct_and_sub_ns_ties():
    line = Timeline.from_seconds({"left": [0.006, 0.013], "right": [0.007, 0.015]})
    moment = line.at_seconds(0.010, within=0.004, sync_within=0.002)
    assert [m.index for m in moment.matches] == [0, 0]
    assert moment.span_ns == 1_000_000
    epoch = Timeline.from_seconds({"cam": ["1779017319.0473615755"]})
    assert epoch.at(1779017319047361576, within_ns=0).matches[0].delta_ns == 0
    for invalid in (float("nan"), float("inf"), "bad", True):
        with pytest.raises(ValueError):
            Timeline.from_seconds({"cam": [invalid]})
    with pytest.raises(ValueError):
        line.at_seconds(0, within=-1e-10)
