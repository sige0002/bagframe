"""Feed original, ordered header stamps to ROS 2 Python message_filters."""

import json
import sys
from types import SimpleNamespace

from message_filters import ApproximateTimeSynchronizer, SimpleFilter
from rclpy.time import Time

events, num_topics, limit_ns = json.load(sys.stdin)
filters = [SimpleFilter() for _ in range(num_topics)]
# Jazzy uses a strict '< slop' test. Add one nanosecond for an inclusive bound.
sync = ApproximateTimeSynchronizer(filters, queue_size=100, slop=(limit_ns + 1) / 1e9)
assert sync.slop.nanoseconds == limit_ns + 1
groups = []
sync.registerCallback(lambda *msgs: groups.append([m.index for m in msgs]))
for i, (topic, stamp) in enumerate(events):
    header = SimpleNamespace(stamp=Time(nanoseconds=stamp))
    filters[topic].signalMessage(SimpleNamespace(header=header, index=i))
json.dump(groups, sys.stdout)
