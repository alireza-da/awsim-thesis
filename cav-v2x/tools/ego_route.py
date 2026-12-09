#!/usr/bin/env python3
"""Lanelet ids of the route the ego actually drove in a bag, for ego_app's
`route_lanelets` parameter.

Record one run with the ego driving its route, then:

    ./dev.sh python3 tools/ego_route.py bags/<run>

and paste the printed list into config/testbed.yaml under ego_app.
"""
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from cav_v2x.actors import KIND_EGO, actor_from_tracked_object, station_id
from cav_v2x.lanemap import LaneMap, track_paths

TOPIC = "/awsim/ground_truth/actors"


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name == TOPIC}
    r.set_filter(rosbag2_py.StorageFilter(topics=[TOPIC]))
    ego, track = station_id(KIND_EGO, 0), []
    while r.has_next():
        _, data, _ = r.read_next()
        m = deserialize_message(data, types[TOPIC])
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        for o in m.objects:
            a = actor_from_tracked_object(o, t)
            if a.station_id == ego:
                track.append((t, a.x, a.y, a.heading, a.speed))
    if not track:
        sys.exit("no ego samples in the bag")

    lm = LaneMap()
    paths = track_paths(lm, track)
    print(f"{len(track)} ego samples, {len(paths)} path segment(s)")
    for p in paths:
        length = sum(lm.lanes[l].length for l in p.lanes)
        print(f"  {len(p.samples)} samples, {len(p.lanes)} lanelets, {length:.0f} m")
        print(f"    route_lanelets: {p.lanes}")
    if len(paths) > 1:
        print("more than one segment: the ego left the lane graph somewhere (lane change, lost match). "
              "Check before concatenating.")


if __name__ == "__main__":
    main()
