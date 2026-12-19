"""The committed reference map must fit the patrol world and the patrol route.

The anomaly detector treats everything that is not on maps/aws_warehouse.pgm as new, so a
map in the wrong frame (e.g. a SLAM map that starts at the spawn pose) or a waypoint inside
a shelf breaks the whole patrol. Pure Python: no ROS, OpenCV or Gazebo needed.
"""

import math
import re
from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parent.parent
FOOTPRINT_HALF_WIDTH = 0.28   # config/nav2_ackermann_params.yaml footprint
MIN_CLEARANCE = 0.45          # half width + margin, at every waypoint


def _load_map():
    meta = yaml.safe_load((PKG / 'maps' / 'aws_warehouse.yaml').read_text())
    raw = (PKG / 'maps' / meta['image']).read_bytes()
    tokens = re.match(rb'P5\s+(\d+)\s+(\d+)\s+(\d+)\s', raw)
    w, h = int(tokens.group(1)), int(tokens.group(2))
    pixels = raw[tokens.end():tokens.end() + w * h]
    assert len(pixels) == w * h
    return meta, w, h, pixels


def _cell(meta, h, x, y):
    res = meta['resolution']
    ox, oy = meta['origin'][:2]
    return int((x - ox) / res), h - 1 - int((y - oy) / res)


def _waypoints():
    p = yaml.safe_load((PKG / 'config' / 'patrol_waypoints.yaml').read_text())
    p = p['patrol_manager_node']['ros__parameters']
    return list(zip(p['waypoints_x'], p['waypoints_y'], p['waypoints_yaw_deg']))


def _clearance(meta, w, h, pixels, x, y, search=1.5):
    """Distance from (x, y) to the nearest occupied pixel (value 0), up to `search` m."""
    res = meta['resolution']
    cx, cy = _cell(meta, h, x, y)
    r = int(search / res)
    best = search
    for v in range(max(0, cy - r), min(h, cy + r + 1)):
        for u in range(max(0, cx - r), min(w, cx + r + 1)):
            if pixels[v * w + u] == 0:
                best = min(best, math.hypot(u - cx, v - cy) * res)
    return best


def test_map_is_binary_and_in_the_world_frame():
    meta, w, h, pixels = _load_map()
    assert set(pixels) <= {0, 254}, 'free (254) or occupied (0) only'
    # The spawn pose of simulation.launch.py / AMCL initial pose is free space.
    u, v = _cell(meta, h, -6.39, 9.22)
    assert pixels[v * w + u] == 254


def test_route_has_room_for_the_robot():
    meta, w, h, pixels = _load_map()
    wps = _waypoints()
    assert len(wps) >= 8
    # ROS reads [1, 2] as an integer array and the node expects doubles
    assert all(isinstance(v, float) for wp in wps for v in wp)
    for i, (x, y, _) in enumerate(wps):
        c = _clearance(meta, w, h, pixels, x, y)
        assert c >= MIN_CLEARANCE, f'waypoint {i} ({x}, {y}) only {c:.2f} m from an obstacle'
    assert MIN_CLEARANCE > FOOTPRINT_HALF_WIDTH
