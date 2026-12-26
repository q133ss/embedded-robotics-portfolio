#!/usr/bin/env python3
"""Verify that autonomous 2D exploration maps usable space in each zone."""
import argparse
import json
import math
import time

from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


ZONES = {'hall': (5.0, 0.0), 'warehouse': (1.8, 6.0), 'lab': (8.15, -6.45)}


def mapped_zones(grid):
    info = grid.info
    origin = info.origin.position
    radius = math.ceil(.30 / info.resolution)
    coverage = {}
    for name, (x, y) in ZONES.items():
        cell_x = math.floor((x - origin.x) / info.resolution)
        cell_y = math.floor((y - origin.y) / info.resolution)
        free = 0
        total = 0
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if dx * dx + dy * dy > radius * radius:
                    continue
                total += 1
                gx, gy = cell_x + dx, cell_y + dy
                if 0 <= gx < info.width and 0 <= gy < info.height:
                    free += grid.data[gy * info.width + gx] == 0
        coverage[name] = round(free / total, 3)
    return coverage


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=540.0)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Node('amr_mapping_check')
    result = {}

    def on_map(grid):
        if grid.info.resolution <= 0.0 or not grid.data:
            return
        result.update(map_px=[grid.info.width, grid.info.height], free_share=mapped_zones(grid))

    node.create_subscription(
        OccupancyGrid, '/map', on_map, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.5)
            if result and all(share >= .85 for share in result['free_share'].values()):
                print(json.dumps(result, indent=2))
                return
        raise RuntimeError(f'Mapping did not reach all three zones: {result}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
