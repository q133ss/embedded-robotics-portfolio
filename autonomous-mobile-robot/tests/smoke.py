#!/usr/bin/env python3
"""Check the live simulation's sensor data and the navigation frame tree."""
import argparse
import json
import math
import time

from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def check(args):
    node = Node('amr_smoke')
    tf = Buffer()
    listener = TransformListener(tf, node)
    samples = {}
    subscriptions = []

    def watch(topic, message, qos=qos_profile_sensor_data):
        subscriptions.append(node.create_subscription(
            message, topic, lambda data: samples.update({topic: data}), qos))

    watch('/clock', Clock)
    watch('/scan', LaserScan)
    watch('/imu/data', Imu)
    watch('/joint_states', JointState)
    watch('/odom', Odometry)
    watch('/camera/image_raw', Image)
    watch('/camera/camera_info', CameraInfo)
    watch('/map', OccupancyGrid, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    deadline = time.monotonic() + args.timeout
    chain = False
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.12)
        try:
            tf.lookup_transform('map', 'lidar_link', Time())
            chain = True
        except TransformException:
            pass
        if chain and len(samples) == len(subscriptions):
            break

    if not chain or len(samples) != len(subscriptions):
        raise RuntimeError(f'Timed out waiting for map → lidar_link and sensors: {list(samples)}')
    scan = samples['/scan']
    assert scan.header.frame_id == 'lidar_link'
    assert len(scan.ranges) == 720 and math.isclose(scan.angle_max - scan.angle_min, math.tau, abs_tol=.01)
    assert sum(math.isfinite(value) for value in scan.ranges) > 40
    imu = samples['/imu/data']
    assert imu.header.frame_id == 'imu_link'
    assert 8.0 < imu.linear_acceleration.z < 12.0
    wheels = samples['/joint_states']
    assert {'left_wheel_joint', 'right_wheel_joint', 'caster_wheel_joint'} <= set(wheels.name)
    image = samples['/camera/image_raw']
    calibration = samples['/camera/camera_info']
    assert image.header.frame_id == calibration.header.frame_id == 'camera_optical_frame'
    assert (image.width, image.height) == (calibration.width, calibration.height) == (640, 360)
    assert len(image.data) == image.step * image.height
    assert min(image.data) < max(image.data) and calibration.k[0] > 0.0
    odom = samples['/odom']
    assert (odom.header.frame_id, odom.child_frame_id) == ('odom', 'base_footprint')
    grid = samples['/map']
    assert grid.header.frame_id == 'map' and len(grid.data) == grid.info.width * grid.info.height
    print(json.dumps({
        'laser_beams': len(scan.ranges), 'rgb_px': [image.width, image.height],
        'imu_frame': imu.header.frame_id, 'joints': list(wheels.name),
        'map_px': [grid.info.width, grid.info.height], 'map_to_lidar_tf': chain,
    }, indent=2))
    listener.unregister()
    node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=45.0)
    args = parser.parse_args()
    rclpy.init(args=[])
    try:
        check(args)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
