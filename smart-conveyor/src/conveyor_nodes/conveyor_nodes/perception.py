from collections import deque

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from conveyor_interfaces.msg import ConveyorState, Detection, PartTrack
from .common import LATCHED, run_node, seconds


class ColorClassifier:
    def __init__(self, ranges, min_area, min_color_fraction):
        self.ranges = {
            color: [(np.array(low, dtype=np.uint8), np.array(high, dtype=np.uint8))
                    for low, high in bands]
            for color, bands in ranges.items()
        }
        self.min_area = min_area
        self.min_color_fraction = min_color_fraction
        self.kernel = np.ones((3, 3), dtype=np.uint8)

    def classify(self, bgr):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        # Painted or bright foreground on the dark matte belt, including yellow/gray.
        foreground = cv2.bitwise_or(
            cv2.inRange(hsv, (0, 68, 96), (179, 255, 255)),
            cv2.inRange(hsv, (0, 0, 158), (179, 255, 255)),
        )
        foreground = cv2.morphologyEx(foreground, cv2.MORPH_OPEN, self.kernel)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(foreground)
        if count <= 1:
            return None
        index = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        area = int(stats[index, cv2.CC_STAT_AREA])
        if not int(foreground.size * self.min_area) <= area <= foreground.size * 0.30:
            return None
        pixels = hsv[labels == index].reshape((-1, 1, 3))
        votes = {}
        for color, bands in self.ranges.items():
            votes[color] = sum(cv2.countNonZero(cv2.inRange(pixels, low, high))
                               for low, high in bands) / area
        color = max(votes, key=votes.get)
        confidence = min(votes[color], 1.0)
        if confidence < self.min_color_fraction:
            return 'unknown', 0.0
        return color, confidence


class Perception(Node):
    def __init__(self):
        super().__init__('conveyor_perception')
        self.camera_x = self.declare_parameter('camera_x', -1.52).value
        self.trigger_width = self.declare_parameter('trigger_half_width', 0.14).value
        self.stamp_skew = self.declare_parameter('max_timestamp_skew', 0.115).value
        self.roi_width = self.declare_parameter('roi_width', 0.51).value
        self.roi_height = self.declare_parameter('roi_height', 0.58).value
        self.frames_required = self.declare_parameter('confirmation_frames', 2).value
        min_area = self.declare_parameter('min_area_fraction', 0.009).value
        min_color_fraction = self.declare_parameter('minimum_color_fraction', 0.6).value
        bands = {}
        for name, defaults in (
            ('red_low', [0, 115, 80, 11, 255, 255]),
            ('red_high', [168, 115, 80, 179, 255, 255]),
            ('green', [40, 100, 65, 88, 255, 255]),
            ('blue', [96, 105, 65, 139, 255, 255]),
        ):
            band = self.declare_parameter(name, defaults).value
            if len(band) != 6 or any(
                not 0 <= lo <= hi <= limit for lo, hi, limit in zip(band[:3], band[3:], (179, 255, 255))
            ):
                raise ValueError(f'Invalid HSV limits for {name}')
            bands[name] = (band[:3], band[3:])
        if not (0 < self.roi_width <= 1 and 0 < self.roi_height <= 1 and
                self.frames_required >= 1 and 0 < min_area < 0.30 and
                0 < min_color_fraction <= 1 and self.trigger_width > 0 and self.stamp_skew > 0):
            raise ValueError('Invalid ROI, frame count, timestamp window or classification thresholds')
        self.classifier = ColorClassifier(
            {'red': [bands['red_low'], bands['red_high']],
             'green': [bands['green']], 'blue': [bands['blue']]}, min_area, min_color_fraction)
        self.bridge = CvBridge()
        self.history = deque(maxlen=32)
        self.run_id = ''
        self.emitted = set()
        self.candidate = None
        self.confirmations = 0
        self.last_frame = -1.0
        self.detected = self.create_publisher(Detection, '/sorter/detection', 30)
        self.create_subscription(PartTrack, '/conveyor/track', self.on_track, 30)
        self.create_subscription(ConveyorState, '/conveyor/state', self.on_state, LATCHED)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)

    def on_state(self, state):
        if state.run_id != self.run_id:
            self.run_id = state.run_id
            self.history.clear()
            self.emitted.clear()
            self.candidate = None
            self.last_frame = -1.0

    def on_track(self, track):
        if track.object_id.startswith(self.run_id + '_'):
            self.history.append(track)

    def on_image(self, image):
        stamp = seconds(image.header.stamp)
        if not self.history or stamp <= self.last_frame:
            return
        self.last_frame = stamp
        track = min(self.history, key=lambda match: abs(seconds(match.header.stamp) - stamp))
        if (abs(seconds(track.header.stamp) - stamp) > self.stamp_skew or
                abs(track.x - self.camera_x) > self.trigger_width or track.object_id in self.emitted):
            self.candidate = None
            return
        left = int(image.width * (1 - self.roi_width) / 2)
        top = int(image.height * (1 - self.roi_height) / 2)
        try:
            bgr = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
            prediction = self.classifier.classify(bgr[top:image.height-top, left:image.width-left])
        except (CvBridgeError, cv2.error, ValueError) as error:
            self.get_logger().warning(f'Cannot read camera frame: {error}', throttle_duration_sec=5.0)
            self.candidate = None
            return
        if prediction is None:
            self.candidate = None
            return
        color, confidence = prediction
        candidate = track.object_id, color
        self.confirmations = self.confirmations + 1 if candidate == self.candidate else 1
        self.candidate = candidate
        if self.confirmations >= self.frames_required:
            self.emitted.add(track.object_id)
            self.detected.publish(Detection(
                header=image.header, object_id=track.object_id, color=color, confidence=confidence))


def main(args=None):
    run_node(Perception, args)
