"""ROS 2 node: polls the Smart Anti-Ice hub and republishes telemetry as topics and diagnostics.

The node does not touch the USB link or SQLite. It only reads the hub's local
HTTP API (/api/latest), so the ESP32 -> hub -> SQLite path keeps working when
ROS 2 is stopped, and ROS 2 can be restarted without reflashing the controller.
"""

from datetime import datetime, timezone
import json
import math
import urllib.request

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Temperature
from std_msgs.msg import Bool, Float32, String

from .telemetry import ZONE_COUNT, ZONE_NAMES, extract, zone_status, zone_values

LEVELS = {
    "OK": DiagnosticStatus.OK,
    "WARN": DiagnosticStatus.WARN,
    "ERROR": DiagnosticStatus.ERROR,
}


class TelemetryBridge(Node):
    def __init__(self):
        super().__init__("smart_anti_ice_bridge")
        self.declare_parameter("hub_url", "http://127.0.0.1:8000/api/latest")
        self.declare_parameter("poll_period_s", 1.0)
        self.declare_parameter("stale_after_s", 4.0)
        self.declare_parameter("frame_id", "anti_ice")

        self.hub_url = self.get_parameter("hub_url").value
        self.poll_period_s = float(self.get_parameter("poll_period_s").value)
        self.stale_after_s = float(self.get_parameter("stale_after_s").value)
        self.frame_id = self.get_parameter("frame_id").value
        self.failures = 0

        self.telemetry_pub = self.create_publisher(String, "/anti_ice/telemetry", 10)
        self.air_pub = self.create_publisher(Temperature, "/anti_ice/air_temperature", 10)
        self.humidity_pub = self.create_publisher(Float32, "/anti_ice/humidity", 10)
        self.precipitation_pub = self.create_publisher(Bool, "/anti_ice/precipitation", 10)
        self.surface_pubs = []
        self.cable_pubs = []
        self.current_pubs = []
        self.command_pubs = []
        for index in range(ZONE_COUNT):
            prefix = "/anti_ice/zone%d" % (index + 1)
            self.surface_pubs.append(self.create_publisher(Temperature, prefix + "/surface_temperature", 10))
            self.cable_pubs.append(self.create_publisher(Temperature, prefix + "/cable_temperature", 10))
            self.current_pubs.append(self.create_publisher(Float32, prefix + "/current_a", 10))
            self.command_pubs.append(self.create_publisher(Bool, prefix + "/heating_command", 10))
        self.diag_pub = self.create_publisher(DiagnosticArray, "/anti_ice/diagnostics", 10)

        self.create_timer(self.poll_period_s, self.poll)
        self.get_logger().info("bridging %s -> /anti_ice/*" % self.hub_url)

    def fetch(self):
        timeout = max(0.5, min(2.0, self.poll_period_s))
        try:
            with urllib.request.urlopen(self.hub_url, timeout=timeout) as response:
                return json.loads(response.read())
        except (OSError, ValueError) as error:
            self.failures += 1
            if self.failures == 1 or self.failures % 30 == 0:
                self.get_logger().warning("hub unavailable (%d consecutive failures): %s" % (self.failures, error))
            return None

    def temperature(self, value, stamp):
        if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value):
            return None
        message = Temperature()
        message.header.stamp = stamp
        message.header.frame_id = self.frame_id
        message.temperature = float(value)
        return message

    def poll(self):
        payload = self.fetch()
        now = datetime.now(timezone.utc)
        sample, received_at, fresh = extract(payload, now, self.stale_after_s)
        stamp = self.get_clock().now().to_msg()
        self.publish_diagnostics(sample, fresh, stamp)
        if not fresh:
            return
        self.failures = 0

        raw = String()
        raw.data = json.dumps(sample, ensure_ascii=False, separators=(",", ":"))
        self.telemetry_pub.publish(raw)

        air = self.temperature(sample.get("air_c"), stamp)
        if air is not None:
            self.air_pub.publish(air)
        humidity = sample.get("humidity_pct")
        if isinstance(humidity, (int, float)) and not isinstance(humidity, bool) and math.isfinite(humidity):
            self.humidity_pub.publish(Float32(data=float(humidity)))
        if isinstance(sample.get("precipitation"), bool):
            self.precipitation_pub.publish(Bool(data=sample["precipitation"]))

        for index, zone in enumerate(sample["zones"]):
            surface = self.temperature(zone.get("surface_c"), stamp)
            if surface is not None:
                self.surface_pubs[index].publish(surface)
            cable = self.temperature(zone.get("cable_c"), stamp)
            if cable is not None:
                self.cable_pubs[index].publish(cable)
            current = zone.get("current_a")
            if isinstance(current, (int, float)) and not isinstance(current, bool) and math.isfinite(current):
                self.current_pubs[index].publish(Float32(data=float(current)))
            if isinstance(zone.get("command_on"), bool):
                self.command_pubs[index].publish(Bool(data=zone["command_on"]))

    def publish_diagnostics(self, sample, fresh, stamp):
        array = DiagnosticArray()
        array.header.stamp = stamp
        hub = DiagnosticStatus()
        hub.name = "smart_anti_ice: hub"
        hub.hardware_id = "raspberry-pi"
        if sample is None:
            hub.level = LEVELS["ERROR"]
            hub.message = "no telemetry from the hub" if self.failures == 0 else "hub unreachable"
        elif not fresh:
            hub.level = LEVELS["ERROR"]
            hub.message = "telemetry is stale"
        else:
            hub.level = LEVELS["OK"]
            hub.message = "telemetry is fresh"
        array.status.append(hub)
        if sample is not None:
            for index in range(ZONE_COUNT):
                level, message = zone_status(sample, index, fresh)
                status = DiagnosticStatus()
                status.name = "smart_anti_ice: zone %d (%s)" % (index + 1, ZONE_NAMES[index])
                status.hardware_id = "esp32dev"
                status.level = LEVELS[level]
                status.message = message
                status.values = [KeyValue(key=key, value=value) for key, value in zone_values(sample, index).items()]
                array.status.append(status)
        self.diag_pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = TelemetryBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
