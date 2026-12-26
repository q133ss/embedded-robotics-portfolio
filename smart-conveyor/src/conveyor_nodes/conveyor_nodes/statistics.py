from collections import Counter

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

from conveyor_interfaces.msg import ConveyorState, PartEvent, SortCommand, Statistics
from .common import COLORS, LATCHED, run_node


class StatisticsNode(Node):
    def __init__(self):
        super().__init__('conveyor_statistics')
        self.state = ConveyorState(mode=ConveyorState.STOPPED)
        self.admitted = set()
        self.terminal = set()
        self.recognition_errors = set()
        self.bins = Counter()
        self.faults = 0
        self.last_report = None
        self.stats = self.create_publisher(Statistics, '/sorter/statistics', LATCHED)
        self.markers = self.create_publisher(MarkerArray, '/sorter/monitor', LATCHED)
        self.create_subscription(PartEvent, '/conveyor/parts', self.on_part, 128)
        self.create_subscription(SortCommand, '/sorter/command', self.on_command, 30)
        self.create_subscription(ConveyorState, '/conveyor/state', self.on_state, LATCHED)
        period = self.declare_parameter('report_period', 2.0).value
        self.create_timer(period, self.report, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_state(self, state):
        if self.state.run_id != state.run_id:
            self.admitted.clear()
            self.terminal.clear()
            self.recognition_errors.clear()
            self.bins.clear()
            self.faults = 0
            self.last_report = None
        self.state = state
        self.publish()

    def on_part(self, part):
        if not part.object_id.startswith(self.state.run_id + '_'):
            return
        if part.kind == PartEvent.SPAWNED:
            self.admitted.add(part.object_id)
        elif part.object_id not in self.terminal:
            self.terminal.add(part.object_id)
            if part.kind == PartEvent.LANDED and part.bin in COLORS:
                self.bins[part.bin] += 1
            if part.detail != 'settled':
                self.faults += 1
        self.publish()

    def on_command(self, command):
        if (command.object_id.startswith(self.state.run_id + '_') and
                command.reason in ('no_detection', 'unsupported_color')):
            self.recognition_errors.add(command.object_id)
            self.publish()

    def snapshot(self):
        return Statistics(
            header=self.state.header, run_id=self.state.run_id, mode=self.state.mode,
            speed=self.state.speed, total=len(self.admitted), errors=len(self.recognition_errors),
            faults=self.faults, **{color: self.bins[color] for color in COLORS})

    def publish(self):
        data = self.snapshot()
        self.stats.publish(data)
        self.markers.publish(self.overlay(data))

    def report(self):
        data = self.snapshot()
        line = (f'{data.mode} | {data.speed:.2f} m/s | in {data.total} | '
                f'red {data.red}, green {data.green}, blue {data.blue}, unknown {data.unknown} | '
                f'recognition errors {data.errors} | faults {data.faults}')
        if line != self.last_report:
            self.get_logger().info(line)
            self.last_report = line

    @staticmethod
    def overlay(data):
        lines = [
            (f'{data.mode}  {data.speed:.2f} m/s', (0.92, 0.94, 1.0)),
            (f'Admitted {data.total}', (0.75, 0.83, 0.92)),
            (f'Red {data.red}', (1.0, 0.33, 0.33)),
            (f'Green {data.green}', (0.35, 1.0, 0.55)),
            (f'Blue {data.blue}', (0.40, 0.69, 1.0)),
            (f'Unknown {data.unknown}', (0.80, 0.62, 1.0)),
            (f'Recognition errors {data.errors}', (0.75, 0.83, 0.92)),
            (f'Faults {data.faults}', (0.75, 0.83, 0.92)),
        ]
        markers = MarkerArray()
        for index, (text, color) in enumerate(lines):
            marker = Marker()
            marker.header.frame_id = 'world'
            marker.ns = 'line_monitor'
            marker.id = index
            marker.type = Marker.TEXT_VIEW_FACING
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.pose.position.y = 1.13 - 0.33 * index
            marker.scale.x = 0.045
            marker.scale.z = 0.17 if index == 0 else 0.14
            marker.color.r, marker.color.g, marker.color.b = color
            marker.color.a = 1.0
            marker.text = text
            markers.markers.append(marker)
        return markers


def main(args=None):
    run_node(StatisticsNode, args)
