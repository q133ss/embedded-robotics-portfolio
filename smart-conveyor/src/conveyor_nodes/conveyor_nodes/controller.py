import json

from rclpy.node import Node
from std_msgs.msg import String

from conveyor_interfaces.msg import ConveyorState, Detection, PartEvent, PartTrack, SortCommand
from .common import COLORS, LATCHED, run_node


class Controller(Node):
    def __init__(self):
        super().__init__('conveyor_controller')
        self.lead_time = self.declare_parameter('lead_time', 1.15).value
        self.release_x = self.declare_parameter('release_x', -0.16).value
        self.decision_x = self.declare_parameter('decision_x', -0.77).value
        self.run_id = ''
        self.mode = ConveyorState.STOPPED
        self.detections = {}
        self.commanded = set()
        self.finished = set()
        self.commands = self.create_publisher(SortCommand, '/sorter/command', 30)
        self.events = self.create_publisher(String, '/sorter/events', 80)
        self.create_subscription(PartTrack, '/conveyor/track', self.on_track, 30)
        self.create_subscription(Detection, '/sorter/detection', self.on_detection, 30)
        self.create_subscription(PartEvent, '/conveyor/parts', self.on_part, 128)
        self.create_subscription(ConveyorState, '/conveyor/state', self.on_state, LATCHED)

    def on_state(self, state):
        if state.run_id != self.run_id:
            self.run_id = state.run_id
            self.detections.clear()
            self.commanded.clear()
            self.finished.clear()
        if state.mode != self.mode:
            if state.mode == ConveyorState.ERROR:
                self.get_logger().error('Line stopped due to a plant fault')
            else:
                self.get_logger().info(f'Line {state.mode}')
        self.mode = state.mode

    def on_detection(self, detection):
        object_id = detection.object_id
        if (object_id.startswith(self.run_id + '_') and object_id not in self.commanded
                and object_id not in self.finished and detection.color in COLORS):
            self.detections.setdefault(object_id, detection)

    def on_track(self, track):
        object_id = track.object_id
        if (self.mode != ConveyorState.RUNNING or not object_id.startswith(self.run_id + '_')
                or object_id in self.commanded or object_id in self.finished):
            return
        detection = self.detections.get(object_id)
        deadline = track.x >= self.decision_x
        within_lead_time = (track.velocity_x > 0 and
                            (self.release_x - track.x) <= track.velocity_x * self.lead_time)
        if not deadline and not (detection and within_lead_time):
            return
        color = detection.color if detection else 'unknown'
        reason = 'no_detection' if detection is None else (
            'unsupported_color' if color == 'unknown' else 'recognized')
        self.commanded.add(object_id)
        self.commands.publish(SortCommand(
            header=track.header, object_id=object_id, target_bin=color, reason=reason))
        self.emit('routed', object_id, target_bin=color, reason=reason)

    def on_part(self, event):
        object_id = event.object_id
        if not object_id.startswith(self.run_id + '_') or object_id in self.finished:
            return
        if event.kind == PartEvent.SPAWNED:
            self.emit('admitted', object_id)
            return
        self.finished.add(object_id)
        self.detections.pop(object_id, None)
        self.commanded.discard(object_id)
        if event.detail != 'settled':
            self.get_logger().error(f'{object_id}: {event.detail}')
        self.emit(
            'landed' if event.kind == PartEvent.LANDED else 'lost',
            object_id, actual_bin=event.bin, reason=event.detail)

    def emit(self, event, object_id, **fields):
        self.events.publish(String(data=json.dumps(
            dict(event=event, object_id=object_id, **fields), separators=(',', ':'))))


def main(args=None):
    run_node(Controller, args)
