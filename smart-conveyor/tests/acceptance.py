#!/usr/bin/env python3
"""Run real Gazebo/ROS 2 end-to-end checks from a sourced workspace."""

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.srv import ControlWorld
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from std_msgs.msg import Float64
from std_srvs.srv import SetBool
import yaml

from conveyor_interfaces.msg import ConveyorState, Detection, PartEvent, PartTrack, SortCommand
from conveyor_interfaces.msg import Statistics
from conveyor_interfaces.srv import SpawnPart
from conveyor_nodes.common import COLORS, LATCHED, seconds


class Probe(Node):
    def __init__(self, process):
        super().__init__('conveyor_acceptance')
        self.process = process
        self.state = None
        self.stats = None
        self.sim_clock = 0.0
        self.images = 0
        self.tracks = {}
        self.admissions = []
        self.landings = []
        self.losses = []
        self.detections = []
        self.commands = []
        self.create_subscription(ConveyorState, '/conveyor/state',
                                 lambda msg: setattr(self, 'state', msg), LATCHED)
        self.create_subscription(Statistics, '/sorter/statistics',
                                 lambda msg: setattr(self, 'stats', msg), LATCHED)
        self.create_subscription(Clock, '/clock',
                                 lambda msg: setattr(self, 'sim_clock', seconds(msg.clock)),
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(PartTrack, '/conveyor/track', self.on_track, 100)
        self.create_subscription(PartEvent, '/conveyor/parts', self.on_part, 128)
        self.create_subscription(Detection, '/sorter/detection', self.detections.append, 100)
        self.create_subscription(SortCommand, '/sorter/command', self.commands.append, 100)
        self.speeds = self.create_publisher(Float64, '/conveyor/set_speed', 10)
        self.feeder = self.create_client(SpawnPart, '/conveyor/spawn_part')
        self.motor = self.create_client(SetBool, '/conveyor/set_running')
        self.world = self.create_client(ControlWorld, '/world/smart_conveyor/control')

    def on_image(self, _msg):
        self.images += 1

    def on_track(self, track):
        self.tracks[track.object_id] = track

    def on_part(self, event):
        if event.kind == PartEvent.SPAWNED:
            self.admissions.append(event)
        elif event.kind == PartEvent.LANDED:
            self.landings.append(event)
        else:
            self.losses.append(event)

    def wait(self, predicate, description, timeout=60):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                raise AssertionError(f'Launch exited with status {self.process.returncode}')
            rclpy.spin_once(self, timeout_sec=0.07)
            if self.losses or (self.state and self.state.mode == ConveyorState.ERROR):
                raise AssertionError(f'Line fault: {self.losses} / {self.state}')
            if predicate():
                return
        raise AssertionError(f'Timed out waiting for {description}')

    def sample(self, duration):
        end = time.monotonic() + duration
        self.wait(lambda: time.monotonic() >= end, 'observation interval', duration + 2.0)

    def call(self, service, request):
        future = service.call_async(request)
        self.wait(future.done, service.srv_name, 20)
        response = future.result()
        assert response.success, response
        return response

    def speed(self, goal):
        self.speeds.publish(Float64(data=goal))
        self.wait(lambda: abs(self.state.speed - goal) < 0.005, f'{goal} m/s')

    def controls(self):
        first = self.call(self.feeder, SpawnPart.Request(color='red')).object_id
        expected = {first: 'red'}
        self.wait(lambda: first in self.tracks and self.tracks[first].x > -2.63, 'first part in motion')

        pause = ControlWorld.Request()
        pause.world_control.pause = True
        self.call(self.world, pause)
        self.wait(lambda: self.state.mode == ConveyorState.PAUSED, 'PAUSED')
        self.sample(0.45)
        frozen = self.sim_clock
        stationary = self.tracks[first].x
        self.sample(0.80)
        assert abs(self.sim_clock - frozen) < 0.005, 'Simulation clock advanced while paused'
        assert self.tracks[first].x == stationary, 'Part moved while paused'
        assert self.state.speed == 0.0
        pause.world_control.pause = False
        self.call(self.world, pause)
        self.wait(lambda: self.state.mode == ConveyorState.RUNNING, 'RUNNING after world pause')

        self.speed(0.37)
        self.wait(lambda: any(command.object_id == first for command in self.commands), 'red command')
        self.call(self.motor, SetBool.Request(data=False))
        self.wait(lambda: self.state.mode == ConveyorState.STOPPED and
                  self.state.speed < 0.002, 'stopped belt')
        self.sample(0.55)
        stopped_x = self.tracks[first].x
        stopped_angle = self.state.chute_angle
        self.sample(1.0)
        assert abs(self.tracks[first].x - stopped_x) < 0.012, 'Belt part drifted after stop'
        assert abs(self.state.chute_angle - stopped_angle) < 0.012, 'Chute moved after stop'
        self.call(self.motor, SetBool.Request(data=True))
        self.speed(0.78)
        for color in ('green', 'blue', 'unknown', 'red', 'green', 'blue', 'unknown'):
            response = self.call(self.feeder, SpawnPart.Request(color=color))
            expected[response.object_id] = color
        return expected

    def verify(self, expected, require_detections):
        count = len(expected)
        self.wait(lambda: len(self.landings) >= count, f'{count} physical landings', 850)
        self.wait(lambda: self.stats and self.stats.total == count and
                  sum(getattr(self.stats, color) for color in COLORS) >= count, 'final statistics')
        self.wait(lambda: self.state.chute_ready and
                  abs(self.state.chute_angle) < 0.025, 'chute back at its home position')
        self.sample(0.8)
        admissions = Counter(part.object_id for part in self.admissions)
        landings = Counter(part.object_id for part in self.landings)
        command_ids = Counter(command.object_id for command in self.commands)
        detection_ids = Counter(detection.object_id for detection in self.detections)
        expected_ids = Counter(expected.keys())
        assert admissions == expected_ids, (admissions, expected_ids)
        assert landings == expected_ids, (landings, expected_ids)
        assert command_ids == expected_ids, (command_ids, expected_ids)
        assert detection_ids == (expected_ids if require_detections else Counter()), detection_ids
        actual = {part.object_id: part.bin for part in self.landings}
        actual_counts = Counter(actual.values())
        commands = {command.object_id: command for command in self.commands}
        correct = sum(actual[part] == color for part, color in expected.items())
        assert correct / count >= 0.90, (expected, actual)
        assert all(actual[part] == commands[part].target_bin for part in expected)
        for color in COLORS:
            assert getattr(self.stats, color) == actual_counts[color], (self.stats, actual_counts)
        assert self.stats.errors == sum(command.reason in ('unsupported_color', 'no_detection')
                                        for command in self.commands)
        assert self.stats.faults == 0, self.stats
        assert self.images > 0, 'No RGB frames'
        return {
            'run_id': self.state.run_id,
            'parts': count,
            'correct': correct,
            'accuracy': round(100 * correct / count, 2),
            'bins': dict(actual_counts),
            'recognition_errors': self.stats.errors,
            'faults': self.stats.faults,
            'duplicate_admissions': 0,
            'duplicate_detections': 0,
            'duplicate_commands': 0,
            'duplicate_landings': 0,
            'admission_spacing_sim_seconds': round(min(
                (seconds(b.header.stamp) - seconds(a.header.stamp)
                 for a, b in zip(self.admissions, self.admissions[1:])), default=0.0), 3),
            'outcomes': [[expected[event.object_id], commands[event.object_id].reason,
                          event.bin] for event in self.landings],
        }


def scenario(case, output, index):
    config = {'simulation': {'startup_delay': 5.0}}
    if case != 'pacing':
        config['simulation']['spawn_interval'] = 4.0
    if case in ('nominal', 'pacing'):
        config['simulation']['max_parts'] = 32 if case == 'nominal' else 4
    else:
        config['simulation']['sequence'] = []
    if case == 'fallback':
        config['perception'] = {'confirmation_frames': 1000}
    path = output / f'{case}-{index}.yaml'
    path.write_text(yaml.safe_dump(config), encoding='utf-8')
    log_path = output / f'{case}-{index}.log'
    with log_path.open('w') as log:
        launch = subprocess.Popen(
            ['ros2', 'launch', 'conveyor_bringup', 'smart_conveyor.launch.py',
             'gui:=false', f'config:={path}'], start_new_session=True,
            stdout=log, stderr=subprocess.STDOUT)
        rclpy.init()
        probe = Probe(launch)
        try:
            probe.wait(lambda: probe.state and probe.state.mode == ConveyorState.RUNNING
                       and probe.feeder.service_is_ready() and probe.motor.service_is_ready()
                       and probe.world.service_is_ready() and probe.images > 0, 'live simulation', 90)
            assert probe.stats is None or probe.stats.total == 0, 'Run started with nonzero statistics'
            if case in ('nominal', 'pacing'):
                limit = config['simulation']['max_parts']
                probe.wait(lambda: len(probe.admissions) == limit, f'{limit} automatic admissions', 850)
                expected = {event.object_id: COLORS[i % len(COLORS)]
                            for i, event in enumerate(probe.admissions)}
            elif case == 'controls':
                expected = probe.controls()
            else:
                part = probe.call(probe.feeder, SpawnPart.Request(color='red'))
                expected = {part.object_id: 'unknown'}
            result = probe.verify(expected, require_detections=case != 'fallback')
            if case in ('nominal', 'controls'):
                assert result['admission_spacing_sim_seconds'] >= 3.99
            if case == 'pacing':
                defaults = Path(get_package_share_directory('conveyor_bringup')) / 'config/line.yaml'
                scheduled = yaml.safe_load(defaults.read_text())['simulation']['spawn_interval']
                intervals = [seconds(b.header.stamp) - seconds(a.header.stamp)
                             for a, b in zip(probe.admissions, probe.admissions[1:])]
                assert all(abs(interval - scheduled) <= 0.008 for interval in intervals), intervals
                result['scheduled_spawn_interval_sim_seconds'] = scheduled
                result['intervals_sim_seconds'] = [round(interval, 3) for interval in intervals]
            if case == 'fallback':
                assert result['outcomes'] == [['unknown', 'no_detection', 'unknown']]
        finally:
            probe.destroy_node()
            rclpy.try_shutdown()
            if launch.poll() is None:
                launch.send_signal(signal.SIGINT)
                try:
                    launch.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGKILL)
                    launch.wait()
                    raise AssertionError(f'Launch failed to shut down normally. See {log_path}')
    log_text = log_path.read_text(encoding='utf-8', errors='replace')
    for error in ('process has died', 'Segmentation fault', 'Caught exception in launch'):
        assert error not in log_text, log_path
    result['case'] = case
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', choices=['all', 'nominal', 'controls', 'fallback', 'pacing'],
                        default='all')
    parser.add_argument('--output', type=Path, default=Path('log/acceptance'))
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    os.environ.setdefault('ROS_DOMAIN_ID', str(42 + os.getpid() % 160))
    os.environ.setdefault('GZ_PARTITION', f'conveyor_acceptance_{os.getpid()}')
    os.environ.setdefault('LIBGL_ALWAYS_SOFTWARE', '1')
    os.environ.setdefault('LP_NUM_THREADS', '3')
    cases = ['nominal', 'nominal', 'controls', 'fallback', 'pacing'] if args.case == 'all' else [args.case]
    results = []
    for index, case in enumerate(cases, start=1):
        result = scenario(case, output, index)
        results.append(result)
        print(f'{case} {index}: {result["correct"]}/{result["parts"]}, '
              f'{result["bins"]}, {result["recognition_errors"]} recognition errors', flush=True)
    if args.case == 'all':
        assert results[0]['outcomes'] == results[1]['outcomes'], 'Nominal runs differ'
        assert results[0]['run_id'] != results[1]['run_id'], 'Relaunch reused run identity'
    (output / 'results.json').write_text(json.dumps(results, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
