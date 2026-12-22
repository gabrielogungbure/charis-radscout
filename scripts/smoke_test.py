#!/usr/bin/env python3
"""Passive integration check. Never publishes motion commands or enables motion."""
import argparse
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState, Imu, LaserScan
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from radscout_interfaces.msg import RadiationSample

EXPECTED = {f'{leg}_{joint}_joint' for leg in ('fl', 'fr', 'rl', 'rr')
            for joint in ('hip', 'thigh', 'knee')}
MAX_AGE = 5.0  # wall seconds; deadlines are independent of simulation time


class Probe(Node):
    def __init__(self):
        super().__init__('radscout_passive_smoke')
        self.received = {}
        self.arrivals = {}
        self.clock_first = None
        self.clock_last = None
        self.clock_advanced = None
        self.clock_reset = False
        self.active = set()
        self.controller_stamp = None
        self.future = None
        self.next_poll = 0.0
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        pairs = [
            ('clock', Clock, '/clock'), ('joints', JointState, '/joint_states'),
            ('imu', Imu, '/radscout/imu'), ('scan', LaserScan, '/radscout/scan'),
            ('odom', Odometry, '/radscout/odom'),
            ('survey', RadiationSample, '/radscout/radiation/sample'),
            ('mode', String, '/radscout/motion_state'),
            ('status', String, '/radscout/supervisor_status'),
            ('safe_cmd', Twist, '/radscout/cmd_vel_safe'),
        ]
        for key, msg, topic in pairs:
            self.create_subscription(msg, topic, lambda m, k=key: self.got(k, m),
                                     qos_profile_sensor_data)
        self.controllers = self.create_client(ListControllers, '/controller_manager/list_controllers')

    def got(self, key, msg):
        now = time.monotonic()
        self.received[key] = msg
        self.arrivals[key] = now
        if key == 'clock':
            stamp = msg.clock.sec + msg.clock.nanosec * 1e-9
            if self.clock_first is None:
                self.clock_first = stamp
            if self.clock_last is not None:
                if stamp > self.clock_last:
                    self.clock_advanced = now
                elif stamp < self.clock_last:
                    self.clock_reset = True
            self.clock_last = stamp

    def poll_controllers(self, now):
        if self.future is not None and self.future.done():
            try:
                self.active = {c.name for c in self.future.result().controller if c.state == 'active'}
                self.controller_stamp = now
            except Exception as exc:
                self.get_logger().warning(f'Controller query failed: {exc}')
                self.active = set()
            self.future = None
        if self.future is None and now >= self.next_poll and self.controllers.service_is_ready():
            self.future = self.controllers.call_async(ListControllers.Request())
            self.next_poll = now + 1.0

    def results(self, now):
        def fresh(key):
            return key in self.received and now - self.arrivals[key] <= MAX_AGE

        data = self.received
        result = {
            'clock advancing without reset': fresh('clock') and not self.clock_reset
            and self.clock_advanced is not None and now - self.clock_advanced <= MAX_AGE,
            '12 finite joint states': False,
            'valid IMU orientation': False,
            'LiDAR scan in lidar_link': False,
            'ground-truth odometry': False,
            'synthetic survey sample': False,
            'motion disabled': False,
            'supervisor telemetry ready': False,
            'zero safe velocity': False,
            'controllers active': self.controller_stamp is not None
            and now - self.controller_stamp <= MAX_AGE
            and {'joint_state_broadcaster', 'position_controller'}.issubset(self.active),
            'odom and sensor TF available': False,
        }
        if fresh('joints'):
            msg = data['joints']
            positions = dict(zip(msg.name, msg.position))
            result['12 finite joint states'] = all(
                name in positions and math.isfinite(positions[name]) for name in EXPECTED)
        if fresh('imu'):
            q = data['imu'].orientation
            norm = sum(v*v for v in (q.x, q.y, q.z, q.w))
            result['valid IMU orientation'] = (data['imu'].header.frame_id == 'imu_link'
                                                and math.isfinite(norm) and .8 < norm < 1.2)
        if fresh('scan'):
            msg = data['scan']
            finite_returns = sum(math.isfinite(r) and msg.range_min <= r <= msg.range_max for r in msg.ranges)
            result['LiDAR scan in lidar_link'] = (len(msg.ranges) >= 180 and finite_returns >= 10
                                                  and msg.header.frame_id == 'lidar_link')
        if fresh('odom'):
            msg = data['odom']
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            result['ground-truth odometry'] = (
                msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link'
                and all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
                and .12 < p.z < .75 and .8 < sum(v*v for v in (q.x, q.y, q.z, q.w)) < 1.2)
        if fresh('survey'):
            msg = data['survey']
            result['synthetic survey sample'] = (
                msg.simulated and msg.header.frame_id == 'odom'
                and math.isfinite(msg.synthetic_index) and msg.synthetic_index >= 0)
        if fresh('mode'):
            result['motion disabled'] = data['mode'].data == 'DISABLED'
        if fresh('status'):
            try:
                status = json.loads(data['status'].data)
                result['supervisor telemetry ready'] = (
                    status.get('telemetry_ready') is True and status.get('simulation_only') is True
                    and status.get('state') == 'DISABLED')
            except (ValueError, AttributeError):
                pass
        if fresh('safe_cmd'):
            msg = data['safe_cmd']
            result['zero safe velocity'] = all(
                math.isfinite(v) and abs(v) < 1e-9 for v in
                (msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y, msg.angular.z))
        result['odom and sensor TF available'] = all(
            self.tf.can_transform(parent, child, Time()) for parent, child in
            [('odom', 'base_link'), ('base_link', 'lidar_link'), ('base_link', 'imu_link')])
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=60.0, help='Wall-clock deadline in seconds')
    parser.add_argument('--hold-seconds', type=float, default=3.0, help='Required continuous simulated seconds')
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or not math.isfinite(args.hold_seconds) or args.timeout <= 0 or args.hold_seconds <= 0:
        parser.error('timeout and hold-seconds must be positive finite values')
    rclpy.init(args=[])
    node = Probe()
    hold_start = None
    next_progress = 0.
    try:
        deadline = time.monotonic() + args.timeout
        passed = False
        checks = {}
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            now = time.monotonic()
            node.poll_controllers(now)
            checks = node.results(now)
            if all(checks.values()):
                if hold_start is None:
                    hold_start = node.clock_last
                if node.clock_last - hold_start >= args.hold_seconds:
                    passed = True
                    break
            else:
                hold_start = None
            if now >= next_progress:
                failed = [key for key, ok in checks.items() if not ok]
                print('Waiting: ' + (', '.join(failed) or 'holding all conditions'), flush=True)
                next_progress = now + 10.
        for key, ok in checks.items():
            print(('PASS' if ok else 'FAIL') + '  ' + key)
        print(('PASS' if passed else 'FAIL') + f'  continuous {args.hold_seconds:g}s simulated hold')
        if 'status' in node.received:
            print('Last supervisor status: ' + node.received['status'].data)
        print('Passive test only. Visual standing and locomotion acceptance remain separate.')
        return 0 if passed else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
