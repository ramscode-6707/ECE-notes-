#!/usr/bin/env python3

import math
import signal
import time
from enum import Enum

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions

from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan


SAFE_DISTANCE = 0.70
SLOW_DISTANCE = 1.00
CLEAR_DISTANCE = 1.00

FORWARD_SPEED = 0.22
MIN_FORWARD_SPEED = 0.08
TURN_SPEED = 0.70

FRONT_HALF_ANGLE_DEG = 30.0
SIDE_OUTER_ANGLE_DEG = 90.0

CONTROL_RATE_HZ = 10.0
SCAN_TIMEOUT = 0.5
CLEAR_CONFIRM_CYCLES = 3
DIRECTION_MARGIN = 0.10
DIRECTION_MEMORY_SEC = 3.0
CLEARANCE_CAP = 3.0
MIN_USABLE_FRACTION = 0.5
TRAPPED_HOLD_SEC = 3.0


class State(Enum):
    STOPPED = 'STOPPED'
    FORWARD = 'FORWARD'
    AVOID_LEFT = 'AVOID_LEFT'
    AVOID_RIGHT = 'AVOID_RIGHT'


class ObstacleAvoidance(Node):

    def __init__(self):
        super().__init__('obstacle_avoidance')

        self.safe_distance = self._param('safe_distance', SAFE_DISTANCE)
        self.slow_distance = self._param('slow_distance', SLOW_DISTANCE)
        self.clear_distance = self._param('clear_distance', CLEAR_DISTANCE)
        self.forward_speed = self._param('forward_speed', FORWARD_SPEED)
        self.min_forward_speed = self._param(
            'min_forward_speed', MIN_FORWARD_SPEED)
        self.turn_speed = self._param('turn_speed', TURN_SPEED)

        self.front_half_angle = math.radians(
            self._param('front_half_angle_deg', FRONT_HALF_ANGLE_DEG))
        self.side_outer_angle = math.radians(
            self._param('side_outer_angle_deg', SIDE_OUTER_ANGLE_DEG))

        self.control_rate_hz = self._param(
            'control_rate_hz', CONTROL_RATE_HZ)
        self.scan_timeout = self._param('scan_timeout', SCAN_TIMEOUT)
        self.clear_confirm_cycles = self._param(
            'clear_confirm_cycles', CLEAR_CONFIRM_CYCLES)
        self.direction_margin = self._param(
            'direction_margin', DIRECTION_MARGIN)
        self.direction_memory_sec = self._param(
            'direction_memory_sec', DIRECTION_MEMORY_SEC)
        self.clearance_cap = self._param(
            'clearance_cap', CLEARANCE_CAP)
        self.min_usable_fraction = self._param(
            'min_usable_fraction', MIN_USABLE_FRACTION)
        self.trapped_hold_sec = self._param(
            'trapped_hold_sec', TRAPPED_HOLD_SEC)

        self.slow_distance = max(
            self.slow_distance,
            self.safe_distance + 0.05
        )
        self.clear_distance = max(
            self.clear_distance,
            self.safe_distance + 0.05
        )

        self.max_turn_time = (
            1.5 * math.tau / max(self.turn_speed, 0.05)
        )

        self.cmd_pub = self.create_publisher(
            TwistStamped,
            '/diff_drive_controller/cmd_vel',
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.timer = self.create_timer(
            1.0 / self.control_rate_hz,
            self.control_loop
        )

        self.state = State.STOPPED

        self.last_scan_time = None
        self.front = None
        self.left = None
        self.right = None

        self.clear_count = 0
        self.avoid_started = 0.0

        self.last_direction = State.AVOID_LEFT
        self.last_avoid_end = -1e9
        self.hold_until = 0.0

        self.get_logger().info(
            f'Obstacle avoidance started: '
            f'safe={self.safe_distance:.2f} m, '
            f'slow={self.slow_distance:.2f} m, '
            f'forward={self.forward_speed:.2f} m/s, '
            f'turn={self.turn_speed:.2f} rad/s. '
            f'Waiting for /scan...'
        )

    def _param(self, name, default):
        self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def _fmt(distance):
        return 'n/a' if distance is None else f'{distance:.2f}'

    def clearance(self, distance):
        if distance is None:
            return 0.0
        return min(distance, self.clearance_cap)

    def publish_cmd(self, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(linear)
        msg.twist.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    def stop_robot(self):
        self.publish_cmd(0.0, 0.0)

    def scan_callback(self, scan):
        self.front, self.left, self.right = self.process_scan(scan)
        self.last_scan_time = self.now_sec()

    def process_scan(self, scan):
        best = {
            'front': math.inf,
            'left': math.inf,
            'right': math.inf
        }

        usable = {
            'front': 0,
            'left': 0,
            'right': 0
        }

        total = {
            'front': 0,
            'left': 0,
            'right': 0
        }

        for i, r in enumerate(scan.ranges):

            angle = math.remainder(
                scan.angle_min + i * scan.angle_increment,
                math.tau
            )

            if abs(angle) <= self.front_half_angle:
                sector = 'front'
            elif self.front_half_angle < angle <= self.side_outer_angle:
                sector = 'left'
            elif -self.side_outer_angle <= angle < -self.front_half_angle:
                sector = 'right'
            else:
                continue

            total[sector] += 1

            if math.isnan(r):
                continue

            if r > scan.range_max:
                usable[sector] += 1

            elif r < scan.range_min:
                continue

            else:
                usable[sector] += 1

                if r < best[sector]:
                    best[sector] = r

        result = []

        for sector in ('front', 'left', 'right'):
            if (
                total[sector] > 0
                and usable[sector] >=
                self.min_usable_fraction * total[sector]
            ):
                result.append(best[sector])
            else:
                result.append(None)

        return tuple(result)

    def scan_problem(self, now):
        if self.last_scan_time is None:
            return 'waiting for the first /scan message'

        age = now - self.last_scan_time

        if age > self.scan_timeout:
            return f'/scan is stale ({age:.1f} s old)'

        if self.front is None:
            return 'no usable LiDAR readings in the front sector'

        return None

    def control_loop(self):
        now = self.now_sec()

        problem = self.scan_problem(now)

        if problem is not None:
            self.state = State.STOPPED
            self.stop_robot()

            self.get_logger().warning(
                f'Stopped: {problem}',
                throttle_duration_sec=2.0
            )

            return

        if self.state == State.STOPPED:

            if now < self.hold_until:
                self.stop_robot()
                return

            self.state = State.FORWARD

            self.get_logger().info(
                'LiDAR data OK. Resuming forward motion.'
            )

        if self.state == State.FORWARD:
            self.run_forward(self.front, now)

        else:
            self.run_avoid(self.front, now)

        self.get_logger().info(
            f'[{self.state.value}] '
            f'front={self._fmt(self.front)} m, '
            f'left={self._fmt(self.left)} m, '
            f'right={self._fmt(self.right)} m',
            throttle_duration_sec=3.0
        )

    def run_forward(self, front, now):

        if front < self.safe_distance:

            direction = self.choose_turn_direction(now)

            self.state = direction
            self.last_direction = direction
            self.avoid_started = now
            self.clear_count = 0

            side = (
                'LEFT'
                if direction == State.AVOID_LEFT
                else 'RIGHT'
            )

            self.get_logger().info(
                f'Obstacle detected! '
                f'Front distance: {front:.2f} m '
                f'(left {self._fmt(self.left)} m, '
                f'right {self._fmt(self.right)} m). '
                f'Turning {side}.'
            )

            self.publish_cmd(
                0.0,
                self.turn_command(direction)
            )

            return

        if front < self.slow_distance:

            ratio = (
                (front - self.safe_distance)
                / (self.slow_distance - self.safe_distance)
            )

            speed = min(
                self.forward_speed,
                max(
                    self.min_forward_speed,
                    self.forward_speed * ratio
                )
            )

            self.get_logger().info(
                f'Obstacle ahead at {front:.2f} m. '
                f'Slowing to {speed:.2f} m/s.',
                throttle_duration_sec=2.0
            )

        else:
            speed = self.forward_speed

        self.publish_cmd(speed, 0.0)

    def run_avoid(self, front, now):

        if front >= self.clear_distance:
            self.clear_count += 1
        else:
            self.clear_count = 0

        if self.clear_count >= self.clear_confirm_cycles:

            self.last_avoid_end = now
            self.state = State.FORWARD

            self.get_logger().info(
                f'Front is clear ({front:.2f} m). '
                f'Returning to forward motion.'
            )

            self.run_forward(front, now)
            return

        if now - self.avoid_started > self.max_turn_time:

            self.state = State.STOPPED
            self.hold_until = now + self.trapped_hold_sec

            self.stop_robot()

            self.get_logger().warning(
                f'No clear direction found after '
                f'{self.max_turn_time:.0f} s of turning. '
                f'Pausing for {self.trapped_hold_sec:.0f} s.'
            )

            return

        self.publish_cmd(
            0.0,
            self.turn_command(self.state)
        )

    def turn_command(self, direction):
        if direction == State.AVOID_LEFT:
            return self.turn_speed
        return -self.turn_speed

    def choose_turn_direction(self, now):

        left = self.clearance(self.left)
        right = self.clearance(self.right)

        last_side = (
            left
            if self.last_direction == State.AVOID_LEFT
            else right
        )

        recently_turned = (
            now - self.last_avoid_end
        ) < self.direction_memory_sec

        if recently_turned and last_side > self.safe_distance:
            return self.last_direction

        if abs(left - right) < self.direction_margin:
            return self.last_direction

        if left > right:
            return State.AVOID_LEFT

        return State.AVOID_RIGHT

    def send_stop_on_shutdown(self):
        try:
            for _ in range(3):
                self.stop_robot()
                time.sleep(0.05)
        except Exception as exc:
            print(
                f'[obstacle_avoidance] '
                f'could not publish final stop: {exc}'
            )


def _raise_keyboard_interrupt(signum, frame):
    raise KeyboardInterrupt


def main(args=None):

    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO
    )

    signal.signal(
        signal.SIGTERM,
        _raise_keyboard_interrupt
    )

    node = ObstacleAvoidance()

    try:
        rclpy.spin(node)

    except (
        KeyboardInterrupt,
        ExternalShutdownException
    ):
        pass

    finally:
        node.send_stop_on_shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
