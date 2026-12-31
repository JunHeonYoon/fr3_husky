#!/usr/bin/env python3
"""Load per-arm FR3 calibration YAML and apply it to a MuJoCo instance.

Robot-specific file discovery and validation deliberately live in this package;
the MuJoCo backend only exposes a robot-agnostic parameter action.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
import yaml

from mujoco_ros_hardware.action import ApplyDynamicsParameters


class MujocoDynamicsLoader(Node):
    def __init__(self) -> None:
        super().__init__('mujoco_dynamics_loader')
        self.declare_parameter('robot_sides', ['left'])
        self.declare_parameter('action_name', 'apply_dynamics_parameters')
        self.declare_parameter('transition_duration_sec', 0.5)
        self.declare_parameter('settling_duration_sec', 0.2)
        self.declare_parameter('server_timeout_sec', 60.0)

    @staticmethod
    def _number(entry: dict[str, Any], key: str, joint: str) -> float:
        value = float(entry[key])
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(f'{joint}.{key} must be finite and non-negative')
        return value

    def load_goal(self) -> ApplyDynamicsParameters.Goal | None:
        sides = [str(value).lower() for value in
                 self.get_parameter('robot_sides').value]
        if not sides or any(side not in ('left', 'right') for side in sides):
            raise ValueError('robot_sides must contain left and/or right')

        config_dir = Path(get_package_share_directory(
            'fr3_husky_description')) / 'config' / 'dynamics'
        goal = ApplyDynamicsParameters.Goal()
        missing: list[str] = []
        for side in sides:
            path = config_dir / f'{side}_fr3_dynamics.yaml'
            if not path.is_file():
                missing.append(str(path))
                continue
            document = yaml.safe_load(path.read_text(encoding='utf-8')) or {}
            expected = [f'joint{index}' for index in range(1, 8)]
            if set(document) != set(expected):
                raise ValueError(
                    f'{path} must contain exactly joint1 through joint7')
            for local_joint in expected:
                entry = document[local_joint]
                joint = f'{side}_fr3_{local_joint}'
                required = {'armature', 'damping', 'frictionloss', 'delay'}
                if set(entry) != required:
                    raise ValueError(
                        f'{path}:{local_joint} must contain exactly '
                        f'{sorted(required)}')
                goal.joint_names.append(joint)
                goal.armature.append(
                    self._number(entry, 'armature', local_joint))
                goal.damping.append(
                    self._number(entry, 'damping', local_joint))
                goal.frictionloss.append(
                    self._number(entry, 'frictionloss', local_joint))
                goal.actuator_names.append(joint)
                goal.actuator_delay.append(
                    self._number(entry, 'delay', local_joint))
            self.get_logger().info(f'loaded calibration: {path}')

        if missing:
            self.get_logger().warn(
                'no calibration for: ' + ', '.join(missing) +
                '; those arms retain MJCF defaults')
        if not goal.joint_names:
            return None
        goal.generation = 0
        goal.apply_policy = ApplyDynamicsParameters.Goal.BLEND_LIVE
        goal.transition_duration_sec = float(
            self.get_parameter('transition_duration_sec').value)
        goal.settling_duration_sec = float(
            self.get_parameter('settling_duration_sec').value)
        goal.maximum_joint_velocity = 0.0
        goal.quiet_duration_sec = 0.0
        goal.start_timeout_sec = 0.0
        return goal

    def run(self) -> int:
        try:
            goal = self.load_goal()
        except (KeyError, TypeError, ValueError, yaml.YAMLError) as error:
            self.get_logger().error(f'invalid dynamics calibration: {error}')
            return 2
        if goal is None:
            self.get_logger().info('no FR3 dynamics calibration to apply')
            return 0

        action_name = str(self.get_parameter('action_name').value)
        client = ActionClient(self, ApplyDynamicsParameters, action_name)
        timeout = float(self.get_parameter('server_timeout_sec').value)
        if not client.wait_for_server(timeout_sec=timeout):
            self.get_logger().error(
                f'dynamics action unavailable after {timeout:.1f}s: {action_name}')
            return 3

        def feedback_callback(message: Any) -> None:
            feedback = message.feedback
            self.get_logger().info(
                f'dynamics generation={feedback.generation} '
                f'phase={feedback.phase} progress={feedback.progress:.1%}')

        future = client.send_goal_async(goal, feedback_callback=feedback_callback)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error('dynamics action goal was rejected')
            return 4
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped = result_future.result()
        if wrapped is None or not wrapped.result.success:
            message = 'no result' if wrapped is None else wrapped.result.message
            self.get_logger().error(f'dynamics update failed: {message}')
            return 5
        result = wrapped.result
        self.get_logger().info(
            f'applied generation {result.applied_generation}: {result.message}')
        return 0


def main() -> None:
    rclpy.init()
    node = MujocoDynamicsLoader()
    try:
        code = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
