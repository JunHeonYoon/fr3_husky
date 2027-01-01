#!/usr/bin/env python3
"""Apply the joint dynamics given as ROS parameters to a MuJoCo instance.

The parameters are joint_dynamics.<joint name>.<armature | damping |
frictionloss | delay>; the launch file gives them from the parameter files of
the robot. The MuJoCo backend only exposes a robot-agnostic parameter action.
"""

from __future__ import annotations

import math
from typing import Any

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from mujoco_ros_hardware.action import ApplyDynamicsParameters


class MujocoDynamicsLoader(Node):
    def __init__(self) -> None:
        super().__init__('mujoco_dynamics_loader',
                         automatically_declare_parameters_from_overrides=True)
        for name, value in (('action_name', 'apply_dynamics_parameters'),
                            ('transition_duration_sec', 0.5),
                            ('settling_duration_sec', 0.2),
                            ('server_timeout_sec', 60.0)):
            if not self.has_parameter(name):
                self.declare_parameter(name, value)

    @staticmethod
    def _number(entry: dict[str, Any], key: str, joint: str) -> float:
        value = float(entry[key])
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(f'{joint}.{key} must be finite and non-negative')
        return value

    def load_goal(self) -> ApplyDynamicsParameters.Goal | None:
        joints: dict[str, dict[str, Any]] = {}
        for name, parameter in self.get_parameters_by_prefix(
                'joint_dynamics').items():
            joint, _, key = name.rpartition('.')
            joints.setdefault(joint, {})[key] = parameter.value

        goal = ApplyDynamicsParameters.Goal()
        required = {'armature', 'damping', 'frictionloss', 'delay'}
        for joint in sorted(joints):
            entry = joints[joint]
            if set(entry) != required:
                raise ValueError(
                    f'joint_dynamics.{joint} must contain exactly '
                    f'{sorted(required)}')
            goal.joint_names.append(joint)
            goal.armature.append(self._number(entry, 'armature', joint))
            goal.damping.append(self._number(entry, 'damping', joint))
            goal.frictionloss.append(
                self._number(entry, 'frictionloss', joint))
            goal.actuator_names.append(joint)
            goal.actuator_delay.append(self._number(entry, 'delay', joint))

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
        except (KeyError, TypeError, ValueError) as error:
            self.get_logger().error(f'invalid joint dynamics: {error}')
            return 2
        if goal is None:
            self.get_logger().info(
                'no joint dynamics given; MuJoCo retains its MJCF defaults')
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
