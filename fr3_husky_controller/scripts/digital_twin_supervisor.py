#!/usr/bin/env python3
"""Coordinate initial/periodic MuJoCo state sync and fail-together health."""

import math
import os
import time

import rclpy
from controller_manager_msgs.srv import SwitchController
from fr3_husky_msgs.msg import DigitalTwinCommand, DigitalTwinStateBatch, DigitalTwinSynchronization
from franka_msgs.msg import FrankaRobotState
from mujoco_ros_hardware.srv import SetJointState
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger


class DigitalTwinSupervisor(Node):
    def __init__(self):
        super().__init__('digital_twin_supervisor')
        self.declare_parameter('command_topic', '/digital_twin/command')
        self.declare_parameter('feedback_topic', '/mujoco/digital_twin/state_batch')
        self.declare_parameter('backend_service', '/mujoco/set_joint_state')
        self.declare_parameter('synchronization_service', '/mujoco/digital_twin/synchronize')
        self.declare_parameter('synchronize_on_start', True)
        self.declare_parameter('synchronization_period_cycles', 0)
        self.declare_parameter('synchronization_joint_names', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('joint_state_topics', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('robot_state_topics', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('require_robot_time', True)
        self.declare_parameter('state_source_timeout_ms', 250)
        self.declare_parameter('max_state_source_skew_ms', 120)
        self.declare_parameter('allow_missing_joint_velocity', False)
        self.declare_parameter('verify_applied_state_tolerance', 1.0e-9)
        self.declare_parameter('startup_timeout_sec', 30.0)
        self.declare_parameter('real_state_timeout_ms', 20)
        self.declare_parameter('robot_time_timeout_ms', 250)
        self.declare_parameter('sim_state_timeout_ms', 50)
        self.declare_parameter('watchdog_enabled', True)
        self.declare_parameter('real_controller_manager', '/controller_manager')
        self.declare_parameter('sim_controller_manager', '/mujoco/controller_manager')
        self.declare_parameter('real_controller_name', 'dual_fr3_action_controller')
        self.declare_parameter('sim_controller_name', 'dual_fr3_digital_twin_controller')

        self.synchronize_on_start = self.get_parameter('synchronize_on_start').value
        self.require_robot_time = bool(self.get_parameter('require_robot_time').value)
        self.synchronization_period_cycles = int(self.get_parameter('synchronization_period_cycles').value)
        if self.synchronization_period_cycles < 0:
            raise ValueError('synchronization_period_cycles must be >= 0')
        self.synchronization_joint_names = list(self.get_parameter('synchronization_joint_names').value)
        if len(self.synchronization_joint_names) != len(set(self.synchronization_joint_names)):
            raise ValueError('synchronization_joint_names must not contain duplicates')
        self.source_timeout = (
            float(self.get_parameter('state_source_timeout_ms').value) / 1000.0)
        if self.source_timeout <= 0.0:
            raise ValueError('state_source_timeout_ms must be > 0')
        self.max_source_skew = (
            float(self.get_parameter('max_state_source_skew_ms').value) / 1000.0)
        if self.max_source_skew < 0.0:
            raise ValueError('max_state_source_skew_ms must be >= 0')
        self.allow_missing_joint_velocity = bool(
            self.get_parameter('allow_missing_joint_velocity').value)
        self.verify_tolerance = float(
            self.get_parameter('verify_applied_state_tolerance').value)
        if self.verify_tolerance < 0.0:
            raise ValueError('verify_applied_state_tolerance must be >= 0')

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=256,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.latest_command = None
        self.last_command_wall = None
        self.last_feedback_wall = None
        self.last_synchronization_cycle = None
        self.synchronization_pending = False
        self.synchronization_id = 0
        self.start_wall = time.monotonic()
        self.ever_healthy = False
        self.shutting_down = False
        self.scalar_state = {}
        self.robot_progress = {}
        self.last_synchronization_block_log = 0.0
        self.last_synchronization_info_log = 0.0

        self.create_subscription(
            DigitalTwinCommand, self.get_parameter('command_topic').value,
            self._command_callback, qos)
        self.create_subscription(
            DigitalTwinStateBatch, self.get_parameter('feedback_topic').value,
            self._feedback_callback, qos)
        joint_state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=32,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.joint_state_subscriptions = []
        for topic in self.get_parameter('joint_state_topics').value:
            self.joint_state_subscriptions.append(self.create_subscription(
                JointState, topic, self._joint_state_callback, joint_state_qos))
        self.robot_state_subscriptions = []
        for topic in self.get_parameter('robot_state_topics').value:
            self.robot_progress[topic] = {
                'robot_time': None,
                'last_receive_wall': None,
                'last_advance_wall': None,
            }
            self.robot_state_subscriptions.append(self.create_subscription(
                FrankaRobotState, topic,
                lambda message, source_topic=topic:
                self._robot_state_callback(source_topic, message),
                joint_state_qos))
        self.event_publisher = self.create_publisher(DigitalTwinSynchronization, '/digital_twin/synchronization', 10)
        self.backend_client = self.create_client(
            SetJointState, self.get_parameter('backend_service').value)
        self.create_service(
            Trigger, self.get_parameter('synchronization_service').value,
            self._synchronization_service_callback)

        self.real_switch = self.create_client(
            SwitchController,
            self.get_parameter('real_controller_manager').value + '/switch_controller')
        self.sim_switch = self.create_client(
            SwitchController,
            self.get_parameter('sim_controller_manager').value + '/switch_controller')
        self.create_timer(0.02, self._watchdog)
        self.add_on_set_parameters_callback(self._parameter_update_callback)
        self.get_logger().info(
            f'Digital twin manager ready: synchronization_period_cycles={self.synchronization_period_cycles} '
            f'(0=initial synchronization only), synchronize_on_start={self.synchronize_on_start}, '
            f'joints={len(self.synchronization_joint_names)}')

    def _parameter_update_callback(self, parameters):
        """Apply the runtime-selectable observer interval atomically.

        Setting the ROS parameter previously changed only the parameter server
        value because ``synchronization_period_cycles`` was copied once in ``__init__``.
        Keep the hot path allocation-free and update the cached integer here.
        """
        requested_period = self.synchronization_period_cycles
        for parameter in parameters:
            if parameter.name != 'synchronization_period_cycles':
                continue
            if parameter.type_ != Parameter.Type.INTEGER:
                return SetParametersResult(
                    successful=False,
                    reason='synchronization_period_cycles must be an integer')
            requested_period = int(parameter.value)
            if requested_period < 0:
                return SetParametersResult(
                    successful=False,
                    reason='synchronization_period_cycles must be >= 0')
        if requested_period != self.synchronization_period_cycles:
            previous = self.synchronization_period_cycles
            self.synchronization_period_cycles = requested_period
            self.get_logger().info(
                f'synchronization_period_cycles updated at runtime: '
                f'{previous} -> {requested_period}')
        return SetParametersResult(successful=True)

    def _command_callback(self, message):
        self.latest_command = message
        self.last_command_wall = time.monotonic()
        if (len(message.joint_names) == len(message.position) and
                len(message.joint_names) == len(message.velocity)):
            receipt_time = time.monotonic()
            for name, position, velocity in zip(
                    message.joint_names, message.position, message.velocity):
                if name in self.synchronization_joint_names:
                    self.scalar_state[name] = (
                        float(position), float(velocity), receipt_time)
        if self.synchronization_pending:
            return
        if self.synchronize_on_start and self.last_synchronization_cycle is None:
            self._request_synchronization('startup')
            return
        if self.synchronization_period_cycles > 0 and self.last_synchronization_cycle is not None:
            if message.cycle_id - self.last_synchronization_cycle >= self.synchronization_period_cycles:
                self._request_synchronization(f'periodic_{self.synchronization_period_cycles}_steps')

    def _feedback_callback(self, _message):
        self.last_feedback_wall = time.monotonic()

    def _joint_state_callback(self, message):
        receipt_time = time.monotonic()
        position_count = len(message.position)
        velocity_count = len(message.velocity)
        for index, name in enumerate(message.name):
            if name not in self.synchronization_joint_names or index >= position_count:
                continue
            if index < velocity_count:
                velocity = float(message.velocity[index])
            elif self.allow_missing_joint_velocity:
                velocity = 0.0
            else:
                continue
            position = float(message.position[index])
            if math.isfinite(position) and math.isfinite(velocity):
                self.scalar_state[name] = (position, velocity, receipt_time)

    def _robot_state_callback(self, topic, message):
        """Track FCI robot time, which stops advancing if a worker loses FCI."""
        now = time.monotonic()
        robot_time = float(message.time)
        if not math.isfinite(robot_time):
            return
        progress = self.robot_progress[topic]
        previous = progress['robot_time']
        progress['last_receive_wall'] = now
        if previous is None or robot_time > previous + 1.0e-9:
            progress['last_advance_wall'] = now
        elif robot_time < previous:
            # A fresh FCI session resets robot time.  Treat the reset itself as
            # progress; subsequent samples still have to keep advancing.
            progress['last_advance_wall'] = now
        progress['robot_time'] = robot_time

    def _synchronization_service_callback(self, _request, response):
        if self.latest_command is None:
            response.success = False
            response.message = 'No real command/state sample has been received yet.'
            return response
        if self.synchronization_pending:
            response.success = False
            response.message = 'A synchronization request is already pending.'
            return response
        queued, detail = self._request_synchronization('manual_service')
        response.success = queued
        response.message = detail
        return response

    def _request_synchronization(self, reason):
        if self.latest_command is None or self.synchronization_pending:
            return False, 'No synchronization request was queued.'
        if not self.backend_client.service_is_ready():
            return False, 'MuJoCo set_joint_state service is not ready.'
        message = self.latest_command
        request, missing = self._build_synchronization_request()
        if missing:
            detail = 'Synchronization waiting for fresh state: ' + ', '.join(missing)
            now = time.monotonic()
            if reason != 'manual_service' and now - self.last_synchronization_block_log >= 2.0:
                self.get_logger().warning(detail)
                self.last_synchronization_block_log = now
            return False, detail
        self.synchronization_pending = True
        future = self.backend_client.call_async(request)
        future.add_done_callback(
            lambda result, source_cycle=message.cycle_id, why=reason,
                   expected_qpos=list(request.qpos), expected_qvel=list(request.qvel):
            self._synchronization_complete(
                result, source_cycle, why, expected_qpos, expected_qvel))
        return True, 'Synchronization queued for the latest real cycle.'

    def _build_synchronization_request(self):
        now = time.monotonic()
        missing = []
        source_receipt_times = []
        request = SetJointState.Request()

        for name in self.synchronization_joint_names:
            state = self.scalar_state.get(name)
            if state is None:
                missing.append(f'{name}:not-received')
                continue
            position, velocity, receipt_time = state
            if now - receipt_time > self.source_timeout:
                missing.append(f'{name}:stale')
                continue
            if not math.isfinite(position) or not math.isfinite(velocity):
                missing.append(f'{name}:non-finite')
                continue
            request.joint_names.append(name)
            request.qpos.append(position)
            request.qvel.append(velocity)
            source_receipt_times.append(receipt_time)

        if not missing and source_receipt_times:
            source_skew = max(source_receipt_times) - min(source_receipt_times)
            if source_skew > self.max_source_skew:
                missing.append(
                    f'snapshot:skew={source_skew * 1000.0:.1f}ms>'
                    f'{self.max_source_skew * 1000.0:.1f}ms')

        if missing:
            return None, missing
        return request, []

    def _synchronization_complete(
            self, future, source_cycle, reason, expected_qpos, expected_qvel):
        self.synchronization_pending = False
        event = DigitalTwinSynchronization()
        event.stamp = self.get_clock().now().to_msg()
        event.command_cycle_id = source_cycle
        event.reason = reason
        try:
            response = future.result()
            verified = bool(response.success)
            verification_message = ''
            if verified:
                if (len(response.applied_qpos) != len(expected_qpos) or
                        len(response.applied_qvel) != len(expected_qvel)):
                    verified = False
                    verification_message = (
                        'backend readback dimension mismatch: expected '
                        f'{len(expected_qpos)}/{len(expected_qvel)}, received '
                        f'{len(response.applied_qpos)}/{len(response.applied_qvel)}')
                else:
                    qpos_error = max((abs(actual - expected) for actual, expected in zip(
                        response.applied_qpos, expected_qpos)), default=0.0)
                    qvel_error = max((abs(actual - expected) for actual, expected in zip(
                        response.applied_qvel, expected_qvel)), default=0.0)
                    if max(qpos_error, qvel_error) > self.verify_tolerance:
                        verified = False
                        verification_message = (
                            f'backend readback mismatch: qpos={qpos_error:.3e}, '
                            f'qvel={qvel_error:.3e}, tolerance={self.verify_tolerance:.3e}')
            event.success = verified
            event.joint_count = response.joints_applied
            event.message = verification_message or response.message
            if verified:
                self.synchronization_id += 1
                self.last_synchronization_cycle = source_cycle
                # A bounded system-identification simulation can synchronize at 50--100 Hz.  An
                # INFO line per reset floods stdout/rosout and needlessly adds
                # non-real-time load on the robot PC.  Keep one health line per
                # second at the default 20-step period; every reset is still
                # represented by the structured DigitalTwinSynchronization topic.
                now = time.monotonic()
                if (self.synchronization_id == 1 or
                        now - self.last_synchronization_info_log >= 1.0):
                    self.last_synchronization_info_log = now
                    self.get_logger().info(
                        f'Digital twin synchronized at real cycle {source_cycle}; '
                        f'segment={self.synchronization_id}, '
                        f'joints={response.joints_applied}')
            else:
                self.get_logger().error(f'Digital twin synchronization failed: {event.message}')
        except Exception as exception:  # noqa: BLE001 - ROS future boundary
            event.success = False
            event.message = str(exception)
            self.get_logger().error(f'Digital twin synchronization service failed: {exception}')
        event.synchronization_id = self.synchronization_id
        self.event_publisher.publish(event)

    def _watchdog(self):
        if self.shutting_down or not self.get_parameter('watchdog_enabled').value:
            return
        now = time.monotonic()
        startup_timeout = float(self.get_parameter('startup_timeout_sec').value)
        real_timeout = float(self.get_parameter('real_state_timeout_ms').value) / 1000.0
        robot_time_timeout = (
            float(self.get_parameter('robot_time_timeout_ms').value) / 1000.0)
        sim_timeout = float(self.get_parameter('sim_state_timeout_ms').value) / 1000.0

        stale_robot_topics = []
        if self.require_robot_time:
            for topic, progress in self.robot_progress.items():
                last_advance = progress['last_advance_wall']
                if last_advance is None or now - last_advance > robot_time_timeout:
                    stale_robot_topics.append(topic)

        if self.last_command_wall is None or self.last_feedback_wall is None:
            if now - self.start_wall > startup_timeout:
                self._fail_together('startup timeout waiting for real command and MuJoCo feedback')
            return

        if not self.ever_healthy:
            if (now - self.last_command_wall <= real_timeout and
                    now - self.last_feedback_wall <= sim_timeout and
                    not stale_robot_topics):
                self.ever_healthy = True
                required_streams = 'command, feedback, and FCI robot-time' \
                    if self.require_robot_time else 'command and feedback'
                self.get_logger().info(
                    f'Digital twin {required_streams} streams are simultaneously healthy.')
            elif now - self.start_wall > startup_timeout:
                self._fail_together(
                    'startup timeout before command and feedback were simultaneously fresh')
            return

        if now - self.last_command_wall > real_timeout:
            self._fail_together('real command/state stream timed out')
        elif stale_robot_topics:
            self._fail_together(
                'FCI robot time stopped advancing: ' + ', '.join(stale_robot_topics))
        elif now - self.last_feedback_wall > sim_timeout:
            self._fail_together('MuJoCo feedback stream timed out')

    def _fail_together(self, reason):
        if self.shutting_down:
            return
        self.shutting_down = True
        self.get_logger().fatal(f'Digital twin fail-together shutdown: {reason}')
        self._deactivate(
            self.real_switch, self.get_parameter('real_controller_name').value)
        self._deactivate(
            self.sim_switch, self.get_parameter('sim_controller_name').value)
        # Give controller-manager service requests a short opportunity to enter
        # safe deactivation before this required process exits and launch shuts down.
        self.create_timer(0.25, self._exit_process)

    @staticmethod
    def _deactivate(client, controller_name):
        if not client.service_is_ready():
            return
        request = SwitchController.Request()
        request.deactivate_controllers = [controller_name]
        request.strictness = SwitchController.Request.BEST_EFFORT
        request.activate_asap = True
        request.timeout.sec = 1
        client.call_async(request)

    def _exit_process(self):
        # Non-zero exit is intentional: launch treats digital_twin_supervisor as required
        # and tears down the complete real+MuJoCo graph.
        os._exit(2)


def main(args=None):
    rclpy.init(args=args)
    node = DigitalTwinSupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        # ROS 2 Humble can invalidate a subscription wait-set while SIGINT is
        # tearing down the context.  Suppress only that shutdown race; genuine
        # runtime failures while the context is healthy must still propagate.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
