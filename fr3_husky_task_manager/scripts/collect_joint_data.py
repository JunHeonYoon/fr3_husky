#!/usr/bin/python3
"""Run collision-checked FR3 excitation trajectories recorded by rosbag."""

from __future__ import annotations

import argparse
import copy
import json
import math
import random
import re
import sys
import time
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import yaml

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from fr3_husky_msgs.action import JointExcitation, MoveToJoint
from fr3_husky_msgs.msg import DigitalTwinSynchronization


DOF_PER_ARM = 7
EXCITATION_TYPES = {
    "hold": JointExcitation.Goal.HOLD,
    "sine": JointExcitation.Goal.SINE,
    "multisine": JointExcitation.Goal.MULTISINE,
    "chirp": JointExcitation.Goal.CHIRP,
}


@dataclass(frozen=True)
class Trajectory:
    trajectory_id: str
    dataset_split: str
    generalization_test: str
    family: str
    excitation: str
    configuration_id: str
    active_arm: str
    duration: float
    ramp_time: float
    motion_amplitude: List[float]
    torque_amplitude: List[float]
    frequency: List[float]
    end_frequency: List[float]
    phase: List[float]
    seed: int


def _slug(value: str) -> str:
    return re.sub(r"[^a-zA-Z0-9_.-]+", "-", value).strip("-")


def _configured_sides(config: Dict[str, Any]) -> List[str]:
    sides = [str(value) for value in config["robot"]["sides"]]
    joint_names = config["robot"]["joint_names"]
    if not sides or any(side not in ("left", "right") for side in sides):
        raise ValueError("robot.sides must contain left and/or right")
    if len(set(sides)) != len(sides) or len(joint_names) != DOF_PER_ARM * len(sides):
        raise ValueError("robot.sides and robot.joint_names are inconsistent")
    return sides


def _select_robot_side(config: Dict[str, Any], robot_side: str) -> Dict[str, Any]:
    requested = ["left", "right"] if robot_side == "dual" else [robot_side]
    configured = _configured_sides(config)
    if any(side not in configured for side in requested):
        raise ValueError(f"Configuration contains {configured}, not {requested}")

    selected = copy.deepcopy(config)
    indices: List[int] = []
    for side in requested:
        offset = configured.index(side) * DOF_PER_ARM
        indices.extend(range(offset, offset + DOF_PER_ARM))
    selected["robot"]["sides"] = requested
    selected["robot"]["joint_names"] = [
        config["robot"]["joint_names"][index] for index in indices
    ]
    full_dof = DOF_PER_ARM * len(configured)
    for configuration in selected["configurations"].values():
        if len(configuration["positions"]) != full_dof:
            raise ValueError("Every configuration must match the configured robot DOF")
        configuration["positions"] = [configuration["positions"][index] for index in indices]
    for key in ("stiffness", "damping", "torque_limit"):
        values = selected["defaults"][key]
        if len(values) == full_dof:
            selected["defaults"][key] = [values[index] for index in indices]
    selected["defaults"]["workspace_links"] = [
        link for link in selected["defaults"].get("workspace_links", [])
        if not any(f"{side}_" in link for side in ("left", "right"))
        or any(f"{side}_" in link for side in requested)
    ]
    selected["defaults"]["collision_group"] = (
        "dual_fr3_arm" if len(requested) == 2 else f"{requested[0]}_fr3_arm"
    )
    return selected


def _vector_for_arms(
    active_arm: str,
    per_joint: Sequence[float],
    scale: float,
    sides: Sequence[str],
) -> List[float]:
    if len(per_joint) != DOF_PER_ARM:
        raise ValueError("Joint patterns must contain seven values")
    result = [0.0] * (DOF_PER_ARM * len(sides))
    active_sides = list(sides) if active_arm == "both" else [active_arm]
    for side in active_sides:
        if side not in sides:
            raise ValueError(f"Active arm {side!r} is not present")
        offset = list(sides).index(side) * DOF_PER_ARM
        for joint, value in enumerate(per_joint):
            result[offset + joint] = scale * float(value)
    return result


def _phase_vector(
    active_arm: str,
    base_phase: Sequence[float],
    random_phase: bool,
    right_offset: float,
    sides: Sequence[str],
    rng: random.Random,
) -> List[float]:
    if len(base_phase) != DOF_PER_ARM:
        raise ValueError("Phase patterns must contain seven values")
    result = [0.0] * (DOF_PER_ARM * len(sides))
    active_sides = list(sides) if active_arm == "both" else [active_arm]
    for side in active_sides:
        offset = list(sides).index(side) * DOF_PER_ARM
        side_offset = right_offset if side == "right" else 0.0
        for joint, value in enumerate(base_phase):
            phase = rng.uniform(-math.pi, math.pi) if random_phase else float(value)
            result[offset + joint] = phase + side_offset
    return result


def expand_trajectories(config: Dict[str, Any], group: str) -> List[Trajectory]:
    sides = _configured_sides(config)
    base_seed = int(config["experiment"]["seed"])
    trajectories: List[Trajectory] = []
    for trajectory_set in config["trajectory_sets"]:
        if group not in trajectory_set.get("groups", ["pilot", "all"]):
            continue
        dataset_split = str(trajectory_set["dataset_split"])
        if dataset_split not in ("train", "validation", "test"):
            raise ValueError(f"Invalid dataset split {dataset_split!r}")
        excitation = str(trajectory_set["excitation"])
        if excitation not in EXCITATION_TYPES:
            raise ValueError(f"Unknown excitation {excitation!r}")
        patterns = trajectory_set["patterns"]
        configurations = trajectory_set["configurations"]
        conditions = trajectory_set["conditions"]
        arms = trajectory_set["arms"]
        repeats = int(trajectory_set.get("repeats", 1))
        for configuration_id in configurations:
            if configuration_id not in config["configurations"]:
                raise ValueError(f"Unknown configuration {configuration_id!r}")
            for requested_arm in arms:
                active_arm = requested_arm
                if requested_arm == "both" and len(sides) == 1:
                    active_arm = sides[0]
                if active_arm != "both" and active_arm not in sides:
                    continue
                for pattern in patterns:
                    weights = [float(value) for value in pattern["weights"]]
                    multipliers = [
                        float(value)
                        for value in pattern.get("frequency_multipliers", [1.0] * 7)
                    ]
                    base_phase = [float(value) for value in pattern.get("phase", [0.0] * 7)]
                    for condition_index, condition in enumerate(conditions):
                        for repeat in range(repeats):
                            index = len(trajectories)
                            seed = base_seed + 1009 * index + repeat
                            rng = random.Random(seed)
                            start_frequency = float(condition["frequency"])
                            end_frequency = float(condition.get("end_frequency", start_frequency))
                            frequency = _vector_for_arms(
                                active_arm, multipliers, start_frequency, sides
                            )
                            # Inactive joints still need legal positive frequencies.
                            frequency = [value if value > 0.0 else start_frequency for value in frequency]
                            end = _vector_for_arms(active_arm, multipliers, end_frequency, sides)
                            end = [value if value > 0.0 else end_frequency for value in end]
                            trajectory_id = _slug(
                                f"{index:04d}_{trajectory_set['name']}_{configuration_id}_"
                                f"{active_arm}_{pattern['name']}_c{condition_index}_r{repeat}"
                            )
                            trajectories.append(Trajectory(
                                trajectory_id=trajectory_id,
                                dataset_split=dataset_split,
                                generalization_test=str(
                                    trajectory_set.get("generalization_test", "identification")
                                ),
                                family=str(trajectory_set["family"]),
                                excitation=excitation,
                                configuration_id=str(configuration_id),
                                active_arm=active_arm,
                                duration=float(condition.get("duration", config["defaults"]["duration"])),
                                ramp_time=float(condition.get("ramp_time", config["defaults"]["ramp_time"])),
                                motion_amplitude=_vector_for_arms(
                                    active_arm, weights, float(condition["motion_amplitude"]), sides
                                ),
                                torque_amplitude=_vector_for_arms(
                                    active_arm, weights, float(condition.get("torque_amplitude", 0.0)), sides
                                ),
                                frequency=frequency,
                                end_frequency=end if excitation == "chirp" else [],
                                phase=_phase_vector(
                                    active_arm,
                                    base_phase,
                                    bool(pattern.get("random_phase", False)),
                                    float(pattern.get("right_phase_offset", math.pi)),
                                    sides,
                                    rng,
                                ),
                                seed=seed,
                            ))
    identifiers = [trajectory.trajectory_id for trajectory in trajectories]
    if len(identifiers) != len(set(identifiers)):
        raise ValueError("Trajectory identifiers are not unique")
    return trajectories


class DataCollectionNode(Node):
    def __init__(self, config: Dict[str, Any]):
        super().__init__("joint_data_collection")
        ros = config["ros"]
        self._move_client = ActionClient(self, MoveToJoint, ros["move_action"])
        self._excitation_client = ActionClient(self, JointExcitation, ros["excitation_action"])
        self._joint_state_topic = str(ros["joint_state_topic"])
        self._latest_state: Dict[str, Tuple[float, float]] = {}
        self._last_joint_state_time = 0.0
        self.create_subscription(JointState, self._joint_state_topic, self._joint_state_cb, 20)

        self._synchronization_topic = str(ros["synchronization_topic"])
        self._synchronization_event: Optional[DigitalTwinSynchronization] = None
        self.create_subscription(
            DigitalTwinSynchronization,
            self._synchronization_topic,
            self._synchronization_callback,
            10,
        )
        self._synchronization_client = self.create_client(
            Trigger, str(ros["synchronization_service"])
        )

        self._metadata_topic = str(ros["trajectory_metadata_topic"])
        metadata_qos = QoSProfile(
            depth=50,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._metadata_publisher = self.create_publisher(String, self._metadata_topic, metadata_qos)

    def _joint_state_cb(self, message: JointState) -> None:
        velocities = list(message.velocity)
        velocities.extend([math.nan] * max(0, len(message.name) - len(velocities)))
        self._latest_state = {
            name: (float(position), float(velocity))
            for name, position, velocity in zip(message.name, message.position, velocities)
        }
        self._last_joint_state_time = time.monotonic()

    def _synchronization_callback(self, message: DigitalTwinSynchronization) -> None:
        self._synchronization_event = message

    def _wait_future(self, future: Any, timeout: float, description: str) -> Any:
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not future.done():
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise TimeoutError(f"Timed out waiting for {description}")
            rclpy.spin_once(self, timeout_sec=min(0.1, remaining))
        if not future.done():
            raise RuntimeError(f"Interrupted while waiting for {description}")
        if future.exception() is not None:
            raise RuntimeError(f"{description} failed: {future.exception()}")
        return future.result()

    def wait_for_interfaces(self, timeout: float) -> None:
        self.wait_for_validation_interfaces(timeout)
        if not self._excitation_client.wait_for_server(timeout_sec=timeout):
            raise RuntimeError("JointExcitation action server is unavailable")

    def wait_for_validation_interfaces(self, timeout: float) -> None:
        if not self._move_client.wait_for_server(timeout_sec=timeout):
            raise RuntimeError("MoveToJoint action server is unavailable")
        if not self._synchronization_client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("Digital-twin synchronization service is unavailable")
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if self.count_subscribers(self._metadata_topic) > 0:
                return
            rclpy.spin_once(self, timeout_sec=0.05)
        raise RuntimeError(
            f"No rosbag subscriber on {self._metadata_topic!r}; start use_twin first"
        )

    def publish_metadata(self, event: str, payload: Dict[str, Any]) -> None:
        message = String()
        message.data = json.dumps(
            {"event": event, "ros_time_ns": self.get_clock().now().nanoseconds, **payload},
            sort_keys=True,
            separators=(",", ":"),
        )
        self._metadata_publisher.publish(message)

    def move_to_configuration(
        self,
        joint_names: Sequence[str],
        positions: Sequence[float],
        settings: Dict[str, Any],
    ) -> float:
        goal = MoveToJoint.Goal()
        goal.joint_names = list(joint_names)
        goal.target_positions = [float(value) for value in positions]
        goal.max_velocity_scaling_factor = float(settings["velocity_scaling"])
        goal.max_acceleration_scaling_factor = float(settings["acceleration_scaling"])
        handle = self._wait_future(
            self._move_client.send_goal_async(goal),
            float(settings["goal_response_timeout"]),
            "MoveToJoint goal response",
        )
        if not handle.accepted:
            raise RuntimeError("MoveToJoint goal was rejected")
        wrapped = self._wait_future(
            handle.get_result_async(),
            float(settings["motion_timeout"]),
            "MoveToJoint result",
        )
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED or not wrapped.result.success:
            raise RuntimeError(f"MoveToJoint failed: {wrapped.result.message}")
        return self._wait_until_settled(joint_names, positions, settings)

    def _wait_until_settled(
        self,
        joint_names: Sequence[str],
        positions: Sequence[float],
        settings: Dict[str, Any],
    ) -> float:
        deadline = time.monotonic() + float(settings["settling_timeout"])
        stable_since: Optional[float] = None
        maximum_error = math.inf
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if any(name not in self._latest_state for name in joint_names):
                continue
            if time.monotonic() - self._last_joint_state_time > float(settings["state_timeout"]):
                stable_since = None
                continue
            maximum_error = max(
                abs(self._latest_state[name][0] - float(target))
                for name, target in zip(joint_names, positions)
            )
            velocities = [abs(self._latest_state[name][1]) for name in joint_names]
            settled = (
                maximum_error <= float(settings["settle_position"])
                and all(math.isfinite(value) and value <= float(settings["settle_velocity"])
                        for value in velocities)
            )
            if settled:
                if stable_since is None:
                    stable_since = time.monotonic()
                elif time.monotonic() - stable_since >= float(settings["settle_duration"]):
                    return maximum_error
            else:
                stable_since = None
        raise TimeoutError(f"Robot did not settle; maximum error={maximum_error:.6f} rad")

    def synchronize(self, timeout: float) -> Dict[str, Any]:
        previous_id = (
            int(self._synchronization_event.synchronization_id)
            if self._synchronization_event is not None else -1
        )
        response = self._wait_future(
            self._synchronization_client.call_async(Trigger.Request()), timeout,
            "digital-twin synchronization response",
        )
        if not response.success:
            raise RuntimeError(response.message)
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            event = self._synchronization_event
            if event is not None and int(event.synchronization_id) > previous_id:
                if not event.success:
                    raise RuntimeError(event.message)
                return {
                    "command_cycle_id": int(event.command_cycle_id),
                    "synchronization_id": int(event.synchronization_id),
                    "joint_count": int(event.joint_count),
                }
            rclpy.spin_once(self, timeout_sec=0.02)
        raise TimeoutError("Timed out waiting for digital-twin synchronization event")

    def run_excitation(
        self, trajectory: Trajectory, defaults: Dict[str, Any], feedback_period: float
    ) -> Dict[str, Any]:
        goal = JointExcitation.Goal()
        goal.excitation_type = EXCITATION_TYPES[trajectory.excitation]
        goal.active_arm = trajectory.active_arm
        goal.collision_group = str(defaults["collision_group"])
        goal.workspace_frame = str(defaults["workspace_frame"])
        goal.workspace_links = [str(value) for value in defaults["workspace_links"]]
        goal.workspace_min_y = float(defaults["workspace_min_y"])
        goal.workspace_max_y = float(defaults["workspace_max_y"])
        goal.duration = trajectory.duration
        goal.ramp_time = trajectory.ramp_time
        goal.motion_amplitude = trajectory.motion_amplitude
        goal.torque_amplitude = trajectory.torque_amplitude
        goal.frequency = trajectory.frequency
        goal.end_frequency = trajectory.end_frequency
        goal.phase = trajectory.phase
        goal.stiffness = [float(value) for value in defaults["stiffness"]]
        goal.damping = [float(value) for value in defaults["damping"]]
        goal.torque_limit = [float(value) for value in defaults["torque_limit"]]
        goal.max_position_deviation = float(defaults["max_position_deviation"])
        goal.max_tracking_error = float(defaults.get("max_tracking_error", 0.0))
        goal.max_velocity = float(defaults["max_velocity"])
        goal.auto_scale_motion = bool(defaults["auto_scale_motion"])
        goal.min_motion_scale = float(defaults["min_motion_scale"])

        last_feedback = 0.0
        def feedback_callback(message: Any) -> None:
            nonlocal last_feedback
            now = time.monotonic()
            if now - last_feedback >= feedback_period:
                self.get_logger().info(
                    f"{trajectory.trajectory_id}: {100.0 * message.feedback.progress:.1f}%"
                )
                last_feedback = now

        handle = self._wait_future(
            self._excitation_client.send_goal_async(goal, feedback_callback=feedback_callback),
            float(defaults["goal_response_timeout"]),
            "JointExcitation goal response",
        )
        if not handle.accepted:
            raise RuntimeError("JointExcitation goal was rejected")
        wrapped = self._wait_future(
            handle.get_result_async(),
            trajectory.duration + float(defaults["preflight_timeout"]),
            "JointExcitation result",
        )
        result = wrapped.result
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED or not result.success:
            raise RuntimeError(f"JointExcitation failed: {result.message}")
        return {
            "message": str(result.message),
            "samples": int(result.samples),
            "collision_checks": int(result.collision_checks),
            "preflight_checks": int(result.preflight_checks),
            "applied_motion_scale": float(result.applied_motion_scale),
        }


def run_experiment(
    config: Dict[str, Any], trajectories: Sequence[Trajectory], group: str,
    continue_on_failure: bool,
) -> int:
    rclpy.init()
    node = DataCollectionNode(config)
    failures = 0
    experiment_id = _slug(
        f"{config['experiment']['name']}_"
        f"{datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')}"
    )
    try:
        node.wait_for_interfaces(float(config["defaults"]["server_timeout"]))
        node.publish_metadata("experiment_start", {
            "experiment_id": experiment_id,
            "trajectory_group": group,
            "trajectory_count": len(trajectories),
            "robot_sides": _configured_sides(config),
        })
        joint_names = [str(value) for value in config["robot"]["joint_names"]]
        for index, trajectory in enumerate(trajectories, start=1):
            positions = [
                float(value)
                for value in config["configurations"][trajectory.configuration_id]["positions"]
            ]
            record = {
                "experiment_id": experiment_id,
                "trajectory_index": index,
                "trajectory_count": len(trajectories),
                "trajectory": asdict(trajectory),
                "joint_names": joint_names,
                "initial_positions": positions,
                "controller": {
                    key: config["defaults"][key]
                    for key in ("stiffness", "damping", "torque_limit")
                },
            }
            node.publish_metadata("trajectory_start", record)
            node.get_logger().info(
                f"[{index}/{len(trajectories)}] {trajectory.trajectory_id} "
                f"({trajectory.dataset_split})"
            )
            try:
                settled_error = node.move_to_configuration(
                    joint_names, positions, config["move_to_configuration"]
                )
                synchronization = node.synchronize(float(config["ros"]["synchronization_timeout"]))
                result = node.run_excitation(
                    trajectory, config["defaults"],
                    float(config["experiment"]["feedback_period"]),
                )
                node.publish_metadata("trajectory_succeeded", {
                    **record,
                    "settled_max_error": settled_error,
                    "synchronization": synchronization,
                    "result": result,
                })
            except Exception as error:
                failures += 1
                node.publish_metadata("trajectory_failed", {**record, "error": str(error)})
                node.get_logger().error(f"{trajectory.trajectory_id} failed: {error}")
                if not continue_on_failure:
                    break
        node.publish_metadata("experiment_finished", {
            "experiment_id": experiment_id,
            "attempted": index if trajectories else 0,
            "failures": failures,
        })
        # Allow the reliable recorder subscription to drain the final event.
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.02)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0 if failures == 0 else 2


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--robot-side", required=True, choices=("left", "right", "dual"))
    parser.add_argument(
        "--trajectory-group", choices=("pilot", "all", "validation", "test"), default="all"
    )
    parser.add_argument("--max-trajectories", type=int, default=0)
    parser.add_argument("--continue-on-failure", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    config = _select_robot_side(yaml.safe_load(args.config.read_text()), args.robot_side)
    trajectories = expand_trajectories(config, args.trajectory_group)
    if args.max_trajectories > 0:
        trajectories = trajectories[:args.max_trajectories]
    if not trajectories:
        raise RuntimeError("No trajectories selected")
    summary = {
        "robot_side": args.robot_side,
        "trajectory_group": args.trajectory_group,
        "trajectory_count": len(trajectories),
        "dataset_split_counts": {
            split: sum(item.dataset_split == split for item in trajectories)
            for split in ("train", "validation", "test")
        },
    }
    print(json.dumps(summary, indent=2, sort_keys=True))
    if args.dry_run:
        return 0
    return run_experiment(config, trajectories, args.trajectory_group, args.continue_on_failure)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
