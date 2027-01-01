#!/usr/bin/python3
"""Run ordinary collision-planned motions for nominal/identified comparison."""

from __future__ import annotations

import argparse
import copy
import json
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, Optional, Sequence

import yaml

import rclpy
from ament_index_python.packages import get_package_share_directory

from collect_joint_data import DataCollectionNode


def load_config(path: Path) -> Dict[str, Any]:
    config = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    required = {"experiment", "ros", "robot", "move_to_configuration", "sequence"}
    missing = required.difference(config)
    if missing:
        raise ValueError(f"Configuration is missing sections: {sorted(missing)}")
    joint_names = [str(value) for value in config["robot"]["joint_names"]]
    if len(joint_names) not in (7, 14) or len(joint_names) != len(set(joint_names)):
        raise ValueError("robot.joint_names must contain 7 or 14 unique names")
    if len(config["sequence"]) < 2:
        raise ValueError("sequence must contain an initial pose and at least one motion")
    used_names = set()
    for index, item in enumerate(config["sequence"]):
        name = str(item.get("name", ""))
        if not name or name in used_names:
            raise ValueError(f"sequence[{index}].name must be non-empty and unique")
        if len(item.get("positions", [])) != len(joint_names):
            raise ValueError(f"sequence[{index}] does not match the robot DOF")
        used_names.add(name)
    return config


def select_robot_side(config: Dict[str, Any], robot_side: str) -> Dict[str, Any]:
    selected = copy.deepcopy(config)
    joint_names = [str(value) for value in config["robot"]["joint_names"]]
    configured = [
        side for side in ("left", "right")
        if any(name.startswith(f"{side}_") for name in joint_names)
    ]
    requested = ["left", "right"] if robot_side == "dual" else [robot_side]
    if any(side not in configured for side in requested):
        raise ValueError(f"Configured sides are {configured}, not {requested}")
    indices = [
        index for side in requested for index, name in enumerate(joint_names)
        if name.startswith(f"{side}_")
    ]
    selected["robot"]["sides"] = requested
    selected["robot"]["joint_names"] = [joint_names[index] for index in indices]
    for item in selected["sequence"]:
        item["positions"] = [item["positions"][index] for index in indices]
    return selected


def load_dynamics(config: Dict[str, Any], sides: Sequence[str]) -> Dict[str, Any]:
    experiment = config["experiment"]
    package = str(experiment.get("dynamics_package", "fr3_husky_description"))
    package_share = Path(get_package_share_directory(package))
    configured_files = experiment["dynamics_files"]
    result: Dict[str, Any] = {}
    for side in sides:
        path = Path(str(configured_files[side])).expanduser()
        if not path.is_absolute():
            path = package_share / path
        path = path.resolve()
        if not path.is_file():
            raise FileNotFoundError(f"Dynamics YAML does not exist: {path}")
        result[side] = {
            "path": str(path),
            "parameters": yaml.safe_load(path.read_text(encoding="utf-8")) or {},
        }
    return result


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--robot-side", required=True, choices=("left", "right", "dual"))
    parser.add_argument("--condition", required=True, choices=("nominal", "identified"))
    parser.add_argument("--dry-run", action="store_true")
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    config = select_robot_side(load_config(args.config.resolve()), args.robot_side)
    sides = [str(value) for value in config["robot"]["sides"]]
    dynamics = load_dynamics(config, sides)
    plan = {
        "condition": args.condition,
        "robot_side": args.robot_side,
        "joint_names": config["robot"]["joint_names"],
        "dynamics": dynamics,
        "sequence": config["sequence"],
    }
    if args.dry_run:
        print(json.dumps(plan, indent=2, sort_keys=True))
        return 0

    rclpy.init()
    node = DataCollectionNode(config)
    validation_id = (
        f"{args.condition}_"
        f"{datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')}"
    )
    status = "failed"
    error = ""
    completed = 0
    try:
        settings = config["move_to_configuration"]
        node.wait_for_validation_interfaces(float(settings["server_timeout"]))
        node.publish_metadata("validation_start", {
            "validation_id": validation_id,
            **plan,
        })
        for index, item in enumerate(config["sequence"]):
            event = {
                "validation_id": validation_id,
                "condition": args.condition,
                "motion_index": index,
                "motion_count": len(config["sequence"]),
                "name": str(item["name"]),
                "joint_names": config["robot"]["joint_names"],
                "target_positions": item["positions"],
            }
            node.publish_metadata("validation_motion_start", event)
            settled_error = node.move_to_configuration(
                config["robot"]["joint_names"], item["positions"], settings
            )
            node.publish_metadata("validation_motion_succeeded", {
                **event, "settled_max_error": settled_error,
            })
            completed += 1
            if index == 0:
                synchronization = node.synchronize(float(config["ros"]["synchronization_timeout"]))
                node.publish_metadata("validation_synchronized", {
                    "validation_id": validation_id,
                    "synchronization": synchronization,
                })
        status = "succeeded"
    except Exception as exception:
        error = str(exception)
        node.get_logger().error(error)
    finally:
        node.publish_metadata("validation_finished", {
            "validation_id": validation_id,
            "condition": args.condition,
            "status": status,
            "error": error,
            "completed_moves": completed,
            "requested_moves": len(config["sequence"]),
        })
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.02)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if status == "succeeded" else 2


if __name__ == "__main__":
    sys.exit(main())
