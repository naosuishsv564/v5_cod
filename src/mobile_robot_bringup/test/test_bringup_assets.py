from __future__ import annotations

import importlib.util
import os
from pathlib import Path

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
TWIST_MUX_CONFIG_PATH = PACKAGE_ROOT / "config" / "twist_mux.yaml"
FULL_SYSTEM_LAUNCH_PATH = PACKAGE_ROOT / "launch" / "full_system.launch.py"
os.environ.setdefault("ROS_LOG_DIR", "/tmp/ros_logs")


def load_launch_description(launch_path: Path, module_name: str):
    spec = importlib.util.spec_from_file_location(module_name, launch_path)
    assert spec is not None and spec.loader is not None

    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def describe_substitutions(items) -> str:
    return "".join(getattr(item, "describe", lambda: str(item))() for item in items).strip("'")


def node_package(node) -> str:
    return node.__dict__["_Node__package"]


def node_executable(node) -> str:
    return node.__dict__["_Node__node_executable"]


def node_remappings(node) -> dict[str, str]:
    return {
        describe_substitutions(source): describe_substitutions(target)
        for source, target in node.__dict__["_Node__remappings"]
    }


def test_twist_mux_config_declares_jazzy_message_mode_and_topics() -> None:
    config = yaml.safe_load(TWIST_MUX_CONFIG_PATH.read_text(encoding="utf-8"))
    params = config["twist_mux"]["ros__parameters"]

    assert params["use_stamped"] is False
    assert params["output_topic"] == "/cmd_vel_raw"
    assert params["topics"]["teleop"]["topic"] == "/cmd_vel_teleop"
    assert params["topics"]["nav"]["topic"] == "/cmd_vel_nav"


def test_full_system_launch_keeps_navigation_mux_safety_and_rviz() -> None:
    launch_description = load_launch_description(FULL_SYSTEM_LAUNCH_PATH, "bringup_full_system_launch")
    node_actions = [
        entity
        for entity in launch_description.entities
        if entity.__class__.__name__ == "Node"
    ]

    twist_mux = next(entity for entity in node_actions if node_package(entity) == "twist_mux")
    fusion_node = next(
        entity
        for entity in node_actions
        if node_package(entity) == "mobile_robot_safety" and node_executable(entity) == "fusion_node"
    )
    rviz = next(entity for entity in node_actions if node_package(entity) == "rviz2")

    assert node_executable(twist_mux) == "twist_mux"
    assert node_remappings(twist_mux)["/cmd_vel_out"] == "/cmd_vel_raw"
    assert node_executable(fusion_node) == "fusion_node"
    assert node_executable(rviz) == "rviz2"
