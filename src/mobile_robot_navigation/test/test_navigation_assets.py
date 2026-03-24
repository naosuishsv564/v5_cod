from __future__ import annotations

import importlib.util
import os
from pathlib import Path

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
MAP_YAML_PATH = PACKAGE_ROOT / "maps" / "demo_map.yaml"
MAP_PGM_PATH = PACKAGE_ROOT / "maps" / "demo_map.pgm"
NAV2_PARAMS_PATH = PACKAGE_ROOT / "config" / "nav2_params.yaml"
NAVIGATION_LAUNCH_PATH = PACKAGE_ROOT / "launch" / "navigation.launch.py"
FULL_SYSTEM_LAUNCH_PATH = (
    PACKAGE_ROOT.parent / "mobile_robot_bringup" / "launch" / "full_system.launch.py"
)
os.environ.setdefault("ROS_LOG_DIR", "/tmp/ros_logs")


def load_launch_description(launch_path: Path, module_name: str):
    spec = importlib.util.spec_from_file_location(module_name, launch_path)
    assert spec is not None and spec.loader is not None

    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def describe_substitutions(items) -> str:
    return "".join(getattr(item, "describe", lambda: str(item))() for item in items).strip("'")


def node_name(node) -> str:
    return node.__dict__["_Node__node_name"]


def node_package(node) -> str:
    return node.__dict__["_Node__package"]


def node_executable(node) -> str:
    return node.__dict__["_Node__node_executable"]


def node_remappings(node) -> dict[str, str]:
    return {
        describe_substitutions(source): describe_substitutions(target)
        for source, target in node.__dict__["_Node__remappings"]
    }


def test_demo_map_yaml_exists_and_points_to_demo_map_pgm() -> None:
    assert MAP_YAML_PATH.is_file(), "demo_map.yaml should exist"
    assert MAP_PGM_PATH.is_file(), "demo_map.pgm should exist"

    map_yaml = yaml.safe_load(MAP_YAML_PATH.read_text(encoding="utf-8"))

    assert map_yaml["image"] == "demo_map.pgm"


def test_demo_map_covers_the_full_sim_world_extent() -> None:
    map_yaml = yaml.safe_load(MAP_YAML_PATH.read_text(encoding="utf-8"))
    pgm_header_lines = MAP_PGM_PATH.read_text(encoding="utf-8").splitlines()

    width, height = (int(token) for token in pgm_header_lines[2].split())
    resolution = float(map_yaml["resolution"])
    origin_x = float(map_yaml["origin"][0])
    origin_y = float(map_yaml["origin"][1])
    max_x = origin_x + (width * resolution)
    max_y = origin_y + (height * resolution)

    assert origin_x <= -4.1
    assert origin_y <= -4.1
    assert max_x >= 4.1
    assert max_y >= 4.1


def test_nav2_params_enable_minimal_navigation_stack() -> None:
    assert NAV2_PARAMS_PATH.is_file(), "nav2_params.yaml should exist"

    nav2_params = yaml.safe_load(NAV2_PARAMS_PATH.read_text(encoding="utf-8"))

    for required_section in ("amcl", "bt_navigator", "controller_server"):
        assert required_section in nav2_params
    assert nav2_params["amcl"]["ros__parameters"]["scan_topic"] == "/sensors/fused_scan"
    local_costmap_plugins = nav2_params["local_costmap"]["local_costmap"]["ros__parameters"]["plugins"]
    assert "obstacle_layer" in local_costmap_plugins
    assert (
        nav2_params["local_costmap"]["local_costmap"]["ros__parameters"]["obstacle_layer"]["scan"]["topic"]
        == "/sensors/fused_scan"
    )


def test_navigation_launch_runs_amcl_and_remaps_nav2_cmd_vel_to_mux_input() -> None:
    assert NAVIGATION_LAUNCH_PATH.is_file(), "navigation.launch.py should exist"

    launch_description = load_launch_description(NAVIGATION_LAUNCH_PATH, "navigation_launch")
    node_actions = {
        node_name(entity): entity
        for entity in launch_description.entities
        if entity.__class__.__name__ == "Node"
    }

    assert set(("map_server", "amcl", "planner_server", "controller_server", "behavior_server", "bt_navigator")).issubset(
        node_actions
    )
    assert node_package(node_actions["amcl"]) == "nav2_amcl"
    assert node_executable(node_actions["amcl"]) == "amcl"
    assert node_remappings(node_actions["controller_server"])["cmd_vel"] == "/cmd_vel_nav"
    assert node_remappings(node_actions["behavior_server"])["cmd_vel"] == "/cmd_vel_nav"
    assert all(
        node_executable(entity) != "static_transform_publisher"
        for entity in node_actions.values()
    )


def test_full_system_launch_starts_sim_navigation_mux_and_safety() -> None:
    assert FULL_SYSTEM_LAUNCH_PATH.is_file(), "full_system.launch.py should exist"

    launch_description = load_launch_description(FULL_SYSTEM_LAUNCH_PATH, "full_system_launch")
    include_locations = [
        describe_substitutions(
            entity.__dict__["_IncludeLaunchDescription__launch_description_source"].__dict__[
                "_LaunchDescriptionSource__location"
            ]
        )
        for entity in launch_description.entities
        if entity.__class__.__name__ == "IncludeLaunchDescription"
    ]
    node_actions = [
        entity
        for entity in launch_description.entities
        if entity.__class__.__name__ == "Node"
    ]

    assert any("mobile_robot_sim" in location and "sim.launch.py" in location for location in include_locations)
    assert any(
        "mobile_robot_navigation" in location and "navigation.launch.py" in location
        for location in include_locations
    )
    assert any(node_package(entity) == "twist_mux" and node_executable(entity) == "twist_mux" for entity in node_actions)
    assert any(
        node_package(entity) == "mobile_robot_safety" and node_executable(entity) == "fusion_node"
        for entity in node_actions
    )
    assert any(node_package(entity) == "rviz2" and node_executable(entity) == "rviz2" for entity in node_actions)
