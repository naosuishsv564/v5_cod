from __future__ import annotations

from pathlib import Path
import re


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
MAP_YAML_PATH = PACKAGE_ROOT / "maps" / "demo_map.yaml"
MAP_PGM_PATH = PACKAGE_ROOT / "maps" / "demo_map.pgm"
NAV2_PARAMS_PATH = PACKAGE_ROOT / "config" / "nav2_params.yaml"
NAVIGATION_LAUNCH_PATH = PACKAGE_ROOT / "launch" / "navigation.launch.py"
FULL_SYSTEM_LAUNCH_PATH = (
    PACKAGE_ROOT.parent / "mobile_robot_bringup" / "launch" / "full_system.launch.py"
)


def test_demo_map_yaml_exists_and_points_to_demo_map_pgm() -> None:
    assert MAP_YAML_PATH.is_file(), "demo_map.yaml should exist"
    assert MAP_PGM_PATH.is_file(), "demo_map.pgm should exist"

    map_yaml = MAP_YAML_PATH.read_text(encoding="utf-8")

    assert re.search(r"^image:\s*demo_map\.pgm\s*$", map_yaml, flags=re.MULTILINE)


def test_nav2_params_enable_minimal_navigation_stack() -> None:
    assert NAV2_PARAMS_PATH.is_file(), "nav2_params.yaml should exist"

    nav2_params = NAV2_PARAMS_PATH.read_text(encoding="utf-8")

    for required_section in ("amcl:", "bt_navigator:", "controller_server:"):
        assert required_section in nav2_params
    assert "/sensors/fused_scan" in nav2_params
    assert "obstacle_layer" in nav2_params


def test_navigation_launch_runs_amcl_and_remaps_nav2_cmd_vel_to_mux_input() -> None:
    assert NAVIGATION_LAUNCH_PATH.is_file(), "navigation.launch.py should exist"

    launch_text = NAVIGATION_LAUNCH_PATH.read_text(encoding="utf-8")

    assert "/cmd_vel_nav" in launch_text
    assert "nav2_amcl" in launch_text
    assert "\"amcl\"" in launch_text or "'amcl'" in launch_text
    assert "controller_server" in launch_text
    assert "bt_navigator" in launch_text
    assert "static_transform_publisher" not in launch_text


def test_full_system_launch_starts_sim_navigation_mux_and_safety() -> None:
    assert FULL_SYSTEM_LAUNCH_PATH.is_file(), "full_system.launch.py should exist"

    launch_text = FULL_SYSTEM_LAUNCH_PATH.read_text(encoding="utf-8")

    assert "mobile_robot_sim" in launch_text
    assert "twist_mux" in launch_text
    assert "fusion_node" in launch_text
    assert "mobile_robot_navigation" in launch_text
    assert "rviz2" in launch_text
