from __future__ import annotations

from pathlib import Path
import re


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
TWIST_MUX_CONFIG_PATH = PACKAGE_ROOT / "config" / "twist_mux.yaml"
FULL_SYSTEM_LAUNCH_PATH = PACKAGE_ROOT / "launch" / "full_system.launch.py"


def test_twist_mux_config_declares_jazzy_message_mode_and_topics() -> None:
    config_text = TWIST_MUX_CONFIG_PATH.read_text(encoding="utf-8")

    assert re.search(r"^\s*use_stamped:\s*false\s*$", config_text, flags=re.MULTILINE)
    assert "/cmd_vel_teleop" in config_text
    assert "/cmd_vel_nav" in config_text


def test_full_system_launch_keeps_navigation_mux_safety_and_rviz() -> None:
    launch_text = FULL_SYSTEM_LAUNCH_PATH.read_text(encoding="utf-8")

    assert "mobile_robot_sim" in launch_text
    assert "twist_mux" in launch_text
    assert "fusion_node" in launch_text
    assert "mobile_robot_navigation" in launch_text
    assert "rviz2" in launch_text
