from __future__ import annotations

import math
import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[3]
XACRO_PATH = REPO_ROOT / "src/mobile_robot_description/urdf/mobile_robot.urdf.xacro"
CONTROLLERS_PATH = REPO_ROOT / "src/mobile_robot_description/ros2_control/controllers.yaml"
WHEEL_JOINT_NAMES = {
    "left_front_wheel_joint",
    "left_rear_wheel_joint",
    "right_front_wheel_joint",
    "right_rear_wheel_joint",
}
SENSOR_LINK_NAMES = {
    "ultrasonic_link",
    "ir_left_link",
    "ir_right_link",
}


def render_xacro() -> ET.Element:
    result = subprocess.run(
        ["xacro", str(XACRO_PATH)],
        check=True,
        capture_output=True,
        text=True,
    )
    return ET.fromstring(result.stdout)


def joints_by_name(robot: ET.Element) -> dict[str, ET.Element]:
    return {joint.attrib["name"]: joint for joint in robot.findall("joint")}


def links_by_name(robot: ET.Element) -> dict[str, ET.Element]:
    return {link.attrib["name"]: link for link in robot.findall("link")}


def parse_xyz(value: str) -> tuple[float, float, float]:
    return tuple(float(component) for component in value.split())


def load_controllers_text() -> str:
    return CONTROLLERS_PATH.read_text(encoding="utf-8")


def extract_controller_float(text: str, key: str) -> float:
    match = re.search(rf"^\s*{re.escape(key)}:\s*([0-9.]+)\s*$", text, re.MULTILINE)
    assert match is not None, f"controllers.yaml must define {key}."
    return float(match.group(1))


def extract_controller_list(text: str, key: str) -> list[str]:
    match = re.search(
        rf"^\s*{re.escape(key)}:\s*\n((?:\s*-\s*[A-Za-z0-9_]+\s*\n)+)",
        text,
        re.MULTILINE,
    )
    assert match is not None, f"controllers.yaml must define {key}."
    return re.findall(r"-\s*([A-Za-z0-9_]+)", match.group(1))


def test_robot_description_has_required_geometry_and_controller_consistency() -> None:
    robot = render_xacro()
    joints = joints_by_name(robot)
    links = links_by_name(robot)
    controllers_text = load_controllers_text()

    assert WHEEL_JOINT_NAMES.issubset(joints), "Rendered xacro must define 4 wheel joints."
    assert SENSOR_LINK_NAMES.issubset(links), "Rendered xacro must define 1 ultrasonic and 2 IR links."

    base_footprint_to_base = joints["base_footprint_joint"]
    _, _, base_link_height = parse_xyz(base_footprint_to_base.find("origin").attrib["xyz"])
    base_box = links["base_link"].find("./visual/geometry/box")
    assert base_box is not None, "base_link visual must stay a box so chassis envelope is explicit."
    base_length, base_width, _ = parse_xyz(base_box.attrib["size"])
    front_boundary_x = base_length / 2.0

    wheel_link = links["left_front_wheel_link"]
    wheel_cylinder = wheel_link.find("./visual/geometry/cylinder")
    assert wheel_cylinder is not None, "Wheel visual must be a cylinder so radius is explicit."
    wheel_radius = float(wheel_cylinder.attrib["radius"])
    wheel_origins = {name: parse_xyz(joints[name].find("origin").attrib["xyz"]) for name in WHEEL_JOINT_NAMES}

    for name, (_, _, wheel_axis_offset) in wheel_origins.items():
        wheel_bottom_height = base_link_height + wheel_axis_offset - wheel_radius
        assert math.isclose(
            wheel_bottom_height,
            0.0,
            abs_tol=1e-6,
        ), f"{name} wheel bottom must align with ground when spawned from base_footprint."

    left_front = wheel_origins["left_front_wheel_joint"]
    left_rear = wheel_origins["left_rear_wheel_joint"]
    right_front = wheel_origins["right_front_wheel_joint"]
    right_rear = wheel_origins["right_rear_wheel_joint"]

    assert math.isclose(left_front[0], right_front[0], abs_tol=1e-6)
    assert math.isclose(left_rear[0], right_rear[0], abs_tol=1e-6)
    assert math.isclose(left_front[0], -left_rear[0], abs_tol=1e-6)
    assert math.isclose(right_front[0], -right_rear[0], abs_tol=1e-6)
    assert math.isclose(left_front[1], left_rear[1], abs_tol=1e-6)
    assert math.isclose(right_front[1], right_rear[1], abs_tol=1e-6)
    assert left_front[1] > 0.0 and right_front[1] < 0.0
    assert math.isclose(left_front[1], -right_front[1], abs_tol=1e-6)
    assert math.isclose(base_width + wheel_radius, 0.32, abs_tol=1e-6), "Initial Task 2 geometry constants changed unexpectedly."

    sensor_joint_names = {
        "ultrasonic_link": "ultrasonic_joint",
        "ir_left_link": "ir_left_joint",
        "ir_right_link": "ir_right_joint",
    }
    for sensor_link_name, sensor_joint_name in sensor_joint_names.items():
        sensor_x, _, _ = parse_xyz(joints[sensor_joint_name].find("origin").attrib["xyz"])
        assert (
            sensor_x >= front_boundary_x
        ), f"{sensor_link_name} must be mounted at or ahead of the chassis front boundary."

    assert set(extract_controller_list(controllers_text, "left_wheel_names")) == {
        "left_front_wheel_joint",
        "left_rear_wheel_joint",
    }
    assert set(extract_controller_list(controllers_text, "right_wheel_names")) == {
        "right_front_wheel_joint",
        "right_rear_wheel_joint",
    }
    assert math.isclose(
        extract_controller_float(controllers_text, "wheel_radius"),
        wheel_radius,
        abs_tol=1e-6,
    ), "controllers.yaml wheel_radius must match the rendered wheel geometry."
    assert math.isclose(
        extract_controller_float(controllers_text, "wheel_separation"),
        left_front[1] - right_front[1],
        abs_tol=1e-6,
    ), "controllers.yaml wheel_separation must match the rendered left/right wheel spacing."
