from __future__ import annotations

import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[3]
XACRO_PATH = REPO_ROOT / "src/mobile_robot_description/urdf/mobile_robot.urdf.xacro"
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


def test_robot_description_has_required_wheels_sensors_and_ground_contact() -> None:
    robot = render_xacro()
    joints = joints_by_name(robot)
    links = links_by_name(robot)

    assert WHEEL_JOINT_NAMES.issubset(joints), "Rendered xacro must define 4 wheel joints."
    assert SENSOR_LINK_NAMES.issubset(links), "Rendered xacro must define 1 ultrasonic and 2 IR links."

    base_footprint_to_base = joints["base_footprint_joint"]
    _, _, base_link_height = parse_xyz(base_footprint_to_base.find("origin").attrib["xyz"])

    front_left_wheel_joint = joints["left_front_wheel_joint"]
    _, _, wheel_axis_offset = parse_xyz(front_left_wheel_joint.find("origin").attrib["xyz"])

    wheel_link = links["left_front_wheel_link"]
    wheel_cylinder = wheel_link.find("./visual/geometry/cylinder")
    assert wheel_cylinder is not None, "Wheel visual must be a cylinder so radius is explicit."

    wheel_radius = float(wheel_cylinder.attrib["radius"])
    wheel_bottom_height = base_link_height + wheel_axis_offset - wheel_radius

    assert math.isclose(
        wheel_bottom_height,
        0.0,
        abs_tol=1e-6,
    ), "Wheel bottoms must align with ground when spawned from base_footprint."
