from __future__ import annotations

import importlib.util
import math
from pathlib import Path
import sys


REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT_PATH = REPO_ROOT / "src/mobile_robot_sim/scripts/virtual_range_sensors.py"
WORLD_PATH = REPO_ROOT / "src/mobile_robot_sim/worlds/indoor_demo.sdf"


def load_virtual_sensor_module():
    spec = importlib.util.spec_from_file_location("virtual_range_sensors", SCRIPT_PATH)
    assert spec is not None and spec.loader is not None

    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def test_world_parser_loads_box_obstacles() -> None:
    module = load_virtual_sensor_module()

    obstacles = module.load_box_obstacles(WORLD_PATH)

    assert len(obstacles) >= 7
    assert all(obstacle.half_x > 0.0 for obstacle in obstacles)
    assert all(obstacle.half_y > 0.0 for obstacle in obstacles)


def test_forward_raycast_hits_front_box_at_expected_distance() -> None:
    module = load_virtual_sensor_module()

    obstacles = module.load_box_obstacles(WORLD_PATH)
    distance = module.raycast_distance(
        origin_x=0.0,
        origin_y=0.0,
        heading=0.0,
        obstacles=obstacles,
        min_range=0.02,
        max_range=2.5,
    )

    assert math.isclose(distance, 1.0, rel_tol=1e-9, abs_tol=1e-9)
