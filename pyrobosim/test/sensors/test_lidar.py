#!/usr/bin/env python3

"""Unit tests for lidar sensor."""

import numpy as np
import pathlib
import pytest

from pyrobosim.core import Robot, World
from pyrobosim.core.yaml_utils import WorldYamlLoader
from pyrobosim.utils.general import get_data_folder
from pyrobosim.utils.pose import Pose
from pyrobosim.sensors.lidar import Lidar2D


def test_lidar_2d() -> None:
    # Setup a robot with a lidar sensor.
    world = WorldYamlLoader().from_file(
        pathlib.Path(get_data_folder()) / "test_world.yaml"
    )
    lidar = Lidar2D(
        update_rate_s=0.1,
        angle_units="degrees",
        min_angle=-120.0,
        max_angle=120.0,
        angular_resolution=5.0,
        max_range_m=2.0,
    )
    robot = world.robots[0]
    robot.set_sensors({"lidar": lidar})

    # Verify that the sensor is not active.
    latest_measurement = lidar.get_measurement()
    assert len(latest_measurement) == 0

    # Verify that the sensor returns values after being updated.
    lidar.update()
    latest_measurement = lidar.get_measurement()
    assert len(latest_measurement) == len(lidar.angles)
    assert np.all(latest_measurement <= lidar.max_range_m)


def test_lidar_2d_ranges() -> None:
    world = World()
    world.set_metadata(locations=get_data_folder() / "example_location_data.yaml")
    world.add_room(name="room", footprint=[(-2, -2), (2, -2), (2, 2), (-2, 2)])
    lidar = Lidar2D(
        update_rate_s=0.1,
        angle_units="degrees",
        min_angle=-180.0,
        max_angle=90.0,
        angular_resolution=90.0,
        max_range_m=3.0,
    )
    # The sensor is updated manually, so its thread should not run in the background.
    robot = Robot(
        name="robot", radius=0.1, sensors={"lidar": lidar}, start_sensor_threads=False
    )
    world.add_robot(robot, loc="room", pose=Pose())

    # In an empty room, all beams hit the walls.
    lidar.update()
    assert lidar.get_measurement() == pytest.approx([2.0, 2.0, 2.0, 2.0])

    # Locations and other robots block the beams that point at them.
    desk = world.add_location(category="desk", parent="room", pose=Pose(x=1.2))
    assert desk is not None
    other_robot = Robot(name="other_robot", radius=0.1)
    world.add_robot(other_robot, loc="room", pose=Pose(y=1.0))
    lidar.update()
    desk_range = desk.polygon.bounds[0]
    assert lidar.get_measurement() == pytest.approx([2.0, 2.0, desk_range, 0.9])

    # Rotating the robot rotates the beams.
    robot.set_pose(Pose(yaw=np.pi / 2.0))
    lidar.update()
    assert lidar.get_measurement() == pytest.approx([2.0, desk_range, 0.9, 2.0])

    # Beams that do not hit anything, or are blocked at the robot, keep their index.
    lidar.max_range_m = 1.5
    robot.set_pose(Pose(x=0.5, y=1.0, yaw=np.pi))
    lidar.update()
    assert lidar.get_measurement() == pytest.approx([1.5, 1.0, 0.4, 1.5])
    assert len(lidar.lidar_lines) == 4
    other_robot.set_pose(Pose(x=0.5, y=1.0))
    lidar.update()
    assert lidar.get_measurement() == pytest.approx([0.0, 0.0, 0.0, 0.0])
    assert len(lidar.lidar_lines) == 0


def test_lidar_2d_angles_within_limits() -> None:
    """The beam angles never exceed the maximum angle, even if the resolution does not divide the range."""
    lidar = Lidar2D(
        update_rate_s=0.1,
        angle_units="degrees",
        min_angle=-180.0,
        max_angle=180.0,
        angular_resolution=7.0,
        max_range_m=2.0,
    )
    assert np.degrees(lidar.angles[0]) == pytest.approx(-180.0)
    assert np.degrees(lidar.angles[-1]) == pytest.approx(177.0)

    lidar = Lidar2D(
        update_rate_s=0.1,
        angle_units="degrees",
        min_angle=-120.0,
        max_angle=120.0,
        angular_resolution=5.0,
        max_range_m=2.0,
    )
    assert lidar.num_beams == 49
    assert np.degrees(lidar.angles[-1]) == pytest.approx(120.0)
