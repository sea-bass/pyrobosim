#!/usr/bin/env python3

"""Unit tests for world YAML loading and writing utilities."""

import pathlib
import tempfile

import numpy as np
import pytest
from pytest import LogCaptureFixture

from pyrobosim.core.locations import Location
from pyrobosim.core.objects import Object
from pyrobosim.core.world import World
from pyrobosim.core.yaml_utils import WorldYamlLoader, WorldYamlWriter
from pyrobosim.utils.general import get_data_folder
from pyrobosim.utils.polygon import polygon_and_height_from_footprint, transform_polygon
from pyrobosim.utils.pose import Pose


class TestWorldYamlLoading:
    """Class to test world YAML loading."""

    yaml_loader = WorldYamlLoader()

    # Clean up metadata for test reproducibility
    if hasattr(Location, "metadata"):
        delattr(Location, "metadata")
    if hasattr(Object, "metadata"):
        delattr(Object, "metadata")

    @staticmethod
    @pytest.mark.dependency()  # type: ignore[misc]
    def test_create_world_from_yaml() -> None:
        """Tests creating a world from YAML data."""
        loader = TestWorldYamlLoading.yaml_loader
        loader.world_dir = get_data_folder()

        # If no parameters are provided, loader should load a default world
        loader.data = {}
        loader.create_world()
        assert isinstance(loader.world, World)
        assert hasattr(Location, "metadata")
        assert hasattr(Object, "metadata")

        # If parameters are provided, the loader should load a world using the specified parameters
        params_dict = {
            "name": "test_world",
            "inflation_radius": 0.125,
            "object_radius": 0.03,
            "wall_height": 1.6,
        }
        loader.data = {"params": params_dict}
        loader.create_world()
        assert loader.world.name == "test_world"
        assert loader.world.inflation_radius == 0.125
        assert loader.world.object_radius == 0.03
        assert loader.world.wall_height == 1.6
        assert hasattr(Location, "metadata")
        assert hasattr(Object, "metadata")

        # Specifying Location and Object metadata should load it into the world.
        metadata_dict = {
            "locations": "$DATA/example_location_data.yaml",
            "objects": "$DATA/example_object_data.yaml",
        }
        loader.data = {
            "params": params_dict,
            "metadata": metadata_dict,
        }
        loader.create_world()
        assert hasattr(Location, "metadata")
        assert len(Location.metadata.data) > 0
        assert hasattr(Object, "metadata")
        assert len(Object.metadata.data) > 0
        assert len(Location.metadata.sources) == 1
        assert len(Object.metadata.sources) == 1

        # Test metadata with only locations specified (objects = None branch)
        metadata_dict_loc_only = {
            "locations": "$DATA/example_location_data.yaml",
        }
        loader.data = {
            "params": params_dict,
            "metadata": metadata_dict_loc_only,
        }
        loader.create_world()
        assert hasattr(Location, "metadata")
        assert len(Location.metadata.data) > 0

        # Test metadata with only objects specified (locations = None branch)
        metadata_dict_obj_only = {
            "objects": "$DATA/example_object_data.yaml",
        }
        loader.data = {
            "params": params_dict,
            "metadata": metadata_dict_obj_only,
        }
        loader.create_world()
        assert hasattr(Object, "metadata")
        assert len(Object.metadata.data) > 0

        # Re-establish full metadata for subsequent tests
        metadata_dict_full = {
            "locations": "$DATA/example_location_data.yaml",
            "objects": "$DATA/example_object_data.yaml",
        }
        loader.data = {
            "params": params_dict,
            "metadata": metadata_dict_full,
        }
        loader.create_world()
        assert hasattr(Location, "metadata")
        assert len(Location.metadata.data) > 0
        assert hasattr(Object, "metadata")
        assert len(Object.metadata.data) > 0

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=["TestWorldYamlLoading::test_create_world_from_yaml"],
    )
    def test_create_rooms_from_yaml() -> None:
        """Tests adding rooms to a world from YAML data."""
        loader = TestWorldYamlLoading.yaml_loader

        # No room data means no rooms should be added.
        loader.data = {}
        loader.add_rooms()
        assert len(loader.world.rooms) == 0

        # Load rooms from a YAML specified dictionary.
        rooms_dict = {
            "rooms": [
                {
                    "name": "kitchen",
                    "footprint": {
                        "type": "polygon",
                        "coords": [[-1.0, -1.0], [1.5, -1.0], [1.5, 1.5], [0.5, 1.5]],
                    },
                    "nav_poses": [[0.75, 0.5, 0.0]],
                    "wall_width": 0.2,
                    "color": [1, 0, 0],
                },
                {
                    "name": "bedroom",
                    "footprint": {
                        "type": "box",
                        "dims": [1.75, 1.5],
                    },
                    "pose": {"position": {"x": 2.625, "y": 3.5}},
                    "wall_width": 0.2,
                    "color": [0, 1, 0],
                },
            ],
        }
        loader.data = rooms_dict
        loader.add_rooms()
        assert len(loader.world.rooms) == 2

        assert loader.world.rooms[0].name == "kitchen"
        poly, _ = polygon_and_height_from_footprint(rooms_dict["rooms"][0]["footprint"])
        assert loader.world.rooms[0].polygon == poly
        assert loader.world.rooms[0].wall_width == 0.2
        assert loader.world.rooms[0].viz_color == (1, 0, 0)
        assert loader.world.rooms[0].nav_poses == [Pose.from_list([0.75, 0.5, 0.0])]

        assert loader.world.rooms[1].name == "bedroom"
        poly, _ = polygon_and_height_from_footprint(rooms_dict["rooms"][1]["footprint"])
        assert loader.world.rooms[1].polygon == transform_polygon(
            poly,
            Pose(x=2.625, y=3.5),
        )
        assert loader.world.rooms[1].wall_width == 0.2
        assert loader.world.rooms[1].viz_color == (0, 1, 0)
        assert loader.world.rooms[1].nav_poses == [
            Pose.from_list(loader.world.rooms[1].centroid),
        ]

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=["TestWorldYamlLoading::test_create_rooms_from_yaml"],
    )
    def test_create_hallways_from_yaml() -> None:
        """Tests adding hallways to a world from YAML data."""
        loader = TestWorldYamlLoading.yaml_loader

        # No hallway data means no hallways should be added.
        loader.data = {}
        loader.add_hallways()
        assert len(loader.world.hallways) == 0

        # Load hallways from a YAML specified dictionary.
        hallways_dict = {
            "hallways": [
                {
                    "room_start": "kitchen",
                    "room_end": "bedroom",
                    "width": 0.75,
                    "wall_width": 0.18,
                    "conn_method": "auto",
                    "color": [0.5, 0.5, 0.5],
                },
            ],
        }
        loader.data = hallways_dict
        loader.add_hallways()
        assert len(loader.world.hallways) == 1

        assert loader.world.hallways[0].room_start.name == "kitchen"
        assert loader.world.hallways[0].room_end.name == "bedroom"
        assert loader.world.hallways[0].width == 0.75
        assert loader.world.hallways[0].wall_width == 0.18
        assert loader.world.hallways[0].viz_color == (0.5, 0.5, 0.5)

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=["TestWorldYamlLoading::test_create_hallways_from_yaml"],
    )
    def test_create_locations_from_yaml(caplog: LogCaptureFixture) -> None:
        """Tests adding locations to a world from YAML data."""
        loader = TestWorldYamlLoading.yaml_loader

        # No location data means no locations should be added.
        initial_location_count = len(loader.world.locations)
        loader.data = {}
        loader.add_locations()
        assert len(loader.world.locations) == initial_location_count

        # No parent means the location is not added.
        loader.data = {
            "locations": [
                {
                    "category": "table",
                    "pose": [0.85, -0.5, 0.0, -1.57],
                },
            ],
        }
        loader.add_locations()
        assert len(loader.world.locations) == initial_location_count
        assert "Location instance or parent must be specified." in caplog.text
        caplog.clear()

        # Invalid location category means the object is not added.
        loader.data = {
            "locations": [
                {
                    "category": "does_not_exist",
                    "parent": "kitchen",
                    "pose": [0.85, -0.5, 0.0, -1.57],
                },
            ],
        }
        loader.add_locations()
        assert len(loader.world.locations) == initial_location_count
        assert "Invalid location category: does_not_exist" in caplog.text
        caplog.clear()

        # Load locations from a YAML specified dictionary.
        locations_dict = {
            "locations": [
                {
                    "category": "table",
                    "parent": "kitchen",
                    "pose": [0.85, -0.5, 0.0, -1.57],
                },
                {
                    "name": "test_desk",
                    "category": "desk",
                    "parent": "bedroom",
                    "pose": [3.15, 3.65, 0.0, 0.0],
                },
            ],
        }
        loader.data = locations_dict
        loader.add_locations()
        assert len(loader.world.locations) == initial_location_count + 2

        # Get the newly added locations (last 2)
        new_locations = loader.world.locations[-2:]
        assert new_locations[0].name == "table0"  # Auto-named
        assert new_locations[0].category == "table"
        assert new_locations[0].parent.name == "kitchen"
        assert new_locations[0].pose == Pose.from_list(
            [0.85, -0.5, 0.0, -1.57],
        )

        assert new_locations[1].name == "test_desk"
        assert new_locations[1].category == "desk"
        assert new_locations[1].parent.name == "bedroom"
        assert new_locations[1].pose == Pose.from_list([3.15, 3.65, 0.0, 0.0])

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=["TestWorldYamlLoading::test_create_locations_from_yaml"],
    )
    def test_create_objects_from_yaml(caplog: LogCaptureFixture) -> None:
        """Tests adding objects to a world from YAML data."""
        loader = TestWorldYamlLoading.yaml_loader

        # No object data means no objects should be added.
        initial_object_count = len(loader.world.objects)
        loader.data = {}
        loader.add_objects()
        assert len(loader.world.objects) == initial_object_count

        # Invalid object category means the object is not added.
        # We need to ensure a valid location exists first for the test to work properly
        # The locations test should have created table0, but let's verify locations exist
        assert len(loader.world.locations) > 0, "No locations exist for object parent"

        loader.data = {
            "objects": [
                {
                    "category": "does_not_exist",
                    "parent": "table0",  # Use the location created in the previous test
                },
            ],
        }
        caplog.clear()
        loader.add_objects()
        assert len(loader.world.objects) == initial_object_count
        # The warning message comes from the exception being caught
        assert "Invalid object category: does_not_exist" in caplog.text
        caplog.clear()

        # Load objects from a YAML specified dictionary.
        objects_dict = {
            "objects": [
                {
                    "category": "banana",
                    "parent": "table0",
                },
                {
                    "name": "test_apple",
                    "category": "apple",
                    "parent": "test_desk",
                    "pose": [3.2, 3.5, 0.0, 0.707],
                },
            ],
        }
        loader.data = objects_dict
        loader.add_objects()
        assert len(loader.world.objects) == initial_object_count + 2

        # Get the newly added objects (last 2)
        new_objects = loader.world.objects[-2:]
        assert new_objects[0].name == "banana0"  # Auto-named
        assert new_objects[0].category == "banana"
        assert new_objects[0].parent.name == "table0_tabletop"

        assert new_objects[1].name == "test_apple"
        assert new_objects[1].category == "apple"
        assert new_objects[1].parent.name == "test_desk_desktop"
        # NOTE: The height of the object gets modified to the height of the object spawn
        height = loader.world.get_entity_by_name("test_desk_desktop").height
        assert new_objects[1].pose == Pose.from_list([3.2, 3.5, height, 0.707])

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=["TestWorldYamlLoading::test_create_objects_from_yaml"],
    )
    def test_create_robots_from_yaml() -> None:
        """Tests adding robots to a world from YAML data."""
        from pyrobosim.manipulation.grasping import (
            GraspGenerator,
            ParallelGraspProperties,
        )
        from pyrobosim.navigation.execution import ConstantVelocityExecutor
        from pyrobosim.navigation.rrt import RRTPlanner
        from pyrobosim.sensors.lidar import Lidar2D

        loader = TestWorldYamlLoading.yaml_loader

        # No robot data means no robots should be added.
        loader.data = {}
        loader.add_robots()
        assert len(loader.world.robots) == 0

        # Load robots from a YAML specified dictionary.
        robots_dict = {
            "robots": [
                {
                    # Minimal specification
                    "radius": 0.12,
                    "color": [0.8, 0.0, 0.8],
                    "location": "kitchen",
                },
                {
                    # Full specification
                    "name": "test_robot",
                    "radius": 0.09,
                    "height": 0.05,
                    "color": [0.0, 0.8, 0.8],
                    "location": "bedroom",
                    "pose": [2.5, 3.0, 1.57],
                    "max_linear_velocity": 1.0,
                    "max_angular_velocity": 3.0,
                    "max_linear_acceleration": 2.0,
                    "max_angular_acceleration": 6.0,
                    "path_planner": {
                        "type": "rrt",
                        "collision_check_step_dist": 0.025,
                        "max_connection_dist": 0.5,
                        "bidirectional": True,
                        "rrt_star": True,
                        "rewire_radius": 1.5,
                    },
                    "path_executor": {
                        "type": "constant_velocity",
                        "linear_velocity": 1.0,
                        "max_angular_velocity": np.pi,
                        "dt": 0.1,
                    },
                    "grasping": {
                        "generator": "parallel_grasp",
                        "max_width": 0.175,
                        "depth": 0.1,
                        "height": 0.04,
                        "width_clearance": 0.01,
                        "depth_clearance": 0.01,
                    },
                    "sensors": {
                        "lidar": {
                            "type": "lidar",
                            "update_rate_s": 0.1,
                            "angle_units": "radians",
                            "min_angle": -np.pi,
                            "max_angle": np.pi,
                            "angular_resolution": np.pi / 48.0,
                            "max_range_m": 3.0,
                        },
                    },
                    "start_sensor_threads": False,
                    "partial_obs_objects": True,
                    "partial_obs_hallways": True,
                    "action_execution_options": {
                        "pick": {
                            "delay": 1.0,
                        },
                        "place": {
                            "success_probability": 0.5,
                            "rng_seed": 1234,
                        },
                    },
                    "initial_battery_level": 50.0,
                },
            ],
        }
        loader.data = robots_dict
        loader.add_robots()
        assert len(loader.world.robots) == 2

        robot0 = loader.world.robots[0]
        assert robot0.name == "robot0"  # Auto-named
        assert robot0.radius == 0.12
        assert robot0.location.name == "kitchen"
        assert robot0.path_planner is None
        assert isinstance(robot0.path_executor, ConstantVelocityExecutor)
        assert robot0.grasp_generator is None
        assert not robot0.partial_obs_objects
        assert not robot0.partial_obs_hallways
        assert robot0.action_execution_options == {}
        assert robot0.battery_level == 100.0

        robot1 = loader.world.robots[1]
        assert robot1.name == "test_robot"
        assert robot1.radius == 0.09
        assert robot1.height == 0.05
        assert robot1.color == (0.0, 0.8, 0.8)
        assert robot1.location.name == "bedroom"
        assert robot1.get_pose() == Pose.from_list([2.5, 3.0, 1.57])
        assert np.all(robot1.dynamics.vel_limits == np.array([1.0, 1.0, 3.0]))
        assert np.all(robot1.dynamics.accel_limits == np.array([2.0, 2.0, 6.0]))
        assert robot1.partial_obs_objects
        assert robot1.partial_obs_hallways
        assert robot1.battery_level == 50.0

        path_planner = robot1.path_planner
        assert isinstance(path_planner, RRTPlanner)
        assert path_planner.collision_check_step_dist == 0.025
        assert path_planner.max_connection_dist == 0.5
        assert path_planner.bidirectional
        assert path_planner.rrt_star
        assert path_planner.rewire_radius == 1.5

        path_executor = robot1.path_executor
        assert isinstance(path_executor, ConstantVelocityExecutor)
        assert path_executor.linear_velocity == 1.0
        assert path_executor.max_angular_velocity == np.pi
        assert path_executor.dt == 0.1

        grasp_generator = robot1.grasp_generator
        assert isinstance(grasp_generator, GraspGenerator)
        assert isinstance(grasp_generator.properties, ParallelGraspProperties)
        assert grasp_generator.properties.max_width == 0.175
        assert grasp_generator.properties.depth == 0.1
        assert grasp_generator.properties.height == 0.04
        assert grasp_generator.properties.width_clearance == 0.01
        assert grasp_generator.properties.depth_clearance == 0.01

        sensors = robot1.sensors
        assert "lidar" in sensors
        lidar = sensors["lidar"]
        assert isinstance(lidar, Lidar2D)
        assert lidar.update_rate_s == 0.1
        assert lidar.angle_units == "radians"
        assert lidar.min_angle == -np.pi
        assert lidar.max_angle == np.pi
        assert lidar.angular_resolution == np.pi / 48.0
        assert lidar.max_range_m == 3.0

        action_exec_options = robot1.action_execution_options
        assert len(action_exec_options) == 2
        pick_options = action_exec_options.get("pick")
        assert pick_options
        assert pick_options.delay == 1.0
        place_options = action_exec_options.get("place")
        assert place_options
        assert place_options.success_probability == 0.5
        assert place_options.rng_seed == 1234

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=["TestWorldYamlLoading::test_create_objects_from_yaml"],
    )
    def test_invalid_path_planner() -> None:
        """Tests that an invalid path planner type raises an error."""
        loader = TestWorldYamlLoading.yaml_loader

        robots_dict = {
            "robots": [
                {
                    "name": "test_robot",
                    "radius": 0.1,
                    "location": "kitchen",
                    "path_planner": {
                        "type": "invalid_planner_type",
                    },
                },
            ],
        }
        loader.data = robots_dict

        with pytest.raises(
            RuntimeError, match="Path planner 'invalid_planner_type' is not available"
        ):
            loader.add_robots()

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=["TestWorldYamlLoading::test_create_objects_from_yaml"],
    )
    def test_invalid_path_executor(caplog: LogCaptureFixture) -> None:
        """Tests that an invalid path executor type logs a warning."""
        loader = TestWorldYamlLoading.yaml_loader

        robots_dict = {
            "robots": [
                {
                    "name": "test_robot",
                    "radius": 0.1,
                    "location": "kitchen",
                    "path_executor": {
                        "type": "invalid_executor_type",
                    },
                },
            ],
        }
        caplog.clear()
        loader.data = robots_dict
        loader.add_robots()

        # Check that the warning was logged
        assert (
            "Invalid path executor type specified: invalid_executor_type" in caplog.text
        )
        # The robot should have been created despite the invalid executor
        assert len(loader.world.robots) > 0

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=["TestWorldYamlLoading::test_create_objects_from_yaml"],
    )
    def test_invalid_sensor() -> None:
        """Tests that an invalid sensor type raises an error."""
        loader = TestWorldYamlLoading.yaml_loader

        robots_dict = {
            "robots": [
                {
                    "name": "test_robot",
                    "radius": 0.1,
                    "location": "kitchen",
                    "sensors": {
                        "my_sensor": {
                            "type": "invalid_sensor_type",
                        },
                    },
                },
            ],
        }
        loader.data = robots_dict

        with pytest.raises(
            RuntimeError, match="Sensor 'invalid_sensor_type' is not available"
        ):
            loader.add_robots()

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=["TestWorldYamlLoading::test_create_objects_from_yaml"],
    )
    def test_invalid_grasp_generator(caplog: LogCaptureFixture) -> None:
        """Tests that an invalid grasp generator type logs a warning."""
        loader = TestWorldYamlLoading.yaml_loader

        robots_dict = {
            "robots": [
                {
                    "name": "test_robot",
                    "radius": 0.1,
                    "location": "kitchen",
                    "grasping": {
                        "generator": "invalid_grasp_type",
                    },
                },
            ],
        }
        loader.data = robots_dict
        loader.add_robots()

        assert (
            "Invalid grasp generator type specified: invalid_grasp_type" in caplog.text
        )
        assert loader.world.robots[0].grasp_generator is None

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=["TestWorldYamlLoading::test_create_robots_from_yaml"],
    )
    def test_ros_interface_cleanup() -> None:
        """Tests that ROS interfaces are cleaned up when reloading a world."""

        # Create a mock ROS node with latest_robot_cmds
        class MockRosNode:
            def __init__(self) -> None:
                self.latest_robot_cmds = {"old_robot": None, "robot0": None}
                self.removed_robots: list[str] = []
                self.added_robots: list[str] = []

            def remove_robot_interfaces(self, robot_name: str) -> None:
                self.removed_robots.append(robot_name)

            def add_robot_ros_interfaces(self, robot) -> None:  # type: ignore[no-untyped-def]
                self.added_robots.append(robot.name)

        loader = TestWorldYamlLoading.yaml_loader

        # First, load robots to establish initial state
        robots_dict = {
            "robots": [
                {
                    "name": "robot0",
                    "radius": 0.1,
                    "location": "kitchen",
                },
            ],
        }
        loader.data = robots_dict
        loader.add_robots()

        # Simulate having a ROS node with old robot interfaces
        mock_ros_node = MockRosNode()
        loader.world.ros_node = mock_ros_node

        # Reload with a different robot (this should clean up old_robot)
        robots_dict_new = {
            "robots": [
                {
                    "name": "robot0",  # Keep this one
                    "radius": 0.1,
                    "location": "kitchen",
                },
                {
                    "name": "new_robot",  # Add a new one
                    "radius": 0.1,
                    "location": "bedroom",
                },
            ],
        }
        loader.data = robots_dict_new
        loader.add_robots()

        # Check that old_robot was removed but robot0 was not
        assert "old_robot" in mock_ros_node.removed_robots
        assert "robot0" not in mock_ros_node.removed_robots


def test_yaml_load_and_write_dict() -> None:
    """Tests round-trip loading from, and writing to, a YAML dictionary."""
    world_file = pathlib.Path(get_data_folder()) / "test_world_multirobot.yaml"
    world = WorldYamlLoader().from_file(world_file)
    world_dict = WorldYamlWriter().to_dict(world)

    assert "params" in world_dict
    assert world_dict["params"].get("name") == "test_world_multirobot"
    assert world_dict["params"].get("object_radius") == 0.0375
    assert world_dict["params"].get("wall_height") == 2.0
    assert world_dict["params"].get("inflation_radius") == 0.1  # From the largest robot

    assert "metadata" in world_dict
    assert world_dict["metadata"].get("locations") == list(
        [str(loc) for loc in Location.metadata.sources],
    )
    assert world_dict["metadata"].get("objects") == list(
        [str(obj) for obj in Object.metadata.sources],
    )

    assert "robots" in world_dict
    assert len(world_dict["robots"]) == 3

    robot0_dict = world_dict["robots"][0]
    assert robot0_dict.get("name") == "robot0"
    assert robot0_dict.get("radius") == 0.1
    assert robot0_dict.get("height") == 0.0
    assert robot0_dict.get("color") == (0.8, 0.0, 0.8)
    assert robot0_dict.get("max_linear_velocity") == np.inf
    assert robot0_dict.get("max_angular_velocity") == np.inf
    assert robot0_dict.get("max_linear_acceleration") == np.inf
    assert robot0_dict.get("max_angular_acceleration") == np.inf
    assert robot0_dict.get("location") == "kitchen"
    assert robot0_dict.get("pose").get("position").get("x") == 0.0
    assert robot0_dict.get("pose").get("position").get("y") == 0.0
    assert robot0_dict.get("pose").get("position").get("z") == 0.0
    assert robot0_dict.get("pose").get("rotation_quat").get("w") == 1.0
    assert robot0_dict.get("pose").get("rotation_quat").get("x") == 0.0
    assert robot0_dict.get("pose").get("rotation_quat").get("y") == 0.0
    assert robot0_dict.get("pose").get("rotation_quat").get("z") == 0.0
    assert "grasping" not in robot0_dict
    assert robot0_dict.get("path_planner").get("type") == "rrt"
    assert robot0_dict.get("path_planner").get("collision_check_step_dist") == 0.025
    assert robot0_dict.get("path_planner").get("max_connection_dist") == 0.5
    assert robot0_dict.get("path_planner").get("bidirectional") is True
    assert robot0_dict.get("path_planner").get("rrt_star") is True
    assert robot0_dict.get("path_planner").get("rewire_radius") == 1.5
    assert robot0_dict.get("path_planner").get("max_nodes_sampled") == 1000
    assert robot0_dict.get("path_planner").get("max_time") == 2.0
    assert robot0_dict.get("path_planner").get("compress_path") is False
    assert robot0_dict.get("path_executor").get("type") == "constant_velocity"
    assert robot0_dict.get("path_executor").get("linear_velocity") == 1.0
    assert robot0_dict.get("path_executor").get("max_angular_velocity") == 4.0
    assert robot0_dict.get("path_executor").get("dt") == 0.1
    assert len(robot0_dict.get("sensors")) == 1
    assert robot0_dict.get("sensors").get("lidar").get("type") == "lidar"
    assert robot0_dict.get("sensors").get("lidar").get("update_rate_s") == 0.1
    assert robot0_dict.get("sensors").get("lidar").get("angle_units") == "degrees"
    assert robot0_dict.get("sensors").get("lidar").get("min_angle") == -120.0
    assert robot0_dict.get("sensors").get("lidar").get("max_angle") == 120.0
    assert robot0_dict.get("sensors").get("lidar").get("angular_resolution") == 5.0
    assert robot0_dict.get("sensors").get("lidar").get("max_range_m") == 2.0
    assert robot0_dict.get("start_sensor_threads") is True
    assert robot0_dict.get("partial_obs_objects") is False
    assert robot0_dict.get("partial_obs_hallways") is False
    assert robot0_dict.get("initial_battery_level") == 100.0
    assert "action_execution_options" not in robot0_dict

    robot1_dict = world_dict["robots"][1]
    assert robot1_dict.get("name") == "robot1"
    assert robot1_dict.get("radius") == 0.08
    assert robot1_dict.get("height") == 0.0
    assert robot1_dict.get("color") == (0.8, 0.8, 0.0)
    assert robot1_dict.get("max_linear_velocity") == np.inf
    assert robot1_dict.get("max_angular_velocity") == np.inf
    assert robot1_dict.get("max_linear_acceleration") == np.inf
    assert robot1_dict.get("max_angular_acceleration") == np.inf
    assert robot1_dict.get("location") in (
        "bathroom",
        "counter0_left",
        "counter0_right",
    )
    robot1_pose = world.robots[1].get_pose()
    assert robot1_dict.get("pose").get("position").get("x") == robot1_pose.x
    assert robot1_dict.get("pose").get("position").get("y") == robot1_pose.y
    assert robot1_dict.get("pose").get("position").get("z") == robot1_pose.z
    assert robot1_dict.get("pose").get("rotation_quat").get("w") == robot1_pose.q[0]
    assert robot1_dict.get("pose").get("rotation_quat").get("x") == robot1_pose.q[1]
    assert robot1_dict.get("pose").get("rotation_quat").get("y") == robot1_pose.q[2]
    assert robot1_dict.get("pose").get("rotation_quat").get("z") == robot1_pose.q[3]
    assert robot1_dict.get("grasping").get("generator") == "parallel_grasp"
    assert robot1_dict.get("grasping").get("max_width") == 0.175
    assert robot1_dict.get("grasping").get("depth") == 0.1
    assert robot1_dict.get("grasping").get("height") == 0.04
    assert robot1_dict.get("grasping").get("width_clearance") == 0.01
    assert robot1_dict.get("grasping").get("depth_clearance") == 0.01
    assert robot1_dict.get("path_planner").get("type") == "prm"
    assert robot1_dict.get("path_planner").get("collision_check_step_dist") == 0.025
    assert robot1_dict.get("path_planner").get("max_connection_dist") == 1.5
    assert robot1_dict.get("path_planner").get("max_nodes") == 100
    assert robot1_dict.get("path_planner").get("compress_path") is False
    assert robot1_dict.get("path_executor").get("type") == "constant_velocity"
    assert len(robot1_dict.get("sensors")) == 1
    assert robot1_dict.get("sensors").get("object_detector").get("type") == "fov"
    assert robot1_dict.get("sensors").get("object_detector").get("update_rate_s") == 0.1
    assert (
        robot1_dict.get("sensors").get("object_detector").get("angle_units")
        == "degrees"
    )
    assert robot1_dict.get("sensors").get("object_detector").get("min_angle") == -45.0
    assert robot1_dict.get("sensors").get("object_detector").get("max_angle") == 45.0
    assert robot1_dict.get("sensors").get("object_detector").get("max_range_m") == 1.5
    assert robot1_dict.get("start_sensor_threads") is True
    assert robot1_dict.get("partial_obs_objects") is False
    assert robot1_dict.get("partial_obs_hallways") is False
    assert robot1_dict.get("initial_battery_level") == 100.0
    assert "action_execution_options" not in robot1_dict

    robot2_dict = world_dict["robots"][2]
    assert robot2_dict.get("name") == "robot2"
    assert robot2_dict.get("radius") == 0.06
    assert robot2_dict.get("height") == 0.0
    assert robot2_dict.get("color") == (0.0, 0.8, 0.8)
    assert robot2_dict.get("max_linear_velocity") == np.inf
    assert robot2_dict.get("max_angular_velocity") == np.inf
    assert robot2_dict.get("max_linear_acceleration") == np.inf
    assert robot2_dict.get("max_angular_acceleration") == np.inf
    assert robot2_dict.get("location") in ("bedroom", "my_desk_desktop")
    robot2_pose = world.robots[2].get_pose()
    assert robot2_dict.get("pose").get("position").get("x") == robot2_pose.x
    assert robot2_dict.get("pose").get("position").get("y") == robot2_pose.y
    assert robot2_dict.get("pose").get("position").get("z") == robot2_pose.z
    assert robot2_dict.get("pose").get("rotation_quat").get("w") == robot2_pose.q[0]
    assert robot2_dict.get("pose").get("rotation_quat").get("x") == robot2_pose.q[1]
    assert robot2_dict.get("pose").get("rotation_quat").get("y") == robot2_pose.q[2]
    assert robot2_dict.get("pose").get("rotation_quat").get("z") == robot2_pose.q[3]
    assert "grasping" not in robot2_dict
    assert robot2_dict.get("path_planner").get("type") == "astar"
    assert robot2_dict.get("path_planner").get("grid_resolution") == 0.05
    assert robot2_dict.get("path_planner").get("grid_inflation_radius") == 0.15
    assert robot2_dict.get("path_planner").get("heuristic") == "euclidean"
    assert robot2_dict.get("path_planner").get("diagonal_motion") is True
    assert robot2_dict.get("path_planner").get("compress_path") is False
    assert robot2_dict.get("path_executor").get("type") == "constant_velocity"
    assert "sensors" not in robot2_dict
    assert robot2_dict.get("start_sensor_threads") is True
    assert robot2_dict.get("partial_obs_objects") is False
    assert robot2_dict.get("partial_obs_hallways") is False
    assert robot2_dict.get("initial_battery_level") == 95.0
    exec_opts_dict = robot2_dict.get("action_execution_options")
    assert len(exec_opts_dict) == 6
    assert exec_opts_dict.get("navigate").get("delay") == 0.0
    assert exec_opts_dict.get("navigate").get("success_probability") == 0.9
    assert exec_opts_dict.get("navigate").get("battery_usage") == 0.5
    assert exec_opts_dict.get("navigate").get("rng_seed") == 42
    assert exec_opts_dict.get("pick").get("delay") == 1.0
    assert exec_opts_dict.get("pick").get("success_probability") == 0.75
    assert exec_opts_dict.get("pick").get("battery_usage") == 5.0
    assert "rng_seed" not in exec_opts_dict.get("pick")
    assert exec_opts_dict.get("place").get("delay") == 0.5
    assert exec_opts_dict.get("place").get("success_probability") == 0.75
    assert exec_opts_dict.get("place").get("battery_usage") == 5.0
    assert "rng_seed" not in exec_opts_dict.get("place")
    assert exec_opts_dict.get("open").get("delay") == 0.0
    assert exec_opts_dict.get("open").get("success_probability") == 0.5
    assert exec_opts_dict.get("open").get("battery_usage") == 5.0
    assert "rng_seed" not in exec_opts_dict.get("open")
    assert exec_opts_dict.get("close").get("delay") == 0.0
    assert exec_opts_dict.get("close").get("success_probability") == 0.5
    assert exec_opts_dict.get("close").get("battery_usage") == 5.0
    assert "rng_seed" not in exec_opts_dict.get("close")
    assert exec_opts_dict.get("pick").get("delay") == 1.0
    assert exec_opts_dict.get("pick").get("success_probability") == 0.75
    assert exec_opts_dict.get("pick").get("battery_usage") == 5.0
    assert "rng_seed" not in exec_opts_dict.get("pick")
    assert exec_opts_dict.get("detect").get("delay") == 0.0
    assert exec_opts_dict.get("detect").get("success_probability") == 0.8
    assert exec_opts_dict.get("detect").get("battery_usage") == 2.0
    assert "rng_seed" not in exec_opts_dict.get("detect")

    assert "rooms" in world_dict
    assert len(world_dict["rooms"]) == 3
    assert world_dict["rooms"][0].get("name") == "kitchen"
    assert world_dict["rooms"][1].get("name") == "bedroom"
    assert world_dict["rooms"][2].get("name") == "bathroom"

    assert "hallways" in world_dict
    assert len(world_dict["hallways"]) == 3
    assert world_dict["hallways"][0]["name"] == "hall_bathroom_kitchen"
    assert world_dict["hallways"][1]["name"] == "hall_bathroom_bedroom"
    assert world_dict["hallways"][2]["name"] == "hall_bedroom_kitchen"

    assert "locations" in world_dict
    assert len(world_dict["locations"]) == 5
    assert world_dict["locations"][0]["name"] == "table0"
    assert world_dict["locations"][1]["name"] == "my_desk"
    assert world_dict["locations"][2]["name"] == "counter0"
    assert world_dict["locations"][3]["name"] == "trash"
    assert world_dict["locations"][4]["name"] == "charger"

    assert "objects" in world_dict
    assert len(world_dict["objects"]) == 8
    assert world_dict["objects"][0]["name"] == "banana0"
    assert world_dict["objects"][1]["name"] == "apple0"
    assert world_dict["objects"][2]["name"] == "gala"
    assert world_dict["objects"][3]["name"] == "fuji"
    assert world_dict["objects"][4]["name"] == "water0"
    assert world_dict["objects"][5]["name"] == "banana1"
    assert world_dict["objects"][6]["name"] == "water1"
    assert world_dict["objects"][7]["name"] == "soda"

    # Avoids sensor thread deadlock at shutdown.
    world.shutdown()


@pytest.mark.parametrize("test_world", ["test_world_multirobot.yaml"], indirect=True)
def test_yaml_load_and_write_file(test_world: World) -> None:
    """Tests round-trip loading from, and writing to, a YAML file."""
    temp_file = pathlib.Path(tempfile.mkdtemp()) / "test_world_multirobot.yaml"
    WorldYamlWriter().to_file(test_world, temp_file)

    reloaded_world = WorldYamlLoader().from_file(temp_file)
    assert isinstance(reloaded_world, World)
    assert reloaded_world.name == test_world.name
    assert reloaded_world.object_radius == test_world.object_radius
    assert reloaded_world.wall_height == test_world.wall_height
    assert reloaded_world.inflation_radius == test_world.inflation_radius

    loc_metadata = reloaded_world.get_location_metadata()
    for category in ["table", "desk", "counter", "trash_can", "charger"]:
        assert loc_metadata.has_category(category)

    obj_metadata = reloaded_world.get_object_metadata()
    for category in ["apple", "banana", "water", "coke"]:
        assert obj_metadata.has_category(category)

    # Verify round-trip preserves all entities
    assert len(reloaded_world.robots) == len(test_world.robots)
    for robot_idx, robot in enumerate(reloaded_world.robots):
        assert robot.name == test_world.robots[robot_idx].name

    assert len(reloaded_world.rooms) == len(test_world.rooms)
    for room_idx, room in enumerate(reloaded_world.rooms):
        assert room.name == test_world.rooms[room_idx].name

    assert len(reloaded_world.hallways) == len(test_world.hallways)
    for hallway_idx, hallway in enumerate(reloaded_world.hallways):
        assert hallway.name == test_world.hallways[hallway_idx].name

    assert len(reloaded_world.locations) == len(test_world.locations)
    for location_idx, location in enumerate(reloaded_world.locations):
        assert location.name == test_world.locations[location_idx].name

    assert len(reloaded_world.objects) == len(test_world.objects)
    for obj_idx, obj in enumerate(reloaded_world.objects):
        assert obj.name == test_world.objects[obj_idx].name

    # Avoids sensor thread deadlock at shutdown.
    test_world.shutdown()
    reloaded_world.shutdown()


def test_yaml_write_and_load_held_object() -> None:
    """An object held by a robot is still held after a write and load round trip."""
    world = WorldYamlLoader().from_file(get_data_folder() / "test_world.yaml")
    robot = world.robots[0]
    obj = world.objects[0]
    robot._attach_object(obj)

    reloaded_world = WorldYamlLoader().from_yaml(WorldYamlWriter().to_dict(world))
    assert len(reloaded_world.objects) == len(world.objects)
    held_object = reloaded_world.robots[0].manipulated_object
    assert held_object is not None
    assert held_object.name == obj.name
    assert held_object.parent == reloaded_world.robots[0]

    # Avoids sensor thread deadlock at shutdown.
    world.shutdown()
    reloaded_world.shutdown()


def test_yaml_load_empty_sections() -> None:
    """Empty sections, or an empty world description, are treated as missing."""
    world = WorldYamlLoader().from_yaml(
        {"params": None, "metadata": None, "rooms": None, "hallways": None}
        | {"locations": None, "objects": None, "robots": None}
    )
    assert len(world.rooms) == 0
    assert len(world.robots) == 0

    world = WorldYamlLoader().from_yaml(None)
    assert len(world.rooms) == 0
