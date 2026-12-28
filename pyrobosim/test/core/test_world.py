"""
Unit tests for core world modeling.
"""

import pathlib

import numpy as np
import pytest
from pytest import LogCaptureFixture
from shapely import Point

from pyrobosim.core import Hallway, Object, Robot, World
from pyrobosim.utils.general import get_data_folder
from pyrobosim.utils.pose import Pose
from pyrobosim.utils.world_collision import check_occupancy, is_connectable


class TestWorldModeling:
    """Tests for the world modeling tools"""

    world = World()

    @staticmethod
    @pytest.mark.dependency()  # type: ignore[misc]
    def test_clearing_old_metadata() -> None:
        """Tests the creation of a world and clear out old metadata"""

        data_folder = get_data_folder()
        TestWorldModeling.world.add_metadata(
            locations=[
                pathlib.Path(data_folder) / "example_location_data_furniture.yaml",
                pathlib.Path(data_folder) / "example_location_data_accessories.yaml",
            ],
            objects=[
                pathlib.Path(data_folder) / "example_object_data_food.yaml",
                pathlib.Path(data_folder) / "example_object_data_drink.yaml",
            ],
        )

        assert isinstance(TestWorldModeling.world, World)
        assert len(TestWorldModeling.world.get_location_metadata().sources) == 2
        assert len(TestWorldModeling.world.get_object_metadata().sources) == 2

        # Clear out previous metadata before setting new one
        TestWorldModeling.world.set_metadata(
            locations=pathlib.Path(data_folder)
            / "example_location_data_furniture.yaml",
            objects=pathlib.Path(data_folder) / "example_object_data_food.yaml",
        )

        assert len(TestWorldModeling.world.get_location_metadata().sources) == 1
        assert len(TestWorldModeling.world.get_object_metadata().sources) == 1

        # Add more metadata
        TestWorldModeling.world.add_metadata(
            locations=[
                pathlib.Path(data_folder) / "example_location_data_accessories.yaml",
            ],
            objects=[pathlib.Path(data_folder) / "example_object_data_drink.yaml"],
        )

        assert len(TestWorldModeling.world.get_location_metadata().sources) == 2
        assert len(TestWorldModeling.world.get_object_metadata().sources) == 2

    @staticmethod
    @pytest.mark.dependency()  # type: ignore[misc]
    def test_create_world_default() -> None:
        """Tests the creation of a world"""

        TestWorldModeling.world = World()

        data_folder = get_data_folder()
        TestWorldModeling.world.set_metadata(
            locations=[
                pathlib.Path(data_folder) / "example_location_data_furniture.yaml",
                pathlib.Path(data_folder) / "example_location_data_accessories.yaml",
            ],
            objects=[
                pathlib.Path(data_folder) / "example_object_data_food.yaml",
                pathlib.Path(data_folder) / "example_object_data_drink.yaml",
            ],
        )

        assert isinstance(TestWorldModeling.world, World)
        assert len(TestWorldModeling.world.get_location_metadata().sources) == 2
        assert len(TestWorldModeling.world.get_object_metadata().sources) == 2

    ##############################################
    # These tests incrementally build up a world #
    ##############################################

    @staticmethod
    @pytest.mark.dependency(depends=["TestWorldModeling::test_create_world_default"])  # type: ignore[misc]
    def test_create_room() -> None:
        """Tests the creation of a room"""

        room1_name = "kitchen"
        room1_coords = [(-1, -1), (1.5, -1), (1.5, 1.5), (0.5, 1.5)]
        TestWorldModeling.world.add_room(
            name=room1_name, footprint=room1_coords, color=[1, 0, 0]
        )

        assert len(TestWorldModeling.world.rooms) == 1
        assert TestWorldModeling.world.get_room_names() == ["kitchen"]
        assert TestWorldModeling.world.get_room_by_name(room1_name) is not None

        room2_name = "bedroom"
        room2_coords = [(1.75, 2.5), (3.5, 2.5), (3.5, 4), (1.75, 4)]
        TestWorldModeling.world.add_room(
            name=room2_name, footprint=room2_coords, color=[1, 0, 0]
        )

        assert len(TestWorldModeling.world.rooms) == 2
        assert TestWorldModeling.world.get_room_names() == ["kitchen", "bedroom"]
        assert TestWorldModeling.world.get_room_by_name(room2_name) is not None

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=[
            "TestWorldModeling::test_create_world_default",
            "TestWorldModeling::test_create_room",
        ]
    )
    def test_create_hallway() -> None:
        """Tests the creation of a hallway between 2 rooms"""

        hallway = TestWorldModeling.world.add_hallway(
            room_start="kitchen",
            room_end="bedroom",
            offset=0.5,
            conn_method="auto",
            width=0.5,
        )
        assert len(TestWorldModeling.world.hallways) == 1
        assert TestWorldModeling.world.get_hallway_names() == ["hall_bedroom_kitchen"]
        assert (
            TestWorldModeling.world.get_hallway_by_name("hall_kitchen_bedroom")
            == hallway
        )
        assert (
            TestWorldModeling.world.get_hallway_by_name("hall_bedroom_kitchen")
            == hallway
        )
        assert TestWorldModeling.world.get_hallways_from_rooms(
            "kitchen", "bedroom"
        ) == [hallway]
        assert TestWorldModeling.world.get_hallways_from_rooms(
            "bedroom", "kitchen"
        ) == [hallway]
        assert TestWorldModeling.world.get_hallways_attached_to_room("bedroom") == [
            hallway
        ]
        assert TestWorldModeling.world.get_hallways_attached_to_room("kitchen") == [
            hallway
        ]

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=[
            "TestWorldModeling::test_create_world_default",
            "TestWorldModeling::test_create_room",
            "TestWorldModeling::test_create_hallway",
        ],
    )
    def test_create_location(caplog: LogCaptureFixture) -> None:
        """Tests the creation of locations"""
        table = TestWorldModeling.world.add_location(
            category="table",
            parent="kitchen",
            pose=Pose(x=0.85, y=-0.5, z=0.0, yaw=-np.pi / 2.0),
        )

        assert len(TestWorldModeling.world.locations) == 1
        assert (
            TestWorldModeling.world.get_location_by_name("table0") == table
        )  # automatic naming check
        assert TestWorldModeling.world.get_locations() == [table]
        assert TestWorldModeling.world.get_locations(category_list=["table"]) == [table]
        assert TestWorldModeling.world.get_locations(category_list=["desk"]) == []
        assert TestWorldModeling.world.get_location_names() == ["table0"]
        assert TestWorldModeling.world.get_location_names(category_list=["table"]) == [
            "table0"
        ]
        assert TestWorldModeling.world.get_location_names(category_list=["desk"]) == []

        desk = TestWorldModeling.world.add_location(
            category="desk",
            parent="bedroom",
            name="study_desk",
            pose=Pose(x=3.15, y=3.65, z=0.0, yaw=0.0),
        )
        assert len(TestWorldModeling.world.locations) == 2
        assert TestWorldModeling.world.get_location_by_name("study_desk") == desk
        assert TestWorldModeling.world.get_locations() == [table, desk]
        assert TestWorldModeling.world.get_locations(category_list=["table"]) == [table]
        assert TestWorldModeling.world.get_locations(category_list=["desk"]) == [desk]
        assert TestWorldModeling.world.get_location_names() == ["table0", "study_desk"]
        assert TestWorldModeling.world.get_location_names(category_list=["table"]) == [
            "table0"
        ]
        assert TestWorldModeling.world.get_location_names(category_list=["desk"]) == [
            "study_desk"
        ]

        # Check object spawns
        assert TestWorldModeling.world.get_object_spawns() == (
            table.children + desk.children
        )
        assert (
            TestWorldModeling.world.get_object_spawns(category_list=["table"])
            == table.children
        )
        assert (
            TestWorldModeling.world.get_object_spawns(category_list=["desk"])
            == desk.children
        )
        assert TestWorldModeling.world.get_object_spawn_names() == [
            "table0_tabletop",
            "study_desk_desktop",
        ]
        assert TestWorldModeling.world.get_object_spawn_names(
            category_list=["table"]
        ) == ["table0_tabletop"]
        assert TestWorldModeling.world.get_object_spawn_names(
            category_list=["desk"]
        ) == ["study_desk_desktop"]

        # Test missing parent
        result = TestWorldModeling.world.add_location(
            category="desk",
            pose=Pose(),
        )
        assert result is None
        assert "Location instance or parent must be specified." in caplog.text
        caplog.clear()

        # Test invalid category
        result = TestWorldModeling.world.add_location(
            category="does_not_exist",
            parent="bedroom",
            pose=Pose(),
        )
        assert result is None
        assert "Invalid location category: does_not_exist" in caplog.text

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=[
            "TestWorldModeling::test_create_world_default",
            "TestWorldModeling::test_create_room",
            "TestWorldModeling::test_create_hallway",
            "TestWorldModeling::test_create_location",
        ]
    )
    def test_create_object(caplog: LogCaptureFixture) -> None:
        """Tests adding objects to a location"""

        apple = TestWorldModeling.world.add_object(category="apple", parent="table0")
        banana = TestWorldModeling.world.add_object(
            category="banana",
            name="ripe_banana",
            parent="study_desk",
        )
        assert len(TestWorldModeling.world.objects) == 2

        # second apple
        test_obj = TestWorldModeling.world.objects[1]
        assert isinstance(test_obj, Object)
        assert (
            TestWorldModeling.world.get_object_by_name("apple0") == apple
        )  # Automatic naming
        assert (
            TestWorldModeling.world.get_object_by_name("ripe_banana") == banana
        )  # Manual naming
        assert TestWorldModeling.world.get_objects() == [apple, banana]
        assert TestWorldModeling.world.get_objects(category_list=["apple"]) == [apple]
        assert TestWorldModeling.world.get_objects(category_list=["banana"]) == [banana]
        assert TestWorldModeling.world.get_objects(category_list=["water"]) == []
        assert TestWorldModeling.world.get_object_names() == ["apple0", "ripe_banana"]
        assert TestWorldModeling.world.get_object_names(category_list=["apple"]) == [
            "apple0"
        ]
        assert TestWorldModeling.world.get_object_names(category_list=["banana"]) == [
            "ripe_banana"
        ]
        assert TestWorldModeling.world.get_object_names(category_list=["water"]) == []

        # Test invalid category
        result = TestWorldModeling.world.add_object(
            category="does_not_exist",
            parent="study_desk",
            pose=Pose(),
        )
        assert result is None
        assert "Invalid object category: does_not_exist" in caplog.text

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=[
            "TestWorldModeling::test_create_world_default",
            "TestWorldModeling::test_create_room",
            "TestWorldModeling::test_create_hallway",
            "TestWorldModeling::test_create_location",
            "TestWorldModeling::test_create_object",
        ]
    )
    def test_add_robot(caplog: LogCaptureFixture) -> None:
        """Tests adding a robot to the world"""
        from pyrobosim.core import Robot
        from pyrobosim.navigation.rrt import RRTPlanner

        world_robots = TestWorldModeling.world.robots
        path_planner = RRTPlanner()

        # Add a robot at a specific location, but let the pose be sampled.
        robot = Robot(name="test_robot", radius=0.05, path_planner=path_planner)
        TestWorldModeling.world.add_robot(robot, loc="kitchen")
        assert len(world_robots) == 1
        assert isinstance(world_robots[0], Robot)
        assert world_robots[0].location == TestWorldModeling.world.get_entity_by_name(
            "kitchen"
        )

        # Add a robot at a specific location, but let it be sampled.
        robot = Robot(name="other_test_robot", radius=0.05, path_planner=path_planner)
        target_pose = Pose(x=2.5, y=3.0, yaw=np.pi / 2.0)
        TestWorldModeling.world.add_robot(robot, loc="bedroom", pose=target_pose)
        assert len(world_robots) == 2
        assert isinstance(world_robots[1], Robot)
        assert world_robots[1].location == TestWorldModeling.world.get_entity_by_name(
            "bedroom"
        )
        assert world_robots[1].get_pose() == target_pose

        # Add a robot with the same name as an existing robot, which should fail gracefully
        caplog.clear()
        robot = Robot(name="test_robot", radius=0.05, path_planner=path_planner)
        TestWorldModeling.world.add_robot(robot, loc="bedroom")
        assert len(world_robots) == 2
        assert "Robot name test_robot already exists in world." in caplog.text

    #############################################
    # These tests utilize the fully built world #
    #############################################

    @staticmethod
    @pytest.mark.dependency(depends=["TestWorldModeling::test_add_robot"])  # type: ignore[misc]
    def test_check_occupancy() -> None:
        """Tests occupancy using the entity polygons."""

        # Free pose in a room
        free_room_pose = Pose(x=1.0, y=1.0)
        assert not check_occupancy(free_room_pose, TestWorldModeling.world)

        # Free pose in a hallway
        free_hallway_pose = Pose(x=1.3, y=2.2)
        assert not check_occupancy(free_hallway_pose, TestWorldModeling.world)

        # Occupied pose in a room due to locations
        occupied_pose_in_table = Pose(x=1.0, y=-0.5)
        assert check_occupancy(occupied_pose_in_table, TestWorldModeling.world)

        # Occupied pose outside the walls
        occupied_pose_outside_walls = Pose(x=0.0, y=3.0)
        assert check_occupancy(occupied_pose_outside_walls, TestWorldModeling.world)

    @staticmethod
    @pytest.mark.dependency(depends=["TestWorldModeling::test_add_robot"])  # type: ignore[misc]
    def test_collides_with_robots() -> None:
        """Tests if poses are colliding with robots."""

        robot_0 = TestWorldModeling.world.robots[0]
        robot_1 = TestWorldModeling.world.robots[1]

        # Free poses should not return collision
        free_hallway_pose = Pose(x=1.3, y=2.2)
        assert not TestWorldModeling.world.collides_with_robots(free_hallway_pose)

        # Both robot poses should return collision if no robot is specified.
        assert TestWorldModeling.world.collides_with_robots(robot_0.get_pose())
        assert TestWorldModeling.world.collides_with_robots(robot_1.get_pose())

        # Robots should collide with each other
        assert not TestWorldModeling.world.collides_with_robots(
            robot_0.get_pose(), robot=robot_0
        )
        assert TestWorldModeling.world.collides_with_robots(
            robot_1.get_pose(), robot=robot_0
        )
        assert TestWorldModeling.world.collides_with_robots(
            robot_0.get_pose(), robot=robot_1
        )
        assert not TestWorldModeling.world.collides_with_robots(
            robot_1.get_pose(), robot=robot_1
        )

    @staticmethod
    @pytest.mark.dependency(depends=["TestWorldModeling::test_add_robot"])  # type: ignore[misc]
    def test_is_connectable() -> None:
        """Tests if poses are connectable in a straight line."""

        # Test with a simple straight line in free space
        pose_start = Pose(x=1.0, y=0.25)
        pose_goal = Pose(x=0.5, y=1.0)

        # Default arguments should return True.
        assert is_connectable(pose_start, pose_goal, TestWorldModeling.world)

        # If the max connection distance is larger than the actual distance, this should return False instead.
        assert not is_connectable(
            pose_start,
            pose_goal,
            TestWorldModeling.world,
            max_dist=0.5,
        )

        # Test with a straight line right near a wall
        pose_start = Pose(x=1.5, y=2.4)
        pose_goal = Pose(x=3.0, y=2.75)

        # With a small step distance, this should return False
        assert not is_connectable(
            pose_start,
            pose_goal,
            TestWorldModeling.world,
            step_dist=0.01,
        )

        # With a large step distance, this should return True as the collision point is skipped
        assert not is_connectable(
            pose_start,
            pose_goal,
            TestWorldModeling.world,
            step_dist=0.5,
        )

        # The goal itself must be checked, even if it is closer than the step distance.
        pose_start = Pose(x=1.425, y=0.5)
        pose_goal = Pose(x=1.453, y=0.5)
        assert not check_occupancy(pose_start, TestWorldModeling.world)
        assert check_occupancy(pose_goal, TestWorldModeling.world)
        for step_dist in (0.01, 0.1):
            assert not is_connectable(
                pose_start,
                pose_goal,
                TestWorldModeling.world,
                step_dist=step_dist,
            )

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=[
            "TestWorldModeling::test_check_occupancy",
            "TestWorldModeling::test_collides_with_robots",
            "TestWorldModeling::test_is_connectable",
        ],
    )
    def test_reset_world() -> None:
        """Tests resetting a world."""
        world = TestWorldModeling.world

        world.reset()
        assert world.num_rooms == 2
        assert world.num_locations == 2
        assert world.num_hallways == 1
        assert world.num_objects == 2
        assert len(world.robots) == 2

        # Reset with "deterministic" mode
        original_robot_0_pose = world.robots[0].get_pose()
        original_apple_pose = world.objects[0].pose
        world.reset(deterministic=True)
        assert world.robots[0].get_pose() == original_robot_0_pose
        assert world.objects[0].pose == original_apple_pose

        # Now reset with a fixed seed.
        seed = 1234
        world.reset(seed=seed)

        assert world.num_rooms == 2
        assert world.num_locations == 2
        assert world.num_hallways == 1
        assert world.num_objects == 2
        assert len(world.robots) == 2

        original_robot_0_pose = world.robots[0].get_pose()
        original_apple_pose = world.objects[0].pose
        for _ in range(10):
            world.reset(seed=seed)
            assert world.robots[0].get_pose() == original_robot_0_pose
            assert world.objects[0].pose == original_apple_pose

    ##############################################
    # These tests incrementally clean up a world #
    ##############################################

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=["TestWorldModeling::test_reset_world"],
    )
    def test_remove_robot(caplog: LogCaptureFixture) -> None:
        """Tests deleting robots from the world"""

        assert TestWorldModeling.world.remove_robot("test_robot") is True
        assert len(TestWorldModeling.world.robots) == 1

        assert TestWorldModeling.world.remove_robot("other_test_robot") is True
        assert len(TestWorldModeling.world.robots) == 0

        assert TestWorldModeling.world.remove_robot("does_not_exist") is False
        assert "Could not find robot does_not_exist to remove." in caplog.text

    @staticmethod
    @pytest.mark.dependency(depends=["TestWorldModeling::test_remove_robot"])  # type: ignore[misc]
    def test_remove_object() -> None:
        """Tests deleting objects from the world"""

        assert TestWorldModeling.world.remove_object("ripe_banana") is True
        assert len(TestWorldModeling.world.locations) == 2
        assert TestWorldModeling.world.get_object_by_name("ripe_banana") is None
        assert TestWorldModeling.world.objects[0].name == "apple0"

    @staticmethod
    @pytest.mark.dependency(depends=["TestWorldModeling::test_create_location"])  # type: ignore[misc]
    def test_remove_location(caplog: LogCaptureFixture) -> None:
        """Tests removing a location from the world"""

        assert TestWorldModeling.world.remove_location("study_desk") is True
        assert len(TestWorldModeling.world.locations) == 1
        assert TestWorldModeling.world.get_location_by_name("study_desk") is None
        assert "Location not found: study_desk" in caplog.text

    @staticmethod
    @pytest.mark.dependency(depends=["TestWorldModeling::test_create_hallway"])  # type: ignore[misc]
    def test_remove_hallway() -> None:
        """Tests removing a hallway"""

        hallways = TestWorldModeling.world.get_hallways_from_rooms("kitchen", "bedroom")
        assert len(hallways) == 1
        assert isinstance(hallways[0], Hallway)

        assert TestWorldModeling.world.remove_hallway(hallways[0]) is True
        hallways = TestWorldModeling.world.get_hallways_from_rooms("kitchen", "bedroom")
        assert len(hallways) == 0

    @staticmethod
    @pytest.mark.dependency(depends=["TestWorldModeling::test_create_room"])  # type: ignore[misc]
    def test_remove_room() -> None:
        """Tests deleting rooms"""

        assert TestWorldModeling.world.remove_room("bedroom") is True
        assert len(TestWorldModeling.world.rooms) == 1
        assert TestWorldModeling.world.rooms[0].name == "kitchen"

    @staticmethod
    @pytest.mark.dependency(  # type: ignore[misc]
        depends=[
            "TestWorldModeling::test_remove_room",
            "TestWorldModeling::test_remove_hallway",
            "TestWorldModeling::test_remove_location",
            "TestWorldModeling::test_remove_object",
        ],
    )
    def test_hierarchical_cleanup() -> None:
        """Tests if an entity is automatically deleted on parent deletion"""

        TestWorldModeling.world.add_object(category="apple", parent="table0")
        loc = TestWorldModeling.world.get_location_by_name("table0")
        assert len(loc.children[0].children) == 2
        assert TestWorldModeling.world.remove_room("kitchen") is True
        assert len(TestWorldModeling.world.rooms) == 0
        assert len(TestWorldModeling.world.hallways) == 0
        assert len(TestWorldModeling.world.locations) == 0
        assert len(TestWorldModeling.world.objects) == 0


def test_removing_room_updates_occupancy() -> None:
    world = World()
    world.add_room(name="room", footprint=[(-1, -1), (1, -1), (1, 1), (-1, 1)])
    assert not check_occupancy((0, 0), world)

    assert world.remove_room("room")
    assert check_occupancy((0, 0), world)
    assert world.total_sensing_polygon.is_empty
    assert world.total_external_polygon.is_empty


@pytest.mark.parametrize("known_closed", [False, True])
def test_removing_hallway_updates_occupancy(known_closed: bool) -> None:
    world = World(inflation_radius=0.15)
    for name, x in [("left", 0), ("right", 4)]:
        world.add_room(
            name=name,
            footprint=[(x - 1, -1), (x + 1, -1), (x + 1, 1), (x - 1, 1)],
        )
    hallway = world.add_hallway(room_start="left", room_end="right", width=0.8)
    assert hallway is not None
    robot = Robot(name="robot", radius=0.1, partial_obs_hallways=known_closed)
    world.add_robot(robot, loc="left", pose=Pose())

    assert not check_occupancy((2, 0), world, robot)
    if known_closed:
        robot.set_pose(hallway.nav_poses[0])
        assert robot.close_location().is_success()
        robot.set_pose(Pose())
        assert robot.get_known_closed_hallways() == [hallway]

    assert world.remove_hallway(hallway)
    for observer in (None, robot):
        assert check_occupancy((2, 0), world, observer)
        assert not check_occupancy((0, 0), world, observer)
        # The configured clearance still applies beside the remaining room walls.
        assert check_occupancy((0, 0.95), world, observer)

    # A replacement should not inherit a deleted hallway's observed closed state.
    assert world.add_hallway(room_start="left", room_end="right", width=0.8)
    assert not check_occupancy((2, 0), world, robot)


def test_removing_location_updates_occupancy() -> None:
    world = World()
    world.set_metadata(locations=get_data_folder() / "example_location_data.yaml")
    world.add_room(name="room", footprint=[(-1, -1), (1, -1), (1, 1), (-1, 1)])
    desk = world.add_location(category="desk", parent="room", pose=Pose())
    assert desk is not None
    assert check_occupancy((0, 0), world)

    assert world.remove_location(desk)
    assert not check_occupancy((0, 0), world)


def test_updating_location_updates_occupancy() -> None:
    world = World(inflation_radius=0.1)
    world.set_metadata(locations=get_data_folder() / "example_location_data.yaml")
    world.add_room(name="room", footprint=[(-2, -1), (2, -1), (2, 1), (-2, 1)])
    desk = world.add_location(category="desk", parent="room", pose=Pose(x=-1.0))
    other_desk = world.add_location(category="desk", parent="room", pose=Pose(x=1.0))
    assert desk is not None and other_desk is not None
    robot = Robot(name="robot", radius=0.1, partial_obs_hallways=True)
    world.add_robot(robot, loc="room", pose=Pose(y=-0.8))

    assert world.update_location(desk, Pose())
    # Rejected updates should not change anything.
    assert not world.update_location(desk, Pose(x=0.8))
    assert not world.update_location(desk, Pose(x=-1.9))

    for observer in (None, robot):
        assert not check_occupancy((-1, 0), world, observer)
        assert check_occupancy((0, 0), world, observer)
        # The inflation radius applies around the new footprint.
        assert check_occupancy((-0.35, 0), world, observer)
    # The lidar sees the location at its new pose only.
    assert world.total_external_polygon.contains(Point(-1, 0))
    assert not world.total_external_polygon.contains(Point(0, 0))


@pytest.mark.parametrize("x", [-0.6, 1.0])
def test_updating_location_updates_nav_poses(x: float) -> None:
    world = World()
    world.set_metadata(locations=get_data_folder() / "example_location_data.yaml")
    world.add_room(name="room", footprint=[(-2, -1), (2, -1), (2, 1), (-2, 1)])
    desk = world.add_location(category="desk", parent="room", pose=Pose(x=-1.0))
    assert desk is not None

    # With the shorter move, one navigation pose lands inside the old footprint.
    assert world.update_location(desk, Pose(x=x))
    expected = [(x, -0.5), (x - 0.5, 0.0), (x, 0.5), (x + 0.5, 0.0)]
    spawn = desk.children[0]
    for poses in (spawn.nav_poses, [node.pose for node in spawn.graph_nodes]):
        assert np.array([(p.x, p.y) for p in poses]) == pytest.approx(
            np.array(expected)
        )


def test_updating_location_to_another_room() -> None:
    world = World()
    world.set_metadata(locations=get_data_folder() / "example_location_data.yaml")
    for name, x in [("left", 0), ("right", 4)]:
        world.add_room(
            name=name,
            footprint=[(x - 1, -1), (x + 1, -1), (x + 1, 1), (x - 1, 1)],
        )
    left, right = world.rooms
    desk = world.add_location(category="desk", parent="left", pose=Pose())
    assert desk is not None

    assert world.update_location(desk, Pose(x=4.0), room="right")
    assert left.locations == []
    assert right.locations == [desk]
    assert not check_occupancy((0, 0), world)
    assert check_occupancy((4, 0), world)

    # The location can be removed from its new room, after which it cannot be updated.
    assert world.remove_location(desk)
    assert not check_occupancy((4, 0), world)
    assert not world.update_location(desk, Pose(), room="left")


def test_location_nav_poses_follow_other_locations() -> None:
    world = World()
    world.set_metadata(locations=get_data_folder() / "example_location_data.yaml")
    world.add_room(name="room", footprint=[(-2, -1), (2, -1), (2, 1), (-2, 1)])
    desk = world.add_location(category="desk", parent="room", pose=Pose())
    assert desk is not None
    spawn = desk.children[0]
    assert len(spawn.nav_poses) == 4

    # A second desk covers one of the navigation poses, regardless of insertion order.
    blocker = world.add_location(category="desk", parent="room", pose=Pose(x=-0.7))
    assert blocker is not None
    assert len(spawn.nav_poses) == 3
    assert len(spawn.graph_nodes) == 3

    # The navigation pose comes back once the second desk is moved away or removed.
    assert world.update_location(blocker, Pose(x=-1.5))
    assert len(spawn.nav_poses) == 4
    assert world.update_location(blocker, Pose(x=-0.7))
    assert len(spawn.nav_poses) == 3
    assert world.remove_location(blocker)
    assert len(spawn.nav_poses) == 4
    assert len(spawn.graph_nodes) == 4


def test_updating_location_moves_its_objects() -> None:
    world = World()
    world.set_metadata(
        locations=get_data_folder() / "example_location_data.yaml",
        objects=get_data_folder() / "example_object_data.yaml",
    )
    world.add_room(name="room", footprint=[(-2, -1), (2, -1), (2, 1), (-2, 1)])
    desk = world.add_location(category="desk", parent="room", pose=Pose(x=-1.0))
    assert desk is not None
    apple = world.add_object(
        category="apple", parent=desk, pose=Pose(x=-0.9, y=0.1, yaw=0.5)
    )
    assert apple is not None
    height = apple.pose.z

    # The object keeps its pose relative to the location.
    assert world.update_location(desk, Pose(x=1.0, yaw=np.pi / 2.0))
    assert apple.parent == desk.children[0]
    assert apple.pose.is_approx(Pose(x=0.9, y=0.1, z=height, yaw=0.5 + np.pi / 2.0))
    assert apple.polygon.within(desk.polygon)
    assert apple.collision_polygon.contains(Point(0.9, 0.1))


def test_removing_entities_updates_bounds() -> None:
    world = World()
    world.add_room(name="near", footprint=[(0, 0), (1, 0), (1, 1), (0, 1)])
    world.add_room(name="far", footprint=[(5, 2), (6, 2), (6, 3), (5, 3)])
    assert world.x_bounds == [0.0, 6.0]
    assert world.y_bounds == [0.0, 3.0]

    hallway = world.add_hallway(
        room_start="near",
        room_end="far",
        width=0.5,
        conn_method="points",
        conn_points=[(0.5, 0.5), (0.5, 4.0), (5.5, 4.0), (5.5, 2.5)],
    )
    assert hallway is not None
    assert world.y_bounds == [0.0, 4.25]

    assert world.remove_hallway(hallway)
    assert world.y_bounds == [0.0, 3.0]
    assert world.remove_room("far")
    assert world.x_bounds == [0.0, 1.0]
    assert world.y_bounds == [0.0, 1.0]
    assert world.remove_room("near")
    assert world.x_bounds is None
    assert world.y_bounds is None


def test_deferred_updates() -> None:
    def build(world: World) -> None:
        for name, x in [("left", 0), ("right", 4)]:
            world.add_room(
                name=name,
                footprint=[(x - 1, -1), (x + 1, -1), (x + 1, 1), (x - 1, 1)],
            )
        world.add_hallway(room_start="left", room_end="right", width=0.8)
        world.add_location(category="desk", parent="left", pose=Pose())
        world.add_location(category="desk", parent="left", pose=Pose(x=-0.7))

    worlds = []
    for deferred in (False, True):
        world = World(inflation_radius=0.1)
        world.set_metadata(locations=get_data_folder() / "example_location_data.yaml")
        if deferred:
            with world.deferred_updates():
                # Nested blocks only update once the outermost one ends.
                with world.deferred_updates():
                    build(world)
                assert world.total_internal_polygon.is_empty
                assert world.x_bounds is None
        else:
            build(world)
        worlds.append(world)

    expected, actual = worlds
    assert not actual.updates_deferred
    assert actual.total_internal_polygon.equals(expected.total_internal_polygon)
    assert actual.total_external_polygon.equals(expected.total_external_polygon)
    assert actual.x_bounds == expected.x_bounds
    assert actual.y_bounds == expected.y_bounds
    for entity_type in ("hallways", "object_spawns"):
        for expected_entity, actual_entity in zip(
            getattr(expected, entity_type), getattr(actual, entity_type)
        ):
            assert [node.pose for node in actual_entity.graph_nodes] == [
                node.pose for node in expected_entity.graph_nodes
            ]


def test_set_inflation_radius_updates_occupancy() -> None:
    world = World()
    world.set_metadata(locations=get_data_folder() / "example_location_data.yaml")
    for name, x in [("left", 0), ("right", 4)]:
        world.add_room(
            name=name,
            footprint=[(x - 1, -1), (x + 1, -1), (x + 1, 1), (x - 1, 1)],
        )
    world.add_hallway(room_start="left", room_end="right", width=0.8)
    world.add_location(category="desk", parent="left", pose=Pose())

    # Points close to a location, a room wall, and a hallway wall, respectively.
    points = [(-0.35, 0), (0, 0.9), (2, 0.3)]
    for point in points:
        assert not check_occupancy(point, world)
    world.set_inflation_radius(0.2)
    for point in points:
        assert check_occupancy(point, world)


def test_save_initial_state() -> None:
    """A world built in code resets to the state saved as its initial state."""
    world = World()
    world.add_room(name="room", footprint=[(-1, -1), (1, -1), (1, 1), (-1, 1)])
    robot = Robot(name="robot")
    world.add_robot(robot, pose=Pose(x=0.0, y=0.0))

    world.save_initial_state()
    robot.set_pose(Pose(x=0.5, y=0.5))
    world.reset()

    pose = world.robots[0].get_pose()
    assert pose.x == pytest.approx(0.0)
    assert pose.y == pytest.approx(0.0)


def test_get_location_from_pose_near_location() -> None:
    """A pose in collision next to a location is still in the room containing it."""
    world = World(inflation_radius=0.1)
    world.set_metadata(
        locations=get_data_folder() / "example_location_data.yaml",
        objects=get_data_folder() / "example_object_data.yaml",
    )
    room = world.add_room(name="room", footprint=[(-2, -2), (2, -2), (2, 2), (-2, 2)])
    table = world.add_location(category="table", parent="room", pose=Pose())
    assert room is not None
    assert table is not None

    # Just outside the table, but inside its inflated collision polygon.
    pose = Pose(x=table.polygon.bounds[2] + 0.05, y=0.0)
    assert not room.is_collision_free(pose)
    assert world.get_location_from_pose(pose) == room


def test_get_location_from_pose_near_hallway_wall() -> None:
    """A pose in collision next to a hallway wall is still in that hallway."""
    world = World(inflation_radius=0.1)
    world.add_room(name="room_a", footprint=[(0, 0), (1, 0), (1, 1), (0, 1)])
    world.add_room(name="room_b", footprint=[(3, 0), (4, 0), (4, 1), (3, 1)])
    hallway = world.add_hallway(room_start="room_a", room_end="room_b", width=0.4)
    assert hallway is not None

    # Between the rooms, inside the hallway but within the inflation radius of its wall.
    pose = Pose(x=2.0, y=0.65)
    assert not hallway.is_collision_free(pose)
    assert world.get_location_from_pose(pose) == hallway

    # Outside the hallway entirely.
    assert world.get_location_from_pose(Pose(x=2.0, y=2.0)) is None


def test_remove_held_object_and_robot() -> None:
    """Removing a held object, or the robot holding it, leaves no dangling references."""
    world = World()
    world.set_metadata(
        locations=get_data_folder() / "example_location_data.yaml",
        objects=get_data_folder() / "example_object_data.yaml",
    )
    world.add_room(name="room", footprint=[(-2, -2), (2, -2), (2, 2), (-2, 2)])
    world.add_location(category="table", parent="room", pose=Pose())
    robot = Robot(name="robot")
    world.add_robot(robot, loc="room")

    apple = world.add_object(category="apple", parent="table0")
    assert apple is not None
    robot._attach_object(apple)
    assert world.remove_object(apple)
    assert robot.manipulated_object is None

    banana = world.add_object(category="banana", parent="table0")
    assert banana is not None
    robot._attach_object(banana)
    assert world.remove_robot(robot)
    assert len(world.objects) == 0


def test_add_location_invalid_parent(caplog: LogCaptureFixture) -> None:
    """A location whose parent is not a room in the world is not added."""
    world = World()
    world.set_metadata(
        locations=get_data_folder() / "example_location_data.yaml",
        objects=get_data_folder() / "example_object_data.yaml",
    )
    world.add_room(name="room", footprint=[(-2, -2), (2, -2), (2, 2), (-2, 2)])

    assert world.add_location(category="table", parent="bad_room") is None
    assert "must have a valid room as its parent" in caplog.text
    assert len(world.locations) == 0


def test_is_connectable_invalid_step_dist() -> None:
    world = World()
    world.add_room(name="room", footprint=[(-2, -2), (2, -2), (2, 2), (-2, 2)])
    with pytest.raises(ValueError) as exc_info:
        is_connectable(Pose(), Pose(x=1.0), world, step_dist=0.0)
    assert str(exc_info.value) == "step_dist must be a positive value."
