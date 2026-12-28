#!/usr/bin/env python3

"""
Unit tests for robot class.
"""

import pathlib
import threading
import time

import numpy as np
import pytest
from pytest import CaptureFixture, LogCaptureFixture

from pyrobosim.core import Pose, Robot, World, WorldYamlLoader
from pyrobosim.navigation.execution import ConstantVelocityExecutor
from pyrobosim.navigation.world_graph import WorldGraphPlanner
from pyrobosim.planning.actions import (
    ExecutionOptions,
    ExecutionStatus,
    TaskAction,
    TaskPlan,
)
from pyrobosim.utils.general import get_data_folder
from pyrobosim.utils.path import Path


class TestRobot:
    @pytest.fixture(autouse=True)  # type: ignore[misc]
    def create_test_world(self) -> None:
        self.test_world = WorldYamlLoader().from_file(
            pathlib.Path(get_data_folder()) / "test_world.yaml",
        )

    def create_test_plan(self) -> TaskPlan:
        actions = [
            TaskAction(
                "navigate",
                source_location="kitchen",
                target_location="my_desk",
            ),
            TaskAction("detect", object="apple"),
            TaskAction("pick", object="apple"),
            TaskAction("place", object="apple"),
            TaskAction(
                "navigate",
                source_location="my_desk",
                target_location="hall_kitchen_bedroom",
            ),
            TaskAction("close", target_location="hall_kitchen_bedroom"),
            TaskAction("open", target_location="hall_kitchen_bedroom"),
        ]
        return TaskPlan(actions=actions)

    def test_create_robot_default_args(self, capsys: CaptureFixture) -> None:
        """Check that a robot can be created with all default arguments."""
        robot = Robot()

        assert robot.name == "robot"
        pose = robot.get_pose()
        assert pose.x == pytest.approx(0.0)
        assert pose.y == pytest.approx(0.0)
        assert pose.z == pytest.approx(0.0)
        assert pose.eul == pytest.approx([0.0, 0.0, 0.0])
        assert robot.radius == pytest.approx(0.0)
        assert robot.height == pytest.approx(0.0)
        assert robot.color == pytest.approx((0.8, 0.0, 0.8))
        assert robot.path_planner is None
        assert robot.path_executor is None
        assert robot.grasp_generator is None
        assert robot.world is None
        assert not robot.partial_obs_objects
        assert not robot.partial_obs_hallways
        assert robot.battery_level == 100.0

        robot.print_details()
        out, _ = capsys.readouterr()
        expected_details_str = (
            "Robot: robot\n"
            + "\tPose: [x=0.00, y=0.00, z=0.00, qw=1.000, qx=0.000, qy=-0.000, qz=0.000]\n"
            + "\tBattery: 100.00%\n"
        )
        assert out == expected_details_str

    def test_create_robot_nondefault_args(self, capsys: CaptureFixture) -> None:
        """Check that a robot can be created with nondefault arguments."""
        robot = Robot(
            name="test_robot",
            pose=Pose(x=1.0, y=2.0, yaw=np.pi / 2.0),
            radius=0.1,
            height=0.15,
            color=(0.5, 0.5, 0.5),
            partial_obs_objects=True,
            partial_obs_hallways=True,
            initial_battery_level=50.0,
        )

        assert robot.name == "test_robot"
        pose = robot.get_pose()
        assert pose.x == pytest.approx(1.0)
        assert pose.y == pytest.approx(2.0)
        assert pose.z == pytest.approx(0.0)
        assert pose.eul == pytest.approx([0.0, 0.0, np.pi / 2.0])
        assert robot.radius == pytest.approx(0.1)
        assert robot.height == pytest.approx(0.15)
        assert robot.color == pytest.approx((0.5, 0.5, 0.5))
        assert robot.partial_obs_objects
        assert robot.partial_obs_hallways
        assert robot.battery_level == 50.0

        robot.print_details()
        out, _ = capsys.readouterr()
        expected_details_str = (
            "Robot: test_robot\n"
            "\tPose: [x=1.00, y=2.00, z=0.00, qw=0.707, qx=0.000, qy=-0.000, qz=0.707]\n"
            "\tBattery: 50.00%\n"
            "\tPartial object observability enabled\n"
            "\tPartial hallway observability enabled\n"
        )
        assert out == expected_details_str

    def test_robot_bad_name(self) -> None:
        """Check that a robot with an invalid name raises an exception."""
        with pytest.raises(ValueError) as exc_info:
            Robot(name="world")
        assert str(exc_info.value) == "Robots cannot be named 'world'."

    def test_robot_path_planner(self, caplog: LogCaptureFixture) -> None:
        """Check that path planners can be used from a robot."""
        init_pose = Pose(x=1.0, y=0.5, yaw=0.0)
        goal_pose = Pose(x=2.5, y=3.0, yaw=np.pi / 2.0)

        path_planner = WorldGraphPlanner()
        robot = Robot(name="test_robot", path_planner=path_planner)
        self.test_world.add_robot(robot, pose=init_pose)
        robot.location = self.test_world.get_entity_by_name("kitchen")

        # Explicitly provide start pose
        path = robot.plan_path(start=init_pose, goal=goal_pose)
        assert isinstance(path, Path)
        assert path.poses[0] == init_pose
        assert path.poses[-1] == goal_pose

        # Assumes start pose is already the robot pose
        path = robot.plan_path(goal=goal_pose)
        assert isinstance(path, Path)
        assert path.poses[0] == init_pose
        assert path.poses[-1] == goal_pose

        # Provide no goal pose
        path = robot.plan_path()
        assert path is None
        assert "Did not specify a goal. Returning None." in caplog.text
        caplog.clear()

        # Provide no path planner
        robot.path_planner = None
        path = robot.plan_path()
        assert path is None
        assert "No path planner attached to robot." in caplog.text
        caplog.clear()

        # Try and reset the path planner with no planner set
        robot.reset_path_planner()
        assert "Robot has no path planner to reset." in caplog.text

        # Re-add the path planner and reset it. There should be no warnings.
        robot.path_planner = path_planner
        robot.reset_path_planner()

    def test_robot_path_executor(self) -> None:
        """Check that path executors can be used from a robot."""
        init_pose = Pose(x=1.0, y=0.5, yaw=0.0)
        goal_pose = Pose(x=2.5, y=3.0, yaw=np.pi / 2.0)

        robot = Robot(
            name="test_robot",
            path_planner=WorldGraphPlanner(),
            path_executor=ConstantVelocityExecutor(linear_velocity=5.0, dt=0.1),
        )
        self.test_world.add_robot(robot, pose=init_pose)
        robot.location = "kitchen"

        # Non-threaded option -- blocks
        robot.set_pose(init_pose)
        path = robot.plan_path(goal=goal_pose)
        result = robot.follow_path(path)

        assert result.status == ExecutionStatus.SUCCESS
        assert not robot.executing_nav
        assert robot.last_nav_result.is_success()
        pose = robot.get_pose()
        assert pose.x == pytest.approx(goal_pose.x)
        assert pose.y == pytest.approx(goal_pose.y)
        assert pose.q == pytest.approx(goal_pose.q)

        # Provide no path and no path executor.
        result = robot.follow_path(None)
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "No path to execute."

        robot.path_executor = None
        result = robot.follow_path(path)
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "No path executor. Cannot follow path."

    def test_robot_nav_validation(self, caplog: LogCaptureFixture) -> None:
        """Check that the robot can abort execution with runtime collision validation."""
        init_pose = Pose(x=1.0, y=0.75, yaw=0.0)
        goal_pose = Pose(x=2.5, y=3.0, yaw=np.pi / 2.0)

        robot = Robot(
            name="test_robot",
            path_planner=WorldGraphPlanner(),
            path_executor=ConstantVelocityExecutor(
                linear_velocity=1.0,  # Move slowly to give time to cancel.
                dt=0.1,
                validate_during_execution=True,
            ),
        )
        self.test_world.add_robot(robot, pose=init_pose)

        # Plan a path.
        robot.set_pose(init_pose)
        path = robot.plan_path(goal=goal_pose)

        # Schedule a thread that closes all hallways after a slight delay.
        def close_all_hallways() -> None:
            time.sleep(0.5)
            for hallway in self.test_world.hallways:
                self.test_world.close_location(hallway, ignore_robots=[robot])

        threading.Thread(target=close_all_hallways).start()

        # Follow the path and check that it fails.
        result = robot.follow_path(path)
        assert "Remaining path is in collision. Aborting execution." in caplog.text
        assert "Trajectory execution aborted." in caplog.text
        assert result.status == ExecutionStatus.EXECUTION_FAILURE

        # Now open the hallways and try again, which should succeed.
        for hallway in self.test_world.hallways:
            self.test_world.open_location(hallway)
        path = robot.plan_path(goal=goal_pose)
        result = robot.follow_path(path)
        assert result.status == ExecutionStatus.SUCCESS

    def test_robot_manipulation(self) -> None:
        """Check that the robot can manipulate objects."""
        # Spawn the robot near the kitchen table
        robot = Robot(
            name="test_robot",
            action_execution_options={
                "pick": ExecutionOptions(battery_usage=5.0),
                "place": ExecutionOptions(battery_usage=10.0),
            },
        )
        self.test_world.add_robot(robot, pose=Pose(x=1.0, y=0.5, yaw=0.0))
        robot.location = self.test_world.get_entity_by_name("table0_tabletop")

        # Try pick with a object query that cannot not be found.
        result = robot.pick_object("nonexistent")
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "Found no object nonexistent to pick."

        # Try pick with a object query that can be found, but is not in the robot's location.
        result = robot.pick_object("apple0")
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert (
            result.message
            == "apple0 is at my_desk_desktop and robot is at table0_tabletop. Cannot pick."
        )

        # Pick up the apple on the kitchen table (named "gala").
        # Trying on empty battery should fail.
        robot.battery_level = 0.0
        result = robot.pick_object("apple")
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "Out of battery. Cannot pick."

        robot.battery_level = 100.0
        result = robot.pick_object("apple")
        assert result.status == ExecutionStatus.SUCCESS
        assert robot.manipulated_object == self.test_world.get_entity_by_name("gala")
        assert robot.battery_level == pytest.approx(95.0)

        # Try pick up another object, which should fail since the robot is holding something.
        result = robot.pick_object("banana")
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "Robot is already holding gala."

        # Try place the object at a location that does not permit placing.
        robot.location = "bedroom"
        result = robot.place_object()
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert (
            result.message
            == "Room: bedroom is not an object spawn. Cannot place object."
        )

        # Try place the object at a valid location.
        # Trying on empty battery should fail.
        robot.location = self.test_world.get_entity_by_name("table0_tabletop")
        robot.battery_level = 0.0
        result = robot.place_object()
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "Out of battery. Cannot place."

        robot.battery_level = 100.0
        result = robot.place_object()
        assert result.status == ExecutionStatus.SUCCESS
        assert robot.manipulated_object is None
        assert robot.battery_level == pytest.approx(90.0)

        # Try place an object, which should fail since the robot is holding nothing.
        result = robot.place_object()
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "No manipulated object. Cannot place."

        # Pick an object again, and try place it with an explicit pose.
        robot.pick_object("apple")
        result = robot.place_object(pose=Pose(x=100.0, y=100.0))
        assert result.status == ExecutionStatus.PLANNING_FAILURE
        assert result.message == "Pose in collision or not in location table0_tabletop."

        # Unlock the table to allow opening and closing for this test.
        self.test_world.unlock_location(robot.location.parent)

        # Closing the location should make placing fail.
        self.test_world.close_location(robot.location.parent)
        result = robot.place_object()
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "table0 is not open. Cannot place object."

        # With a closed location, picking should fail too.
        self.test_world.open_location(robot.location.parent)
        robot.place_object()
        self.test_world.close_location(robot.location.parent)
        result = robot.pick_object("apple")
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "table0 is not open. Cannot pick object."

    def test_robot_pick_without_query(self) -> None:
        """Check that picking with no query picks an object at the robot's location."""
        robot = Robot(name="test_robot")
        self.test_world.add_robot(robot, pose=Pose(x=1.0, y=0.5, yaw=0.0))
        table = self.test_world.get_entity_by_name("table0_tabletop")
        robot.location = table
        objects_at_table = list(table.children)

        result = robot.pick_object(None)
        assert result.status == ExecutionStatus.SUCCESS
        assert robot.manipulated_object in objects_at_table

    def test_robot_close_location_while_moving(self) -> None:
        """Check that a robot cannot close a hallway while moving through it."""
        robot = Robot(name="test_robot")
        self.test_world.add_robot(robot, pose=Pose(x=1.0, y=0.5, yaw=0.0))
        hallway = self.test_world.hallways[0]
        robot.location = hallway

        robot.executing_nav = True
        result = robot.close_location()
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "Robot is moving. Cannot close."
        assert hallway.is_open

    def test_robot_object_detection(self) -> None:
        """Check that the robot can detect objects."""
        # Spawn the robot near the kitchen table
        robot = Robot(
            pose=Pose(x=1.0, y=0.5, yaw=0.0),
            action_execution_options={"detect": ExecutionOptions(battery_usage=1.0)},
        )
        robot.world = self.test_world

        # Detecting objects this way will fail because the robot is not at an object spawn.
        result = robot.detect_objects()
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert (
            result.message == "Robot is not at an object spawn. Cannot detect objects."
        )

        # Moving the robot to a valid location should work.
        robot.location = self.test_world.get_entity_by_name("table0_tabletop")
        result = robot.detect_objects()
        assert result.status == ExecutionStatus.SUCCESS
        assert len(robot.last_detected_objects) == 2
        assert robot.battery_level == pytest.approx(99.0)

        # Trying on empty battery should fail.
        robot.battery_level = 0.0
        result = robot.detect_objects()
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "Out of battery. Cannot detect objects."
        robot.battery_level = 100.0

        # Filtering by category should also affect results.
        result = robot.detect_objects("apple")
        assert result.status == ExecutionStatus.SUCCESS
        len(robot.last_detected_objects) == 1
        assert robot.battery_level == pytest.approx(99.0)

        result = robot.detect_objects("water")
        assert result.status == ExecutionStatus.EXECUTION_FAILURE
        assert (
            result.message == "Failed to detect any objects matching the query 'water'."
        )
        assert len(robot.last_detected_objects) == 0

        # Unlock the table to allow opening and closing for this test.
        self.test_world.unlock_location(robot.location.parent)

        # Closing the location should make detection fail.
        self.test_world.close_location(robot.location.parent)
        result = robot.detect_objects()
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "table0 is not open. Cannot detect objects."

    def test_robot_open_close_hallway(self) -> None:
        """Check that the robot can open or close hallways."""
        robot = Robot(
            name="test_robot",
            action_execution_options={
                "open": ExecutionOptions(battery_usage=20.0),
                "close": ExecutionOptions(battery_usage=25.0),
            },
        )
        self.test_world.add_robot(robot, pose=Pose(x=1.0, y=0.5, yaw=0.0))

        # Now set the location to a non-openable location, and get a different warning.
        robot.location = self.test_world.get_room_by_name("kitchen")
        result = robot.open_location()
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "Robot is not at an openable location."

        result = robot.close_location()
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "Robot is not at a closeable location."

        # Set the location to an openable location.
        hallway = self.test_world.get_hallways_from_rooms("kitchen", "bedroom")[0]
        robot.location = hallway

        # Trying to close on empty battery should fail.
        robot.battery_level = 0.0
        result = robot.close_location()
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "Out of battery. Cannot close location."

        # Trying to close with battery should succeed.
        robot.battery_level = 100.0
        assert robot.close_location().is_success()
        assert robot.battery_level == pytest.approx(75.0)

        # Trying to open empty battery should fail.
        robot.battery_level = 0.0
        result = robot.open_location()
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "Out of battery. Cannot open location."

        # Trying to open with battery should succeed.
        robot.battery_level = 100.0
        assert robot.open_location().is_success()
        assert robot.battery_level == pytest.approx(80.0)

        # Set a manipulated object, which will stop open/close from succeeding.
        robot.manipulated_object = self.test_world.get_object_by_name("banana0")
        result = robot.open_location()
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "Robot is holding an object. Cannot open."

        result = robot.close_location()
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "Robot is holding an object. Cannot close."

        # Add a new robot to the world inside the hallway.
        # Now, closing should fail because of this obstructing robot.
        robot.manipulated_object = None
        new_robot = Robot(name="blocker")
        self.test_world.add_robot(new_robot, pose=Pose(x=2.5, y=0.5, yaw=0.0))
        result = robot.close_location()
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert (
            result.message
            == "Robot blocker is in Hallway: hall_bedroom_kitchen. Cannot close."
        )

    def test_execute_action(self) -> None:
        """Tests execution of a single action."""
        init_pose = Pose(x=1.0, y=0.5, yaw=0.0)
        robot = Robot(
            name="test_robot",
            path_planner=WorldGraphPlanner(),
            path_executor=ConstantVelocityExecutor(linear_velocity=5.0, dt=0.1),
            action_execution_options={"navigate": ExecutionOptions(battery_usage=1.0)},
        )
        self.test_world.add_robot(robot, pose=init_pose, loc="kitchen")

        # Navigate to a location and check that the battery level decreased.
        action = TaskAction(
            "navigate",
            source_location="kitchen",
            target_location="my_desk",
        )
        result = robot.execute_action(action)
        assert result.is_success()
        assert robot.battery_level < 100.0

        # Modify the action execution options to deplete the battery extremely quickly.
        robot.action_execution_options["navigate"].battery_usage = 100.0
        action = TaskAction(
            "navigate",
            source_location="my_desk",
            target_location="bathroom",
        )
        result = robot.execute_action(action)
        assert result.status == ExecutionStatus.EXECUTION_FAILURE
        assert result.message == "Battery depleted while navigating."
        assert robot.battery_level == 0.0

    def test_execute_invalid_action(self) -> None:
        """Tests execution of an action that is not recognized as a valid type."""
        init_pose = Pose(x=1.0, y=0.5, yaw=0.0)
        robot = Robot(name="test_robot")
        self.test_world.add_robot(robot, pose=init_pose)
        action = TaskAction("bad_action")

        result = robot.execute_action(action)
        assert result.status == ExecutionStatus.INVALID_ACTION
        assert result.message == "Invalid action type: bad_action."

    def test_execute_action_simulated_options(self) -> None:
        """Test execution of an action that has simulated options."""
        init_pose = Pose(x=1.0, y=0.5, yaw=0.0)
        action_execution_options = {
            "navigate": ExecutionOptions(
                delay=0.1,
                success_probability=0.5,
                rng_seed=1234,
                battery_usage=1.0,
            ),
        }
        robot = Robot(
            name="test_robot",
            path_planner=WorldGraphPlanner(),
            path_executor=ConstantVelocityExecutor(linear_velocity=5.0, dt=0.1),
            action_execution_options=action_execution_options,
            initial_battery_level=80.0,
        )
        self.test_world.add_robot(robot, pose=init_pose, loc="kitchen")
        my_desk = self.test_world.get_location_by_name("my_desk")
        my_desk.is_charger = True  # Make into a charger to test charging capabilities.
        action = TaskAction(
            "navigate",
            source_location="kitchen",
            target_location="my_desk",
        )

        # The action should fail the first time but succeed the second time.
        result = robot.execute_action(action)
        assert result.status == ExecutionStatus.EXECUTION_FAILURE
        assert result.message == "Simulated navigation failure."
        assert robot.battery_level == pytest.approx(80.0)

        assert robot.execute_action(action).is_success()
        assert robot.battery_level == pytest.approx(100.0)  # Charged!

        # Navigating on empty battery should fail.
        robot.battery_level = 0.0
        result = robot.execute_action(action)
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "Out of battery. Cannot navigate."

    def test_execute_action_cancel(self, caplog: LogCaptureFixture) -> None:
        """Tests that actions can be canceled during execution."""
        init_pose = Pose(x=1.0, y=0.5, yaw=0.0)
        robot = Robot(
            name="test_robot",
            path_planner=WorldGraphPlanner(),
            path_executor=ConstantVelocityExecutor(linear_velocity=3.0, dt=0.1),
        )
        self.test_world.add_robot(robot, pose=init_pose, loc="kitchen")
        action = TaskAction(
            "navigate",
            source_location="kitchen",
            target_location="my_desk",
        )

        # Start a thread that cancels the actions mid execution.
        cancel_thread = threading.Timer(1.0, robot.cancel_actions)
        cancel_thread.start()

        # Run action and check that it failed due to being canceled.
        result = robot.execute_action(action)
        assert result.status == ExecutionStatus.CANCELED

        # We want to make sure the cancellation thread is finished
        # (cancel_actions has returned).
        # Consequently, we must give the thread some time to detect the
        # correct lifetime status
        time.sleep(0.1)
        assert not cancel_thread.is_alive()

        # Retry the action, which should now succeed.
        assert robot.execute_action(action).is_success()

        # Try to cancel actions again, which should warn.
        robot.cancel_actions()
        assert "There is no running action or plan to cancel." in caplog.text

    def test_execute_plan(self) -> None:
        """Tests execution of a plan consisting of multiple actions."""
        init_pose = Pose(x=1.0, y=0.5, yaw=0.0)
        robot = Robot(
            name="test_robot",
            path_planner=WorldGraphPlanner(),
            path_executor=ConstantVelocityExecutor(linear_velocity=5.0, dt=0.1),
        )
        self.test_world.add_robot(robot, pose=init_pose, loc="kitchen")

        result, num_completed = robot.execute_plan(self.create_test_plan())

        assert result.is_success()
        assert num_completed == 7

    def test_execute_blank_plan(self) -> None:
        """Tests a trivial case of executing a plan that is None."""
        init_pose = Pose(x=1.0, y=0.5, yaw=0.0)
        robot = Robot(name="test_robot")
        self.test_world.add_robot(robot, pose=init_pose)

        result, num_completed = robot.execute_plan(None)
        assert result.status == ExecutionStatus.INVALID_ACTION
        assert num_completed == 0
        assert result.message == "Plan is None. Returning."

    def test_execute_plan_cancel(self) -> None:
        """Tests that task plans can be canceled during execution."""
        init_pose = Pose(x=1.0, y=0.5, yaw=0.0)
        robot = Robot(
            name="test_robot",
            path_planner=WorldGraphPlanner(),
            path_executor=ConstantVelocityExecutor(linear_velocity=5.0, dt=0.1),
        )
        self.test_world.add_robot(robot, pose=init_pose, loc="kitchen")

        # Start a thread that cancels the plan mid execution.
        threading.Timer(3.0, robot.cancel_actions).start()

        # Run plan and check that it failed due to being canceled.
        plan = self.create_test_plan()
        result, num_completed = robot.execute_plan(plan)
        assert result.status == ExecutionStatus.CANCELED
        assert result.message == "Canceled plan execution."
        assert num_completed < plan.size()

        # Resume the plan from where it left off, which should now succeed.
        remaining_plan = TaskPlan(actions=plan.actions[num_completed:])
        result, remaining_num_completed = robot.execute_plan(remaining_plan)
        assert result.is_success()
        assert num_completed + remaining_num_completed == plan.size()

    def test_at_object_spawn(self) -> None:
        """Tests check for robot being at an object spawn."""
        robot = Robot(name="test_robot")
        self.test_world.add_robot(robot)
        assert not robot.at_object_spawn()

        robot.location = self.test_world.get_entity_by_name("kitchen")
        assert not robot.at_object_spawn()

        robot.location = self.test_world.get_entity_by_name("table0_tabletop")
        assert robot.at_object_spawn()

    def test_partial_obs_objects(self) -> None:
        """Tests partial object observability capabilities."""
        robot = Robot(partial_obs_objects=True)

        # If no world is assigned, there should be no known objects
        assert len(robot.get_known_objects()) == 0

        # Even after assigning a world, nothing is yet detected
        robot.world = self.test_world
        assert len(robot.get_known_objects()) == 0

        # If the robot is at a location, and we run the detect action,
        # there should now be detected objects.
        robot.location = self.test_world.get_entity_by_name("table0_tabletop")
        robot.detect_objects()
        assert len(robot.get_known_objects()) == 2


def test_path_executor_invalid_args() -> None:
    """The path executor rejects non-positive time steps and velocities."""
    for kwargs, name in (
        ({"dt": 0.0}, "dt"),
        ({"linear_velocity": 0.0}, "linear_velocity"),
        ({"max_angular_velocity": -1.0}, "max_angular_velocity"),
    ):
        with pytest.raises(ValueError) as exc_info:
            ConstantVelocityExecutor(**kwargs)  # type: ignore[arg-type]
        assert str(exc_info.value) == f"{name} must be a positive value."


def test_robot_follow_path_zero_realtime_factor() -> None:
    """A zero realtime factor runs as quickly as possible instead of dividing by zero."""
    world = World()
    world.add_room(name="room", footprint=[(-2, -2), (2, -2), (2, 2), (-2, 2)])
    robot = Robot(name="robot", path_executor=ConstantVelocityExecutor())
    world.add_robot(robot, pose=Pose())

    path = Path(poses=[Pose(), Pose(x=1.0)])
    assert robot.follow_path(path, realtime_factor=0.0).is_success()
    assert robot.get_pose().x == pytest.approx(1.0)


def test_robot_rejects_concurrent_actions() -> None:
    """A robot running an action or plan rejects another one from a different thread."""
    world = WorldYamlLoader().from_file(get_data_folder() / "test_world.yaml")
    robot = world.robots[0]
    plan = TaskPlan(actions=[TaskAction("navigate", target_location="bedroom")])
    results = []

    thread = threading.Thread(target=lambda: results.append(robot.execute_plan(plan)))
    thread.start()
    while not robot.executing_nav:
        time.sleep(0.01)

    for result in (
        robot.navigate(goal="bathroom"),
        robot.execute_action(TaskAction("navigate", target_location="bathroom")),
        robot.execute_plan(plan)[0],
    ):
        assert result.status == ExecutionStatus.PRECONDITION_FAILURE
        assert result.message == "Robot is busy. Cannot start another action or plan."
    assert robot.is_busy()

    # Planning a path is still allowed while the robot is busy.
    assert robot.plan_path(goal="bathroom") is not None

    thread.join()
    assert results[0][0].is_success()
    assert not robot.is_busy()

    # Once the plan is done, the robot accepts actions again.
    assert robot.navigate(goal="kitchen", realtime_factor=10.0).is_success()
