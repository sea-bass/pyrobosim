#!/usr/bin/env python3

"""
Tests for task planning with the Unified Planning library.
"""

from importlib.util import find_spec

import numpy as np
import pytest

if find_spec("unified_planning") is None or find_spec("up_fast_downward") is None:
    pytest.skip(
        allow_module_level=True,
        reason="Unified Planning or its Fast Downward engine is not available",
    )

from pyrobosim.core import Robot, World, WorldYamlLoader
from pyrobosim.navigation.execution import ConstantVelocityExecutor
from pyrobosim.navigation.world_graph import WorldGraphPlanner
from pyrobosim.planning.actions import TaskPlan
from pyrobosim.planning.unified_planning import (
    UnifiedPlanningPlanner,
    world_to_up_problem,
)
from pyrobosim.utils.general import get_data_folder
from pyrobosim.utils.pose import Pose


def create_test_world(partial_obs_objects: bool = False) -> World:
    np.random.seed(1234)  # Fix seed for reproducible object poses and placements
    world = WorldYamlLoader().from_file(get_data_folder() / "test_world.yaml")
    world.remove_robot("robot")
    robot = Robot(
        name="robot",
        path_planner=WorldGraphPlanner(),
        path_executor=ConstantVelocityExecutor(linear_velocity=5.0, dt=0.1),
        partial_obs_objects=partial_obs_objects,
    )
    world.add_robot(robot, loc="kitchen", pose=Pose(x=1.0, y=0.5))
    return world


def plan_and_execute(
    world: World, goal_literals: list[tuple[str, ...]]
) -> TaskPlan | None:
    robot = world.robots[0]
    plan = UnifiedPlanningPlanner(world, planner_name="fast-downward").plan(
        robot, goal_literals
    )
    if plan is not None:
        result, num_completed = robot.execute_plan(plan, realtime_factor=-1.0)
        assert result.is_success()
        assert num_completed == len(plan.actions)
    return plan


def test_plan_navigate_pick_place() -> None:
    """Plans and executes moving objects to named locations."""
    world = create_test_world()

    plan = plan_and_execute(
        world,
        [
            ("At", "robot", "bedroom"),
            ("At", "apple0", "table0_tabletop"),
            ("At", "banana0", "counter0_left"),
        ],
    )

    assert plan is not None
    assert plan.robot == "robot"
    assert {action.type for action in plan.actions} == {"navigate", "pick", "place"}
    assert world.get_object_by_name("apple0").parent.name == "table0_tabletop"
    assert world.get_object_by_name("banana0").parent.name == "counter0_left"
    robot = world.robots[0]
    assert robot.location.name == "bedroom" or robot.location.parent.parent.name == (
        "bedroom"
    )


def test_plan_with_categories_and_derived_predicates() -> None:
    """Plans for Has, HasNone, and HasAll goals given with categories and rooms."""
    world = create_test_world()

    plan = plan_and_execute(
        world,
        [
            ("Has", "desk", "banana"),
            ("HasNone", "bathroom", "water"),
            ("HasAll", "kitchen", "water"),
            ("HandEmpty", "robot"),
        ],
    )

    assert plan is not None
    waters = [obj for obj in world.objects if obj.category == "water"]
    assert len(waters) == 2
    assert all(obj.parent.parent.parent.name == "kitchen" for obj in waters)
    assert any(
        obj.category == "banana" and obj.parent.parent.category == "desk"
        for obj in world.objects
    )


def test_plan_opens_closed_locations() -> None:
    """Opens a closed location before picking an object from it."""
    world = create_test_world()

    plan = plan_and_execute(world, [("Holding", "robot", "fuji")])

    assert plan is not None
    assert [action.type for action in plan.actions] == ["navigate", "open", "pick"]
    assert plan.actions[1].target_location == "trash_top"
    assert world.robots[0].manipulated_object.name == "fuji"


def test_plan_closes_locations() -> None:
    """Plans to close an open location."""
    world = create_test_world()

    plan = plan_and_execute(world, [("IsClosed", "my_desk")])

    assert plan is not None
    assert [action.type for action in plan.actions] == ["navigate", "close"]
    assert not world.get_location_by_name("my_desk").is_open


def test_plan_detects_objects_with_partial_observability() -> None:
    """Detects objects before manipulating them when the robot has partial observability."""
    world = create_test_world(partial_obs_objects=True)
    robot = world.robots[0]
    robot.known_objects = set(world.objects)

    plan = plan_and_execute(world, [("At", "soda", "table0_tabletop")])

    assert plan is not None
    action_types = [action.type for action in plan.actions]
    assert action_types.count("detect") == 2
    assert action_types.index("detect") < action_types.index("pick")
    assert world.get_object_by_name("soda").parent.name == "table0_tabletop"


def test_plan_fails_for_locked_locations() -> None:
    """Returns no plan when the goal needs a closed location that is locked."""
    world = create_test_world()
    world.lock_location("trash")
    planner = UnifiedPlanningPlanner(world, planner_name="fast-downward")

    plan = planner.plan(world.robots[0], [("Holding", "robot", "fuji")])

    assert plan is None
    assert planner.latest_plan is None
    assert planner.latest_problem is not None


def test_plan_continues_while_holding_an_object() -> None:
    """Plans from a state where the robot already holds an object."""
    world = create_test_world()
    robot = world.robots[0]
    assert robot.navigate(goal="table0_tabletop").is_success()
    assert robot.pick_object("gala").is_success()

    plan = plan_and_execute(world, [("Has", "my_desk", "gala"), ("HandEmpty", "robot")])

    assert plan is not None
    assert [action.type for action in plan.actions] == ["navigate", "place"]


def test_problem_contents() -> None:
    """Builds a problem with the world entities and goals as Unified Planning objects."""
    world = create_test_world()

    up_problem = world_to_up_problem(
        world, world.robots[0], [("Has", "counter", "apple")]
    )

    problem = up_problem.problem
    assert {action.name for action in problem.actions} == {
        "navigate",
        "pick",
        "place",
        "detect",
        "open",
        "close",
    }
    assert len(problem.goals) == 1
    for entity in [*world.rooms, *world.hallways, *world.locations, *world.objects]:
        assert up_problem.entities[entity.name] is entity
    assert up_problem.entities["trash_top"] is world.get_entity_by_name("trash_top")


@pytest.mark.parametrize(
    "goal_literal",
    [
        ("At", "robot", "nowhere"),
        ("Has", "kitchen", "unicorn"),
        ("Fly", "robot"),
        ("IsOpen", "kitchen"),
    ],
)
def test_invalid_goal_literals(goal_literal: tuple[str, ...]) -> None:
    """Rejects goal literals that cannot be interpreted in the world."""
    world = create_test_world()

    with pytest.raises(ValueError):
        world_to_up_problem(world, world.robots[0], [goal_literal])


def test_plan_with_default_engine_and_verbose_output(
    caplog: pytest.LogCaptureFixture,
) -> None:
    """Lets Unified Planning select the engine and logs the problem and plan."""
    world = create_test_world()
    planner = UnifiedPlanningPlanner(world)

    plan = planner.plan(world.robots[0], [("Has", "robot", "gala")], verbose=True)

    assert plan is not None
    assert [action.type for action in plan.actions] == ["navigate", "pick"]
    assert "finished with status SOLVED" in caplog.text
