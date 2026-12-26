#!/usr/bin/env python3

"""Unit tests for A* planner"""

from pyrobosim.navigation.a_star import AStarPlanner
from pyrobosim.core.world import World
from pyrobosim.utils.pose import Pose


def test_astar(test_world: World) -> None:
    """Test A* planner with and without path compression"""

    start = Pose(x=-1.6, y=2.8)
    goal = Pose(x=2.5, y=3.0)

    robot = test_world.robots[0]
    planner_config = {
        "grid_resolution": 0.05,
        "grid_inflation_radius": 1.5 * robot.radius,
        "diagonal_motion": True,
        "heuristic": "euclidean",
        "compress_path": False,
    }
    astar_planner = AStarPlanner(**planner_config)
    robot.set_path_planner(astar_planner)
    full_path = astar_planner.plan(start, goal).poses

    assert len(full_path) >= 2
    assert full_path[0] == start
    assert full_path[-1] == goal

    # Plan for same start and goal with path compression enabled
    planner_config = {
        "grid_resolution": 0.05,
        "grid_inflation_radius": 1.5 * robot.radius,
        "diagonal_motion": True,
        "heuristic": "euclidean",
        "compress_path": True,
    }
    astar_planner = AStarPlanner(**planner_config)

    robot.set_path_planner(astar_planner)
    astar_planner.reset()
    compressed_path = astar_planner.plan(start, goal).poses

    assert len(compressed_path) >= 2
    assert len(compressed_path) <= len(full_path)
    assert compressed_path[0] == start
    assert compressed_path[-1] == goal


def test_astar_no_path(test_world: World) -> None:
    """Test that A* returns an empty path if the goal is unreachable"""

    start = Pose(x=-1.6, y=2.8)
    goal = Pose(x=20.0, y=20.0)  # Outside the world bounds

    robot = test_world.robots[0]
    for compress_path in (False, True):
        astar_planner = AStarPlanner(
            grid_resolution=0.05,
            grid_inflation_radius=1.5 * robot.radius,
            compress_path=compress_path,
        )
        robot.set_path_planner(astar_planner)
        path = astar_planner.plan(start, goal)

        assert path.num_poses == 0
        assert astar_planner.get_latest_path() == path


def test_astar_start_and_goal_in_same_cell(test_world: World) -> None:
    """Test that A* returns the start and goal if they are in the same grid cell"""

    start = Pose(x=-1.6, y=2.8)
    goal = Pose(x=-1.6, y=2.8, yaw=1.0)

    robot = test_world.robots[0]
    for compress_path in (False, True):
        astar_planner = AStarPlanner(
            grid_resolution=0.05,
            grid_inflation_radius=1.5 * robot.radius,
            compress_path=compress_path,
        )
        robot.set_path_planner(astar_planner)

        assert astar_planner.plan(start, goal).poses == [start, goal]


def test_astar_compress_path_from_occupied_cell(test_world: World) -> None:
    """Test path compression if the start is within the grid inflation radius"""

    start = Pose(x=-1.5, y=1.1)
    goal = Pose(x=2.5, y=3.0)

    robot = test_world.robots[0]
    paths = []
    for compress_path in (False, True):
        astar_planner = AStarPlanner(
            grid_resolution=0.05,
            grid_inflation_radius=1.5 * robot.radius,
            compress_path=compress_path,
        )
        robot.set_path_planner(astar_planner)
        assert astar_planner.grid.is_occupied(
            astar_planner.grid.world_to_grid((start.x, start.y))
        )
        paths.append(astar_planner.plan(start, goal).poses)

    full_path, compressed_path = paths
    assert 2 < len(compressed_path) < len(full_path)
    assert compressed_path[0] == start
    assert compressed_path[-1] == goal
