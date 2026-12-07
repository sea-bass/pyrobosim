#!/usr/bin/env python3

"""
Test script showing how to perform symbolic task planning with Unified Planning.
"""

import argparse
import threading
import time

from pyrobosim.core import World, WorldYamlLoader
from pyrobosim.planning.unified_planning import UnifiedPlanningPlanner
from pyrobosim.utils.general import get_data_folder
from pyrobosim.web import start_ui


def parse_args() -> argparse.Namespace:
    """Parse command-line arguments"""
    parser = argparse.ArgumentParser(description="Unified Planning task planning demo.")
    parser.add_argument(
        "--example",
        default="simple",
        help="Example name (simple, derived, open_close_detect)",
    )
    parser.add_argument(
        "--planner",
        default=None,
        help="Name of the Unified Planning engine, for example fast-downward. "
        "If not set, uses any installed engine that can solve the problem.",
    )
    parser.add_argument("--verbose", action="store_true", help="Print planning output")
    return parser.parse_args()


def load_world() -> World:
    """Load a test world."""
    world_file = get_data_folder() / "pddlstream_simple_world.yaml"
    return WorldYamlLoader().from_file(world_file)


def start_planner(world: World, args: argparse.Namespace) -> None:
    """Test the Unified Planning planner under various scenarios."""
    planner = UnifiedPlanningPlanner(world, planner_name=args.planner)

    # Give the web UI time to start up and finish logging,
    # so its messages do not interfere with the prompt below.
    time.sleep(2.0)

    if args.example == "simple":
        goal_literals = [
            ("At", "robot", "bedroom"),
            ("At", "apple0", "table0_tabletop"),
            ("At", "banana0", "counter0_left"),
            ("Holding", "robot", "water0"),
        ]
    elif args.example in ["derived", "open_close_detect"]:
        goal_literals = [
            ("Has", "desk0_desktop", "banana0"),
            ("Has", "counter", "apple1"),
            ("HasNone", "bathroom", "banana"),
            ("HasAll", "table", "water"),
        ]
        # If using the open/close/detect example, close the desk location.
        if args.example == "open_close_detect":
            world.close_location(world.get_location_by_name("desk0"))
    else:
        print(f"Invalid example: {args.example}")
        return

    input("Press Enter to start planning.")
    robot = world.robots[0]
    plan = planner.plan(robot, goal_literals, verbose=args.verbose)
    print(plan)
    robot.execute_plan(plan)


if __name__ == "__main__":
    args = parse_args()
    world = load_world()

    # Start task planner in separate thread.
    planner_thread = threading.Thread(target=start_planner, args=(world, args))
    planner_thread.start()

    # Start the web UI in the main thread.
    start_ui(world)
