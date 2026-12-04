"""Task planning using the Unified Planning library."""

from typing import Any

from unified_planning.engines import PlanGenerationResultStatus
from unified_planning.shortcuts import OneshotPlanner

from .utils import (
    GoalLiteral,
    UnifiedPlanningProblem,
    up_plan_to_task_plan,
    world_to_up_problem,
)
from ..actions import TaskPlan
from ...core.robot import Robot
from ...core.world import World


class UnifiedPlanningPlanner:
    """Symbolic task planner using the Unified Planning library."""

    def __init__(self, world: World, planner_name: str | None = None) -> None:
        """
        Creates a new Unified Planning based planner.

        :param world: World object to use for planning.
        :param planner_name: Name of the Unified Planning engine to use, for example
            ``"fast-downward"``. If None, Unified Planning selects an installed
            engine that supports the problem.
        """
        self.world = world
        self.planner_name = planner_name

        # Bookkeeping variables
        self.latest_problem: UnifiedPlanningProblem | None = None
        self.latest_plan: TaskPlan | None = None

    def plan(
        self,
        robot: Robot,
        goal_literals: list[GoalLiteral],
        verbose: bool = False,
        **planner_config: Any,
    ) -> TaskPlan | None:
        r"""
        Searches for a set of actions that completes a goal specification
        given the current state of the world.

        :param robot: Robot to use for planning.
        :param goal_literals: List of literals describing a goal specification,
            using the same predicates as the PDDLStream planning domains,
            for example ``[("Has", "desk", "banana")]``.
        :param verbose: If True, prints additional information. Defaults to False.
        :param \*\*planner_config: Additional keyword arguments to pass to the
            Unified Planning engine, for example a ``timeout`` in seconds.
        :return: A task plan object ready to use with PyRoboSim, or None if no plan was found.
        """
        self.latest_problem = world_to_up_problem(self.world, robot, goal_literals)
        problem = self.latest_problem.problem

        if self.planner_name is None:
            planner = OneshotPlanner(problem_kind=problem.kind)
        else:
            planner = OneshotPlanner(name=self.planner_name)
        with planner:
            result = planner.solve(problem, **planner_config)

        if result.status in (
            PlanGenerationResultStatus.SOLVED_SATISFICING,
            PlanGenerationResultStatus.SOLVED_OPTIMALLY,
        ):
            self.latest_plan = up_plan_to_task_plan(
                result.plan, self.latest_problem.entities, robot.name
            )
        else:
            self.latest_plan = None

        if verbose:
            robot.logger.info(
                f"\nPlanning problem:\n{problem}\n"
                f"Planner {result.engine_name} finished with status {result.status.name}.\n"
                f"{self.latest_plan}"
            )
        return self.latest_plan
