"""
Utilities to connect world models with the Unified Planning library.
"""

from dataclasses import dataclass, field
from typing import Any

from unified_planning.model import Fluent, InstantaneousAction, Object, Problem
from unified_planning.plans import SequentialPlan
from unified_planning.shortcuts import (
    And,
    BoolType,
    Equals,
    Not,
    Or,
    UserType,
)

from ..actions import TaskAction, TaskPlan
from ...core.hallway import Hallway
from ...core.locations import Location, ObjectSpawn
from ...core.objects import Object as WorldObject
from ...core.robot import Robot
from ...core.room import Room
from ...core.types import Entity
from ...core.world import World

GoalLiteral = tuple[str | Entity, ...]


@dataclass
class UnifiedPlanningProblem:
    """
    A Unified Planning problem built from a world, along with the mapping from
    the problem's objects back to the world's entities.
    """

    problem: Problem
    """The Unified Planning problem."""

    entities: dict[str, Entity] = field(default_factory=dict)
    """World entities, indexed by the name of their Unified Planning object."""


class _ProblemBuilder:
    """Builds a Unified Planning problem from a world and a robot."""

    def __init__(self, world: World, robot: Robot) -> None:
        self.world = world
        self.robot = robot
        self.problem = Problem(f"pyrobosim_{robot.name}")
        self.entities: dict[str, Entity] = {}
        self.up_objects: dict[Entity, Object] = {}

        robot_type = UserType("Robot")
        place_type = UserType("Place")
        object_type = UserType("Object")
        self.robot_obj = self._add_object(robot, robot_type)

        def fluent(name: str, **params: Any) -> Fluent:
            new_fluent = Fluent(name, BoolType(), **params)
            self.problem.add_fluent(new_fluent, default_initial_value=False)
            return new_fluent

        # Static relations
        self.navigable = fluent("navigable", p=place_type)
        self.is_spawn = fluent("is_spawn", p=place_type)
        self.in_container = fluent("in_container", p=place_type, c=place_type)
        self.unlocked = fluent("unlocked", c=place_type)
        # State of the robot, objects, and locations
        self.robot_at = fluent("robot_at", r=robot_type, p=place_type)
        self.obj_at = fluent("obj_at", o=object_type, p=place_type)
        self.holding = fluent("holding", r=robot_type, o=object_type)
        self.hand_empty = fluent("hand_empty", r=robot_type)
        self.can_move = fluent("can_move", r=robot_type)
        self.is_open = fluent("is_open", c=place_type)
        self.is_closed = fluent("is_closed", c=place_type)
        self.observed = fluent("observed", p=place_type)
        self.unobserved = fluent("unobserved", p=place_type)

        self._add_places(place_type)
        self._add_objects(object_type)
        self._add_robot_state()
        self._add_actions(robot_type, place_type, object_type)

    def _add_object(self, entity: Entity, up_type: Any) -> Object:
        up_object = Object(entity.name, up_type)
        self.problem.add_object(up_object)
        self.entities[up_object.name] = entity
        self.up_objects[entity] = up_object
        return up_object

    def _add_places(self, place_type: Any) -> None:
        """Adds rooms, hallways, object spawns, and the locations containing the spawns."""
        observe_all = not self.robot.partial_obs_objects
        set_init = self.problem.set_initial_value

        for room in self.world.rooms:
            set_init(self.navigable(self._add_object(room, place_type)), True)

        for hallway in self.world.hallways:
            place = self._add_object(hallway, place_type)
            set_init(self.navigable(place), True)
            set_init(self.in_container(place, place), True)
            self._set_container_state(place, hallway.is_open, hallway.is_locked)

        for location in self.world.locations:
            container = self._add_object(location, place_type)
            self._set_container_state(container, location.is_open, location.is_locked)
            for spawn in location.children:
                place = self._add_object(spawn, place_type)
                set_init(self.navigable(place), True)
                set_init(self.is_spawn(place), True)
                set_init(self.in_container(place, container), True)
                if observe_all:
                    set_init(self.observed(place), True)
                else:
                    set_init(self.unobserved(place), True)

    def _set_container_state(
        self, container: Object, is_open: bool, is_locked: bool
    ) -> None:
        self.problem.set_initial_value(self.is_open(container), is_open)
        self.problem.set_initial_value(self.is_closed(container), not is_open)
        self.problem.set_initial_value(self.unlocked(container), not is_locked)

    def _add_objects(self, object_type: Any) -> None:
        """Adds the objects known by the robot and their locations."""
        for obj in self.robot.get_known_objects():
            up_object = self._add_object(obj, object_type)
            if self.robot.manipulated_object == obj:
                self.problem.set_initial_value(
                    self.holding(self.robot_obj, up_object), True
                )
            elif obj.parent in self.up_objects:
                self.problem.set_initial_value(
                    self.obj_at(up_object, self.up_objects[obj.parent]), True
                )

    def _add_robot_state(self) -> None:
        location = self.robot.location
        if location is None:
            location = self.world.get_location_from_pose(self.robot.get_pose())
        if isinstance(location, Location) and location.children:
            location = location.children[0]
        if location not in self.up_objects or isinstance(location, Location):
            raise ValueError(f"Robot {self.robot.name} is not at a known location.")

        set_init = self.problem.set_initial_value
        set_init(self.robot_at(self.robot_obj, self.up_objects[location]), True)
        set_init(self.can_move(self.robot_obj), True)
        set_init(self.hand_empty(self.robot_obj), self.robot.manipulated_object is None)

    def _add_actions(self, robot_type: Any, place_type: Any, object_type: Any) -> None:
        navigate = InstantaneousAction(
            "navigate", r=robot_type, source=place_type, target=place_type
        )
        r, source, target = navigate.parameters
        navigate.add_precondition(self.can_move(r))
        navigate.add_precondition(self.robot_at(r, source))
        navigate.add_precondition(self.navigable(target))
        navigate.add_precondition(Not(Equals(source, target)))
        navigate.add_effect(self.robot_at(r, target), True)
        navigate.add_effect(self.robot_at(r, source), False)
        navigate.add_effect(self.can_move(r), False)

        pick = InstantaneousAction(
            "pick", r=robot_type, o=object_type, p=place_type, c=place_type
        )
        r, o, p, c = pick.parameters
        self._add_spawn_preconditions(pick, r, p, c)
        pick.add_precondition(self.observed(p))
        pick.add_precondition(self.hand_empty(r))
        pick.add_precondition(self.obj_at(o, p))
        pick.add_effect(self.holding(r, o), True)
        pick.add_effect(self.hand_empty(r), False)
        pick.add_effect(self.obj_at(o, p), False)
        pick.add_effect(self.can_move(r), True)

        place = InstantaneousAction(
            "place", r=robot_type, o=object_type, p=place_type, c=place_type
        )
        r, o, p, c = place.parameters
        self._add_spawn_preconditions(place, r, p, c)
        place.add_precondition(self.observed(p))
        place.add_precondition(self.holding(r, o))
        place.add_effect(self.obj_at(o, p), True)
        place.add_effect(self.hand_empty(r), True)
        place.add_effect(self.holding(r, o), False)
        place.add_effect(self.can_move(r), True)

        detect = InstantaneousAction("detect", r=robot_type, p=place_type, c=place_type)
        r, p, c = detect.parameters
        self._add_spawn_preconditions(detect, r, p, c)
        detect.add_precondition(self.unobserved(p))
        detect.add_effect(self.observed(p), True)
        detect.add_effect(self.unobserved(p), False)
        detect.add_effect(self.can_move(r), True)

        actions = [navigate, pick, place, detect]
        for name, was_open in (("open", False), ("close", True)):
            action = InstantaneousAction(name, r=robot_type, p=place_type, c=place_type)
            r, p, c = action.parameters
            action.add_precondition(self.robot_at(r, p))
            action.add_precondition(self.in_container(p, c))
            action.add_precondition(self.hand_empty(r))
            action.add_precondition(self.unlocked(c))
            action.add_precondition(self.is_open(c) if was_open else self.is_closed(c))
            action.add_effect(self.is_open(c), not was_open)
            action.add_effect(self.is_closed(c), was_open)
            action.add_effect(self.can_move(r), True)
            actions.append(action)

        self.problem.add_actions(actions)

    def _add_spawn_preconditions(
        self, action: InstantaneousAction, r: Any, p: Any, c: Any
    ) -> None:
        """Requires the robot to be at an object spawn whose location is open."""
        action.add_precondition(self.is_spawn(p))
        action.add_precondition(self.robot_at(r, p))
        action.add_precondition(self.in_container(p, c))
        action.add_precondition(self.is_open(c))

    # Goal specification

    def _resolve(self, arg: str | Entity) -> str | Entity:
        """Resolves an entity name to its entity, leaving category names as strings."""
        if isinstance(arg, str):
            return self.world.get_entity_by_name(arg) or arg
        return arg

    def _places_in(self, arg: str | Entity) -> list[Object]:
        """
        Returns the places where an object or robot counts as being in a location,
        which can be given as a place, a location, a room, or a location category.
        """
        entity = self._resolve(arg)
        if isinstance(entity, Room):
            spawns = [
                spawn
                for location in self.world.locations
                if location.parent == entity
                for spawn in location.children
            ]
            return [self.up_objects[entity]] + [self.up_objects[s] for s in spawns]
        if isinstance(entity, (Hallway, ObjectSpawn)):
            return [self.up_objects[entity]]
        if isinstance(entity, Location):
            return [self.up_objects[spawn] for spawn in entity.children]
        if isinstance(entity, str) and self._is_location_category(entity):
            return [
                self.up_objects[spawn]
                for location in self.world.locations
                if location.category == entity
                for spawn in location.children
            ]
        raise ValueError(f"Unknown location in goal specification: {arg}")

    def _is_location_category(self, category: str) -> bool:
        return Location.metadata.has_category(category) or any(
            location.category == category for location in self.world.locations
        )

    def _objects_matching(self, arg: str | Entity) -> list[Object]:
        """Returns the known objects matching an object name or object category."""
        entity = self._resolve(arg)
        if isinstance(entity, WorldObject):
            if entity not in self.up_objects:
                raise ValueError(f"Object {entity.name} is not known by the robot.")
            return [self.up_objects[entity]]
        if isinstance(entity, str) and (
            WorldObject.metadata.has_category(entity)
            or any(obj.category == entity for obj in self.world.objects)
        ):
            return [
                self.up_objects[obj]
                for obj in self.robot.get_known_objects()
                if obj.category == entity
            ]
        raise ValueError(f"Unknown object in goal specification: {arg}")

    def _is_planning_robot(self, arg: str | Entity) -> bool:
        entity = self._resolve(arg)
        if isinstance(entity, Robot):
            if entity != self.robot:
                raise ValueError(
                    f"Goal refers to robot {entity.name}, but the plan is for robot {self.robot.name}."
                )
            return True
        return False

    def _has(self, location: str | Entity, entity: str | Entity) -> Any:
        """Whether a location, room, location category, or robot has an object or a robot."""
        r = self.robot_obj
        if self._is_planning_robot(location):
            return Or(*(self.holding(r, o) for o in self._objects_matching(entity)))
        places = self._places_in(location)
        if self._is_planning_robot(entity):
            return Or(*(self.robot_at(r, p) for p in places))
        return Or(
            *(
                Or(self.obj_at(o, p), And(self.holding(r, o), self.robot_at(r, p)))
                for o in self._objects_matching(entity)
                for p in places
            )
        )

    def goal_expression(self, literal: GoalLiteral) -> Any:
        """Converts a goal literal to a Unified Planning expression."""
        predicate, *args = literal
        if predicate == "At" and len(args) == 2:
            entity, location = args
            places = self._places_in(location)
            if self._is_planning_robot(entity):
                return Or(*(self.robot_at(self.robot_obj, p) for p in places))
            objects = self._objects_matching(entity)
            return And(*(Or(*(self.obj_at(o, p) for p in places)) for o in objects))
        if predicate == "Has" and len(args) == 2:
            return self._has(args[0], args[1])
        if predicate == "HasNone" and len(args) == 2:
            return Not(self._has(args[0], args[1]))
        if predicate == "HasAll" and len(args) == 2:
            objects = self._objects_matching(args[1])
            return And(*(self._has(args[0], self.entities[o.name]) for o in objects))
        if (
            predicate == "Holding"
            and len(args) == 2
            and self._is_planning_robot(args[0])
        ):
            return self._has(args[0], args[1])
        if (
            predicate == "HandEmpty"
            and len(args) == 1
            and self._is_planning_robot(args[0])
        ):
            return self.hand_empty(self.robot_obj)
        if predicate in ("IsOpen", "IsClosed") and len(args) == 1:
            containers = self._containers_of(args[0])
            fluent = self.is_open if predicate == "IsOpen" else self.is_closed
            return And(*(fluent(c) for c in containers))
        if predicate == "IsObserved" and len(args) == 1:
            return And(*(self.observed(p) for p in self._places_in(args[0])))
        raise ValueError(f"Unsupported goal literal: {literal}")

    def _containers_of(self, arg: str | Entity) -> list[Object]:
        """Returns the openable locations or hallways matching a name or location category."""
        entity = self._resolve(arg)
        if isinstance(entity, ObjectSpawn) and entity.parent is not None:
            return [self.up_objects[entity.parent]]
        if isinstance(entity, (Location, Hallway)):
            return [self.up_objects[entity]]
        if isinstance(entity, str) and self._is_location_category(entity):
            return [
                self.up_objects[location]
                for location in self.world.locations
                if location.category == entity
            ]
        raise ValueError(f"Unknown openable location in goal specification: {arg}")


def world_to_up_problem(
    world: World, robot: Robot, goal_literals: list[GoalLiteral]
) -> UnifiedPlanningProblem:
    """
    Converts the state of a world and a goal specification to a Unified Planning problem.

    The goal literals use the same predicates as the PDDLStream planning domains:
    ``At``, ``Has``, ``HasNone``, ``HasAll``, ``Holding``, ``HandEmpty``,
    ``IsOpen``, ``IsClosed`` and ``IsObserved``. Their arguments can be entities,
    entity names, or location and object categories.

    :param world: World model.
    :param robot: Robot to use for planning.
    :param goal_literals: List of literals describing a goal specification.
    :return: The Unified Planning problem and its mapping back to world entities.
    :raises ValueError: If the robot location or a goal literal cannot be interpreted.
    """
    builder = _ProblemBuilder(world, robot)
    for literal in goal_literals:
        builder.problem.add_goal(builder.goal_expression(literal))
    return UnifiedPlanningProblem(builder.problem, builder.entities)


def up_plan_to_task_plan(
    plan: SequentialPlan, entities: dict[str, Entity], robot: str
) -> TaskPlan:
    """
    Converts a Unified Planning sequential plan to a task plan.

    :param plan: Plan returned by a Unified Planning engine.
    :param entities: World entities, indexed by the name of their Unified Planning object.
    :param robot: Name of the robot that executes the plan.
    :return: Task plan object.
    """
    task_plan = TaskPlan(robot=robot, actions=[])
    for action_instance in plan.actions:
        action_type = action_instance.action.name
        names = [
            entities[param.object().name].name
            for param in action_instance.actual_parameters
        ]
        action = TaskAction(action_type, robot=robot)
        if action_type == "navigate":
            action.source_location = names[1]
            action.target_location = names[2]
        elif action_type in ("pick", "place"):
            action.object = names[1]
            action.target_location = names[2]
        else:
            action.target_location = names[1]
        task_plan.actions.append(action)
    return task_plan
