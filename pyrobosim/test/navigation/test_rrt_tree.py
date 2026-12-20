"""Regression tests for the RRT parent tree and its geometric costs."""

from math import isclose

import numpy as np
import pytest

from pyrobosim.core.world import World
from pyrobosim.navigation.rrt import RRTPlanner
from pyrobosim.utils.pose import Pose
from pyrobosim.utils.search_graph import Node, SearchGraph


def assert_tree(graph: SearchGraph) -> None:
    """Check parent membership, bidirectional neighbors, edge and path costs."""
    roots = {node for node in graph.nodes if node.parent is None}
    assert len(roots) == 1
    root = next(iter(roots))
    assert root.cost == 0.0
    expected_edges = {
        frozenset((node.parent, node))
        for node in graph.nodes
        if node.parent is not None
    }
    assert len(graph.edges) == len(graph.nodes) - 1
    assert {
        frozenset((edge.nodeA, edge.nodeB)) for edge in graph.edges
    } == expected_edges
    for edge in graph.edges:
        assert isclose(
            edge.cost,
            edge.nodeA.pose.get_linear_distance(edge.nodeB.pose, ignore_z=True),
            rel_tol=1.0e-10,
        )

    for node in graph.nodes:
        path_nodes = set()
        current = node
        cost = 0.0
        while current is not root:
            assert current in graph.nodes
            assert current not in path_nodes
            path_nodes.add(current)
            parent = current.parent
            assert parent in graph.nodes
            cost += current.pose.get_linear_distance(parent.pose, ignore_z=True)
            current = parent
        assert isclose(node.cost, cost, rel_tol=1.0e-10)
        assert node.neighbors == {
            neighbor
            for edge in expected_edges
            if node in edge
            for neighbor in edge - {node}
        }


def test_extend_cost_uses_traveled_xy_segment() -> None:
    """A remote random sample is not necessarily the pose that gets added."""
    planner = RRTPlanner(max_connection_dist=0.5)
    parent = Node(Pose(x=1.0, y=1.0, z=0.8), cost=2.0)
    bounded = planner.extend(parent, Pose(x=5.0, y=4.0, z=1.2))
    assert bounded.parent is parent
    assert parent.pose.get_linear_distance(
        bounded.pose, ignore_z=True
    ) == pytest.approx(0.5)
    assert bounded.cost == pytest.approx(2.5)

    nearby = Pose(x=1.1, y=1.0, z=1.8)
    exact = planner.extend(parent, nearby)
    assert exact.pose is nearby
    assert exact.cost == pytest.approx(2.1)


def test_rewire_preserves_children_and_repairs_descendant_costs(
    test_world: World,
) -> None:
    """A successful shortcut should reconnect the subtree, not remove a child."""
    planner = RRTPlanner(max_connection_dist=0.5, rewire_radius=0.5)
    test_world.robots[0].set_path_planner(planner)
    planner.reset()

    graph = SearchGraph()
    root = Node(Pose(x=-1.6, y=2.8))
    detour_pose = Pose(x=-1.4, y=2.9)
    detour = Node(
        detour_pose, parent=root, cost=root.pose.get_linear_distance(detour_pose)
    )
    target_pose = Pose(x=-1.6, y=3.0)
    target = Node(
        target_pose,
        parent=detour,
        cost=detour.cost + detour.pose.get_linear_distance(target_pose),
    )
    child = Node(Pose(x=-1.6, y=3.1), parent=target, cost=target.cost + 0.1)
    grandchild = Node(Pose(x=-1.6, y=3.2), parent=child, cost=child.cost + 0.1)
    for node in (root, detour, target, child, grandchild):
        graph.add_node(node)
        if node.parent is not None:
            graph.add_edge(node.parent, node)
    assert_tree(graph)
    planner.rewire_node(graph, target)
    assert target.parent is root
    assert target.cost == pytest.approx(0.2)
    assert child.cost == pytest.approx(0.3)
    assert grandchild.cost == pytest.approx(0.4)
    assert child in target.neighbors
    assert grandchild in child.neighbors
    assert detour not in target.neighbors
    assert planner.n_rewires == 1
    assert_tree(graph)


def test_rewire_does_not_create_a_parent_cycle(test_world: World) -> None:
    """Even an underestimated descendant cost cannot create a cyclic parent chain."""
    planner = RRTPlanner(max_connection_dist=0.25, rewire_radius=0.25)
    test_world.robots[0].set_path_planner(planner)
    planner.reset()

    graph = SearchGraph()
    root = Node(Pose(x=-1.6, y=2.8))
    target_pose = Pose(x=-1.6, y=3.0)
    target = Node(
        target_pose, parent=root, cost=root.pose.get_linear_distance(target_pose)
    )
    child = Node(Pose(x=-1.6, y=3.1), parent=target, cost=0.0)
    for node in (root, target, child):
        graph.add_node(node)
        if node.parent is not None:
            graph.add_edge(node.parent, node)

    planner.rewire_node(graph, target)

    assert target.parent is root
    assert child.parent is target
    assert planner.n_rewires == 0


def test_rewire_removes_reversed_parent_edge(test_world: World) -> None:
    """Rewiring removes the old parent edge regardless of its endpoint ordering."""
    planner = RRTPlanner(max_connection_dist=0.5, rewire_radius=0.5)
    test_world.robots[0].set_path_planner(planner)
    planner.reset()

    graph = SearchGraph()
    root = Node(Pose(x=-1.6, y=2.8))
    detour_pose = Pose(x=-1.4, y=2.9)
    detour = Node(
        detour_pose, parent=root, cost=root.pose.get_linear_distance(detour_pose)
    )
    target_pose = Pose(x=-1.6, y=3.0)
    target = Node(
        target_pose,
        parent=detour,
        cost=detour.cost + detour.pose.get_linear_distance(target_pose),
    )
    for node in (root, detour, target):
        graph.add_node(node)
    graph.add_edge(root, detour)
    graph.add_edge(target, detour)  # Intentionally stored in (child, parent) order.

    planner.rewire_node(graph, target)

    assert target.parent is root
    assert planner.n_rewires == 1
    assert_tree(graph)


def test_rewire_skips_current_parent_on_float_drift(test_world: World) -> None:
    """Floating-point drift must not trigger a spurious self-rewire to old_parent."""
    planner = RRTPlanner(max_connection_dist=0.5, rewire_radius=0.5)
    test_world.robots[0].set_path_planner(planner)
    planner.reset()

    graph = SearchGraph()
    root = Node(Pose(x=-1.6, y=2.8))
    target_pose = Pose(x=-1.6, y=3.0)
    exact_cost = root.pose.get_linear_distance(target_pose, ignore_z=True)
    target = Node(target_pose, parent=root, cost=exact_cost + 1.0e-15)
    graph.add_node(root)
    graph.add_node(target)
    graph.add_edge(root, target)

    planner.rewire_node(graph, target)

    assert target.parent is root
    assert planner.n_rewires == 0


def test_rrt_star_selects_shorter_parent_with_accurate_extend_cost(
    test_world: World,
) -> None:
    """Clipped extend() costs must not hide a genuinely shorter parent from RRT*."""
    planner = RRTPlanner(rrt_star=True, max_connection_dist=0.25, rewire_radius=0.25)
    test_world.robots[0].set_path_planner(planner)
    planner.reset()

    graph = SearchGraph()
    root = Node(Pose(x=-1.6, y=2.5))
    # Direct branch clipped from a distant sample: true cost is 0.25 m.
    direct = planner.extend(root, Pose(x=-1.6, y=8.0))
    # Longer two-step detour built from nearby samples (exact steps <= 0.25 m).
    detour_1 = planner.extend(root, Pose(x=-1.45, y=2.6))
    detour_2 = planner.extend(detour_1, Pose(x=-1.45, y=2.8))
    target = planner.extend(detour_2, Pose(x=-1.6, y=2.95))

    for node in (root, direct, detour_1, detour_2, target):
        graph.add_node(node)
        if node.parent is not None:
            graph.add_edge(node.parent, node)

    detour_cost = target.cost
    planner.rewire_node(graph, target)

    assert target.parent is direct
    assert target.cost == pytest.approx(0.45)
    assert target.cost < detour_cost
    assert planner.n_rewires == 1
    assert_tree(graph)


def test_connect_at_maximum_distance(test_world: World) -> None:
    """Attach an exactly maximum-length edge without adding duplicate nodes."""
    planner = RRTPlanner(max_connection_dist=0.5)
    test_world.robots[0].set_path_planner(planner)
    planner.reset()

    root = Node(Pose(x=-1.6, y=2.5))
    goal = Node(Pose(x=-1.6, y=3.0))
    graph = SearchGraph()
    graph.add_node(root)

    connected, terminal = planner.try_connect_until(graph, root, goal)

    assert connected and terminal is goal
    assert goal.parent is root
    assert goal.cost == pytest.approx(0.5)
    assert graph.nodes == {root, goal}
    assert_tree(graph)


def test_connect_has_no_foreign_edges_or_cost(test_world: World) -> None:
    """A bidirectional connection must not copy vertices from the other tree."""
    planner = RRTPlanner(bidirectional=True, rrt_connect=True, max_connection_dist=0.5)
    test_world.robots[0].set_path_planner(planner)
    planner.reset()
    root = Node(Pose(x=-1.6, y=2.6))
    planner.graph_start.add_node(root)
    other_root = Node(Pose(x=-1.6, y=2.99))
    other_parent = Node(Pose(x=-1.6, y=3.0), parent=other_root, cost=0.01)
    target = Node(Pose(x=-1.6, y=3.2), parent=other_parent, cost=0.21)
    for node in (other_root, other_parent, target):
        planner.graph_goal.add_node(node)
        if node.parent is not None:
            planner.graph_goal.add_edge(node.parent, node)
    original_neighbors = target.neighbors.copy()
    connected, terminal = planner.try_connect_until(planner.graph_start, root, target)
    assert connected
    assert terminal is not target
    assert terminal.pose == target.pose
    assert terminal.pose is not target.pose
    assert terminal.cost == pytest.approx(0.6)
    assert terminal not in planner.graph_goal.nodes
    assert terminal.parent in planner.graph_start.nodes and terminal.parent is not root
    assert target.parent is other_parent and target.cost == pytest.approx(0.21)
    assert target.neighbors == original_neighbors
    assert_tree(planner.graph_start)
    assert_tree(planner.graph_goal)


@pytest.mark.parametrize("rrt_star", [False, True])
@pytest.mark.parametrize("bidirectional", [False, True])
@pytest.mark.parametrize("rrt_connect", [False, True])
def test_rrt_plan_has_consistent_parent_tree(
    test_world: World, rrt_star: bool, bidirectional: bool, rrt_connect: bool
) -> None:
    """Check all RRT planner modes from the real-world entry point."""
    planner = RRTPlanner(
        bidirectional=bidirectional,
        rrt_star=rrt_star,
        rrt_connect=rrt_connect,
        max_time=10.0,
    )
    test_world.robots[0].set_path_planner(planner)
    rng_state = np.random.get_state()
    np.random.seed(1234)
    try:
        path = planner.plan(Pose(x=-1.6, y=2.8), Pose(x=2.5, y=3.0))
    finally:
        np.random.set_state(rng_state)
    assert path.num_poses >= 2
    assert path.poses[0] == Pose(x=-1.6, y=2.8)
    assert path.poses[-1] == Pose(x=2.5, y=3.0)
    for graph in planner.get_graphs():
        assert_tree(graph)
