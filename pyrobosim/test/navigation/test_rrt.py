#!/usr/bin/env python3

"""Unit tests for the RRT planner"""

import numpy as np
import pytest
from pytest import LogCaptureFixture

from pyrobosim.navigation.rrt import RRTPlanner
from pyrobosim.core.world import World
from pyrobosim.utils.pose import Pose
from pyrobosim.utils.search_graph import Node, SearchGraph


def assert_valid_tree(graph: SearchGraph) -> None:
    """Checks parent links, undirected neighbors, edge lengths, and cumulative costs."""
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
        assert np.allclose(
            edge.cost,
            edge.nodeA.pose.get_linear_distance(edge.nodeB.pose, ignore_z=True),
            rtol=1.0e-10,
            atol=0.0,
        )

    for node in graph.nodes:
        visited = set()
        curr = node
        cost = 0.0
        while curr is not root:
            assert curr in graph.nodes and curr not in visited
            visited.add(curr)
            assert curr.parent in graph.nodes
            cost += curr.pose.get_linear_distance(curr.parent.pose, ignore_z=True)
            curr = curr.parent
        assert np.allclose(node.cost, cost, rtol=1.0e-10, atol=0.0)
        assert node.neighbors == {
            nb for edge in expected_edges if node in edge for nb in edge - {node}
        }


def test_rrt_long_distance(test_world: World) -> None:
    """Tests planning with default world graph planner settings."""

    planner_config = {
        "bidirectional": False,
        "rrt_connect": False,
        "rrt_star": False,
    }
    rrt = RRTPlanner(**planner_config)
    test_world.robots[0].set_path_planner(rrt)

    start = Pose(x=-1.6, y=2.8)
    goal = Pose(x=2.5, y=3.0)
    path = rrt.plan(start, goal)

    assert len(path.poses) >= 2
    assert path.poses[0] == start
    assert path.poses[-1] == goal
    for graph in rrt.get_graphs():
        assert_valid_tree(graph)


def test_rrt_short_distance_connect(test_world: World) -> None:
    """Tests if direct connection works if goal is within max_connection_distance."""
    planner_config = {
        "bidirectional": False,
        "rrt_connect": False,
        "rrt_star": False,
    }
    rrt = RRTPlanner(**planner_config)
    test_world.robots[0].set_path_planner(rrt)

    start = Pose(x=-1.6, y=2.8)
    goal = Pose(x=-1.6, y=3.0)
    path = rrt.plan(start, goal)

    assert len(path.poses) == 2
    assert path.poses[0] == start
    assert path.poses[1] == goal


def test_rrt_no_path(caplog: LogCaptureFixture, test_world: World) -> None:
    """Test that RRT gracefully returns when there is no feasible path."""

    planner_config = {
        "max_time": 0.5,  # To make the test fail more quickly.
    }

    rrt = RRTPlanner(**planner_config)
    test_world.robots[0].set_path_planner(rrt)

    start = Pose(x=-1.6, y=2.8)
    goal = Pose(x=12.5, y=3.0)
    path = rrt.plan(start, goal)

    assert len(path.poses) == 0
    assert "Could not find a path from start to goal." in caplog.text


def test_rrt_bidirectional(test_world: World) -> None:
    """Tests bidirectional RRT planning."""

    planner_config = {
        "bidirectional": True,
        "rrt_connect": False,
        "rrt_star": False,
    }
    rrt = RRTPlanner(**planner_config)
    test_world.robots[0].set_path_planner(rrt)

    start = Pose(x=-1.6, y=2.8)
    goal = Pose(x=2.5, y=3.0)
    path = rrt.plan(start, goal)

    assert len(path.poses) >= 2
    assert path.poses[0] == start
    assert path.poses[-1] == goal
    for graph in rrt.get_graphs():
        assert_valid_tree(graph)


@pytest.mark.parametrize("bidirectional", [False, True])
def test_rrt_connect(test_world: World, bidirectional: bool) -> None:
    """Tests RRTConnect planning."""

    planner_config = {
        "bidirectional": bidirectional,
        "rrt_connect": True,
        "rrt_star": False,
    }
    rrt = RRTPlanner(**planner_config)
    test_world.robots[0].set_path_planner(rrt)

    start = Pose(x=-1.6, y=2.8)
    goal = Pose(x=2.5, y=3.0)
    rng_state = np.random.get_state()
    np.random.seed(1234)
    try:
        path = rrt.plan(start, goal)
    finally:
        np.random.set_state(rng_state)

    assert len(path.poses) >= 2
    assert path.poses[0] == start
    assert path.poses[-1] == goal
    for graph in rrt.get_graphs():
        assert_valid_tree(graph)


@pytest.mark.parametrize("bidirectional", [False, True])
@pytest.mark.parametrize("rrt_connect", [False, True])
def test_rrt_star(test_world: World, bidirectional: bool, rrt_connect: bool) -> None:
    """Tests RRT* planning and tree consistency across planner modes."""
    rrt = RRTPlanner(
        bidirectional=bidirectional,
        rrt_connect=rrt_connect,
        rrt_star=True,
        max_time=10.0,
    )
    test_world.robots[0].set_path_planner(rrt)

    start = Pose(x=-1.6, y=2.8)
    goal = Pose(x=2.5, y=3.0)
    rng_state = np.random.get_state()
    np.random.seed(1234)
    try:
        path = rrt.plan(start, goal)
    finally:
        np.random.set_state(rng_state)

    assert len(path.poses) >= 2
    assert path.poses[0] == start
    assert path.poses[-1] == goal
    for graph in rrt.get_graphs():
        assert_valid_tree(graph)


def test_rrt_compress_path(test_world: World) -> None:
    """Tests planning with path compression option."""
    planner_config = {
        "bidirectional": False,
        "rrt_connect": False,
        "rrt_star": False,
        "compress_path": False,
    }
    rrt = RRTPlanner(**planner_config)
    test_world.robots[0].set_path_planner(rrt)

    start = Pose(x=-0.3, y=0.6)
    goal = Pose(x=2.5, y=3.0)

    np.random.seed(1234)  # Use same seed for reproducibility
    orig_path = rrt.plan(start, goal)
    assert len(orig_path.poses) >= 2

    np.random.seed(1234)  # Use same seed for reproducibility
    rrt.compress_path = True
    new_path = rrt.plan(start, goal)
    assert len(new_path.poses) >= 2
    assert new_path.length < orig_path.length


def test_rrt_extend_cost() -> None:
    """Tests that extend() accumulates actual clipped XY step length."""
    planner = RRTPlanner(max_connection_dist=0.5)
    parent = Node(Pose(x=1.0, y=1.0, z=0.8), cost=2.0)

    clipped = planner.extend(parent, Pose(x=5.0, y=4.0, z=1.2))
    assert clipped.parent is parent
    assert parent.pose.get_linear_distance(
        clipped.pose, ignore_z=True
    ) == pytest.approx(0.5)
    assert clipped.cost == pytest.approx(2.5)

    nearby = Pose(x=1.1, y=1.0, z=1.8)
    exact = planner.extend(parent, nearby)
    assert exact.pose is nearby
    assert exact.cost == pytest.approx(2.1)


@pytest.mark.parametrize("reverse_edge", [False, True])
def test_rrt_rewire_subtree_and_edges(test_world: World, reverse_edge: bool) -> None:
    """Tests that rewiring preserves children, updates descendant costs, and drops reversed edges."""
    planner = RRTPlanner(max_connection_dist=0.5, rewire_radius=0.5)
    test_world.robots[0].set_path_planner(planner)
    planner.reset()

    graph = SearchGraph()
    root = Node(Pose(x=-1.6, y=2.8))
    detour = Node(Pose(x=-1.4, y=2.9), parent=root)
    detour.cost = root.pose.get_linear_distance(detour.pose, ignore_z=True)
    target = Node(Pose(x=-1.6, y=3.0), parent=detour)
    target.cost = detour.cost + detour.pose.get_linear_distance(
        target.pose, ignore_z=True
    )
    child = Node(Pose(x=-1.6, y=3.1), parent=target, cost=target.cost + 0.1)
    grandchild = Node(Pose(x=-1.6, y=3.2), parent=child, cost=child.cost + 0.1)
    for node in (root, detour, target, child, grandchild):
        graph.add_node(node)
    graph.add_edge(root, detour)
    if reverse_edge:
        graph.add_edge(target, detour)
    else:
        graph.add_edge(detour, target)
    graph.add_edge(target, child)
    graph.add_edge(child, grandchild)

    planner.rewire_node(graph, target)

    assert target.parent is root
    assert child.parent is target and grandchild.parent is child
    assert target.cost == pytest.approx(0.2)
    assert child.cost == pytest.approx(0.3)
    assert grandchild.cost == pytest.approx(0.4)
    assert planner.n_rewires == 1
    assert_valid_tree(graph)

    # A subsequent rewire call after subtree propagation must remain a no-op.
    planner.rewire_node(graph, target)
    assert target.parent is root and planner.n_rewires == 1
    assert_valid_tree(graph)


def test_rrt_rewire_guards_and_shorter_parent(test_world: World) -> None:
    """Tests float-drift self-rewire guard and shorter-parent selection."""
    planner = RRTPlanner(rrt_star=True, max_connection_dist=0.25, rewire_radius=0.25)
    test_world.robots[0].set_path_planner(planner)
    planner.reset()

    # Tiny parent-cost drift and a zero-distance descendant (child.cost == target.cost)
    # must not cause a self-rewire or cycle.
    graph = SearchGraph()
    root = Node(Pose(x=-1.6, y=2.8))
    target = Node(Pose(x=-1.6, y=3.0), parent=root, cost=0.2 + 1.0e-15)
    child = Node(Pose(x=-1.6, y=3.0), parent=target, cost=target.cost)
    for node in (root, target, child):
        graph.add_node(node)
        if node.parent is not None:
            graph.add_edge(node.parent, node)
    planner.rewire_node(graph, target)
    assert target.parent is root and child.parent is target
    assert planner.n_rewires == 0
    assert_valid_tree(graph)

    # Accurate clipped extend() cost lets RRT* rewire to a genuinely shorter branch.
    graph2 = SearchGraph()
    root2 = Node(Pose(x=-1.6, y=2.5))
    direct = planner.extend(root2, Pose(x=-1.6, y=8.0))
    detour_1 = planner.extend(root2, Pose(x=-1.45, y=2.6))
    detour_2 = planner.extend(detour_1, Pose(x=-1.45, y=2.8))
    target2 = planner.extend(detour_2, Pose(x=-1.6, y=2.95))
    for node in (root2, direct, detour_1, detour_2, target2):
        graph2.add_node(node)
        if node.parent is not None:
            graph2.add_edge(node.parent, node)
    detour_cost = target2.cost
    planner.rewire_node(graph2, target2)
    assert target2.parent is direct
    assert target2.cost == pytest.approx(0.45)
    assert target2.cost < detour_cost
    assert planner.n_rewires == 1
    assert_valid_tree(graph2)


def test_rrt_try_connect_until(test_world: World) -> None:
    """Tests exact max-distance connection and bidirectional tree isolation."""
    planner = RRTPlanner(max_connection_dist=0.5)
    test_world.robots[0].set_path_planner(planner)
    planner.reset()
    root = Node(Pose(x=-1.6, y=2.5))
    goal = Node(Pose(x=-1.6, y=3.0))
    graph = SearchGraph()
    graph.add_node(root)
    connected, terminal = planner.try_connect_until(graph, root, goal)
    assert connected and terminal is goal and goal.cost == pytest.approx(0.5)
    assert goal.parent is root and graph.nodes == {root, goal}
    assert_valid_tree(graph)

    bi_planner = RRTPlanner(
        bidirectional=True, rrt_connect=True, max_connection_dist=0.5
    )
    test_world.robots[0].set_path_planner(bi_planner)
    bi_planner.reset()
    s_root = Node(Pose(x=-1.6, y=2.6))
    bi_planner.graph_start.add_node(s_root)
    g_root = Node(Pose(x=-1.6, y=2.99))
    g_mid = Node(Pose(x=-1.6, y=3.0), parent=g_root, cost=0.01)
    g_tgt = Node(Pose(x=-1.6, y=3.2), parent=g_mid, cost=0.21)
    for node in (g_root, g_mid, g_tgt):
        bi_planner.graph_goal.add_node(node)
        if node.parent is not None:
            bi_planner.graph_goal.add_edge(node.parent, node)
    connected, terminal = bi_planner.try_connect_until(
        bi_planner.graph_start, s_root, g_tgt
    )
    assert connected and terminal is not g_tgt and terminal.pose == g_tgt.pose
    assert terminal.pose is not g_tgt.pose
    assert terminal not in bi_planner.graph_goal.nodes and terminal.parent is not s_root
    assert terminal.cost == pytest.approx(0.6)
    assert g_tgt.parent is g_mid and g_tgt.cost == pytest.approx(0.21)
    assert_valid_tree(bi_planner.graph_start)
    assert_valid_tree(bi_planner.graph_goal)
