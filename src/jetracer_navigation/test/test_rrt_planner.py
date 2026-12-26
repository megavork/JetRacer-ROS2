#!/usr/bin/env python3
import os
import sys
import numpy as np
import pytest

from types import SimpleNamespace

pytest.importorskip("rclpy")

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))

from rrt_star_planner import (
    RRTStarPlanner,
    RRTNode,
    limit_goal_distance,
    transform_point_2d,
    transform_laser_point_2d,
)

class MockNode(RRTStarPlanner):
    """Mock the node to avoid initializing the full ROS 2 networking during PyTest."""
    def __init__(self):
        # We manually bypass the ROS __init__ and set the internal state
        self._res = 0.05
        self._gw = 120
        self._gh = 120
        self._origin_x = -0.6
        self._origin_y = -3.0
        
        # Unobserved space must not be treated as drivable.
        self._grid = np.full((self._gh, self._gw), -1, dtype=np.int8)

def test_laser_point_transform_preserves_lateral_side():
    translation = SimpleNamespace(x=0.0, y=0.0)
    rotation = SimpleNamespace(x=0.0, y=1.0, z=0.0, w=0.0)

    assert transform_laser_point_2d(
        1.0, 0.0, translation, rotation
    ) == pytest.approx((-1.0, 0.0))
    assert transform_laser_point_2d(
        0.0, 1.0, translation, rotation
    ) == pytest.approx((0.0, 1.0))

def test_world_to_grid():
    planner = MockNode()
    
    # Test the origin
    gx, gy = planner._world_to_grid(-0.6, -3.0)
    assert gx == 0
    assert gy == 0
    
    # Test a point 1 meter ahead
    gx, gy = planner._world_to_grid(0.4, -3.0)
    assert gx == 20
    assert gy == 0

def test_collision_free():
    planner = MockNode()
    planner._grid[59:62, 11:34] = 0

    n1 = RRTNode(0.0, 0.0)
    n2 = RRTNode(1.0, 0.0)
    assert planner._check_collision(n1, n2) is True


def test_unknown_cells_are_not_drivable():
    planner = MockNode()
    assert not planner._is_valid(0.5, 0.0)
    planner._grid[60, 22] = 0
    assert planner._is_valid(0.5, 0.0)


def test_collision_blocked():
    planner = MockNode()
    
    # Place a block in the grid
    # x=0.5m -> gx = (0.5 - (-0.6))/0.05 = 1.1/0.05 = 22
    # y=0.0m -> gy = (0.0 - (-3.0))/0.05 = 3.0/0.05 = 60
    planner._grid[55:65, 20:25] = 100
    
    n1 = RRTNode(0.0, 0.0)
    n2 = RRTNode(1.0, 0.0)
    assert planner._check_collision(n1, n2) is False

def test_out_of_bounds():
    planner = MockNode()
    # x=10m is outside the 6x6 grid
    assert planner._is_valid(10.0, 0.0) is False
    assert planner._is_valid(0.0, 10.0) is False
    assert planner._is_valid(-0.61, 0.0) is False


def test_lidar_ray_marks_free_cells_and_obstacle_endpoint():
    planner = MockNode()
    planner._mark_ray(planner._grid, 0.0, 0.0, 1.0, 0.0, True)

    assert planner._grid[60, 22] == 0
    assert planner._grid[60, 32] == 100
    assert planner._grid[61, 22] == -1


def test_goal_transform_and_local_horizon():
    x, y = transform_point_2d(1.0, 0.0, 2.0, -1.0, np.pi / 2.0)
    assert x == pytest.approx(2.0)
    assert y == pytest.approx(0.0)

    assert limit_goal_distance(1.0, 0.0, 2.0) == (1.0, 0.0)
    x, y = limit_goal_distance(3.0, 4.0, 2.0)
    assert x == pytest.approx(1.2)
    assert y == pytest.approx(1.6)


def test_first_tree_edge_respects_turning_limit():
    root = RRTNode(0.0, 0.0)
    straight = RRTNode(0.25, 0.0)
    sharp_turn = RRTNode(0.0, 0.25)

    assert RRTStarPlanner._turn_is_feasible_at(None, root, straight, 0.6)
    assert not RRTStarPlanner._turn_is_feasible_at(None, root, sharp_turn, 0.6)
