import json
import math
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from fpv_course.flight_state import FlightState
from fpv_course.grid_map import (
    extend_map, grid_to_world, inflate_obstacles, world_to_grid,
)
from fpv_course.logger import MissionLogger
from fpv_course.mission_manager import MissionManager, calculate_waypoints
from fpv_course.path_follower import calculate_velocity, distance_to_target
from fpv_course.planner import (
    astar, count_moves, count_turns, get_neighbors, heuristic,
    line_is_free, plan_route, smooth_path,
)
from fpv_course.safety_monitor import (
    forward_distance, minimum_distance, obstacle_too_close, path_is_blocked,
)
from fpv_course.handlers.following_path import FollowingPathHandler
from fpv_course.handlers.planning import PlanningHandler
from fpv_course.handlers.replanning import ReplanningHandler
from fpv_course.handlers.arming import ArmingHandler
from fpv_course.handlers.waiting_for_landing import WaitingForLandingHandler


def test_coordinates():
    assert world_to_grid(-0.01, 0.25, 0, 0, 0.1) == (-1, 2)
    assert grid_to_world(2, 3, -1, -1, 0.1) == pytest.approx((-0.75, -0.65))


def test_extend_map():
    data, w, h, x, y = extend_map(
        [0, 100], 2, 1, 0, 0, 1, -1, 3, 0, 2
    )
    assert (w, h, x, y) == (4, 2, -1, 0)
    assert data == [-1, 0, 100, -1, -1, -1, -1, -1]


def test_inflation():
    data = [0] * 49
    data[24] = 100
    result = inflate_obstacles(data, 7, 7, 0.25, 0.5)

    for y in range(7):
        for x in range(7):
            assert result[y * 7 + x] == (
                100 if (x-3)**2 + (y-3)**2 <= 4 else 0
            )

    assert data.count(100) == 1


def test_astar_detour():
    data = [0, 100, 0, 0, 0, 0, 0, 0, 0]
    stats = {}

    path = astar(data, 3, 3, (0, 0), (2, 0), stats)

    assert path[0] == (0, 0) and path[-1] == (2, 0)
    assert count_moves(path) == (4, 0)
    assert all(b in get_neighbors(a) for a, b in zip(path, path[1:]))
    assert all(data[y*3+x] != 100 for x, y in path)
    assert heuristic((0, 0), (2, 3)) == 5
    assert stats['expanded_cells'] > 0


def test_astar_prefers_known():
    data = [0, -1, -1, -1, 0] + [0]*10
    path = astar(data, 5, 3, (0, 0), (4, 0))

    assert len(path) == 7
    assert all(data[y*5+x] == 0 for x, y in path)


@pytest.mark.parametrize('start,goal', [
    ((0, 0), (2, 0)),
    ((1, 0), (2, 0)),
    ((-1, 0), (2, 0)),
    ((0, 0), (1, 0)),
])
def test_astar_no_path(start, goal):
    assert astar([0, 100, 0], 3, 1, start, goal) == []


def test_cost_limit():
    assert astar(
        [0]*5, 5, 1, (0, 0), (4, 0), max_cost=3
    ) == []

    assert len(astar(
        [0]*5, 5, 1, (0, 0), (4, 0), max_cost=4
    )) == 5


def test_smoothing():
    data = [0]*9
    path = [(0, 0), (1, 0), (1, 1), (2, 1), (2, 2)]

    assert count_turns(path) == 3

    result = smooth_path(path, data, 3, 3)

    assert result == [(0, 0), (2, 2)]
    assert smooth_path(result, data, 3, 3) == result

    data[1] = 100

    assert not line_is_free(data, 3, 3, (0, 0), (1, 1))
    assert path_is_blocked([(0, 0), (2, 2)], data, 3, 3)


def test_route_clearance():
    data = [0]*40000

    for y in range(90, 111):
        data[y*200+110] = 100

    start, goal = (0.05, 0.05), (2.05, 0.05)
    stats = {}

    path = plan_route(
        data, 200, 200, -10, -10, 0.1,
        start, goal, 0.5, stats
    )

    assert path and distance_to_target(path[-1], goal) <= 0.15

    inflated = inflate_obstacles(data, 200, 200, 0.1, 0.5)

    cells = [
        world_to_grid(*p, -10, -10, 0.1)
        for p in path
    ]

    assert all(
        line_is_free(inflated, 200, 200, a, b)
        for a, b in zip(cells, cells[1:])
    )

    assert stats['diagonal_moves'] == 0
    assert stats['planning_time_ms'] >= 0

    data[100*200+100] = 100

    assert not plan_route(
        data, 200, 200, -10, -10, 0.1,
        start, goal, 0.5
    )


def test_mission():
    offsets = [
        (4.6, 0.8),
        (6.4, 1.4),
        (8.2, 0.5),
        (6.4, -0.4),
        (4.6, -1.4)
    ]

    points = calculate_waypoints((0, 0), offsets)

    assert points == [
        (-4.6, -0.8),
        (-6.4, -1.4),
        (-8.2, -0.5),
        (-6.4, 0.4),
        (-4.6, 1.4)
    ]

    mission = MissionManager(points)

    for point in points:
        assert mission.current_target() == point
        mission.next_target()

    assert mission.is_finished()
    assert mission.current_target() is None

    mission.next_target()

    assert mission.current_index == 5


@pytest.mark.parametrize('speed', [0.3, 0.5, 0.7])
def test_velocity(speed):
    velocity = calculate_velocity(
        (0, 0), (3, 4), speed, 0.04, 0.5
    )

    assert math.hypot(*velocity) == pytest.approx(speed)

    assert calculate_velocity(
        (0, 0), (0.1, 0), speed, 0.04, 0.5
    ) == pytest.approx((0.05, 0))

    assert calculate_velocity(
        (0, 0), (0.03, 0), speed, 0.04, 0.5
    ) == (0, 0)


def test_lidar():
    assert minimum_distance(
        [math.nan, math.inf, 0.1, 0.6, 2], 0.2, 10
    ) == 0.6

    assert minimum_distance(
        [math.nan, math.inf], 0.2, 10
    ) is None

    scan = NS(
        ranges=[0.3, 0.4, 0.9],
        angle_min=-math.pi/2,
        angle_increment=math.pi/2,
        range_min=0.2,
        range_max=10
    )

    assert forward_distance(scan, 0, 0) == 0.4
    assert obstacle_too_close(0.6, 0.6)
    assert obstacle_too_close(None, 0.6)
    assert not obstacle_too_close(0.61, 0.6)


def test_logger(tmp_path):
    logger = MissionLogger()

    logger.record_position((0, 0))
    logger.record_position((3, 4))

    logger.record_plan(
        [(0, 0), (3, 4)], 2, 10, 7, 0, 1,
        replan=True
    )

    for distance in [None, 0.8, 0.6, 0.9]:
        logger.record_lidar(distance)

    logger.record_waypoint(0.1)

    file = tmp_path / 'result.json'
    logger.save(file, 12, True)

    result = json.loads(file.read_text())

    assert result == dict(
        planned_distance_m=5,
        traveled_distance_m=5,
        planning_time_ms=2,
        expanded_cells=10,
        replans=1,
        straight_moves=7,
        diagonal_moves=0,
        turns=1,
        mission_duration_s=12,
        min_lidar_distance_m=0.6,
        waypoint_errors_m=[0.1],
        success=True
    )


@pytest.fixture
def node():
    n = Mock()

    n.state = FlightState.FOLLOWING_PATH
    n.status = NS(armed=True, flying=True)

    n.sensors_ready.return_value = True
    n.current_map_position.return_value = (5.5, 5.5)

    n.path = [(5.5, 5.5), (7.5, 5.5)]
    n.path_index = 1

    n.planning_grid = ([0]*144, 12, 12, 0, 0, 1)

    n.max_speed, n.kp = 0.5, 0.5
    n.path_tolerance, n.waypoint_tolerance = 0.1, 0.2

    n.remaining_path_blocked.return_value = False
    n.obstacle_ahead.return_value = False

    n.mission = MissionManager([(7.5, 5.5)])
    n.mission_logger = MissionLogger()

    n.map_msg = NS(info=NS(resolution=0.1))
    n.replan_map = n.map_msg
    n.replan_started_at = 1
    n.replan_timeout = 30

    n.get_clock().now().nanoseconds = 0

    return n


@pytest.mark.parametrize('source', ['lidar', 'map'])
def test_stop_and_replan(node, source):
    if source == 'lidar':
        node.obstacle_ahead.return_value = True
    else:
        node.remaining_path_blocked.return_value = True

    FollowingPathHandler().handle(node)

    node.publish_velocity.assert_called_with(0, 0)

    assert node.state == FlightState.REPLANNING


def test_sensor_loss(node):
    node.sensors_ready.return_value = False

    FollowingPathHandler().handle(node)

    node.publish_velocity.assert_called_once_with(0, 0)


def test_waypoint(node):
    node.current_map_position.return_value = (7.49, 5.5)

    FollowingPathHandler().handle(node)

    assert node.mission.is_finished()
    assert node.state == FlightState.LANDING

    assert node.mission_logger.waypoint_errors == pytest.approx([0.01])


def test_plan_failure(node, monkeypatch):
    monkeypatch.setattr(
        'fpv_course.handlers.planning.create_route',
        lambda *a, **kw: []
    )

    PlanningHandler().handle(node)

    node.publish_velocity.assert_called_with(0, 0)

    node.fail.assert_called_once_with(
        'Could not find a safe path'
    )


def test_replan_resume(node, monkeypatch):
    node.remaining_path_blocked.return_value = True

    path = [(5.5, 5.5), (6.5, 6.5), (7.5, 5.5)]

    monkeypatch.setattr(
        'fpv_course.handlers.replanning.create_route',
        lambda *a, **kw: path
    )

    ReplanningHandler().handle(node)

    node.publish_velocity.assert_called_with(0, 0)
    node.publish_path.assert_called_once_with(path)

    assert node.path == path
    assert node.state == FlightState.FOLLOWING_PATH


def test_replan_timeout(node):
    handler = ReplanningHandler()
    handler.handle(node)

    node.get_clock().now().nanoseconds = 31_000_000_000

    handler.handle(node)

    node.fail.assert_called_once_with(
        'Replanning timeout in simulation time'
    )


def test_arm_failure(node):
    future = Mock()
    future.result.side_effect = RuntimeError('test')

    ArmingHandler().arm_callback(node, future)

    node.fail.assert_called_once_with(
        'Arming service failed: test'
    )

    assert node.request_in_progress is False


@pytest.mark.parametrize('finished', [True, False])
def test_landing(node, finished):
    node.status = NS(armed=False, flying=False)
    node.mission_failed = False

    if finished:
        node.mission.next_target()

    WaitingForLandingHandler().handle(node)

    assert node.state == (
        FlightState.FINISHED if finished else FlightState.ERROR
    )


def test_repeated_block(node):
    node.obstacle_ahead.return_value = True
    handler = FollowingPathHandler()

    for _ in range(3):
        handler.handle(node)

    node.fail.assert_called_once_with(
        'Repeated replanning without progress'
    )

    assert all(
        call.args == (0, 0)
        for call in node.publish_velocity.call_args_list
    )


def test_wait_for_map(node, monkeypatch):
    create = Mock(return_value=[])

    monkeypatch.setattr(
        'fpv_course.handlers.replanning.create_route',
        create
    )

    handler = ReplanningHandler()
    handler.handle(node)

    create.assert_not_called()

    node.map_msg = NS(info=NS(resolution=0.1))

    handler.handle(node)

    create.assert_called_once()

    handler.handle(node)

    assert create.call_count == 1
    node.publish_velocity.assert_called_with(0, 0)


def test_position_drift(node):
    node.remaining_path_blocked.side_effect = [True, False]

    FollowingPathHandler().handle(node)

    assert node.path_index == 1

    node.fail.assert_not_called()
    node.publish_velocity.assert_called_with(0, 0)

    assert node.state == FlightState.FOLLOWING_PATH
