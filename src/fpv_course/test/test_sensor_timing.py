import pytest
from types import SimpleNamespace
from unittest.mock import Mock

from fpv_course.safety_monitor import sensor_is_stale
from fpv_course.handlers.following_path import FollowingPathHandler


@pytest.mark.parametrize(
    "wall_age, sim_age, wall_timeout, expected",
    [
        (3.2, 0.5, 10.0, False),
        (5.3, 0.6, 10.0, False),
        (0.5, 0.5, 10.0, False),
        (10.1, 0.5, 10.0, True),
        (3.1, 3.1, 10.0, True),
        (3.1, 0.5, 3.0, True),
        (0.5, 3.1, 3.0, True),
        (0.5, -0.1, 10.0, True),
    ],
)
def test_sensor_timing(
    wall_age, sim_age, wall_timeout, expected
):
    assert sensor_is_stale(
        wall_age, sim_age, 3.0, wall_timeout
    ) == expected


def test_intermediate_point_without_stop():
    node = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=0)
        ),
        sensors_ready=lambda: True,
        status=SimpleNamespace(armed=True),
        current_map_position=lambda: (0.0, 0.0),
        path=[(0.0, 0.0), (0.05, 0.0), (1.0, 0.0)],
        path_index=1,
        remaining_path_blocked=lambda position: False,
        max_speed=0.5,
        path_tolerance=0.1,
        goal_tracking_tolerance=0.04,
        waypoint_tolerance=0.2,
        mission=SimpleNamespace(
            current_target=lambda: (1.0, 0.0)
        ),
        close_path_tolerance=0.01,
        obstacle_ahead=Mock(return_value=False),
        kp=0.5,
        transit_kp=1.0,
        transit_lookahead=0.2,
        publish_velocity=Mock(),
    )

    handler = FollowingPathHandler()
    handler.clearance_speed = Mock(return_value=0.5)
    handler.can_skip_point = Mock(return_value=True)

    handler.handle(node)

    assert node.path_index == 2
    node.obstacle_ahead.assert_called_once_with(
        (0.0, 0.0), (1.0, 0.0)
    )
    node.publish_velocity.assert_called_once_with(
        0.5, 0.0
    )


@pytest.mark.parametrize(
    "position, reached",
    [
        ((-4.737, -0.697), True),
        ((-4.85, -0.70), False),
    ],
)
def test_goal_near_obstacle(position, reached):
    from fpv_course.flight_state import FlightState

    node = Mock()
    node.state = FlightState.FOLLOWING_PATH
    node.sensors_ready.return_value = True
    node.status.armed = True
    node.current_map_position.return_value = position
    node.remaining_path_blocked.return_value = False
    node.path = [position, (-4.700, -0.731)]
    node.path_index = 1
    node.max_speed = 0.5
    node.goal_tracking_tolerance = 0.04
    node.waypoint_tolerance = 0.2
    node.repeat_block_distance = 0.15
    node.max_repeated_blocks = 3

    node.mission.current_target.return_value = (-4.6, -0.8)
    node.mission.is_finished.return_value = True
    node.obstacle_ahead.return_value = True

    handler = FollowingPathHandler()
    handler.clearance_speed = Mock(return_value=0.5)
    handler.handle(node)

    node.publish_velocity.assert_called_with(0.0, 0.0)
    node.fail.assert_not_called()

    if reached:
        node.mission_logger.record_waypoint.assert_called_once()
        assert node.state == FlightState.LANDING
    else:
        node.mission_logger.record_waypoint.assert_not_called()
        assert node.state == FlightState.REPLANNING
