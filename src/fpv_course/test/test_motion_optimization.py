import pytest
from unittest.mock import Mock

from fpv_course.flight_state import FlightState
from fpv_course.handlers.following_path import FollowingPathHandler


@pytest.mark.parametrize(
    "clear, blocked, limit, index, velocity",
    [
        (True, False, 0.5, 2, 0.5),
        (False, False, 0.5, 1, 0.15),
        (True, True, 0.5, 2, 0.0),
        (True, False, 0.2, 1, 0.15),
    ],
)
def test_safe_lookahead(clear, blocked, limit, index, velocity):
    node = Mock()
    node.sensors_ready.return_value = True
    node.status.armed = True
    node.current_map_position.return_value = (0.0, 0.0)
    node.remaining_path_blocked.return_value = False

    node.state = FlightState.FOLLOWING_PATH
    node.path = [(0.0, 0.0), (0.15, 0.0), (1.0, 0.0)]
    node.path_index = 1

    node.max_speed = 0.5
    node.kp = 0.5
    node.transit_kp = 1.0
    node.transit_lookahead = 0.2
    node.path_tolerance = 0.1
    node.goal_tracking_tolerance = 0.04
    node.waypoint_tolerance = 0.2
    node.close_path_tolerance = 0.01
    node.repeat_block_distance = 0.15
    node.max_repeated_blocks = 3

    node.planning_grid = ([], 1, 1, 0, 0, 0.05)
    node.mission.current_target.return_value = (1.0, 0.0)
    node.obstacle_ahead.return_value = blocked

    handler = FollowingPathHandler()
    handler.clearance_speed = Mock(return_value=limit)
    handler.can_skip_point = Mock(return_value=clear)

    handler.handle(node)

    assert node.path_index == index
    node.publish_velocity.assert_called_once()

    vx, vy = node.publish_velocity.call_args.args
    assert vx == pytest.approx(velocity)
    assert vy == pytest.approx(0.0)

    node.fail.assert_not_called()

    if blocked:
        assert node.state == FlightState.REPLANNING
    else:
        assert node.state == FlightState.FOLLOWING_PATH
