import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import rclpy

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformException

from fpv_course.flight_test_node import FlightTestNode
from fpv_course.flight_state import FlightState
from fpv_course.main import run_startup_check


@pytest.fixture
def node():
    rclpy.init(args=[])
    n = FlightTestNode()

    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown()


def mark_all_sensors(node):
    for name in ("scan", "odometry", "status", "pose", "map"):
        node.mark_sensor_received(name)

    node.scan = LaserScan()
    node.scan.header.frame_id = "base_scan"
    node.tf_buffer.can_transform = Mock(return_value=True)


def test_sensor_readiness(node):
    assert not node.sensors_ready()

    mark_all_sensors(node)
    assert node.sensors_ready()

    node.scan_received_at = (
        time.monotonic() - node.sensor_timeout - 1
    )

    assert not node.sensors_ready()


def test_sensor_stop_and_recovery(node):
    node.state = FlightState.FOLLOWING_PATH
    node.publish_velocity = Mock()

    assert not node.sensor_watchdog()
    node.publish_velocity.assert_called_with(0.0, 0.0)

    assert node.sensor_hold_started_at is not None

    mark_all_sensors(node)

    assert node.sensor_watchdog()
    assert node.sensor_hold_started_at is None


def test_sensor_timeout(node):
    node.state = FlightState.FOLLOWING_PATH
    node.status = SimpleNamespace(armed=True)
    node.publish_velocity = Mock()

    node.sensor_hold_started_at = (
        time.monotonic() - node.sensor_recovery_timeout - 1
    )

    assert not node.sensor_watchdog()
    assert node.mission_failed
    assert node.state == FlightState.LANDING


@pytest.mark.parametrize("armed", [True, False])
def test_safe_failure(node, armed):
    node.state = FlightState.FOLLOWING_PATH
    node.status = SimpleNamespace(armed=armed)
    node.publish_velocity = Mock()
    node.request_in_progress = True

    node.fail("Test failure")

    assert node.mission_failed
    assert not node.request_in_progress

    node.publish_velocity.assert_called_once_with(0.0, 0.0)

    expected = (
        FlightState.LANDING if armed else FlightState.ERROR
    )

    assert node.state == expected


def test_lidar_obstacle(node):
    transform = TransformStamped()
    transform.transform.rotation.w = 1.0

    node.tf_buffer.lookup_transform = Mock(
        return_value=transform
    )

    scan = LaserScan()
    scan.header.frame_id = "base_scan"
    scan.angle_min = 0.0
    scan.angle_increment = 0.1
    scan.range_min = 0.1
    scan.range_max = 10.0

    scan.ranges = [0.4]
    node.scan_callback(scan)

    assert node.obstacle_ahead((0, 0), (1, 0))

    scan.ranges = [0.8]
    node.scan_callback(scan)

    assert node.obstacle_ahead((0, 0), (1, 0))

    assert not node.obstacle_ahead((0, 0), (0.5, 0))

    scan.ranges = [1.3]
    node.scan_callback(scan)

    assert not node.obstacle_ahead((0, 0), (2, 0))


def test_map_update(node):
    grid = OccupancyGrid()
    grid.info.width = 20
    grid.info.height = 20
    grid.info.resolution = 1.0
    grid.info.origin.position.x = -10.0
    grid.info.origin.position.y = -10.0
    grid.data = [0] * 400

    node.path = [(0.5, 0.5), (2.5, 0.5)]
    node.path_index = 1

    node.map_callback(grid)

    assert not node.remaining_path_blocked((0.5, 0.5))

    updated = OccupancyGrid()
    updated.info = grid.info

    data = [0] * 400
    data[10 * 20 + 11] = 100
    updated.data = data

    node.map_callback(updated)

    assert node.remaining_path_blocked((0.5, 0.5))


def test_missing_transform(node):
    node.tf_buffer.lookup_transform = Mock(
        side_effect=TransformException("No transform")
    )

    assert node.current_map_position() is None

    node.velocity_pub = Mock()
    node.publish_velocity(0.5, 0.0)

    message = node.velocity_pub.publish.call_args.args[0]

    assert message.twist.linear.x == 0.0
    assert message.twist.linear.y == 0.0


def test_map_timeout(node):
    mark_all_sensors(node)

    node.map_received_at = (
        time.monotonic() - node.map_wall_timeout - 1
    )

    assert not node.sensors_ready()


def test_missing_tf_watchdog(node):
    mark_all_sensors(node)

    node.state = FlightState.FOLLOWING_PATH
    node.tf_buffer.can_transform = Mock(return_value=False)
    node.publish_velocity = Mock()

    assert not node.sensor_watchdog()
    node.publish_velocity.assert_called_with(0.0, 0.0)


def test_startup_check_ready(node, monkeypatch):
    def ready(*args, **kwargs):
        node.state = FlightState.PREARM_CHECK

    spin = Mock(side_effect=ready)

    monkeypatch.setattr(rclpy, "spin_once", spin)

    assert run_startup_check(node, 1.0, 0.1) == 0
    spin.assert_called_once()


def test_startup_check_timeout(node):
    assert run_startup_check(node, 0.0, 0.1) == 1


@pytest.mark.parametrize("name,value", [
    ("max_speed", 0.2),
    ("max_speed", 1.1),
    ("clearance", 0.2)
])
def test_invalid_parameters(node, name, value):
    setattr(node, name, value)

    offsets_x, offsets_y = zip(*node.offsets)

    with pytest.raises(ValueError):
        node.validate_parameters(offsets_x, offsets_y)
