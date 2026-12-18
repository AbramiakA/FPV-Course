import time
from typing import TYPE_CHECKING

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


class WaitingForAltitudeHandler(FlightStateHandler):
    def handle(self, node: "FlightTestNode") -> None:
        if node.status is None or not node.status.armed:
            node.fail("Drone disarmed unexpectedly during flight")
            return

        if node.pose is None:
            return

        altitude = node.pose.pose.position.z

        if abs(altitude - node.TAKEOFF_ALTITUDE) > node.altitude_tolerance:
            node.hover_started_at = None
            return

        if node.hover_started_at is None:
            node.hover_started_at = time.monotonic()
            node.get_logger().info("Target altitude reached")

        elapsed = time.monotonic() - node.hover_started_at

        if elapsed >= node.stabilization_time:
            node.get_logger().info("Stabilization completed")
            node.state = FlightState.PLANNING
