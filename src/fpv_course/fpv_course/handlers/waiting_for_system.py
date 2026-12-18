from typing import TYPE_CHECKING

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


class WaitingForSystemHandler(FlightStateHandler):
    def handle(self, node: "FlightTestNode") -> None:
        if node.status is None:
            return

        if node.pose is None:
            return

        if node.map_msg is None:
            return

        if node.scan is None:
            return

        if node.odometry is None:
            return

        if not node.services_ready():
            return

        node.get_logger().info("All required data and services are available")
        node.state = FlightState.PREARM_CHECK
