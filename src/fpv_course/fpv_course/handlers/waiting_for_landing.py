from typing import TYPE_CHECKING

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


class WaitingForLandingHandler(FlightStateHandler):
    def handle(self, node: "FlightTestNode") -> None:
        if node.status is None:
            return

        if node.status.flying or node.status.armed:
            return

        node.get_logger().info("Landing completed")

        if (
            node.mission_failed
            or node.mission is None
            or not node.mission.is_finished()
        ):
            node.get_logger().error("Mission failed")
            node.state = FlightState.ERROR
        else:
            node.get_logger().info("Mission completed successfully")
            node.state = FlightState.FINISHED
