import time
from functools import partial
from typing import TYPE_CHECKING

from std_srvs.srv import Trigger

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


class PrearmCheckHandler(FlightStateHandler):
    def __init__(self):
        self.next_check_at = 0.0

    def handle(self, node: "FlightTestNode") -> None:
        if node.request_in_progress:
            return

        if time.monotonic() < self.next_check_at:
            return

        self.call_prearm_check(node)

    def call_prearm_check(self, node: "FlightTestNode") -> None:
        node.request_in_progress = True

        self.next_check_at = (
            time.monotonic() + node.prearm_retry_interval
        )

        request = Trigger.Request()
        future = node.prearm_client.call_async(request)
        future.add_done_callback(partial(self.prearm_callback, node))

        node.get_logger().debug("Running pre-arm check")

    def prearm_callback(self, node: "FlightTestNode", future) -> None:
        if node.state != FlightState.PREARM_CHECK:
            return

        node.request_in_progress = False

        try:
            response = future.result()
        except Exception as error:
            node.fail(f"Pre-arm service failed: {error}")
            return

        if not response.success:
            node.get_logger().warn(
                f"Waiting for vehicle readiness: {response.message}",
                throttle_duration_sec=10.0
            )
            return

        node.get_logger().info(f"Pre-arm check passed: {response.message}")
        node.state = FlightState.SETTING_GUIDED
