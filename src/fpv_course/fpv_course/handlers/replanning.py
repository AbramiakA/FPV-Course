import math
from typing import TYPE_CHECKING

from ..flight_state import FlightState
from .handler import FlightStateHandler
from .planning import create_route

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


class ReplanningHandler(FlightStateHandler):
    def __init__(self):
        self.episode = None
        self.sim_started_ns = None
        self.last_attempt_map = None
        self.last_attempt_start = None

    def handle(self, node: "FlightTestNode") -> None:
        node.publish_velocity(0.0, 0.0)

        if node.status is None or not node.status.armed:
            node.fail("Drone disarmed unexpectedly")
            return

        if not node.sensors_ready():
            return

        start = node.current_map_position()
        target = node.mission.current_target()

        sim_now = node.get_clock().now().nanoseconds


        if self.episode != node.replan_started_at:
            self.episode = node.replan_started_at
            self.sim_started_ns = sim_now
            self.last_attempt_map = None
            self.last_attempt_start = None

            if (
                start is not None
                and node.map_msg is not None
                and node.map_msg is node.replan_map
            ):
                if node.remaining_path_blocked(start):
                    node.get_logger().info(
                        "Replanning using current map"
                    )
                else:

                    self.last_attempt_map = node.map_msg
                    self.last_attempt_start = start

                    node.get_logger().info(
                        "Waiting for updated SLAM map"
                    )

        elapsed = (
            sim_now - self.sim_started_ns
        ) / 1e9

        if elapsed < 0:
            node.fail("Simulation clock reset")
            return

        if elapsed >= node.replan_timeout:
            node.fail(
                "Replanning timeout in simulation time"
            )
            return

        if (
            node.map_msg is None
            or start is None
            or target is None
        ):
            return


        if (
            node.map_msg is self.last_attempt_map
            and self.last_attempt_start is not None
        ):
            movement = math.dist(
                start, self.last_attempt_start
            )

            if movement < node.map_msg.info.resolution:
                return

        self.last_attempt_map = node.map_msg
        self.last_attempt_start = start

        node.replan_map = node.map_msg

        node.get_logger().info(
            f"Replanning attempt: "
            f"start={start}, "
            f"elapsed={elapsed:.2f}s"
        )

        path = create_route(
            node,
            start,
            target,
            replan=True
        )

        if not path:
            node.get_logger().warn(
                "No safe path on current map"
            )
            return

        node.path = path
        node.path_index = 1 if len(path) > 1 else 0

        node.publish_path(path)

        node.get_logger().info(
            f"New path planned: {len(path)} points"
        )

        node.state = FlightState.FOLLOWING_PATH