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
        self.waiting_map = None
        self.stopped_since_ns = None
        self.sim_started_ns = None
        self.last_attempt_map = None
        self.last_attempt_start = None

    def handle(self, node: "FlightTestNode") -> None:
        node.publish_velocity(0.0, 0.0)

        if node.status is None or not node.status.armed:
            node.fail("Drone disarmed unexpectedly")
            return

        if not node.sensors_ready():
            self.stopped_since_ns = None
            return

        sim_now = node.get_clock().now().nanoseconds

        if (
            self.episode != node.replan_started_at
            or self.sim_started_ns is None
        ):
            self.episode = node.replan_started_at
            self.sim_started_ns = sim_now
            self.last_attempt_map = None
            self.last_attempt_start = None
            self.waiting_map = node.replan_map
            self.stopped_since_ns = None

            node.get_logger().info(
                "Braking before replanning"
            )

        elapsed = (sim_now - self.sim_started_ns) / 1e9

        if elapsed < 0:
            node.fail("Simulation clock reset")
            return

        if elapsed >= node.replan_timeout:
            node.fail(
                "Replanning timeout in simulation time"
            )
            return

        if node.odometry is None:
            self.stopped_since_ns = None
            return

        velocity = node.odometry.twist.twist.linear
        speed = math.hypot(velocity.x, velocity.y)

        if not math.isfinite(speed) or speed > node.stop_speed:
            self.stopped_since_ns = None
            return

        if self.stopped_since_ns is None:
            self.stopped_since_ns = sim_now
            return

        if sim_now - self.stopped_since_ns < int(node.stop_hold * 1e9):
            return

        start = node.current_map_position()
        target = node.mission.current_target()

        if (
            node.map_msg is None
            or start is None
            or target is None
        ):
            return

        if node.map_msg is self.waiting_map:
            if not node.remaining_path_blocked(start):
                return

        self.waiting_map = None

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
            f"elapsed={elapsed:.2f}s, speed={speed:.3f} m/s"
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

        node.get_logger().info(
            f"New path planned: {len(path)} points"
        )

        node.state = FlightState.FOLLOWING_PATH
