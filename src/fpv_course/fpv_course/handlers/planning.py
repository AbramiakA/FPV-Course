import time
from typing import TYPE_CHECKING

from ..flight_state import FlightState
from ..planner import plan_route
from ..path_follower import distance_to_target
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


def create_route(node, start, target, replan=False):
    started = time.perf_counter()
    info = node.map_msg.info
    stats = {}

    path = plan_route(
        node.map_msg.data,
        info.width,
        info.height,
        info.origin.position.x,
        info.origin.position.y,
        info.resolution,
        start,
        target,
        node.clearance,
        stats,
        waypoint_tolerance=node.waypoint_tolerance,
        goal_tracking_tolerance=node.goal_tracking_tolerance,
        buffer_cost_ratio=node.buffer_cost_ratio,
        preferred_clearance_extra=node.preferred_clearance_extra,
        transit_radius=node.transit_radius,
        goal_margin=node.goal_margin,
        unknown_cell_cost=node.unknown_cell_cost
    )

    if path:
        node.publish_path(path)

    elapsed_ms = (time.perf_counter() - started) * 1000

    node.mission_logger.record_plan(
        path,
        elapsed_ms if path else 0.0,
        stats["expanded_cells"],
        stats["straight_moves"],
        stats["diagonal_moves"],
        stats["turns"],
        replan=replan and bool(path)
    )

    if path:
        endpoint_error = distance_to_target(
            path[-1], target
        )

        node.get_logger().info(
            f"Requested goal: {target}, "
            f"Planned endpoint: {path[-1]}, "
            f"Endpoint offset: {endpoint_error:.3f} m"
        )

    return path


class PlanningHandler(FlightStateHandler):
    def handle(self, node: "FlightTestNode") -> None:
        node.publish_velocity(0.0, 0.0)

        if not node.sensors_ready():
            node.fail("Sensor data timeout")
            return

        start = node.current_map_position()
        target = node.mission.current_target()

        if start is None or node.map_msg is None:
            return

        if target is None:
            node.state = FlightState.LANDING
            return

        path = create_route(node, start, target)

        if not path:
            node.fail("Could not find a safe path")
            return

        node.path = path
        node.path_index = 1 if len(path) > 1 else 0

        node.get_logger().info(
            f"Path planned: {len(path)} points"
        )

        node.state = FlightState.FOLLOWING_PATH
