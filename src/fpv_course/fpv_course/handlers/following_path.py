import math
import time
from typing import TYPE_CHECKING

from ..flight_state import FlightState
from ..path_follower import (
    calculate_velocity,
    distance_to_target
)

from ..grid_map import (
    world_to_grid,
    is_inside,
    get_cell
)

from ..planner import line_is_free
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


class FollowingPathHandler(FlightStateHandler):
    def __init__(self):
        self.last_block_position = None
        self.repeated_blocks = 0

    def clearance_speed(self, node, position):
        data, width, height, ox, oy, resolution = (
            node.planning_grid
        )

        col, row = world_to_grid(
            *position, ox, oy, resolution
        )

        if not is_inside(col, row, width, height):
            return 0.0

        if get_cell(data, col, row, width) == 100:
            return 0.0

        braking_time = 0.8

        radius = math.ceil(
            (node.max_speed * braking_time + resolution)
            / resolution
        )

        nearest = math.inf

        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                x = col + dx
                y = row + dy

                blocked = (
                    not is_inside(x, y, width, height)
                    or get_cell(data, x, y, width) == 100
                )

                if blocked:
                    distance = (
                        math.hypot(dx, dy) * resolution
                    )

                    nearest = min(nearest, distance)

        if math.isinf(nearest):
            return node.max_speed

        available = max(
            0.0, nearest - resolution / 2
        )

        return min(
            node.max_speed,
            available / braking_time
        )

    def can_skip_point(self, node, position):
        data, width, height, ox, oy, resolution = (
            node.planning_grid
        )

        next_target = node.path[node.path_index + 1]

        start_cell = world_to_grid(
            *position, ox, oy, resolution
        )

        target_cell = world_to_grid(
            *next_target, ox, oy, resolution
        )

        return line_is_free(
            data, width, height,
            start_cell, target_cell
        )

    def handle(self, node: "FlightTestNode") -> None:
        if not node.sensors_ready():
            node.publish_velocity(0.0, 0.0)
            return

        if not node.status.armed:
            node.fail("Drone disarmed unexpectedly")
            return

        position = node.current_map_position()

        if position is None:
            node.publish_velocity(0.0, 0.0)
            return

        if not node.path or node.path_index >= len(node.path):
            node.fail("Invalid path")
            return

        map_blocked = node.remaining_path_blocked(position)




        if (
            map_blocked
            and node.path_index == 1
            and distance_to_target(position, node.path[0])
                <= node.path_tolerance
        ):
            node.path_index = 0

            if node.remaining_path_blocked(position):
                node.path_index = 1
            else:
                map_blocked = False
                node.get_logger().info(
                    "Using first path cell after position drift"
                )

        target = node.path[node.path_index]
        error = distance_to_target(position, target)

        speed_limit = (
            0.0 if map_blocked
            else self.clearance_speed(node, position)
        )

        is_last_point = (
            node.path_index == len(node.path) - 1
        )

        if is_last_point:
            tolerance = 0.04

        elif speed_limit < node.max_speed:
            tolerance = min(
                node.path_tolerance,
                node.planning_grid[5] / 2
            )

        else:
            tolerance = node.path_tolerance

        if not map_blocked and error <= tolerance:
            if is_last_point:
                node.publish_velocity(0.0, 0.0)

                goal = node.mission.current_target()

                goal_error = distance_to_target(
                    position, goal
                )

                if goal_error > node.waypoint_tolerance:
                    node.fail("Waypoint tolerance exceeded")
                    return

                node.mission_logger.record_waypoint(goal_error)

                node.get_logger().info(
                    f"Waypoint reached, "
                    f"error: {goal_error:.3f} m"
                )

                self.last_block_position = None
                self.repeated_blocks = 0

                node.mission.next_target()

                if node.mission.is_finished():
                    node.state = FlightState.LANDING
                else:
                    node.state = FlightState.PLANNING

                return

            if self.can_skip_point(node, position):
                node.publish_velocity(0.0, 0.0)
                node.path_index += 1
                return

            tolerance = 0.01

            if error <= tolerance:
                map_blocked = True

        lidar_blocked = node.obstacle_ahead(
            position, target
        )

        if lidar_blocked or map_blocked:
            node.publish_velocity(0.0, 0.0)

            if (
                self.last_block_position is None
                or distance_to_target(
                    position, self.last_block_position
                ) > 0.15
            ):
                self.last_block_position = position
                self.repeated_blocks = 1

            else:
                self.repeated_blocks += 1

            node.get_logger().warn(
                f"Blocked: LiDAR={lidar_blocked}, "
                f"Map={map_blocked}, "
                f"Position={position}, "
                f"Target={target}, "
                f"Repeated={self.repeated_blocks}"
            )

            if self.repeated_blocks >= 3:
                node.fail(
                    "Repeated replanning without progress"
                )
                return

            node.replan_map = node.map_msg
            node.replan_started_at = time.monotonic()
            node.state = FlightState.REPLANNING
            return

        vx, vy = calculate_velocity(
            position,
            target,
            speed_limit,
            tolerance,
            node.kp
        )

        node.publish_velocity(vx, vy)
