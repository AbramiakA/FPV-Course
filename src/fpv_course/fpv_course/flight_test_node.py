import math
import time

from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import (
    qos_profile_sensor_data,
    QoSProfile,
    DurabilityPolicy
)
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, TransformException
from std_srvs.srv import Trigger

from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff

from .flight_state import FlightState
from .handlers import HANDLERS
from .mission_manager import MissionManager, calculate_waypoints
from .logger import MissionLogger

from .grid_map import (
    extend_map,
    inflate_obstacles,
    world_to_grid
)

from .safety_monitor import (
    path_obstacle_ahead,
    minimum_distance,
    path_is_blocked,
    forward_distance,
    sensor_is_stale
)


class FlightTestNode(Node):
    GUIDED_MODE = 4
    LAND_MODE = 9
    TAKEOFF_ALTITUDE = 2.0

    def __init__(self):
        super().__init__("flight_test")

        self.state = FlightState.WAITING_FOR_SYSTEM
        self.request_in_progress = False
        self._handlers = HANDLERS

        self.status = None
        self.pose = None
        self.map_msg = None
        self.scan = None
        self.odometry = None
        self.hover_started_at = None

        self.map_received_at = None
        self.scan_received_at = None
        self.odometry_received_at = None
        self.status_received_at = None
        self.pose_received_at = None

        self.sensor_sim_times = {}
        self.sensor_hold_started_at = None

        self.TAKEOFF_ALTITUDE = self.declare_parameter(
            "takeoff_altitude", 2.0
        ).value

        self.max_speed = self.declare_parameter(
            "max_speed", 0.5
        ).value

        self.clearance = self.declare_parameter(
            "clearance", 0.5
        ).value

        self.buffer_cost_ratio = self.declare_parameter(
            "buffer_cost_ratio", 1.25
        ).value

        self.waypoint_tolerance = self.declare_parameter(
            "waypoint_tolerance", 0.2
        ).value

        self.path_tolerance = self.declare_parameter(
            "path_tolerance", 0.1
        ).value

        self.stop_distance = self.declare_parameter(
            "stop_distance", 0.6
        ).value

        self.kp = self.declare_parameter(
            "kp", 0.5
        ).value

        self.transit_kp = self.declare_parameter(
            "transit_kp", 1.0
        ).value

        self.transit_lookahead = self.declare_parameter(
            "transit_lookahead", 0.2
        ).value

        self.replan_timeout = self.declare_parameter(
            "replan_timeout", 30.0
        ).value

        self.sensor_timeout = self.declare_parameter(
            "sensor_timeout", 3.0
        ).value

        self.status_wall_timeout = self.declare_parameter(
            "status_wall_timeout", 10.0
        ).value

        self.sensor_recovery_timeout = self.declare_parameter(
            "sensor_recovery_timeout", 10.0
        ).value

        self.prearm_retry_interval = self.declare_parameter(
            "prearm_retry_interval", 2.0
        ).value

        self.map_timeout = self.declare_parameter(
            "map_timeout", 30.0
        ).value

        self.map_wall_timeout = self.declare_parameter(
            "map_wall_timeout", 180.0
        ).value

        self.mission_timeout = self.declare_parameter(
            "mission_timeout", 900.0
        ).value

        self.goal_tracking_tolerance = self.declare_parameter(
            "goal_tracking_tolerance", 0.04
        ).value

        self.close_path_tolerance = self.declare_parameter(
            "close_path_tolerance", 0.01
        ).value

        self.braking_time = self.declare_parameter(
            "braking_time", 0.8
        ).value

        self.repeat_block_distance = self.declare_parameter(
            "repeat_block_distance", 0.15
        ).value

        self.max_repeated_blocks = self.declare_parameter(
            "max_repeated_blocks", 3
        ).value

        self.altitude_tolerance = self.declare_parameter(
            "altitude_tolerance", 0.1
        ).value

        self.stabilization_time = self.declare_parameter(
            "stabilization_time", 3.0
        ).value

        self.preferred_clearance_extra = self.declare_parameter(
            "preferred_clearance_extra", 0.35
        ).value

        self.transit_radius = self.declare_parameter(
            "transit_radius", 0.75
        ).value

        self.goal_margin = self.declare_parameter(
            "goal_margin", 0.01
        ).value

        self.unknown_cell_cost = self.declare_parameter(
            "unknown_cell_cost", 2
        ).value

        offsets_x = self.declare_parameter(
            "offsets_x", [4.6, 6.4, 8.2, 6.4, 4.6]
        ).value

        offsets_y = self.declare_parameter(
            "offsets_y", [0.8, 1.4, 0.5, -0.4, -1.4]
        ).value

        self.stop_speed = self.declare_parameter("stop_speed", 0.08).value
        self.stop_hold = self.declare_parameter("stop_hold", 0.4).value
        self.drift_timeout = self.declare_parameter("drift_timeout", 5.0).value
        self.validate_parameters(offsets_x, offsets_y)

        self.offsets = list(zip(offsets_x, offsets_y))

        self.mission = None
        self.path = []
        self.path_index = 0

        self.replan_map = None
        self.replan_started_at = None

        self.mission_failed = False
        self.mission_logger = MissionLogger()

        self.checked_map = None
        self.planning_grid = None

        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        self.status_subscription = self.create_subscription(
            Status,
            "/ap/v1/status",
            self.status_callback,
            10
        )

        self.pose_subscription = self.create_subscription(
            PoseStamped,
            "/ap/v1/pose/filtered",
            self.pose_callback,
            qos_profile_sensor_data
        )

        self.map_subscription = self.create_subscription(
            OccupancyGrid,
            "/map",
            self.map_callback,
            QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL
            )
        )

        self.scan_subscription = self.create_subscription(
            LaserScan,
            "/scan",
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.odometry_subscription = self.create_subscription(
            Odometry,
            "/odometry",
            self.odometry_callback,
            qos_profile_sensor_data
        )

        self.velocity_pub = self.create_publisher(
            TwistStamped,
            "/ap/v1/cmd_vel",
            qos_profile_sensor_data
        )

        self.path_pub = self.create_publisher(
            Path,
            "/planned_path",
            10
        )

        self.prearm_client = self.create_client(
            Trigger,
            "/ap/v1/prearm_check"
        )

        self.mode_client = self.create_client(
            ModeSwitch,
            "/ap/v1/mode_switch"
        )

        self.arm_client = self.create_client(
            ArmMotors,
            "/ap/v1/arm_motors"
        )

        self.takeoff_client = self.create_client(
            Takeoff,
            "/ap/v1/experimental/takeoff"
        )

        self.timer = self.create_timer(
            0.2, self.control_loop
        )

        self.watchdog_clock = Clock(
            clock_type=ClockType.STEADY_TIME
        )

        self.watchdog_timer = self.create_timer(
            0.25,
            self.sensor_watchdog,
            clock=self.watchdog_clock
        )

        self.get_logger().info("Mission node started")

    def validate_parameters(self, offsets_x, offsets_y):
        positive = (
            "TAKEOFF_ALTITUDE",
            "max_speed",
            "clearance",
            "waypoint_tolerance",
            "path_tolerance",
            "stop_distance",
            "kp",
            "transit_kp",
            "transit_lookahead",
            "replan_timeout",
            "sensor_timeout",
            "status_wall_timeout",
            "sensor_recovery_timeout",
            "prearm_retry_interval",
            "map_timeout",
            "map_wall_timeout",
            "mission_timeout",
            "goal_tracking_tolerance",
            "close_path_tolerance",
            "stop_speed",
            "stop_hold",
            "drift_timeout",
            "braking_time",
            "repeat_block_distance",
            "altitude_tolerance",
            "stabilization_time",
            "transit_radius"
        )

        for name in positive:
            value = getattr(self, name)

            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"Invalid parameter: {name}")

        if not 0.3 <= self.max_speed <= 1.0:
            raise ValueError("Speed must be between 0.3 and 1.0 m/s")

        if self.clearance < 0.3:
            raise ValueError("Clearance must be at least 0.3 m")

        if (
            not math.isfinite(self.buffer_cost_ratio)
            or self.buffer_cost_ratio < 1.0
        ):
            raise ValueError("Invalid buffer_cost_ratio")

        for name in ("preferred_clearance_extra", "goal_margin"):
            value = getattr(self, name)

            if not math.isfinite(value) or value < 0:
                raise ValueError(f"Invalid parameter: {name}")

        if self.unknown_cell_cost < 2:
            raise ValueError("Invalid unknown_cell_cost")

        if self.max_repeated_blocks < 1:
            raise ValueError("Invalid max_repeated_blocks")

        if (
            self.goal_tracking_tolerance + self.goal_margin
            >= self.waypoint_tolerance
        ):
            raise ValueError("Invalid waypoint tolerances")

        if self.close_path_tolerance > self.path_tolerance:
            raise ValueError("Invalid path tolerances")

        if len(offsets_x) != len(offsets_y) or len(offsets_x) < 4:
            raise ValueError("Route must contain at least four points")

        if not all(
            math.isfinite(value)
            for value in list(offsets_x) + list(offsets_y)
        ):
            raise ValueError("Invalid waypoint coordinates")

    def mark_sensor_received(self, name):
        setattr(
            self,
            f"{name}_received_at",
            time.monotonic()
        )

        self.sensor_sim_times[name] = (
            self.get_clock().now().nanoseconds / 1e9
        )

    def status_callback(self, message):
        self.status = message
        self.mark_sensor_received("status")

    def pose_callback(self, message):
        self.pose = message
        self.mark_sensor_received("pose")

    def map_callback(self, message):
        self.map_msg = message
        self.mark_sensor_received("map")

    def scan_callback(self, message):
        self.scan = message
        self.mark_sensor_received("scan")

        if self.status is not None and self.status.flying:
            distance = minimum_distance(
                message.ranges,
                message.range_min,
                message.range_max
            )

            self.mission_logger.record_lidar(distance)

    def odometry_callback(self, message):
        self.odometry = message
        self.mark_sensor_received("odometry")

        if self.status is not None and self.status.flying:
            position = message.pose.pose.position

            self.mission_logger.record_position(
                (position.x, position.y)
            )

    def services_ready(self):
        return (
            self.prearm_client.service_is_ready()
            and self.mode_client.service_is_ready()
            and self.arm_client.service_is_ready()
            and self.takeoff_client.service_is_ready()
        )

    def stale_sensors(self):
        now = time.monotonic()

        sim_now = (
            self.get_clock().now().nanoseconds / 1e9
        )

        stale = []

        for name in ("scan", "odometry", "status", "pose", "map"):
            stamp = getattr(
                self, f"{name}_received_at"
            )

            sim_stamp = self.sensor_sim_times.get(name)

            if stamp is None or sim_stamp is None:
                stale.append(f"{name}: no data")
                continue

            wall_age = now - stamp
            sim_age = sim_now - sim_stamp

            if name == "map":
                wall_limit = self.map_wall_timeout
            elif name == "status":
                wall_limit = self.status_wall_timeout
            else:
                wall_limit = self.sensor_timeout

            sim_limit = (
                self.map_timeout if name == "map"
                else self.sensor_timeout
            )

            if sensor_is_stale(
                wall_age, sim_age,
                sim_limit, wall_limit
            ):
                stale.append(
                    f"{name}: "
                    f"wall={wall_age:.2f}s, "
                    f"sim={sim_age:.2f}s"
                )

        if not stale and self.scan is not None:
            transforms = (
                ("map", "base_link"),
                ("odom", "map"),
                ("map", self.scan.header.frame_id)
            )

            for target, source in transforms:
                if not self.tf_buffer.can_transform(
                    target, source, Time()
                ):
                    stale.append(f"TF: {source} -> {target}")

        return stale

    def sensors_ready(self):
        return not self.stale_sensors()

    def sensor_watchdog(self):
        active_states = (
            FlightState.PLANNING,
            FlightState.FOLLOWING_PATH,
            FlightState.REPLANNING
        )

        if self.state not in active_states:
            self.sensor_hold_started_at = None
            return True

        stale = self.stale_sensors()

        if not stale:
            if self.sensor_hold_started_at is not None:
                elapsed = (
                    time.monotonic()
                    - self.sensor_hold_started_at
                )

                self.get_logger().info(
                    f"Sensor data recovered after "
                    f"{elapsed:.2f}s"
                )

                self.sensor_hold_started_at = None

            return True

        self.publish_velocity(0.0, 0.0)

        now = time.monotonic()

        if self.sensor_hold_started_at is None:
            self.sensor_hold_started_at = now

            self.get_logger().warn(
                "Sensor hold: " + "; ".join(stale)
            )

        elapsed = now - self.sensor_hold_started_at

        if elapsed >= self.sensor_recovery_timeout:
            self.fail(
                "Sensor recovery timeout: "
                + "; ".join(stale)
            )

        return False

    def current_map_position(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                "map", "base_link", Time()
            )

            position = transform.transform.translation

            return position.x, position.y

        except TransformException:
            return None

    def initialize_mission(self):
        position = self.current_map_position()

        if position is None:
            return False

        waypoints = calculate_waypoints(
            position, self.offsets
        )

        self.mission = MissionManager(waypoints)

        self.get_logger().info(
            f"Mission waypoints: {waypoints}"
        )

        return True

    def publish_velocity(self, vx, vy):
        message = TwistStamped()

        message.header.stamp = (
            self.get_clock().now().to_msg()
        )

        message.header.frame_id = "map"

        if vx != 0.0 or vy != 0.0:
            try:
                transform = self.tf_buffer.lookup_transform(
                    "odom", "map", Time()
                )

                q = transform.transform.rotation

                yaw = math.atan2(
                    2 * (q.w * q.z + q.x * q.y),
                    1 - 2 * (q.y**2 + q.z**2)
                )

                vx, vy = (
                    vx * math.cos(yaw) - vy * math.sin(yaw),
                    vx * math.sin(yaw) + vy * math.cos(yaw)
                )

            except TransformException:
                vx, vy = 0.0, 0.0

        message.twist.linear.x = float(vx)
        message.twist.linear.y = float(vy)
        message.twist.linear.z = 0.0

        self.velocity_pub.publish(message)

    def publish_path(self, path):
        message = Path()
        message.header.frame_id = "map"

        message.header.stamp = (
            self.get_clock().now().to_msg()
        )

        for x, y in path:
            pose = PoseStamped()
            pose.header = message.header

            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0

            message.poses.append(pose)

        self.path_pub.publish(message)

    def remaining_path_blocked(self, position):
        if self.map_msg is None:
            return True

        if self.checked_map is not self.map_msg:
            info = self.map_msg.info

            data, width, height, ox, oy = extend_map(
                self.map_msg.data,
                info.width,
                info.height,
                info.origin.position.x,
                info.origin.position.y,
                info.resolution,
                -10, 10, -10, 10
            )

            data = inflate_obstacles(
                data,
                width,
                height,
                info.resolution,
                self.clearance
            )

            self.planning_grid = (
                data, width, height,
                ox, oy, info.resolution
            )

            self.checked_map = self.map_msg

        data, width, height, ox, oy, resolution = (
            self.planning_grid
        )

        remaining = (
            [position] + self.path[self.path_index:]
        )

        cells = [
            world_to_grid(x, y, ox, oy, resolution)
            for x, y in remaining
        ]

        for i in range(len(cells) - 1):
            segment = cells[i:i + 2]

            if path_is_blocked(
                segment, data, width, height
            ):
                self.get_logger().warn(
                    f"Blocked segment {i}: "
                    f"{remaining[i]} -> "
                    f"{remaining[i + 1]}"
                )

                return True

        return False

    def obstacle_ahead(self, position, target):
        if self.scan is None:
            return True

        try:
            transform = self.tf_buffer.lookup_transform(
                "map", self.scan.header.frame_id, Time()
            )

            q = transform.transform.rotation

            yaw = math.atan2(
                2 * (q.w * q.z + q.x * q.y),
                1 - 2 * (q.y**2 + q.z**2)
            )

        except TransformException:
            return True

        direction = math.atan2(
            target[1] - position[1],
            target[0] - position[0]
        )

        distance = forward_distance(
            self.scan, direction, yaw
        )

        if distance is None or distance <= self.stop_distance:
            return True

        lookahead = min(
            math.dist(position, target),
            self.stop_distance
            + self.max_speed * self.braking_time
            + 0.15
        )

        return path_obstacle_ahead(
            self.scan, direction, yaw, lookahead
        )

    def control_loop(self):
        if self.state == FlightState.WAITING_FOR_SYSTEM:
            if any(value is None for value in (
                self.status,
                self.pose,
                self.map_msg,
                self.scan,
                self.odometry
            )):
                return

            if not self.sensors_ready():
                return

            if not self.services_ready():
                return

            if not self.tf_buffer.can_transform(
                "map", self.scan.header.frame_id, Time()
            ):
                return

            if self.mission is None:
                if not self.initialize_mission():
                    return

        if not self.sensor_watchdog():
            return

        handler = self._handlers.get(self.state)

        if handler is not None:
            handler.handle(self)

    def call_mode_switch(self, mode, callback):
        self.request_in_progress = True

        request = ModeSwitch.Request()
        request.mode = mode

        future = self.mode_client.call_async(request)
        future.add_done_callback(callback)

        self.get_logger().info(
            f"Requesting flight mode {mode}"
        )

    def fail(self, message):
        self.get_logger().error(message)

        self.mission_failed = True
        self.request_in_progress = False

        self.publish_velocity(0.0, 0.0)

        if (
            self.status is not None
            and self.status.armed
            and self.state not in (
                FlightState.LANDING,
                FlightState.WAITING_FOR_LANDING
            )
        ):
            self.state = FlightState.LANDING

        else:
            self.state = FlightState.ERROR
