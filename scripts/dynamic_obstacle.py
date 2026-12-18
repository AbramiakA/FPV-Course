import math
import random
import subprocess
import time
import xml.etree.ElementTree as ET
from pathlib import Path as FilePath

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import (
    QoSProfile, DurabilityPolicy, ReliabilityPolicy,
    qos_profile_sensor_data
)
from nav_msgs.msg import Path, Odometry, OccupancyGrid
from tf2_ros import Buffer, TransformListener, TransformException
from ament_index_python.packages import get_package_share_directory


def yaw(q):
    return math.atan2(
        2 * (q.w * q.z + q.x * q.y),
        1 - 2 * (q.y * q.y + q.z * q.z)
    )


def rotate(x, y, angle):
    return (
        math.cos(angle) * x - math.sin(angle) * y,
        math.sin(angle) * x + math.cos(angle) * y
    )


def read_pose(element):
    values = element.findtext(
        'pose', default='0 0 0 0 0 0'
    )
    return list(map(float, values.split()))


def load_walls():
    filename = (
        FilePath(get_package_share_directory(
            'ardupilot_gz_gazebo'
        )) / 'worlds' / 'maze.sdf'
    )

    root = ET.parse(filename).getroot()
    model = root.find(".//model[@name='maze']")
    walls = []

    mx, my, _, _, _, ma = read_pose(model)

    for link in model.findall('link'):
        lx, ly, _, _, _, la = read_pose(link)

        for collision in link.findall('collision'):
            size = collision.findtext('geometry/box/size')

            if size is None:
                continue

            sx, sy, _ = map(float, size.split())
            cx, cy, _, _, _, ca = read_pose(collision)

            dx, dy = rotate(cx, cy, la)
            wx, wy = rotate(lx + dx, ly + dy, ma)

            walls.append((
                mx + wx,
                my + wy,
                ma + la + ca,
                sx / 2,
                sy / 2
            ))

    return walls


class ObstacleSpawner(Node):

    def __init__(self):
        super().__init__('obstacle_spawner')

        self.clearance = self.declare_parameter("clearance", 0.5).value
        self.walls = load_walls()

        include_static = self.declare_parameter(
            "include_static_obstacle", False
        ).value

        if include_static:
            self.walls.append(
                (0.05, 1.2, 0.0, 0.3, 0.3)
            )

        self.spawn_confirmed = False
        self.path = None
        self.odom = None
        self.path_time = 0.0
        self.odom_time = 0.0
        self.map_msg = None
        self.last_astar_check = 0.0
        self.path_frame = None
        self.finished = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        self.create_subscription(
            Path, '/planned_path',
            self.path_callback, 10
        )

        self.create_subscription(
            Odometry, '/odometry',
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            OccupancyGrid, '/map', self.map_callback,
            QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE
            )
        )
        self.create_timer(0.5, self.try_spawn)

        self.get_logger().info(
            f'Loaded {len(self.walls)} walls'
        )
        self.get_logger().info(
            'Waiting for a new flight path'
        )

    def path_callback(self, msg):
        self.path = [
            (p.pose.position.x, p.pose.position.y)
            for p in msg.poses
        ]
        self.path_frame = msg.header.frame_id
        self.path_time = time.monotonic()

        self.get_logger().info(
            f'Received path: {len(self.path)} points'
        )

    def map_callback(self, msg):
        self.map_msg = msg

    def odom_callback(self, msg):
        self.odom = msg.pose.pose
        self.odom_time = time.monotonic()

    def wall_distance(self, x, y):
        distances = []

        for wx, wy, angle, hx, hy in self.walls:
            dx, dy = rotate(
                x - wx, y - wy, -angle
            )

            distances.append(math.hypot(
                max(abs(dx) - hx, 0.0),
                max(abs(dy) - hy, 0.0)
            ))

        return min(distances)







    def route_samples(self, path, step=0.1):
        samples = [(0.0, path[0], -1)]
        distance = 0.0

        for i, (a, b) in enumerate(zip(path, path[1:])):
            length = math.dist(a, b)

            if length < 1e-6:
                continue

            steps = max(1, math.ceil(length / step))

            for j in range(1, steps + 1):
                t = j / steps
                point = (
                    a[0] + t * (b[0] - a[0]),
                    a[1] + t * (b[1] - a[1])
                )

                samples.append(
                    (distance + length * t, point, i)
                )

            distance += length

        return samples


    def can_bypass(self, center, start, to_world, cell_at):
        from fpv_course.planner import plan_route

        info = self.map_msg.info
        r = info.resolution
        w, h = info.width, info.height
        ox = info.origin.position.x
        oy = info.origin.position.y

        data = list(self.map_msg.data)
        cx, cy = to_world(center)

        col = math.floor((center[0] - ox) / r)
        row = math.floor((center[1] - oy) / r)
        radius = math.ceil(0.5 / r)

        for j in range(max(0, row-radius), min(h, row+radius+1)):
            for i in range(max(0, col-radius), min(w, col+radius+1)):
                x, y = to_world((
                    ox + (i+0.5)*r,
                    oy + (j+0.5)*r
                ))

                if max(abs(x-cx), abs(y-cy)) <= 0.3 + r/math.sqrt(2):
                    data[j*w+i] = 100

        route = plan_route(
            data, w, h, ox, oy, r,
            start, self.path[-1], self.clearance
        )

        if not route:
            return False

        for _, point, _ in self.route_samples(route, 0.05):
            x, y = to_world(point)

            if math.dist((x, y), (cx, cy)) > 2.0:
                continue

            gap = math.hypot(
                max(abs(x-cx)-0.3, 0.0),
                max(abs(y-cy)-0.3, 0.0)
            )

            if min(gap, self.wall_distance(x, y)) < 0.75:
                return False

            if cell_at(point) != 0:
                return False

        return True

    def try_spawn(self):
        if (
            self.finished
            or not self.path
            or len(self.path) < 2
            or self.odom is None
            or self.map_msg is None
        ):
            return

        if (
            self.path_frame != 'map'
            or self.map_msg.header.frame_id != 'map'
        ):
            return

        if (
            self.odom.position.z < 1.5
            or time.monotonic() - self.odom_time > 2.0
        ):
            return

        if time.monotonic() - self.last_astar_check < 1.0:
            return

        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_link', Time()
            )
        except TransformException:
            return

        p = tf.transform.translation
        drone_map = (p.x, p.y)
        drone = self.odom.position

        angle = (
            yaw(self.odom.orientation)
            - yaw(tf.transform.rotation)
        )

        def to_world(point):
            dx, dy = rotate(
                point[0]-p.x, point[1]-p.y, angle
            )
            return drone.x+dx, drone.y+dy

        info = self.map_msg.info
        r = info.resolution

        if r <= 0 or abs(yaw(info.origin.orientation)) > 0.001:
            return

        def cell_at(point):
            i = math.floor((point[0]-info.origin.position.x)/r)
            j = math.floor((point[1]-info.origin.position.y)/r)

            if 0 <= i < info.width and 0 <= j < info.height:
                return self.map_msg.data[j*info.width+i]

            return -1

        samples = self.route_samples(self.path, 0.2)

        nearest = min(
            range(len(samples)),
            key=lambda i: math.dist(
                samples[i][1], drone_map
            )
        )

        if math.dist(samples[nearest][1], drone_map) > 0.35:
            return

        start_s = samples[nearest][0]
        candidates = []

        for s, point, segment in samples[nearest:]:
            ahead = s - start_s

            if ahead > 7.0:
                break

            if (
                cell_at(point) != 0
                or self.wall_distance(*to_world(point)) < 0.5
            ):
                break

            if (
                ahead < 3.0
                or segment < 0
                or math.dist(point, drone_map) < 2.6
            ):
                continue

            a, b = self.path[segment:segment+2]

            if min(math.dist(a, point), math.dist(b, point)) < 1.5:
                continue

            if math.dist(point, self.path[-1]) < 1.5:
                continue

            length = math.dist(a, b)
            ux = (b[0]-a[0])/length
            uy = (b[1]-a[1])/length

            for side in (-1, 1):
                nx, ny = -side*uy, side*ux

                center = (
                    point[0]+0.26*nx,
                    point[1]+0.26*ny
                )

                bypass = (
                    point[0]-0.95*nx,
                    point[1]-0.95*ny
                )

                if (
                    self.wall_distance(*to_world(center)) < 0.55
                    or cell_at(center) != 0
                ):
                    continue

                if (
                    self.wall_distance(*to_world(bypass)) < 0.75
                    or cell_at(bypass) != 0
                ):
                    continue

                stop = (
                    point[0]-1.5*ux,
                    point[1]-1.5*uy
                )

                candidates.append((
                    center, stop, point, segment, ahead
                ))

        if not candidates:
            return

        center, stop, point, segment, ahead = random.choice(
            candidates
        )

        self.last_astar_check = time.monotonic()

        self.get_logger().info(
            f'Checking candidate: {to_world(center)}'
        )

        if not self.can_bypass(center, stop, to_world, cell_at):
            self.get_logger().info(
                'Candidate rejected: no safe bypass'
            )
            return

        if time.monotonic() - self.odom_time > 3.0:
            return

        x, y = to_world(center)

        self.get_logger().info(
            'A* CHECK PASSED: shifted obstacle, safe bypass'
        )

        self.get_logger().info(
            f'Verified spawn: drone_map={drone_map}, '
            f'obstacle_map={center}, route_point={point}, '
            f'segment={segment}, route_distance={ahead:.2f} m'
        )

        self.get_logger().info(
            f'Path before spawn: {self.path}'
        )

        self.spawn(x, y)



    def spawn(self, x, y):
        sdf = (
            FilePath(__file__).resolve().parents[1]
            / 'models' / 'obstacle.sdf'
        )

        request = (
            f'sdf_filename: "{sdf}", '
            f'name: "dynamic_obstacle", '
            f'pose: {{position: '
            f'{{x: {x}, y: {y}, z: 1.5}}}}'
        )

        self.get_logger().info(
            f'Spawning obstacle at world ({x:.3f}, {y:.3f})'
        )

        self.finished = True

        try:
            result = subprocess.run([
                'gz', 'service',
                '-s', '/world/maze/create',
                '--reqtype', 'gz.msgs.EntityFactory',
                '--reptype', 'gz.msgs.Boolean',
                '--timeout', '8000',
                '--req', request
            ], capture_output=True, text=True, timeout=12)

        except subprocess.TimeoutExpired:
            self.get_logger().error(
                'Gazebo timeout: check obstacle presence'
            )
            return

        print(result.stdout, flush=True)

        if result.returncode == 0 and 'data: true' in result.stdout:
            self.spawn_confirmed = True
            self.get_logger().info(
                'Dynamic obstacle created'
            )
        else:
            self.get_logger().error(
                'Obstacle creation not confirmed'
            )


def main():
    rclpy.init()
    node = ObstacleSpawner()

    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    return 0 if node.spawn_confirmed else 1


if __name__ == '__main__':
    raise SystemExit(main())
