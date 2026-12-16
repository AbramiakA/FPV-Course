import math
import random
import subprocess
import time
import xml.etree.ElementTree as ET
from pathlib import Path as FilePath

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Path, Odometry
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

        self.walls = load_walls()
        self.path = None
        self.odom = None
        self.path_time = 0.0
        self.odom_time = 0.0
        self.checked_path = None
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
        self.path_time = time.monotonic()

        self.get_logger().info(
            f'Received path: {len(self.path)} points'
        )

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

    def free_line(self, a, b, obstacle):
        steps = max(1, math.ceil(math.dist(a, b) / 0.05))

        for i in range(steps + 1):
            t = i / steps
            x = a[0] + t * (b[0] - a[0])
            y = a[1] + t * (b[1] - a[1])

            if self.wall_distance(x, y) < 0.55:
                return False

            if math.dist((x, y), obstacle) < 0.98:
                return False

        return True

    def bypass_exists(self, x, y, ux, uy):
        obstacle = (x, y)

        before = (x - 1.1 * ux, y - 1.1 * uy)
        after = (x + 1.1 * ux, y + 1.1 * uy)

        for side in (-1, 1):
            nx = -uy * side * 1.1
            ny = ux * side * 1.1

            a = (before[0] + nx, before[1] + ny)
            b = (after[0] + nx, after[1] + ny)

            if (
                self.free_line(before, a, obstacle)
                and self.free_line(a, b, obstacle)
                and self.free_line(b, after, obstacle)
            ):
                return True

        return False

    def try_spawn(self):
        if self.finished or not self.path or self.odom is None:
            return

        if not self.walls:
            return

        if self.checked_path == self.path_time:
            return

        if time.monotonic() - self.path_time > 8.0:
            return

        if time.monotonic() - self.odom_time > 2.0:
            return

        if self.odom.position.z < 1.5:
            return

        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_link', Time()
            )
        except TransformException:
            return

        p = tf.transform.translation
        q = tf.transform.rotation

        if math.dist((p.x, p.y), self.path[0]) > 0.5:
            return

        self.checked_path = self.path_time

        angle = yaw(self.odom.orientation) - yaw(q)

        def to_world(point):
            dx, dy = rotate(
                point[0] - p.x,
                point[1] - p.y,
                angle
            )
            return (
                self.odom.position.x + dx,
                self.odom.position.y + dy
            )

        path = [to_world(point) for point in self.path]

        drone = (
            self.odom.position.x,
            self.odom.position.y
        )

        candidates = []

        for a, b in zip(path, path[1:]):
            length = math.dist(a, b)

            if length < 0.01:
                continue

            ux = (b[0] - a[0]) / length
            uy = (b[1] - a[1]) / length

            steps = max(1, math.ceil(length / 0.1))

            for i in range(steps + 1):
                t = i / steps
                x = a[0] + t * (b[0] - a[0])
                y = a[1] + t * (b[1] - a[1])

                if not 2.0 <= math.dist(drone, (x, y)) <= 3.5:
                    continue

                if math.dist((x, y), path[-1]) < 1.2:
                    continue

                if self.wall_distance(x, y) < 0.5:
                    continue

                candidates.append((x, y, ux, uy))

        random.shuffle(candidates)

        for x, y, ux, uy in candidates:
            if not self.bypass_exists(x, y, ux, uy):
                continue

            if time.monotonic() - self.path_time > 8.0:
                return

            self.spawn(x, y)
            return

        self.get_logger().info(
            'No suitable position on this path'
        )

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

        if 'data: true' in result.stdout:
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


if __name__ == '__main__':
    main()
