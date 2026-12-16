import math

from .planner import line_is_free


def minimum_distance(ranges, range_min, range_max):
    valid = [
        distance for distance in ranges
        if math.isfinite(distance)
        and range_min <= distance <= range_max
    ]

    return min(valid) if valid else None


def obstacle_too_close(distance, stop_distance):
    if distance is None:
        return True

    return distance <= stop_distance


def path_is_blocked(path, data, width, height):
    for start, end in zip(path, path[1:]):
        if not line_is_free(data, width, height, start, end):
            return True

    return False


def forward_distance(scan, direction, scan_yaw):
    distances = []

    for i, distance in enumerate(scan.ranges):
        angle = (
            scan.angle_min
            + i * scan.angle_increment
            + scan_yaw
        )

        difference = math.atan2(
            math.sin(angle - direction),
            math.cos(angle - direction)
        )

        if abs(difference) > math.pi / 4:
            continue

        if distance == math.inf:
            distances.append(scan.range_max)

        elif distance == -math.inf:
            distances.append(0.0)

        elif scan.range_min <= distance <= scan.range_max:
            distances.append(distance)

    return min(distances) if distances else None