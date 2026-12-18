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


def sensor_is_stale(wall_age, sim_age,
                    sim_timeout, wall_timeout):
    return (
        wall_age > wall_timeout
        or sim_age > sim_timeout
        or sim_age < 0
    )


def path_obstacle_ahead(scan, direction, scan_yaw, lookahead):
    for i, distance in enumerate(scan.ranges):
        if not math.isfinite(distance):
            continue

        if not scan.range_min <= distance <= scan.range_max:
            continue

        angle = scan.angle_min + i * scan.angle_increment
        angle += scan_yaw - direction

        forward = distance * math.cos(angle)
        lateral = abs(distance * math.sin(angle))

        if 0.0 < forward <= lookahead and lateral <= 0.25:
            return True

    return False
