import math


def distance_to_target(current, target):
    dx = target[0] - current[0]
    dy = target[1] - current[1]

    return math.hypot(dx, dy)


def calculate_velocity(current, target, max_speed, tolerance, kp):
    dx = target[0] - current[0]
    dy = target[1] - current[1]

    distance = distance_to_target(current, target)

    if distance <= tolerance:
        return 0.0, 0.0

    speed = min(max_speed, kp * distance)

    vx = speed * dx / distance
    vy = speed * dy / distance

    return vx, vy
