import math


def world_to_grid(x, y, origin_x, origin_y, resolution):
    return (
        math.floor((x - origin_x) / resolution),
        math.floor((y - origin_y) / resolution)
    )


def grid_to_world(col, row, origin_x, origin_y, resolution):
    return (
        origin_x + (col + 0.5) * resolution,
        origin_y + (row + 0.5) * resolution
    )


def is_inside(col, row, width, height):
    return 0 <= col < width and 0 <= row < height


def get_cell(data, col, row, width):
    return data[row * width + col]


def inflate_obstacles(data, width, height, resolution, clearance):
    radius = math.ceil(clearance / resolution)
    inflated = list(data)

    spans = []

    for dy in range(-radius, radius + 1):
        dx = math.isqrt(radius * radius - dy * dy)
        spans.append((dy, dx))

    for index, value in enumerate(data):
        if value != 100:
            continue

        col = index % width
        row = index // width

        for dy, dx in spans:
            new_row = row + dy

            if not 0 <= new_row < height:
                continue

            left = max(0, col - dx)
            right = min(width - 1, col + dx)

            start = new_row * width + left
            end = new_row * width + right + 1

            inflated[start:end] = [100] * (end - start)

    return inflated


def extend_map(data, width, height, origin_x, origin_y,
               resolution, min_x, max_x, min_y, max_y):

    left = min(0, math.floor((min_x - origin_x) / resolution))
    right = max(width, math.ceil((max_x - origin_x) / resolution))

    bottom = min(0, math.floor((min_y - origin_y) / resolution))
    top = max(height, math.ceil((max_y - origin_y) / resolution))

    new_width = right - left
    new_height = top - bottom

    extended = [-1] * (new_width * new_height)

    for row in range(height):
        old_start = row * width
        new_start = (row - bottom) * new_width - left

        extended[new_start:new_start + width] = (
            list(data[old_start:old_start + width])
        )

    new_origin_x = origin_x + left * resolution
    new_origin_y = origin_y + bottom * resolution

    return extended, new_width, new_height, new_origin_x, new_origin_y
