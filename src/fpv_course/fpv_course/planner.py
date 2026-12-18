import math
import heapq
import time

from .grid_map import (
    is_inside,
    get_cell,
    world_to_grid,
    grid_to_world,
    inflate_obstacles,
    extend_map
)


def heuristic(current, goal):
    return (
        abs(current[0] - goal[0])
        + abs(current[1] - goal[1])
    )


def get_neighbors(current):
    col, row = current

    return [
        (col + 1, row),
        (col - 1, row),
        (col, row + 1),
        (col, row - 1)
    ]


def astar(data, width, height, start, goal,
          stats=None, goal_cells=None,
          preferred_grid=None, max_cost=None, unknown_cell_cost=2):

    if stats is not None:
        stats["expanded_cells"] = 0

    goals = (
        set(goal_cells)
        if goal_cells is not None
        else {goal}
    )

    goals = {
        cell for cell in goals
        if is_inside(*cell, width, height)
        and get_cell(data, *cell, width) != 100
    }

    if not goals:
        return []

    if not is_inside(*start, width, height):
        return []

    if get_cell(data, *start, width) == 100:
        return []

    min_x = min(p[0] for p in goals)
    max_x = max(p[0] for p in goals)
    min_y = min(p[1] for p in goals)
    max_y = max(p[1] for p in goals)

    def estimate(cell):
        x, y = cell

        return (
            max(min_x - x, 0, x - max_x)
            + max(min_y - y, 0, y - max_y)
        )

    initial_cost = estimate(start)

    if max_cost is not None and initial_cost > max_cost:
        return []

    open_set = [(initial_cost, 0, start)]

    came_from = {}
    g_score = {start: (0, 0)}
    closed = set()

    while open_set:
        _, _, current = heapq.heappop(open_set)

        if current in closed:
            continue

        if current in goals:
            path = [current]

            while current in came_from:
                current = came_from[current]
                path.append(current)

            if stats is not None:
                stats["expanded_cells"] = len(closed)

            return path[::-1]

        closed.add(current)

        for neighbor in get_neighbors(current):
            col, row = neighbor

            if not is_inside(col, row, width, height):
                continue

            if neighbor in closed:
                continue

            cell = get_cell(data, col, row, width)

            if cell == 100:
                continue

            cost = unknown_cell_cost if cell == -1 else 1

            penalty = 0

            if preferred_grid is not None:
                if get_cell(
                    preferred_grid, col, row, width
                ) == 100:
                    penalty = 1

            current_cost, current_penalty = (
                g_score[current]
            )

            tentative = (
                current_cost + cost,
                current_penalty + penalty
            )

            priority = tentative[0] + estimate(neighbor)

            if max_cost is not None and priority > max_cost:
                continue

            if tentative < g_score.get(
                neighbor, (math.inf, math.inf)
            ):
                came_from[neighbor] = current
                g_score[neighbor] = tentative

                heapq.heappush(
                    open_set,
                    (
                        priority,
                        tentative[1],
                        neighbor
                    )
                )

    if stats is not None:
        stats["expanded_cells"] = len(closed)

    return []


def line_cells(data, width, height, start, end):
    x, y = start
    x2, y2 = end

    dx = x2 - x
    dy = y2 - y

    nx = abs(dx)
    ny = abs(dy)

    sx = 1 if dx > 0 else -1
    sy = 1 if dy > 0 else -1

    ix, iy = 0, 0

    def is_free(col, row):
        return (
            is_inside(col, row, width, height)
            and get_cell(data, col, row, width) != 100
        )

    if not is_free(x, y):
        return None

    cells = [(x, y)]

    while ix < nx or iy < ny:
        horizontal = (1 + 2 * ix) * ny
        vertical = (1 + 2 * iy) * nx

        if horizontal < vertical:
            x += sx
            ix += 1

        elif horizontal > vertical:
            y += sy
            iy += 1

        else:
            if not is_free(x + sx, y):
                return None

            if not is_free(x, y + sy):
                return None

            x += sx
            y += sy
            ix += 1
            iy += 1

        if not is_free(x, y):
            return None

        cells.append((x, y))

    return cells


def line_is_free(data, width, height, start, end):
    return line_cells(
        data, width, height, start, end
    ) is not None


def unknown_length(data, width, cells):
    if len(cells) < 2:
        return 0.0

    unknown = sum(
        get_cell(data, col, row, width) == -1
        for col, row in cells
    )

    return (
        math.dist(cells[0], cells[-1])
        * unknown / len(cells)
    )


def smooth_path(path, data, width, height,
                preferred_grid=None):

    smoothed = list(path)
    changed = True

    while changed:
        changed = False
        i = 0

        while i < len(smoothed) - 2:
            a, b, c = smoothed[i:i + 3]

            shortcut = line_cells(
                data, width, height, a, c
            )

            if shortcut is None:
                i += 1
                continue

            first = line_cells(
                data, width, height, a, b
            )

            second = line_cells(
                data, width, height, b, c
            )

            if first is None or second is None:
                i += 1
                continue

            old_unknown = (
                unknown_length(data, width, first)
                + unknown_length(data, width, second)
            )

            new_unknown = unknown_length(
                data, width, shortcut
            )

            if new_unknown > old_unknown + 1e-9:
                i += 1
                continue

            if preferred_grid is not None:
                old_preferred = (
                    line_is_free(
                        preferred_grid, width, height, a, b
                    )
                    and line_is_free(
                        preferred_grid, width, height, b, c
                    )
                )

                new_preferred = line_is_free(
                    preferred_grid, width, height, a, c
                )

                if old_preferred and not new_preferred:
                    i += 1
                    continue

            del smoothed[i + 1]
            changed = True

    return smoothed


def count_moves(path):
    straight = 0
    diagonal = 0

    for a, b in zip(path, path[1:]):
        dx = b[0] - a[0]
        dy = b[1] - a[1]

        if dx != 0 and dy != 0:
            diagonal += 1

        elif dx != 0 or dy != 0:
            straight += 1

    return straight, diagonal


def count_turns(path):
    turns = 0

    for a, b, c in zip(path, path[1:], path[2:]):
        dx1 = b[0] - a[0]
        dy1 = b[1] - a[1]

        dx2 = c[0] - b[0]
        dy2 = c[1] - b[1]

        cross = dx1 * dy2 - dy1 * dx2
        dot = dx1 * dx2 + dy1 * dy2

        if cross != 0 or dot < 0:
            turns += 1

    return turns


def find_goal_cells(data, inflated, width, height,
                    origin_x, origin_y, resolution,
                    target, radius):

    center = world_to_grid(
        *target, origin_x, origin_y, resolution
    )

    steps = math.ceil(radius / resolution) + 1
    candidates = []

    for dy in range(-steps, steps + 1):
        for dx in range(-steps, steps + 1):
            col = center[0] + dx
            row = center[1] + dy

            if not is_inside(col, row, width, height):
                continue

            if get_cell(inflated, col, row, width) == 100:
                continue

            position = grid_to_world(
                col, row, origin_x, origin_y, resolution
            )

            if math.dist(position, target) <= radius:
                candidates.append((col, row))

    return candidates


def create_transit_grid(
    inflated, preferred_grid,
    width, height,
    origin_x, origin_y, resolution,
    start, target, radius=0.75
):

    transit_grid = list(preferred_grid)

    steps = math.ceil(radius / resolution) + 1

    for point in (start, target):
        center = world_to_grid(
            *point, origin_x, origin_y, resolution
        )

        for dy in range(-steps, steps + 1):
            for dx in range(-steps, steps + 1):
                col = center[0] + dx
                row = center[1] + dy

                if not is_inside(
                    col, row, width, height
                ):
                    continue

                position = grid_to_world(
                    col, row,
                    origin_x, origin_y, resolution
                )

                if math.dist(position, point) <= radius:
                    index = row * width + col
                    transit_grid[index] = inflated[index]

    return transit_grid


def plan_route(data, width, height, origin_x, origin_y,
               resolution, start, target, clearance,
               stats=None, waypoint_tolerance=0.2,
               goal_tracking_tolerance=0.04,
               buffer_cost_ratio=1.25,
               preferred_clearance_extra=0.35,
               transit_radius=0.75,
               goal_margin=0.01,
               unknown_cell_cost=2):

    started = time.perf_counter()

    data, width, height, origin_x, origin_y = extend_map(
        data, width, height, origin_x, origin_y,
        resolution, -10, 10, -10, 10
    )

    inflated = inflate_obstacles(
        data, width, height, resolution, clearance
    )

    preferred_grid = inflate_obstacles(
        data, width, height, resolution,
        clearance + preferred_clearance_extra
    )

    transit_grid = create_transit_grid(
        inflated, preferred_grid,
        width, height,
        origin_x, origin_y, resolution,
        start, target, transit_radius
    )

    start_cell = world_to_grid(
        *start, origin_x, origin_y, resolution
    )

    target_cell = world_to_grid(
        *target, origin_x, origin_y, resolution
    )

    metrics = {
        "expanded_cells": 0,
        "straight_moves": 0,
        "diagonal_moves": 0,
        "turns": 0,
        "clearance_mode": "none"
    }

    radius = (
        waypoint_tolerance
        - goal_tracking_tolerance
        - goal_margin
    )

    candidates = find_goal_cells(
        data, inflated, width, height,
        origin_x, origin_y, resolution,
        target, max(0.0, radius)
    )

    known = [
        cell for cell in candidates
        if get_cell(data, *cell, width) == 0
    ]

    preferred = [
        cell for cell in known
        if get_cell(
            preferred_grid, *cell, width
        ) != 100
    ]

    preferred_unknown = [
        cell for cell in candidates
        if get_cell(
            preferred_grid, *cell, width
        ) != 100
    ]

    groups = [
        preferred,
        known,
        preferred_unknown,
        candidates
    ]

    path = []
    selected_grid = inflated
    tested = set()

    for group in groups:
        goals = frozenset(group)

        if not goals or goals in tested:
            continue

        tested.add(goals)
        attempt_stats = {}

        path = astar(
            inflated, width, height,
            start_cell, target_cell,
            attempt_stats,
            goal_cells=goals,
            preferred_grid=preferred_grid,
            unknown_cell_cost=unknown_cell_cost
        )

        metrics["expanded_cells"] += (
            attempt_stats.get("expanded_cells", 0)
        )

        if path:
            metrics["clearance_mode"] = "base"
            break

    if path:

        base_cost = sum(
            unknown_cell_cost if get_cell(data, *cell, width) == -1 else 1
            for cell in path[1:]
        )

        if all(get_cell(transit_grid, *cell, width) != 100
               for cell in path):
            selected_grid = transit_grid
            metrics["clearance_mode"] = "buffered"
        else:
            attempt_stats = {}
            buffered_path = astar(
                transit_grid, width, height,
                start_cell, target_cell,
                attempt_stats,
                goal_cells=goals,
                preferred_grid=preferred_grid,
                max_cost=math.floor(base_cost * buffer_cost_ratio),
                unknown_cell_cost=unknown_cell_cost
            )

            metrics["expanded_cells"] += (
                attempt_stats.get("expanded_cells", 0)
            )

            if buffered_path:
                path = buffered_path
                selected_grid = transit_grid
                metrics["clearance_mode"] = "buffered"

    if path:
        straight, diagonal = count_moves(path)

        metrics["straight_moves"] = straight
        metrics["diagonal_moves"] = diagonal

        path = smooth_path(
            path, selected_grid,
            width, height, preferred_grid
        )

        metrics["turns"] = count_turns(path)

    world_path = [
        grid_to_world(
            col, row,
            origin_x, origin_y, resolution
        )
        for col, row in path
    ]

    metrics["planning_time_ms"] = (
        time.perf_counter() - started
    ) * 1000

    if stats is not None:
        stats.update(metrics)

    return world_path
