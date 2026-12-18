def calculate_waypoints(start, offsets):
    x0, y0 = start

    return [(x0 - dx, y0 - dy) for dx, dy in offsets]


class MissionManager:
    def __init__(self, waypoints):
        self.waypoints = waypoints
        self.current_index = 0

    def is_finished(self):
        return self.current_index >= len(self.waypoints)

    def current_target(self):
        if self.is_finished():
            return None

        return self.waypoints[self.current_index]

    def next_target(self):
        if not self.is_finished():
            self.current_index += 1
