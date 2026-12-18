import math
import json


def path_length(path):
    return sum(
        math.dist(a, b)
        for a, b in zip(path, path[1:])
    )


class MissionLogger:
    def __init__(self):
        self.planned_distance = 0.0
        self.traveled_distance = 0.0
        self.planning_time_ms = 0.0
        self.expanded_cells = 0
        self.replans = 0

        self.straight_moves = 0
        self.diagonal_moves = 0
        self.turns = 0

        self.min_distance = None
        self.previous_position = None
        self.waypoint_errors = []

    def record_position(self, position):
        if self.previous_position is not None:
            self.traveled_distance += math.dist(
                self.previous_position, position
            )

        self.previous_position = position

    def record_lidar(self, distance):
        if distance is None:
            return

        if self.min_distance is None:
            self.min_distance = distance
        else:
            self.min_distance = min(
                self.min_distance, distance
            )

    def record_plan(self, path, time_ms, expanded,
                    straight_moves=0, diagonal_moves=0,
                    turns=0, replan=False):

        self.planned_distance += path_length(path)
        self.planning_time_ms += time_ms
        self.expanded_cells += expanded
        self.straight_moves += straight_moves
        self.diagonal_moves += diagonal_moves
        self.turns += turns

        if replan:
            self.replans += 1

    def record_waypoint(self, error):
        self.waypoint_errors.append(error)

    def save(self, filename, duration, success):
        results = {
            "planned_distance_m": self.planned_distance,
            "traveled_distance_m": self.traveled_distance,
            "planning_time_ms": self.planning_time_ms,
            "expanded_cells": self.expanded_cells,
            "replans": self.replans,
            "straight_moves": self.straight_moves,
            "diagonal_moves": self.diagonal_moves,
            "turns": self.turns,
            "mission_duration_s": duration,
            "min_lidar_distance_m": self.min_distance,
            "waypoint_errors_m": self.waypoint_errors,
            "success": success
        }

        with open(filename, "w", encoding="utf-8") as file:
            json.dump(results, file, indent=4)
