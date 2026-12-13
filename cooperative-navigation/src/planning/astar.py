"""V406.1 - Metric A* path planning."""

import heapq
import math
from itertools import count


MOVES = [
    (-1, 0), (1, 0),
    (0, -1), (0, 1),
    (-1, -1), (-1, 1),
    (1, -1), (1, 1),
]


def distance_to_segment(point, start, end):

    dx = end[0] - start[0]
    dy = end[1] - start[1]

    denominator = dx * dx + dy * dy

    if denominator == 0:
        return math.dist(point, start)

    t = (
        (point[0] - start[0]) * dx
        + (point[1] - start[1]) * dy
    ) / denominator

    t = max(0.0, min(1.0, t))

    closest = (
        start[0] + t * dx,
        start[1] + t * dy,
    )

    return math.dist(point, closest)


class OccupancyGrid:

    def __init__(
        self,
        width,
        length,
        cell_size,
        robot_radius,
        obstacles=None,
    ):

        self.width = width
        self.length = length
        self.cell_size = cell_size
        self.radius = robot_radius

        self.cols = math.floor(width / cell_size)
        self.rows = math.floor(length / cell_size)

        self.obstacles = obstacles or []

    def cell_center(self, cell):

        return (
            (cell[0] + 0.5) * self.cell_size,
            (cell[1] + 0.5) * self.cell_size,
        )

    def point_free(self, point):

        x, y = point

        if not (
            self.radius <= x <= self.width - self.radius
            and
            self.radius <= y <= self.length - self.radius
        ):
            return False

        for obstacle in self.obstacles:

            center = obstacle["center_cm"]

            minimum_distance = (
                self.radius
                + obstacle["radius_cm"]
            )

            if math.dist(point, center) <= minimum_distance:
                return False

        return True

    def segment_free(self, start, end):

        if not self.point_free(start):
            return False

        if not self.point_free(end):
            return False

        for obstacle in self.obstacles:

            minimum_distance = (
                self.radius
                + obstacle["radius_cm"]
            )

            clearance = distance_to_segment(
                obstacle["center_cm"],
                start,
                end,
            )

            if clearance <= minimum_distance:
                return False

        return True

    def cell_free(self, cell):

        x, y = cell

        if not (
            0 <= x < self.cols
            and 0 <= y < self.rows
        ):
            return False

        return self.point_free(
            self.cell_center(cell)
        )

    def neighbors(self, cell):

        for dx, dy in MOVES:

            candidate = (
                cell[0] + dx,
                cell[1] + dy,
            )

            if not self.cell_free(candidate):
                continue

            # Prevent diagonal corner cutting.
            if dx and dy:

                if not self.cell_free(
                    (cell[0] + dx, cell[1])
                ):
                    continue

                if not self.cell_free(
                    (cell[0], cell[1] + dy)
                ):
                    continue

            if not self.segment_free(
                self.cell_center(cell),
                self.cell_center(candidate),
            ):
                continue

            cost = (
                self.cell_size
                * math.hypot(dx, dy)
            )

            yield candidate, cost

    def nearest_free_cell(self, point):

        if not self.point_free(point):
            raise ValueError(
                f"Unsafe physical point: {point}"
            )

        candidates = []

        for x in range(self.cols):

            for y in range(self.rows):

                cell = (x, y)
                center = self.cell_center(cell)

                if self.cell_free(cell) and (
                    self.segment_free(point, center)
                ):

                    candidates.append(
                        (math.dist(point, center), cell)
                    )

        if not candidates:
            raise RuntimeError(
                "No accessible grid cell"
            )

        return min(candidates)[1]

    def occupied_cells(self):

        return [
            [x, y]
            for x in range(self.cols)
            for y in range(self.rows)
            if not self.cell_free((x, y))
        ]


def octile(a, b, cell_size):

    dx = abs(a[0] - b[0])
    dy = abs(a[1] - b[1])

    return cell_size * (
        max(dx, dy)
        + (math.sqrt(2) - 1) * min(dx, dy)
    )


def astar(grid, start, goal):

    start_cell = grid.nearest_free_cell(start)
    goal_cell = grid.nearest_free_cell(goal)

    sequence = count()

    queue = [
        (
            octile(
                start_cell,
                goal_cell,
                grid.cell_size,
            ),
            next(sequence),
            0.0,
            start_cell,
        )
    ]

    costs = {start_cell: 0.0}
    parents = {start_cell: None}

    expanded = 0

    while queue:

        _, _, current_cost, current = (
            heapq.heappop(queue)
        )

        if current_cost > costs[current] + 1e-9:
            continue

        expanded += 1

        if current == goal_cell:

            path = []
            node = current

            while node is not None:

                path.append(node)
                node = parents[node]

            path.reverse()

            metric_path = [
                tuple(start),
                *[
                    grid.cell_center(c)
                    for c in path
                ],
                tuple(goal),
            ]

            # Remove consecutive duplicates.
            metric_path = [
                p for i, p in enumerate(metric_path)
                if i == 0 or p != metric_path[i - 1]
            ]

            if not all(
                grid.segment_free(a, b)
                for a, b in zip(
                    metric_path,
                    metric_path[1:],
                )
            ):
                raise RuntimeError(
                    "Unsafe reconstructed path"
                )

            return {
                "path_cells": path,
                "path_cm": metric_path,
                "expanded_nodes": expanded,
                "grid_cost_cm": costs[current],
                "path_length_cm": sum(
                    math.dist(a, b)
                    for a, b in zip(
                        metric_path,
                        metric_path[1:],
                    )
                ),
            }

        for neighbor, cost in grid.neighbors(current):

            tentative = current_cost + cost

            if tentative >= costs.get(
                neighbor, math.inf
            ):
                continue

            costs[neighbor] = tentative
            parents[neighbor] = current

            priority = tentative + octile(
                neighbor,
                goal_cell,
                grid.cell_size,
            )

            heapq.heappush(
                queue,
                (
                    priority,
                    next(sequence),
                    tentative,
                    neighbor,
                ),
            )

    return None


def simplify_path(grid, path):

    if len(path) <= 2:
        return path

    simplified = [path[0]]
    index = 0

    while index < len(path) - 1:

        target = len(path) - 1

        while target > index + 1:

            if grid.segment_free(
                path[index],
                path[target],
            ):
                break

            target -= 1

        if not grid.segment_free(
            path[index],
            path[target],
        ):
            raise RuntimeError(
                "Unsafe simplified segment"
            )

        simplified.append(path[target])
        index = target

    return simplified
