"""Finds the shortest path through a grid map with the A* algorithm."""

import heapq
import math

Cell = tuple[int, int]  # (row, column)

STEPS = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]


def parse_map(text: str) -> tuple[list[str], Cell, Cell]:
    """Reads a map: '#' is a wall, 'S' the start, 'G' the goal, anything else is free."""
    grid = text.strip("\n").splitlines()
    if len({len(row) for row in grid}) != 1:
        raise ValueError("All rows of the map must have the same length")
    cells = {mark: (r, c) for r, row in enumerate(grid) for c, mark in enumerate(row)}
    if "S" not in cells or "G" not in cells:
        raise ValueError("The map needs a start 'S' and a goal 'G'")
    return grid, cells["S"], cells["G"]


def is_free(grid: list[str], cell: Cell) -> bool:
    row, column = cell
    return 0 <= row < len(grid) and 0 <= column < len(grid[0]) and grid[row][column] != "#"


def neighbours(grid: list[str], cell: Cell):
    """Yields every cell the robot can reach in one step, and how long that step is."""
    row, column = cell
    for d_row, d_column in STEPS:
        # A diagonal step needs both cells beside it free, or the robot would clip a corner.
        if (is_free(grid, (row + d_row, column + d_column))
                and is_free(grid, (row + d_row, column))
                and is_free(grid, (row, column + d_column))):
            yield (row + d_row, column + d_column), math.hypot(d_row, d_column)


def find_path(grid: list[str], start: Cell, goal: Cell,
              use_heuristic: bool = True) -> tuple[list[Cell], list[Cell]]:
    """Returns (path, visited cells in order). The path is empty when there is no way.

    With use_heuristic=False this is Dijkstra's algorithm, which searches in all directions.
    """
    def distance_left(cell: Cell) -> float:
        return math.dist(cell, goal) if use_heuristic else 0.0

    came_from: dict[Cell, Cell] = {}
    cost = {start: 0.0}
    queue = [(distance_left(start), start)]  # always gives the most promising cell first
    done: set[Cell] = set()
    visited: list[Cell] = []

    while queue:
        _, cell = heapq.heappop(queue)
        if cell in done:
            continue  # an older, longer entry for a cell that is already finished
        done.add(cell)
        visited.append(cell)

        if cell == goal:
            path = [cell]
            while path[-1] != start:
                path.append(came_from[path[-1]])
            return path[::-1], visited

        for neighbour, step_length in neighbours(grid, cell):
            new_cost = cost[cell] + step_length
            if new_cost < cost.get(neighbour, math.inf):
                cost[neighbour] = new_cost
                came_from[neighbour] = cell
                heapq.heappush(queue, (new_cost + distance_left(neighbour), neighbour))

    return [], visited


def path_length(path: list[Cell]) -> float:
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))
