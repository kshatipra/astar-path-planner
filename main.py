"""Plans a path on a map and draws A* next to Dijkstra: python3 main.py maps/warehouse.txt"""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from planner import find_path, parse_map, path_length


def draw(axis, title, grid, path, visited, start, goal):
    walls = np.array([[cell == "#" for cell in row] for row in grid])
    axis.imshow(walls, cmap="Greys")
    order = np.full(walls.shape, np.nan)
    for number, (row, column) in enumerate(visited):
        order[row, column] = number
    axis.imshow(order, cmap="Blues", alpha=0.6)
    if path:
        rows, columns = zip(*path)
        axis.plot(columns, rows, color="#d62728", linewidth=3)
    axis.plot(start[1], start[0], "o", color="#2ca02c", markersize=11)
    axis.plot(goal[1], goal[0], "*", color="#ff7f0e", markersize=16)
    axis.set_title(title)
    axis.axis("off")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", nargs="?", default="maps/warehouse.txt")
    parser.add_argument("--output", default="docs/result.png")
    arguments = parser.parse_args()

    grid, start, goal = parse_map(Path(arguments.map).read_text())
    figure, axes = plt.subplots(1, 2, figsize=(12, 5))
    for axis, name, use_heuristic in zip(axes, ("A*", "Dijkstra"), (True, False)):
        path, visited = find_path(grid, start, goal, use_heuristic)
        if not path:
            print("There is no path from S to G")
            return
        print(f"{name}: path length {path_length(path):.1f}, searched {len(visited)} cells")
        draw(axis, f"{name}: searched {len(visited)} cells", grid, path, visited, start, goal)
    figure.tight_layout()
    figure.savefig(arguments.output, dpi=110)
    print(f"Saved {arguments.output}")


if __name__ == "__main__":
    main()
