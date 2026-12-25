# A* path planner

Finds the shortest way through a map and shows how much less A* has to search than Dijkstra.

![A* and Dijkstra on the same map](docs/result.png)

Both find a path of the same length (36.5 cells). A* looks at 271 cells, Dijkstra at 529. Dark blue cells were visited last.

## Run it

```
pip install -r requirements.txt
python3 main.py
```

Maps are text files. `#` is a wall, `S` the start and `G` the goal:

```
##########
#S..#...G#
#...#....#
#........#
##########
```

Save your own and run `python3 main.py my_map.txt`.

## How it works

Dijkstra always continues from the cell that is closest to the start, so it spreads out in every direction. A* adds the straight-line distance to the goal, so cells in the right direction come first.

The result is still the shortest path, because the straight line is never longer than the real way. If the estimate were too high, A* could miss a shorter path.

The robot can move diagonally, but not between two walls or around a wall's corner, where a real robot would get stuck.

`planner.py` has the algorithm, `main.py` draws the picture. Run the tests with `pytest`.
