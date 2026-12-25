import math

import pytest

from planner import find_path, parse_map, path_length


def solve(text, **options):
    grid, start, goal = parse_map(text)
    return find_path(grid, start, goal, **options)


def test_walks_straight_when_nothing_is_in_the_way():
    path, _ = solve("S..G")
    assert path == [(0, 0), (0, 1), (0, 2), (0, 3)]


def test_walks_diagonally_when_that_is_shorter():
    path, _ = solve("S..\n...\n..G")
    assert path_length(path) == pytest.approx(2 * math.sqrt(2))


def test_goes_around_a_wall():
    path, _ = solve("S#G\n.#.\n...")
    assert (2, 1) in path


def test_never_cuts_a_corner():
    path, _ = solve("S#\n.G")
    assert path == [(0, 0), (1, 0), (1, 1)]


def test_returns_an_empty_path_when_the_goal_is_closed_off():
    path, _ = solve("S#G\n.#.")
    assert path == []


def test_a_star_is_as_short_as_dijkstra_but_searches_less():
    text = "\n".join(["." * 20] * 10 + ["S" + "." * 18 + "G"] + ["." * 20] * 10)
    path, visited = solve(text)
    dijkstra_path, dijkstra_visited = solve(text, use_heuristic=False)
    assert path_length(path) == pytest.approx(path_length(dijkstra_path))
    assert len(visited) < len(dijkstra_visited)


def test_rejects_a_map_without_a_goal():
    with pytest.raises(ValueError):
        parse_map("S..")
