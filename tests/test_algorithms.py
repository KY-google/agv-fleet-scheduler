import itertools
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from agv_fleet.algorithms import assignment_cost, astar, hungarian, manhattan
from agv_fleet.warehouse import build_warehouse


def test_astar_optimal_and_valid():
    wh = build_warehouse()
    start, goal = (2, 7), (57, 25)
    path = astar(wh, start, goal)
    assert path and path[-1] == goal
    assert len(path) >= manhattan(start, goal)
    prev = start
    for cell in path:
        assert manhattan(prev, cell) == 1
        assert wh.is_free(cell)
        prev = cell


def test_astar_same_cell_and_blocked_goal():
    wh = build_warehouse()
    assert astar(wh, (2, 7), (2, 7)) == []
    assert astar(wh, (2, 7), (10, 7)) == []  # inside a shelf


def test_hungarian_matches_brute_force():
    rng = random.Random(0)
    for n_rows, n_cols in [(3, 3), (3, 5), (5, 3), (4, 4)]:
        for _ in range(30):
            cost = [[rng.randint(0, 50) for _ in range(n_cols)] for _ in range(n_rows)]
            pairs = hungarian(cost)
            assert len(pairs) == min(n_rows, n_cols)
            assert len({i for i, _ in pairs}) == len(pairs)
            assert len({j for _, j in pairs}) == len(pairs)
            if n_rows <= n_cols:
                brute = min(
                    sum(cost[i][perm[i]] for i in range(n_rows))
                    for perm in itertools.permutations(range(n_cols), n_rows)
                )
            else:
                brute = min(
                    sum(cost[perm[j]][j] for j in range(n_cols))
                    for perm in itertools.permutations(range(n_rows), n_cols)
                )
            assert assignment_cost(cost, pairs) == brute


def test_hungarian_empty():
    assert hungarian([]) == []
    assert hungarian([[]]) == []
