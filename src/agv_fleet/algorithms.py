"""Core algorithms: A* path planning and Hungarian task assignment.

Both are implemented from scratch with only the standard library so the
project runs anywhere Python 3.10+ is available, and so the implementation stays easy to audit.
"""

from __future__ import annotations

import heapq
import itertools

from .warehouse import Cell, Warehouse


def manhattan(a: Cell, b: Cell) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def astar(
    warehouse: Warehouse,
    start: Cell,
    goal: Cell,
    dynamic_obstacles: frozenset[Cell] = frozenset(),
) -> list[Cell]:
    """Shortest path from ``start`` to ``goal`` (excluding ``start``).

    A* with a Manhattan-distance heuristic, which is admissible and
    consistent on a 4-connected grid, so the returned path is optimal.
    ``dynamic_obstacles`` lets the traffic manager re-plan around other
    AGVs.  Returns an empty list when start == goal or no path exists.
    """
    if start == goal:
        return []
    if not warehouse.is_free(goal):
        return []

    counter = itertools.count()
    open_heap: list[tuple[int, int, int, Cell]] = []
    heapq.heappush(open_heap, (manhattan(start, goal), 0, next(counter), start))
    came_from: dict[Cell, Cell] = {}
    g_score: dict[Cell, int] = {start: 0}
    closed: set[Cell] = set()

    while open_heap:
        _, g, _, current = heapq.heappop(open_heap)
        if current == goal:
            path: list[Cell] = []
            node = current
            while node != start:
                path.append(node)
                node = came_from[node]
            path.reverse()
            return path
        if current in closed:
            continue
        closed.add(current)
        for nxt in warehouse.neighbours(current):
            if nxt in dynamic_obstacles and nxt != goal:
                continue
            tentative = g + 1
            if tentative < g_score.get(nxt, 1 << 30):
                g_score[nxt] = tentative
                came_from[nxt] = current
                f = tentative + manhattan(nxt, goal)
                heapq.heappush(open_heap, (f, tentative, next(counter), nxt))
    return []


def path_length(
    warehouse: Warehouse, start: Cell, goal: Cell
) -> int:
    """Optimal travel distance in cells; a large number if unreachable."""
    if start == goal:
        return 0
    path = astar(warehouse, start, goal)
    return len(path) if path else 10 ** 6


def hungarian(cost: list[list[float]]) -> list[tuple[int, int]]:
    """Minimum-cost assignment for a rectangular cost matrix.

    Implements the O(n^3) Hungarian (Kuhn-Munkres) algorithm with
    potentials.  ``cost[i][j]`` is the cost of assigning row ``i`` to
    column ``j``.  Returns a list of ``(row, column)`` pairs covering
    the smaller side of the matrix.
    """
    if not cost or not cost[0]:
        return []
    n_rows, n_cols = len(cost), len(cost[0])
    n = max(n_rows, n_cols)

    # Pad to a square matrix with zero-cost dummy rows/columns.
    a = [[0.0] * (n + 1) for _ in range(n + 1)]  # 1-indexed
    for i in range(n_rows):
        for j in range(n_cols):
            a[i + 1][j + 1] = float(cost[i][j])

    u = [0.0] * (n + 1)
    v = [0.0] * (n + 1)
    p = [0] * (n + 1)    # p[j] = row matched to column j
    way = [0] * (n + 1)

    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = [float("inf")] * (n + 1)
        used = [False] * (n + 1)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = float("inf")
            j1 = -1
            for j in range(1, n + 1):
                if used[j]:
                    continue
                cur = a[i0][j] - u[i0] - v[j]
                if cur < minv[j]:
                    minv[j] = cur
                    way[j] = j0
                if minv[j] < delta:
                    delta = minv[j]
                    j1 = j
            for j in range(n + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while j0:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1

    pairs = []
    for j in range(1, n + 1):
        i = p[j]
        if i and i <= n_rows and j <= n_cols:
            pairs.append((i - 1, j - 1))
    return sorted(pairs)


def assignment_cost(cost: list[list[float]], pairs: list[tuple[int, int]]) -> float:
    return sum(cost[i][j] for i, j in pairs)
