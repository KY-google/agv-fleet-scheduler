"""Warehouse layout for the multi-AGV scheduling system.

The warehouse is modelled as a 60 x 40 grid.  Each cell represents
0.5 m x 0.5 m, so the floor is 30 m x 20 m -- the size of a small
e-commerce fulfilment centre.

Layout (x grows right, y grows down)::

    +----------------------------------------------------------+
    | P            shelf      shelf       shelf             D  |
    | P            shelf      shelf       shelf             D  |
    | P            shelf      shelf       shelf             D  |
    | P            shelf      shelf       shelf             D  |
    |        C                C                C               |
    +----------------------------------------------------------+

    P = pickup station (left wall)   D = drop-off station (right wall)
    C = charging pile (bottom aisle)

Horizontal aisles between shelf bands are 5 cells (2.5 m) wide, while
the vertical gaps between shelf blocks are only 4 cells (2.0 m), which
is where head-on conflicts between AGVs naturally occur.
"""

from __future__ import annotations

from dataclasses import dataclass, field

Cell = tuple[int, int]

CELL_SIZE_M = 0.5


@dataclass(frozen=True)
class Warehouse:
    width: int = 60
    height: int = 40
    obstacles: frozenset[Cell] = field(default_factory=frozenset)
    pickups: tuple[Cell, ...] = ()
    dropoffs: tuple[Cell, ...] = ()
    chargers: tuple[Cell, ...] = ()
    agv_starts: tuple[Cell, ...] = ()

    def in_bounds(self, cell: Cell) -> bool:
        x, y = cell
        return 0 <= x < self.width and 0 <= y < self.height

    def is_free(self, cell: Cell) -> bool:
        return self.in_bounds(cell) and cell not in self.obstacles

    def neighbours(self, cell: Cell) -> list[Cell]:
        x, y = cell
        return [
            nxt
            for nxt in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1))
            if self.is_free(nxt)
        ]

    def to_dict(self) -> dict:
        return {
            "width": self.width,
            "height": self.height,
            "cell_size_m": CELL_SIZE_M,
            "obstacles": sorted(self.obstacles),
            "pickups": list(self.pickups),
            "dropoffs": list(self.dropoffs),
            "chargers": list(self.chargers),
        }


def build_warehouse() -> Warehouse:
    """Create the default warehouse used by every experiment."""
    width, height = 60, 40
    obstacles: set[Cell] = set()

    # Border walls.
    for x in range(width):
        obstacles.add((x, 0))
        obstacles.add((x, height - 1))
    for y in range(height):
        obstacles.add((0, y))
        obstacles.add((width - 1, y))

    # Shelf blocks: three columns x three bands.
    shelf_columns = [(9, 21), (27, 39), (45, 53)]   # inclusive x ranges
    shelf_bands = [(6, 9), (15, 18), (24, 27)]      # inclusive y ranges
    for x0, x1 in shelf_columns:
        for y0, y1 in shelf_bands:
            for x in range(x0, x1 + 1):
                for y in range(y0, y1 + 1):
                    obstacles.add((x, y))

    pickups = tuple((2, y) for y in (7, 16, 25, 33))
    dropoffs = tuple((57, y) for y in (7, 16, 25, 33))
    chargers = tuple((x, 37) for x in (12, 30, 48))
    agv_starts = tuple((x, 34) for x in (12, 30, 48))

    return Warehouse(
        width=width,
        height=height,
        obstacles=frozenset(obstacles),
        pickups=pickups,
        dropoffs=dropoffs,
        chargers=chargers,
        agv_starts=agv_starts,
    )
