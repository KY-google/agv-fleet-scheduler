import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from agv_fleet.simulation import simulate


def test_all_tasks_complete_without_collisions():
    for strategy in ("greedy", "hungarian"):
        for seed in (1, 7, 42):
            result = simulate(strategy, seed=seed, record_trace=True)
            m = result.metrics
            assert m["tasks_completed"] == m["tasks_total"] == 20
            assert m["collisions"] == 0
            # No two AGVs ever share a cell, in any recorded frame.
            for frame in result.trace:
                positions = [(a["x"], a["y"]) for a in frame["agvs"]]
                assert len(set(positions)) == len(positions)
                assert all(0 <= a["battery"] <= 100 for a in frame["agvs"])


def test_hungarian_not_worse_on_average():
    greedy = [simulate("greedy", seed=s).metrics for s in range(1, 6)]
    hungarian = [simulate("hungarian", seed=s).metrics for s in range(1, 6)]
    g = sum(m["total_distance_m"] for m in greedy) / len(greedy)
    h = sum(m["total_distance_m"] for m in hungarian) / len(hungarian)
    assert h < g


def test_deterministic():
    a = simulate("hungarian", seed=42).metrics
    b = simulate("hungarian", seed=42).metrics
    assert a == b
