#!/usr/bin/env python3
"""Single-run demo: python3 scripts/run_demo.py [greedy|hungarian] [seed]"""

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from agv_fleet.simulation import simulate  # noqa: E402


def main() -> None:
    strategy = sys.argv[1] if len(sys.argv) > 1 else "hungarian"
    seed = int(sys.argv[2]) if len(sys.argv) > 2 else 42
    result = simulate(strategy, seed=seed, record_trace=True)
    print(json.dumps(result.metrics, indent=2, ensure_ascii=False))
    print(f"\n{len(result.events)} events; last 5:")
    for event in result.events[-5:]:
        print(f"  t={event['tick']:>5}s  {event['message']}")
    print("\nOpen results/dashboard.html in a browser to watch the replay.")


if __name__ == "__main__":
    main()
