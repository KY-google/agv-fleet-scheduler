#!/usr/bin/env python3
"""Run the full experiment suite and regenerate every result artefact.

Usage:  PYTHONPATH=src python3 scripts/run_experiment.py
"""

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from agv_fleet.reporting import (  # noqa: E402
    run_experiment,
    sweep_dispatch_interval,
    write_chart,
    write_dashboard,
    write_results,
)

ROOT = Path(__file__).resolve().parents[1]


def main() -> None:
    results = ROOT / "results"
    print("Running 10 seeds x 2 strategies ...")
    experiment = run_experiment()
    print("Sweeping dispatch interval ...")
    sweep = sweep_dispatch_interval()
    write_results(experiment, sweep, results)
    chart = write_chart(experiment, results)
    dashboard = write_dashboard(results)
    print(json.dumps(experiment["summary"], indent=2))
    print("Improvement (Hungarian vs greedy, %):",
          experiment["improvement_pct_hungarian_vs_greedy"])
    print("Chart:", chart)
    print("Dashboard:", dashboard)


if __name__ == "__main__":
    main()
