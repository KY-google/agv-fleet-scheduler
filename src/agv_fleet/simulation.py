"""Discrete-time multi-AGV fleet simulation.

One tick = one second.  Each tick every AGV may move one cell
(0.5 m), i.e. a cruising speed of 0.5 m/s, which is conservative for a
warehouse AGV and keeps the traffic interactions easy to reason about.

The engine is deliberately decoupled from any robot middleware: the
scheduler consumes vehicle states and emits goals, exactly the same
interface a ROS 2 / Nav2 adapter would expose (see
docs/ros2_migration.md).
"""

from __future__ import annotations

import random
from dataclasses import dataclass, field
from enum import Enum

from .algorithms import astar, hungarian
from .warehouse import CELL_SIZE_M, Cell, Warehouse, build_warehouse


class AGVState(Enum):
    IDLE = "IDLE"
    TO_PICKUP = "TO_PICKUP"
    LOADING = "LOADING"
    TO_DROPOFF = "TO_DROPOFF"
    UNLOADING = "UNLOADING"
    TO_CHARGER = "TO_CHARGER"
    CHARGING = "CHARGING"
    TO_PARKING = "TO_PARKING"


@dataclass
class Task:
    task_id: int
    pickup: Cell
    dropoff: Cell
    created_tick: int
    priority: int = 1                 # 3 = urgent, 1 = normal
    status: str = "PENDING"           # PENDING / ASSIGNED / DONE
    assigned_agv: int | None = None
    assigned_tick: int | None = None
    completed_tick: int | None = None


@dataclass
class AGV:
    agv_id: int
    pos: Cell
    battery: float
    state: AGVState = AGVState.IDLE
    path: list[Cell] = field(default_factory=list)
    goal: Cell | None = None
    task: Task | None = None
    timer: int = 0                    # loading / unloading countdown
    charger: Cell | None = None
    distance_cells: int = 0
    traffic_wait_ticks: int = 0
    consecutive_wait: int = 0
    blocked_by: int | None = None
    busy_ticks: int = 0
    charging_events: int = 0
    tasks_done: int = 0


@dataclass(frozen=True)
class SimConfig:
    n_agvs: int = 3
    n_tasks: int = 20
    seed: int = 42
    strategy: str = "hungarian"       # "greedy" | "hungarian"
    dispatch_interval: int = 1        # event-driven; swept in experiments
    arrival_interval: int = 12        # mean ticks between task arrivals
    load_ticks: int = 3
    battery_threshold: float = 22.0   # % -> go and charge
    battery_target: float = 85.0      # % -> back to work
    drain_empty: float = 0.07         # % per cell travelled
    drain_loaded: float = 0.10
    charge_rate: float = 1.5          # % per tick
    max_ticks: int = 20000


@dataclass
class SimulationResult:
    strategy: str
    seed: int
    metrics: dict
    trace: list[dict] = field(default_factory=list)
    events: list[dict] = field(default_factory=list)
    warehouse: dict = field(default_factory=dict)


def generate_tasks(warehouse: Warehouse, config: SimConfig) -> list[Task]:
    """Deterministic task stream; identical for both strategies."""
    rng = random.Random(config.seed)
    tasks = []
    for i in range(config.n_tasks):
        tasks.append(
            Task(
                task_id=i + 1,
                pickup=rng.choice(warehouse.pickups),
                dropoff=rng.choice(warehouse.dropoffs),
                created_tick=i * config.arrival_interval + rng.randint(0, 5),
                priority=3 if rng.random() < 0.2 else 1,
            )
        )
    return tasks


class FleetSimulation:
    def __init__(self, config: SimConfig, warehouse: Warehouse | None = None):
        self.config = config
        self.warehouse = warehouse or build_warehouse()
        initial_battery = [62.0, 48.0, 36.0, 75.0, 55.0]
        self.agvs = [
            AGV(
                agv_id=i,
                pos=self.warehouse.agv_starts[i % len(self.warehouse.agv_starts)],
                battery=initial_battery[i % len(initial_battery)],
            )
            for i in range(config.n_agvs)
        ]
        self.tasks = generate_tasks(self.warehouse, config)
        self.tick = 0
        self.collisions = 0
        self.deadlocks_resolved = 0
        self.events: list[dict] = []
        self.trace: list[dict] = []
        self._dist_cache: dict[tuple[Cell, Cell], int] = {}

    # ------------------------------------------------------------------
    # helpers
    # ------------------------------------------------------------------
    def distance(self, start: Cell, goal: Cell) -> int:
        key = (start, goal)
        if key not in self._dist_cache:
            path = astar(self.warehouse, start, goal)
            self._dist_cache[key] = len(path) if path or start == goal else 10 ** 6
        return self._dist_cache[key]

    def log(self, kind: str, message: str) -> None:
        self.events.append({"tick": self.tick, "kind": kind, "message": message})

    def plan(self, agv: AGV, goal: Cell, avoid_others: bool = False) -> None:
        dynamic = (
            frozenset(a.pos for a in self.agvs if a.agv_id != agv.agv_id)
            if avoid_others
            else frozenset()
        )
        agv.goal = goal
        agv.path = astar(self.warehouse, agv.pos, goal, dynamic)
        if not agv.path and agv.pos != goal and avoid_others:
            agv.path = astar(self.warehouse, agv.pos, goal)

    # ------------------------------------------------------------------
    # scheduling
    # ------------------------------------------------------------------
    def _send_to_charge(self, agv: AGV) -> bool:
        taken = {a.charger for a in self.agvs if a.charger is not None}
        free = [c for c in self.warehouse.chargers if c not in taken]
        if not free:
            return False
        charger = min(free, key=lambda c: self.distance(agv.pos, c))
        agv.charger = charger
        agv.state = AGVState.TO_CHARGER
        agv.charging_events += 1
        self.plan(agv, charger)
        self.log("charge", f"AGV-{agv.agv_id + 1} battery {agv.battery:.0f}% -> charging")
        return True

    def _feasible(self, agv: AGV, task: Task) -> bool:
        """Battery feasibility check before dispatch (safety reserve)."""
        cells = self.distance(agv.pos, task.pickup) + self.distance(
            task.pickup, task.dropoff
        )
        needed = cells * 0.12 + 6.0
        return agv.battery >= needed

    def dispatch(self) -> None:
        pending = [
            t
            for t in self.tasks
            if t.status == "PENDING" and t.created_tick <= self.tick
        ]
        idle = [a for a in self.agvs if a.state in (AGVState.IDLE, AGVState.TO_PARKING)]

        # Low-battery vehicles leave the pool first.
        available: list[AGV] = []
        for agv in idle:
            if agv.battery < self.config.battery_threshold:
                if not self._send_to_charge(agv):
                    available.append(agv)  # all chargers busy: keep working
            else:
                available.append(agv)
        if not pending or not available:
            return

        pending.sort(key=lambda t: (-t.priority, t.created_tick, t.task_id))
        assignments: list[tuple[AGV, Task]] = []

        if self.config.strategy == "greedy":
            # Baseline: in arrival order, nearest idle AGV wins.
            pool = list(available)
            for task in pending:
                feasible = [a for a in pool if self._feasible(a, task)]
                if not feasible:
                    continue
                best = min(feasible, key=lambda a: self.distance(a.pos, task.pickup))
                assignments.append((best, task))
                pool.remove(best)
                if not pool:
                    break
        else:
            # Optimised: global minimum-cost matching.  The cost blends
            # empty travel, loaded travel, waiting age, urgency and a
            # battery penalty, so the optimiser cannot starve old tasks
            # or drain a nearly-empty vehicle.
            cost: list[list[float]] = []
            for agv in available:
                row = []
                for task in pending:
                    if not self._feasible(agv, task):
                        row.append(100000.0)
                        continue
                    age = self.tick - task.created_tick
                    c = (
                        self.distance(agv.pos, task.pickup)
                        + 0.25 * self.distance(task.pickup, task.dropoff)
                        - min(15.0, 0.08 * age)
                        - 4.0 * (task.priority - 1)
                        + max(0.0, 35.0 - agv.battery) * 0.3
                    )
                    row.append(max(0.1, c))
                cost.append(row)
            for i, j in hungarian(cost):
                if cost[i][j] < 100000.0:
                    assignments.append((available[i], pending[j]))

        for agv, task in assignments:
            task.status = "ASSIGNED"
            task.assigned_agv = agv.agv_id
            task.assigned_tick = self.tick
            agv.task = task
            agv.state = AGVState.TO_PICKUP
            self.plan(agv, task.pickup)
            self.log(
                "dispatch",
                f"Task #{task.task_id} -> AGV-{agv.agv_id + 1} "
                f"(priority {task.priority})",
            )

    # ------------------------------------------------------------------
    # traffic management
    # ------------------------------------------------------------------
    def _relocate_idle(self, agv: AGV) -> bool:
        """Move an idle AGV off a station / out of another vehicle's way.

        Idle vehicles must never squat on a pickup, drop-off or charger
        cell: in a real fleet that is the single most common cause of
        a permanently blocked station.  The vehicle drives to the
        nearest staging cell that is not a station, not occupied and
        not another vehicle's goal.  Dispatch may interrupt the move.
        """
        stations = (
            set(self.warehouse.pickups)
            | set(self.warehouse.dropoffs)
            | set(self.warehouse.chargers)
        )
        occupied = {a.pos for a in self.agvs if a.agv_id != agv.agv_id}
        goals = {a.goal for a in self.agvs if a.agv_id != agv.agv_id and a.goal}
        # Breadth-first search for the nearest acceptable staging cell.
        from collections import deque

        queue: deque[tuple[Cell, int]] = deque([(agv.pos, 0)])
        seen = {agv.pos}
        while queue:
            cell, depth = queue.popleft()
            if (
                depth >= 3
                and cell not in stations
                and cell not in occupied
                and cell not in goals
            ):
                agv.state = AGVState.TO_PARKING
                self.plan(agv, cell, avoid_others=True)
                return bool(agv.path)
            if depth < 12:
                for nxt in self.warehouse.neighbours(cell):
                    if nxt not in seen:
                        seen.add(nxt)
                        queue.append((nxt, depth + 1))
        return False

    def _try_yield(self, agv: AGV, occupied: set[Cell]) -> bool:
        """Deadlock escape: step aside into a free neighbouring cell."""
        blocker = next((a for a in self.agvs if a.agv_id == agv.blocked_by), None)
        blocker_path = set(blocker.path[:6]) if blocker else set()
        candidates = [
            c
            for c in self.warehouse.neighbours(agv.pos)
            if c not in occupied and c not in blocker_path
        ]
        if not candidates:
            candidates = [
                c for c in self.warehouse.neighbours(agv.pos) if c not in occupied
            ]
        if not candidates:
            return False
        agv.pos = candidates[0]
        agv.distance_cells += 1
        agv.path = []
        agv.consecutive_wait = 0
        self.deadlocks_resolved += 1
        self.log("deadlock", f"AGV-{agv.agv_id + 1} yielded to break a deadlock")
        return True

    def move_vehicles(self) -> None:
        moving = [
            a
            for a in self.agvs
            if a.state in (AGVState.TO_PICKUP, AGVState.TO_DROPOFF, AGVState.TO_CHARGER, AGVState.TO_PARKING)
        ]
        # Longest-waiting vehicle moves first: prevents starvation.
        moving.sort(key=lambda a: (-a.consecutive_wait, a.agv_id))
        current_positions = {a.pos: a.agv_id for a in self.agvs}
        reserved: set[Cell] = set()

        for agv in moving:
            if not agv.path:
                if agv.goal is not None and agv.pos != agv.goal:
                    self.plan(agv, agv.goal, avoid_others=True)
                if not agv.path:
                    continue
            nxt = agv.path[0]
            blocker_id = current_positions.get(nxt)
            if nxt in reserved or (blocker_id is not None and blocker_id != agv.agv_id):
                agv.traffic_wait_ticks += 1
                agv.consecutive_wait += 1
                agv.blocked_by = blocker_id
                blocker = next(
                    (a for a in self.agvs if a.agv_id == blocker_id), None
                )
                if blocker is not None and blocker.state == AGVState.IDLE:
                    # Not a deadlock: the blocker is parked in the way.
                    self._relocate_idle(blocker)
                elif (
                    agv.consecutive_wait >= 6
                    and blocker is not None
                    and blocker.consecutive_wait >= 3
                    and agv.agv_id > blocker.agv_id  # deterministic yielder
                ):
                    # Mutual wait = genuine deadlock.  Exactly one
                    # vehicle (the higher id) steps aside.
                    occupied = set(current_positions) | reserved
                    if self._try_yield(agv, occupied):
                        reserved.add(agv.pos)
                        current_positions[agv.pos] = agv.agv_id
                        if agv.goal is not None:
                            self.plan(agv, agv.goal, avoid_others=True)
                        continue
                if agv.consecutive_wait in (10, 20, 30) and agv.goal is not None:
                    self.plan(agv, agv.goal, avoid_others=True)
                continue
            # Approved move: reserve the destination cell (time-window
            # reservation for this tick) so no two AGVs can ever enter
            # the same cell, and head-on swaps are impossible because a
            # destination may not be another vehicle's current cell.
            reserved.add(nxt)
            agv.pos = nxt
            agv.path.pop(0)
            agv.distance_cells += 1
            agv.consecutive_wait = 0
            agv.blocked_by = None
            agv.battery = max(
                0.0,
                agv.battery
                - (
                    self.config.drain_loaded
                    if agv.state == AGVState.TO_DROPOFF
                    else self.config.drain_empty
                ),
            )

    # ------------------------------------------------------------------
    # state machine
    # ------------------------------------------------------------------
    def update_states(self) -> None:
        for agv in self.agvs:
            if agv.state not in (AGVState.IDLE, AGVState.CHARGING, AGVState.TO_PARKING):
                agv.busy_ticks += 1
            if agv.state == AGVState.TO_PICKUP and not agv.path and agv.task:
                if agv.pos == agv.task.pickup:
                    agv.state = AGVState.LOADING
                    agv.timer = self.config.load_ticks
            elif agv.state == AGVState.LOADING:
                agv.timer -= 1
                if agv.timer <= 0 and agv.task:
                    agv.state = AGVState.TO_DROPOFF
                    self.plan(agv, agv.task.dropoff)
            elif agv.state == AGVState.TO_DROPOFF and not agv.path and agv.task:
                if agv.pos == agv.task.dropoff:
                    agv.state = AGVState.UNLOADING
                    agv.timer = self.config.load_ticks
            elif agv.state == AGVState.UNLOADING:
                agv.timer -= 1
                if agv.timer <= 0 and agv.task:
                    agv.task.status = "DONE"
                    agv.task.completed_tick = self.tick
                    agv.tasks_done += 1
                    self.log(
                        "done",
                        f"Task #{agv.task.task_id} completed by AGV-{agv.agv_id + 1}",
                    )
                    agv.task = None
                    agv.state = AGVState.IDLE
            elif agv.state == AGVState.TO_CHARGER and not agv.path:
                if agv.charger is not None and agv.pos == agv.charger:
                    agv.state = AGVState.CHARGING
            elif agv.state == AGVState.CHARGING:
                agv.battery = min(100.0, agv.battery + self.config.charge_rate)
                if agv.battery >= self.config.battery_target:
                    agv.charger = None
                    agv.state = AGVState.IDLE
                    self.log("charge", f"AGV-{agv.agv_id + 1} charged and back to work")
            elif agv.state == AGVState.TO_PARKING and not agv.path:
                agv.state = AGVState.IDLE
            elif agv.state == AGVState.IDLE:
                stations = (
                    set(self.warehouse.pickups)
                    | set(self.warehouse.dropoffs)
                    | set(self.warehouse.chargers)
                )
                if agv.pos in stations:
                    self._relocate_idle(agv)

    # ------------------------------------------------------------------
    def record_trace(self) -> None:
        self.trace.append(
            {
                "tick": self.tick,
                "agvs": [
                    {
                        "id": a.agv_id,
                        "x": a.pos[0],
                        "y": a.pos[1],
                        "state": a.state.value,
                        "battery": round(a.battery, 1),
                        "task": a.task.task_id if a.task else None,
                    }
                    for a in self.agvs
                ],
                "pending": sum(
                    1
                    for t in self.tasks
                    if t.status == "PENDING" and t.created_tick <= self.tick
                ),
                "completed": sum(1 for t in self.tasks if t.status == "DONE"),
            }
        )

    def run(self, record_trace: bool = False) -> SimulationResult:
        while self.tick < self.config.max_ticks:
            if all(t.status == "DONE" for t in self.tasks):
                break
            if self.tick % self.config.dispatch_interval == 0:
                self.dispatch()
            self.move_vehicles()
            self.update_states()
            positions = [a.pos for a in self.agvs]
            if len(set(positions)) != len(positions):
                self.collisions += 1
            if record_trace:
                self.record_trace()
            self.tick += 1

        done = [t for t in self.tasks if t.status == "DONE"]
        makespan = max((t.completed_tick or 0) for t in done) if done else self.tick
        metrics = {
            "strategy": self.config.strategy,
            "seed": self.config.seed,
            "tasks_total": len(self.tasks),
            "tasks_completed": len(done),
            "completion_rate": round(len(done) / len(self.tasks), 4),
            "makespan_s": makespan,
            "avg_flow_time_s": round(
                sum((t.completed_tick or 0) - t.created_tick for t in done) / len(done), 1
            )
            if done
            else None,
            "avg_wait_for_dispatch_s": round(
                sum((t.assigned_tick or 0) - t.created_tick for t in done) / len(done), 1
            )
            if done
            else None,
            "total_distance_m": round(
                sum(a.distance_cells for a in self.agvs) * CELL_SIZE_M, 1
            ),
            "traffic_wait_s": sum(a.traffic_wait_ticks for a in self.agvs),
            "deadlocks_resolved": self.deadlocks_resolved,
            "collisions": self.collisions,
            "charging_events": sum(a.charging_events for a in self.agvs),
            "fleet_utilisation": round(
                sum(a.busy_ticks for a in self.agvs)
                / max(1, makespan * len(self.agvs)),
                4,
            ),
            "tasks_per_agv": [a.tasks_done for a in self.agvs],
        }
        return SimulationResult(
            strategy=self.config.strategy,
            seed=self.config.seed,
            metrics=metrics,
            trace=self.trace,
            events=self.events,
            warehouse=self.warehouse.to_dict(),
        )


def simulate(
    strategy: str = "hungarian",
    seed: int = 42,
    n_tasks: int = 20,
    record_trace: bool = False,
) -> SimulationResult:
    config = SimConfig(strategy=strategy, seed=seed, n_tasks=n_tasks)
    return FleetSimulation(config).run(record_trace=record_trace)
