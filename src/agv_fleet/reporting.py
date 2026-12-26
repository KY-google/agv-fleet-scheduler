"""Experiment runner, charts and the interactive monitoring dashboard."""

from __future__ import annotations

import csv
import json
import statistics
from pathlib import Path

from .simulation import FleetSimulation, SimConfig, simulate

METRIC_KEYS = [
    "makespan_s",
    "avg_flow_time_s",
    "avg_wait_for_dispatch_s",
    "total_distance_m",
    "traffic_wait_s",
    "deadlocks_resolved",
    "collisions",
    "charging_events",
    "fleet_utilisation",
]


def run_experiment(seeds: range = range(1, 11), n_tasks: int = 20) -> dict:
    """Run both strategies on identical task streams and compare."""
    rows: list[dict] = []
    for seed in seeds:
        for strategy in ("greedy", "hungarian"):
            result = FleetSimulation(
                SimConfig(strategy=strategy, seed=seed, n_tasks=n_tasks)
            ).run()
            rows.append(result.metrics)

    summary: dict[str, dict] = {}
    for strategy in ("greedy", "hungarian"):
        subset = [r for r in rows if r["strategy"] == strategy]
        summary[strategy] = {
            key: {
                "mean": round(statistics.mean(r[key] for r in subset), 2),
                "std": round(statistics.pstdev(r[key] for r in subset), 2),
            }
            for key in METRIC_KEYS
        }
        summary[strategy]["completion_rate"] = round(
            statistics.mean(r["completion_rate"] for r in subset), 4
        )

    improvement = {}
    for key in ("makespan_s", "avg_flow_time_s", "total_distance_m"):
        base = summary["greedy"][key]["mean"]
        opt = summary["hungarian"][key]["mean"]
        improvement[key] = round((base - opt) / base * 100, 2)

    return {
        "config": {"seeds": list(seeds), "n_tasks": n_tasks, "n_agvs": 3},
        "summary": summary,
        "improvement_pct_hungarian_vs_greedy": improvement,
        "runs": rows,
    }


def sweep_dispatch_interval(intervals=(1, 4, 8, 16, 24), seeds=range(1, 11)) -> list[dict]:
    """How much does a dispatch batching window help or hurt?"""
    out = []
    for interval in intervals:
        for strategy in ("greedy", "hungarian"):
            metrics = [
                FleetSimulation(
                    SimConfig(strategy=strategy, seed=s, dispatch_interval=interval)
                ).run().metrics
                for s in seeds
            ]
            out.append(
                {
                    "dispatch_interval_s": interval,
                    "strategy": strategy,
                    "makespan_s": round(statistics.mean(m["makespan_s"] for m in metrics), 1),
                    "avg_flow_time_s": round(
                        statistics.mean(m["avg_flow_time_s"] for m in metrics), 1
                    ),
                    "total_distance_m": round(
                        statistics.mean(m["total_distance_m"] for m in metrics), 1
                    ),
                }
            )
    return out


def write_results(experiment: dict, sweep: list[dict], out_dir: Path) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "experiment_summary.json").write_text(
        json.dumps({"experiment": experiment, "dispatch_sweep": sweep}, indent=2),
        encoding="utf-8",
    )
    with (out_dir / "experiment_runs.csv").open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(experiment["runs"][0].keys()))
        writer.writeheader()
        writer.writerows(experiment["runs"])


def write_chart(experiment: dict, out_dir: Path) -> Path | None:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return None
    labels = ["Makespan (s)", "Avg flow time (s)", "Total distance (m)"]
    keys = ["makespan_s", "avg_flow_time_s", "total_distance_m"]
    greedy = [experiment["summary"]["greedy"][k]["mean"] for k in keys]
    hungarian = [experiment["summary"]["hungarian"][k]["mean"] for k in keys]
    greedy_err = [experiment["summary"]["greedy"][k]["std"] for k in keys]
    hungarian_err = [experiment["summary"]["hungarian"][k]["std"] for k in keys]

    fig, axes = plt.subplots(1, 3, figsize=(11, 3.6))
    for ax, label, g, h, ge, he in zip(
        axes, labels, greedy, hungarian, greedy_err, hungarian_err
    ):
        bars = ax.bar(
            ["Greedy\n(nearest-first)", "Hungarian\n(optimised)"],
            [g, h],
            yerr=[ge, he],
            capsize=4,
            color=["#8a94a6", "#2563eb"],
        )
        ax.set_title(label, fontsize=10)
        ax.set_ylim(0, max(g, h) * 1.25)
        for bar, value in zip(bars, [g, h]):
            ax.text(
                bar.get_x() + bar.get_width() / 2,
                value * 1.03,
                f"{value:.0f}",
                ha="center",
                fontsize=9,
            )
        ax.spines[["top", "right"]].set_visible(False)
    fig.suptitle("Multi-AGV scheduling: greedy vs Hungarian (10 seeds x 20 tasks)")
    fig.tight_layout()
    path = out_dir / "strategy_comparison.png"
    fig.savefig(path, dpi=180)
    plt.close(fig)
    return path


_DASHBOARD_TEMPLATE = """<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>多 AGV 调度系统 · 监控大屏</title>
<style>
 body{margin:0;font-family:system-ui,-apple-system,'Segoe UI',sans-serif;background:#0b1220;color:#e5edf7}
 header{padding:16px 20px 4px} h1{font-size:20px;margin:0} .sub{color:#93a4bb;font-size:13px;margin-top:4px}
 .wrap{display:flex;flex-wrap:wrap;gap:16px;padding:16px 20px}
 canvas{background:#111c30;border:1px solid #22314d;border-radius:12px;max-width:100%;height:auto}
 .panel{min-width:250px;flex:1}
 .card{background:#111c30;border:1px solid #22314d;border-radius:12px;padding:12px 14px;margin-bottom:12px}
 button{background:#2563eb;color:#fff;border:0;border-radius:8px;padding:8px 14px;cursor:pointer;font-size:14px}
 button.ghost{background:#1c2a44} button.active{background:#0ea5e9}
 input[type=range]{width:100%} .row{display:flex;gap:8px;align-items:center;flex-wrap:wrap}
 .metric{display:flex;justify-content:space-between;padding:3px 0;font-size:14px}
 .bar{height:8px;background:#22314d;border-radius:4px;overflow:hidden}.bar>i{display:block;height:100%;background:#22c55e}
 .agv{margin:8px 0;font-size:14px}.dot{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:6px}
 .legend{font-size:12px;color:#93a4bb;line-height:1.9}
</style></head><body>
<header><h1>面向智能仓储的多 AGV 任务调度与自主导航系统</h1>
<div class="sub">3 台 AGV · 20 个搬运任务 · A* 路径规划 · 匈牙利算法任务分配 · 交通冲突消解 · 低电量自动回充</div></header>
<div class="wrap">
 <div>
  <canvas id="cv" width="900" height="600"></canvas>
  <div class="row" style="margin-top:10px">
    <button id="play">▶ 播放</button>
    <button class="ghost" data-speed="1">1x</button>
    <button class="ghost" data-speed="4">4x</button>
    <button class="ghost" data-speed="12">12x</button>
    <span id="clock"></span>
  </div>
  <input id="scrub" type="range" min="0" value="0">
  <div class="legend">■ 货架 &nbsp; <span style="color:#f59e0b">■</span> 取货点 &nbsp;
  <span style="color:#a855f7">■</span> 卸货点 &nbsp; <span style="color:#22c55e">■</span> 充电桩</div>
 </div>
 <div class="panel">
  <div class="card"><div class="row">
    <button id="btnH" class="active">匈牙利优化调度</button>
    <button id="btnG" class="ghost">贪心基线调度</button>
  </div><div id="metrics" style="margin-top:10px"></div></div>
  <div class="card"><b>车辆状态</b><div id="agvs"></div></div>
  <div class="card"><b>任务进度</b><div id="tasks"></div></div>
 </div>
</div>
<script>
const DATA = __DATA__;
const COLORS=['#38bdf8','#fb7185','#facc15'];
let strategy='hungarian', frame=0, playing=false, speed=4, timer=null;
const cv=document.getElementById('cv'), ctx=cv.getContext('2d');
const W=DATA.warehouse, S=15;
function draw(){
  const run=DATA.runs[strategy], f=run.trace[Math.min(frame,run.trace.length-1)];
  ctx.clearRect(0,0,900,600);
  ctx.fillStyle='#16233c'; ctx.fillRect(0,0,900,600);
  ctx.fillStyle='#334155';
  for(const [x,y] of W.obstacles) ctx.fillRect(x*S,y*S,S-1,S-1);
  const mark=(pts,c)=>{ctx.fillStyle=c;for(const [x,y] of pts)ctx.fillRect(x*S+1,y*S+1,S-3,S-3)};
  mark(W.pickups,'#f59e0b'); mark(W.dropoffs,'#a855f7'); mark(W.chargers,'#22c55e');
  f.agvs.forEach((a,i)=>{
    ctx.beginPath(); ctx.arc(a.x*S+S/2,a.y*S+S/2,9,0,7);
    ctx.fillStyle=COLORS[i]; ctx.fill();
    ctx.fillStyle='#0b1220'; ctx.font='bold 11px sans-serif'; ctx.textAlign='center';
    ctx.fillText(String(i+1),a.x*S+S/2,a.y*S+S/2+4);
  });
  document.getElementById('clock').textContent='t = '+f.tick+' s';
  document.getElementById('scrub').max=run.trace.length-1;
  document.getElementById('scrub').value=frame;
  document.getElementById('agvs').innerHTML=f.agvs.map((a,i)=>
    `<div class="agv"><span class="dot" style="background:${COLORS[i]}"></span>AGV-${i+1}
     · ${a.state}${a.task?' · 任务 #'+a.task:''} · 电量 ${a.battery.toFixed(0)}%
     <div class="bar"><i style="width:${Math.max(0,a.battery)}%"></i></div></div>`).join('');
  document.getElementById('tasks').innerHTML=
    `<div class="metric"><span>已完成</span><b>${f.completed} / 20</b></div>
     <div class="metric"><span>待派单</span><b>${f.pending}</b></div>
     <div class="bar"><i style="width:${f.completed/20*100}%"></i></div>`;
  const m=run.metrics;
  document.getElementById('metrics').innerHTML=
    [['总完成时间',m.makespan_s+' s'],['平均任务流转时间',m.avg_flow_time_s+' s'],
     ['总行驶距离',m.total_distance_m+' m'],['交通等待',m.traffic_wait_s+' s'],
     ['死锁消解',m.deadlocks_resolved+' 次'],['碰撞',m.collisions+' 次'],
     ['充电事件',m.charging_events+' 次'],['车队利用率',(m.fleet_utilisation*100).toFixed(1)+'%']]
     .map(([k,v])=>`<div class="metric"><span>${k}</span><b>${v}</b></div>`).join('');
}
function setStrategy(s){strategy=s;frame=0;
  document.getElementById('btnH').className=s==='hungarian'?'active':'ghost';
  document.getElementById('btnG').className=s==='greedy'?'active':'ghost';draw();}
document.getElementById('btnH').onclick=()=>setStrategy('hungarian');
document.getElementById('btnG').onclick=()=>setStrategy('greedy');
document.getElementById('scrub').oninput=e=>{frame=+e.target.value;draw();};
document.querySelectorAll('[data-speed]').forEach(b=>b.onclick=()=>{speed=+b.dataset.speed;});
document.getElementById('play').onclick=function(){
  playing=!playing; this.textContent=playing?'⏸ 暂停':'▶ 播放';
  if(playing){timer=setInterval(()=>{frame+=speed;
    if(frame>=DATA.runs[strategy].trace.length){frame=DATA.runs[strategy].trace.length-1;
      playing=false;document.getElementById('play').textContent='▶ 播放';clearInterval(timer);}
    draw();},50);} else clearInterval(timer);};
draw();
</script></body></html>
"""


def write_dashboard(out_dir: Path, seed: int = 42) -> Path:
    runs = {}
    warehouse = None
    for strategy in ("greedy", "hungarian"):
        result = simulate(strategy, seed=seed, record_trace=True)
        runs[strategy] = {"metrics": result.metrics, "trace": result.trace}
        warehouse = result.warehouse
    data = {"warehouse": warehouse, "runs": runs}
    html = _DASHBOARD_TEMPLATE.replace("__DATA__", json.dumps(data))
    path = out_dir / "dashboard.html"
    path.write_text(html, encoding="utf-8")
    return path
