#!/usr/bin/env python3
"""Orchestrate live Step C pilot and 5-seed fault-resilience sweeps with clean_sim resets."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "scripts"))
sys.path.insert(0, str(REPO_ROOT / "swarmnet_ros2" / "swarmnet_metrics"))

from step7_scale_run import _docker_cmd, dump_logs, run_fg, start_bg, stop_bg
from swarmnet_metrics.step_c_eval import (
    aggregate_sweep_cells,
    evaluate_repeat,
    find_failure_boundaries,
    load_csv_rows,
)

EVIDENCE_DIR = REPO_ROOT / "logs" / "evidence"
CLEAN_SIM_SCRIPT = REPO_ROOT / "scripts" / "clean_sim.sh"
CAPTURE_SCRIPT = REPO_ROOT / "scripts" / "capture_evidence.py"

DEFAULT_SEEDS = (101, 202, 303, 404, 505)
COORD_OUTAGES = (0.0, 2.0, 4.0, 8.0, 12.0)
OFFBOARD_DROP_RATES = (0.0, 0.50, 0.80, 0.90, 0.95, 1.0)
BEHAVIORS = ("hold_last_command", "degraded_safe_loiter")


def _fmt_num(value: float) -> str:
    return str(value).replace(".", "p")


def trial_id(
    *,
    tag: str,
    behavior_mode: str,
    link: str,
    outage_s: float,
    drop_rate: float,
    seed: int,
) -> str:
    mode_short = "hold" if behavior_mode == "hold_last_command" else "degraded"
    if link == "coordination":
        return f"{tag}_{mode_short}_coord_out{_fmt_num(outage_s)}s_s{seed}"
    return f"{tag}_{mode_short}_offb_drop{_fmt_num(drop_rate)}_s{seed}"


def run_single_trial(
    *,
    tag: str,
    behavior_mode: str,
    link: str,
    outage_s: float,
    drop_rate: float,
    seed: int,
    n_drones: int = 5,
    grid_width: int = 3,
    spacing: float = 2.0,
    altitude: float = 2.5,
    n_faulted: int = 2,
    recovery_horizon_s: float = 25.0,
    skip_existing: bool = False,
) -> dict:
    """Reset containers cleanly, run one live trial, evaluate metrics, and save artifacts."""
    tid = trial_id(
        tag=tag,
        behavior_mode=behavior_mode,
        link=link,
        outage_s=outage_s,
        drop_rate=drop_rate,
        seed=seed,
    )
    csv_host = EVIDENCE_DIR / f"{tid}_metrics.csv"
    summary_host = EVIDENCE_DIR / f"{tid}_summary.json"
    events_host = EVIDENCE_DIR / f"{tid}_events.json"
    eval_host = EVIDENCE_DIR / f"{tid}_eval.json"

    if skip_existing and eval_host.exists() and csv_host.exists() and events_host.exists():
        print(f"[step_c_sweep] Reusing existing {tid}", flush=True)
        return json.loads(eval_host.read_text(encoding="utf-8"))

    for p in (csv_host, summary_host, events_host, eval_host):
        p.unlink(missing_ok=True)

    print(
        f"\n==================== STEP C TRIAL: {tid} ====================",
        flush=True,
    )
    subprocess.run(["bash", str(CLEAN_SIM_SCRIPT)], cwd=str(REPO_ROOT.parent), check=True)

    ros_env = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
    bg_procs: list[tuple[str, str, subprocess.Popen]] = []

    try:
        bg_procs.append((
            "px4_sitl",
            f"{tid}_spawn",
            start_bg(
                "px4_sitl",
                f"{tid}_spawn",
                f"python3 /px4_config/scripts/drone_spawn.py "
                f"--n {n_drones} --grid-width {grid_width} --spacing {spacing} --altitude {altitude}",
            ),
        ))
        time.sleep(2.0)
        bg_procs.append((
            "px4_sitl",
            f"{tid}_truth",
            start_bg(
                "px4_sitl",
                f"{tid}_truth",
                "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
            ),
        ))
        bg_procs.append((
            "ros2_nodes",
            f"{tid}_mavros",
            start_bg(
                "ros2_nodes",
                f"{tid}_mavros",
                f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:={n_drones} px4_host:=px4_sitl",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            f"--n-drones {n_drones} --output /tmp/{tid}_params.yaml --port 17000 --settle 2.0 --timeout 240",
            timeout=260.0,
        )

        bg_procs.append((
            "ros2_nodes",
            f"{tid}_grid",
            start_bg(
                "ros2_nodes",
                f"{tid}_grid",
                f"{ros_env} && PYTHONUNBUFFERED=1 ros2 launch swarmnet_master swarm_grid.launch.py "
                f"n_drones:={n_drones} grid_width:={grid_width} spacing_m:={spacing} "
                f"altitude_m:={altitude} formation_preset:=grid use_hungarian:=true "
                f"rebalance_on_loss:=true stale_timeout_s:=2.5 min_separation_m:=1.2 "
                f"behavior_mode:={behavior_mode} follower_params_file:=/tmp/{tid}_params.yaml",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py takeoff "
            f"--n-drones {n_drones} --tolerance 0.50 --hold-stable-s 2.0 --timeout 240 --stagger-altitude 1.5",
            timeout=260.0,
        )

        collector = subprocess.Popen(
            _docker_cmd(
                "ros2_nodes",
                f"{ros_env} && exec /ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector "
                f"--ros-args -p n_drones:={n_drones} -p duration_s:=0.0 -p rate_hz:=10.0 "
                f"-p preserve_omitted_targets:=true "
                f"-p csv_path:=/evidence/{tid}_metrics.csv "
                f"-p summary_path:=/evidence/{tid}_summary.json",
            )
        )
        try:
            run_fg(
                "ros2_nodes",
                f"{ros_env} && python3 /swarmnet/scripts/step_c_driver.py "
                f"--n-drones {n_drones} --behavior-mode {behavior_mode} --link {link} "
                f"--outage-s {outage_s} --drop-rate {drop_rate} --n-faulted {n_faulted} "
                f"--seed {seed} --pre-hold-s 5.0 --recovery-horizon-s {recovery_horizon_s} "
                f"--output /evidence/{tid}_events.json",
                timeout=max(120.0, outage_s + recovery_horizon_s + 80.0),
            )
        finally:
            subprocess.run(
                _docker_cmd("ros2_nodes", "pkill -INT -f '/ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector' || true"),
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            try:
                collector.wait(timeout=15.0)
            except subprocess.TimeoutExpired:
                collector.terminate()
                collector.wait(timeout=10.0)

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py land "
            f"--n-drones {n_drones} --ignore-disconnected --timeout 120",
            timeout=140.0,
        )

        rows = load_csv_rows(csv_host)
        events = json.loads(events_host.read_text(encoding="utf-8"))
        evaluated = evaluate_repeat(
            rows=rows,
            events=events,
            n_drones=n_drones,
            recovery_horizon_s=recovery_horizon_s,
        )
        eval_host.write_text(json.dumps(evaluated, indent=2) + "\n", encoding="utf-8")
        print(f"[step_c_sweep] {tid} -> passed={evaluated['passed']} reasons={evaluated['failure_reasons']} min_sep={evaluated['min_separation_m']} rec_t={evaluated['recovery_time_s']} uptime={evaluated['offboard_uptime_pct']}", flush=True)
        return evaluated
    except Exception:
        dump_logs([(svc, name) for svc, name, _ in bg_procs])
        raise
    finally:
        stop_bg(bg_procs)


def _trial_plan(args: argparse.Namespace) -> list[dict]:
    if args.suite == "pilot":
        return [
            {"behavior_mode": "hold_last_command", "link": "coordination", "outage_s": 0.0, "drop_rate": 1.0, "seed": 101},
            {"behavior_mode": "degraded_safe_loiter", "link": "coordination", "outage_s": 8.0, "drop_rate": 1.0, "seed": 101},
            {"behavior_mode": "hold_last_command", "link": "offboard", "outage_s": 8.0, "drop_rate": 0.95, "seed": 101},
        ]
    trials: list[dict] = []
    if args.suite in ("coordination", "all"):
        outages = args.outages if args.outages else list(COORD_OUTAGES)
        behaviors = args.behaviors if args.behaviors else list(BEHAVIORS)
        for behavior in behaviors:
            for outage_s in outages:
                for seed in args.seeds:
                    trials.append(
                        {
                            "behavior_mode": behavior,
                            "link": "coordination",
                            "outage_s": float(outage_s),
                            "drop_rate": 1.0,
                            "seed": int(seed),
                        }
                    )
    if args.suite in ("offboard", "all"):
        drop_rates = args.drop_rates if args.drop_rates else list(OFFBOARD_DROP_RATES)
        behaviors = args.behaviors if args.behaviors else list(BEHAVIORS)
        for behavior in behaviors:
            for drop_rate in drop_rates:
                for seed in args.seeds:
                    trials.append(
                        {
                            "behavior_mode": behavior,
                            "link": "offboard",
                            "outage_s": 8.0,
                            "drop_rate": float(drop_rate),
                            "seed": int(seed),
                        }
                    )
    return trials


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", choices=["pilot", "coordination", "offboard", "all"], required=True)
    parser.add_argument("--tag", default="step_c")
    parser.add_argument("--behaviors", nargs="+", default=None)
    parser.add_argument("--outages", type=float, nargs="+", default=None)
    parser.add_argument("--drop-rates", type=float, nargs="+", default=None)
    parser.add_argument("--seeds", type=int, nargs="+", default=list(DEFAULT_SEEDS))
    parser.add_argument("--skip-existing", action="store_true")
    parser.add_argument("--summary-output", type=Path, default=None)
    args = parser.parse_args()

    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    plan = _trial_plan(args)
    results: list[dict] = []
    for item in plan:
        res = run_single_trial(
            tag=args.tag,
            behavior_mode=item["behavior_mode"],
            link=item["link"],
            outage_s=item["outage_s"],
            drop_rate=item["drop_rate"],
            seed=item["seed"],
            skip_existing=args.skip_existing,
        )
        results.append(res)

    coord_results = [r for r in results if r["link"] == "coordination"]
    offb_results = [r for r in results if r["link"] == "offboard"]

    summary: dict = {"suite": args.suite, "n_trials": len(results), "trials": results}
    if coord_results:
        coord_cells = aggregate_sweep_cells(coord_results, sweep_key="outage_s")
        summary["coordination"] = {
            "cells": coord_cells,
            "failure_boundaries": find_failure_boundaries(coord_cells, sweep_key="outage_s"),
        }
    if offb_results:
        offb_cells = aggregate_sweep_cells(offb_results, sweep_key="drop_rate")
        summary["offboard"] = {
            "cells": offb_cells,
            "failure_boundaries": find_failure_boundaries(offb_cells, sweep_key="drop_rate"),
        }

    out_path = args.summary_output or (EVIDENCE_DIR / f"{args.tag}_{args.suite}_summary.json")
    out_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"\n=== STEP C SUMMARY ({args.suite}) -> {out_path} ===", flush=True)
    print(json.dumps({k: v for k, v in summary.items() if k != "trials"}, indent=2), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
