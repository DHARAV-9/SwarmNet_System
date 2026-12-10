#!/usr/bin/env python3
"""Run and summarize the Step D fleet scaling experiment (N = 1, 2, 5, 10)."""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
import subprocess
import sys

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "swarmnet_ros2" / "swarmnet_metrics"))

from swarmnet_metrics.step_c_eval import summarize_scalar_series

EVIDENCE_DIR = REPO_ROOT / "logs" / "evidence"
CLEAN_SIM_SCRIPT = REPO_ROOT / "scripts" / "clean_sim.sh"
CAPTURE_SCRIPT = REPO_ROOT / "scripts" / "capture_evidence.py"
SCALE_SCRIPT = REPO_ROOT / "scripts" / "step7_scale_run.py"

DEFAULT_COUNTS = (1, 2, 5, 10)


@dataclass(frozen=True)
class HeadroomAssessment:
    """Decision on whether host/container headroom permits sweeping above N=10."""

    allow_beyond: bool
    reasons: tuple[str, ...]


def count_steady_stale_samples(metrics_csv: Path, warmup_s: float = 1.0) -> int:
    """Count samples with alive=False or comms_healthy=False after initial DDS discovery."""
    if not metrics_csv.exists():
        return -1
    stale = 0
    with metrics_csv.open("r", encoding="utf-8", newline="") as handle:
        for row in csv.DictReader(handle):
            elapsed = float(row["elapsed_wall_s"])
            if elapsed < warmup_s:
                continue
            alive = row["alive"].strip().lower() == "true"
            healthy = row["comms_healthy"].strip().lower() == "true"
            if not alive or not healthy:
                stale += 1
    return stale


def count_startup_anomalies(run_log: Path) -> dict[str, int]:
    """Extract partial-takeoff, stagger-timeout, and PX4 battery/failsafe counts from run log."""
    if not run_log.exists():
        return {
            "stagger_timeouts": 0,
            "partial_hover_events": 0,
            "px4_battery_unhealthy_lines": 0,
            "px4_failsafe_lines": 0,
        }
    text = run_log.read_text(encoding="utf-8", errors="replace")
    return {
        "stagger_timeouts": len(re.findall(r"stagger-step-timeout", text)),
        "partial_hover_events": len(re.findall(r"HOVER_PARTIAL\b", text)),
        "px4_battery_unhealthy_lines": len(re.findall(r"Battery unhealthy", text)),
        "px4_failsafe_lines": len(re.findall(r"Failsafe activated", text)),
    }


def build_point_record(
    *,
    n: int,
    clean_rc: int,
    run_rc: int,
    combined: dict | None,
    metrics_csv: Path,
    run_log: Path,
) -> dict:
    """Assemble one normalized Step D scaling record from raw run artifacts."""
    anomalies = count_startup_anomalies(run_log)
    steady_stale = count_steady_stale_samples(metrics_csv)
    if combined is None:
        return {
            "n": n,
            "clean_exit_code": clean_rc,
            "run_exit_code": run_rc,
            "startup_failed": True,
            "startup_failure_count": n,
            "physically_hovered": 0,
            "healthy_pose_comms_streams": 0,
            "healthy_all_subsystems_streams": 0,
            "all_telemetry_healthy": False,
            "pose_comms_all_healthy": False,
            "steady_stale_samples": steady_stale,
            **anomalies,
        }

    flight = combined["flight"]
    resources = combined["resources"]
    px4_res = resources["containers"].get("swarmnet_px4", {})
    ros_res = resources["containers"].get("swarmnet_ros2", {})

    physically_hovered = int(combined["physically_hovered"])
    hover_failures = max(0, n - physically_hovered)
    startup_failed = clean_rc != 0 or run_rc != 0 or hover_failures > 0
    startup_failure_count = hover_failures + (1 if run_rc != 0 and hover_failures == 0 else 0)
    battery_freezes = list(flight.get("battery_freeze_drones", []))
    stale_raw = int(flight["stale_samples"])
    pose_comms_ok = (
        not startup_failed
        and physically_hovered == n
        and steady_stale == 0
        and int(combined["healthy_pose_comms_streams"]) == n
    )
    all_telemetry_ok = pose_comms_ok and len(battery_freezes) == 0

    min_sep = flight.get("min_separation_m")
    if isinstance(min_sep, float) and not math.isfinite(min_sep):
        min_sep = None

    return {
        "n": n,
        "clean_exit_code": clean_rc,
        "run_exit_code": run_rc,
        "startup_failed": startup_failed,
        "startup_failure_count": startup_failure_count,
        "physically_hovered": physically_hovered,
        "healthy_pose_comms_streams": int(combined["healthy_pose_comms_streams"]),
        "healthy_all_subsystems_streams": int(combined["healthy_all_subsystems_streams"]),
        "pose_comms_all_healthy": pose_comms_ok,
        "all_telemetry_healthy": all_telemetry_ok,
        "duration_wall_s": round(float(flight["duration_wall_s"]), 3),
        "duration_sim_s": round(float(flight["duration_sim_s"]), 3),
        "real_time_factor": round(float(flight["real_time_factor"]), 4),
        "mean_gz_rtf": round(float(flight["mean_gz_rtf"]), 4),
        "peak_total_ram_gib": round(float(resources["peak_total_ram_gib"]), 4),
        "mean_total_ram_gib": round(float(resources["mean_total_ram_gib"]), 4),
        "px4_mem_peak_mib": round(float(px4_res.get("mem_peak_mib", 0.0)), 1),
        "ros2_mem_peak_mib": round(float(ros_res.get("mem_peak_mib", 0.0)), 1),
        "peak_total_cpu_pct": round(float(resources["peak_total_cpu_pct"]), 2),
        "mean_total_cpu_pct": round(float(resources["mean_total_cpu_pct"]), 2),
        "px4_cpu_mean_pct": round(float(px4_res.get("cpu_mean_pct", 0.0)), 2),
        "px4_cpu_peak_pct": round(float(px4_res.get("cpu_peak_pct", 0.0)), 2),
        "ros2_cpu_mean_pct": round(float(ros_res.get("cpu_mean_pct", 0.0)), 2),
        "ros2_cpu_peak_pct": round(float(ros_res.get("cpu_peak_pct", 0.0)), 2),
        "stale_samples_raw": stale_raw,
        "steady_stale_samples": steady_stale,
        "battery_freeze_samples": int(flight.get("battery_freeze_samples", 0)),
        "battery_freeze_drones": battery_freezes,
        "truth_error_rms_m": round(float(flight["truth_error"]["rms_m"]), 4),
        "truth_error_p95_m": round(float(flight["truth_error"]["p95_m"]), 4),
        "truth_error_max_m": round(float(flight["truth_error"]["max_m"]), 4),
        "min_separation_m": round(float(min_sep), 4) if min_sep is not None else None,
        "timings_s": combined.get("timings_s", {}),
        **anomalies,
    }


def assess_headroom(record: dict, *, vm_ram_gib: float = 7.65, ros2_cpu_cap_pct: float = 300.0) -> HeadroomAssessment:
    """Decide whether N=10 results leave sufficient CPU/RAM/health headroom for N > 10."""
    reasons: list[str] = []
    if record.get("startup_failed", True):
        reasons.append(f"startup_failure_count={record.get('startup_failure_count')}")
    if not record.get("all_telemetry_healthy", False):
        freezes = record.get("battery_freeze_drones", [])
        reasons.append(f"telemetry degraded (battery_freeze_drones={freezes}, steady_stale={record.get('steady_stale_samples')})")
    if float(record.get("real_time_factor", 0.0)) < 0.90:
        reasons.append(f"RTF {record.get('real_time_factor')} < 0.90")
    ros2_cpu_mean = float(record.get("ros2_cpu_mean_pct", 0.0))
    ros2_cpu_peak = float(record.get("ros2_cpu_peak_pct", 0.0))
    if ros2_cpu_mean >= ros2_cpu_cap_pct * 0.85 or ros2_cpu_peak >= ros2_cpu_cap_pct:
        reasons.append(
            f"swarmnet_ros2 CPU near/over cap (mean={ros2_cpu_mean:.1f}%, peak={ros2_cpu_peak:.1f}%, cap={ros2_cpu_cap_pct:.0f}%)"
        )
    peak_ram = float(record.get("peak_total_ram_gib", 0.0))
    if peak_ram > vm_ram_gib - 2.0:
        reasons.append(f"peak_total_ram_gib={peak_ram:.2f} leaves <2.0 GiB on {vm_ram_gib:.2f} GiB VM")
    return HeadroomAssessment(allow_beyond=len(reasons) == 0, reasons=tuple(reasons))


def summarize_sweep(records: list[dict]) -> dict:
    """Compute overall Step D conclusion: largest fully-healthy N and what broke next."""
    ordered = sorted(records, key=lambda r: int(r["n"]))
    largest_all_healthy = 0
    largest_pose_comms_healthy = 0
    what_broke_next = None

    for rec in ordered:
        n = int(rec["n"])
        if rec.get("all_telemetry_healthy"):
            largest_all_healthy = n
        elif what_broke_next is None:
            what_broke_next = {
                "n": n,
                "startup_failed": rec.get("startup_failed"),
                "battery_freeze_drones": rec.get("battery_freeze_drones", []),
                "battery_freeze_samples": rec.get("battery_freeze_samples", 0),
                "steady_stale_samples": rec.get("steady_stale_samples", 0),
                "px4_battery_unhealthy_lines": rec.get("px4_battery_unhealthy_lines", 0),
                "ros2_cpu_mean_pct": rec.get("ros2_cpu_mean_pct"),
                "ros2_cpu_peak_pct": rec.get("ros2_cpu_peak_pct"),
                "peak_total_ram_gib": rec.get("peak_total_ram_gib"),
                "real_time_factor": rec.get("real_time_factor"),
            }
        if rec.get("pose_comms_all_healthy"):
            largest_pose_comms_healthy = n

    last = ordered[-1] if ordered else {}
    headroom = assess_headroom(last) if last else HeadroomAssessment(False, ("no runs recorded",))
    return {
        "counts_tested": [int(r["n"]) for r in ordered],
        "largest_n_all_telemetry_healthy": largest_all_healthy,
        "largest_n_pose_comms_healthy": largest_pose_comms_healthy,
        "what_broke_next": what_broke_next,
        "headroom_beyond_max_n": {
            "allow_beyond": headroom.allow_beyond,
            "reasons": list(headroom.reasons),
        },
        "runs": ordered,
    }


def run_single_scale_point(
    n: int,
    *,
    duration: float,
    budget_gb: float,
    prefix: str,
    skip_existing: bool = False,
) -> dict:
    """Clean containers, execute one N-drone hover + profiling run, and return its record."""
    run_log = EVIDENCE_DIR / f"{prefix}_n{n}_run.txt"
    combined_path = EVIDENCE_DIR / f"{prefix}_n{n}_combined.json"
    metrics_csv = EVIDENCE_DIR / f"{prefix}_n{n}_metrics.csv"
    if skip_existing and combined_path.exists() and metrics_csv.exists() and run_log.exists():
        print(f"\n==================== STEP D: REUSING N={n} ====================", flush=True)
        combined = json.loads(combined_path.read_text(encoding="utf-8"))
        return build_point_record(
            n=n,
            clean_rc=0,
            run_rc=0,
            combined=combined,
            metrics_csv=metrics_csv,
            run_log=run_log,
        )

    print(f"\n==================== STEP D: CLEAN + RUN N={n} ====================", flush=True)
    clean_proc = subprocess.run(["bash", str(CLEAN_SIM_SCRIPT)], cwd=str(REPO_ROOT.parent))
    clean_rc = clean_proc.returncode

    combined_path.unlink(missing_ok=True)

    run_rc = clean_rc
    if clean_rc == 0:
        cmd = [
            sys.executable,
            str(CAPTURE_SCRIPT),
            str(run_log),
            "--",
            sys.executable,
            str(SCALE_SCRIPT),
            "--n",
            str(n),
            "--grid-width",
            "5",
            "--spacing",
            "2.0",
            "--altitude",
            "2.5",
            "--duration",
            str(int(duration)),
            "--budget-gb",
            str(budget_gb),
            "--startup-timeout",
            "300",
            "--takeoff-timeout",
            "300",
            "--stagger-altitude",
            "1.5",
            "--allow-partial",
            "--post-stagger-timeout",
            "45.0",
            "--prefix",
            f"{prefix}_n{n}",
            "--combined-output",
            str(combined_path),
        ]
        run_rc = subprocess.run(cmd, cwd=str(REPO_ROOT.parent)).returncode

    combined = json.loads(combined_path.read_text(encoding="utf-8")) if combined_path.exists() else None
    return build_point_record(
        n=n,
        clean_rc=clean_rc,
        run_rc=run_rc,
        combined=combined,
        metrics_csv=metrics_csv,
        run_log=run_log,
    )


SCALING_METRICS = (
    "real_time_factor",
    "mean_gz_rtf",
    "peak_total_ram_gib",
    "mean_total_ram_gib",
    "px4_mem_peak_mib",
    "ros2_mem_peak_mib",
    "peak_total_cpu_pct",
    "mean_total_cpu_pct",
    "px4_cpu_mean_pct",
    "ros2_cpu_mean_pct",
    "ros2_cpu_peak_pct",
    "startup_failure_count",
    "stale_samples_raw",
    "steady_stale_samples",
    "battery_freeze_samples",
    "truth_error_rms_m",
    "truth_error_p95_m",
    "truth_error_max_m",
    "min_separation_m",
    "px4_battery_unhealthy_lines",
)


def summarize_repeated_sweep(records: list[dict]) -> dict:
    """Aggregate repeated Step D runs by fleet size N with mean, std, min, max, and p95."""
    by_n: dict[int, list[dict]] = {}
    for rec in records:
        by_n.setdefault(int(rec["n"]), []).append(rec)

    per_n: list[dict] = []
    largest_all_healthy_all_repeats = 0
    largest_pose_comms_all_repeats = 0
    what_broke_next = None

    for n, items in sorted(by_n.items()):
        stats = {metric: summarize_scalar_series(item.get(metric) for item in items) for metric in SCALING_METRICS}
        stats["boot_and_calibrate_s"] = summarize_scalar_series(
            item.get("timings_s", {}).get("boot_and_calibrate_s") for item in items
        )
        stats["takeoff_s"] = summarize_scalar_series(
            item.get("timings_s", {}).get("takeoff_s") for item in items
        )
        all_healthy_cnt = sum(1 for item in items if item.get("all_telemetry_healthy"))
        pose_ok_cnt = sum(1 for item in items if item.get("pose_comms_all_healthy"))
        startup_fail_cnt = sum(1 for item in items if item.get("startup_failed"))
        freeze_sets = [list(item.get("battery_freeze_drones", [])) for item in items]

        if all_healthy_cnt == len(items):
            largest_all_healthy_all_repeats = n
        elif what_broke_next is None:
            what_broke_next = {
                "n": n,
                "all_telemetry_healthy_runs": f"{all_healthy_cnt}/{len(items)}",
                "battery_freeze_drones_per_repeat": freeze_sets,
                "battery_freeze_samples": stats["battery_freeze_samples"],
                "ros2_cpu_mean_pct": stats["ros2_cpu_mean_pct"],
                "ros2_cpu_peak_pct": stats["ros2_cpu_peak_pct"],
                "peak_total_ram_gib": stats["peak_total_ram_gib"],
                "real_time_factor": stats["real_time_factor"],
            }
        if pose_ok_cnt == len(items):
            largest_pose_comms_all_repeats = n

        per_n.append(
            {
                "n": n,
                "repeats": len(items),
                "all_telemetry_healthy_count": all_healthy_cnt,
                "all_telemetry_healthy_rate": round(all_healthy_cnt / len(items), 4),
                "pose_comms_all_healthy_count": pose_ok_cnt,
                "startup_failed_runs": startup_fail_cnt,
                "battery_freeze_drones_per_repeat": freeze_sets,
                "stats": stats,
            }
        )

    return {
        "counts_tested": sorted(by_n),
        "largest_n_all_telemetry_healthy_all_repeats": largest_all_healthy_all_repeats,
        "largest_n_pose_comms_healthy_all_repeats": largest_pose_comms_all_repeats,
        "what_broke_next": what_broke_next,
        "per_n": per_n,
        "runs": records,
    }


def main() -> int:
    """Execute the Step D scaling sweep and persist a consolidated JSON summary."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--counts", type=int, nargs="+", default=list(DEFAULT_COUNTS))
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--budget-gb", type=float, default=7.65)
    parser.add_argument("--prefix", default="step_d")
    parser.add_argument("--skip-existing", action="store_true")
    parser.add_argument(
        "--summary-output",
        type=Path,
        default=EVIDENCE_DIR / "step_d_scaling_summary.json",
    )
    args = parser.parse_args()

    records: list[dict] = []
    if args.repeats <= 1:
        for n in args.counts:
            record = run_single_scale_point(
                n,
                duration=args.duration,
                budget_gb=args.budget_gb,
                prefix=args.prefix,
                skip_existing=args.skip_existing,
            )
            records.append(record)
            if record["startup_failed"]:
                print(f"[step_d] N={n} hit startup/run failure; stopping sweep.", flush=True)
                break
        summary = summarize_sweep(records)
    else:
        for rep in range(1, args.repeats + 1):
            rep_prefix = f"{args.prefix}_r{rep}"
            for n in args.counts:
                record = run_single_scale_point(
                    n,
                    duration=args.duration,
                    budget_gb=args.budget_gb,
                    prefix=rep_prefix,
                    skip_existing=args.skip_existing,
                )
                record["repeat"] = rep
                records.append(record)
        summary = summarize_repeated_sweep(records)

    args.summary_output.parent.mkdir(parents=True, exist_ok=True)
    args.summary_output.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print("\n=== STEP D SCALING SUMMARY ===", flush=True)
    print(json.dumps({k: v for k, v in summary.items() if k != "runs"}, indent=2), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
