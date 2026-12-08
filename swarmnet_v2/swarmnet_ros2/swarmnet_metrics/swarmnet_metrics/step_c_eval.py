"""Step C experiment metrics, recovery time, failure checks, and multi-seed stats."""

from __future__ import annotations

from collections import defaultdict
import csv
import math
from pathlib import Path
from typing import Iterable

from swarmnet_metrics.stats import SampleRow, compute_summary, percentile


def load_csv_rows(path: Path) -> list[SampleRow]:
    """Load SampleRow records from a MetricCollector CSV file."""
    rows: list[SampleRow] = []
    with path.open("r", encoding="utf-8", newline="") as handle:
        for raw in csv.DictReader(handle):
            rows.append(
                SampleRow(
                    wall_time_s=float(raw["wall_time_s"]),
                    elapsed_wall_s=float(raw["elapsed_wall_s"]),
                    sim_time_s=float(raw["sim_time_s"]),
                    gz_rtf=float(raw["gz_rtf"]),
                    drone_id=int(raw["drone_id"]),
                    gt_x=float(raw["gt_x"]),
                    gt_y=float(raw["gt_y"]),
                    gt_z=float(raw["gt_z"]),
                    est_x=float(raw["est_x"]),
                    est_y=float(raw["est_y"]),
                    est_z=float(raw["est_z"]),
                    target_x=float(raw["target_x"]),
                    target_y=float(raw["target_y"]),
                    target_z=float(raw["target_z"]),
                    truth_error_m=float(raw["truth_error_m"]),
                    est_error_m=float(raw["est_error_m"]),
                    estimator_error_m=float(raw["estimator_error_m"]),
                    battery_valid=raw.get("battery_valid", "true").strip().lower() == "true",
                    alive=raw["alive"].strip().lower() == "true",
                    comms_healthy=raw["comms_healthy"].strip().lower() == "true",
                )
            )
    return rows


def compute_tick_min_separations(rows: Iterable[SampleRow]) -> list[tuple[float, float]]:
    """Return sorted (wall_time_s, min_pairwise_separation_m) across ground-truth ticks."""
    by_tick: dict[float, list[SampleRow]] = defaultdict(list)
    for r in rows:
        by_tick[r.wall_time_s].append(r)

    result: list[tuple[float, float]] = []
    for wall_t in sorted(by_tick):
        pts = [
            (r.gt_x, r.gt_y, r.gt_z)
            for r in by_tick[wall_t]
            if math.isfinite(r.gt_x) and math.isfinite(r.gt_y) and math.isfinite(r.gt_z)
        ]
        if len(pts) < 2:
            continue
        min_d = math.inf
        for i in range(len(pts)):
            for j in range(i + 1, len(pts)):
                min_d = min(min_d, math.dist(pts[i], pts[j]))
        result.append((wall_t, min_d))
    return result


def compute_recovery_time(
    *,
    rows: list[SampleRow],
    n_drones: int,
    t_fault_end: float,
    offboard_ticks: list[dict],
    tolerance_m: float = 0.40,
    stable_s: float = 2.0,
    horizon_s: float = 25.0,
) -> tuple[bool, float]:
    """Compute wall seconds from t_fault_end until all N drones hold OFFBOARD & <= tolerance_m for stable_s."""
    by_tick: dict[float, dict[int, SampleRow]] = defaultdict(dict)
    for r in rows:
        if t_fault_end <= r.wall_time_s <= t_fault_end + horizon_s + 0.15:
            by_tick[r.wall_time_s][r.drone_id] = r

    offboard_by_time = sorted((float(t["wall_time_s"]), bool(t["all_armed_offboard"])) for t in offboard_ticks)

    def _is_offboard_at(wall_t: float) -> bool:
        if not offboard_by_time:
            return True
        best = min(offboard_by_time, key=lambda item: abs(item[0] - wall_t))
        return best[1] if abs(best[0] - wall_t) <= 0.5 else False

    streak_start: float | None = None
    for wall_t in sorted(by_tick):
        tick_map = by_tick[wall_t]
        pose_ok = len(tick_map) >= n_drones and all(
            did in tick_map
            and math.isfinite(tick_map[did].truth_error_m)
            and tick_map[did].truth_error_m <= tolerance_m
            for did in range(1, n_drones + 1)
        )
        ok = pose_ok and _is_offboard_at(wall_t)
        if ok:
            if streak_start is None:
                streak_start = wall_t
            elif wall_t - streak_start >= stable_s:
                return True, max(0.0, streak_start - t_fault_end)
        else:
            streak_start = None
    return False, math.nan


def compute_max_post_restore_stale_duration(
    rows: list[SampleRow],
    *,
    n_drones: int,
    t_fault_end: float,
) -> float:
    """Measure longest continuous unhealthy/stale ROS2 telemetry stretch after t_fault_end."""
    by_drone: dict[int, list[SampleRow]] = defaultdict(list)
    for r in rows:
        if r.wall_time_s >= t_fault_end:
            by_drone[r.drone_id].append(r)

    max_stale = 0.0
    for did in range(1, n_drones + 1):
        d_rows = sorted(by_drone.get(did, ()), key=lambda r: r.wall_time_s)
        stale_start: float | None = None
        for r in d_rows:
            if not (r.alive and r.comms_healthy):
                if stale_start is None:
                    stale_start = r.wall_time_s
                max_stale = max(max_stale, r.wall_time_s - stale_start)
            else:
                stale_start = None
    return max_stale


def evaluate_repeat(
    *,
    rows: list[SampleRow],
    events: dict,
    n_drones: int = 5,
    recovery_horizon_s: float = 25.0,
) -> dict:
    """Evaluate one seeded Step C repeat against metrics and EXPERIMENT_PLAN failure criteria."""
    behavior_mode = str(events["behavior_mode"])
    link = str(events["link"])
    seed = int(events["seed"])
    outage_s = float(events.get("outage_s", 0.0))
    drop_rate = float(events.get("drop_rate", 1.0))
    t_fault_start = float(events["t_fault_start_wall_s"])
    t_fault_end = float(events["t_fault_end_wall_s"])
    t_recovery_end = t_fault_end + recovery_horizon_s

    fault_rows = [r for r in rows if t_fault_start <= r.wall_time_s < t_fault_end]
    recovery_rows = [r for r in rows if t_fault_end <= r.wall_time_s <= t_recovery_end]
    combined_rows = [r for r in rows if t_fault_start <= r.wall_time_s <= t_recovery_end]

    fault_summary = compute_summary(fault_rows) if fault_rows else None
    recovery_summary = compute_summary(recovery_rows) if recovery_rows else None
    combined_summary = compute_summary(combined_rows)
    full_summary = compute_summary(rows)

    offboard_ticks = [
        t
        for t in events.get("offboard_samples", [])
        if t_fault_start <= float(t["wall_time_s"]) <= t_recovery_end
    ]
    if offboard_ticks:
        uptime_count = sum(1 for t in offboard_ticks if t["all_armed_offboard"])
        offboard_uptime_pct = 100.0 * uptime_count / len(offboard_ticks)
        any_autopilot_dropout = uptime_count < len(offboard_ticks)
    else:
        offboard_uptime_pct = math.nan
        any_autopilot_dropout = False

    recovered, recovery_time_s = compute_recovery_time(
        rows=rows,
        n_drones=n_drones,
        t_fault_end=t_fault_end,
        offboard_ticks=offboard_ticks,
        tolerance_m=0.40,
        stable_s=2.0,
        horizon_s=recovery_horizon_s,
    )

    sep_series = compute_tick_min_separations(combined_rows)
    below_120_ticks = sum(1 for _, sep in sep_series if sep < 1.20)
    below_120_duration_s = below_120_ticks * 0.1
    min_sep_combined = float(combined_summary["min_separation_m"])
    rtf = float(full_summary["real_time_factor"])
    post_restore_stale_s = compute_max_post_restore_stale_duration(
        rows, n_drones=n_drones, t_fault_end=t_fault_end
    )

    failure_reasons: list[str] = []
    if math.isfinite(min_sep_combined) and min_sep_combined < 0.70:
        failure_reasons.append(f"SEVERE_SEPARATION_BREACH({min_sep_combined:.3f}m<0.70m)")
    if behavior_mode == "degraded_safe_loiter" and below_120_duration_s >= 1.0:
        failure_reasons.append(f"DEGRADED_PERSISTENT_SEPARATION({below_120_duration_s:.1f}s<1.20m)")
    if not recovered:
        failure_reasons.append(f"RECOVERY_TIMEOUT(>{recovery_horizon_s:.0f}s)")
    if any_autopilot_dropout:
        failure_reasons.append(f"UNPLANNED_AUTOPILOT_DROPOUT(uptime={offboard_uptime_pct:.1f}%)")
    if math.isfinite(rtf) and rtf < 0.85:
        failure_reasons.append(f"LOW_RTF({rtf:.3f}<0.85)")
    if post_restore_stale_s > 5.0:
        failure_reasons.append(f"POST_RESTORE_STALE_TELEMETRY({post_restore_stale_s:.2f}s>5.0s)")

    safety_delta = int(events.get("safety_violations_fault_recovery", 0))
    return {
        "behavior_mode": behavior_mode,
        "link": link,
        "seed": seed,
        "outage_s": outage_s,
        "drop_rate": drop_rate,
        "faulted_drones": list(events.get("faulted_drones", [])),
        "passed": len(failure_reasons) == 0,
        "failure_reasons": failure_reasons,
        "recovered": recovered,
        "recovery_time_s": round(recovery_time_s, 3) if math.isfinite(recovery_time_s) else None,
        "min_separation_m": round(min_sep_combined, 4) if math.isfinite(min_sep_combined) else None,
        "below_120_duration_s": round(below_120_duration_s, 2),
        "safety_violations_delta": safety_delta,
        "offboard_uptime_pct": round(offboard_uptime_pct, 2) if math.isfinite(offboard_uptime_pct) else None,
        "real_time_factor": round(rtf, 4) if math.isfinite(rtf) else None,
        "post_restore_stale_s": round(post_restore_stale_s, 3),
        "fault_truth_rms_m": round(fault_summary["truth_error"]["rms_m"], 4) if fault_summary else None,
        "fault_truth_p95_m": round(fault_summary["truth_error"]["p95_m"], 4) if fault_summary else None,
        "fault_truth_max_m": round(fault_summary["truth_error"]["max_m"], 4) if fault_summary else None,
        "recovery_truth_rms_m": round(recovery_summary["truth_error"]["rms_m"], 4) if recovery_summary else None,
        "recovery_truth_p95_m": round(recovery_summary["truth_error"]["p95_m"], 4) if recovery_summary else None,
        "recovery_truth_max_m": round(recovery_summary["truth_error"]["max_m"], 4) if recovery_summary else None,
        "combined_truth_rms_m": round(combined_summary["truth_error"]["rms_m"], 4),
        "combined_truth_p95_m": round(combined_summary["truth_error"]["p95_m"], 4),
        "combined_truth_max_m": round(combined_summary["truth_error"]["max_m"], 4),
        "degraded_entries": int(events.get("degraded_entries", 0)),
        "offboard_drops_observed": int(events.get("offboard_drops_observed", 0)),
    }


def summarize_scalar_series(values: Iterable[float | int | None]) -> dict[str, float | int | None]:
    """Compute count, mean, sample std (ddof=1), min, max, and p95 on finite values."""
    clean = [float(v) for v in values if v is not None and math.isfinite(float(v))]
    if not clean:
        return {"count": 0, "mean": None, "std": None, "min": None, "max": None, "p95": None}
    mean = sum(clean) / len(clean)
    if len(clean) >= 2:
        var = sum((v - mean) ** 2 for v in clean) / (len(clean) - 1)
        std = math.sqrt(var)
    else:
        std = 0.0
    return {
        "count": len(clean),
        "mean": round(mean, 4),
        "std": round(std, 4),
        "min": round(min(clean), 4),
        "max": round(max(clean), 4),
        "p95": round(percentile(clean, 95.0), 4),
    }


NUMERIC_METRICS = (
    "fault_truth_rms_m",
    "fault_truth_p95_m",
    "fault_truth_max_m",
    "recovery_truth_rms_m",
    "recovery_truth_p95_m",
    "recovery_truth_max_m",
    "combined_truth_rms_m",
    "combined_truth_p95_m",
    "combined_truth_max_m",
    "recovery_time_s",
    "min_separation_m",
    "below_120_duration_s",
    "safety_violations_delta",
    "offboard_uptime_pct",
    "real_time_factor",
    "degraded_entries",
    "offboard_drops_observed",
)


def aggregate_sweep_cells(repeats: list[dict], *, sweep_key: str) -> list[dict]:
    """Group repeat evaluations by (behavior_mode, sweep_key) and compute stats + failure boundary."""
    grouped: dict[tuple[str, float], list[dict]] = defaultdict(list)
    for rep in repeats:
        grouped[(str(rep["behavior_mode"]), float(rep[sweep_key]))].append(rep)

    cells: list[dict] = []
    for (behavior, level), items in sorted(grouped.items(), key=lambda kv: (kv[0][0], kv[0][1])):
        passed = sum(1 for x in items if x["passed"])
        recovered = sum(1 for x in items if x["recovered"])
        failure_counts: dict[str, int] = defaultdict(int)
        for x in items:
            for reason in x.get("failure_reasons", []):
                tag = reason.split("(", maxsplit=1)[0]
                failure_counts[tag] += 1
        stats = {metric: summarize_scalar_series(x.get(metric) for x in items) for metric in NUMERIC_METRICS}
        cells.append(
            {
                "behavior_mode": behavior,
                sweep_key: level,
                "n_repeats": len(items),
                "passed_count": passed,
                "pass_rate": round(passed / len(items), 4),
                "recovery_count": recovered,
                "recovery_rate": round(recovered / len(items), 4),
                "failure_reason_counts": dict(sorted(failure_counts.items())),
                "seeds": [int(x["seed"]) for x in items],
                "stats": stats,
            }
        )
    return cells


def find_failure_boundaries(cells: list[dict], *, sweep_key: str) -> dict[str, float | None]:
    """Find the lowest fault setting per behavior where pass_rate drops below 1.0."""
    by_behavior: dict[str, list[dict]] = defaultdict(list)
    for cell in cells:
        by_behavior[str(cell["behavior_mode"])].append(cell)

    boundaries: dict[str, float | None] = {}
    for behavior, items in sorted(by_behavior.items()):
        boundary: float | None = None
        for cell in sorted(items, key=lambda c: float(c[sweep_key])):
            if float(cell["pass_rate"]) < 1.0:
                boundary = float(cell[sweep_key])
                break
        boundaries[behavior] = boundary
    return boundaries
