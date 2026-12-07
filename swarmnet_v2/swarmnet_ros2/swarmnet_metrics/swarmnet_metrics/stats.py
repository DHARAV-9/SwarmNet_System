"""Pure-Python metric aggregation, CSV export, and summary computation."""

from __future__ import annotations

import csv
import json
import math
from collections import defaultdict
from dataclasses import asdict, dataclass
from pathlib import Path

CSV_FIELDS = (
    "wall_time_s",
    "elapsed_wall_s",
    "sim_time_s",
    "gz_rtf",
    "drone_id",
    "gt_x",
    "gt_y",
    "gt_z",
    "est_x",
    "est_y",
    "est_z",
    "target_x",
    "target_y",
    "target_z",
    "truth_error_m",
    "est_error_m",
    "estimator_error_m",
    "battery_valid",
    "alive",
    "comms_healthy",
)


@dataclass(frozen=True)
class SampleRow:
    """One time-aligned measurement row for a single vehicle."""

    wall_time_s: float
    elapsed_wall_s: float
    sim_time_s: float
    gz_rtf: float
    drone_id: int
    gt_x: float
    gt_y: float
    gt_z: float
    est_x: float
    est_y: float
    est_z: float
    target_x: float
    target_y: float
    target_z: float
    truth_error_m: float
    est_error_m: float
    estimator_error_m: float
    battery_valid: bool
    alive: bool
    comms_healthy: bool


def euclidean_distance(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    """Return 3D Euclidean distance, or NaN if any coordinate is non-finite."""
    if not all(map(math.isfinite, (*a, *b))):
        return math.nan
    return math.dist(a, b)


def make_sample_row(
    *,
    wall_time_s: float,
    elapsed_wall_s: float,
    sim_time_s: float,
    gz_rtf: float,
    drone_id: int,
    gt: tuple[float, float, float],
    est: tuple[float, float, float],
    target: tuple[float, float, float],
    alive: bool,
    comms_healthy: bool,
    battery_valid: bool = True,
) -> SampleRow:
    """Construct a SampleRow and derive truth, estimate, and estimator errors."""
    return SampleRow(
        wall_time_s=wall_time_s,
        elapsed_wall_s=elapsed_wall_s,
        sim_time_s=sim_time_s,
        gz_rtf=gz_rtf,
        drone_id=drone_id,
        gt_x=gt[0],
        gt_y=gt[1],
        gt_z=gt[2],
        est_x=est[0],
        est_y=est[1],
        est_z=est[2],
        target_x=target[0],
        target_y=target[1],
        target_z=target[2],
        truth_error_m=euclidean_distance(gt, target),
        est_error_m=euclidean_distance(est, target),
        estimator_error_m=euclidean_distance(est, gt),
        battery_valid=battery_valid,
        alive=alive,
        comms_healthy=comms_healthy,
    )


def percentile(values: list[float], pct: float) -> float:
    """Linear-interpolation percentile matching numpy.percentile."""
    finite = sorted(v for v in values if math.isfinite(v))
    if not finite:
        return math.nan
    if len(finite) == 1:
        return finite[0]
    rank = (len(finite) - 1) * (pct / 100.0)
    lo = math.floor(rank)
    hi = math.ceil(rank)
    frac = rank - lo
    return finite[lo] + frac * (finite[hi] - finite[lo])


def _error_stats(values: list[float]) -> dict[str, float | int]:
    finite = [v for v in values if math.isfinite(v)]
    if not finite:
        return {"count": 0, "rms_m": math.nan, "p95_m": math.nan, "max_m": math.nan}
    rms = math.sqrt(sum(v * v for v in finite) / len(finite))
    return {
        "count": len(finite),
        "rms_m": rms,
        "p95_m": percentile(finite, 95.0),
        "max_m": max(finite),
    }


def compute_summary(rows: list[SampleRow]) -> dict:
    """Compute RMS, p95, max error, min pairwise separation, and RTF from samples."""
    by_tick: dict[float, list[SampleRow]] = defaultdict(list)
    by_drone: dict[int, list[SampleRow]] = defaultdict(list)
    for row in rows:
        by_tick[row.wall_time_s].append(row)
        by_drone[row.drone_id].append(row)

    min_sep = math.inf
    sep_pairs_checked = 0
    for tick_rows in by_tick.values():
        gt_points = [
            (r.gt_x, r.gt_y, r.gt_z)
            for r in tick_rows
            if all(map(math.isfinite, (r.gt_x, r.gt_y, r.gt_z)))
        ]
        for i in range(len(gt_points)):
            for j in range(i + 1, len(gt_points)):
                min_sep = min(min_sep, math.dist(gt_points[i], gt_points[j]))
                sep_pairs_checked += 1
    min_separation_m = min_sep if sep_pairs_checked > 0 else math.nan

    sim_samples = [
        (r.wall_time_s, r.sim_time_s)
        for r in rows
        if math.isfinite(r.wall_time_s) and math.isfinite(r.sim_time_s)
    ]
    if len(sim_samples) >= 2:
        sim_samples.sort(key=lambda pair: pair[0])
        duration_wall_s = sim_samples[-1][0] - sim_samples[0][0]
        duration_sim_s = sim_samples[-1][1] - sim_samples[0][1]
        real_time_factor = duration_sim_s / duration_wall_s if duration_wall_s > 0 else math.nan
    else:
        duration_wall_s = 0.0
        duration_sim_s = 0.0
        real_time_factor = math.nan

    gz_rtfs = [r.gz_rtf for r in rows if math.isfinite(r.gz_rtf)]
    mean_gz_rtf = sum(gz_rtfs) / len(gz_rtfs) if gz_rtfs else math.nan

    truth_errors = [r.truth_error_m for r in rows]
    est_errors = [r.est_error_m for r in rows]
    estimator_errors = [r.estimator_error_m for r in rows]
    stale_count = sum(1 for r in rows if not r.alive or not r.comms_healthy)
    battery_invalid_count = sum(1 for r in rows if not r.battery_valid)
    battery_freeze_count = sum(1 for r in rows if r.alive and not r.battery_valid)

    per_drone = {}
    battery_freeze_drones = []
    for drone_id, drone_rows in sorted(by_drone.items()):
        freeze_samples = sum(1 for r in drone_rows if r.alive and not r.battery_valid)
        if freeze_samples > 0:
            battery_freeze_drones.append(drone_id)
        per_drone[str(drone_id)] = {
            "truth_error": _error_stats([r.truth_error_m for r in drone_rows]),
            "est_error": _error_stats([r.est_error_m for r in drone_rows]),
            "estimator_error": _error_stats([r.estimator_error_m for r in drone_rows]),
            "stale_samples": sum(1 for r in drone_rows if not r.alive or not r.comms_healthy),
            "battery_invalid_samples": sum(1 for r in drone_rows if not r.battery_valid),
            "battery_freeze_samples": freeze_samples,
        }

    return {
        "sample_count": len(rows),
        "tick_count": len(by_tick),
        "n_drones": len(by_drone),
        "duration_wall_s": duration_wall_s,
        "duration_sim_s": duration_sim_s,
        "real_time_factor": real_time_factor,
        "mean_gz_rtf": mean_gz_rtf,
        "min_separation_m": min_separation_m,
        "stale_samples": stale_count,
        "battery_invalid_samples": battery_invalid_count,
        "battery_freeze_samples": battery_freeze_count,
        "battery_freeze_drones": battery_freeze_drones,
        "truth_error": _error_stats(truth_errors),
        "est_error": _error_stats(est_errors),
        "estimator_error": _error_stats(estimator_errors),
        "per_drone": per_drone,
    }


def write_csv(path: Path, rows: list[SampleRow]) -> None:
    """Write all recorded samples to CSV."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(CSV_FIELDS))
        writer.writeheader()
        for row in rows:
            writer.writerow(asdict(row))


def write_summary(path: Path, summary: dict) -> None:
    """Write summary dictionary to JSON (allowing NaN values cleanly)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
