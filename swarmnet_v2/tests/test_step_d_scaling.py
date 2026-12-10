"""Unit tests for Step D scaling summary, startup anomaly parsing, and headroom gates."""

from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "scripts"))

import step_d_scaling_sweep as sweep


def _write_metrics_csv(path: Path, rows: list[dict]) -> None:
    fields = [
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
    ]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            full = {k: "0.0" for k in fields}
            full.update(row)
            writer.writerow(full)


def _sample_combined(
    n: int,
    *,
    rtf: float = 0.99,
    ram_gib: float = 1.0,
    ros_cpu_mean: float = 100.0,
    ros_cpu_peak: float = 110.0,
    battery_freezes: list[int] | None = None,
    stale_raw: int = 1,
) -> dict:
    freezes = list(battery_freezes or [])
    per_drone = {}
    for did in range(1, n + 1):
        per_drone[str(did)] = {
            "stale_samples": 1 if did == 1 and stale_raw else 0,
            "battery_freeze_samples": 600 if did in freezes else 0,
        }
    return {
        "n": n,
        "physically_hovered": n,
        "healthy_pose_comms_streams": n,
        "healthy_all_subsystems_streams": n - len(freezes),
        "timings_s": {"boot_and_calibrate_s": 10.0, "takeoff_s": 12.0, "total_run_s": 90.0},
        "flight": {
            "n_drones": n,
            "duration_wall_s": 59.9,
            "duration_sim_s": 59.9 * rtf,
            "real_time_factor": rtf,
            "mean_gz_rtf": rtf - 0.01,
            "stale_samples": stale_raw,
            "battery_freeze_samples": 600 * len(freezes),
            "battery_freeze_drones": freezes,
            "truth_error": {"rms_m": 0.06, "p95_m": 0.10, "max_m": 0.14},
            "min_separation_m": float("nan") if n == 1 else 1.91,
            "per_drone": per_drone,
        },
        "resources": {
            "peak_total_ram_gib": ram_gib,
            "mean_total_ram_gib": ram_gib * 0.98,
            "peak_total_cpu_pct": ros_cpu_peak + 180.0,
            "mean_total_cpu_pct": ros_cpu_mean + 160.0,
            "containers": {
                "swarmnet_px4": {
                    "mem_peak_mib": 250.0,
                    "cpu_mean_pct": 160.0,
                    "cpu_peak_pct": 180.0,
                },
                "swarmnet_ros2": {
                    "mem_peak_mib": ram_gib * 1024 - 250.0,
                    "cpu_mean_pct": ros_cpu_mean,
                    "cpu_peak_pct": ros_cpu_peak,
                },
            },
        },
    }


def test_steady_stale_samples_ignores_initial_discovery_window(tmp_path: Path) -> None:
    csv_path = tmp_path / "metrics.csv"
    _write_metrics_csv(
        csv_path,
        [
            {"elapsed_wall_s": "0.2", "drone_id": "1", "alive": "False", "comms_healthy": "False"},
            {"elapsed_wall_s": "1.1", "drone_id": "1", "alive": "True", "comms_healthy": "True"},
            {"elapsed_wall_s": "5.0", "drone_id": "1", "alive": "False", "comms_healthy": "True"},
        ],
    )
    assert sweep.count_steady_stale_samples(csv_path, warmup_s=1.0) == 1


def test_summarize_sweep_identifies_largest_healthy_n_and_headroom(tmp_path: Path) -> None:
    runs = []
    for n, freezes, ros_cpu in [(1, [], 40.0), (2, [], 60.0), (5, [], 105.0), (10, [3, 7], 282.0)]:
        csv_path = tmp_path / f"n{n}.csv"
        _write_metrics_csv(
            csv_path,
            [
                {"elapsed_wall_s": "0.2", "drone_id": "1", "alive": "False", "comms_healthy": "False"},
                {"elapsed_wall_s": "2.0", "drone_id": "1", "alive": "True", "comms_healthy": "True"},
            ],
        )
        log_path = tmp_path / f"n{n}.txt"
        log_path.write_text(
            "Preflight Fail: Battery unhealthy\n" if freezes else "HOVER_READY\n",
            encoding="utf-8",
        )
        rec = sweep.build_point_record(
            n=n,
            clean_rc=0,
            run_rc=0,
            combined=_sample_combined(n, ros_cpu_mean=ros_cpu, ros_cpu_peak=ros_cpu + 40.0, battery_freezes=freezes),
            metrics_csv=csv_path,
            run_log=log_path,
        )
        runs.append(rec)

    summary = sweep.summarize_sweep(runs)
    assert summary["largest_n_all_telemetry_healthy"] == 5
    assert summary["largest_n_pose_comms_healthy"] == 10
    assert summary["what_broke_next"]["n"] == 10
    assert summary["what_broke_next"]["battery_freeze_drones"] == [3, 7]
    assert summary["headroom_beyond_max_n"]["allow_beyond"] is False
    assert runs[0]["min_separation_m"] is None


def test_step7_scale_run_script_allows_n1_nan_min_separation() -> None:
    text = (Path(__file__).parents[1] / "scripts" / "step7_scale_run.py").read_text(encoding="utf-8")
    assert "if n > 1:" in text
    assert '_require_finite(flight["min_separation_m"], "min_separation_m")' in text


def test_run_single_scale_point_reuses_existing_artifacts(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(sweep, "EVIDENCE_DIR", tmp_path)
    n = 1
    prefix = "step_d"
    (tmp_path / f"{prefix}_n{n}_combined.json").write_text(
        json.dumps(_sample_combined(n)), encoding="utf-8"
    )
    _write_metrics_csv(
        tmp_path / f"{prefix}_n{n}_metrics.csv",
        [{"elapsed_wall_s": "1.5", "drone_id": "1", "alive": "True", "comms_healthy": "True"}],
    )
    (tmp_path / f"{prefix}_n{n}_run.txt").write_text("HOVER_READY\n", encoding="utf-8")

    rec = sweep.run_single_scale_point(n, duration=60.0, budget_gb=7.65, prefix=prefix, skip_existing=True)
    assert rec["n"] == 1
    assert rec["all_telemetry_healthy"] is True
    assert rec["steady_stale_samples"] == 0


def test_summarize_repeated_sweep_computes_variance_across_n_repeats(tmp_path: Path) -> None:
    records = []
    for rep, rtf_delta in enumerate((0.0, 0.002, -0.002), start=1):
        for n, freezes, ram in [(5, [], 1.05 + rep * 0.01), (10, [7] if rep != 2 else [], 2.64 + rep * 0.02)]:
            csv_path = tmp_path / f"r{rep}_n{n}.csv"
            _write_metrics_csv(csv_path, [{"elapsed_wall_s": "2.0", "drone_id": "1", "alive": "True", "comms_healthy": "True"}])
            log_path = tmp_path / f"r{rep}_n{n}.txt"
            log_path.write_text("Preflight Fail: Battery unhealthy\n" if freezes else "HOVER_READY\n", encoding="utf-8")
            rec = sweep.build_point_record(
                n=n,
                clean_rc=0,
                run_rc=0,
                combined=_sample_combined(n, rtf=0.99 + rtf_delta, ram_gib=ram, battery_freezes=freezes),
                metrics_csv=csv_path,
                run_log=log_path,
            )
            records.append(rec)

    summary = sweep.summarize_repeated_sweep(records)
    assert summary["largest_n_all_telemetry_healthy_all_repeats"] == 5
    assert summary["largest_n_pose_comms_healthy_all_repeats"] == 10
    assert summary["what_broke_next"]["n"] == 10
    n10 = [entry for entry in summary["per_n"] if entry["n"] == 10][0]
    assert n10["repeats"] == 3
    assert n10["all_telemetry_healthy_count"] == 1
    assert n10["stats"]["peak_total_ram_gib"]["std"] > 0.0
