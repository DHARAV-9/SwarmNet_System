"""Unit tests for swarmnet_metrics summary calculations and CSV/JSON export."""

import csv
import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "swarmnet_ros2" / "swarmnet_metrics"))

from swarmnet_metrics.stats import compute_summary, make_sample_row, write_csv, write_summary


def _make_hover_rows(perturb_drone1_at: int | None = None):
    rows = []
    for tick in range(20):
        wall = 1000.0 + tick * 0.5
        sim = 10.0 + tick * 0.4  # RTF = 0.8
        gt1 = (-1.0, 0.0, 2.5)
        if perturb_drone1_at is not None and tick >= perturb_drone1_at and tick < perturb_drone1_at + 4:
            gt1 = (0.2, 0.0, 2.5)  # 1.2 m East perturbation -> closer to drone 2 at x=1.0
        rows.append(
            make_sample_row(
                wall_time_s=wall,
                elapsed_wall_s=tick * 0.5,
                sim_time_s=sim,
                gz_rtf=0.8,
                drone_id=1,
                gt=gt1,
                est=gt1,
                target=(-1.0, 0.0, 2.5),
                alive=True,
                comms_healthy=True,
            )
        )
        gt2 = (1.0, 0.0, 2.5)
        rows.append(
            make_sample_row(
                wall_time_s=wall,
                elapsed_wall_s=tick * 0.5,
                sim_time_s=sim,
                gz_rtf=0.8,
                drone_id=2,
                gt=gt2,
                est=gt2,
                target=(1.0, 0.0, 2.5),
                alive=True,
                comms_healthy=True,
            )
        )
    return rows


def test_metrics_summary_computes_rms_p95_max_separation_and_rtf(tmp_path):
    rows = _make_hover_rows()
    summary = compute_summary(rows)
    assert summary["sample_count"] == 40
    assert summary["tick_count"] == 20
    assert summary["n_drones"] == 2
    assert summary["real_time_factor"] == pytest.approx(0.8, rel=1e-6)
    assert summary["mean_gz_rtf"] == pytest.approx(0.8, rel=1e-6)
    assert summary["min_separation_m"] == pytest.approx(2.0, rel=1e-6)
    assert summary["truth_error"]["rms_m"] == pytest.approx(0.0, abs=1e-9)
    assert summary["truth_error"]["p95_m"] == pytest.approx(0.0, abs=1e-9)
    assert summary["truth_error"]["max_m"] == pytest.approx(0.0, abs=1e-9)

    csv_file = tmp_path / "hover.csv"
    summary_file = tmp_path / "summary.json"
    write_csv(csv_file, rows)
    write_summary(summary_file, summary)
    with csv_file.open() as handle:
        parsed = list(csv.DictReader(handle))
    assert len(parsed) == 40
    loaded = json.loads(summary_file.read_text())
    assert loaded["min_separation_m"] == pytest.approx(2.0)


def test_metrics_change_when_one_vehicle_is_perturbed():
    calm = compute_summary(_make_hover_rows(perturb_drone1_at=None))
    perturbed = compute_summary(_make_hover_rows(perturb_drone1_at=8))
    assert perturbed["truth_error"]["rms_m"] > calm["truth_error"]["rms_m"]
    assert perturbed["truth_error"]["p95_m"] > calm["truth_error"]["p95_m"]
    assert perturbed["truth_error"]["max_m"] == pytest.approx(1.2)
    assert perturbed["min_separation_m"] == pytest.approx(0.8)
    assert perturbed["min_separation_m"] < calm["min_separation_m"]


def test_stale_rows_preserve_nan_and_increment_stale_count():
    stale_row = make_sample_row(
        wall_time_s=100.0,
        elapsed_wall_s=0.0,
        sim_time_s=math.nan,
        gz_rtf=math.nan,
        drone_id=1,
        gt=(0.0, 0.0, 1.0),
        est=(math.nan, math.nan, math.nan),
        target=(0.0, 0.0, 1.0),
        alive=False,
        comms_healthy=False,
        battery_valid=False,
    )
    bat_freeze_row = make_sample_row(
        wall_time_s=100.1,
        elapsed_wall_s=0.1,
        sim_time_s=0.1,
        gz_rtf=1.0,
        drone_id=2,
        gt=(2.0, 0.0, 1.0),
        est=(2.0, 0.0, 1.0),
        target=(2.0, 0.0, 1.0),
        alive=True,
        comms_healthy=True,
        battery_valid=False,
    )
    summary = compute_summary([stale_row, bat_freeze_row])
    assert summary["stale_samples"] == 1
    assert summary["battery_invalid_samples"] == 2
    assert summary["battery_freeze_samples"] == 1
    assert summary["battery_freeze_drones"] == [2]
    assert math.isnan(summary["per_drone"]["1"]["est_error"]["rms_m"])
    assert summary["per_drone"]["2"]["stale_samples"] == 0
    assert summary["per_drone"]["2"]["battery_freeze_samples"] == 1
    assert math.isnan(summary["min_separation_m"])
