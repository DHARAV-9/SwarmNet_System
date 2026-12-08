"""Unit tests for Step C recovery metrics, failure classification, and seed aggregation."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "swarmnet_ros2" / "swarmnet_metrics"))

from swarmnet_metrics.stats import make_sample_row
from swarmnet_metrics.step_c_eval import (
    aggregate_sweep_cells,
    evaluate_repeat,
    find_failure_boundaries,
)


def _synthetic_run(
    *,
    t_fault_start: float = 100.0,
    t_fault_end: float = 108.0,
    recover_after_s: float | None = 6.0,
    min_sep_during_fault: float = 1.9,
    offboard_dropout: bool = False,
    gz_rtf: float = 0.98,
    post_restore_stale: bool = False,
):
    rows = []
    offboard_samples = []
    total_end = t_fault_end + 25.0
    t = t_fault_start - 5.0
    while t <= total_end + 1e-6:
        all_off = not (offboard_dropout and t_fault_start + 1.0 <= t <= t_fault_start + 3.0)
        offboard_samples.append({"wall_time_s": t, "all_armed_offboard": all_off})
        for did in range(1, 6):
            target = (did * 2.0, 0.0, 2.5)
            gt = target
            if t_fault_start <= t < t_fault_end and did == 1:
                gt = (target[0], target[1], 4.0)
            elif recover_after_s is None or t < t_fault_end + recover_after_s:
                if t >= t_fault_start and did == 1:
                    gt = (target[0], target[1], 3.3)
            if t_fault_start <= t < t_fault_end and did == 3:
                gt = (4.0 + min_sep_during_fault, 0.0, 2.5)
            alive = not (post_restore_stale and did == 1 and t >= t_fault_end)
            rows.append(
                make_sample_row(
                    wall_time_s=t,
                    elapsed_wall_s=t - (t_fault_start - 5.0),
                    sim_time_s=(t - (t_fault_start - 5.0)) * gz_rtf,
                    gz_rtf=gz_rtf,
                    drone_id=did,
                    gt=gt,
                    est=gt,
                    target=target,
                    alive=alive,
                    comms_healthy=alive,
                )
            )
        t = round(t + 0.1, 3)
    return rows, offboard_samples


def test_evaluate_repeat_computes_recovery_time_and_passing_status() -> None:
    rows, off_samples = _synthetic_run(recover_after_s=5.0, min_sep_during_fault=1.5)
    res = evaluate_repeat(
        rows=rows,
        events={
            "behavior_mode": "degraded_safe_loiter",
            "link": "coordination",
            "seed": 101,
            "outage_s": 8.0,
            "drop_rate": 1.0,
            "faulted_drones": [1, 3],
            "t_fault_start_wall_s": 100.0,
            "t_fault_end_wall_s": 108.0,
            "offboard_samples": off_samples,
            "safety_violations_fault_recovery": 0,
        },
    )
    assert res["passed"] is True
    assert res["recovered"] is True
    assert res["recovery_time_s"] == pytest.approx(5.0, abs=0.15)
    assert res["offboard_uptime_pct"] == pytest.approx(100.0)
    assert res["min_separation_m"] == pytest.approx(1.5, abs=0.05)


@pytest.mark.parametrize(
    ("kwargs", "mode", "expected_tag"),
    [
        ({"min_sep_during_fault": 0.65}, "hold_last_command", "SEVERE_SEPARATION_BREACH"),
        ({"min_sep_during_fault": 1.05}, "degraded_safe_loiter", "DEGRADED_PERSISTENT_SEPARATION"),
        ({"recover_after_s": None}, "hold_last_command", "RECOVERY_TIMEOUT"),
        ({"offboard_dropout": True}, "hold_last_command", "UNPLANNED_AUTOPILOT_DROPOUT"),
        ({"gz_rtf": 0.80}, "hold_last_command", "LOW_RTF"),
        ({"post_restore_stale": True}, "hold_last_command", "POST_RESTORE_STALE_TELEMETRY"),
    ],
)
def test_evaluate_repeat_triggers_all_experiment_plan_failure_criteria(
    kwargs: dict, mode: str, expected_tag: str
) -> None:
    rows, off_samples = _synthetic_run(**kwargs)
    res = evaluate_repeat(
        rows=rows,
        events={
            "behavior_mode": mode,
            "link": "coordination",
            "seed": 202,
            "outage_s": 8.0,
            "drop_rate": 1.0,
            "faulted_drones": [1, 2],
            "t_fault_start_wall_s": 100.0,
            "t_fault_end_wall_s": 108.0,
            "offboard_samples": off_samples,
        },
    )
    assert res["passed"] is False
    assert any(expected_tag in reason for reason in res["failure_reasons"])


def test_aggregate_sweep_cells_and_find_failure_boundaries() -> None:
    repeats = []
    for seed_idx, seed in enumerate((101, 202, 303, 404, 505)):
        repeats.append(
            {
                "behavior_mode": "hold_last_command",
                "seed": seed,
                "outage_s": 2.0,
                "passed": True,
                "recovered": True,
                "recovery_time_s": 2.0 + 0.2 * seed_idx,
                "min_separation_m": 1.8,
                "offboard_uptime_pct": 100.0,
                "real_time_factor": 0.99,
            }
        )
        repeats.append(
            {
                "behavior_mode": "hold_last_command",
                "seed": seed,
                "outage_s": 8.0,
                "passed": seed_idx < 3,
                "recovered": seed_idx < 3,
                "recovery_time_s": 5.0 if seed_idx < 3 else None,
                "min_separation_m": 0.68 if seed_idx >= 3 else 1.3,
                "offboard_uptime_pct": 100.0,
                "real_time_factor": 0.98,
                "failure_reasons": [] if seed_idx < 3 else ["SEVERE_SEPARATION_BREACH"],
            }
        )
    cells = aggregate_sweep_cells(repeats, sweep_key="outage_s")
    assert len(cells) == 2
    assert cells[0]["pass_rate"] == pytest.approx(1.0)
    assert cells[0]["stats"]["recovery_time_s"]["mean"] == pytest.approx(2.4)
    assert cells[0]["stats"]["recovery_time_s"]["std"] > 0.0
    assert cells[1]["pass_rate"] == pytest.approx(0.6)
    boundaries = find_failure_boundaries(cells, sweep_key="outage_s")
    assert boundaries["hold_last_command"] == pytest.approx(8.0)
