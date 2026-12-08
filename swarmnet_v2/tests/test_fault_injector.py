"""Unit tests for deterministic FaultSpec and FaultInjector behavior."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "swarmnet_ros2" / "swarmnet_follower"))

from swarmnet_follower.fault_injector import FaultInjector, FaultSpec, select_faulted_drones


def test_select_faulted_drones_is_deterministic_and_diverse_across_seeds() -> None:
    picks = [select_faulted_drones(5, 2, seed) for seed in (101, 202, 303, 404, 505)]
    assert picks == [select_faulted_drones(5, 2, seed) for seed in (101, 202, 303, 404, 505)]
    for pair in picks:
        assert len(pair) == 2
        assert pair[0] < pair[1]
        assert all(1 <= did <= 5 for did in pair)
    assert len(set(picks)) >= 3


def test_fault_spec_json_round_trip() -> None:
    spec = FaultSpec.create(
        active=True,
        seed=303,
        link="both",
        n_drones=5,
        n_faulted=2,
        drop_rate=0.8,
        start_mono_s=100.0,
        duration_s=8.0,
        trigger_seq=7,
    )
    decoded = FaultSpec.from_json(spec.to_json())
    assert decoded == spec
    assert decoded.end_mono_s == pytest.approx(108.0)


def test_coordination_blackout_gates_only_selected_drones_inside_window() -> None:
    spec = FaultSpec.create(
        active=True,
        seed=101,
        link="coordination",
        n_drones=5,
        n_faulted=2,
        drop_rate=1.0,
        start_mono_s=50.0,
        duration_s=8.0,
        trigger_seq=1,
    )
    injector = FaultInjector(spec)
    faulted = set(spec.faulted_drones)
    healthy = set(range(1, 6)) - faulted

    for did in range(1, 6):
        assert not injector.should_drop_coordination_downstream(did, 49.99)
        assert not injector.should_drop_coordination_upstream(did, 49.99)

    for did in faulted:
        assert injector.should_drop_coordination_downstream(did, 50.0)
        assert injector.should_drop_coordination_upstream(did, 57.99)
    for did in healthy:
        assert not injector.should_drop_coordination_downstream(did, 50.0)
        assert not injector.should_drop_coordination_upstream(did, 54.0)

    for did in range(1, 6):
        assert not injector.should_drop_coordination_downstream(did, 58.0)
        assert not injector.should_drop_coordination_upstream(did, 58.0)


@pytest.mark.parametrize("p_drop", [0.0, 0.5, 0.8, 0.9, 1.0])
def test_offboard_bernoulli_drop_rate_is_seeded_and_accurate(p_drop: float) -> None:
    spec = FaultSpec.create(
        active=True,
        seed=202,
        link="offboard",
        n_drones=5,
        n_faulted=2,
        drop_rate=p_drop,
        start_mono_s=10.0,
        duration_s=250.0,
        trigger_seq=1,
    )
    target_did = spec.faulted_drones[0]
    healthy_did = next(d for d in range(1, 6) if d not in spec.faulted_drones)

    inj_a = FaultInjector(spec)
    inj_b = FaultInjector(spec)
    seq_a = [inj_a.should_drop_offboard_tx(target_did, 10.0 + i * 0.05) for i in range(4000)]
    seq_b = [inj_b.should_drop_offboard_tx(target_did, 10.0 + i * 0.05) for i in range(4000)]
    assert seq_a == seq_b

    observed_rate = sum(seq_a) / len(seq_a)
    if p_drop in (0.0, 1.0):
        assert observed_rate == pytest.approx(p_drop)
    else:
        assert abs(observed_rate - p_drop) < 0.025
    assert not any(inj_a.should_drop_offboard_tx(healthy_did, 10.0 + i * 0.05) for i in range(100))
