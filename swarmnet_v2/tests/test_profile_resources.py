"""Unit tests for resource profiling helpers and Phase 2 runtime config."""

from __future__ import annotations

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "scripts"))

import profile_resources


def test_profile_containers_match_compose_services() -> None:
    assert profile_resources.CONTAINERS == ("swarmnet_px4", "swarmnet_ros2")
    assert "swarmnet_ai" not in profile_resources.CONTAINERS


@pytest.mark.parametrize(
    ("text", "expected"),
    [
        ("512B", 512.0),
        ("1.5KiB", 1.5 * 1024),
        ("245.5MiB", 245.5 * (1024**2)),
        ("2.66GiB", 2.66 * (1024**3)),
        ("100kB", 100_000.0),
        ("12.5MB", 12.5 * (1000**2)),
        ("1.5GB", 1.5 * (1000**3)),
    ],
)
def test_bytes_from_docker_parses_iec_and_si_units(text: str, expected: float) -> None:
    assert profile_resources.bytes_from_docker(text) == pytest.approx(expected)


def test_summarize_rows_computes_per_container_and_total_peaks() -> None:
    rows = [
        {
            "timestamp": 10.0,
            "container": "swarmnet_px4",
            "cpu_percent": "150.0",
            "memory_bytes": str(200 * 1024**2),
            "memory_limit_bytes": str(2 * 1024**3),
        },
        {
            "timestamp": 10.0,
            "container": "swarmnet_ros2",
            "cpu_percent": "100.0",
            "memory_bytes": str(824 * 1024**2),
            "memory_limit_bytes": str(3 * 1024**3),
        },
        {
            "timestamp": 11.0,
            "container": "swarmnet_px4",
            "cpu_percent": "250.0",
            "memory_bytes": str(300 * 1024**2),
            "memory_limit_bytes": str(2 * 1024**3),
        },
        {
            "timestamp": 11.0,
            "container": "swarmnet_ros2",
            "cpu_percent": "120.0",
            "memory_bytes": str(1748 * 1024**2),
            "memory_limit_bytes": str(3 * 1024**3),
        },
    ]

    summary = profile_resources.summarize_rows(rows)
    assert summary["ticks"] == 2
    assert summary["peak_total_ram_gib"] == pytest.approx(2.0)
    assert summary["mean_total_ram_gib"] == pytest.approx(1.5)
    assert summary["peak_total_cpu_pct"] == pytest.approx(370.0)
    assert summary["mean_total_cpu_pct"] == pytest.approx(310.0)
    assert summary["containers"]["swarmnet_px4"]["cpu_peak_pct"] == pytest.approx(250.0)
    assert summary["containers"]["swarmnet_ros2"]["mem_peak_mib"] == pytest.approx(1748.0)


def test_cyclone_config_raises_participant_index_above_default_nine() -> None:
    cfg = Path(__file__).parents[1] / "config" / "cyclone_config.xml"
    root = ET.fromstring(cfg.read_text(encoding="utf-8"))
    ns = {"c": "https://cdds.io/config"}
    max_idx = root.find("./c:Domain/c:Discovery/c:MaxAutoParticipantIndex", ns)
    assert max_idx is not None and max_idx.text is not None
    assert int(max_idx.text.strip()) >= 100


def test_compose_caps_reflect_step7_rebalance() -> None:
    compose = (Path(__file__).parents[1] / "docker-compose.yml").read_text(encoding="utf-8")
    assert "mem_limit: 2g" in compose
    assert "cpus: 6.5" in compose
    assert "mem_limit: 3g" in compose
    assert "cpus: 3.0" in compose


def test_swarm_startup_sets_battery_stream_and_single_instance_ulog() -> None:
    startup = (
        Path(__file__).parents[1] / "px4_config" / "scripts" / "swarm_startup.sh"
    ).read_text(encoding="utf-8")
    assert "mavlink stream -u \"$offboard_local\" -s BATTERY_STATUS -r 2" in startup
    assert 'if [ "$px4_instance" -ne 0 ]; then' in startup
    assert "param set SDLOG_MODE -1" in startup
    assert "logger stop" in startup

