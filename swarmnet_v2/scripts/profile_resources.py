#!/usr/bin/env python3
"""Record Docker container RAM/CPU usage and enforce the Phase 2 RAM budget."""

from __future__ import annotations

import argparse
from collections import defaultdict
import csv
import json
import re
import subprocess
import time
from pathlib import Path

CONTAINERS = ("swarmnet_px4", "swarmnet_ros2")
UNITS = {
    "B": 1,
    "KiB": 1024,
    "MiB": 1024**2,
    "GiB": 1024**3,
    "kB": 1000,
    "KB": 1000,
    "MB": 1000**2,
    "GB": 1000**3,
}


def bytes_from_docker(value: str) -> float:
    """Convert Docker's human-readable memory values to bytes."""
    match = re.fullmatch(r"\s*([0-9.]+)\s*(B|KiB|MiB|GiB|kB|KB|MB|GB)\s*", value)
    if match is None:
        raise ValueError(f"unsupported Docker memory value: {value!r}")
    return float(match.group(1)) * UNITS[match.group(2)]


def sample() -> list[dict[str, str]]:
    """Return one Docker stats snapshot for all Phase 2 containers."""
    command = [
        "docker",
        "stats",
        "--no-stream",
        "--format",
        "{{.Name}},{{.CPUPerc}},{{.MemUsage}}",
        *CONTAINERS,
    ]
    completed = subprocess.run(command, check=True, text=True, capture_output=True)
    rows: list[dict[str, str]] = []
    for line in completed.stdout.splitlines():
        name, cpu_percent, memory = line.split(",", maxsplit=2)
        used, limit = (part.strip() for part in memory.split("/", maxsplit=1))
        rows.append(
            {
                "container": name,
                "cpu_percent": cpu_percent.rstrip("%"),
                "memory_bytes": str(int(bytes_from_docker(used))),
                "memory_limit_bytes": str(int(bytes_from_docker(limit))),
            }
        )
    return rows


def summarize_rows(rows: list[dict[str, str | float]]) -> dict:
    """Summarize per-container and combined RAM/CPU metrics from sampled rows."""
    by_container: dict[str, list[dict[str, str | float]]] = defaultdict(list)
    by_tick: dict[float, list[dict[str, str | float]]] = defaultdict(list)
    for row in rows:
        name = str(row["container"])
        by_container[name].append(row)
        by_tick[float(row["timestamp"])].append(row)

    total_bytes_per_tick = [
        sum(float(r["memory_bytes"]) for r in tick_rows) for tick_rows in by_tick.values()
    ]
    total_cpu_per_tick = [
        sum(float(r["cpu_percent"]) for r in tick_rows) for tick_rows in by_tick.values()
    ]

    per_container = {}
    for name, c_rows in sorted(by_container.items()):
        cpus = [float(r["cpu_percent"]) for r in c_rows]
        mems_mib = [float(r["memory_bytes"]) / (1024**2) for r in c_rows]
        limits_gib = [float(r["memory_limit_bytes"]) / (1024**3) for r in c_rows]
        per_container[name] = {
            "samples": len(c_rows),
            "cpu_mean_pct": sum(cpus) / len(cpus),
            "cpu_peak_pct": max(cpus),
            "mem_mean_mib": sum(mems_mib) / len(mems_mib),
            "mem_peak_mib": max(mems_mib),
            "mem_limit_gib": max(limits_gib),
        }

    peak_total_gib = (max(total_bytes_per_tick) / (1024**3)) if total_bytes_per_tick else 0.0
    mean_total_gib = (
        (sum(total_bytes_per_tick) / len(total_bytes_per_tick) / (1024**3))
        if total_bytes_per_tick
        else 0.0
    )
    return {
        "ticks": len(by_tick),
        "peak_total_ram_gib": peak_total_gib,
        "mean_total_ram_gib": mean_total_gib,
        "peak_total_cpu_pct": max(total_cpu_per_tick) if total_cpu_per_tick else 0.0,
        "mean_total_cpu_pct": (
            sum(total_cpu_per_tick) / len(total_cpu_per_tick) if total_cpu_per_tick else 0.0
        ),
        "containers": per_container,
    }


def main() -> None:
    """Sample for a configured duration and fail when peak RAM exceeds budget."""
    parser = argparse.ArgumentParser(description="Profile SwarmNet V2 Docker resources")
    parser.add_argument("--duration", type=int, default=60)
    parser.add_argument("--interval", type=float, default=1.0)
    parser.add_argument("--budget-gb", type=float, default=14.0)
    parser.add_argument("--output", type=Path, default=Path("logs/resources_phase2.csv"))
    parser.add_argument("--summary-output", type=Path, default=None)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    deadline = time.monotonic() + args.duration
    recorded_rows: list[dict[str, str | float]] = []
    with args.output.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(
            output,
            fieldnames=["timestamp", "container", "cpu_percent", "memory_bytes", "memory_limit_bytes"],
        )
        writer.writeheader()
        while True:
            tick_start = time.monotonic()
            rows = sample()
            timestamp = time.time()
            for row in rows:
                full_row = {"timestamp": timestamp, **row}
                writer.writerow(full_row)
                recorded_rows.append(full_row)
            if time.monotonic() >= deadline:
                break
            remaining = args.interval - (time.monotonic() - tick_start)
            if remaining > 0.0:
                time.sleep(remaining)
    summary = summarize_rows(recorded_rows)
    if args.summary_output is not None:
        args.summary_output.parent.mkdir(parents=True, exist_ok=True)
        args.summary_output.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    peak_gb = summary["peak_total_ram_gib"]
    print(json.dumps(summary, indent=2), flush=True)
    print(f"Peak Phase 2 Docker RAM: {peak_gb:.2f} GiB", flush=True)
    if peak_gb > args.budget_gb:
        raise SystemExit(f"RAM budget exceeded: {peak_gb:.2f} GiB > {args.budget_gb:.2f} GiB")


if __name__ == "__main__":
    main()
