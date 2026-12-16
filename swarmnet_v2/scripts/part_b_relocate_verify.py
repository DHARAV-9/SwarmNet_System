#!/usr/bin/env python3
"""Host verifier for Part B (relocate simulation ~6,344 km to India) + Part C (route preview & Gz camera)."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys
import time
import urllib.request

SCRIPTS_DIR = Path(__file__).resolve().parent
V2_ROOT = SCRIPTS_DIR.parent
REPO_ROOT = V2_ROOT.parent
EVIDENCE_DIR = V2_ROOT / "logs" / "evidence"
sys.path.insert(0, str(SCRIPTS_DIR))

from sim_manager import SimManager  # noqa: E402
from step7_scale_run import _docker_cmd, dump_logs, run_fg  # noqa: E402
from v2_web_ui import load_env_lock  # noqa: E402

# Vadodara / Halol, Gujarat, India (~6,344.31 km @ 091.9 deg True from Zurich)
TARGET_INDIA_LAT = 22.3973186
TARGET_INDIA_LON = 73.5478080
TARGET_INDIA_ALT = 40.0


def main() -> int:
    os.environ.update(load_env_lock())
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    pre_json = EVIDENCE_DIR / "part_b_pre_events.json"
    post_json = EVIDENCE_DIR / "part_b_post_events.json"
    csv_host = EVIDENCE_DIR / "part_b_relocate_metrics.csv"
    summary_host = EVIDENCE_DIR / "part_b_relocate_summary.json"
    verify_json = EVIDENCE_DIR / "part_b_relocate_verify.json"
    for p in (pre_json, post_json, csv_host, summary_host, verify_json):
        p.unlink(missing_ok=True)

    mgr = SimManager(
        n_drones=5,
        grid_width=3,
        spacing_m=2.0,
        altitude_m=2.5,
        camera_drone_id=1,
        camera_width=640,
        camera_height=480,
        camera_fps=5.0,
        geofence_radius_m=150.0,
        build_ros=True,
        takeoff_after_start=True,
    )
    ros_env = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"

    try:
        init_info = mgr.start_initial()
        init_orig = init_info["world_geo_origin"]
        print(f"[verify] Zurich initial ready: {init_orig}", flush=True)

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/part_b_relocate_driver.py "
            f"--phase pre --n-drones 5 --ui-url http://127.0.0.1:8080 "
            f"--target-lat {TARGET_INDIA_LAT} --target-lon {TARGET_INDIA_LON} "
            f"--output /evidence/part_b_pre_events.json",
            timeout=120.0,
        )

        # Trigger live relocation via HTTP POST /api/relocate just as the browser UI does
        req = urllib.request.Request(
            "http://127.0.0.1:8080/api/relocate",
            data=json.dumps({
                "lat": TARGET_INDIA_LAT,
                "lon": TARGET_INDIA_LON,
                "alt": TARGET_INDIA_ALT,
            }).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=10.0) as resp:
            rel_http = json.loads(resp.read().decode("utf-8"))
            assert resp.status == 202 and rel_http.get("ok") is True, rel_http
        print(f"[verify] POST /api/relocate 202 accepted: {rel_http['message']}", flush=True)

        rel_summary = mgr.process_pending_relocate_once()
        assert rel_summary is not None, "SimManager did not process pending relocation request"

        t_collect_start = time.monotonic()
        collector = subprocess.Popen(
            _docker_cmd(
                "ros2_nodes",
                f"{ros_env} && exec /ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector "
                f"--ros-args -p n_drones:=5 -p duration_s:=0.0 -p rate_hz:=10.0 "
                f"-p csv_path:=/evidence/part_b_relocate_metrics.csv "
                f"-p summary_path:=/evidence/part_b_relocate_summary.json",
            )
        )
        try:
            run_fg(
                "ros2_nodes",
                f"{ros_env} && python3 /swarmnet/scripts/part_b_relocate_driver.py "
                f"--phase post --n-drones 5 --ui-url http://127.0.0.1:8080 "
                f"--target-lat {TARGET_INDIA_LAT} --target-lon {TARGET_INDIA_LON} --target-alt {TARGET_INDIA_ALT} "
                f"--prev-lat {init_orig['lat0_deg']} --prev-lon {init_orig['lon0_deg']} "
                f"--output /evidence/part_b_post_events.json",
                timeout=420.0,
            )
            rem_rtf_window = 65.0 - (time.monotonic() - t_collect_start)
            if rem_rtf_window > 0.0:
                print(f"[verify] Holding hover {rem_rtf_window:.1f}s to ensure >= 60 s RTF measurement window...", flush=True)
                time.sleep(rem_rtf_window)
        finally:
            subprocess.run(
                _docker_cmd(
                    "ros2_nodes",
                    "pkill -INT -f '/ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector' || true",
                ),
                check=False,
            )
            try:
                collector.wait(timeout=15.0)
            except subprocess.TimeoutExpired:
                collector.kill()
                collector.wait()

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py land --n-drones 5 --timeout 120",
            timeout=140.0,
        )

        # Verify /api/state shows completed relocation telemetry from host browser perspective
        with urllib.request.urlopen("http://127.0.0.1:8080/api/state", timeout=5.0) as resp:
            host_ui_state = json.loads(resp.read().decode("utf-8"))

        pre_data = json.loads(pre_json.read_text(encoding="utf-8"))
        post_data = json.loads(post_json.read_text(encoding="utf-8"))
        summary = json.loads(summary_host.read_text(encoding="utf-8"))

        combined = {
            "initial_bringup": init_info,
            "pre_relocate": pre_data,
            "relocate_http_response": rel_http,
            "relocation": rel_summary,
            "post_relocate": post_data,
            "host_ui_relocate_state": host_ui_state.get("relocate"),
            "metrics_summary": {
                "n_drones": summary.get("n_drones"),
                "duration_wall_s": summary.get("duration_wall_s"),
                "duration_sim_s": summary.get("duration_sim_s"),
                "stale_samples": summary.get("stale_samples"),
                "mean_gz_rtf": summary.get("mean_gz_rtf"),
                "real_time_factor": summary.get("real_time_factor"),
                "min_separation_m": summary.get("min_separation_m"),
                "truth_error": summary.get("truth_error"),
                "est_error": summary.get("est_error"),
            },
        }
        verify_json.write_text(json.dumps(combined, indent=2), encoding="utf-8")
        print("PART_B_RELOCATE_VERIFY_COMBINED", json.dumps(combined, indent=2), flush=True)

        assert float(summary.get("duration_wall_s") or 0.0) >= 60.0, summary
        assert summary["n_drones"] == 5, summary
        assert int(summary.get("stale_samples") or 0) <= 10, f"Excessive stale samples: {summary}"
        assert float(summary["min_separation_m"]) >= 1.2, summary
        assert post_data["safety_violations"]["min_sep_violations"] == 0, post_data
        print(
            f"PART B + C VERIFICATION PASSED (restart_duration_s={rel_summary['restart_duration_s']}s, "
            f"mean_gz_rtf={summary.get('mean_gz_rtf')}).",
            flush=True,
        )
        return 0
    except Exception:
        dump_logs([(s, n_) for s, n_, _ in mgr.bg_procs])
        raise
    finally:
        mgr.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
