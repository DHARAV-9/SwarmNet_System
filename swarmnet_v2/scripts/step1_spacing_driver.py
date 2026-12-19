#!/usr/bin/env python3
"""In-container ROS2/HTTP driver verifying Step 1 Formation Spacing Control on live N=5."""

from __future__ import annotations

import argparse
from functools import partial
import json
import math
from pathlib import Path
import time
import urllib.error
import urllib.request

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from swarmnet_msgs.msg import DesiredFormation, DroneState

from swarmnet_master.geo import WorldGeoReference


def _http_json(url: str, payload: dict | None = None, timeout_s: float = 8.0) -> tuple[int, dict]:
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    req = urllib.request.Request(
        url,
        data=data,
        headers={"Content-Type": "application/json"} if data is not None else {},
        method="POST" if data is not None else "GET",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            return int(resp.status), json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as err:
        return int(err.code), json.loads(err.read().decode("utf-8"))


class Step1SpacingDriver(Node):
    """Tracks live N=5 telemetry, targets, safety, and mission status during spacing tests."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("step1_spacing_driver")
        self.n_drones = n_drones
        self.mission_status: dict | None = None
        self.safety_status: dict | None = None
        self.targets: dict[int, tuple[float, float, float]] = {}
        self.drone_msgs: dict[int, DroneState] = {}

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/swarm/mission_status", self._on_status, latched)
        self.create_subscription(String, "/swarm/safety_status", self._on_safety, latched)
        self.create_subscription(DesiredFormation, "/swarm/desired_formation", self._on_formation, latched)
        for did in range(1, n_drones + 1):
            self.create_subscription(DroneState, f"/swarm/drone_{did}/state", partial(self._on_drone, did), 10)

    def _on_status(self, msg: String) -> None:
        self.mission_status = json.loads(msg.data)

    def _on_safety(self, msg: String) -> None:
        self.safety_status = json.loads(msg.data)

    def _on_formation(self, msg: DesiredFormation) -> None:
        self.targets = {int(t.drone_id): (float(t.x), float(t.y), float(t.z)) for t in msg.targets}

    def _on_drone(self, did: int, msg: DroneState) -> None:
        if msg.alive and msg.comms_healthy and all(map(math.isfinite, (msg.x, msg.y, msg.z))):
            self.drone_msgs[did] = msg

    def sync_min_sep_3d(self, max_skew_s: float = 0.04) -> float | None:
        if len(self.drone_msgs) < self.n_drones:
            return None
        msgs = [self.drone_msgs[d] for d in range(1, self.n_drones + 1)]
        ts = [float(m.timestamp) for m in msgs]
        if max(ts) - min(ts) > max_skew_s:
            return None
        best = float("inf")
        for i in range(len(msgs)):
            for j in range(i + 1, len(msgs)):
                d = math.dist((msgs[i].x, msgs[i].y, msgs[i].z), (msgs[j].x, msgs[j].y, msgs[j].z))
                if d < best:
                    best = d
        return best

    def sample_hover_window(self, seconds: float) -> dict:
        sq_errs: list[float] = []
        min_sep = float("inf")
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            for _ in range(10):
                rclpy.spin_once(self, timeout_sec=0.0)
            if len(self.drone_msgs) == self.n_drones and len(self.targets) == self.n_drones:
                for did in range(1, self.n_drones + 1):
                    m = self.drone_msgs[did]
                    t = self.targets[did]
                    sq_errs.append(math.dist((float(m.x), float(m.y), float(m.z)), t))
                sep = self.sync_min_sep_3d()
                if sep is not None:
                    min_sep = min(min_sep, sep)
        assert sq_errs, "No hover samples captured"
        sorted_e = sorted(sq_errs)
        rms = math.sqrt(sum(e * e for e in sq_errs) / len(sq_errs))
        p95 = sorted_e[min(len(sorted_e) - 1, int(0.95 * (len(sorted_e) - 1)))]
        return {
            "samples": len(sq_errs),
            "rms_error_m": round(rms, 4),
            "p95_error_m": round(p95, 4),
            "max_error_m": round(max(sorted_e), 4),
            "sync_min_sep_m": round(min_sep, 4) if math.isfinite(min_sep) else None,
        }

    def wait_until(self, pred, timeout_s: float, desc: str) -> dict:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            for _ in range(10):
                rclpy.spin_once(self, timeout_sec=0.0)
            if self.mission_status is not None and pred(self.mission_status):
                return self.mission_status
        raise TimeoutError(f"Timed out waiting for {desc}; last status={self.mission_status}")


def _change_spacing_and_track_ramp(node: Step1SpacingDriver, ui_url: str, target_sp: float) -> dict:
    start_eff = float((node.mission_status or {}).get("effective_spacing_m", 2.0))
    t0 = time.monotonic()
    code, resp = _http_json(f"{ui_url}/api/params", {"spacing_m": target_sp})
    assert code == 200 and resp.get("ok"), f"spacing_m={target_sp} rejected: {code} {resp}"

    eff_trace: list[float] = [start_eff]
    saw_ramping = False
    deadline = time.monotonic() + 12.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.0)
        st = node.mission_status or {}
        eff = float(st.get("effective_spacing_m", target_sp))
        if eff_trace[-1] != eff:
            eff_trace.append(eff)
        if st.get("spacing_ramping"):
            saw_ramping = True
        if abs(eff - target_sp) <= 1e-3 and not st.get("spacing_ramping"):
            break
    else:
        raise TimeoutError(f"Timed out waiting for effective_spacing_m->{target_sp}: {node.mission_status}")
    elapsed = time.monotonic() - t0
    step_deltas = [abs(eff_trace[i] - eff_trace[i - 1]) for i in range(1, len(eff_trace))]
    # Allow small hover settle before sampling steady formation error
    node.sample_hover_window(3.0)
    stats = node.sample_hover_window(6.0)
    return {
        "target_spacing_m": target_sp,
        "from_spacing_m": round(start_eff, 3),
        "ramp_duration_s": round(elapsed, 3),
        "saw_ramping_flag": saw_ramping,
        "max_step_delta_m": round(max(step_deltas, default=0.0), 4),
        "trace_points": len(eff_trace),
        **stats,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--n-drones", type=int, default=5)
    parser.add_argument("--ui-url", default="http://127.0.0.1:8080")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = Step1SpacingDriver(args.n_drones)
    try:
        st0 = node.wait_until(
            lambda s: isinstance(s.get("world_geo_origin"), dict) and len(node.drone_msgs) == args.n_drones,
            timeout_s=30.0,
            desc="ready world_geo_origin and N=5 states",
        )
        o = st0["world_geo_origin"]
        ref = WorldGeoReference(o["lat0_deg"], o["lon0_deg"], o["alt0_m"])

        # 1. Baseline 2.0 m steady hover
        hover_20 = node.sample_hover_window(6.0)

        # 2. Invalid spacing rejection (< 1.5 m)
        c_min, b_min = _http_json(f"{args.ui_url}/api/params", {"spacing_m": 1.2})
        assert c_min == 400 and "1.5" in b_min.get("error", ""), f"Expected 400 <1.5m error, got {c_min} {b_min}"

        # 3. Invalid spacing outside temporary geofence
        c_fset, _ = _http_json(f"{args.ui_url}/api/params", {"geofence_radius_m": 4.0})
        assert c_fset == 200
        c_fout, b_fout = _http_json(f"{args.ui_url}/api/params", {"spacing_m": 4.5})
        assert c_fout in (400, 409) and "geofence" in b_fout.get("error", "").lower(), f"Expected geofence reject: {c_fout} {b_fout}"
        c_frst, _ = _http_json(f"{args.ui_url}/api/params", {"geofence_radius_m": 150.0})
        assert c_frst == 200

        # 4. Invalid spacing inside temporary no-fly zone
        nf_verts = [(3.4, -2.5), (7.0, -2.5), (7.0, 2.5), (3.4, 2.5)]
        nf_wps = [{"lat": ref.world_enu_to_latlon(x, y, 0.0)[0], "lon": ref.world_enu_to_latlon(x, y, 0.0)[1]} for x, y in nf_verts]
        c_nfset, _ = _http_json(f"{args.ui_url}/api/nofly", {"zones": [{"id": "sp-nfz", "label": "East Pad", "waypoints": nf_wps}]})
        assert c_nfset == 200
        c_nfout, b_nfout = _http_json(f"{args.ui_url}/api/params", {"spacing_m": 3.5})
        assert c_nfout in (400, 409) and "east pad" in b_nfout.get("error", "").lower(), f"Expected nofly reject: {c_nfout} {b_nfout}"
        c_nfclr, _ = _http_json(f"{args.ui_url}/api/nofly", {"zones": []})
        assert c_nfclr == 200

        # 5. Smooth ramp 2.0 -> 1.5 m -> 3.0 m -> 2.0 m
        hover_15 = _change_spacing_and_track_ramp(node, args.ui_url, 1.5)
        hover_30 = _change_spacing_and_track_ramp(node, args.ui_url, 3.0)
        hover_back20 = _change_spacing_and_track_ramp(node, args.ui_url, 2.0)

        # 6. Slow fleet while spacing changes during motion (goal 0 -> 24 m ENU East)
        la24, lo24, _ = ref.world_enu_to_latlon(24.0, 0.0, 0.0)
        c_g, r_g = _http_json(f"{args.ui_url}/api/goal", {"lat": la24, "lon": lo24})
        assert c_g == 200 and r_g.get("ok")
        pre_st = node.wait_until(
            lambda s: s.get("state") == "MOVING" and float(s.get("speed_mps", 0.0)) >= 1.30,
            timeout_s=15.0,
            desc="cruise speed >= 1.30 m/s before mid-flight spacing change",
        )
        pre_speed = float(pre_st["speed_mps"])

        c_mid, r_mid = _http_json(f"{args.ui_url}/api/params", {"spacing_m": 3.0})
        assert c_mid == 200 and r_mid.get("ok")
        min_ramp_speed = 999.0
        post_resume_speed = 0.0
        saw_ramp_motion = False
        motion_min_sep = float("inf")
        deadline_m = time.monotonic() + 50.0
        while time.monotonic() < deadline_m:
            rclpy.spin_once(node, timeout_sec=0.05)
            for _ in range(10):
                rclpy.spin_once(node, timeout_sec=0.0)
            st = node.mission_status or {}
            spd = float(st.get("speed_mps", 0.0))
            if st.get("spacing_ramping"):
                saw_ramp_motion = True
                min_ramp_speed = min(min_ramp_speed, spd)
            elif saw_ramp_motion and st.get("state") == "MOVING":
                post_resume_speed = max(post_resume_speed, spd)
            sep = node.sync_min_sep_3d()
            if sep is not None:
                motion_min_sep = min(motion_min_sep, sep)
            if st.get("state") == "ARRIVED":
                break
        assert saw_ramp_motion, "Did not observe spacing_ramping=True during mid-flight change"
        assert min_ramp_speed <= 0.85, f"Fleet did not slow down during mid-flight spacing change: min_ramp_speed={min_ramp_speed}"
        assert post_resume_speed >= 1.25, f"Fleet did not resume speed after ramp: post_resume_speed={post_resume_speed}"
        assert motion_min_sep >= 1.20

        # Finish arrival prompt & return home via corridor gap (3.0 m) so corridor squeeze UI badge is also live-verified
        c_fin, _ = _http_json(f"{args.ui_url}/api/arrival_action", {"action": "finish"})
        assert c_fin == 200
        _change_spacing_and_track_ramp(node, args.ui_url, 2.0)

        w_top = [(10.0, 1.5), (18.0, 1.5), (18.0, 160.0), (10.0, 160.0)]
        w_bot = [(10.0, -160.0), (18.0, -160.0), (18.0, -1.5), (10.0, -1.5)]
        zones_gap = [
            {"id": "gap-top", "label": "Gap North", "waypoints": [{"lat": ref.world_enu_to_latlon(x, y, 0.0)[0], "lon": ref.world_enu_to_latlon(x, y, 0.0)[1]} for x, y in w_top]},
            {"id": "gap-bot", "label": "Gap South", "waypoints": [{"lat": ref.world_enu_to_latlon(x, y, 0.0)[0], "lon": ref.world_enu_to_latlon(x, y, 0.0)[1]} for x, y in w_bot]},
        ]
        c_gap, _ = _http_json(f"{args.ui_url}/api/nofly", {"zones": zones_gap})
        assert c_gap == 200
        la0, lo0, _ = ref.world_enu_to_latlon(0.0, 0.0, 0.0)
        c_rt, r_rt = _http_json(f"{args.ui_url}/api/route", {"waypoints": [{"lat": la0, "lon": lo0}]})
        assert c_rt == 200 and r_rt.get("ok"), r_rt
        saw_squeeze_badge = False
        squeeze_snapshot = None
        dl_gap = time.monotonic() + 65.0
        while time.monotonic() < dl_gap:
            rclpy.spin_once(node, timeout_sec=0.05)
            for _ in range(10):
                rclpy.spin_once(node, timeout_sec=0.0)
            st = node.mission_status or {}
            corr = st.get("corridor") or {}
            if corr.get("active_mode") in ("squeezed_spacing", "column") and abs(float(corr.get("active_spacing_m", 2.0)) - float(st.get("formation_spacing_m", 2.0))) > 0.01:
                saw_squeeze_badge = True
                squeeze_snapshot = {"mode": corr.get("active_mode"), "user_spacing_m": st.get("formation_spacing_m"), "corridor_spacing_m": corr.get("active_spacing_m")}
            if st.get("state") == "ARRIVED":
                break
        assert saw_squeeze_badge, "Did not trigger corridor squeeze override spacing during return gap"
        _http_json(f"{args.ui_url}/api/arrival_action", {"action": "finish"})
        _http_json(f"{args.ui_url}/api/nofly", {"zones": []})

        cum = (node.safety_status or {}).get("cumulative") or {}
        by_kind = cum.get("by_kind") or {}
        report = {
            "hover_2_0m": hover_20,
            "hover_1_5m": hover_15,
            "hover_3_0m": hover_30,
            "hover_restore_2_0m": hover_back20,
            "rejections": {
                "below_min_1_2m": {"status": c_min, "error": b_min.get("error")},
                "geofence_outside": {"status": c_fout, "error": b_fout.get("error")},
                "nofly_overlap": {"status": c_nfout, "error": b_nfout.get("error")},
            },
            "motion_slowdown_on_spacing_change": {
                "pre_speed_mps": round(pre_speed, 3),
                "min_speed_during_ramp_mps": round(min_ramp_speed, 3),
                "post_speed_mps": round(post_resume_speed, 3),
                "sync_min_sep_m": round(motion_min_sep, 4),
            },
            "corridor_squeeze_override": squeeze_snapshot,
            "min_sep_violations": int(by_kind.get("MIN_SEPARATION", 0)),
            "safety_cumulative": cum,
        }
        Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
        print("STEP1_SPACING_DRIVER_DONE", json.dumps(report), flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
