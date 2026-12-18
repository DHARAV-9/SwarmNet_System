#!/usr/bin/env python3
"""In-container driver verifying Step 2 Virtual Hits (settings, Demo Hit, Reset, real polygon hit, sustained Gazebo flight)."""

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
from swarmnet_msgs.msg import DroneState

from swarmnet_master.geo import WorldGeoReference


def _http_json(url: str, payload: dict | None = None, timeout_s: float = 6.0) -> tuple[int, dict]:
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


class F2VirtualHitsDriver(Node):
    """Drive Demo Hit, threshold parameter updates, Reset, and real threshold breach on N=5."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("f2_virtual_hits_driver")
        self.n_drones = n_drones
        self.mission_status: dict | None = None
        self.safety_status: dict | None = None
        self.positions: dict[int, tuple[float, float, float]] = {}
        self.healthy: dict[int, bool] = {}

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/swarm/mission_status", self._on_status, latched)
        self.create_subscription(String, "/swarm/safety_status", self._on_safety, latched)
        for did in range(1, n_drones + 1):
            self.create_subscription(DroneState, f"/swarm/drone_{did}/state", partial(self._on_drone, did), 10)

    def _on_status(self, msg: String) -> None:
        self.mission_status = json.loads(msg.data)

    def _on_safety(self, msg: String) -> None:
        self.safety_status = json.loads(msg.data)

    def _on_drone(self, did: int, msg: DroneState) -> None:
        ok = bool(msg.alive and msg.comms_healthy)
        self.healthy[did] = ok
        if ok:
            pos = (float(msg.x), float(msg.y), float(msg.z))
            if all(map(math.isfinite, pos)):
                self.positions[did] = pos

    def spin_for(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_until(self, predicate, timeout_s: float, desc: str) -> dict:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            for _ in range(15):
                rclpy.spin_once(self, timeout_sec=0.0)
            if self.mission_status is not None and predicate(self.mission_status):
                return self.mission_status
        raise TimeoutError(f"Timed out waiting for {desc}; last status={self.mission_status}")


def _wait_ui_state(ui_url: str, predicate, timeout_s: float, desc: str, node: F2VirtualHitsDriver) -> dict:
    deadline = time.monotonic() + timeout_s
    last: dict = {}
    while time.monotonic() < deadline:
        node.spin_for(0.2)
        code, st = _http_json(f"{ui_url}/api/state")
        if code == 200:
            last = st
            if predicate(st):
                return st
    raise TimeoutError(f"Timed out waiting for UI state ({desc}); last={last.get('mission', {}).get('virtual_hits')}")


def run_setup(node: F2VirtualHitsDriver, ui_url: str, phase1_path: Path) -> None:
    node.wait_until(
        lambda s: isinstance(s.get("world_geo_origin"), dict)
        and isinstance(s.get("virtual_hits"), dict)
        and len(node.positions) == node.n_drones
        and all(node.healthy.get(d, False) for d in range(1, node.n_drones + 1)),
        timeout_s=30.0,
        desc="ready fleet & virtual_hits payload",
    )
    st0 = _wait_ui_state(ui_url, lambda st: isinstance((st.get("mission") or {}).get("virtual_hits"), dict), 15.0, "ui virtual_hits", node)
    vh0 = st0["mission"]["virtual_hits"]
    assert abs(float(vh0["drone_radius_m"]) - 0.35) < 1e-6, f"Unexpected default radius: {vh0}"
    assert abs(float(vh0["collision_distance_m"]) - 0.70) < 1e-6, f"Unexpected default coll dist: {vh0}"
    assert "nothing physical happens in Gazebo" in str(vh0.get("virtual_only_note", ""))

    # Clear any prior hits just in case, then trigger Demo Hit on Drone 2
    _http_json(f"{ui_url}/api/clear_hits", {})
    c_demo, r_demo = _http_json(
        f"{ui_url}/api/demo_hit",
        {"drone_id": 2, "target_type": "building", "target_label": "Demo Building"},
    )
    assert c_demo == 200 and r_demo.get("ok"), f"POST /api/demo_hit failed: {c_demo} {r_demo}"

    st_demo = _wait_ui_state(
        ui_url,
        lambda st: bool((st.get("drones") or {}).get("2", {}).get("crashed")),
        timeout_s=10.0,
        desc="Drone 2 crashed in /api/state",
        node=node,
    )
    d2_info = st_demo["drones"]["2"]["crashed_info"]
    assert "D2 HIT building" in str(d2_info.get("message", "")), f"Unexpected demo message: {d2_info}"

    out = {
        "collector_start_wall_s": time.time(),
        "initial_virtual_hits": vh0,
        "demo_hit_response": r_demo,
        "demo_d2_crashed_info": d2_info,
        "note": "Virtual hit only — nothing physical happens in Gazebo.",
    }
    phase1_path.write_text(json.dumps(out, indent=2), encoding="utf-8")
    print("[f2] Setup phase passed: Demo Hit active on D2:", d2_info, flush=True)


def run_complete(
    node: F2VirtualHitsDriver,
    ui_url: str,
    phase1_path: Path,
    output_path: Path,
    min_window_s: float,
) -> None:
    phase1 = json.loads(phase1_path.read_text(encoding="utf-8"))
    collector_start_wall = float(phase1["collector_start_wall_s"])

    st_ready = node.wait_until(
        lambda s: isinstance(s.get("world_geo_origin"), dict)
        and len(node.positions) == node.n_drones
        and all(node.healthy.get(d, False) for d in range(1, node.n_drones + 1)),
        timeout_s=20.0,
        desc="ready fleet in complete phase",
    )
    o = st_ready["world_geo_origin"]
    ref = WorldGeoReference(o["lat0_deg"], o["lon0_deg"], o["alt0_m"])

    # 1. Reset hits cleanly (whether user/browser already pressed Demo Hit again or not)
    c_clr, r_clr = _http_json(f"{ui_url}/api/clear_hits", {})
    assert c_clr == 200 and r_clr.get("ok"), f"clear_hits failed: {c_clr} {r_clr}"
    st_cleared = _wait_ui_state(
        ui_url,
        lambda st: len(((st.get("mission") or {}).get("virtual_hits") or {}).get("crashed_drones") or {}) == 0,
        timeout_s=10.0,
        desc="crashed_drones empty after clear_hits",
        node=node,
    )

    # 2. Verify live parameter setting updates for hit_drone_radius_m and hit_collision_distance_m
    c_p1, r_p1 = _http_json(
        f"{ui_url}/api/params",
        {"hit_drone_radius_m": 0.45, "hit_collision_distance_m": 0.85},
    )
    assert c_p1 == 200 and r_p1.get("ok"), f"Setting hit params failed: {c_p1} {r_p1}"
    st_p1 = _wait_ui_state(
        ui_url,
        lambda st: abs(float(((st.get("mission") or {}).get("virtual_hits") or {}).get("drone_radius_m", 0.0)) - 0.45) < 1e-6
        and abs(float(((st.get("mission") or {}).get("virtual_hits") or {}).get("collision_distance_m", 0.0)) - 0.85) < 1e-6,
        timeout_s=10.0,
        desc="updated hit settings reflected in UI state",
        node=node,
    )
    c_p2, r_p2 = _http_json(
        f"{ui_url}/api/params",
        {"hit_drone_radius_m": 0.35, "hit_collision_distance_m": 0.70},
    )
    assert c_p2 == 200 and r_p2.get("ok"), f"Restoring default hit params failed: {c_p2} {r_p2}"
    _wait_ui_state(
        ui_url,
        lambda st: abs(float(((st.get("mission") or {}).get("virtual_hits") or {}).get("drone_radius_m", 0.0)) - 0.35) < 1e-6,
        timeout_s=10.0,
        desc="restored default hit_drone_radius_m=0.35",
        node=node,
    )

    # 3. Add a virtual no-fly rectangle well outside initial grid clearance (+2.0 + 2.7 = 4.7m -> place at x=[5.5, 7.5])
    poly_enu = [(5.5, -2.0), (7.5, -2.0), (7.5, 2.0), (5.5, 2.0)]
    poly_ll = []
    for ex, ey in poly_enu:
        la, lo, _ = ref.world_enu_to_latlon(ex, ey, 0.0)
        poly_ll.append({"lat": la, "lon": lo})
    c_nf, r_nf = _http_json(
        f"{ui_url}/api/nofly",
        {"zones": [{"id": "nfz-real", "label": "Virtual Wall", "waypoints": poly_ll}]},
    )
    assert c_nf == 200 and r_nf.get("ok"), f"POST /api/nofly failed: {c_nf} {r_nf}"
    node.wait_until(
        lambda s: len(s.get("nofly_zones") or []) == 1,
        timeout_s=10.0,
        desc="1 virtual no-fly polygon active",
    )

    # 4. Select Lead Drone 1 and teleop East (+X) so a front drone touches Virtual Wall (< 0.35m) at safe inter-drone spacing
    c_lead, r_lead = _http_json(f"{ui_url}/api/lead", {"id": 1})
    assert c_lead == 200 and r_lead.get("ok"), f"POST /api/lead failed: {c_lead} {r_lead}"
    node.wait_until(
        lambda s: s.get("lead_drone_id") == 1 and s.get("state") == "LEAD_HOLD",
        timeout_s=10.0,
        desc="lead drone 1 in LEAD_HOLD",
    )

    real_hit_event: dict | None = None
    tele_deadline = time.monotonic() + 22.0
    while time.monotonic() < tele_deadline:
        c_tel, r_tel = _http_json(f"{ui_url}/api/teleop", {"vx": 0.90, "vy": 0.0})
        assert c_tel == 200 and r_tel.get("ok"), f"teleop failed: {c_tel} {r_tel}"
        node.spin_for(0.15)
        vh = (node.mission_status or {}).get("virtual_hits") or {}
        real_hits = [h for h in (vh.get("recent_hits") or []) if not h.get("demo")]
        if real_hits:
            real_hit_event = real_hits[0]
            break
    if real_hit_event is None:
        raise TimeoutError(f"Real threshold hit did not trigger against Virtual Wall; status={node.mission_status}")

    # Stop teleop (deadman engages) and verify all 5 drones stay airborne and healthy in Gazebo after the virtual hit
    node.spin_for(5.0)
    post_hit_health = {str(d): bool(node.healthy.get(d, False)) for d in range(1, node.n_drones + 1)}
    assert all(post_hit_health.values()), f"Drones became unhealthy after virtual hit: {post_hit_health}"

    # Ensure metric collector runs at least min_window_s total wall time
    elapsed = time.time() - collector_start_wall
    if elapsed < min_window_s:
        node.spin_for(min_window_s - elapsed)

    # Clear Lead + Clear no-fly zone so fleet ends clean before landing
    _http_json(f"{ui_url}/api/params", {"lead_drone_id": 0})
    _http_json(f"{ui_url}/api/nofly", {"zones": []})
    node.spin_for(1.0)

    cum = (node.safety_status or {}).get("cumulative") or {}
    by_kind = cum.get("by_kind") or {}
    events = {
        "phase1_setup": phase1,
        "reset_crashed_count": len(((st_cleared.get("mission") or {}).get("virtual_hits") or {}).get("crashed_drones") or {}),
        "settings_roundtrip": {
            "updated": {
                "drone_radius_m": st_p1["mission"]["virtual_hits"]["drone_radius_m"],
                "collision_distance_m": st_p1["mission"]["virtual_hits"]["collision_distance_m"],
            },
            "restored": {"drone_radius_m": 0.35, "collision_distance_m": 0.70},
        },
        "real_threshold_hit": real_hit_event,
        "post_hit_airborne_health": post_hit_health,
        "min_sep_violations": int(by_kind.get("MIN_SEPARATION") or 0),
        "total_safety_violations": int(cum.get("total_violations") or 0),
        "total_window_wall_s": round(time.time() - collector_start_wall, 3),
    }
    output_path.write_text(json.dumps(events, indent=2), encoding="utf-8")
    print("[f2] Complete phase passed:", json.dumps(events, indent=2), flush=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--n-drones", type=int, default=5)
    parser.add_argument("--ui-url", default="http://127.0.0.1:8080")
    parser.add_argument("--phase", choices=("setup", "complete"), required=True)
    parser.add_argument("--phase1-json", default="/evidence/f2_phase1_setup.json")
    parser.add_argument("--output", default="/evidence/f2_virtual_hits_events.json")
    parser.add_argument("--min-window-s", type=float, default=65.0)
    args = parser.parse_args()

    rclpy.init()
    node = F2VirtualHitsDriver(args.n_drones)
    try:
        if args.phase == "setup":
            run_setup(node, args.ui_url, Path(args.phase1_json))
        else:
            run_complete(node, args.ui_url, Path(args.phase1_json), Path(args.output), float(args.min_window_s))
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
