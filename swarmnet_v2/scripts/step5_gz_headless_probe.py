#!/usr/bin/env python3
"""Diagnostic Step 5 probe: verify whether Gazebo headless camera rendering works inside px4_sitl."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys
import time

SCRIPTS_DIR = Path(__file__).resolve().parent
V2_ROOT = SCRIPTS_DIR.parent
REPO_ROOT = V2_ROOT.parent
EVIDENCE_DIR = V2_ROOT / "logs" / "evidence"
sys.path.insert(0, str(SCRIPTS_DIR))

from step7_scale_run import _docker_cmd  # noqa: E402
from v2_web_ui import load_env_lock  # noqa: E402

IN_CONTAINER_PROBE = r"""
import json, subprocess, sys, time
import numpy as np
import gz.transport13 as gt
from gz.msgs10 import image_pb2

topics_out = subprocess.check_output(["gz", "topic", "-l"], text=True).splitlines()
cam_topics = [t for t in topics_out if ("image" in t or "imager" in t or "camera" in t) and "camera_info" not in t]
print("FOUND_TOPICS:", cam_topics, flush=True)
if not cam_topics:
    print(json.dumps({"ok": False, "reason": "no_camera_topic", "all_topics": topics_out[:40]}))
    sys.exit(0)

topic = cam_topics[0]
frames = []
node = gt.Node()

def _cb(msg):
    if len(frames) >= 15:
        return
    arr = np.frombuffer(msg.data, dtype=np.uint8)
    stats = {
        "w": int(msg.width),
        "h": int(msg.height),
        "step": int(msg.step),
        "fmt": int(msg.pixel_format_type),
        "bytes": len(msg.data),
        "min": int(arr.min()) if arr.size else -1,
        "max": int(arr.max()) if arr.size else -1,
        "mean": float(arr.mean()) if arr.size else -1.0,
        "std": float(arr.std()) if arr.size else -1.0,
    }
    frames.append(stats)

ok_sub = node.subscribe(image_pb2.Image, topic, _cb)
t0 = time.monotonic()
while len(frames) < 10 and (time.monotonic() - t0) < 10.0:
    time.sleep(0.1)
dt = time.monotonic() - t0
print("PROBE_RESULT_JSON:" + json.dumps({
    "ok": ok_sub and len(frames) > 0 and any(f["max"] > 0 for f in frames),
    "subscribed": ok_sub,
    "topic": topic,
    "frame_count": len(frames),
    "elapsed_s": dt,
    "first_frame": frames[0] if frames else None,
    "last_frame": frames[-1] if frames else None,
}), flush=True)
"""


def _probe_variant(label: str, env_prefix: str, gz_headless_flag: bool) -> dict:
    subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=True)
    # Test pure gz sim with empty/default world + spawned x500_mono_cam or PX4_SIM_MODEL=gz_x500_mono_cam
    cmd = (
        f"bash -lc 'source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh && "
        f"export PX4_GZ_WORLD=default HEADLESS=1 {env_prefix} && "
        f"{'export PX4_GZ_SIM_HEADLESS_RENDERING=1 && ' if gz_headless_flag else ''}"
        f"timeout 28 gz sim --verbose=3 -r -s "
        f"{'--headless-rendering ' if gz_headless_flag else ''}"
        f"/opt/PX4-Autopilot/Tools/simulation/gz/worlds/default.sdf > /tmp/step5_gz_{label}.log 2>&1 & "
        f"sleep 5 && "
        f"gz service -s /world/default/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 "
        f"--req \"sdf_filename: \\\"/opt/PX4-Autopilot/Tools/simulation/gz/models/x500_mono_cam/model.sdf\\\", "
        f"name: \\\"x500_mono_cam_1\\\", pose: {{position: {{x: 0, y: 0, z: 0.3}}}}\" && "
        f"sleep 3 && python3 - <<\"PYEOF\"\n{IN_CONTAINER_PROBE}\nPYEOF\n"
        f"echo \"--- GZ LOG TAIL ---\" && tail -n 35 /tmp/step5_gz_{label}.log'"
    )
    res = subprocess.run(_docker_cmd("px4_sitl", cmd), capture_output=True, text=True, timeout=45.0)
    parsed = None
    for line in res.stdout.splitlines():
        if line.startswith("PROBE_RESULT_JSON:"):
            parsed = json.loads(line.split("PROBE_RESULT_JSON:", 1)[1])
    return {
        "variant": label,
        "returncode": res.returncode,
        "probe": parsed,
        "stdout": res.stdout,
        "stderr": res.stderr,
    }


def main() -> int:
    os.environ.update(load_env_lock())
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    results = []
    try:
        # Variant 1: default SwarmNet gz sim -r -s (no --headless-rendering)
        v1 = _probe_variant("default_s", "", gz_headless_flag=False)
        results.append(v1)
        print(f"=== VARIANT 1 (default gz sim -r -s) ===\n{v1['stdout']}\n{v1['stderr']}", flush=True)

        # Variant 2: gz sim --headless-rendering -r -s (EGL headless) if needed or to compare
        v2 = _probe_variant("headless_egl", "EGL_PLATFORM=surfaceless", gz_headless_flag=True)
        results.append(v2)
        print(f"=== VARIANT 2 (--headless-rendering EGL) ===\n{v2['stdout']}\n{v2['stderr']}", flush=True)

        # Variant 3: LIBGL_ALWAYS_SOFTWARE=1 + --headless-rendering if needed
        v3 = _probe_variant("sw_egl", "LIBGL_ALWAYS_SOFTWARE=1", gz_headless_flag=True)
        results.append(v3)
        print(f"=== VARIANT 3 (--headless-rendering SW) ===\n{v3['stdout']}\n{v3['stderr']}", flush=True)

        out_json = EVIDENCE_DIR / "step5_gz_headless_probe.json"
        out_txt = EVIDENCE_DIR / "step5_gz_headless_probe.txt"
        out_json.write_text(json.dumps(results, indent=2), encoding="utf-8")
        lines = ["Step 5 Gazebo Headless Rendering Probe"]
        for r in results:
            lines.append(f"{r['variant']}: rc={r['returncode']} probe={r['probe']}")
        out_txt.write_text("\n".join(lines) + "\n", encoding="utf-8")
        print("\n".join(lines), flush=True)
        return 0
    finally:
        subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=False)


if __name__ == "__main__":
    raise SystemExit(main())
