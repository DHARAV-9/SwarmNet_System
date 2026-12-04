#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."

echo "=== clean_sim: ensuring compose services are up ==="
docker compose up -d --no-build --wait

echo "=== clean_sim: stopping running sim and ROS2 processes ==="
docker compose exec -T px4_sitl bash -lc '
  pkill -KILL -f "[b]in/px4" || true
  pkill -KILL -f "[g]z sim" || true
  pkill -KILL -f "[d]efault.sdf" || true
  pkill -KILL -f "[r]uby" || true
  pkill -KILL -f "[c]apture_evidence.py" || true
  pkill -KILL -f "[d]rone_spawn.py" || true
  rm -rf /var/log/swarmnet/px4/instance_* /var/log/swarmnet/px4/fleet_runs
  rm -rf /tmp/px4* /tmp/gz* /tmp/.gz* /tmp/sdformat* /tmp/*gz* /evidence/.step4_kill_*
'

docker compose exec -T ros2_nodes bash -lc '
  pkill -KILL -f "[M]icroXRCEAgent" || true
  pkill -KILL -f "[m]avros_node" || true
  pkill -KILL -f "[f]ollower_node" || true
  pkill -KILL -f "[m]aster_node" || true
  pkill -KILL -f "[m]etric_collector" || true
  pkill -KILL -f "[r]os2 " || true
  pkill -KILL -f "[r]os2-daemon" || true
  pkill -KILL -f "[c]apture_evidence.py" || true
  rm -rf /tmp/launch_params_* /tmp/diag_* /tmp/m.log /tmp/*ros* /tmp/*mavros* /root/.ros/log/* /evidence/.step4_kill_*
'

echo "=== clean_sim: restarting containers ==="
docker compose restart px4_sitl ros2_nodes
docker compose up -d --no-build --wait

echo "=== clean_sim: verifying clean process tables and /tmp ==="
docker compose exec -T px4_sitl bash -lc '
  echo "--- px4_sitl ps ---"
  ps -eo pid,ppid,comm
  echo "--- px4_sitl /tmp ---"
  ls -la /tmp
  leftovers=$(ps -eo comm= | grep -E "^(px4|gz|ruby|python3)$" || true)
  if [ -n "$leftovers" ]; then
    echo "ERROR: leftover process in px4_sitl: $leftovers" >&2
    exit 1
  fi
'

docker compose exec -T ros2_nodes bash -lc '
  echo "--- ros2_nodes ps ---"
  ps -eo pid,ppid,comm
  echo "--- ros2_nodes /tmp ---"
  ls -la /tmp
  leftovers=$(ps -eo comm= | grep -E "^(MicroXRCEAgent|mavros_node|follower_node|master_node|ros2|python3)$" || true)
  if [ -n "$leftovers" ]; then
    echo "ERROR: leftover process in ros2_nodes: $leftovers" >&2
    exit 1
  fi
'

echo "=== clean_sim: OK ==="
