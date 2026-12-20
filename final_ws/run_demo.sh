#!/usr/bin/env bash
set -eo pipefail
BASE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
source "$BASE/install/setup.bash"
export GZ_PARTITION="formation_final_${USER:-student}_$$"
BIN="$BASE/install/formation_final/lib/formation_final/final_controller"
WORLD="$BASE/src/formation_final/worlds/formation_demo.sdf"
RESULTS="$BASE/results/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RESULTS"
PIDS=()
cleanup() {
    for pid in "${PIDS[@]}"; do
        kill -INT "$pid" 2>/dev/null || true
    done
    for pid in "${PIDS[@]}"; do
        wait "$pid" 2>/dev/null || true
    done
}
trap cleanup EXIT
trap 'exit 130' INT TERM
if [[ ! -x "$BIN" ]]; then echo "Build the package first."; exit 1; fi
echo "Launching Gazebo. Keep it running and unpaused."
gz sim -r -v 2 "$WORLD" >"$RESULTS/gazebo.log" 2>&1 &
GZ_PID=$!
PIDS+=("$GZ_PID")
ready=0
for i in $(seq 1 30); do
    if ! kill -0 "$GZ_PID" 2>/dev/null; then
        echo "Gazebo exited; see $RESULTS/gazebo.log"; exit 1
    fi
    if gz service -l 2>/dev/null | grep -Fxq '/world/formation_demo/set_pose'; then ready=1; break; fi
    sleep 1
done
if [[ "$ready" != 1 ]]; then echo "Gazebo service not ready; see $RESULTS/gazebo.log"; exit 1; fi
echo "Starting independent follower ROS 2 nodes."
for role in follower1 follower2; do
    "$BIN" --ros-args -r "__node:=formation_${role}" -p "role:=$role" \
        -p "log_path:=$RESULTS/$role.csv" >"$RESULTS/$role.log" 2>&1 &
    PIDS+=("$!")
done
F1="${PIDS[1]}"; F2="${PIDS[2]}"
sleep 1
echo "Starting leader. 6 s settle -> 20 s move -> 8 s hold."
echo "ROS nodes: formation_leader, formation_follower1, formation_follower2"
echo "Live evidence folder: $RESULTS"
# Timeout prevents hanging indefinitely if Gazebo is paused or feedback is lost.
timeout --signal=INT --kill-after=5s 65s "$BIN" --ros-args -r __node:=formation_leader \
    -p role:=leader -p "log_path:=$RESULTS/leader.csv" >"$RESULTS/leader.log" 2>&1 &
LEADER_PID=$!
PIDS+=("$LEADER_PID")
set +e
wait "$LEADER_PID"; LEADER_STATUS=$?
# Followers finish cleanly and flush the logs.
kill -INT "$F1" "$F2" 2>/dev/null
wait "$F1" 2>/dev/null; F1_STATUS=$?
wait "$F2" 2>/dev/null; F2_STATUS=$?
PIDS=("$GZ_PID")
if [[ "$LEADER_STATUS" != 0 || "$F1_STATUS" != 0 || "$F2_STATUS" != 0 ]]; then
    echo "At least one process exited with an error; inspect *.log."
fi
python3 "$BASE/analyze_results.py" "$RESULTS"
REPORT_STATUS=$?
set -e
echo "Review folder: $RESULTS"
if [[ "$REPORT_STATUS" != 0 ]]; then
    echo "The run did not satisfy every check. Inspect the report/logs; do not claim a pass."
fi
echo "Gazebo will remain open so you can take screenshots. Press Ctrl+C to close."
wait "$GZ_PID" || true
