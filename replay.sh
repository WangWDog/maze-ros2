#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
export GZ_PARTITION="tb4_replay_$$"
export ROS_DOMAIN_ID="$((45 + $$ % 90))"
source ./environment.sh
results="${1:?usage: bash replay.sh RESULTS.csv [ROUTE.yaml]}"
route="${2:-route.yaml}"
log="${results%.csv}.launch.log"
if [[ -e "$results" || -e "$log" ]]; then
    echo "Choose a new results filename: $results" >&2
    exit 2
fi
setsid bash simulate.sh navigation "${WAREHOUSE_MAP:-maps/survey-latest.yaml}" > "$log" 2>&1 &
simulation=$!
cleanup() {
    if [[ -n "${relay:-}" ]]; then kill -INT "$relay" 2>/dev/null || true; fi
    kill -INT -- "-$simulation" 2>/dev/null || true
    for _ in {1..20}; do
        kill -0 -- "-$simulation" 2>/dev/null || break
        sleep 0.25
    done
    kill -TERM -- "-$simulation" 2>/dev/null || true
    for _ in {1..12}; do
        kill -0 -- "-$simulation" 2>/dev/null || return 0
        sleep 0.25
    done
    kill -KILL -- "-$simulation" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
/bin/bash relocate_dock.sh
python3 prepare_mission.py "${WAREHOUSE_SPAWN:-maps/survey-latest-origin.yaml}"
motion=$(ps -s "$simulation" -o pid=,args= | awk '$2 == "/opt/ros/jazzy/lib/irobot_create_nodes/motion_control" {print $1}')
if [[ ! "$motion" =~ ^[0-9]+$ ]]; then
    echo "Could not identify the simulated Create 3 motion process." >&2
    exit 1
fi
kill -TERM "$motion"
python3 sim_drive_relay.py > "${results%.csv}.drive.log" 2>&1 &
relay=$!
if [[ "${TB4_WORLD:-}" == maze && "${MAZE_INTERACTIVE:-0}" == 1 ]]; then
    echo "Maze ready. Use Nav2 Goal in RViz. Ctrl+C to stop."
    wait -n "$simulation" "$relay"
elif [[ -n "${WAREHOUSE_INSPECTION_DIR:-}" ]]; then
    python3 inspection.py "$route" "$results" "$WAREHOUSE_INSPECTION_DIR" --fault-stop "${WAREHOUSE_FAULT_STOP:-}"
else
    python3 patrol.py "$route" "$results" --expected-goals "${WAREHOUSE_EXPECTED_GOALS:-4}"
fi
