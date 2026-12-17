#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
export GZ_PARTITION="maze_lab_$$" ROS_DOMAIN_ID=78 TB4_WORLD=maze WAREHOUSE_HEADLESS=1
source environment.sh
export AMENT_PREFIX_PATH="$PWD/maze_lab/overlay:$AMENT_PREFIX_PATH"
out=maze_lab/$1
mkdir "$out"
echo $$ > "$out/pid"
setsid bash simulate.sh mapping > "$out/gz.log" 2>&1 &
simulation=$!
cleanup(){
    kill -INT -- "-$simulation" 2>/dev/null || true
    sleep 8
    kill -TERM -- "-$simulation" 2>/dev/null || true
}
trap cleanup EXIT
bash relocate_dock.sh
sleep 10
motion=$(ps -s "$simulation" -o pid=,args= | awk '$2 == "/opt/ros/jazzy/lib/irobot_create_nodes/motion_control" {print $1}')
[[ "$motion" =~ ^[0-9]+$ ]]
kill -TERM "$motion"
if [[ -n "${2:-}" ]]; then
    export SUPPLEMENT=1
    graph=$(realpath -e "maze_lab/$2.posegraph")
    timeout 30 ros2 service call /slam_toolbox/deserialize_map slam_toolbox/srv/DeserializePoseGraph "{filename: '${graph%.posegraph}', match_type: 1}" > "$out/restore.log"
    sleep 3
fi
python3 -u maze_lab/survey.py "$out" --ros-args -p use_sim_time:=true > "$out/progress" 2>&1 || status=$?
sleep 4
bash maze_lab/graph.sh "$1" final
ros2 run nav2_map_server map_saver_cli -f "$out/maze" --ros-args -p use_sim_time:=true -p save_map_timeout:=15.0
exit ${status:-0}
