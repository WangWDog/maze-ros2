#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
export GZ_PARTITION="maze_lab_nav_$$" ROS_DOMAIN_ID="${LAB_DOMAIN:-79}" TB4_WORLD=maze
source environment.sh
export AMENT_PREFIX_PATH="$PWD/maze_lab/docking/prefix:$PWD/maze_lab/overlay:$AMENT_PREFIX_PATH"
export WAREHOUSE_GZ_REAL="$(command -v gz)"
export PATH="$PWD/tools:$PATH"
out=maze_lab/$1
map=$(realpath -e "$2")
mkdir "$out"
if [[ "${PILOT:-0}" == 1 ]]; then
    echo '[["P1",1.6,0.0,0.0]]' > "$out/goals.json"
    echo '["P1"]' > "$out/docks.json"
else
    cp maze_lab/patrol/stations.json "$out/goals.json"
    echo '["P1","P2","P3","P4","P5","P6"]' > "$out/docks.json"
fi
echo "$map" > "$out/map.txt"
sha256sum "$map" "${map%.yaml}.pgm" maze_lab/patrol/{amcl.yaml,stations.json} maze_lab/docking/{nav.yaml,mission.py,control.py} "$out"/{goals,docks}.json > "$out/inputs.sha256"
setsid ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py world:=maze x:=0.0 y:=0.0 rviz:=false slam:=false localization:=true nav2:=true "map:=$map" "params_file:=$PWD/maze_lab/docking/nav.yaml" "params:=$PWD/maze_lab/patrol/amcl.yaml" > "$out/gz.log" 2>&1 &
simulation=$!
cleanup(){
    timeout 4 "$WAREHOUSE_GZ_REAL" service -s /server_control --reqtype gz.msgs.ServerControl --reptype gz.msgs.Boolean --timeout 1500 --req "stop: true" > "$out/stop.log" 2>&1 || true
    sleep 2
    kill -INT -- "-$simulation" 2>/dev/null || true
    for i in {1..30}; do
        kill -0 -- "-$simulation" 2>/dev/null || return 0
        sleep .3
    done
    kill -TERM -- "-$simulation" 2>/dev/null || true
}
trap cleanup EXIT
bash maze_lab/docking/verify_world.sh "$out"
sleep 9
motion=$(ps -s "$simulation" -o pid=,args= | awk '$2 == "/opt/ros/jazzy/lib/irobot_create_nodes/motion_control" {print $1}')
[[ "$motion" =~ ^[0-9]+$ ]]
kill -TERM "$motion"
timeout -k 5 -s INT 1550 python3 -u maze_lab/docking/mission.py "$out" "$3" "$4" --ros-args -p use_sim_time:=true > "$out/run.log" 2>&1
cat "$out/result.json"
