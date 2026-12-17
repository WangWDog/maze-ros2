#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
export ROS_DOMAIN_ID=86 GZ_PARTITION=maze_lab_offline
source ../environment.sh
base=$(realpath -e "$1.posegraph")
out="$2"
mkdir "$out"
sed -e "/^    mode: mapping/a\\    map_file_name: ${base%.posegraph}\n    map_start_at_dock: true" -e "s/^    resolution: .*/    resolution: ${3:-0.05}/" /opt/ros/jazzy/share/turtlebot4_navigation/config/slam.yaml > "$out/params.yaml"
setsid ros2 launch slam_toolbox online_sync_launch.py "slam_params_file:=$PWD/$out/params.yaml" use_sim_time:=false > "$out/restore.log" 2>&1 &
pid=$!
trap 'kill -INT -- "-$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
sleep 5
timeout 18 ros2 run nav2_map_server map_saver_cli -f "$out/reloaded" --ros-args -p save_map_timeout:=10.0 > "$out/save.log" 2>&1
PYTHONPATH=/usr/lib/python3/dist-packages python3 assess.py "$out/reloaded.yaml"
