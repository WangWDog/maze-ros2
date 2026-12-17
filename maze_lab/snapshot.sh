set -eo pipefail
cd "$(dirname "$0")"
export GZ_PARTITION="maze_lab_$(cat "$1/pid")" ROS_DOMAIN_ID=78
source ../environment.sh
ros2 run nav2_map_server map_saver_cli -f "$1/$2" --ros-args -p use_sim_time:=true -p save_map_timeout:=12.0 > "$1/$2.log" 2>&1
