#!/bin/bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
export TB4_WORLD=maze ROS_DOMAIN_ID=74 GZ_PARTITION=tb4_maze
source environment.sh
official=/opt/ros/jazzy/share/turtlebot4_navigation/maps/maze.yaml
case "$1" in
 mapping) exec bash simulate.sh mapping ;;
 navigation)
    export MAZE_INTERACTIVE=1 WAREHOUSE_MAP="${2:-$official}" WAREHOUSE_SPAWN="${3:-maps/official-spawn.yaml}"
    exec bash replay.sh "maze-interactive-$(date +%s).csv" ;;
 undock) exec ros2 action send_goal /undock irobot_create_msgs/action/Undock '{}' ;;
 drive) exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p speed:=0.2 -p turn:=0.5 -p use_sim_time:=true ;;
 save) exec ros2 run nav2_map_server map_saver_cli -f "${2:-maps/maze-local}" --ros-args -p use_sim_time:=true -p save_map_timeout:=15.0 ;;
 check) export WAREHOUSE_MAP="${2:-$official}" WAREHOUSE_SPAWN="${3:-maps/official-spawn.yaml}" WAREHOUSE_EXPECTED_GOALS=1
 exec bash replay.sh "maze-$(date +%s).csv" route-official-check.yaml ;;
 *) echo "Usage: bash maze.sh mapping|undock|drive|save [prefix]|navigation [map.yaml] [spawn.yaml]|check"; exit 2 ;;
esac
