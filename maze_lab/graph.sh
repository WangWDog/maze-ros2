#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
export ROS_DOMAIN_ID=78 GZ_PARTITION="maze_lab_$(cat "$1/pid")"
source ../environment.sh
timeout 20 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$PWD/$1/$2'}"
