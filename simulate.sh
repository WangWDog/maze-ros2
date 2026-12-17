#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
source ./environment.sh
case "${1:-}" in
  baseline)
    options=(slam:=false localization:=true nav2:=true)
    ;;
  mapping)
    options=(slam:=true localization:=false nav2:=false)
    ;;
  navigation)
    map="$(realpath -e -- "${2:?usage: bash simulate.sh navigation MAP.yaml}")"
    options=(slam:=false localization:=true nav2:=true "map:=$map" "params_file:=$PWD/nav2-rpp.yaml")
    ;;
  *)
    echo "usage: bash simulate.sh baseline|mapping|navigation [MAP.yaml]" >&2
    exit 2
    ;;
esac
rviz=true
if [[ "${WAREHOUSE_HEADLESS:-0}" == 1 ]]; then
    export WAREHOUSE_GZ_REAL="$(command -v gz)"
    export PATH="$PWD/tools:$PATH"
    rviz=false
fi
exec ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py "world:=${TB4_WORLD:-warehouse}" "rviz:=$rviz" "${options[@]}"
