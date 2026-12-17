#!/bin/bash
# Run from anywhere in the installed WSL project.
set -eo pipefail
cd "$(dirname "$0")"
stamp=$(date +%Y%m%d-%H%M%S)
map="$PWD/../maps/maze-slam.yaml"
case "${1:-help}" in
  doctor)
    python3 tests.py
    for s in *.sh; do bash -n "$s"; done
    test -s "$map"
    test -s "${map%.yaml}.pgm"
    test -s overlay/share/turtlebot4_description/urdf/sensors/rplidar.urdf.xacro
    echo "Maze lab ready" ;;
  init)
    bash overlay.sh
    python3 config.py
    python3 tests.py ;;
  mapping)
    name=survey-$stamp
    bash run.sh "$name"
    bash run.sh "$name-fill" "$name/final"
    PYTHONPATH=/usr/lib/python3/dist-packages python3 assess.py "$name-fill/maze.yaml"
    PYTHONPATH=/usr/lib/python3/dist-packages python3 plots.py "$name-fill/maze.yaml" "$name"
    echo "Saved $PWD/$name-fill/maze.yaml" ;;
  navigation)
    exec bash ../maze.sh navigation "${2:-$map}" ;;
  trial)
    [[ "$2" =~ ^(navfn|astar)$ && "$3" =~ ^(RPP|DWB)$ ]] || { echo 'trial navfn|astar RPP|DWB [map.yaml]'; exit 2; }
    exec bash trial.sh "single-$stamp" "$(realpath -e "${4:-$map}")" "$2" "$3" ;;
  compare)
    rounds=${2:-3}
    [[ "$rounds" =~ ^[1-9][0-9]*$ ]] || exit 2
    root=batch-$stamp
    bash matrix.sh "$root" "${3:-$map}" "$rounds"
    python3 validate.py "$root" "$rounds"
    echo "Results in $PWD/$root" ;;
  verify)
    python3 validate.py "${2:-comparison}" "${3:-3}" ;;
  *) echo "bash maze_lab/lab.sh doctor | init | mapping | navigation | trial astar RPP | compare 3 | verify" ;;
esac
