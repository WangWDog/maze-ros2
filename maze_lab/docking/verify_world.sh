#!/bin/bash
# Run from the workspace root. Query actual simulator state before allowing motion.
set -euo pipefail
[[ "$TB4_WORLD" == maze && "$GZ_PARTITION" == maze_lab_nav_* ]]
gz_bin="${WAREHOUSE_GZ_REAL:-$(command -v gz)}"
pose(){
    timeout 4 "$gz_bin" topic -e -t /world/maze/pose/info -n 1 |
    awk '/name: "standard_dock"/ {found=1} found && /position \{/ {pos=1;next}
         pos && /x:/ {x=$2} pos && /y:/ {y=$2} pos && /}/ {print x+0,y+0;found=pos=0}'
}
for i in {1..30};do
    current=$(pose || true)
    if [[ "$current" == '19 2' ]]; then
        echo "Confirmed standard_dock at (19, 2) in $GZ_PARTITION"
        if [[ -n "${1:-}" ]]; then echo "$current" > "$1/dock_pose.txt"; fi
        exit 0
    fi
    if [[ -n "$current" ]];then
        timeout 4 "$gz_bin" service -s /world/maze/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 1500 --req 'name: "standard_dock", position: {x: 19.0, y: 2.0, z: 0.0}, orientation: {w: 1.0}' >/dev/null || true
    fi
    sleep .5
done
echo "Could not verify standard_dock at (19, 2)" >&2
exit 1
