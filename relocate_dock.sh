#!/usr/bin/env bash
set -e
cd -- "$(dirname -- "$0")"
source ./environment.sh
dock_x=9.0
if [[ "${TB4_WORLD:-warehouse}" == maze ]]; then dock_x=19.0; fi
for _ in {1..35}; do
    result="$(timeout 4 gz service -s "/world/${TB4_WORLD:-warehouse}/set_pose" \
        --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 1500 \
        --req 'name: "standard_dock", position: {x: '"$dock_x"', y: 2.0, z: 0.0}, orientation: {w: 1.0}' || true)"
    if grep -qx 'data: true' <<<"$result"; then
        echo 'Simulation dock moved outside the patrol area.'
        exit 0
    fi
    sleep 1
done
echo 'Could not move the simulation dock.' >&2
exit 1
