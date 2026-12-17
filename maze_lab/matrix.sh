#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
root="${1:?output directory}"
map="$(realpath -e "${2:?path to saved yaml}")"
mkdir "$root"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
trial(){
    local label=$1 domain=$2 planner=$3 control=$4
    local name="${label}_${planner}_${control}"
    local code=0
    LAB_DOMAIN=$domain bash trial.sh "$root/$name" "$map" "$planner" "$control" > "$root/$name.console" 2>&1 || code=$?
    echo "$name,$code" >> "$root/status.csv"
}
echo trial,exit_code > "$root/status.csv"
for i in $(seq 1 "${3:-3}"); do
    if ((i%2)); then a=astar; b=navfn; else a=navfn; b=astar; fi
    trial "$i" 81 "$a" RPP & left=$!
    trial "$i" 82 "$b" DWB & right=$!
    wait "$left" "$right"
    trial "$i" 81 "$b" RPP & left=$!
    trial "$i" 82 "$a" DWB & right=$!
    wait "$left" "$right"
done
python3 metrics.py "$root"
