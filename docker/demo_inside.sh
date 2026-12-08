#!/usr/bin/env bash
# Runs inside osrr/jchengai__gpir:demo, next to a running CARLA 0.9.15 server ($CARLA_HOST:$CARLA_PORT).
# One planner mode per invocation: MODE=incremental (paper's method) | nonincremental (baseline).
# Output files in $OUT (default /tmp/gpir_out).
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
set -u
export CARLA_HOST=${CARLA_HOST:-localhost} CARLA_PORT=${CARLA_PORT:-2000}
export TOWN=${TOWN:-Town03} DEMO_SECONDS=${DEMO_SECONDS:-240} SEED=${SEED:-1}
MODE=${MODE:-incremental}
OUT=${OUT:-/tmp/gpir_out}; mkdir -p "$OUT"
DOMAIN=${ROS_DOMAIN_ID:-402}
export ROS_MASTER_URI=http://localhost:$((11300 + DOMAIN))
D=/ws/src/gpir/docker
[ "$MODE" = nonincremental ] && export GPIR_NONINCREMENTAL=1 || export GPIR_NONINCREMENTAL=0

pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null; done; sleep 3;
            for p in "${pids[@]}"; do kill -9 "$p" 2>/dev/null; done; }
trap cleanup EXIT

roscore -p $((11300 + DOMAIN)) > "$OUT/roscore.log" 2>&1 & pids+=($!)
sleep 3
echo "[demo] ($MODE) preparing CARLA world $TOWN (MAP_SOURCE=${MAP_SOURCE:-carla})"
eval "$(python3 $D/prepare_world.py /ws/src/gpir/hdmap/maps | tee "$OUT/prepare_$MODE.txt" | grep -E "^(MAP_NAME|SPAWN|CANDIDATES|XODR_MATCH)=" | sed "s/^XODR_MATCH=\(.*\)/XODR_MATCH=\"\1\"/")"
echo "[demo] ($MODE) map=$MAP_NAME spawn=$SPAWN (candidates $CANDIDATES), repo xodr vs simulator: $XODR_MATCH"
roslaunch $D/launch/gpir_headless.launch host:=$CARLA_HOST port:=$CARLA_PORT carla_town:="$MAP_NAME" \
   town:=$TOWN spawn_point:="$SPAWN" > "$OUT/launch_$MODE.log" 2>&1 & pids+=($!)
python3 $D/traffic.py > "$OUT/traffic_$MODE.log" 2>&1 & pids+=($!)
python3 $D/demo_driver.py "$OUT/driver_$MODE.json" 2>&1 | tee "$OUT/driver_$MODE.log"
grep -h "\[traffic\]" "$OUT/traffic_$MODE.log"
python3 $D/summarize.py "$OUT/launch_$MODE.log" "$OUT/driver_$MODE.json" "$MODE"
