#!/usr/bin/env bash
# Headless GPIR demo: CARLA 0.9.15 server (-nullrhi: no rendering, the demo has no camera sensors;
# --cpus=3) + the GPIR/ROS Noetic image (--cpus=3) on a private docker network. For each MODE a fresh
# CARLA server is started, Town03 is loaded (its road network is checked against the repository's
# hdmap/maps/opendrive/Town03.xodr used by the planner), the ego drives in
# GPIR random-drive mode among autopilot traffic and a static obstacle is added to its lane every
# 10 s (the paper's Table I protocol, shortened). Prints per-step planning times (ms) and
# "[demo] RESULT: PASS|FAIL".
# Usage: docker/run_demo.sh            env: MODES="incremental nonincremental" DEMO_SECONDS=240
#        NUM_VEHICLES=25 OUT_DIR=$PWD/gpir_out
#        CARLA_ARGS="-RenderOffScreen -quality-level=Low" CARLA_DOCKER_ARGS="--gpus all" to render on a GPU
#        (with CARLA 0.9.15 at Low quality, load_world() then segfaulted the server in our tests).
set -u
IMG=${IMG:-osrr/jchengai__gpir:demo}
CARLA_IMG=${CARLA_IMG:-carlasim/carla:0.9.15}
CARLA_ARGS=${CARLA_ARGS:-"-nullrhi"}
CARLA_DOCKER_ARGS=${CARLA_DOCKER_ARGS:-""}
MODES=${MODES:-"incremental nonincremental"}
OUT_DIR=${OUT_DIR:-$PWD/gpir_out}
NET=osrr_gpir_net; SRV=osrr_gpir_carla; CLI=osrr_gpir
mkdir -p "$OUT_DIR"
stop_all() { docker stop "$CLI" >/dev/null 2>&1; docker stop "$SRV" >/dev/null 2>&1; sleep 2; }
trap 'stop_all; docker network rm $NET >/dev/null 2>&1' EXIT
stop_all; docker network create "$NET" >/dev/null 2>&1

start_server() {
  echo "[run_demo] starting CARLA server ($CARLA_IMG $CARLA_ARGS)"
  docker run -d --rm --name "$SRV" --network "$NET" --cpus=3 $CARLA_DOCKER_ARGS \
    -e NVIDIA_DRIVER_CAPABILITIES=all "$CARLA_IMG" \
    bash -c "./CarlaUE4.sh $CARLA_ARGS -nosound -carla-rpc-port=2000" >/dev/null
  for i in $(seq 1 60); do
    docker inspect "$SRV" >/dev/null 2>&1 || { echo "[run_demo] CARLA container exited"; return 1; }
    if docker run --rm --network "$NET" --cpus=1 "$IMG" \
         python3 -c "import carla; c=carla.Client('$SRV',2000); c.set_timeout(5); c.get_server_version()" >/dev/null 2>&1; then
      echo "[run_demo] CARLA ready after ~$((i*5))s"; return 0; fi
    sleep 5
  done
  echo "[run_demo] CARLA did not come up"; return 1
}
rc_all=0; summary=""
for m in $MODES; do
  start_server || { stop_all; start_server; } || { rc_all=1; summary="$summary $m=server_fail"; stop_all; continue; }
  docker run --rm --name "$CLI" --network "$NET" --cpus=3 -e ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-402} \
    -e CARLA_HOST=$SRV -e MODE=$m -e DEMO_SECONDS=${DEMO_SECONDS:-240} -e NUM_VEHICLES=${NUM_VEHICLES:-25} \
    -e SEED=${SEED:-1} -e OUT=/out -v "$OUT_DIR":/out "$IMG" /ws/src/gpir/docker/demo_inside.sh
  rc=$?; [ $rc -eq 0 ] && summary="$summary $m=ok" || { summary="$summary $m=FAIL"; rc_all=1; }
  stop_all
done
[ $rc_all -eq 0 ] && echo "[demo] RESULT: PASS ($summary )" || echo "[demo] RESULT: FAIL ($summary )"
exit $rc_all
