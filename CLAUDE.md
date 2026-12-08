# CLAUDE.md

## What this is

GPIR (ICRA 2022, Cheng et al.): real-time trajectory planner for autonomous driving. A Gaussian-process
(GP) lateral path planner on a Frenet frame (factor graph solved with GTSAM/iSAM2), an s-t graph search
with local truncation + QP smoothing for the speed profile, and an incremental refinement loop that adds
lateral-acceleration factors to the GP factor graph until the trajectory is kinodynamically feasible.
Runs as ROS 1 (Noetic) nodes against the CARLA simulator through carla-simulator/ros-bridge.

## Layout (catkin packages; the repo must be cloned as `<ws>/src/gpir`)

- `common/` - geometry, Frenet, splines, OSQP wrapper (`thirdparty/osqp`, vendored), timers.
- `hdmap/` - OpenDRIVE HD map via `ad_map` (vendored with spdlog), routing; maps in `hdmap/maps/` (`TownXX.txt`
  ad_map config -> `opendrive/TownXX.xodr`).
- `gp_planner/` - the method: `gp/` (GP path, factors, iSAM2 incremental path planner), `st_plan/` (s-t graph),
  `initializer/`, `sdf/` (ESDF), `gp_planner.cc` (`PlanWithGPIR`: path -> speed -> refinement loop).
  `thirdparty/gtsam-4.1rc` (vendored, built separately, has a non-catkin package.xml).
- `planning_core/` - `planning` node (20 Hz timer, random-drive or goal mode, `/joy` interface to add virtual
  obstacles / lane changes), `carla_controller` (MPC/PID -> CarlaEgoVehicleControl), `carla_tf`, mock
  perception from `/carla/objects`, constant-velocity predictor, launch files, `keyboard.py` (pygame console).
- `ros-bridge/` - git submodule (carla ros-bridge, commit b836457 = tag 0.9.11), not checked out here.

## Build (upstream)

`pip install -r requirements.txt; bash setup.sh` (extracts 3D model, builds spdlog, gtsam, osqp into
`install/` dirs, apt deps), then `catkin_make -DCMAKE_BUILD_TYPE=RELEASE`. CMake uses `-march=native`.

## Run (upstream, GUI)

CARLA 0.9.11 server; `roslaunch planning_core carla_setup.launch` (bridge, ego spawn, pygame manual control);
`roslaunch planning_core planning.launch` (planner, controller, rviz); `roslaunch planning_core keyboard.launch`.
Random-drive mode starts after any `/move_base_simple/goal` (rviz 2D Nav Goal).

## Docker (replication)

- `Dockerfile`: `osrf/ros:noetic-desktop-full`, CARLA Python API 0.9.15 (PyPI wheel), ros-bridge at b836457
  with `CARLA_VERSION` bumped to 0.9.15 and unused packages CATKIN_IGNOREd, gtsam/osqp/spdlog built as in
  `setup.sh`, `docker/patches/gpir_timing.patch` applied inside the image (prints `[GPIR_TIMING]` per plan and
  `[GPIR_CYCLE]` per cycle; catches `gtsam::IndeterminantLinearSystemException` (upstream issue #6, aborts the
  node at sharp turns) as a failed plan and prints `[GPIR_EXCEPTION]`; `GPIR_NONINCREMENTAL=1` switches the refinement to the paper's non-incremental
  baseline `UpdateGPPathNonIncremental`, which upstream has as commented-out code).
- `docker/patch_bridge.py` (build time): paces the bridge's synchronous tick loop to real time (otherwise the
  server runs ~12x faster than real time and the 20 Hz planner cannot keep up).
- `docker/run_demo.sh` (host): starts `carlasim/carla:0.9.15` (`-nullrhi`, no rendering needed) and the GPIR
  container on a private network, once per mode (`incremental`, `nonincremental`), and prints
  `[demo] RESULT: PASS|FAIL`.
- `docker/demo_inside.sh`: roscore (port 11300+ROS_DOMAIN_ID), `prepare_world.py` (loads CARLA TownXX, checks its
  road network against the repo's `TownXX.xodr`, picks a spawn point; `MAP_SOURCE=xodr` generates the world from
  the xodr as upstream does, but the ego fell through that mesh in our tests), `launch/gpir_headless.launch` (bridge, ego, planner,
  controller; no rviz/pygame/camera), `traffic.py` (TM autopilot vehicles), `demo_driver.py` (starts random
  driving, adds an obstacle every 10 s, logs odometry/collisions), `summarize.py` (Table I-style stats).

```
docker build --progress=plain -t osrr/jchengai__gpir:demo .
docker pull carlasim/carla:0.9.15
docker/run_demo.sh                     # MODES, DEMO_SECONDS, NUM_VEHICLES, OUT_DIR env vars
```
