---
venue: ICRA
year: 2022
repo: jchengai__gpir
url: https://github.com/jchengai/gpir
commit: 1bed4d5
paper: Real-Time Trajectory Planning for Autonomous Driving with Gaussian Process and Incremental Refinement
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/demo_inside.sh, docker/prepare_world.py, docker/traffic.py, docker/demo_driver.py, docker/summarize.py, docker/patch_bridge.py, docker/patches/gpir_timing.patch, docker/launch/gpir_headless.launch, docker/config/spawn_objects_headless.json
base_image: osrf/ros:noetic-desktop-full (planner + ros-bridge) + carlasim/carla:0.9.15 (server)
gpu_required: "no"
data: "downloaded carlasim/carla:0.9.15 server image (21 GB, already present); maps bundled (hdmap/maps)"
demo: "CARLA 0.9.15 Town03 (-nullrhi) + ros-bridge 0.9.11 + GPIR random-drive among 25 autopilot cars, static obstacle added to the ego lane every 10 s, 240 s per mode (incremental vs non-incremental refinement); per-step planning times parsed into Table I layout"
run_command: "docker build --progress=plain -t osrr/jchengai__gpir:demo . && docker/run_demo.sh"
result: partial
result_detail: "Planner runs in real time (incremental: 1585 cycles, total avg 9.0 ms / max 60 ms, 99.9% under 50 ms; paper Table I avg 17.2 / max 57.7 ms), but closed-loop driving breaks down: gtsam IndeterminantLinearSystemException at sharp turns (upstream issue #6), ego hits static geometry and stays stuck (516 m / 129 m in 240 s); incremental-vs-non-incremental speedup (paper 2.57x) not reproduced"
fixes: "pip 20 cannot see manylinux_2_27 carla wheel -> pip 24; ros-bridge submodule cloned at b836457, CARLA_VERSION bumped to 0.9.15; gtsam package.xml -> CATKIN_IGNORE; OpenCV 4 include path symlink; /usr/bin/python symlink for bridge scripts; bridge sync loop paced to real time (ran ~12x faster); headless launch without rviz/pygame/camera; CARLA Low-quality RenderOffScreen segfaults on load_world -> -nullrhi; generated OpenDRIVE world let the ego fall through -> CARLA Town03 (369/369 roads match the repo xodr); gtsam exception caught as failed plan (in-image patch)"
image_size: 5.4 GB (+ 21.1 GB CARLA server)
build_minutes: 8
work_minutes: 105
date: "2026-12-08"
---

## Summary

GPIR (Gaussian-process path planning on a factor graph + s-t graph speed planning + incremental
iSAM2 refinement for lateral-acceleration feasibility) builds in a ROS Noetic image together with the
pinned carla ros-bridge (tag 0.9.11) and runs closed loop against a CARLA 0.9.15 server (the repo
targets CARLA 0.9.11; the locally present 0.9.15 server image and the 0.9.15 Python wheel were used).
The headless demo reproduces the paper's Table I protocol in shortened form (random driving in Town03
with dynamic agents, a static obstacle added to the ego lane every 10 s), once with the paper's
incremental refinement and once with the non-incremental baseline (present upstream as commented-out
code, enabled by an env switch in an in-image patch).

Per-cycle planning time is well within the real-time claim (>= 20 Hz; avg 9 ms total). However the
closed loop is not robust in this setup: the planner throws `gtsam::IndeterminantLinearSystemException`
inside `GenerateInitialGPPath` at sharp turns (the same crash as open upstream issue #6), after which the
ego leaves the road, hits static geometry and stays stuck for the rest of the run. Hence the refinement
statistics are dominated by "stuck" cycles and the paper's 2.5x incremental-vs-non-incremental speed-up
in the refinement step could not be verified. Result: partial.

## Repository

- catkin packages `common`, `hdmap` (ad_map OpenDRIVE + spdlog vendored), `gp_planner` (the method;
  gtsam-4.1rc vendored), `planning_core` (planning node, MPC controller, CARLA adapter, launch files,
  pygame keyboard console). `ros-bridge` is a git submodule (not checked out).
- No tests, no dataset; the paper's experiments are closed-loop CARLA runs. Table II (1000 random
  planning tasks vs DL-IAPS / TDR-OBCA) has no code in the repository.

## Steps

1. Read README/setup.sh/launch files and the paper (arXiv 2205.11853). Paper Table I (Town03, 20 min
   random navigation, dynamic agents, obstacle every 10 s, i7-8700K): GP path 2.36/6.09/22.78 ms,
   speed profile 1.10/3.77/6.99 ms, refinement incremental 2.03/6.41/29.96 vs non-incremental
   5.56/16.47/71.89 ms, total 6.06/17.22/57.73 vs 10.09/27.28/101.66 ms (min/avg/max).
2. No timing output upstream (the `TOC` printing is commented out) -> `docker/patches/gpir_timing.patch`,
   applied inside the image only: prints `[GPIR_TIMING]` (sdf, path, st, refine, iterations, total per
   reference line) and `[GPIR_CYCLE]` (whole `PlanOnce`), and `GPIR_NONINCREMENTAL=1` switches the loop to
   the upstream `UpdateGPPathNonIncremental` (Levenberg-Marquardt over the whole graph).
3. Dockerfile (`osrf/ros:noetic-desktop-full`). Fixes during build:
   - `carla==0.9.15` not found: focal's pip 20 does not know the `manylinux_2_27` tag -> upgrade pip to 24.0.
   - `Cannot uninstall 'empy'` (distutils) -> dropped the empy/numpy pins.
   - catkin would treat `gp_planner/thirdparty/gtsam-4.1rc/package.xml` as a package -> CATKIN_IGNORE (in image).
   - `grid_map_2d.h: fatal error: opencv2/core/core.hpp` (OpenCV 4 under `/usr/include/opencv4`, target has no
     OpenCV include dirs) -> symlink `/usr/include/opencv2`.
   - Build ~8 min with 3 jobs (gtsam ~3 min, catkin ~2 min); host load ~0.3-2.
4. First run: bridge died with `/usr/bin/env: 'python': No such file or directory` -> python symlink.
   Bridge version check bumped (`CARLA_VERSION` 0.9.15). Wrote a headless launch (no pygame manual
   control, no rviz, no RGB camera on the ego).
5. The off-screen server in synchronous mode ticked ~12x faster than real time (odometry 600 msg/s), so the
   20 Hz (sim-time) planner could not keep up -> `docker/patch_bridge.py` paces the bridge tick loop to
   wall-clock real time (verified: 60 s sim = 60 s wall).
6. Upstream-style OpenDRIVE world generation (`generate_opendrive_world(Town03.xodr)`): with 25 autopilot
   cars the ego fell through the generated mesh (speed growing ~9.8 m/s per s), and the TM traffic stalled.
   Loading the real Town03 instead: `-quality-level=Low -RenderOffScreen` segfaults the 0.9.15 server on
   `load_world` (as in an earlier replication) and the startup map argument is ignored; Epic quality was
   not used (GPU temperature constraint). `-nullrhi` (no rendering; no camera sensors are needed) loads
   Town03 fine. `prepare_world.py` checks the simulator road network against the repo's
   `hdmap/maps/opendrive/Town03.xodr`: 369/369 roads with equal length.
7. Without traffic (60 s): 1210 cycles at 20 Hz, 408 m driven, 0 failures, path 7.2 / total 9.6 ms avg.
8. With traffic the planning node aborted with `terminate called after throwing an instance of
   'gtsam::IndeterminantLinearSystemException' ... ISAM2::update() <- GPIncrementalPathPlanner::GenerateInitialGPPath`,
   always while turning (steer 0.2-0.4); it is upstream issue #6 (open, unanswered). With the planner dead,
   the controller keeps its last command and the car drives into buildings. First mitigation: `respawn`
   (12-64 aborts per run); final: catch the exception in `PlanOnce` as a failed plan (`[GPIR_EXCEPTION]`).
   The exception then tends to repeat once the ego has stopped in the turn, so the ego stays stuck.
9. Final runs (`docker/run_demo.sh`, 240 s per mode, 25 TM cars, seed 1; host load 2.7-3.9, other
   replications running; CARLA with -nullrhi, GPU idle ~26 W / 35 C).

## Result

```
[demo] (incremental) map=Carla/Maps/Town03 spawn=7.73,48.83,0.50,0,0,88.59 (candidates 608), repo xodr vs simulator: 369/369 roads (sim has 369)
[demo] mode=incremental cycles=1585 (refined 67, failed 419, gtsam exceptions 29) | ms min/avg/max: path 2.47/6.50/56.08 | speed 1.12/1.75/2.89 | refine 1.20/11.74/20.37 | total(main cand) 3.72/8.99/60.24 | PlanOnce 1.52/7.92/182.46 | <50ms 99.9%
[demo] mode=incremental drive: sim 240 s (wall 240 s), 516 m, mean 2.1 m/s, obstacles added 23, collisions 7
[demo] mode=nonincremental cycles=2537 (refined 2221, failed 12, gtsam exceptions 0) | ms min/avg/max: path 2.43/3.56/13.29 | speed 1.10/1.45/3.81 | refine 7.29/8.88/191.07 | total(main cand) 3.71/12.88/195.74 | PlanOnce 3.83/13.04/195.96 | <50ms 99.9%
[demo] mode=nonincremental drive: sim 240 s (wall 240 s), 129 m, mean 0.5 m/s, obstacles added 23, collisions 215
[demo] RESULT: PASS ( incremental=ok nonincremental=ok )
```

(`RESULT: PASS` only means the pipeline ran: >= 100 planning cycles and > 100 m driven per mode.)

Comparison with Table I (ms, min/avg/max; "path" here includes the ESDF build):

| step | paper incremental | ours incremental | paper non-incr. | ours non-incr. |
|---|---|---|---|---|
| GP path | 2.36/6.09/22.78 | 2.47/6.50/56.08 | - | 2.43/3.56/13.29 |
| speed profile | 1.10/3.77/6.99 | 1.12/1.75/2.89 | - | 1.10/1.45/3.81 |
| refinement | 2.03/6.41/29.96 | 1.20/11.74/20.37 (67 cycles) | 5.56/16.47/71.89 | 7.29/8.88/191.07 (2221 cycles, ego stuck) |
| total | 6.06/17.22/57.73 | 3.72/8.99/60.24 | 10.09/27.28/101.66 | 3.71/12.88/195.74 |

- Real-time claim (>= 20 Hz most of the time): reproduced; 99.9 % of cycles under 50 ms, per-step times
  of the same order as the paper.
- Incremental vs non-incremental refinement (paper: ~2.5x faster): not reproduced. The earlier run with
  respawn gave 17.1 vs 35.2 ms avg (2.06x), the final run 11.7 vs 8.9 ms; in both, most refinement cycles
  of at least one mode come from the ego stuck against a wall after leaving the road, so the numbers do
  not measure the same driving situations.
- Robustness: in the paper the AV drives 20 min; here it gets stuck after 40-100 s in every run with
  traffic (gtsam exception in sharp turns, issue #6).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/jchengai__gpir.git
cd jchengai__gpir
docker pull carlasim/carla:0.9.15                     # ~21 GB
docker build --progress=plain -t osrr/jchengai__gpir:demo .
docker/run_demo.sh                                     # both modes, 240 s each, logs in ./gpir_out
MODES=incremental DEMO_SECONDS=120 NUM_VEHICLES=0 docker/run_demo.sh   # without traffic
```

Per-cycle timing lines are in `gpir_out/launch_<mode>.log` (`[GPIR_TIMING]`, `[GPIR_CYCLE]`,
`[GPIR_EXCEPTION]`), summaries in `gpir_out/driver_<mode>_summary.json`.

## Limitations / notes

- CARLA 0.9.15 (server, Python API) instead of the 0.9.11 the repo targets, with the 0.9.11 ros-bridge and
  its version check bumped; vehicle physics and the traffic manager differ from the authors' setup, which
  may contribute to the poor tracking in sharp turns that triggers issue #6.
- CARLA runs with `-nullrhi` (no rendering). The planner is CPU-only, so no GPU is needed; GPU off-screen
  rendering at Low quality crashed on `load_world` and Epic quality was not tried (GPU temperature).
- Real Town03 instead of the upstream OpenDRIVE-generated world (same road network, verified); upstream
  generation is still available with `MAP_SOURCE=xodr` (the ego fell through the mesh in our test).
- The demo replaces the pygame keyboard console: one `/move_base_simple/goal` starts random driving and
  Joy button 5 adds one obstacle every 10 s, as `keyboard.py` does.
- Shortened runs (2 x 4 min instead of 20 min); traffic is TM autopilot ignoring traffic lights (the GPIR
  ego has no behaviour layer and ignores them too). One seed only.
- The non-incremental baseline is the upstream `UpdateGPPathNonIncremental` (commented-out in upstream
  `gp_planner.cc`); Table II baselines (DL-IAPS, TDR-OBCA) and its 1000 random tasks have no code here.
- `-march=native` in upstream CMake: the image is tuned to the build host CPU.
