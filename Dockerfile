# GPIR (ICRA 2022) -- Real-Time Trajectory Planning with Gaussian Process and Incremental Refinement
#
# ROS 1 Noetic image with the catkin workspace (common, hdmap, gp_planner, planning_core) plus the
# carla-simulator/ros-bridge at the submodule commit (b836457 = tag 0.9.11), talking to a separate
# CARLA server container.
#
# Upstream targets CARLA 0.9.11 (Python 3.7 egg); this image uses the CARLA 0.9.15 Python API
# (PyPI wheel carla==0.9.15 for Python 3.8) and the carlasim/carla:0.9.15 server image, with the
# bridge's CARLA_VERSION check bumped to 0.9.15. Upstream sources are not modified in the repo:
# docker/patches/gpir_timing.patch is applied inside the image only (adds [GPIR_TIMING] log lines, catches gtsam exceptions (upstream issue #6) as failed plans, and
# a GPIR_NONINCREMENTAL=1 switch to run the paper's non-incremental refinement baseline).
#
# Build:
#   docker build --progress=plain -t osrr/jchengai__gpir:demo .
# Run the headless demo (needs an NVIDIA GPU for the CARLA server, ~21 GB server image):
#   docker pull carlasim/carla:0.9.15
#   docker/run_demo.sh                     # Town03, incremental + non-incremental, 240 s each
#   DEMO_SECONDS=120 MODES=incremental docker/run_demo.sh
# Prints "[demo] RESULT: PASS|FAIL".
#
# Note: upstream CMake uses -march=native (gtsam), so the image is tuned for the build host CPU.
FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      git cmake build-essential python3-pip python3-catkin-tools \
      libgoogle-glog-dev libpugixml-dev libomp-dev libboost-all-dev libtbb-dev \
      ros-noetic-ackermann-msgs ros-noetic-derived-object-msgs \
      ros-noetic-jsk-recognition-msgs ros-noetic-jsk-rviz-plugins \
      ros-noetic-pcl-ros ros-noetic-tf2-geometry-msgs \
    && rm -rf /var/lib/apt/lists/*

RUN python3 -m pip install --no-cache-dir "pip==24.0" \
    && python3 -m pip install --no-cache-dir carla==0.9.15 transforms3d==0.4.1 simple-pid==1.0.1 \
      networkx==2.8.8 pexpect

ENV WS=/ws
WORKDIR /ws/src
# ros-bridge submodule (not checked out in the repo) at the pinned commit
RUN git clone https://github.com/carla-simulator/ros-bridge.git ros-bridge \
    && cd ros-bridge && git checkout b836457080078f647d4a9d87330862a468d4c171 \
    && git submodule update --init --recursive \
    && echo "0.9.15" > carla_ros_bridge/src/carla_ros_bridge/CARLA_VERSION \
    && for p in carla_ad_agent carla_ad_demo carla_ros_scenario_runner carla_ros_scenario_runner_types \
                carla_walker_agent carla_waypoint_publisher carla_waypoint_types pcl_recorder \
                rqt_carla_control rviz_carla_plugin carla_twist_to_control carla_manual_control; do \
         touch $p/CATKIN_IGNORE; done

# GPIR must live at src/gpir (its CMake uses ${CMAKE_SOURCE_DIR}/gpir as include root)
# (upstream dirs copied one by one so that editing docker/ scripts does not invalidate the gtsam build)
COPY common /ws/src/gpir/common
COPY hdmap /ws/src/gpir/hdmap
COPY gp_planner /ws/src/gpir/gp_planner
COPY planning_core /ws/src/gpir/planning_core
COPY misc /ws/src/gpir/misc
COPY docker/patches /ws/src/gpir/docker/patches
RUN cd /ws/src/gpir && patch -p1 < docker/patches/gpir_timing.patch \
    && touch gp_planner/thirdparty/gtsam-4.1rc/CATKIN_IGNORE

# third-party deps, as setup.sh (3 parallel jobs max)
RUN cd /ws/src/gpir/planning_core/3d_model && tar -xf model3.tar.xz \
    && cd /ws/src/gpir/hdmap/thirdparty/ad_map/spdlog && mkdir -p build && cd build \
    && cmake .. -DCMAKE_INSTALL_PREFIX=../install -DSPDLOG_BUILD_TESTS=OFF -DSPDLOG_BUILD_EXAMPLE=OFF \
    && make -j3 && make install \
    && cd /ws/src/gpir/common/thirdparty/osqp && mkdir -p build && cd build \
    && cmake .. -DCMAKE_INSTALL_PREFIX=../install && make -j3 && make install
RUN cd /ws/src/gpir/gp_planner/thirdparty/gtsam-4.1rc && mkdir -p build install && cd build \
    && cmake .. -DCMAKE_INSTALL_PREFIX=../install -DCMAKE_BUILD_TYPE=Release \
         -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_UNSTABLE=OFF \
         -DGTSAM_WITH_TBB=OFF -DGTSAM_BUILD_PYTHON=OFF \
    && make -j3 && make install && rm -rf /ws/src/gpir/gp_planner/thirdparty/gtsam-4.1rc/build

# grid_map_2d.h includes <opencv2/core/core.hpp> without OpenCV include dirs (focal has OpenCV 4 under opencv4/)
RUN ln -s /usr/include/opencv4/opencv2 /usr/include/opencv2 \
    && . /opt/ros/noetic/setup.sh && cd /ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF -j3

ENV LD_LIBRARY_PATH=/ws/src/gpir/gp_planner/thirdparty/gtsam-4.1rc/install/lib
COPY docker /ws/src/gpir/docker
# bridge scripts use "#!/usr/bin/env python"; pace the bridge's synchronous tick loop to real time
RUN chmod +x /ws/src/gpir/docker/*.sh /ws/src/gpir/docker/*.py \
    && ln -sf /usr/bin/python3 /usr/bin/python \
    && python3 /ws/src/gpir/docker/patch_bridge.py /ws/src/ros-bridge/carla_ros_bridge/src/carla_ros_bridge/bridge.py
CMD ["/ws/src/gpir/docker/demo_inside.sh"]
