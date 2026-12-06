# EUDM planner (ICRA 2020, "Efficient Uncertainty-aware Decision-making for Automated
# Driving Using Guided Branching") - replication image.
#
# This repository only contains the eudm_planner catkin package ("for reference only"); its
# dependencies (common, semantic_map_manager, forward_simulator, ssc_planner, phy_simulator,
# AI agents, ...) were released later in HKUST-Aerial-Robotics/EPSILON. This image builds
# THIS repo's eudm_planner (replacing EPSILON's newer copy of it) inside the EPSILON
# workspace and runs the closed-loop highway simulation headless (no RViz, no joystick).
#
# Build (from the repo root):
#   docker build --progress=plain -t osrr/hkust-aerial-robotics__eudm_planner:demo .
# Run the headless demo (60 s closed-loop highway simulation, prints [demo] RESULT: PASS|FAIL):
#   docker run --rm --name osrr_eudm -e ROS_DOMAIN_ID=192 osrr/hkust-aerial-robotics__eudm_planner:demo
# Options: -e DURATION=<sim seconds> (default 60), -e ROS_MASTER_PORT=<port> (default 11492).
# Upstream-EPSILON planner instead of this repo's (for comparison): -e EUDM_WS=/root/ws_epsilon
#
# Fixes vs. the upstream instructions:
#  * hkust_msg_transformer (HKUST internal, not public) is required by eudm_planner's headers:
#    a stub message package with the fields used in eudm_utils.h is provided in
#    docker/hkust_msg_transformer_stub; eudm_impl.cc (the HKUST real-car interface using
#    hkust_msg_transformer::Decoder) is excluded from the in-image copy of CMakeLists.txt.
#  * common/basics/ma_filter.h (internal, not in EPSILON) is shimmed in docker/compat.
#  * forward_simulator API changed between the ICRA 2020 code and EPSILON: two legacy
#    OnLaneForwardSimulation::PropagateOnce(lane, desired_vel, ...) overloads are injected into
#    the in-image EPSILON header (docker/compat/onlane_fs_legacy_api.inc) as thin wrappers.
#  * OOQP/MA27 come prebuilt (x86_64 static libs) inside EPSILON core/common/thirdparty.
#
# Pinned: Ubuntu 18.04 / ROS Melodic (tested by the authors), EPSILON commit 155f1b1.
FROM ros:melodic-ros-base-bionic

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      git build-essential cmake ca-certificates \
      libgoogle-glog-dev libdw-dev libopenblas-dev gfortran libeigen3-dev libopencv-dev \
      libprotobuf-dev protobuf-compiler \
      ros-melodic-tf ros-melodic-visualization-msgs ros-melodic-message-filters \
      ros-melodic-nav-msgs ros-melodic-sensor-msgs ros-melodic-geometry-msgs \
      ros-melodic-dynamic-reconfigure ros-melodic-image-transport \
      ros-melodic-roslaunch ros-melodic-rostopic \
    && rm -rf /var/lib/apt/lists/*

ARG EPSILON_COMMIT=155f1b1c4dae3ae29287d5b0b967d7d6ce230c73
RUN git clone https://github.com/HKUST-Aerial-Robotics/EPSILON.git /opt/EPSILON \
 && git -C /opt/EPSILON checkout ${EPSILON_COMMIT}

# Workspace 1 (reference): EPSILON as released (its own, newer eudm_planner).
RUN mkdir -p /root/ws_epsilon/src && ln -s /opt/EPSILON /root/ws_epsilon/src/EPSILON \
 && cd /root/ws_epsilon && . /opt/ros/melodic/setup.sh \
 && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

# Workspace 2 (default): EPSILON with util/eudm_planner replaced by THIS repository's package.
WORKDIR /root/ws
RUN mkdir -p src && cp -r /opt/EPSILON src/EPSILON && rm -rf src/EPSILON/util/eudm_planner
COPY eudm_planner src/EPSILON/util/eudm_planner
COPY docker/hkust_msg_transformer_stub src/hkust_msg_transformer
# Missing internal header (common/basics/ma_filter.h) provided via CPATH
COPY docker/compat /root/compat
# Old forward-simulator API (lane, desired_vel, ...) re-added to the in-image EPSILON copy
RUN H=src/EPSILON/core/forward_simulator/inc/forward_simulator/onlane_forward_simulation.h \
 && sed -i '/^ private:/e cat /root/compat/onlane_fs_legacy_api.inc' $H && grep -q "Replication shim" $H
RUN H=src/EPSILON/core/semantic_map_manager/inc/semantic_map_manager/semantic_map_manager.h \
 && awk '{print} /common::ProbDistOfLatBehaviors \*res\);/ && !d {while ((getline l < "/root/compat/smm_legacy_api.inc") > 0) print l; d=1}' $H > /tmp/h && mv /tmp/h $H && grep -q "Replication shim" $H
RUN export CPATH=/root/compat \
 && sed -i '/src\/eudm_planner\/eudm_impl.cc/d' src/EPSILON/util/eudm_planner/CMakeLists.txt \
 && . /opt/ros/melodic/setup.sh \
 && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

COPY docker/demo /root/demo
RUN chmod +x /root/demo/*.bash /root/demo/*.py
ENV EUDM_WS=/root/ws DURATION=60 ROS_MASTER_PORT=11492
CMD ["/root/demo/run_demo.bash"]
