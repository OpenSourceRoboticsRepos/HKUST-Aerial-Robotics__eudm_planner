# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Reference release of the **EUDM** behavior planner from "Efficient Uncertainty-aware
Decision-making for Automated Driving Using Guided Branching" (Zhang, Ding, Chen, Shen,
ICRA 2020). The repo contains a single ROS 1 catkin package, `eudm_planner/`, and the README
says it is "for reference only": all its dependencies (`common`, `semantic_map_manager`,
`forward_simulator`, `vehicle_model`, `route_planner`, `ssc_planner`, `phy_simulator`, AI
agents, playgrounds) were released later in
[HKUST-Aerial-Robotics/EPSILON](https://github.com/HKUST-Aerial-Robotics/EPSILON), which also
carries a newer, slightly different copy of `eudm_planner` (renamed `BtAction` -> `DcpAction`,
extra cost terms, evasive simulation, no `hkust_msg_transformer`).

It also depends on `hkust_msg_transformer`, an HKUST-internal message/decoder package that is
not public; it is used by `inc/eudm_planner/eudm_itf.h`, `eudm_utils.h` (PlainOutput message
conversion, published on `/hkust/plain_output`) and `src/eudm_planner/eudm_impl.cc` (the
real-vehicle interface `EudmItf`).

## Build

Only buildable inside an EPSILON catkin workspace (Ubuntu 18.04 / ROS Melodic, OOQP+MA27 libs
are prebuilt in EPSILON `core/common/thirdparty/ooqp`, protobuf, glog, OpenCV, Eigen):

```bash
# ws/src: EPSILON (with util/eudm_planner removed) + this eudm_planner + an hkust_msg_transformer
catkin_make -DCMAKE_BUILD_TYPE=Release
```

`eudm_impl.cc` needs `hkust_msg_transformer::Decoder` and must be dropped from
`CMakeLists.txt`; the rest compiles against EPSILON with: a stub message package
(`docker/hkust_msg_transformer_stub`), a shim for the internal header
`common/basics/ma_filter.h` (`docker/compat`, via `CPATH`; nothing from it is used), and two
API-compat wrappers injected into the workspace copy of EPSILON headers:
`OnLaneForwardSimulation::PropagateOnce(lane, desired_vel, ...)` (`docker/compat/onlane_fs_legacy_api.inc`)
and `SemanticMapManager::MobilRuleBasedBehaviorPrediction(..., std::set<pair<prob,beh>>*)`
(`docker/compat/smm_legacy_api.inc`).

## Run

EPSILON's closed-loop simulation, ego = agent 0 driven by EUDM (behavior) + SSC (motion):

```bash
roscore
roslaunch planning_integrated test_ssc_with_eudm_ros.launch   # EPSILON app
roslaunch ai_agent_planner onlane_ai_agent.launch              # surrounding traffic
roslaunch phy_simulator phy_simulator_planning.launch          # simulator, start last
rviz -d $(rospack find phy_simulator)/rviz/phy_simulator_planning.rviz
```

## Architecture

- `config/eudm_config.pb.txt` + `proto/eudm_config.proto`: all planner parameters (cost
  weights, DCP tree `step`/`tree_height`, forward-simulation IDM/pure-pursuit params, safety).
- `dcp_tree.{h,cc}`: Domain-specific Closed-loop Policy tree - guided branching of
  lateral (keep/left/right) x longitudinal (maintain/accel/decel) action sequences with a
  single behavior change per sequence.
- `eudm_planner.{h,cc}`: `EudmPlanner::RunEudm` - builds the semantic scene from the map
  interface, runs CFB (conditional focused branching: picks uncertain vehicles and branches
  over their predicted lateral intentions), forward-simulates each action sequence in parallel
  threads and evaluates efficiency/safety/navigation costs; selects the winner.
- `eudm_manager.{h,cc}`: decision post-processing (lane-change HMI, stick/joystick requests,
  task, lane-change cancellation logic), `ConstructPlainOutput`.
- `map_adapter.{h,cc}` / `map_interface.h`: adapter to `semantic_map_manager`.
- `eudm_server_ros.{h,cc}`: ROS server thread (20 Hz), consumes semantic maps, publishes the
  behavior to the downstream SSC planner via callback; `visualizer.h` publishes RViz markers
  and `/hkust/plain_output`.
- `eudm_impl.cc` / `eudm_itf.h`: vehicle interface using HKUST internal messages (not built).

## Docker

`Dockerfile` (root) builds two workspaces on `ros:melodic-ros-base-bionic`:
`/root/ws_epsilon` (EPSILON as released) and `/root/ws` (default; EPSILON with this repo's
`eudm_planner` + `docker/hkust_msg_transformer_stub`). `docker/demo/run_demo.bash` starts a
roscore on port 11492, the EUDM+SSC ego planner and AI agents (`docker/demo/demo.launch`), the
simulator without the joystick node (`docker/demo/sim.launch`), and `docker/demo/monitor.py`,
which watches `/arena_info_dynamic` and `/hkust/plain_output` for `DURATION` s and prints ego
distance/speed, EUDM decisions, box-overlap collisions and `[demo] RESULT: PASS|FAIL`.

```bash
docker build --progress=plain -t osrr/hkust-aerial-robotics__eudm_planner:demo .
docker run --rm --name osrr_eudm -e ROS_DOMAIN_ID=192 osrr/hkust-aerial-robotics__eudm_planner:demo
docker run --rm --name osrr_eudm -e EUDM_WS=/root/ws_epsilon osrr/hkust-aerial-robotics__eudm_planner:demo  # EPSILON's planner
```
