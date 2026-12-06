---
venue: ICRA
year: 2020
repo: HKUST-Aerial-Robotics__eudm_planner
url: https://github.com/HKUST-Aerial-Robotics/eudm_planner
commit: 4049601
paper: Efficient Uncertainty-aware Decision-making for Automated Driving Using Guided Branching
languages: C++ (ROS 1 catkin package, protobuf config)
ros: ROS 1 Melodic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/demo/{run_demo.bash,monitor.py,demo.launch,sim.launch}, docker/hkust_msg_transformer_stub/, docker/compat/{common/basics/ma_filter.h,onlane_fs_legacy_api.inc,smm_legacy_api.inc}
base_image: ros:melodic-ros-base-bionic
gpu_required: "no"
data: bundled (EPSILON highway_v1.0 playground, cloned from GitHub at build time)
demo: this repo's EUDM behavior planner + EPSILON SSC motion planner drive agent 0 closed-loop for 60 s in EPSILON's phy_simulator highway with 10 IDM/MOBIL AI agents, headless; monitor checks progress, EUDM outputs and box collisions
run_command: docker build --progress=plain -t osrr/hkust-aerial-robotics__eudm_planner:demo . && docker run --rm --name osrr_eudm -e ROS_DOMAIN_ID=192 osrr/hkust-aerial-robotics__eudm_planner:demo
result: partial
result_detail: "60 s closed loop: ego 758 m at mean 12.6 m/s (max 16.5), 0 collisions, 1198 EUDM decisions (~20 Hz, 27 DCP-tree branches/cycle, 26.4 feasible), winner always lane-keep+accelerate in this scenario; RESULT: PASS"
fixes: repo is "reference only" -> built inside EPSILON (commit 155f1b1) replacing its util/eudm_planner; stub hkust_msg_transformer msgs (HKUST internal, not public); eudm_impl.cc excluded (needs internal Decoder); shim for missing common/basics/ma_filter.h; legacy OnLaneForwardSimulation::PropagateOnce(lane, desired_vel, ...) and MobilRuleBasedBehaviorPrediction(set<pair>) wrappers injected into the in-image EPSILON headers; headless launch without joy/RViz
image_size: 2.5 GB
build_minutes: 4
work_minutes: 40
date: "2026-12-06"
---

## Summary

The repository is the ICRA 2020 reference release of the EUDM (guided-branching, DCP-tree +
CFB) behavior planner: a single catkin package whose dependencies were never released with it
(the README points to EPSILON, released Sept. 2020). The replication builds EPSILON (Ubuntu
18.04 / ROS Melodic) and swaps in this repository's `eudm_planner` package. Three small
compatibility layers were needed (stub for the private `hkust_msg_transformer` messages, a
missing internal header, two old-API wrappers around EPSILON functions whose signatures
changed). The paper's closed-loop simulation (`test_ssc_with_eudm`, EUDM + SSC) then runs
headless on CPU and drives the ego vehicle 758 m in 60 s on the highway playground with 10
AI agents and no collisions, producing ~20 Hz EUDM decisions. GPU not needed (pure CPU code).

## Repository

- `eudm_planner/` only: `dcp_tree` (domain-specific closed-loop policy tree), `eudm_planner`
  (CFB, multi-threaded forward simulation, cost evaluation), `eudm_manager` (decision
  post-processing / lane-change HMI), `map_adapter`, `eudm_server_ros`, `visualizer.h`,
  protobuf config; `eudm_impl.cc` + `eudm_itf.h` = interface to HKUST's internal vehicle
  messages (`hkust_msg_transformer`, not public).
- Depends on `common`, `vehicle_model`, `forward_simulator`, `semantic_map_manager`,
  `route_planner` (all in EPSILON) plus `hkust_msg_transformer` (unavailable).
- No tests, no Dockerfile, no demo in this repo. EPSILON's newer `eudm_planner` differs
  substantially (~3000 diff lines: `BtAction`->`DcpAction`, new cost terms, evasive sim).

## Steps

1. Read the repo; cloned EPSILON (HEAD 155f1b1) into scratch and diffed its `util/eudm_planner`
   against this repo: same package name and ROS server interface (`EudmPlannerServer`), so
   EPSILON's `test_ssc_with_eudm` app can link this repo's version. OOQP + MA27 needed by SSC are
   shipped prebuilt in EPSILON `core/common/thirdparty/ooqp` (no HSL download needed).
2. Dockerfile on `ros:melodic-ros-base-bionic` (apt still works): glog, libdw, openblas,
   gfortran, OpenCV, Eigen, protobuf, a few ROS msgs packages. Workspace `/root/ws_epsilon`
   = EPSILON as released (built fine, 72 s with -j3); workspace `/root/ws` = EPSILON with
   `util/eudm_planner` replaced by this repo's package.
3. `hkust_msg_transformer`: wrote a stub catkin message package with `State`,
   `PlainTrajectory`, `PlainElement`, `PlainOutput` (fields reconstructed from
   `eudm_utils.h::ConvertPlainOutputToMsg`) and empty-header `Vins/MotSet/LaneSet/Freespace`;
   `eudm_impl.cc` removed from the in-image CMakeLists (sed) because it needs the internal
   `hkust_msg_transformer::Decoder`.
4. Build error: `eudm_planner.h:10: fatal error: common/basics/ma_filter.h: No such file` ->
   header unused by the code; minimal shim in `docker/compat`, added with `CPATH`.
5. Build error: `no matching function for call to OnLaneForwardSimulation::PropagateOnce(common::Lane&, decimal_t&, common::Vehicle&, decimal_t&, ...)`
   (EPSILON changed to `StateTransformer` + `param.idm_param.kDesiredVelocity`) -> two thin
   overloads (build `StateTransformer(lane)`, set desired velocity, call the new function)
   injected into the in-image copy of `onlane_forward_simulation.h`.
6. Build error: `no matching function for call to SemanticMapManager::MobilRuleBasedBehaviorPrediction(..., std::set<std::pair<double, LateralBehavior>>*)`
   (EPSILON returns `ProbDistOfLatBehaviors`) -> inline overload converting the distribution
   to the old set, injected into the in-image `semantic_map_manager.h` (awk; first sed attempt
   had a multi-line `}` that broke the Dockerfile parser).
7. Build then succeeded (only warnings; note upstream bug `dcp_tree.cc:20 no return statement
   in function returning non-void` in `UpdateScript()`, harmless at runtime with GCC 7).
8. Demo: `docker/demo/demo.launch` (EPSILON `test_ssc_with_eudm_ros.launch` +
   `onlane_ai_agent.launch`), `sim.launch` (= `phy_simulator_planning.launch` without the joystick
   node), roscore on port 11492, simulator started last as the README requires.
   `monitor.py` subscribes to `/arena_info_dynamic` and `/hkust/plain_output` (EUDM output,
   via the stub message), runs `DURATION` s, checks oriented-box overlaps ego vs. all
   agents. PASS = >100 m travelled, no collision, valid EUDM outputs.
9. First run PASS; fixed `roscd` under `set -u` (use `rospack find`), added branch/cost stats.
   Cross-check with EPSILON's own planner (`-e EUDM_WS=/root/ws_epsilon`): 762.4 m, mean
   12.72 m/s, no collision - practically the same trajectory. A 120 s run with this repo's
   planner: 1605 m, mean 13.39 m/s, no collision, PASS.

## Result

Final run (host load average 7.5-10.8, 3-job build cap, other replications running):

```
[demo] workspace: /root/ws  (eudm_planner source: /root/ws/src/EPSILON/util/eudm_planner)
[demo] ROS master port 11492, ROS_DOMAIN_ID=192, duration 60 s
[monitor] t= 10s ego dist=49.4 m v=8.26 m/s plans=199
[monitor] t= 30s ego dist=294.7 m v=15.71 m/s plans=598
[monitor] t= 60s ego dist=758.1 m v=16.51 m/s plans=1198
[demo] ---- EUDM closed-loop summary (60 s) ----
[demo] arena updates: 6000, vehicles in scene: 11
[demo] ego distance travelled: 758.1 m, mean speed 12.63 m/s, max 16.51 m/s, final 16.51 m/s
[demo] min centre distance ego-other: 3.46 m; box collisions with ids: none
[demo] EUDM outputs: 1198 (valid 1198), mean DCP-tree branches per cycle: 27.0, winner changes: 0
[demo] mean feasible branches per cycle: 26.4 (of which lane-change: 23.4); mean winner cost 1.906; lane-change winners in 0 cycles; risky winners 0
[demo] winning action sequences (lat: K=keep L=left R=right; lon: M=maintain A=accel D=decel):
[demo]   winner lat=KKKKK lon=AAAAA                      x1198
[demo] RESULT: PASS
[SscPlannerServer]Ssc planner succeed in 5.943614 ms.
[demo] planner log lines: 28736; errors/crashes: /tmp/eudm_demo/planners.log:0 /tmp/eudm_demo/sim.log:0
```

EUDM kept up with its 20 Hz work rate on CPU (1198 decisions / 60 s) with 27 action sequences
(tree height 5, one behavior change) evaluated per cycle.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/HKUST-Aerial-Robotics__eudm_planner.git
cd HKUST-Aerial-Robotics__eudm_planner
docker build --progress=plain -t osrr/hkust-aerial-robotics__eudm_planner:demo .
docker run --rm --name osrr_eudm -e ROS_DOMAIN_ID=192 osrr/hkust-aerial-robotics__eudm_planner:demo
# longer run / EPSILON's own (newer) eudm_planner for comparison
docker run --rm --name osrr_eudm -e DURATION=120 osrr/hkust-aerial-robotics__eudm_planner:demo
docker run --rm --name osrr_eudm -e EUDM_WS=/root/ws_epsilon osrr/hkust-aerial-robotics__eudm_planner:demo
```

Build logs: `/data/ecervera/replication_scratch/HKUST-Aerial-Robotics__eudm_planner/build*.log`,
run logs `run_final.log`, `run120.log`, `run_eps.log` there.

## Limitations / notes

- The repo cannot be built on its own; it depends on EPSILON (released later by the same
  authors) and on HKUST-internal code. The replication therefore tests this repo's planner
  code inside EPSILON's simulator with small API adapters; `eudm_impl.cc` (real-car interface)
  is not compiled and the `hkust_msg_transformer` messages are reconstructed stubs (only
  `PlainOutput` and its sub-messages carry real content).
- The default highway scenario (EPSILON's) does not provoke a lane change in 60-120 s: the
  winner is always lane-keep + accelerate (lane-change branches are evaluated, 23.4 feasible
  per cycle, but lose on cost). The interactive scenarios from the paper/video require the
  `terminal_server.py` keyboard tool or a joystick to steer agents and RViz to watch; not run.
- No quantitative reproduction of the paper's tables (those used a different, unreleased
  simulation setup); the demo validates that the method runs closed loop, in real time on CPU,
  safely (no collisions) in the released simulator.
- Collision check in the monitor is an oriented-bounding-box overlap from simulator ground
  truth (vehicle params incl. `d_cr`), sampled at the simulator rate (~100 Hz).
- Reviewer note (result changed from success to partial): the repository is reference-only and was built inside the later EPSILON code base with reconstructed stub messages and API shims (`eudm_impl.cc` excluded). In the scenario that was run, EUDM never chose a lane change, so the paper's main claim (efficient, uncertainty-aware lateral decisions such as lane changes with guided branching, compared with MPDM) was not exercised, and no quantitative result from the paper was reproduced. The demo shows that the planner runs closed loop in real time on CPU without collisions.
