---
venue: IROS
year: 2025
repo: 9woods123__online_motion_planner
url: https://github.com/9woods123/online_motion_planner
commit: c097338
paper: An Online Motion Planning Framework for Navigating Torpedo-shaped Autonomous Underwater Vehicles in Unknown Underwater Environments
languages: C++, Python (launch/monitor), CMake
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/urdf/eca_a9_cpu.urdf.xacro, docker/launch/demo.launch, docker/scripts/run_demo.sh, docker/scripts/omp_demo_monitor.py, docker/Dockerfile.gpu, docker/urdf/eca_a9_gpu.urdf.xacro, docker/scripts/run_demo_gpu.sh, docker/scripts/sonar_image_probe.py
base_image: osrf/ros:noetic-desktop-full
gpu_required: "optional (CPU image: ray-sensor substitute; GPU image docker/Dockerfile.gpu: original CUDA NPS sonar plugin sm_86 + depth camera rendered via VirtualGL/EGL on RTX 3090)"
data: "downloaded (9woods123/uuv_sim sparse checkout ~10 MB: ECA A9 AUV, UUV simulator plugins, ocean_waves world + sand heightmap)"
demo: "headless gzserver ocean_waves world, ECA A9 torpedo AUV with the authors' sensor model (GPU image: NPS sonar plugin on 512x114 depth camera; CPU image: ray-sensor substitute) -> voxblox ESDF -> hybrid-A* online planner + replanning -> geometric tracking controller; goal 247 m away across seabed hills; monitor measures replans, A* time, path length, hull contacts, seabed clearance"
run_command: "docker build --progress=plain -t osrr/9woods123__online_motion_planner:demo . && docker build --progress=plain -f docker/Dockerfile.gpu -t osrr/9woods123__online_motion_planner:gpu . && docker run --rm --name osrr_omp_gpu --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e ROS_MASTER_URI=http://localhost:11758 -v /tmp/omp_gpu:/out -e RESULTS=/out osrr/9woods123__online_motion_planner:gpu"
result: partial
result_detail: "rerun with the original CUDA NPS sonar (sm_86) + GPU-rendered depth camera: 2 complete runs of the authors' sensor setup, both collision-free and within 2.7-3.1 m of the goal after ~145-215 s sim, 1 PASS (3 m tol, path 748 m, 61 searches, mean A* 22 ms wall) and 1 FAIL (orbits the goal at 3.1 m closest until 900 s timeout); planner's own 1 m/0.2 rad goal check never fired in any run; CUDA sonar image verified (1.7 Hz, run with it subscribed stalled on a slope); further runs stopped when another user's process took the GPU; still partial (2 full runs, goal termination flaky, paper numbers unavailable)"
fixes: "CPU image: NPS sonar plugin replaced by CPU Gazebo ray sensor on the same topic; hybrid_astar misses OMPL include dir (pass -I/opt/ros/noetic/include/ompl-1.6); sparse partial clone of uuv_sim (slow GitHub, 170 MB of unused meshes) with git 2.25 partialClone config; uuv_auv_control_allocator must be built for the controller; velodyne plugin frameName must be relative (namespace is prefixed); camera sensor removed (no GL headless); RViz disabled; GPU image: CUDA 11.8 from NVIDIA apt repo (focal nvidia-cuda-toolkit 10.1 cannot target sm_86); -arch=sm_60 patched to sm_86; missing libcurand-dev (curand.h); marine_acoustic_msgs built from uuv_sim/hydrographic_msgs; Xvfb + VirtualGL 3.1.1 EGL back end for gzserver cameras"
image_size: 4.83 GB (CPU), 6.16 GB (GPU)
build_minutes: 12
work_minutes: 100 + 60 (GPU rerun)
date: "2026-12-10"
---

## Summary

ROS 1 Noetic catkin workspace (voxblox + mav_trajectory_generation + `hybrid_astar` path planner + `online_motion_planner` node) for a torpedo-shaped AUV, plus the author's UUV-simulator fork `9woods123/uuv_sim` (ECA A9 vehicle, controllers, worlds). The README's `nvidia-cuda-toolkit` dependency is only for the `nps_uw_multibeam_sonar` package (CUDA `.cu` sonar image kernels) that the author uses to simulate the forward-looking BlueView M450 sonar; the planner itself is CPU-only. With the GPU down, the image builds the planner and the simulator without CUDA and replaces the NPS sonar by a CPU Gazebo `ray` sensor with the same FOV publishing a PointCloud2 on the same topic (`/eca_a9/blueview_m450/point_cloud`). A self-terminating headless demo in the bundled `ocean_waves` world (sand heightmap seabed with hills up to -66 m) sends the vehicle from (-185, 55, -85) to (60, 20, -85) through unknown terrain: the vehicle reached the goal collision-free with 55 online (re)plans, mean hybrid-A* time 78 ms.

**Rerun 2026-12-10 (GPU):** with the RTX 3090 available, `docker/Dockerfile.gpu` (on top of the CPU image) builds the NPS multibeam sonar plugin with CUDA 11.8 for sm_86 and renders Gazebo's cameras headless on the GPU (Xvfb + VirtualGL EGL back end), so the authors' unmodified vehicle model (`eca_a9_default`, all sensors) runs. Two complete runs with the original sensor setup were both collision-free and brought the AUV within ~3 m of the goal after ~145-215 s (faster than the CPU-sensor run, 275 s); one ended PASS (2.8 m, 456 s sim), the other kept orbiting the goal (closest 3.1 m) until the 900 s timeout, because the planner only stops within 1 m and 0.2 rad yaw and otherwise replans loops with its 17.5 m turning radius (its own "Reached Goal" never fired in any run, CPU or GPU). Hybrid-A* time was lower with the original sensor (mean 14-22 ms wall vs 78 ms). Subscribing to the CUDA sonar image (not done by the authors' launch) works but throttles the depth-camera point cloud to 1.7 Hz, and that run hit a slope and stalled. The remaining runs were stopped when another user's process appeared on the GPU. Result stays `partial`: the sensor substitution is resolved, but only two full original-configuration runs (1 PASS / 1 FAIL at the 3 m tolerance) and still no paper numbers to compare.

## Repository

- `online_motion_planner/` — planner node: state machine UNINIT/NEWPLAN/EXECUTE/REPLAN/GETGOAL at 10 Hz; replans on future-trajectory collision against the ESDF, on the replan time horizon (5 s), or on a new goal; publishes `uuv_control_msgs/Trajectory` to the ECA A9 geometric tracking controller; logs `hybridAStar calculation cost`.
- `path_planner/` (package `hybrid_astar`) — 4D (x, y, z, yaw) hybrid A* with min turning radius 17.5 m, ESDF configuration space with an oriented box, smoother / velocity profile.
- `voxblox/`, `mav_trajectory_generation/` (+ mav_comm) — vendored; `rviz-3d-nav-goal-tool/` — RViz goal plugin.
- Further deps from `online_motion_planner/omp_https.rosinstall` (ethz-asl catkin wrappers, `catkin_grpc`, `uuv_sim`).
- No tests, no Dockerfile, no benchmark script; the experiment is interactive (Gazebo + RViz 3D nav goal).

## Steps

1. Read README/launch/source. CUDA appears only in `uuv_sim/nps_uw_multibeam_sonar/CMakeLists.txt` (`enable_language(CUDA)`, `sonar_calculation_cuda.cu`). The vehicle model `eca_a9_sensors_woods.xacro` uses `woods_multibeam.xacro`: a Gazebo depth camera (512x114, hfov 1.547 rad) + `libnps_multibeam_sonar_ros_plugin.so`, whose point cloud `/eca_a9/blueview_m450/point_cloud` feeds voxblox. So a CPU path exists if the sensor plugin is substituted.
2. GitHub is very slow from this host (~20-35 kB/s); a full clone of `uuv_sim` (80 MB packed, 170 MB of world meshes) did not finish in 25 min. Switched to a sparse, `--filter=blob:none` fetch of only the needed packages (eca_a9_description/control, uuv_assistants, uuv_control, uuv_descriptions without RexROV meshes, gazebo/sensor/world plugins, uuv_gazebo_worlds with only the ocean, ned_frame and sand_heightmap models). First attempt failed: `fatal: --filter can only be used when extensions.partialClone is set` (git 2.25 in focal) -> set `core.repositoryformatversion 1` + `extensions.partialClone origin`. ethz-asl deps cloned at pinned commits; `catkin_grpc`, `numpy_eigen`, `catkin_boost_python_buildtool` are not needed.
3. `catkin build -j4`: `hybrid_astar` failed with `fatal error: ompl/base/spaces/ReedsSheppStateSpace.h: No such file or directory` (its CMakeLists finds OMPL but never adds `${OMPL_INCLUDE_DIRS}`; ros-noetic-ompl installs in `/opt/ros/noetic/include/ompl-1.6`). Fixed with `-DCMAKE_CXX_FLAGS=-I<ompl dir>` in the Dockerfile. Then all 34 packages built.
4. Wrote `docker/urdf/eca_a9_cpu.urdf.xacro` (eca_a9_base + woods sensors, but the NPS sonar replaced by a `ray` sensor + `libgazebo_ros_velodyne_laser.so`, camera and chemical sensor removed, hull contact sensor added), `docker/launch/demo.launch` (gzserver ocean_waves world, spawn at the upstream initial pose, controller with `gui_on:=false`, voxblox + planner with the exact parameters of `online_motion_planner.launch`) and the monitor.
5. Run 1: controller died with `ModuleNotFoundError: No module named 'uuv_auv_control_allocator'` -> added that package to the build.
6. Run 2: vehicle moved at ~1.5 m/s but the planner never saw obstacles (A* in ~1 ms, no collision-triggered replans) and the AUV ran into a hill and stayed stuck. Cause: the cloud frame was `eca_a9/eca_a9/sonar_link` (the velodyne plugin prefixes the robot namespace), so voxblox could not look up TF (`Input pointcloud queue getting too long!`) and the map stayed empty. Fixed `frameName` to `sonar_link`. Also noticed the node measures A* time with `ros::Time` (sim time under `use_sim_time`), so the monitor also records the wall-clock time between the `REPLAN`/`New Plan` log and the `calculation cost` log.
7. Run 3 (sonar 128x16 rays, ±10° vertical): map populated, 53 collision-triggered replans, goal reached (2.98 m) after 517 s, path 634 m, but one hull contact with the seabed at (-99.6, 41.3, -85.3): the vehicle dived into a slope after a replan, got stuck for ~110 s (planner kept EXECUTE because the stuck vehicle stayed within `replan_horizon` = 12.5 m of the plan start, then 62 failed searches with hold) and finally got free. RESULT: FAIL (collision).
8. Run 4 (final): sensor FOV matched to the original depth camera (88.6° x 24.5°, 128x24 rays): PASS (below). Added a stall detector (120 s without motion) and closest-approach to the monitor.

## Result

Final run (`docker run ... osrr/9woods123__online_motion_planner:demo`, CPU only, RTF ~1.0):

```
[demo] start [-184.9   55.   -84.6]  goal [ 60.  20. -85.]  (straight-line 247.4 m)
[demo] t_sim=   30s  wall=   30s  pos=[-145.7   49.5  -84.9]  dist_to_goal=207.8 m  plans=1  replans=2  min_clear=5.93 m
[demo] t_sim=   90s  wall=   90s  pos=[-61.1  37.4 -77.6]  dist_to_goal=122.5 m  plans=1  replans=33  min_clear=1.89 m
[demo] t_sim=  150s  wall=  150s  pos=[ 22.2  24.  -82. ]  dist_to_goal=38.1 m  plans=1  replans=41  min_clear=0.88 m
[demo] t_sim=  240s  wall=  240s  pos=[ 43.1  19.7 -83.7]  dist_to_goal=17.0 m  plans=1  replans=48  min_clear=0.88 m
[demo] ===== summary =====
[demo] reached                    True
[demo] planner_reached_goal_msg   False
[demo] final_dist_to_goal_m       3.156
[demo] closest_approach_m         2.734
[demo] sim_time_s                 324.1
[demo] path_length_m              482.1
[demo] straight_line_m            247.4
[demo] path_ratio                 1.949
[demo] avg_speed_mps              1.488
[demo] n_replan                   54
[demo] n_collision_triggered      32
[demo] n_horizon_triggered        22
[demo] n_failed_search            0
[demo] n_searches                 55
[demo] plan_time_wall_mean_s      0.07833
[demo] plan_time_wall_median_s    0.05568
[demo] plan_time_wall_max_s       0.3717
[demo] hull_contact_msgs          0
[demo] min_seabed_clearance_m     0.8769
[demo] collision_free             True
[demo] RESULT: PASS (goal reached, collision-free, 55 searches, mean A* time 0.078 s wall, path 482.1 m)
```

The vehicle climbed over / around the hills between x = -100 and 0 (depth rising to -76 m, min clearance 0.88 m to the ground-truth seabed), first passed the goal at ~17 m and needed two loops (min turning radius 17.5 m) to come within 3 m, hence the 1.95 path ratio. The planner's own `Reached Goal` (position < 1 m and yaw < 0.2 rad) was not triggered; the monitor uses a 3 m position tolerance.

Comparison with the paper: the paper (IEEE, paywalled, no arXiv version found) could not be read, so its exact numbers are not compared here. Qualitatively the claims replicate: online replanning in an unknown 3D seabed environment, triggered by map-detected collisions and by the planning horizon, with hybrid-A* searches of tens of ms (median 56 ms, max 0.37 s wall on CPU) that are well within the 0.1 s planning loop most of the time and a collision-free run to the goal.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/9woods123__online_motion_planner.git
cd 9woods123__online_motion_planner
docker build --progress=plain -t osrr/9woods123__online_motion_planner:demo .
docker run --rm --name osrr_omp -e ROS_MASTER_URI=http://localhost:11448 \
    -v /tmp/omp:/out -e RESULTS=/out osrr/9woods123__online_motion_planner:demo
# outputs: /tmp/omp/summary.json, trajectory.csv (t,x,y,z,clearance), plan_times.csv, roslaunch.log
# options: -e GOAL="x y z yaw" -e START="x y z yaw" -e SIM_TIMEOUT=900 -e TIMEOUT=2400 -e REACH_TOL=3
```

Runtime ~6 min wall (sim runs at RTF ~1 on CPU). Build ~12 min on this host (slow GitHub).

## Limitations / notes

- **Reviewer note (result changed from success to partial):** the planner runs and reaches the goal collision-free in simulation, but with a substitute sensor (CPU ray sensor instead of the CUDA NPS sonar, the host GPU being down), from a single run, and without access to the paper's figures; can be rerun with the GPU sonar once the GPU is back.

- Sensor substitution: the paper's simulated forward-looking multibeam sonar (NPS CUDA plugin, depth camera based) is replaced by a CPU Gazebo ray sensor with the same FOV/rate (but 128x24 rays instead of a 512x114 depth image, no sonar noise/beam pattern). Results depend on the sensor: with a ±10° vertical FOV (run 3) the vehicle hit a slope once; with the matching ±12.25° FOV (run 4) it was collision-free. Only one run of the final configuration was made, so the success rate is not established; runs are not deterministic (timing of replans vs. sim time).
- The `hybridAStar calculation cost` printed by the node is measured in simulated time (ros::Time with use_sim_time); the monitor's wall-clock gap between log messages is used instead (includes ~1 ms rosout latency).
- The planner can deadlock when the vehicle is physically stuck within `replan_horizon` (12.5 m) of the plan start: `trajReplanHorizon()` returns false and no replan happens (observed in run 3).
- The camera (needs a GL context), RViz, the trajectory marker publisher and the NPS sonar packages are not built/used; the default upstream launch (`online_motion_planner.launch`) also includes `eca9_a9_upload.launch`, which would start RViz, hence the separate `docker/launch/demo.launch` with identical planner/voxblox parameters.
- Upstream `writeToCSV` prints `can not openn the file` on every plan (the CSV path is commented out); harmless.
- The GPU was not used. A GPU run with the original NPS sonar would need CUDA (nvcc, `-arch=sm_60`) and a rendering-capable Gazebo (depth camera).

## Rerun (2026-12-10): original CUDA NPS sonar on the RTX 3090, repeated runs

Goal of the rerun: replace the CPU ray-sensor substitute by the authors' sensor (NPS multibeam sonar plugin on a BlueView M450 depth camera), build it with CUDA for the RTX 3090 (sm_86), render the cameras headless on the GPU, run the demo several times and compare with the CPU-sensor result.

### Steps

1. The CPU image had been removed; rebuilt it unchanged from the root `Dockerfile` (`JOBS=3`, ~10 min). `docker/launch/demo.launch` got a `model` argument and `run_demo.sh` a `MODEL` env (default: the CPU model, so the CPU path behaves as before; checked with `roslaunch --dump-params`, which still loads `forward_sonar_cpu`).
2. `docker/Dockerfile.gpu` (FROM the CPU image): CUDA 11.8 `cuda-nvcc`, `cudart-dev`, `libcufft-dev`, `cuda-driver-dev` from NVIDIA's ubuntu2004 repo (focal's `nvidia-cuda-toolkit` is CUDA 10.1, no sm_86), Xvfb, mesa-utils, VirtualGL 3.1.1; sparse partial clone of `nps_uw_multibeam_sonar` (only the BlueView M450 model) and `hydrographic_msgs` (marine_acoustic_msgs) from the same uuv_sim commit; `-arch=sm_60` patched to `-arch=sm_86` in the fetched CMakeLists.
3. First build: `sonar_calculation_cuda.cu:29:10: fatal error: curand.h: No such file or directory` -> added `libcurand-dev-11-8`. Then `All 5 packages succeeded`, `libnps_multibeam_sonar_ros_plugin.so` built (~1 min).
4. `docker/urdf/eca_a9_gpu.urdf.xacro` = `eca_a9_default.urdf.xacro` (what `online_motion_planner.launch` -> `eca9_a9_upload.launch` -> `upload_eca_a9.launch` loads; identical to `eca_a9_woods`) with all sensors of `eca_a9_sensors_woods.xacro` (NPS sonar on the 512x114 depth camera, 768x492 RGB camera, DVL, IMU, GPS, chem sensor), plus only the hull bumper sensor for the monitor. `docker/scripts/run_demo_gpu.sh` starts Xvfb and runs `run_demo.sh` under `vglrun -d egl`; it prints `OpenGL renderer string: NVIDIA GeForce RTX 3090/PCIe/SSE2`, and the log shows `SONAR PLUGIN LOADED`. `/eca_a9/blueview_m450/point_cloud` was published at 10.0 Hz with 58368 = 512x114 points per cloud (frame `sonar_depth_frame`); gzserver ran as a CUDA process (~400 MB).
5. Finding from the plugin code: the CUDA part (`sonar_calculation_wrapper`, beam forming + FFT) only runs when someone subscribes to `image_depth`. In the authors' launch/RViz config nobody does, so in their setup voxblox receives the depth-camera point cloud of the plugin and the CUDA beam forming is idle. To exercise it, `docker/scripts/sonar_image_probe.py` (option `SONAR_IMAGE=1`) subscribes to the depth and sonar images, logs rates and saves `sonar_image.png`: the sonar image is produced (512 beams x range bins, seabed returns visible), but the plugin then runs at 1.6-1.73 Hz, and the point cloud for voxblox drops from 10 Hz to 1.72 Hz (GPU utilization stays low; the loop is limited by CPU work in the plugin).
6. GPU runs (`--cpus=3 --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all`, port 11758), with a host-side watchdog that logged `nvidia-smi` every 15 s and would stop the container if the temperature went above 80 °C or another process appeared on the GPU. Max temperature 47 °C, max GPU utilization 45 %, GPU memory up to ~0.7 GB.

### Results

| run | config | outcome | first < 10 m / < 5 m of goal | closest | sim time | path | searches (coll/horizon/fail) | A* wall mean / max | min seabed clearance, contacts |
|---|---|---|---|---|---|---|---|---|---|
| CPU run 4 (2026-12-05) | ray-sensor substitute | PASS | 272 s / 275 s | 2.73 m | 324 s | 482 m | 55 (32/22/0) | 78 / 372 ms | 0.88 m, 0 |
| GPU 1 | authors' sensors | FAIL: timeout 900 s, orbiting the goal | 139 s / 143 s (path 247 m) | 3.12 m | 900 s | 1579 m | 92 (11/79/1) | 14 / 64 ms | 2.10 m, 0 |
| GPU 2 | authors' sensors + CUDA sonar image subscribed (`SONAR_IMAGE=1`, cloud 1.7 Hz) | FAIL: hit a slope at (-25.6, 1.4, -81.6) and stalled | 141 s / never | 8.43 m | 558 s | 756 m | 48 (11/34/2) | 11 / 75 ms | 0.13 m, 5792 contact msgs |
| GPU 3 | authors' sensors | PASS (2.8 m) | 147 s / 213 s | 2.65 m | 456 s | 748 m | 61 (25/34/1) | 22 / 92 ms | 1.14 m, 0 |
| GPU 4 | authors' sensors | stopped by the GPU watchdog at 120 s sim (on course, 44.7 m to goal) | - | - | - | - | - | - | - |
| GPU 5 | authors' sensors | stopped by the watchdog during startup | - | - | - | - | - | - | - |

GPU run 3 output:

```
[demo_gpu] OpenGL via VirtualGL: OpenGL renderer string: NVIDIA GeForce RTX 3090/PCIe/SSE2
[demo_gpu] model: /catkin_ws/src/online_motion_planner_repo/docker/urdf/eca_a9_gpu.urdf.xacro
[demo] reason                     reached
[demo] closest_approach_m         2.785
[demo] sim_time_s                 456.4
[demo] path_length_m              748.3
[demo] n_collision_triggered      25
[demo] n_horizon_triggered        34
[demo] n_failed_search            1
[demo] plan_time_wall_mean_s      0.02239
[demo] plan_time_wall_median_s    0.01382
[demo] plan_time_wall_max_s       0.09246
[demo] hull_contact_msgs          0
[demo] min_seabed_clearance_m     1.139
[demo] RESULT: PASS (goal reached, collision-free, 61 searches, mean A* time 0.022 s wall, path 748.3 m)
```

GPU run 1 (same configuration) reached 3.9 m from the goal at 150 s and then circled it (radius ~45 m) until the timeout: `RESULT: FAIL (goal NOT reached, collision-free, 92 searches, mean A* time 0.014 s wall, path 1579.2 m)`.

GPU work stopped: at 06:15:10 a process of another user (`/opt/NID-Pose-Estimation/bin/NID_pose_estimation`, 634 MiB) appeared on the GPU; the watchdog stopped run 4 and, about 20 s later, run 5 (started automatically by the run loop before it was aborted), and no further GPU runs were made.

### Comparison and interpretation

- **Transit through unknown terrain:** with the original sensor, all 3 runs with the authors' configuration that got that far (1, 3, 4) crossed the seabed hills without contact and reached the goal area at about the same time (within 10 m after ~140-147 s, path ~245 m, i.e. nearly straight). The CPU-sensor run took 272 s and 473 m to get there. The 512x114 depth camera at 10 Hz gives a denser map than the 128x24 ray substitute. Hybrid-A* searches were also faster (mean 11-22 ms vs 78 ms wall; partly because the CPU ray sensor competed for the same 3 CPUs).
- **Goal termination is the weak point:** the planner declares success only within 1 m and 0.2 rad yaw (`ReachGoal()`), which a vehicle with a 17.5 m minimum turning radius rarely hits exactly. Otherwise it keeps horizon-triggered replans, and the vehicle orbits the goal. The planner's own `Reached Goal` never fired in any run (CPU or GPU). With the monitor's 3 m tolerance, the original configuration scored 1 PASS / 1 FAIL in the complete runs (the failure missed by 0.12 m). With a 5 m tolerance it would be 2/2, with 10 m 3/3 including the partial run 4.
- **Full CUDA sonar:** subscribing to the sonar image (as a user watching it would) works on sm_86 but cuts the plugin, and so the mapping point cloud, to ~1.7 Hz. In that single run the vehicle hit a slope after ~420 s of goal circling and stalled. The authors' planner launch does not subscribe to it.
- **Paper:** still not accessible (IEEE, no preprint found), so no quantitative comparison is possible. Qualitatively the paper's claims (online replanning in unknown 3D seabed terrain, collision-free transit, millisecond-level hybrid-A* searches) are reproduced with the original sensor model.

**Result: stays `partial`.** The original reason (CPU substitute for the GPU sonar) is resolved: the CUDA NPS plugin and the GPU-rendered depth camera work and drive the planner. But only two complete runs of the original configuration were made before another user's process took the GPU (1 PASS, 1 FAIL by orbiting at 3.1 m). The planner never terminates by its own goal check, and there are still no paper numbers to compare.

### How to reproduce (GPU)

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/9woods123__online_motion_planner.git
cd 9woods123__online_motion_planner
docker build --progress=plain -t osrr/9woods123__online_motion_planner:demo .
docker build --progress=plain -f docker/Dockerfile.gpu -t osrr/9woods123__online_motion_planner:gpu .
docker run --rm --name osrr_omp_gpu --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
    -e ROS_MASTER_URI=http://localhost:11758 -v /tmp/omp_gpu:/out -e RESULTS=/out \
    osrr/9woods123__online_motion_planner:gpu
# options as for the CPU image (GOAL, START, SIM_TIMEOUT, TIMEOUT, REACH_TOL);
# -e SONAR_IMAGE=1 also runs the CUDA sonar image model (writes sonar_image.png, sonar_image_probe.log)
```

The CPU image and its command above are unchanged. GPU build: ~2 min on top of the CPU image (CUDA packages ~0.4 GB download). Image: 6.16 GB. A run takes 8-16 min wall (RTF ~1).
