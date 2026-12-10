# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Online motion planner for torpedo-shaped AUVs in unknown underwater environments (Yu et al., IROS 2025). A forward-looking sonar point cloud is fused into a voxblox TSDF/ESDF map; a 3D (x, y, z, yaw) hybrid A* with a minimum turning radius plans over a receding horizon, the path is smoothed/time-parametrised (v_max, a_max, dt) and sent as a `uuv_control_msgs/Trajectory` to the UUV-simulator geometric tracking controller of the ECA A9 AUV. Replanning happens when the remaining trajectory collides with the updated map, when the replan time horizon expires, or on a new goal.

ROS 1 Noetic catkin workspace (tested upstream on Ubuntu 20.04). This repo is meant to be cloned into `catkin_ws/src`; further dependencies come from `online_motion_planner/omp_https.rosinstall` (ethz-asl catkin wrappers + `9woods123/uuv_sim`, a UUV Simulator fork with the ECA A9 and the CUDA NPS multibeam sonar).

## Layout

- `online_motion_planner/` — the planner node (`src/online_motion_planner/online_motion_planner.cpp`): state machine `UNINIT → NEWPLAN → EXECUTE ↔ REPLAN → GETGOAL` on a 10 Hz timer. Subscribes `/goal` (PoseStamped), `/eca_a9/ground_truth_to_tf_eca_a9/pose`; publishes `/eca_a9/input_trajectory`; calls `/eca_a9/hold_vehicle` on search failure. Logs `hybridAStar calculation cost <t>s` for every search. Launch: `launch/online_motion_planner.launch` (all params: planning_horizon 40, replan_horizon 12.5, replan_time_horizon 5, resolution 0.85, radius_min 17.5, v_max 1.75, a_max 0.35, voxel 0.75 m...).
- `path_planner/` — package `hybrid_astar` (catkin_simple): `algorithm.cpp` (hybrid A*), `node4d.cpp` (motion primitives), `collisiondetection.cpp` (configuration space on the voxblox ESDF: `initConfiguration` builds an `EsdfServer` inside the planner node, oriented bounding-box check), `smoother.cpp`/`feasibleOpt.cpp` (smoothing + velocity profile).
- `voxblox/` — vendored ethz-asl voxblox (`esdf_server` node fed with the sonar cloud).
- `mav_trajectory_generation/` (+ `mav_comm`) — vendored; depended on by `hybrid_astar`; needs `nlopt`.
- `rviz-3d-nav-goal-tool/` — RViz plugin to send a 3D goal on `/goal`.

## Build (native)

```bash
apt install libgoogle-glog-dev protobuf-compiler python3-catkin-tools ros-noetic-{cmake-modules,nlopt,ompl,octomap-server,octomap-msgs,mavros-msgs,tf2-sensor-msgs}
vcs import src < src/online_motion_planner/online_motion_planner/omp_https.rosinstall
catkin build   # or catkin_make -DCMAKE_BUILD_TYPE=Release
roslaunch uuv_gazebo_worlds ocean_waves.launch
roslaunch online_motion_planner online_motion_planner.launch   # then set a goal with the RViz 3D nav goal tool
```

CUDA (`nvidia-cuda-toolkit` in the README) is only needed by `nps_uw_multibeam_sonar` (simulated sonar, `.cu` kernels) in uuv_sim; the planner, voxblox and hybrid_astar are CPU only.

## Docker (replication)

- `Dockerfile` (root): `osrf/ros:noetic-desktop-full` + apt deps, pinned ethz-asl deps, sparse partial clone of `9woods123/uuv_sim` (only the needed packages and the `ocean_waves` world models), `catkin build -j4` of the planner + simulator packages. No CUDA, no NPS sonar.
- `docker/urdf/eca_a9_cpu.urdf.xacro` — ECA A9 model as in `eca_a9_woods.urdf.xacro` but the CUDA sonar is replaced by a CPU Gazebo `ray` sensor (88.6°×24.5° FOV, 128×24 rays, 10 Hz, velodyne plugin) on the same topic `/eca_a9/blueview_m450/point_cloud`; camera removed; hull contact sensor added.
- `docker/launch/demo.launch` — gzserver only (`ocean_waves.world`), vehicle spawn at (-185, 55, -85), controller (no RViz), voxblox + planner with the upstream launch parameters.
- `docker/scripts/omp_demo_monitor.py` — sends the goal, records replans / A* times (from `/rosout`), path length, hull contacts and seabed clearance against the heightmap mesh; writes `summary.json`, `trajectory.csv`, `plan_times.csv`; prints `[demo] RESULT: PASS|FAIL`.
- `docker/scripts/run_demo.sh` — default CMD (roscore on the port of `ROS_MASTER_URI`, roslaunch, monitor).

```bash
docker build --progress=plain -t osrr/9woods123__online_motion_planner:demo .
docker run --rm --name osrr_omp -e ROS_MASTER_URI=http://localhost:11448 \
    -v /tmp/omp:/out -e RESULTS=/out osrr/9woods123__online_motion_planner:demo
# options: -e GOAL="x y z yaw" -e START="x y z yaw" -e SIM_TIMEOUT=900 -e TIMEOUT=2400
```

### GPU variant (original sensor setup)

- `docker/Dockerfile.gpu` — layered on the CPU image: CUDA 11.8 (nvcc, cudart, cuFFT, cuRAND), `nps_uw_multibeam_sonar` + `hydrographic_msgs` from the same uuv_sim commit, built for `sm_86` (upstream `-arch=sm_60` patched in the fetched copy), Xvfb + VirtualGL 3.1.1 (EGL back end) for headless GPU rendering of Gazebo's cameras.
- `docker/urdf/eca_a9_gpu.urdf.xacro` — the authors' `eca_a9_default` model unchanged (all sensors of `eca_a9_sensors_woods.xacro`: BlueView M450 512x114 depth camera + NPS sonar plugin, RGB camera, DVL, IMU, GPS, chem sensor) + hull contact sensor. Selected by `MODEL` (env) / `model:=` (launch arg).
- `docker/scripts/run_demo_gpu.sh` — starts Xvfb, runs `run_demo.sh` under `vglrun -d egl`. `SONAR_IMAGE=1` starts `sonar_image_probe.py`, which subscribes to the NPS depth/sonar images so the plugin actually runs its CUDA beam-forming model (nobody subscribes in the authors' launch; voxblox uses only the depth-camera point cloud). Note: that drops the point cloud from 10 Hz to ~1.7 Hz.

```bash
docker build --progress=plain -f docker/Dockerfile.gpu -t osrr/9woods123__online_motion_planner:gpu .
docker run --rm --name osrr_omp_gpu --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
    -e ROS_MASTER_URI=http://localhost:11758 -v /tmp/omp_gpu:/out -e RESULTS=/out \
    osrr/9woods123__online_motion_planner:gpu
```
