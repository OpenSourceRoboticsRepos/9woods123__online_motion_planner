# Online Motion Planner (IROS 2025, torpedo-shaped AUV) -- CPU-only headless replication image
#
# Build (from the repository root):
#   docker build --progress=plain -t osrr/9woods123__online_motion_planner:demo .
# Run the headless demo (gzserver + voxblox + hybrid-A* online planner, self-terminating):
#   docker run --rm --name osrr_omp -e ROS_MASTER_URI=http://localhost:11448 \
#       osrr/9woods123__online_motion_planner:demo
#   (optional: -e GOAL="x y z yaw" -e TIMEOUT=<wall s> -e RESULTS=/out with -v <dir>:/out)
#
# Notes
# * The README lists nvidia-cuda-toolkit, but CUDA is only needed by the forward-looking
#   sonar plugin (nps_uw_multibeam_sonar, .cu kernels) of the 9woods123/uuv_sim fork.
#   The planner itself (path_planner/hybrid_astar, online_motion_planner, voxblox,
#   mav_trajectory_generation) is pure CPU.  This image does not build the NPS sonar; the
#   AUV model in docker/urdf/ replaces it with a CPU Gazebo 'ray' sensor (velodyne plugin)
#   with the same FOV that publishes the same topic /eca_a9/blueview_m450/point_cloud.
# * uuv_sim is fetched with a sparse partial clone (only the packages needed) to avoid
#   downloading ~170 MB of unused world meshes; the camera / NPS sonar are left out.
FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
      git rsync autoconf libtool unzip wget python3-catkin-tools python3-vcstool \
      libgoogle-glog-dev libgflags-dev protobuf-compiler libprotobuf-dev \
      ros-noetic-cmake-modules ros-noetic-mavros-msgs ros-noetic-tf2-sensor-msgs \
      ros-noetic-nlopt ros-noetic-octomap-msgs ros-noetic-octomap-server ros-noetic-ompl \
      ros-noetic-velodyne-gazebo-plugins python3-scipy python3-numpy \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /catkin_ws/src

# ethz-asl / catkin dependencies listed in online_motion_planner/omp_https.rosinstall
# (pinned to the commits current at replication time; catkin_grpc, numpy_eigen and
#  catkin_boost_python_buildtool are not needed by any package that is built)
RUN set -e; for spec in \
      catkin/catkin_simple@0e62848b12da76c8cc58a1add42b4f894d1ac21e \
      ethz-asl/eigen_catkin@3323b388540fa95ec9da6f9cd887f70ead055edb \
      ethz-asl/eigen_checks@22a6247a3df11bc285d43d1a030f4e874a413997 \
      ethz-asl/gflags_catkin@fc38fc525f7d48881aebb27a7b9978453556bbd4 \
      ethz-asl/glog_catkin@40a9edadd15c59f8b57dc947d0135b0a007ea10b \
      ethz-asl/minkindr@564f12639a8447d4d3e5e7707851424302941056 \
      ethz-asl/minkindr_ros@5528b042124fe056a7cf53f96c8b39e1e32ec2b9 \
      ethz-asl/protobuf_catkin@721a6cc17e7e937e7accfb88a9967b26134db6f9 ; do \
      repo=${spec%@*}; sha=${spec#*@}; name=${repo#*/}; \
      mkdir $name && cd $name && git init -q && git remote add origin https://github.com/$repo.git && \
      git fetch -q --depth 1 origin $sha && git checkout -q FETCH_HEAD && rm -rf .git && cd ..; \
    done

# 9woods123/uuv_sim (UUV simulator fork + ECA A9 AUV): sparse partial clone
ARG UUV_SIM_SHA=98b1aa6102ea1c9b4d68fb4ca7b297f1fdf18875
RUN git init -q uuv_sim && cd uuv_sim && git remote add origin https://github.com/9woods123/uuv_sim.git && \
    git config core.sparseCheckout true && \
    git config core.repositoryformatversion 1 && git config extensions.partialClone origin && \
    printf '%s\n' \
      '/eca_a9/eca_a9_description/' '/eca_a9/eca_a9_control/' \
      '/uuv_simulator/uuv_assistants/' '/uuv_simulator/uuv_control/' \
      '/uuv_simulator/uuv_descriptions/' '/uuv_simulator/uuv_gazebo_plugins/' \
      '/uuv_simulator/uuv_sensor_plugins/' '/uuv_simulator/uuv_world_plugins/' \
      '/uuv_simulator/uuv_gazebo_worlds/*' \
      '!/uuv_simulator/uuv_gazebo_worlds/models/' '!/uuv_simulator/uuv_gazebo_worlds/Media/materials/textures/' \
      '/uuv_simulator/uuv_gazebo_worlds/models/ocean/' '/uuv_simulator/uuv_gazebo_worlds/models/ned_frame/' \
      '/uuv_simulator/uuv_gazebo_worlds/models/sand_heightmap/model.*' \
      '/uuv_simulator/uuv_gazebo_worlds/models/sand_heightmap/meshes/heightmap.dae' \
      '!/uuv_simulator/uuv_control/uuv_trajectory_control/cmake-build-debug/' \
      '!/uuv_simulator/uuv_descriptions/meshes/RexROV*' \
      > .git/info/sparse-checkout && \
    git fetch -q --depth 1 --filter=blob:none origin $UUV_SIM_SHA && git checkout -q FETCH_HEAD && \
    rm -rf .git && find . -name package.xml | sort

# this repository (voxblox, mav_trajectory_generation, path_planner = hybrid_astar,
# online_motion_planner, rviz-3d-nav-goal-tool)
COPY online_motion_planner /catkin_ws/src/online_motion_planner_repo/online_motion_planner
COPY path_planner /catkin_ws/src/online_motion_planner_repo/path_planner
COPY voxblox /catkin_ws/src/online_motion_planner_repo/voxblox
COPY mav_trajectory_generation /catkin_ws/src/online_motion_planner_repo/mav_trajectory_generation
COPY rviz-3d-nav-goal-tool /catkin_ws/src/online_motion_planner_repo/rviz-3d-nav-goal-tool
COPY README.md CLAUDE.md /catkin_ws/src/online_motion_planner_repo/

WORKDIR /catkin_ws
ARG JOBS=4
# hybrid_astar includes <ompl/...> but never adds ${OMPL_INCLUDE_DIRS}; ros-noetic-ompl installs
# its headers under /opt/ros/noetic/include/ompl-1.x, so pass that path via CMAKE_CXX_FLAGS.
RUN source /opt/ros/noetic/setup.bash && \
    OMPL_INC=$(ls -d /opt/ros/noetic/include/ompl-* | head -1) && echo "OMPL include: $OMPL_INC" && \
    catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_FLAGS=-I$OMPL_INC" && \
    catkin build -j${JOBS} -p2 --no-status --summarize \
      online_motion_planner eca_a9_description eca_a9_control uuv_gazebo_worlds uuv_assistants \
      uuv_descriptions uuv_sensor_ros_plugins uuv_gazebo_ros_plugins uuv_world_ros_plugins \
      uuv_trajectory_control uuv_control_utils uuv_thruster_manager uuv_auv_control_allocator

# replication files (model with CPU sonar, launch, monitor) -- copied after the build for caching
COPY docker /catkin_ws/src/online_motion_planner_repo/docker
RUN chmod +x /catkin_ws/src/online_motion_planner_repo/docker/scripts/*.sh /catkin_ws/src/online_motion_planner_repo/docker/scripts/*.py
ENV ROS_MASTER_URI=http://localhost:11311
CMD ["/catkin_ws/src/online_motion_planner_repo/docker/scripts/run_demo.sh"]
