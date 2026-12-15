---
venue: IROS
year: 2023
repo: jhu-asco__aerial_autonomy
url: https://github.com/jhu-asco/aerial_autonomy
commit: ae066af
paper: A Small Form Factor Aerial Research Vehicle for Pick-and-Place Tasks with Onboard Real-Time Object Detection and Visual Odometry
languages: C++, Python, CMake
ros: ROS 1 Melodic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/run_tests.sh, docker/summarize_tests.py, docker/flight_demo.py, docker/launch/visual_servoing_rpytref_simulator.launch, docker/param/visual_servoing_rpytref_state_machine_config.pbtxt, docker/opencv_shim/
base_image: ros:melodic-ros-base-bionic
gpu_required: "no"
data: none
demo: "upstream gtest/rostest suite, then two simulated flights (quad_simulator_parser): Takeoff -> PositionYaw goal -> Land, and Takeoff -> TrackROI visual servoing to a simulated object with the polynomial-reference RPYT controller -> Land"
run_command: docker build --progress=plain -t osrr/jhu-asco__aerial_autonomy:demo . && docker run --rm -e ROS_DOMAIN_ID=6 osrr/jhu-asco__aerial_autonomy:demo
result: partial
result_detail: 474 tests in 82 gtest/rostest files, 0 failures; simulated goal flight to (1,2,3) error 0.054 m; simulated visual servoing (RPYTRef polynomial reference) to object relative-pose goal error 0.087 m in 6 s; arm/pick-place state machine not built (login-gated deps), paper's hardware grasping trials (93 % of 70) not reproducible
fixes: refreshed expired ROS apt key; CMake 3.10 -H/-B syntax; Eigen 3.3.7, CasADi 54bde1c, GCOP built from source; OpenCV config shim (bionic has no contrib tracking module, unused by the code) linking opencv_video for cv::KalmanFilter; test flags -Wno-error=sign-compare, -include boost/utility/enable_if.hpp (Boost 1.65 msm bug), -include cmath; USE_ARM_PLUGINS=OFF; wait for ROS master before the flight script
image_size: 6.3 GB
build_minutes: 12
work_minutes: 85
date: "2026-12-15"
---

## Summary

aerial_autonomy is JHU ASCO's ROS 1 C++ framework of Boost.MSM state machines, controllers and
connectors for UAVs, released as the software of the IROS 2023 paper by Dimmig et al. The paper
(DOI 10.1109/IROS55552.2023.10342295, arXiv 2308.01398) links this repo in footnote 2. The full dependency chain is built in Docker on Melodic
(Eigen 3.3.7, CasADi, GCOP, quadcopter_parsers, gcop_comm). The whole upstream non-arm test suite
passes (474 tests). Two headless simulated missions also run through the real `uav_system_node` and
`uav_vision_system_node`: a waypoint flight, and visual servoing to a simulated tracked object with
the paper's controller (9th-degree polynomial reference tracked by the RPYT reference controller).
Both reach their goals within 0.1 m. The result is partial because:
- The arm-based pick-and-place state machine needs `arm_plugins`, whose dependencies `controllers`
  and `dynamixelsdk` are on a login-gated JHU GitLab, so it was not built.
- The paper's results are hardware experiments that cannot be reproduced: VO, onboard detection, the
  GREP gripper, and 70 grasp trials at 93 % success.

## Repository

- master `ae066af` (2021-12-07, "readme updates"); no upstream Docker files.
- Dependencies per README: protobuf 3.0, glog, armadillo, OpenCV 3 with contrib `tracking`,
  googletest 1.8.0, GCOP with `USE_CASADI=ON` (CasADi at commit 54bde1c, Eigen >= 3.3.7),
  `quadcopter_parsers` (hydro-devel), `gcop_ros_packages/gcop_comm` (hydro-devel), optional
  `arm_plugins` + `controllers` + `dynamixelsdk`. The README also lists Onboard-SDK-ROS 3.2.3, which
  is only needed for `dji_parser` and is not used here.
- Pinned in the Dockerfile: gcop cba7f12, quadcopter_parsers 51466a6, gcop_ros_packages 7aa4eaa,
  CasADi 54bde1c.
- Repository content is not neural-network training. `neural_network_model_data/` holds small
  weights for an MPC residual model and is unused here.

## Steps

1. Identified the paper.
   - DOI 10.1109/IROS55552.2023.10342295 (arXiv 2308.01398v1); footnote 2 links
     `https://github.com/jhu-asco/aerial_autonomy`.
   - Authors: Dimmig, Goodridge, Baraban, Zhu, Bhowmick, Kobilarov.
   - Section V of the paper describes the AA state machine and the acceleration-based controller
     tracking a 9th-degree polynomial reference.
2. Cloned the dependencies to inspect them. `arm_plugins` is public on
   git.lcsr.jhu.edu, but its dependencies are not: `controllers` and `dynamixelsdk` both fail with
   `fatal: could not read Username for 'https://git.lcsr.jhu.edu'`. `SimpleArm` (included by
   `arm_system.h`) needs dynamixelsdk. Decision: `-DUSE_ARM_PLUGINS=OFF`, which the README
   recommends when arm plugins are not needed.
3. Dockerfile on `ros:melodic-ros-base-bionic` with the expired ROS key replaced. All compiles use
   `MAKE_JOBS=3` (make -j3, catkin -j3 -p 1), and every container ran with `--cpus=3
   -e NVIDIA_VISIBLE_DEVICES=void` (CPU only).
4. Build errors and fixes:
   - `cmake -S/-B`: "The source directory /tmp/gtest-build does not exist". CMake 3.10 needs `-H/-B`.
   - aerial_autonomy cmake: `Opencv3 Tracking Module not found`. Bionic's `libopencv-contrib-dev` 3.2
     ships no `opencv_tracking`, and no source uses it: the only include is
     `opencv2/video/tracking.hpp`, which is cv::KalmanFilter from the main video module. Fixed with
     `docker/opencv_shim/OpenCVConfig.cmake` (`-DOpenCV_DIR`), which includes the system config and
     sets `OpenCV_tracking_FOUND`.
   - Link: `undefined reference to cv::KalmanFilter::predict` (OpenCV_LIBS was empty with only the
     optional component requested). The shim also appends opencv_video, opencv_imgproc and
     opencv_core.
   - Tests: `gtest.h:1392: comparison between signed and unsigned [-Werror=sign-compare]`. Added
     `-Wno-error=sign-compare`. Upstream's `-Werror` together with catkin's non-system gtest include
     path causes this.
   - Tests: `boost/msm/front/functor_row.hpp:40: 'enable_if' in namespace 'boost' does not name a
     template type` (Boost 1.65 header bug). Fixed with `-include boost/utility/enable_if.hpp`.
   - Tests: `discrete_reference_trajectory_closest.h:32: 'fabs' is not a member of 'std'`. Fixed with
     `-include cmath`.
5. Demo:
   - First run: the test suite passed, but the flight script hit `Connection refused` on the ROS master
     because roslaunch had not started roscore yet. Added a wait for `rostopic list`.
   - The waypoint flight then passed.
   - Added the visual-servoing flight: the upstream visual_servoing_simulator.launch with a copy of the
     state machine config, changing `connector_type` from `VelPose` to `RPYTRef`. GLOG shows
     `quad_polynomial_reference_controller.cpp: Resetting poly reference` and
     `rpyt_based_reference_controller.h` during TrackROI, so the polynomial-reference controller ran.
6. Rebuilt the final image and ran the default CMD. PASS in 70 s.

## Result

```
[tests] 82 result files, 474 tests, 0 failures, 0 errors
[demo] goal_flight: roslaunch aerial_autonomy simulator.launch
[demo] goal (1.00, 2.00, 3.00) reached at x=0.980 y=1.970 z=3.040 in 6.0 s, error 0.054 m
[demo] state sequence: Landed -> Hovering -> ReachingGoal -> Hovering -> Landed
[demo] flight: PASS
[demo] visual_servoing: roslaunch /opt/aa/docker/launch/visual_servoing_rpytref_simulator.launch
[demo] target object at (2.00, 1.00, 1.50); relative pose goal offset (0.000, -0.595, 0.255), yaw 90 deg
[demo] expected vehicle position (2.000, 0.405, 1.755); reached x=2.020 y=0.350 z=1.820 yaw=95.6 deg in 6.0 s, error 0.087 m
[demo] state sequence: Landed -> Hovering -> VisualServoing -> Hovering -> Landed
[demo] check relative pose error < 0.2 m            ok
[demo] flight: PASS
[demo] RESULT: PASS (tests + goal flight + visual servoing)
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/jhu-asco__aerial_autonomy.git
cd jhu-asco__aerial_autonomy
docker build --progress=plain -t osrr/jhu-asco__aerial_autonomy:demo .          # ~12 min with 3 jobs
docker run --rm osrr/jhu-asco__aerial_autonomy:demo                              # tests + both flights
docker run --rm osrr/jhu-asco__aerial_autonomy:demo /opt/aa/docker/run_demo.sh --no-tests
docker run --rm -e AA_TARGET=3,-1,2 osrr/jhu-asco__aerial_autonomy:demo /opt/aa/docker/run_demo.sh --no-tests
```

## Limitations / notes

- Not built: arm plugins and everything gated by `USE_ARM_PLUGINS`. This includes the
  pick_place / sensor_place / mpc / uav_arm_sysid state machines and their tests, and the AIRM
  MPC. The reason is that `controllers` and `dynamixelsdk` on git.lcsr.jhu.edu require a login.
  The paper's pick-and-place state machine (Fig. 5) is therefore not exercised. Only the UAV and
  visual-servoing state machines are.
- The simulator is quad_simulator_parser, a simple GCOP quadrotor model. The tracker is
  `SimulatedROSTracker`, fed with a known object position, so there is no camera, object detector
  or VO.
- The paper's evaluation (70 hardware pick-and-place trials, 93 % success, VO and detection
  accuracy) needs the custom vehicle and cannot be replicated.
- The status published at 20 Hz did not catch the short TakingOff state, and Landing was caught only
  in the VS run. The simulated Land resets the vehicle to the origin (upstream simulator behaviour).
- The OpenCV `tracking` requirement is bypassed with a CMake shim rather than by building OpenCV
  3.2 + contrib from source. The code only needs cv::KalmanFilter from the video module.
- Tests run at runtime in about 30 s. They are compiled at build time.
- CPU only: nothing here needs a GPU.

## Reviewer note (main session, 2026-12-15)
Partial confirmed. The paper is "A Small Form Factor Aerial Research Vehicle for Pick-and-Place Tasks with Onboard Real-Time Object Detection and Visual Odometry" (10.1109/IROS55552.2023.10342295), whose PDF footnote links this repo. The software stack builds, and the upstream non-arm test suite passes (474/474). Waypoint flight and RPYT-reference visual servoing work in simulation. The arm pick-and-place state machines need login-gated dependencies and were not built. The paper's results are hardware trials (93 % of 70 grasps) and cannot be reproduced in simulation.
