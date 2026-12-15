# JHU ASCO aerial_autonomy (IROS 2023: "A Small Form Factor Aerial Research Vehicle for Pick-and-Place
# Tasks with Onboard Real-Time Object Detection and Visual Odometry") on ROS 1 Melodic / Ubuntu 18.04.
#
# Builds the upstream dependency chain from source (Eigen 3.3.7, CasADi at the commit named in the GCOP
# README, GCOP with USE_CASADI=ON, quadcopter_parsers/{parsernode,quad_simulator_parser}, gcop_comm) and
# aerial_autonomy with -DUSE_ARM_PLUGINS=OFF (the arm_plugins dependencies "controllers" and "dynamixelsdk"
# live on a login-gated JHU GitLab).
#
# Build:   docker build --progress=plain -t osrr/jhu-asco__aerial_autonomy:demo .
#          (MAKE_JOBS build arg, default 3, sets the parallel compile jobs)
#
# Run the headless demo (default CMD, docker/run_demo.sh): runs the upstream gtest/rostest suite, then
#  (1) upstream simulator.launch (uav_system_node + quad_simulator_parser): Takeoff -> PositionYaw goal -> Land;
#  (2) docker/launch/visual_servoing_rpytref_simulator.launch (uav_vision_system_node, simulated tracker):
#      Takeoff -> TrackROI to a simulated object with the polynomial-reference RPYT controller -> Land;
# and prints "[demo] RESULT: PASS|FAIL":
#          docker run --rm -e ROS_DOMAIN_ID=6 osrr/jhu-asco__aerial_autonomy:demo
#
# Other entry points:
#          docker run --rm osrr/jhu-asco__aerial_autonomy:demo /opt/aa/docker/run_tests.sh   # unit tests only
#          docker run --rm osrr/jhu-asco__aerial_autonomy:demo /opt/aa/docker/run_demo.sh --no-tests
#          docker run --rm -it osrr/jhu-asco__aerial_autonomy:demo bash

FROM ros:melodic-ros-base-bionic AS deps

ARG MAKE_JOBS=3
ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j${MAKE_JOBS}

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# The ROS apt key shipped in the Melodic image has expired; replace it with the current one.
RUN rm -f /etc/apt/sources.list.d/ros*.list \
 && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates gnupg \
 && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
 && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu bionic main" \
      > /etc/apt/sources.list.d/ros1.list \
 && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git pkg-config wget \
        lcov protobuf-compiler libprotobuf-dev libgoogle-glog-dev libarmadillo-dev \
        libtinyxml-dev libgsl-dev freeglut3-dev libglu1-mesa-dev libboost-all-dev \
        libopencv-dev libopencv-contrib-dev googletest \
        python-catkin-tools python-rospkg \
        ros-melodic-class-loader ros-melodic-pluginlib ros-melodic-rostest ros-melodic-tf \
        ros-melodic-tf-conversions ros-melodic-cv-bridge ros-melodic-image-transport \
        ros-melodic-ar-track-alvar-msgs ros-melodic-dynamic-reconfigure ros-melodic-rqt-gui-py \
        ros-melodic-serial ros-melodic-map-server ros-melodic-visualization-msgs \
        ros-melodic-roslaunch ros-melodic-rostopic \
 && rm -rf /var/lib/apt/lists/*

# googletest 1.8.0 (bionic's googletest package is release 1.8.0, as the README requires) as shared libs.
RUN cmake -H/usr/src/googletest -B/tmp/gtest-build -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=ON \
 && make -C /tmp/gtest-build install && ldconfig && rm -rf /tmp/gtest-build

# Eigen 3.3.7 (GCOP README: >= 3.3.7 on 18.04); installed over the apt 3.3.4 headers since GCOP hard-codes
# -I/usr/include/eigen3.
RUN wget -q https://gitlab.com/libeigen/eigen/-/archive/3.3.7/eigen-3.3.7.tar.gz -O /tmp/eigen.tgz \
 && tar xzf /tmp/eigen.tgz -C /tmp \
 && cmake -H/tmp/eigen-3.3.7 -B/tmp/eigen-build -DCMAKE_INSTALL_PREFIX=/usr \
 && make -C /tmp/eigen-build install \
 && rm -rf /tmp/eigen.tgz /tmp/eigen-3.3.7 /tmp/eigen-build

# CasADi, C++ only, at the commit pinned in the GCOP README.
ARG CASADI_COMMIT=54bde1c242fbb229e05fe87310dce3371b1a4af9
RUN wget -q https://github.com/casadi/casadi/archive/${CASADI_COMMIT}.tar.gz -O /tmp/casadi.tgz \
 && tar xzf /tmp/casadi.tgz -C /tmp \
 && cmake -H/tmp/casadi-${CASADI_COMMIT} -B/tmp/casadi-build -DCMAKE_BUILD_TYPE=Release \
      -DWITH_PYTHON=OFF -DWITH_EXAMPLES=OFF \
 && make -C /tmp/casadi-build -j"${MAKE_JOBS}" install && ldconfig \
 && rm -rf /tmp/casadi.tgz /tmp/casadi-${CASADI_COMMIT} /tmp/casadi-build

# GCOP (libraries only; the ~150 example binaries are not needed).
ARG GCOP_COMMIT=cba7f12c491e91974f62f9f831d2115979c8289f
RUN git clone -q https://github.com/jhu-asco/gcop.git /opt/gcop && git -C /opt/gcop checkout -q ${GCOP_COMMIT} \
 && cmake -H/opt/gcop -B/opt/gcop/build -DCMAKE_BUILD_TYPE=Release -DUSE_CASADI=ON \
 && make -C /opt/gcop/build -j"${MAKE_JOBS}" gcop_utils gcop_systems gcop_views gcop_algos gcop_est \
 && make -C /opt/gcop/build install/fast && ldconfig

# Catkin workspace: parsernode + quad_simulator_parser, gcop_comm, aerial_autonomy.
ARG QP_COMMIT=51466a6eb1823aef76b643c5c238792d88c4ee98
ARG GRP_COMMIT=7aa4eaab1d3db1100c740b1d30fe2718da0d6fef
RUN mkdir -p /ws/src /tmp/dl \
 && wget -q https://github.com/jhu-asco/quadcopter_parsers/archive/${QP_COMMIT}.tar.gz -O /tmp/dl/qp.tgz \
 && tar xzf /tmp/dl/qp.tgz -C /tmp/dl \
 && mv /tmp/dl/quadcopter_parsers-${QP_COMMIT}/parsernode /tmp/dl/quadcopter_parsers-${QP_COMMIT}/quad_simulator_parser /ws/src/ \
 && wget -q https://github.com/jhu-asco/gcop_ros_packages/archive/${GRP_COMMIT}.tar.gz -O /tmp/dl/grp.tgz \
 && tar xzf /tmp/dl/grp.tgz -C /tmp/dl \
 && mv /tmp/dl/gcop_ros_packages-${GRP_COMMIT}/gcop_comm /ws/src/ \
 && rm -rf /tmp/dl

FROM deps
ARG MAKE_JOBS=3
COPY . /opt/aa
RUN ln -s /opt/aa /ws/src/aerial_autonomy

WORKDIR /ws
RUN source /opt/ros/melodic/setup.bash \
 && catkin config --extend /opt/ros/melodic --cmake-args -DCMAKE_BUILD_TYPE=Release -DUSE_ARM_PLUGINS=OFF \
      -DOpenCV_DIR=/opt/aa/docker/opencv_shim "-DCMAKE_CXX_FLAGS=-Wno-error=sign-compare -include boost/utility/enable_if.hpp -include cmath" \
 && { catkin build --no-status --summarize -j"${MAKE_JOBS}" -p 1 \
      && catkin build --no-status -j"${MAKE_JOBS}" -p 1 aerial_autonomy --no-deps --make-args -k tests; \
      } || { tail -n 60 /ws/logs/aerial_autonomy/build.*.log; false; }

RUN useradd -m -s /bin/bash aa && chown -R aa:aa /ws /opt/aa
USER aa
ENV ROS_HOME=/home/aa/.ros
CMD ["/opt/aa/docker/run_demo.sh"]
