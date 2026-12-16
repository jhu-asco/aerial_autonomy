#!/bin/bash
# Headless demo: (1) upstream unit/ros tests, (2) simulated flight through the UAV state machine
# (Takeoff -> PositionYaw goal -> Land), (3) simulated visual servoing to a tracked object with the polynomial
# reference + RPYT reference controller (Takeoff -> TrackROI -> Land).
#   run_demo.sh [--no-tests]
#   env: AA_GOAL="x,y,z" (default 1.0,2.0,3.0), AA_TARGET="x,y,z" (default 2.0,1.0,1.5),
#        AA_OUTPUT_DIR (default mktemp -d)
set -o pipefail
source /ws/devel/setup.bash
OUT_DIR="${AA_OUTPUT_DIR:-$(mktemp -d)}"
export AA_OUTPUT_DIR="${OUT_DIR}"
mkdir -p "${OUT_DIR}/glog"

# fly <name> <mode> <roslaunch args...>: start the launch file in the background, run flight_demo.py, stop it.
fly() {
  local name=$1 mode=$2
  shift 2
  echo "[demo] ${name}: roslaunch $*"
  roslaunch "$@" log_dir:="${OUT_DIR}/glog" > "${OUT_DIR}/${name}.log" 2>&1 &
  local launch_pid=$!
  for _ in $(seq 60); do
    rostopic list > /dev/null 2>&1 && break
    sleep 1
  done
  python /opt/aa/docker/flight_demo.py _mode:="${mode}" _goal:="${AA_GOAL:-1.0,2.0,3.0}" \
    _target:="${AA_TARGET:-2.0,1.0,1.5}"
  local rc=$?
  kill -INT "${launch_pid}" 2>/dev/null
  wait "${launch_pid}" 2>/dev/null
  return ${rc}
}

tests_rc=0
if [ "$1" != "--no-tests" ]; then
  echo "[demo] running upstream gtest/rostest suite (catkin run_tests), log in ${OUT_DIR}/run_tests.log"
  /opt/aa/docker/run_tests.sh
  tests_rc=$?
fi

fly goal_flight goal aerial_autonomy simulator.launch
goal_rc=$?
fly visual_servoing vs /opt/aa/docker/launch/visual_servoing_rpytref_simulator.launch
vs_rc=$?
echo "[demo] outputs in ${OUT_DIR}"

if [ "${tests_rc}" -eq 0 ] && [ "${goal_rc}" -eq 0 ] && [ "${vs_rc}" -eq 0 ]; then
  echo "[demo] RESULT: PASS (tests + goal flight + visual servoing)"
  exit 0
fi
echo "[demo] RESULT: FAIL (tests rc=${tests_rc}, goal flight rc=${goal_rc}, visual servoing rc=${vs_rc})"
exit 1
