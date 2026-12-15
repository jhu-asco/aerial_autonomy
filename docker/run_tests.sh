#!/bin/bash
# Run the upstream aerial_autonomy gtest/rostest suite (built with -DUSE_ARM_PLUGINS=OFF) and summarise it.
set -o pipefail
source /ws/devel/setup.bash
cd /ws || exit 1
OUT_DIR="${AA_OUTPUT_DIR:-$(mktemp -d)}"
catkin build --no-status --no-deps -p 1 -j"${MAKE_JOBS:-3}" aerial_autonomy \
  --catkin-make-args run_tests > "${OUT_DIR}/run_tests.log" 2>&1
python /opt/aa/docker/summarize_tests.py /ws/build/aerial_autonomy/test_results/aerial_autonomy
