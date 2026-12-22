#!/bin/bash
set -u
docker exec "${CONTAINER:-noetic_ws}" bash -lc 'source /home/ros1/ros1_motion_ws/devel/setup.bash
HERE=/home/ros1/ros1_motion_ws/src/UAV_3D_reconstruction/single/motion_planning/scripts/replay
if [[ ${1:-} == head ]]; then bash "$HERE/cpp/build.sh" || exit 2; fi
exec python3 "$HERE/run_cases.py" "$@"' run_cases "$@"
