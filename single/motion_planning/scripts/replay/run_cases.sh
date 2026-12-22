#!/bin/bash
set -u
docker exec "${CONTAINER:-noetic_ws}" bash -lc 'source /home/ros1/ros1_motion_ws/devel/setup.bash
exec python3 /home/ros1/ros1_motion_ws/src/UAV_3D_reconstruction/single/motion_planning/scripts/replay/run_cases.py "$@"' run_cases "$@"
