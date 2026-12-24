#!/bin/bash
# Entry point of the replication image: replay (default) | archives | gazebo [options] | any command
set -eo pipefail
WS=/home/xiefujing/catkin_ws
HERE=$WS/src/osmAG_intelligent_navigation/docker
source /opt/ros/noetic/setup.bash
source "$WS/devel/setup.bash"
export OUT_DIR=${OUT_DIR:-/out}
cd "$WS"

case "${1:-replay}" in
  replay)
    python3 "$HERE/check_archives.py" || { echo "[demo] RESULT: ERROR"; exit 1; }
    timeout 3600 python3 "$HERE/replay_planner.py" || { echo "[demo] RESULT: ERROR"; exit 1; }
    ;;
  archives)
    exec python3 "$HERE/check_archives.py"
    ;;
  gazebo)
    shift
    exec python3 "$HERE/run_gazebo.py" "$@"
    ;;
  *)
    exec "$@"
    ;;
esac
