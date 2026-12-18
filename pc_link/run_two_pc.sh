#!/usr/bin/env bash
# Two-PC rehearsal only. No device, controller or IP configuration.
set -e
here=$(cd -- "$(dirname -- "$0")" && pwd -P)
if [[ ! -r /opt/ros/humble/setup.bash ]]; then
    echo 'ROS 2 Humble 환경을 찾을 수 없습니다. /opt/ros/humble/setup.bash를 확인하세요.' >&2
    exit 1
fi
source /opt/ros/humble/setup.bash
exec python3 -B "$here/two_pc_lan.py" "$@"
