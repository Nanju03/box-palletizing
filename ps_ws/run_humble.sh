#!/usr/bin/env bash
set -e

case "${1:-}" in
    build|mock|turntable-test) ;;
    turntable)
        if [[ $# != 2 || ! -c "$2" ]]; then
            printf 'Usage: %s turntable /dev/serial/by-id/<inspection-bench>\n' "$0" >&2
            exit 2
        fi
        ;;
    *)
        printf 'Usage: %s build | mock [launch arguments] | turntable-test | turntable PORT\n' "$0" >&2
        exit 2
        ;;
esac

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
if [[ ! -r /opt/ros/humble/setup.bash ]]; then
    network=none
    runtime=()
    if [[ "$1" == turntable || "$1" == turntable-test ]]; then
        # pySerial 3.5 is pure Python and the base Humble image does not ship it.
        serial_dir="$(python3 -c 'import pathlib, serial; print(pathlib.Path(serial.__file__).parent)')" || exit 1
        runtime+=(--mount "type=bind,source=$serial_dir,target=/usr/local/lib/python3.10/dist-packages/serial,readonly")
    fi
    if [[ "$1" == turntable ]]; then
        network=host
        runtime+=(--device "$2:/dev/inspection_bench"
            --group-add "$(stat -Lc %g "$2")" --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-32}")
        set -- turntable /dev/inspection_bench
    fi
    exec docker run --rm --init --network "$network" "${runtime[@]}" \
        --user "$(id -u):$(id -g)" \
        --mount "type=bind,source=$workspace_dir,target=/workspaces/ps_ws" \
        --env ROS_LOG_DIR=/tmp/ps_ws_ros_logs \
        --entrypoint /bin/bash cobot-humble:local \
        /workspaces/ps_ws/run_humble.sh "$@"
fi

cd -- "$workspace_dir"
if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != humble ]]; then
    printf 'Open a fresh terminal before loading ROS 2 Humble\n' >&2
    exit 1
fi
source /opt/ros/humble/setup.bash
task="$1"
shift
if [[ "$task" == build ]]; then
    exec colcon build --base-paths src --symlink-install "$@"
fi

if [[ ! -r install/local_setup.bash ]]; then
    printf 'Build ps_ws first with ./run_humble.sh build\n' >&2
    exit 1
fi
source install/local_setup.bash
if [[ "$task" == turntable-test ]]; then
    export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=119
    exec python3 -B src/parcel_interfaces/test/test_turntable_serial.py
fi
if [[ "$task" == turntable ]]; then
    exec ros2 run parcel_interfaces turntable_serial --ros-args -p "port:=$1"
fi
exec ros2 launch parcel_interfaces mock_cell.launch.py "$@"
