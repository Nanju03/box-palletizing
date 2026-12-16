#!/usr/bin/env bash
set -e

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
container_name=box-nero-calibration-live

run_capture() {
    docker exec "$container_name" bash -c '
        source /opt/ros/humble/setup.bash && source install/local_setup.bash &&
        exec timeout 12s ros2 service call "/nero_g2_capture/$1" std_srvs/srv/Trigger "{}"
    ' capture "$1"
}

source_nero() {
    source /home/operator/environments/ros/ros2_jazzy_ws/nero_env.bash
    export ROS_LOCALHOST_ONLY=0 PYTHONDONTWRITEBYTECODE=1
    unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_STATIC_PEERS
    export FASTRTPS_DEFAULT_PROFILES_FILE="$script_dir/fastdds_udp.xml"
}

require_can_up() {
    if ! ip -brief link show "$1" | awk '$2 == "UP" {found=1} END {exit !found}'; then
        printf '%s\n' "Enable $1 before starting. See the package README." >&2
        exit 1
    fi
}

require_collector_available() {
    command -v docker >/dev/null
    if docker inspect "$container_name" >/dev/null 2>&1; then
        printf '%s\n' "A $container_name container already exists. Close the earlier collector first." >&2
        exit 1
    fi
}

require_unused_nodes() {
    local nodes busy
    nodes=$(timeout 8s ros2 node list --no-daemon --spin-time 1.5)
    if busy=$(grep -E -- "$1" <<< "$nodes"); then
        printf '%s\n%s\n' "Close the earlier nodes on domain $ROS_DOMAIN_ID before continuing." "$busy" >&2
        exit 1
    fi
}

source_camera() {
    source /home/operator/environments/ros/realsense_ws/install/realsense2_camera_msgs/share/realsense2_camera_msgs/local_setup.bash
    source /home/operator/environments/ros/realsense_ws/install/realsense2_camera/share/realsense2_camera/local_setup.bash
}

mode=${1:-}
case "$mode" in
    preview)
        source_nero
        export ROS_DOMAIN_ID=113
        exec ros2 launch "$script_dir/moveit_session.launch.py" mode:=preview "use_rviz:=${NERO_USE_RVIZ:-true}"
        ;;
    preview-align)
        source_nero
        export ROS_DOMAIN_ID=114
        require_unused_nodes '^/(move_group|controller_manager|robot_state_publisher)$'
        exec ros2 launch "$script_dir/moveit_session.launch.py" \
            mode:=preview tool_model:=alignment "use_rviz:=${NERO_USE_RVIZ:-true}"
        ;;
    live|driver|camera|collector|moveit|moveit-align)
        source_nero
        export ROS_DOMAIN_ID=32
        launch_args=()
        case "$mode" in
            live|collector)
                board_mode=${NERO_CALIBRATION_BOARD:-marker}
                case "$board_mode" in
                    marker) session_prefix=nero_moveit ;;
                    charuco) session_prefix=nero_charuco ;;
                    *) printf '%s\n' "NERO_CALIBRATION_BOARD must be marker or charuco." >&2; exit 2 ;;
                esac
                require_collector_available
                session_name=${2:-${session_prefix}_$(date '+%Y%m%d_%H%M%S')}
                launch_args+=("session:=$session_name" "orientation_mode:=$board_mode")
                ;;
        esac
        case "$mode" in
            live|driver)
                can_port=${NERO_CAN_PORT:-can0}
                require_can_up "$can_port"
                launch_args+=("can_port:=$can_port")
                ;;
        esac
        case "$mode" in
            live|camera)
                camera_serial=${NERO_D435_SERIAL:-SET_D435_SERIAL}
                source_camera
                launch_args+=("camera_serial:=_$camera_serial")
                ;;
        esac
        driver_nodes='agx_arm_ctrl_single_node|nero_calibration_feedback'
        moveit_nodes='move_group|controller_manager|robot_state_publisher|nero_calibration_state_publisher'
        camera_nodes='nero_supply/d435'
        collector_nodes='nero_g2_capture'
        case "$mode" in
            live) require_unused_nodes "^/($driver_nodes|$moveit_nodes|$camera_nodes|$collector_nodes)$" ;;
            driver) require_unused_nodes "^/($driver_nodes)$" ;;
            camera) require_unused_nodes "^/($camera_nodes)$" ;;
            collector) require_unused_nodes "^/($collector_nodes)$" ;;
            moveit|moveit-align)
                require_unused_nodes "^/($moveit_nodes)$"
                launch_args+=("use_rviz:=${NERO_USE_RVIZ:-true}")
                if [[ $mode == moveit-align ]]; then
                    mode=moveit
                    launch_args+=("tool_model:=alignment")
                fi
                ;;
        esac
        exec ros2 launch "$script_dir/moveit_session.launch.py" "mode:=$mode" "${launch_args[@]}"
        ;;
    capture)
        run_capture capture
        ;;
    viewer)
        source_nero
        export ROS_DOMAIN_ID=32
        exec python3 "$script_dir/capture_viewer.py"
        ;;
    detect)
        source_nero
        export ROS_DOMAIN_ID=32
        export PYTHONPATH="$script_dir/..${PYTHONPATH:+:$PYTHONPATH}"
        exec python3 "$script_dir/capture_viewer.py" --detect-board
        ;;
    align-target)
        source_nero
        export ROS_DOMAIN_ID=32
        shift
        if [[ ${1:-} == --preview ]]; then
            export ROS_DOMAIN_ID=114
            shift
        fi
        exec python3 "$script_dir/align_inspection_table.py" "$@"
        ;;
    validation)
        run_capture capture_validation
        ;;
    solve|publish)
        docker exec -it "$container_name" bash -c '
            source /opt/ros/humble/setup.bash && source install/local_setup.bash || exit 1
            session_dir="$PWD/calibration_runs/$NERO_CALIBRATION_SESSION"
            if [[ $1 == solve ]]; then
                exec ros2 run nero_g2_calibration solve --session "$session_dir"
            fi
            exec ros2 run nero_g2_calibration publish_calibration --ros-args \
                -p calibration_file:="$session_dir/calibration.json" -p camera_link_frame:=d435_link
        ' calibration "$1"
        ;;
    *)
        printf '%s\n' "Usage: $0 preview | live [session_name] | driver | camera | moveit | collector [session_name] | viewer | detect | capture | validation | solve | publish | preview-align | moveit-align | align-target [--preview] [--execute]" >&2
        exit 2
        ;;
esac
