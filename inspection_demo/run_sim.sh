#!/usr/bin/env bash
# Run the NERO one-box demo on ROS 2 Humble in an isolated Gazebo Classic container.
set -eo pipefail
demo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
if [[ ${1:-} != --inside ]]; then
    gui=false
    options=()
    for arg in "$@"; do
        case "$arg" in
            --gui) gui=true ;;
            --manual-align|--check-model) options+=("$arg") ;;
            -h|--help) echo "Usage: $0 [--gui] [--manual-align] | --check-model"; exit 0 ;;
            *) echo "Unknown option: $arg" >&2; exit 2 ;;
        esac
    done
    display_args=()
    if [[ $gui == true ]]; then
        [[ -n ${DISPLAY:-} && -d /tmp/.X11-unix ]] || { echo 'Gazebo 창은 데스크톱 터미널에서 열어 주세요.' >&2; exit 2; }
        display_args+=(-e "DISPLAY=$DISPLAY" -e "XAUTHLOCALHOSTNAME=$(hostname)"
            -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
        authority="${XAUTHORITY:-$HOME/.Xauthority}"
        if [[ -f "$authority" ]]; then
            display_args+=(-v "$authority:/tmp/nero_xauth:ro" -e XAUTHORITY=/tmp/nero_xauth)
        fi
        if [[ -t 0 && -t 1 ]]; then display_args+=(-t); fi
    fi
    workspace=/home/operator/environments/docker/cobot_design/ps_ws
    cell='/home/operator/development/projects/cobot_design/택배 적제'
    vendor=/home/operator/environments/ros/ros2_jazzy_ws/src/agx_arm_ros
    g2='/home/operator/보관/development_environments/docker/ros2_ws/rosbackup/airbot-20260921-164232/workspaces/airbot_ws/src/airbot_description'
    source_root="$(dirname -- "$demo_dir")"
    serial_dir="$(python3 -c 'import pathlib,serial;print(pathlib.Path(serial.__file__).parent)')"
    built="$workspace/install/parcel_interfaces/share/parcel_interfaces/srv/MeasureBox.srv"
    if [[ ! -e "$built" && ! -L "$built" ]]; then
        "$workspace/run_humble.sh" build --packages-select parcel_interfaces
    fi
    exec docker run --rm --init -i --network none --shm-size=512m \
        --mount "type=bind,source=$source_root,target=$source_root,readonly" \
        --mount "type=bind,source=$workspace,target=/workspaces/ps_ws,readonly" \
        --mount "type=bind,source=$cell,target=$cell,readonly" \
        --mount "type=bind,source=$cell,target=/home/operator/courses/택배 적제,readonly" \
        --mount "type=bind,source=$vendor,target=$vendor,readonly" \
        --mount "type=bind,source=$g2,target=$g2,readonly" \
        --mount "type=bind,source=$serial_dir,target=/usr/local/lib/python3.10/dist-packages/serial,readonly" \
        -e PYTHONDONTWRITEBYTECODE=1 -e ROS_DOMAIN_ID=116 -e ROS_LOCALHOST_ONLY=1 \
        -e LIBGL_ALWAYS_SOFTWARE=1 "${display_args[@]}" --entrypoint /bin/bash -w "$demo_dir" \
        cobot-gazebo-audit-ready:20261106 "$demo_dir/run_sim.sh" --inside "$gui" "${options[@]}"
fi
gui="$2"
shift 2
source /opt/ros/humble/setup.bash
source /workspaces/ps_ws/install/local_setup.bash
export GAZEBO_MODEL_DATABASE_URI="" GAZEBO_MASTER_URI=http://127.0.0.1:11345
cd -- "$demo_dir"
python3 prepare_sim.py
stage=/tmp/nero_inspection_sim
if [[ ${1:-} == --check-model ]]; then
    check_urdf "$stage/simulation.urdf"
    check_urdf "$stage/planning.urdf"
    exit
fi
cmake -S ../gazebo_demo/panda_moveit/grasp -B "$stage/grasp" > "$stage/build.log" 2>&1 &&
    cmake --build "$stage/grasp" -j2 >> "$stage/build.log" 2>&1 || { cat "$stage/build.log"; exit 1; }
export GAZEBO_PLUGIN_PATH="$stage/grasp:${GAZEBO_PLUGIN_PATH:-}"
pids=()
cleanup() {
    for pid in "${pids[@]}"; do kill "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT TERM
if [[ $gui == false ]]; then
    export DISPLAY=:87
    Xvfb "$DISPLAY" -screen 0 1024x768x24 > "$stage/display.log" 2>&1 &
    pids+=("$!")
    for attempt in {1..50}; do [[ -S /tmp/.X11-unix/X87 ]] && break; sleep .1; done
fi
gzserver --verbose -s libgazebo_ros_init.so -s libgazebo_ros_factory.so "$stage/cell.world" > "$stage/gazebo.log" 2>&1 &
pids+=("$!")
if [[ $gui == true ]]; then
    gzclient > "$stage/gui.log" 2>&1 &
    gui_pid=$!
    pids+=("$gui_pid")
fi
ros2 run robot_state_publisher robot_state_publisher --ros-args --params-file "$stage/publisher.yaml" > "$stage/rsp.log" 2>&1 &
pids+=("$!")
ros2 run gazebo_ros spawn_entity.py -entity nero -file "$stage/simulation.urdf" -timeout 45 ||
    { tail -40 "$stage/gazebo.log"; exit 1; }
ros2 run controller_manager spawner joint_state_broadcaster arm_controller g2_controller --controller-manager-timeout 35 --activate-as-group ||
    { tail -45 "$stage/gazebo.log"; exit 1; }
python3 start_moveit.py > "$stage/moveit.log" 2>&1 &
pids+=("$!")
python3 detect_b1.py --ros-args -p use_sim_time:=true > "$stage/vision.log" 2>&1 &
pids+=("$!")
python3 sim_bench.py --ros-args -p use_sim_time:=true > "$stage/bench.log" 2>&1 &
pids+=("$!")
for attempt in {1..60}; do [[ -e "$stage/bench-port" ]] && break; sleep .1; done
ros2 run parcel_interfaces turntable_serial --ros-args -p "port:=$stage/bench-port" > "$stage/serial.log" 2>&1 &
pids+=("$!")
if ! python3 -u one_box.py "$@"; then
    for log in vision bench serial moveit gazebo; do echo "$log.log"; tail -12 "$stage/$log.log"; done
    exit 1
fi
if [[ $gui == true ]]; then
    kill -0 "$gui_pid" || { cat "$stage/gui.log" >&2; exit 1; }
    if [[ -t 0 ]]; then read -r -p '시험 완료. Enter를 누르면 Gazebo를 닫습니다. '; fi
fi
