#!/usr/bin/env bash
set -euo pipefail

demo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if [[ ${1:-} == --inside ]]; then
    shift
    gui="$1"
    mode="$2"
    shift 2
    set +u
    source /opt/ros/humble/setup.bash
    set -u
    export GAZEBO_MODEL_DATABASE_URI="" GAZEBO_MASTER_URI=http://127.0.0.1:11345
    export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=45
    export PYTHONPATH="/demo:${PYTHONPATH:-}"
    pids=()
    cleanup() {
        if [[ -f /tmp/panda_robot_state_publisher.pid ]]; then
            pids+=("$(cat /tmp/panda_robot_state_publisher.pid)")
        fi
        (( ${#pids[@]} )) || return 0
        kill "${pids[@]}" 2>/dev/null || true
        for ((step = 0; step < 20; ++step)); do
            if ! kill -0 "${pids[@]}" 2>/dev/null; then
                break
            fi
            sleep 0.1
        done
        kill -KILL "${pids[@]}" 2>/dev/null || true
        wait "${pids[@]}" 2>/dev/null || true
    }
    trap cleanup EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    world=palletizing.world
    if [[ "$mode" == panda ]]; then
        printf '%s\n' 'Panda 물체 파지 플러그인 준비 중…'
        cmake -S panda_moveit/grasp -B /tmp/pallet_grasp_build > /tmp/panda_build.log 2>&1 &&
            cmake --build /tmp/pallet_grasp_build -j2 >> /tmp/panda_build.log 2>&1 || {
            cat /tmp/panda_build.log >&2
            exit 1
        }
        export GAZEBO_PLUGIN_PATH="/tmp/pallet_grasp_build:${GAZEBO_PLUGIN_PATH:-}"
        world=/tmp/panda_palletizing.world
        prepare=(--prepare-world "$world")
        if [[ "$gui" == false ]]; then
            prepare+=(--fast-world)
        fi
        python3 -B panda_moveit/mission.py "${prepare[@]}"
    fi
    gzserver -s libgazebo_ros_init.so -s libgazebo_ros_factory.so "$world" > /tmp/panda_gzserver.log 2>&1 &
    pids+=("$!")
    gui_pid=
    if [[ "$gui" == true ]]; then
        gzclient &
        gui_pid="$!"
        pids+=("$gui_pid")
    fi
    status=0
    if [[ "$mode" == panda ]]; then
        bash panda_moveit/control/start_control.sh || {
            tail -65 /tmp/panda_gzserver.log >&2
            exit 1
        }
        python3 -B -u panda_moveit/moveit/start_moveit.py /tmp/panda_sim.urdf > /tmp/panda_moveit.log 2>&1 &
        pids+=("$!")
        python3 -B -u panda_moveit/mission.py "$@" || status="$?"
        if (( status )); then
            tail -35 /tmp/panda_moveit.log >&2
            tail -18 /tmp/panda_gzserver.log >&2
        fi
    else
        if [[ "$gui" == true ]]; then
            set -- --pace 0.7 "$@"
        fi
        python3 -B -u simulate.py "$@" || status="$?"
    fi
    if [[ -n "$gui_pid" ]]; then
        wait "$gui_pid"
    fi
    exit "$status"
fi

if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    printf '%s\n' '사용법: bash run_demo.sh [--gui] [--batch-size 1|3] [--limit N] [--mission base|challenge] [--seed N] [--shuffle-labels] [--arrival-delay SEC] [--result PATH]' \
        '  --proxy  이전 가상 집게 적재 시험을 실행'
    exit 0
fi

gui=false
mode=panda
docker_options=()
while [[ ${1:-} == --gui || ${1:-} == --proxy ]]; do
    case "$1" in
        --gui) gui=true ;;
        --proxy) mode=proxy ;;
    esac
    shift
done
if [[ "$gui" == true ]]; then
    if [[ -z ${DISPLAY:-} || ! -d /tmp/.X11-unix ]]; then
        printf '%s\n' 'Gazebo 창을 열려면 데스크톱 터미널에서 --gui로 실행하세요.' >&2
        exit 1
    fi
    docker_options+=(-e "DISPLAY=$DISPLAY" -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1)
    docker_options+=(-v /tmp/.X11-unix:/tmp/.X11-unix:ro)
    auth_file="${XAUTHORITY:-$HOME/.Xauthority}"
    if [[ -f "$auth_file" ]]; then
        docker_options+=(-v "$auth_file:/demo_xauthority:ro" -e XAUTHORITY=/demo_xauthority)
    fi
fi
if [[ "$mode" == panda ]]; then
    panda_description="/home/operator/보관/협동로봇설계_UR5e_2026-11-14/04_ROS작업공간/cobot_ws/src/moveit_resources/panda_description"
    if [[ ! -f "$panda_description/urdf/panda.urdf" ]]; then
        printf 'Panda 모델 파일을 찾지 못했습니다: %s/urdf/panda.urdf\n' "$panda_description" >&2
        exit 1
    fi
    docker_options+=(-v "$panda_description:/panda_description:ro")
fi

exec docker run --rm --init --pull=never --network=none \
    --entrypoint /bin/bash --workdir /demo \
    -v "$demo_dir:/demo" "${docker_options[@]}" \
    cobot-gazebo-audit-ready:20261106 run_demo.sh --inside "$gui" "$mode" "$@"
