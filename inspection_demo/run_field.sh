#!/usr/bin/env bash
# One terminal per device/service. No hardware is exposed to the setup or test commands.
set -eo pipefail
dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
workspace=/home/operator/environments/docker/cobot_design/ps_ws
vendor=/home/operator/environments/ros/ros2_jazzy_ws/src/agx_arm_ros
archive=/home/operator/보관/development_environments/docker/ros2_ws
cell='/home/operator/development/projects/cobot_design/택배 적제'
image=nero-inspection-field:humble
mode=${1:-help}
shift || true
case "$mode" in
    help|-h|--help)
        echo 'run_field.sh setup | setup-shape | shape-camera | shape-center [--headless] [--frames N] | shape-hover [--shape B|C|H] [--preview|--preview-move|--grasp-target] | shape-grasp-plan [--help] | check | cad-origin | camera | camera-view | driver [CAN] | g2 CAN | nero-g2 NERO_CAN G2_CAN | g2-view [--live] | wrist-check CAN | wrist-plan CAN --stroke-mm N [--rviz] | perception | moveit [--rviz] | measure [--view] [--reference-mm X Y Z] [--reference-yaw-deg A] | hover [--execute] | transfer --execute | enable-arm | disable-arm | test'
        echo 'wrist-check CAN [--seconds N] [--query-g2 [--motor-id ID] [--feedback-id ID]]'
        echo 'build-g2 · 하드웨어 없이 통합용 G2 드라이버 빌드 및 검사'
        echo 'nero-g2-moveit NERO_CAN G2_CAN [--pickup-tips] · G2 실측 개도 + NERO 실물 MoveIt RViz와 G2 제어판'
        echo 'g2-sample --count N · 읽기 전용, 다음 G2 최종 명령 직후 부하 표본과 중앙값 출력'
        echo 'g2-plot · G2 부하와 팁 간격 실시간 그래프. ROS 수신 전용'
        echo 'g2-trial · 지름 63 mm 원기둥, NERO 수신 전용 + G2 수동 1회 측정'
        echo 'test-g2-trial · CAN이 없는 격리 환경에서 G2 시험 창 검사'
        echo 'slot-camera-tf · field_setup.yaml에서 선택한 보정으로 공급 D435와 NERO 기준 좌표 연결'
        echo 'slot-pick A|B [--calibration JSON] [--execute [--grip-test]] · 연장 팁으로 선택한 자리의 물체 중심에 접근'
        echo 'side-entry A|B [--calibration JSON] [--panel] [--hover-only] · --hover-only는 현재 개도로 상공까지만 이동. 기본은 옆면까지 하강'
        echo 'g2, nero-g2, nero-g2-moveit 선택 옵션: --sdk-can VCAN --motor-id ID --feedback-id ID (G2 전용 CAN에서 이미 설정된 주소 사용)'
        echo 'side-entry station [--panel] · 빈 그리퍼로 검사대 중심 위 정렬. 기본 계획 전용, --panel은 검토 후 수동 실행'
        echo 'one-cycle A|B [--execute] · 기동·상태 확인, --execute는 현장에서 정지한 빈 받침과 작업 구역 확인 후 한 개만 이송'
        echo 'one-cycle object --panel [--ready|--hold-above] · 기본은 열린 팁 접근, --ready는 준비 자세 계획, --hold-above는 파지 후 검사대 상공 정지'
        echo 'test-cycle [--station] · 실물과 분리된 MoveIt 모의 시험. 기본은 한 개 이송, --station은 빈손 정렬'
        echo 'supply-grid [--headless] [--frames N] · D435 네 자리 배치와 물체 치수 표시 전용'
        echo 'supply-depth · D435 깊이와 YOLO 윤곽 비교. 1~4 칸 선택, E 경계·흑백·원본 전환, Q 종료'
        echo 'test-supply-grid [--observed] · 격리 MoveIt에서 네 자리 접근과 하강만 계획. --observed는 관측 JSON 한 건을 표준 입력으로 읽음'
        exit ;;
    build-g2)
        mkdir -p "$dir/build"
        exec docker run --rm --init --network none --user "$(id -u):$(id -g)" \
            -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 \
            -v "$archive:/workspaces/ros2_ws:ro" -v "$dir/build:/output" \
            --entrypoint /bin/bash "$image" -ec '
                source /opt/ros/humble/setup.bash
                sdk=/workspaces/ros2_ws/vendor/airbot_hardware_sysroot/usr/lib/cmake/airbot_hardware
                cmake -S /workspaces/ros2_ws/src/airbot_gripper_control -B /tmp/g2 \
                    -Dairbot_hardware_DIR="$sdk" -DBUILD_TESTING=ON -DCMAKE_INSTALL_PREFIX=/tmp/install
                cmake --build /tmp/g2 -j2
                /tmp/g2/test_guard
                staged=$(mktemp /output/gripper_node.XXXXXX)
                install -m755 /tmp/g2/gripper_node "$staged"
                mv -f "$staged" /output/gripper_node
            ' ;;
    wrist-check)
        exec /home/operator/environments/python/nero/bin/python -B "$dir/wrist_can_check.py" "$@" ;;
    setup-shape)
        exec docker build -t nero-shape-center:humble - < "$dir/shape_center.Dockerfile" ;;
    shape-center|supply-grid|supply-depth) image=nero-shape-center:humble; network=host ;;
    shape-hover|shape-camera)
        source /home/operator/environments/ros/ros2_jazzy_ws/nero_env.bash
        export ROS_DOMAIN_ID=32 ROS_LOCALHOST_ONLY=0 PYTHONDONTWRITEBYTECODE=1
        unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_STATIC_PEERS
        export FASTRTPS_DEFAULT_PROFILES_FILE="$workspace/src/nero_g2_calibration/scripts/fastdds_udp.xml"
        if [[ $mode == shape-camera ]]; then
            rs_share=/home/operator/environments/ros/realsense_ws/install
            source "$rs_share/realsense2_camera_msgs/share/realsense2_camera_msgs/local_setup.bash"
            source "$rs_share/realsense2_camera/share/realsense2_camera/local_setup.bash"
            serial=$(python3 -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["camera_serial"])' "$dir/field_setup.yaml")
            exec ros2 launch realsense2_camera rs_launch.py camera_namespace:=nero_supply camera_name:=d435 \
                "serial_no:=_$serial" enable_color:=true enable_depth:=true enable_sync:=true \
                align_depth.enable:=true rgb_camera.color_profile:=640,480,15 depth_module.depth_profile:=640,480,15
        fi
        exec python3 -u "$dir/shape_hover.py" "$@" ;;
    setup)
        context=$(mktemp -d)
        trap 'rm -rf -- "$context"' EXIT
        sdk=/home/operator/environments/python/nero/lib/python3.12/site-packages
        mkdir "$context/python" "$context/vendor"
        cp -r "$sdk/pyAgxArm" "$sdk/can" /usr/lib/python3/dist-packages/{wrapt,typing_extensions.py,packaging} "$context/python/"
        find "$context/python" -type d -name __pycache__ -prune -exec rm -r -- {} +
        find "$context/python" -name '*.so' -delete
        cp -r "$vendor/src/agx_arm_msgs" "$vendor/src/agx_arm_ctrl" "$context/vendor/"
        git -c advice.detachedHead=false clone --quiet --depth 1 --branch 0.2.0 \
            https://github.com/PickNikRobotics/topic_based_ros2_control.git "$context/vendor/topic_based_ros2_control"
        [[ $(git -C "$context/vendor/topic_based_ros2_control" rev-parse HEAD) == 37a98e652818ac4b884786558a2f3c0373415c16 ]]
        rm -rf -- "$context/vendor/topic_based_ros2_control/.git"
        cp "$vendor/src/agx_arm_moveit/scripts/agx_arm_control_gate" "$context/control_gate"
        docker build --network none -t "$image" -f "$dir/field.Dockerfile" "$context"
        exit ;;
    g2-view)
        network=none
        if [[ ${1:-} == --live ]]; then network=host; fi ;;
    one-cycle|g2-trial)
        if [[ $mode == g2-trial ]]; then
            [[ $# == 0 ]] || { echo 'g2-trial에는 추가 인수를 지정하지 마세요.' >&2; exit 2; }
        else
            [[ ((${1:-} == A || ${1:-} == B) && ($# == 1 || ($# == 2 && $2 == --execute))) ||
                (${1:-} == object && ${2:-} == --panel && ($# == 2 || ($# == 3 && ($3 == --hold-above || $3 == --ready)))) ]] || {
                echo 'one-cycle A|B [--execute] 또는 one-cycle object --panel [--ready|--hold-above]' >&2; exit 2; }
        fi
        network=host
        # Match physical buses even when USB enumeration changes.
        arm=; jaw=
        for dev in /sys/class/net/can*; do
            [[ -r "$dev/device/../serial" ]] || continue
            case "$(<"$dev/device/../serial")" in
                SET_NERO_CAN_USB_SERIAL) arm=${dev##*/} ;;
                SET_G2_CAN_USB_SERIAL) jaw=${dev##*/} ;;
            esac
        done
        for dev in "$arm" "$jaw"; do
            [[ -n $dev ]] && ip -brief link show "$dev" | grep -qw UP &&
                ip -details link show "$dev" | grep -Eq 'bitrate 1000000 ' || {
                    echo 'NERO·G2 USB 일련번호 및 CAN UP 1 Mbit/s 확인 필요' >&2; exit 1; }
        done
        printf 'NERO %s · G2 %s\n' "$arm" "$jaw"
        # Startup never arms the robot. Only the check invocation can start
        # missing services. Execution cannot wait for a later power-on.
        if [[ $mode == g2-trial ]]; then
            set -- "$arm" "$jaw"
        elif [[ $# == 1 || $1 == object ]]; then
            start_cell_service() {
                local unit="nero-review-$1"; shift
                if systemctl --user is-active --quiet "$unit.service"; then return; fi
                systemd-run --user --collect --unit="$unit" --working-directory="$dir" \
                    --property=KillSignal=SIGINT --property=TimeoutStopSec=25s \
                    --setenv=DISPLAY --setenv=XAUTHORITY "$dir/run_field.sh" "$@"
            }
            start_cell_service camera shape-camera
            start_cell_service tf slot-camera-tf
            if [[ $1 == object ]]; then
                start_cell_service vision shape-center --object-only
            else
                start_cell_service vision shape-center --roi 143 118 368 272
            fi
            start_cell_service drivers nero-g2-moveit "$arm" "$jaw" --pickup-tips
        fi ;;
    check|test|test-cycle|test-supply-grid|test-g2-trial|cad-origin) network=none ;;
    camera|camera-view|driver|g2|nero-g2|nero-g2-moveit|wrist-plan|perception|moveit|measure|hover|transfer|enable-arm|disable-arm|shape-grasp-plan|slot-pick|slot-camera-tf|side-entry|g2-sample|g2-plot) network=host ;;
    *) echo "Unknown command: $mode" >&2; exit 2 ;;
esac
if ! docker image inspect "$image" >/dev/null 2>&1; then
    build_mode=setup
    if [[ $image == nero-shape-center:humble ]]; then build_mode=setup-shape; fi
    echo "먼저 $dir/run_field.sh $build_mode 을 실행하세요." >&2; exit 1
fi
opts=(--rm --init -i --network "$network" -w "$dir" --user "$(id -u):$(id -g)"
    -e PYTHONDONTWRITEBYTECODE=1 -e ROS_DOMAIN_ID=32 -e ROS_LOCALHOST_ONLY=0
    -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_LOG_DIR=/tmp/field-ros-log
    -e "FASTRTPS_DEFAULT_PROFILES_FILE=/workspaces/ps_ws/src/nero_g2_calibration/scripts/fastdds_udp.xml"
    -v "$dir:$dir:ro")
if [[ $image == nero-shape-center:humble ]]; then
    profile=src/nero_g2_calibration/scripts/fastdds_udp.xml
    opts+=(-v "$workspace/$profile:/workspaces/ps_ws/$profile:ro" -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=1)
    if [[ $mode == supply-grid || $mode == supply-depth ]]; then
        calibration_path=$(python3 -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["calibration_file"])' "$dir/field_setup.yaml")
        [[ -f $calibration_path && $calibration_path == /* ]] || { echo 'D435 보정 파일을 확인하세요.' >&2; exit 2; }
        opts+=(-v "$calibration_path:$calibration_path:ro")
        font=/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc
        if [[ -r $font ]]; then opts+=(-v "$font:$font:ro"); fi
    fi
else
    opts+=(-v "$workspace:/workspaces/ps_ws:ro" -v "$workspace/calibration_runs:$workspace/calibration_runs:ro"
        -v "$vendor:$vendor:ro" -v "$cell:$cell:ro"
        -v "$cell:/home/operator/courses/택배 적제:ro"
        -v "$archive:/workspaces/ros2_ws:ro"
        -v "$archive/rosbackup/airbot-20260921-164232/workspaces/airbot_ws/src/airbot_description:$archive/rosbackup/airbot-20260921-164232/workspaces/airbot_ws/src/airbot_description:ro")
fi
case "$mode" in
    cad-origin|perception|measure|hover|transfer|shape-grasp-plan|slot-pick|slot-camera-tf|side-entry|one-cycle)
        calibration_path=$(python3 -c 'import sys, yaml; print(yaml.safe_load(open(sys.argv[1]))["calibration_file"] or "")' "$dir/field_setup.yaml")
        if [[ $calibration_path == /* && -f $calibration_path && $calibration_path != "$workspace/calibration_runs/"* ]]; then
            opts+=(-v "$calibration_path:$calibration_path:ro")
        fi ;;
esac
if [[ $mode == slot-camera-tf ]]; then
    [[ $# == 0 && $calibration_path == /* && -f $calibration_path ]] || {
        echo 'slot-camera-tf · field_setup.yaml의 calibration_file에 보정 JSON 절대 경로를 먼저 지정하세요.' >&2
        exit 2
    }
    set -- "$calibration_path"
fi
if [[ $mode == shape-grasp-plan || $mode == slot-pick || $mode == side-entry ]]; then
    plan_args=()
    while (( $# )); do
        case "$1" in
            --calibration|--calibration=*)
                if [[ $1 == --calibration ]]; then
                    shift
                    [[ $# -gt 0 ]] || { echo '--calibration에 JSON 경로가 필요합니다.' >&2; exit 2; }
                    selected=$1
                else
                    selected=${1#--calibration=}
                fi
                selected=$(realpath -e -- "$selected")
                opts+=(-v "$selected:/tmp/grasp-calibration.json:ro")
                plan_args+=(--calibration /tmp/grasp-calibration.json) ;;
            *) plan_args+=("$1") ;;
        esac
        shift
    done
    set -- "${plan_args[@]}"
fi
if [[ -t 0 && -t 1 ]]; then opts+=(-t); fi
if [[ $network == none ]]; then
    opts+=(-e ROS_DOMAIN_ID=119)
else
    case "$mode" in
        g2-trial)
            mkdir -p "$dir/../log"
            opts+=(--name nero-field-g2 -v "$dir/../log:/trial-results") ;;
        transfer|hover|slot-pick|side-entry|one-cycle) opts+=(--name nero-field-motion) ;;
        camera|driver|g2|g2-plot|nero-g2|nero-g2-moveit|wrist-plan|moveit|perception|shape-center|supply-grid|supply-depth|slot-camera-tf)
            opts+=(--name "nero-field-$mode") ;;
    esac
fi
gui=false
case "$mode" in
    g2|g2-view|nero-g2|nero-g2-moveit|camera-view) gui=true ;;
    side-entry|one-cycle|g2-trial|g2-plot)
        opts+=(-e LIBGL_ALWAYS_SOFTWARE=1)
        font=/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc
        if [[ -r $font ]]; then opts+=(-v "$font:/usr/local/share/fonts/NotoSansCJK-Regular.ttc:ro"); fi
        if [[ $mode == g2-trial || $mode == g2-plot ]]; then gui=true; fi
        if [[ $mode == g2-plot ]]; then opts+=(-e G2_PLOT_POSITION); fi
        for arg in "$@"; do [[ $arg != --panel ]] || gui=true; done ;;
    shape-center|supply-grid|supply-depth)
        gui=true
        for arg in "$@"; do [[ $arg != --headless ]] || gui=false; done ;;
    moveit|wrist-plan|measure)
        for arg in "$@"; do
            if [[ $arg == --rviz || $arg == --view ]]; then gui=true; fi
        done ;;
esac
if [[ $gui == true ]]; then
    [[ -n ${DISPLAY:-} && -d /tmp/.X11-unix ]] || { echo '데스크톱 터미널에서 실행하세요.' >&2; exit 2; }
    opts+=(-e DISPLAY -e "XAUTHLOCALHOSTNAME=$(hostname)" -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
    auth=${XAUTHORITY:-$HOME/.Xauthority}
    if [[ -f $auth ]]; then opts+=(-v "$auth:/tmp/field.xauth:ro" -e XAUTHORITY=/tmp/field.xauth); fi
fi
if [[ $mode == camera ]]; then
    opts+=(-v /dev/bus/usb:/dev/bus/usb --device-cgroup-rule 'c 189:* rmw' -v /run/udev:/run/udev:ro)
    for node in /dev/video* /dev/media* /dev/hidraw*; do
        [[ ! -c "$node" ]] || opts+=(--device "$node")
    done
    for gid in $(id -G); do opts+=(--group-add "$gid"); done
fi
if [[ $image == nero-shape-center:humble ]]; then
    entry=shape_center.py
    if [[ $mode == supply-grid ]]; then entry=supply_grid.py; fi
    if [[ $mode == supply-depth ]]; then entry=supply_depth.py; fi
    exec docker run "${opts[@]}" --entrypoint /bin/bash "$image" -c '
        source /opt/ros/humble/setup.bash
        exec python3 -u "$@"
    ' "$mode" "$entry" "$@"
fi
exec docker run "${opts[@]}" --entrypoint /bin/bash "$image" -c '
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    source /opt/nero/install/local_setup.bash
    source /workspaces/ps_ws/install/local_setup.bash
    source /workspaces/ros2_ws/install/airbot_gripper_control/share/airbot_gripper_control/local_setup.bash
    if [[ $1 == test-supply-grid ]]; then
        shift
        exec python3 -u test_supply_grid.py "$@"
    fi
    if [[ $1 == g2-plot ]]; then
        exec python3 -u g2_plot.py
    fi
    if [[ $1 == g2-trial ]]; then
        shift
        exec python3 -u g2_trial.py "$@"
    fi
    if [[ $1 == test-g2-trial ]]; then
        export QT_QPA_PLATFORM=offscreen
        exec python3 -u test_g2_trial.py
    fi
    if [[ $1 == one-cycle || $1 == test-cycle ]]; then
        entry=one_cycle.py
        if [[ $1 == test-cycle ]]; then entry=test_cycle.py; fi
        shift
        exec python3 -u "$entry" "$@"
    fi
    if [[ $1 == g2-sample ]]; then
        shift
        exec python3 -u g2_effort.py "$@"
    fi
    if [[ $1 == shape-grasp-plan ]]; then
        shift
        exec python3 -u shape_hover.py --plan-grasp "$@"
    fi
    if [[ $1 == slot-camera-tf ]]; then
        exec ros2 run nero_g2_calibration publish_calibration --ros-args -p "calibration_file:=$2" -p camera_link_frame:=d435_link
    fi
    if [[ $1 == side-entry ]]; then
        shift
        exec python3 -u side_entry.py "$@"
    fi
    if [[ $1 == slot-pick ]]; then
        shift
        exec python3 -u slot_pick.py "$@"
    fi
    exec python3 -u field_runtime.py "$@"
' field "$mode" "$@"
