# NERO G2 공급 카메라 보정

NERO와 G2에 장착한 체커보드를 고정 D435 공급 카메라로 관찰하는
eye-to-hand 보정이다. RGB 광학 프레임에서 NERO 베이스로 점을 변환하는
외부 자세를 구한다. 샘플 저장과 계산은 로봇 제어 명령과 독립적으로 실행한다.

## 220 × 170 mm ChArUco 인쇄와 실행

`charuco_25mm_a4_cutline.pdf`는 G2 지지판 외곽 220 × 170 mm와 R3
둥근 모서리에 맞춘 A4 가로 인쇄본이다.

```text
/home/operator/development/projects/cobot_design/택배 적제/cell_model/g2_checkerboard/charuco_25mm_a4_cutline.pdf
```

실제 크기 100%로 인쇄하고 50 mm 눈금과 25 mm 칸 간격을 가로·세로에서
잰 뒤 둥근 재단선을 따라 자른다. 중앙에는 8×6칸, 내부 교차점 7×5,
17.5 mm 크기의 4×4 ArUco 태그가 있다. 지지판 면에 평평하게 붙인다.

새 인쇄본은 아래 수집기 실행 단계에서 ChArUco 모드로 선택한다. 기존 L
표식과는 서로 다른 세션을 사용한다.

## 로봇 없이 인쇄본 인식 시험

D435를 USB로 연결하고 ChArUco 인쇄본을 손에 든다. 먼저 보드 전체를
카메라 정면에서 보여 준 뒤, 천천히 좌우·위아래로 옮겨 보고 거리와
기울기도 바꾼다. 로봇 전원이나 ROS 2 로봇 노드 없이 D435 RGB만 쓴다.

터미널 1에서 카메라를 시작하고 그대로 켜 둔다. 같은 카메라가 이미
이 패키지의 `camera` 명령으로 실행 중이면 해당 터미널을 그대로 쓴다.

```bash
calib=/home/operator/environments/docker/cobot_design/ps_ws/src/nero_g2_calibration/scripts/run_moveit_calibration.sh
"$calib" camera
```

터미널 2에서 영상과 인식 결과를 연다.

```bash
calib=/home/operator/environments/docker/cobot_design/ps_ws/src/nero_g2_calibration/scripts/run_moveit_calibration.sh
"$calib" detect
```

`인식 성공`이 표시되면 화면의 초록 고리와 교차점 개수(최대 35개)를 본다.
최소 12개가 가로·세로 각각 3줄 이상에 걸쳐 검출되면 성공으로 표시한다.
`인식 기준 미달`이면 보드를 가운데로 옮기고 빛 반사와 흔들림을 줄인다.
이 창은 영상에서 보드의 가시성을 보는 시험이다. 실제 보정은 아래
절차에서 CameraInfo와 손목 TF를 함께 사용하고 자세와 오차를 검증한다.

## 장비별 실행과 확인

노트북의 Jazzy에서 NERO 드라이버, RealSense 드라이버, MoveIt/RViz를
실행한다. Humble Docker는 같은 PC의 ROS 도메인 32와 127.0.0.1 UDP로
연결해 보정 샘플을 저장한다. 카메라 창은 RGB를 표시하고 Space를 누르면
수집 서비스에 보정용 한 장을 요청한다.

아래 명령에서 쓸 변수다. **새 터미널을 열 때마다** 첫 줄을 넣는다.

```bash
calib=/home/operator/environments/docker/cobot_design/ps_ws/src/nero_g2_calibration/scripts/run_moveit_calibration.sh
```

1. **터미널 1에서 NERO 드라이버를 실행한다.** 이전 보정 실행기가 있다면
   종료한다. NERO 전원과 CAN 케이블을 확인한다. `can0`이 DOWN일 때
   1 Mbps로 올린 뒤 `candump`에서 실제 프레임을 확인한다. 드라이버는
   관절 피드백을 발행하고 자동 Enable은 꺼져 있다.

   ```bash
   ip -brief link show can0
   # can0이 DOWN일 때만 이 줄을 실행
   sudo ip link set can0 up type can bitrate 1000000
   timeout 3s candump -n 5 can0
   "$calib" driver
   ```

2. **터미널 2에서 D435 드라이버를 실행한다.** D435와 보드 지지판을
   고정한다. G2의 브리지로 죠를 묶은 동안에는 G2를 개폐하지 않는다.
   `RealSense Node Is Up!` 뒤 RGB와 CameraInfo가 발행된다.
   카메라를 바꿨다면 실행 명령 앞에 `NERO_D435_SERIAL=장비번호`를 붙인다.

   ```bash
   "$calib" camera
   ```

3. **터미널 3에서 MoveIt/RViz를 실행한다.** 드라이버의 실측 J1~J7로
   컨트롤러 초기값을 정하고 `robot_state_publisher`가
   `base_link → link7` TF를 발행한다. MoveIt의 `tcp_link`는 공용
   `checkerboard_preview.urdf`에 있는 보드 앞면 중심이다.
   RViz `Views`의 `Checkerboard face`에서 장착 방향을 대조할 수 있다.

   ```bash
   "$calib" moveit
   ```

4. **터미널 4에서 Humble 수집기를 실행한다.** `Calibration session`과
   `Ready to capture`에 나온 실제 저장 위치와 보드 모드를 확인한다.
   기존 L 인쇄본을 쓰는 경우 기본 `"$calib" collector`로 연다.
   같은 인쇄본·장착에서 이어 찍을 때는 `collector 기존_세션명`을 쓰고
   그 세션의 보드 모드를 동일하게 지정한다.

   ```bash
   NERO_CALIBRATION_BOARD=charuco "$calib" collector
   ```

5. **터미널 5에서 D435 영상 창을 연다.** 실제 RGB는 터미널 2에서
   시작하고 이 창은 해당 영상을 구독한다.

   ```bash
   "$calib" viewer
   ```

여기까지 연 터미널은 켜 둔다. 터미널 6에서 ROS 확인 명령과 수집
명령을 실행한다. 먼저 자리를 잡은 실제 팔 자세, RViz와 두 토픽의
J1~J7을 대조한다. 영상 시각과 같은 손목 TF가 수집 단계에서 필요하다.

```bash
source /home/operator/environments/ros/ros2_jazzy_ws/nero_env.bash
export ROS_DOMAIN_ID=32 ROS_LOCALHOST_ONLY=0
unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_STATIC_PEERS
export FASTRTPS_DEFAULT_PROFILES_FILE="${calib%/*}/fastdds_udp.xml"
ros2 topic echo --once /feedback/joint_states
ros2 topic echo --once /control/joint_states
timeout 4s ros2 run tf2_ros tf2_echo base_link link7
```

### MoveIt으로 자세를 잡고 촬영한다

RViz 그룹 `arm`, 시작 `<current>`, 속도·가속도 배율 0.1로 가까운
목표를 `Plan`한다. 보드·카메라·브래킷·상판의 실제 간격과 경로를
확인한 뒤 현장 운영자가 팔을 Enable한다. 서비스 응답 `success=True`와
터미널 1의 `All joints enable status is True`를 함께 확인한 후
RViz에서 `Execute`를 누른다. 화면에 표시된 실행 결과는 실측
`/feedback/joint_states`와 실제 팔의 도착·정지로 확인한다.

```bash
ros2 service call /enable_agx_arm std_srvs/srv/SetBool '{data: true}'
```

정지 자세에서 보드와 표식이 보이면 영상 창을 클릭하고 Space를 누른다.
창 하단에서 저장 완료를 확인한다. 보정용은 가운데·가장자리·높이·
두 기울기 축을 바꿔 15~20장, 검증용은 다른 자세에서 3~5장을 저장한다.
기본 계산에 필요한 최소 수량은 보정용 8장과 검증용 3장이다.

```bash
# 영상 창 대신 터미널에서 보정용 촬영
"$calib" capture

# 다른 정지 자세에서 검증용 촬영
"$calib" validation

# 수집을 마친 뒤 결과 계산
"$calib" solve
```

결과는 터미널 4에서 표시한 세션 안의 `calibration.json`에 저장된다.
검증 오차와 공급 구역의 별도 실물 기준점을 대조한 뒤 TF를 적용한다.
발행은 아래 명령이 실행되는 동안 유지된다. 터미널 2의 카메라
드라이버와 터미널 4의 수집 컨테이너도 켜 둔다.

```bash
"$calib" publish
```

같은 ROS 설정을 불러온 별도 터미널에서 연결을 확인한다.

```bash
ros2 run tf2_ros tf2_echo base_link d435_color_optical_frame
```

장비별 명령은 실행한 터미널에서 종료한다. RViz를 닫기 전에는
팔의 정지를 확인한다. MoveIt의 상태 발행기를 닫으면 손목 TF가
멈추므로, 촬영을 이어갈 때는 터미널 3을 다시 연다. 영상 창만
닫았다면 터미널 5에서 `viewer`를 다시 열 수 있다.

`preview`는 도메인 113의 모의 MoveIt이다. 이전 통합 실행의
`live` 진입점도 쓸 수 있다. 장비별 실행 중에는 각 터미널의 로그로
드라이버·TF·수집기의 준비 상태를 바로 확인할 수 있다.

## 준비와 빌드

ROS 2 Humble 터미널에서 아래를 실행한다. 팀의 `cobot-humble:local` 이미지에는
이 패키지의 OpenCV와 ROS 2 의존성이 들어 있다.
실제 공급 카메라와 NERO 실측 TF를 만드는 드라이버는 각 장비 환경에서 준비한다.

```bash
source /opt/ros/humble/setup.bash
cd '/home/operator/environments/docker/cobot_design/ps_ws'
colcon build --symlink-install --packages-select nero_g2_calibration
source install/local_setup.bash
```

Jazzy가 설치된 팀 노트북에서 빌드할 때는 `./run_humble.sh build
--packages-select nero_g2_calibration`을 한 줄로 실행한다. 이 빌드 경로와
기존 mock 실행은 네트워크 격리용이다. 팀 노트북의 Humble 컨테이너에서
이미 실행 중인 Humble 장치의 데이터에 접근하려면 아래처럼 워크스페이스를
열고, 장비와 같은 업무 도메인과 RMW를 사용한다. 서로 다른 PC에서 촬영하면
시계 동기화도 확인한다.

```bash
cd '/home/operator/environments/docker/cobot_design/ps_ws'
docker run --rm -it --network host --user "$(id -u):$(id -g)" \
  --mount "type=bind,source=$PWD,target=/workspaces/ps_ws" \
  -e ROS_DOMAIN_ID -e RMW_IMPLEMENTATION -e ROS_LOG_DIR=/tmp/nero_calibration_logs \
  -w /workspaces/ps_ws --entrypoint /bin/bash cobot-humble:local
source /opt/ros/humble/setup.bash
source install/local_setup.bash
```

## 1. 체커보드와 실측 데이터 확인

- `checkerboard_25mm_a4.pdf`를 실제 크기 100%로 인쇄한다. 50 mm 눈금과 여러
  칸을 자로 잰다. 기본 내부 모서리는 7×5이고 칸 간격은 0.025 m다.
  PDF 왼쪽 위 L 표식을 포함해 보드 전체가 RGB 영상에 나오게 한다.
- 공급 D435의 브래킷과 G2의 보정판을 고정한다. 양쪽 가동부를 브리지로
  묶은 동안에는 G2 개폐를 구동하지 않는다. 보드와 손목 사이의 장착 상태를
  한 세션 동안 유지한다. 카메라나 보드 장착을 바꾸면 새 세션을 연다.
- 화면의 모의 프레임 대신 실제 NERO 피드백으로 생성한 TF를 쓴다. AgileX
  기본 모델은 `base_link`와 `link7`이다. 실제 플랜지 TF나 이름이 다른
  모델은 실행 인자로 선택한다. RGB와 CameraInfo의 프레임·시각이 일치하고,
  해당 시각의 베이스←손목 TF가 들어오는지 확인한다.

```bash
ros2 topic echo /feedback/joint_states --once
ros2 run tf2_ros tf2_echo base_link link7
ros2 topic info /camera/camera/color/image_raw
ros2 topic echo /camera/camera/color/camera_info --once
```

이 프로젝트 인쇄 파일의 위치

```text
/home/operator/development/projects/cobot_design/택배 적제/cell_model/g2_checkerboard/checkerboard_25mm_a4.pdf
```

## 2. 정지 자세마다 촬영

터미널 A에서 캡처 노드를 연다. 같은 세션 경로는 아래 명령을 사용하는
터미널에서도 다시 지정한다. 호스트와 컨테이너에서는 같은 파일을 각자의
작업공간 경로로 연다.

```bash
session_dir="$PWD/calibration_runs/nero_supply_01"
ros2 launch nero_g2_calibration capture.launch.py session_dir:="$session_dir"
```

카메라 또는 NERO의 실제 이름이 다르면 같은 명령에 `image_topic:=...`,
`camera_info_topic:=...`, `base_frame:=...`, `tool_frame:=...`를 넣는다.
기본은 왜곡 보정 전 RGB다. 다른 보드 규격이나 단안 왜곡 보정 영상은
`ros2 run nero_g2_calibration capture --ros-args` 뒤에 필요한 노드 파라미터를
설정한다. 예를 들어 실제 칸 길이가 달라졌으면
`-p square_size_m:=0.02496`으로 넣고 새 세션을 사용한다.

터미널 B에서 보드를 정지시킨 다음 아래 요청을 한 번씩 실행한다. 공급판 중앙,
가장자리와 서로 다른 높이를 포함한다. 두 비평행 축으로 보드를 기울이고,
모서리와 L 표식 전체가 나오게 한다. 보정용 15~20개, 검증용 3~5개를 권장한다.

```bash
ros2 service call /nero_g2_capture/capture std_srvs/srv/Trigger '{}'
ros2 service call /nero_g2_capture/capture_validation std_srvs/srv/Trigger '{}'
```

저장에 성공한 샘플마다 `samples/`에 같은 이름의 PNG와 JSON이 생긴다.
때에 맞는 TF, CameraInfo 또는 모서리·표식을 찾지 못하면 서비스 응답에서
원인을 확인하고 영상과 손목 자세를 다시 확인한다. `capture_validation`으로
저장한 샘플은 보정 계산에서 제외된다.

## 3. 변환 계산과 확인

```bash
session_dir="$PWD/calibration_runs/nero_supply_01"
ros2 run nero_g2_calibration solve --session "$session_dir"
```

`calibration.json`에 `base_to_optical`(광학 점을 NERO 베이스로 바꾸는
변환), `tool_to_board`와 검증 자세별 위치 mm·회전 ° 오차를 저장한다.
검증 태그가 없으면 기본 3개를 빼고 계산한다. 보정 세션은 날짜나 장착별로
구분하고, 결과를 갱신할 때 이전 값을 남기려면 `--output`으로 파일명을 지정한다.

검증 자세의 RMS와 최대 오차는 손목에 고정된 보드 위치의 일관성이다.
실물 집기 전 공급 구역 여러 위치와 높이에서 RGB-D 기준점을 보정된 TCP가
짚은 점과 비교한다. 현장 오차는 그리퍼 여유에 대조한다.

## 4. 검증된 값을 TF로 연결

실물 확인을 마치면 D435 드라이버를 실행한 상태에서 그 TF 트리의 최상위
프레임을 지정한다. 예시의 `camera_link`는 장비 설정에 따라 달라진다.

```bash
ros2 run nero_g2_calibration publish_calibration --ros-args \
  -p calibration_file:="$session_dir/calibration.json" \
  -p camera_link_frame:=camera_link
```

이 노드는 드라이버의 본체→RGB 광학 TF를 이용해 베이스→카메라 본체만
발행한다. 기존 상위 프레임이 있는 카메라 본체는 자동으로 다시 연결하지
않는다. 팀 시뮬레이션 URDF의 임시 카메라 TF와 같은 이름을 쓰는 환경에서는
발행 전 기존 연결을 내려야 한다. 이 프로세스를 띄워 둔 채 실제 광학
프레임으로 `ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame`을
실행해 결과와 대조한다.

## 참고

- [OpenCV eye-to-hand 변환 방향과 모션 조건](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)
- [AgileX ROS 2 실측 피드백과 description](https://github.com/agilexrobotics/agx_arm_ros/blob/ros2/README_EN.md)
- [RealSense ROS 토픽과 광학 프레임](https://github.com/realsenseai/realsense-ros)
