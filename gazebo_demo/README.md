# Gazebo Panda · MoveIt 2 적재 시험

분류가 끝난 물체를 무작위 순서로 공급한다. 설정한 배치가 도착하면
그때의 물체와 적재 상태로 적재 순서와 위치를 결정한다. 처리한 뒤 다음 배치를 공급한다.
Gazebo에 Panda 7축 모델을 올리고,
MoveIt 2가 만든 궤적을 Gazebo ros2_control의 `panda_arm_controller`로 실행한다.
Panda는 수직으로 접근해 물체를 들고, 적재 위치에서 놓은 뒤 물러난다.
카메라와 YOLO 대신 형상과 라벨을 이미 알고 있는 상태로 시작한다.

## 실행

호스트의 기존 Docker 이미지 `cobot-gazebo-audit-ready:20261106`을 사용한다.
검증한 이미지 환경은 Gazebo Classic 11.10.2, ROS 2 Humble, Python 3.10.12다.
이미지에 연결한 임시 컨테이너와 로컬 데이터만 사용한다.

```bash
cd gazebo_demo
bash run_demo.sh --gui
bash run_demo.sh --gui --batch-size 1
bash run_demo.sh --gui --batch-size 3
bash run_demo.sh --gui --limit 1
bash run_demo.sh
bash run_demo.sh --gui --seed 5
bash run_demo.sh --seed 127 --shuffle-labels
bash run_demo.sh --mission challenge --seed 76 --shuffle-labels
```

- 기본 실행은 화면 없이 기본 세트 18개를 시험한다. 이미 분류된 연습 라벨을 유지하고
  매번 새 시드로 공급 순서를 섞는다. 콘솔의 `Arrival seed` 값은 재현할 때 사용한다.
  `--gui`는 데스크톱 터미널에서 실행한다.
  Gazebo 창을 닫으면 컨테이너가 종료된다.
- `--batch-size 1`은 한 개가 도착할 때마다 바로 판단한다. `--batch-size 3`은 세 개가
  모두 도착하면 판단한다. 두 실험 모드에서 기본 18개는 각각 18회와 6회에 나눠 공급된다.
  22개 도전 세트의 3개 모드는 3개씩 7회와 마지막 1개를 공급한다.
  옵션을 생략하면 과제 규격인 4~6개 무작위 배치다.
- `--limit 1`은 물체 한 개의 전체 동작을 짧게 확인한다. 처음에 흡착 플러그인을
  컨테이너 안에서 빌드한다. Panda 메시와 기본 관절 모델은 기존 로컬
  `/home/operator/보관/협동로봇설계_UR5e_2026-11-14/04_ROS작업공간/cobot_ws/src/moveit_resources/panda_description`을 읽기 전용으로 사용한다.
- 같은 시드와 라벨 설정을 쓰면 같은 물체 순서를 재현한다. 이 상태에서 `--batch-size`만
  바꾸면 같은 순서를 묶는 방식이 달라진다. `--arrival-delay 0.8`은
  한 배치 안에서 물체 사이의 도착 간격을 시뮬레이션 시간 0.8초로 바꾼다. 기본 간격은 0.35초다.
  `--shuffle-labels`를 추가하면 공급을 시작하기 전에 라벨도 재배정한다.
  두 경우 모두 물체가 공급될 때 형상과 라벨이 입력에 들어 있다.
- `--mission challenge`는 22개 도전 세트다.
- 결과는 `results/panda_*.json`에 MoveIt 실행 횟수, Gazebo 플랜지 위치 오차,
  놓기 위치, 미적재 물체와 안정성 검사로 남는다. 전체 적재·유지에 성공하면 종료 코드 0,
  미적재나 안정성 실패가 있으면 2다. `--result`로 기록 파일을 따로 지정할 수 있다.
- 1개·3개 모드의 기본 결과 파일에는 각각 `_batch1`, `_batch3`이 붙는다.
- `arrival_events`는 물체가 실제로 생성된 순서와 시간, `batch_decisions`는 그 시점에
  확인한 물체·기존 적재물·선택한 이송 순서를 담는다. `--limit 1`에서는 첫 배치까지만
  공급한 뒤 그 배치의 첫 이송을 실행한다.

## Panda 동작과 파지 모델

- MoveIt 2는 Panda 자체와 작업대·버퍼·적재함 벽의 충돌을 검사한다. OMPL은 접근과
  복귀 경로를, Cartesian 계획은 손끝이 따라가는 선형 접근·상승·이송·하강 경로를 계산한다.
- 손목이 벽에 닿는 놓기 자세는 피한다. 3 mm부터 최대 34 mm까지 놓기 간격 후보를
  검사해 가능한 첫 자세를 선택한다. 기본 미션의 B3에는 18 mm 간격을 사용했다.
- 물체는 145 mm 길이로 모델링한 흡착 도구가 잡는 것으로 가정한다. 잡은 동안에는
  물체의 위치·회전이 실제 Gazebo 손목과 일정한 관계를 유지한다. 파지를 놓으면
  중력과 물체 충돌이 다시 작동한다. 이 구성은 파지력과 이송 중 물체 접촉을 평가하는 모델이 아니다.
- 플랜지 목표와 실제 Gazebo에서 읽은 위치를 비교한다. 로봇의 프로그램이 성공을
  반환했어도 손끝 위치 오차가 8 mm를 넘으면 해당 동작을 실패로 처리한다.
- Gazebo 위치 제어와 이상적인 중력 보상을 사용했다. 사용자 개조 그리퍼와 실물
  Panda의 안전성·토크·사이클 타임은 별도 검증이 필요하다.
- Gazebo Classic 화면에서는 로컬 Panda 모델의 STL 외형을 사용한다.

## 시험 조건과 판정

- 과제 원본 `IC-PBL_기말팀프로젝트.pdf`의 p.5–9를 기준으로 공급대 500×350 mm,
  버퍼 250×250 mm, 적재함 내부 400×300×150 mm, 13종 치수와 4~6개씩의 공급을 구성했다.
  세 작업 영역의 상대 위치는 화면에서 보기 쉽게 단순화했다.
- 공급기는 현재 배치만 적재 로직에 넘긴다. Gazebo에서 전에 놓은 물체의 자세와
  높이를 확인하고, 2 mm보다 크게 밀린 물체는 읽어 온 평면 좌표를 반영한다.
  도착한 물체와 버퍼만으로 다음 이송을 선택한다.
  중량물 H는 바닥에, 취급주의 F 위에는 물체를 놓지 않는다. 원통·육각기둥은 세우고
  수직축 회전만 적용한다.
- 집기 전에 MoveIt으로 접근과 놓기 자세를 확인한다. 첫 후보가 불가능하면 다른 위치와
  손목 각도, 버퍼를 확인한다. 가능한 적재·버퍼 자리가 모두 없으면 미적재로 기록하고
  공급대를 비운다. 이동을 시작한 뒤의 실행 오류는 별도로 기록하고 멈춘다.
- 물체의 질량은 과제의 중량물 600 g과 일반·취급주의 상한 250 g을 사용했다.
  무게중심은 형상 중심, 마찰은 데모용 설정이다.
- Gazebo에서 각 물체가 정착한 뒤 적재함을 약 100 mm 옮긴다. 이동 전후의 실측 좌표로
  벽·높이, 정착 높이와 기울기, H 바닥 접촉과 F 상부 배치를 검사한다.
  가상 안정 판정은 이동량 100±2 mm, 이동 전후 적재함 기준 평면 이동 10 mm 이하,
  목표 적재 높이 차이 5 mm 이하, 기울기 5° 이하를 적용한다.
- 적재 전략은 보이는 배치에 맞춘 탐색이다. Seed마다 빈 자리와 적재 개수가 달라질 수
  있다. JSON의 `unplaced`와 `buffer_transfers`로 미적재와 버퍼 사용을 확인한다.
- `batch_replay_sim_seconds`는 Gazebo에서 실행한 시간이다. 실제 Panda의 처리량은
  개조 그리퍼와 실물 제어 환경에서 다시 측정한다.

## Panda 실행 결과

도착할 때마다 판단하는 현재 방식으로 검증한 결과다.

| 실행 | 배치 크기 | 적재함 이동 뒤 유지 | 세부 결과 |
|---|---|---|---|
| 고정 라벨 시드 5 | 6·4·4·4 | 18/18, 99.27 mm 이동 | [panda_online_base_5_fixed.json](results/panda_online_base_5_fixed.json) |
| 라벨 재배정 시드 127 | 5·5·4·4 | 18/18, 99.27 mm 이동, 버퍼 입·출고 | [panda_online_base_127.json](results/panda_online_base_127.json) |
| 자동 생성 시드, 첫 이송 | 5개 도착 후 중단 | 시험한 1/1, 99.70 mm 이동 | [panda_online_random_smoke.json](results/panda_online_random_smoke.json) |

시드 5는 앞 배치에서 밀린 적재물의 평면 위치를 후속 배치에서 반영했다.
시드 127은 세 번째 배치에서 C4/F를 버퍼에 놓고 네 번째 배치에서 적재했다.
자동 시드 짧은 시험은 첫 배치 이후 물체를 공급하지 않은 상태에서 이송을 마쳤다.

## 1개·3개 무작위 공급 시험

| 실행 | Gazebo 결과 | 세부 기록 |
|---|---|---|
| 1개씩, 고정 라벨 시드 47 | 18회 공급, 18개 적재, 99.74 mm 이동 뒤 16/18 안정성 통과 | [panda_base_47_fixed_batch1.json](results/panda_base_47_fixed_batch1.json) |
| 3개씩, 고정 라벨 시드 47 | 6회 공급, 18개 적재, 99.27 mm 이동 뒤 18/18 안정성 통과 | [panda_base_47_fixed_batch3.json](results/panda_base_47_fixed_batch3.json) |
| 1개씩, 고정 라벨 시드 10 | 17개 적재 후 안정성 통과, C4/F 1개 버퍼에 남음 | [panda_base_10_fixed_batch1.json](results/panda_base_10_fixed_batch1.json) |
| 3개씩, 고정 라벨 시드 5 | 12개 이송 후 적재물 자세 문제로 다섯 번째 배치 판단 중단 | [panda_base_5_fixed_batch3.json](results/panda_base_5_fixed_batch3.json) |

시드 47은 두 모드의 물체 도착 순서와 라벨을 같게 둔 비교다.
1개씩 시험의 두 물체는 이동 중 적재함 기준 약 18.4 mm 밀려 데모의 10 mm 허용 범위를 넘었다.
이 비교는 시드 47에 대한 결과이며 전체 무작위 순서의 성공률은 별도 평가가 필요하다.

## 이전 Panda 기준 시험

| 실행 | 적재함 이동 뒤 유지 | MoveIt 실행 | 세부 결과 |
|---|---|---|---|
| 기본 시드 1 전체 | 18/18, 99.27 mm 이동 | 109개 궤적 | [panda_base_1_fixed.json](results/panda_base_1_fixed.json) |
| 기본 시드 1 첫 물체, GUI | 1/1, 99.72 mm 이동 | 7개 궤적 | [panda_base_1_fixed_limit1.json](results/panda_base_1_fixed_limit1.json) · [panda_moveit_carry.png](results/panda_moveit_carry.png) |
| 도전 시드 76 | 첫 물체 B1/H의 적재함 모서리 놓기 자세에서 충돌 검사로 중지 | 0개 궤적 | [panda_challenge_76.json](results/panda_challenge_76.json) |

이전 기본 시드 1 전체 시험의 Gazebo 플랜지 최대 위치 오차는 1.84 mm였고, 이동 뒤 H/F 규칙 위반은 없었다.
현재 방식의 도전 미션 완주는 확인 전이다.

## 이전 가상 집게 기준

이전 모델은 `bash run_demo.sh --proxy`로 별도 재현할 수 있다.
아래 기록은 적재 계획과 물체 정착만 검증한 자료다.
| 세트 | 배치 크기 | 약 100 mm 이동 후 | 기록 |
|---|---|---|---|
| 기본, 시드 1, 고정 라벨 | 6·6·6 | 18/18 | [base_1_fixed.json](results/base_1_fixed.json) |
| 기본, 시드 7, 라벨 재배정 | 4·6·4·4 | 18/18 | [base_7.json](results/base_7.json) · [base_7_gazebo.png](results/base_7_gazebo.png) |
| 기본, 시드 127, 라벨 재배정 | 5·5·4·4 | 18/18, 버퍼 입·출고 포함 | [base_127.json](results/base_127.json) |
| 도전, 시드 76, 라벨 재배정 | 6·6·4·6 | 21/22, B5 한 개가 버퍼에 남음 | [challenge_76.json](results/challenge_76.json) |

기본 세트가 전부 들어간 시험의 물체 부피 합은 적재함 부피의 43.65%다.
도전 세트는 늦게 들어온 210×100 mm B5의 바닥 자리가 부족했다.

Gazebo 모델의 생성·상태 조회에는 [Humble gazebo_msgs](https://index.ros.org/p/gazebo_msgs/)를,
적재함 이동에는 [GazeboRosPlanarMove](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_plugins/src/gazebo_ros_planar_move.cpp)를 사용한다.
Panda 관절은 [Gazebo ROS 2 Control](https://control.ros.org/humble/doc/gazebo_ros2_control/doc/index.html)로 연결한다.
