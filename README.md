# 상자 적재 · NERO, 회전 검사대, Panda

투입구 네 칸에서 물체를 구분하고, 검사와 적재 과정에서 같은 물체 ID를 추적하는 협동로봇설계 프로젝트입니다.
이 저장소는 개발 폴더에서 선별한 공개 배포본입니다.

**검사 PC와 Panda PC는 Ubuntu 22.04의 ROS 2 Humble에서 직접 실행합니다.** [parcel_link.zip](docs/통신/parcel_link.zip)을 풀고 [README.md](pc_link/README.md)에서 각 PC의 주소와 명령을 확인하세요. 팀원용 파일에는 Docker 실행기가 들어 있지 않습니다.

## 통신만 먼저 확인하기

`pc_link`가 보이는 폴더에서 실행합니다. 로컬 주소와 임시 DB를 사용하므로 다른 PC나 로봇이 필요 없습니다.

```bash
source /opt/ros/humble/setup.bash
python3 -B pc_link/test_humble.py
```

| 단계 | 동작 |
|---|---|
| NERO → 검사 PC | 공급 네 칸의 확정 ID와 규격·실측 치수를 한 묶음으로 저장 |
| 검사 PC → Panda PC | 확정 라벨 N·H·F를 ID로 연결하고, 검사 완료 순서로 크기·라벨·판 번호를 한 건씩 전달 |
| Panda PC | SQLite에 저장 후 확인 응답. `show --panda`로 ID별 최신 결과를 조회하고 정정 이력도 보존 |

2026-12-16 한 노트북에서 세 IP를 분리해 검사 순서 변경, 중복 재전송, 충돌, 수신기 재시작, 보류 건 제외와 정정 이력을 검증했습니다. [verification.json](docs/통신/verification.json)에 세 DB의 행 수와 무결성 결과가 있습니다. 실제 세 PC의 유선 통신, 카메라 판정과 로봇 동작은 현장 확인이 남았습니다. 인증과 암호화를 별도로 구현하지 않아 신뢰하는 실습망 전용입니다.

## 개발자용 추가 검증

```bash
python3 -B pc_link/test_parcel_link.py
python3 -B pc_link/test_grid_link.py
IMAGE=cobot-humble:local bash pc_link/test_lan.sh
```

첫 명령은 Python 3.10 이상의 단위 시험 15개입니다. 두 번째는 전체 저장소와 OpenCV·NumPy·SciPy를 사용하는 인식 연동 시험입니다. 마지막 명령만 개발 노트북에서 Docker로 세 PC를 모의합니다. 이때 `IMAGE`에는 `rclpy`, `std_msgs`, `rmw_fastrtps_cpp`가 있는 Ubuntu 22.04 / Humble 이미지를 지정합니다.

## 폴더와 자료

| 위치 | 내용 |
|---|---|
| [pc_link](pc_link/) | ROS 2 IP 송수신, 네 칸 확정값 변환, 수신 SQLite, 재현 시험 |
| [inspection_demo](inspection_demo/) | YOLO와 깊이 영상, 위·옆면 구분, 파지 후보, NERO·G2 실험 코드와 설정 양식 |
| [ps_ws](ps_ws/) | 공정 메시지·서비스·액션 및 모의 공정, NERO–D435 보정 패키지 |
| [workcell](workcell/) | 작업 셀·물체·검사대 모델, 버퍼 배치와 팔레트 순서 계산, 라벨 판정 |
| [gazebo_demo](gazebo_demo/) | 분류된 물체를 무작위로 공급하는 Panda·MoveIt 2 적재 시험과 과거 모의 결과 |
| [communication_design](communication_design/) | 공정 구성·순서 설계도. 장비 주소는 설계 예시이며 실제 주소는 현장에서 지정 |
| [nero_inspection_plan.md](nero_inspection_plan.md) | 한 면 촬영, 검사판 인수, 판 번호와 물체 ID 인계 설계 |
| [progress.txt](docs/계획/progress.txt) · [tasks.txt](docs/계획/tasks.txt) | 실측·모의·구현 범위와 다음 시험의 완료 기준 |

## 현장 환경과 배포 범위

통신은 `pc_link`만으로 시험합니다. 독립 ROS 2 JSON 통신 모듈이며 `FeedParcel` 등 장비 동작 액션에 저장 응답을 연결하지 않았습니다. 상세 메시지 형식과 검증 범위는 [README.md](pc_link/README.md)에 있습니다.

현장 스크립트와 시뮬레이션은 원래 설치된 워크스페이스, 외부 메시·SDK, Docker 이미지와 모델에 의존합니다. 배포본의 `/home/operator` 경로와 `SET_*` 문자는 예시입니다. 현장 설정 양식 [field_setup.example.yaml](inspection_demo/field_setup.example.yaml)에는 빈 칸과 설계 예시가 있습니다. 각 장비의 좌표·보정·장치 매핑을 별도로 확인해야 합니다.

원본 영상, 장치 일련번호, 현장 보정 파일과 수신 DB, 학습 가중치, 외부 SDK, 채팅 기록 및 별도 VLA 실험은 제외했습니다. 저장소에 있는 재생 데이터는 네 물체의 측정값을 추린 예제입니다. 별도 라이선스가 있는 자료는 원래 조건을 따릅니다.
