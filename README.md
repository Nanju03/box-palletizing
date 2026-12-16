# 상자 적재 · NERO, 회전 검사대, Panda

투입구 네 칸에서 물체를 구분하고, 검사와 적재 과정에서 같은 물체 ID를 추적하는 협동로봇설계 프로젝트입니다.
이 저장소는 개발 폴더에서 선별한 비공개 배포본입니다.

**[README.md](pc_link/README.md)에서 양쪽 PC 설정과 시험 순서를 확인하세요.** 통신만 필요한 PC에서는 [parcel_link.zip](docs/통신/parcel_link.zip)을 내려받아 풀면 됩니다. 첫 시험은 기록된 물체 네 개와 가상 검사 결과 한 개를 사용합니다.

## 지금 되는 일

- ROS 2에서 두 IP 사이에 ID, 규격, 높이, 위치, 라벨과 관측값을 주고받습니다. 수신 PC는 한 배치 전체를 SQLite에 저장한 뒤 확인을 돌려줍니다.
- 수신기를 재시작한 뒤 같은 정보를 다시 받아도 중복 저장하지 않습니다. 같은 배치·버전에 내용이 다르면 거절합니다.
- 인식 화면에서 네 칸이 모두 확정될 때 상태를 전송할 수 있습니다. 데이터 통신은 장비 제어와 분리했습니다.

2026-12-16 노트북에서 ROS 2 Humble 두 IP로 재생·모의 입력·회신·중복·충돌·응답 유실·복구를 검증했습니다. 현장 검사 PC의 유선 통신과 촬영, 실물 이송·적재 검증은 남아 있습니다. 신뢰하는 실습망에서 사용하세요.

## 통신 시험 재현

저장소 최상위에서 실행합니다. 첫 시험은 Python 3.10 이상만 필요합니다. 두 번째는 OpenCV, NumPy, SciPy, 세 번째는 Linux Docker 및 로컬 ROS 2 Humble 이미지가 필요합니다.

```bash
python3 -B pc_link/test_parcel_link.py
python3 -B pc_link/test_grid_link.py
IMAGE=cobot-humble:local bash pc_link/test_lan.sh
```

`IMAGE`에는 `rclpy`, `std_msgs`, `rmw_fastrtps_cpp`가 설치된 Humble 이미지를 지정하세요. 격리 시험은 로봇·카메라를 연결하지 않고 임시 네트워크와 별도 수신 DB 두 개를 만듭니다.

[verification.json](docs/통신/verification.json)에 실제 시험 응답, 두 수신 DB의 행 수와 무결성 검사 결과가 있습니다.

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
