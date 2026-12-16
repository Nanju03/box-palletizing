# NERO 노트북과 검사 PC의 물체 데이터 송수신

**검사 PC에서 수신을 먼저 켜고, NERO 노트북에서 기록한 물체 네 개를 보냅니다.**
양쪽에서 수신기를 하나씩 켜 두면 검사 PC도 판정 결과를 돌려보낼 수 있습니다.
저장 확인은 상대 PC가 해당 내용을 SQLite에 기록했다는 뜻입니다. 촬영, 판 인수, 로봇 이동은 별도 공정입니다. 이 프로그램은 로봇에 명령을 보내지 않습니다.

## 1. 양쪽 PC 준비

저장소를 내려받거나 `parcel_link.zip`을 풉니다. 아래 명령은 **`pc_link` 폴더가 보이는 상위 폴더**에서 실행합니다. 통신만 사용할 때는 별도 빌드, 카메라, YOLO 모델이 필요 없습니다.

- Linux, Python 3.10 이상, ROS 2 Humble의 `rclpy`, `std_msgs`, `rmw_fastrtps_cpp`가 필요합니다. 시험한 기본 조합은 양쪽 모두 Humble입니다.
- 각 터미널에서 아래 두 방법 중 한 가지로 `parcel_link` 함수를 만듭니다. 터미널을 다시 열면 함수도 다시 정의합니다.
- `ip -br -4 addr`에서 실제 유선 인터페이스에 할당된 주소를 확인합니다. 예시의 `192.168.10.11`은 NERO, `192.168.10.12`는 검사 PC입니다. 주소 끝의 `/24` 등은 빼고 입력합니다. 프로그램은 PC의 IP 설정을 변경하지 않습니다.

**방법 A · ROS 2 Humble이 설치된 PC**

```bash
source /opt/ros/humble/setup.bash
parcel_link() { python3 -B pc_link/parcel_link.py "$@"; }
ip -br -4 addr
```

**방법 B · 이 노트북처럼 Docker에서 Humble을 쓰는 PC**

```bash
export IMAGE=cobot-humble:local
parcel_link() { bash pc_link/run_humble.sh "$@"; }
ip -br -4 addr
```

`IMAGE`에는 해당 PC에 설치된 Humble 이미지 이름을 적습니다. 이 노트북의 로컬 이미지는 ZIP에 포함되지 않습니다.
Docker 실행기는 호스트 네트워크를 사용하며 장치 접근 권한을 요청하지 않습니다. 기본 수신 폴더는 양쪽 모두 `$HOME/palletizing_data`입니다. 시험용 저장 위치를 바꾸려면 방법 A에서는 `receive`, `show`에 같은 `--db` 경로를 넣고 방법 B에서는 두 터미널에 같은 `PARCEL_DATA_DIR`을 지정합니다.

## 2. 두 PC 사이의 첫 시험

**검사 PC · 터미널 1**  `READY`가 보이면 열어 둡니다. 각 PC에서 같은 역할·IP 조합의 수신기는 하나씩만 실행합니다.

```bash
parcel_link receive --local-ip 192.168.10.12 --peer-ip 192.168.10.11
```

**NERO 노트북 · 터미널 1**  검사 결과를 받을 수신기입니다. `READY`가 보이면 열어 둡니다.

```bash
parcel_link receive --local-ip 192.168.10.11 --peer-ip 192.168.10.12
```

**NERO 노트북 · 터미널 2**  기록에서 추린 네 물체를 한 묶음으로 보냅니다.

```bash
parcel_link send --local-ip 192.168.10.11 --peer-ip 192.168.10.12 \
  --batch demo-001 --replay pc_link/supply_four.json
```

**검사 PC · 터미널 2**  수신 내역을 먼저 확인합니다. 가상 판정 예시는 한 개만 회신합니다.

```bash
parcel_link show --batch demo-001
parcel_link send --local-ip 192.168.10.12 --peer-ip 192.168.10.11 \
  --batch demo-001 --file pc_link/inspection_reply.json
```

**NERO 노트북 · 터미널 2**  같은 배치에서 `OBJ_001`, `PLATE_1`, `NORMAL`이 도착했는지 확인합니다.

```bash
parcel_link show --batch demo-001
```

성공하면 송신기에 `stored`와 `count`가 표시됩니다. `show`는 해당 컴퓨터가 받은 이력을 한 줄에 한 건씩 JSON으로 출력합니다. 송신 측 `sha256`과 수신 이력의 같은 값을 비교할 수 있습니다. 수신기는 Ctrl+C로 종료합니다. 이후 같은 DB로 수신을 다시 켤 수 있습니다.

## 3. 실제 네 칸 인식 결과 연결

기존 비전 환경에서만 사용합니다. 공급 카메라·보정·인식 모델이 준비된 노트북에서 기존 `supply-grid` 화면을 중복 실행하지 않도록 합니다. 이 명령은 한 배치를 위해 새 화면과 송신기를 함께 시작합니다. 전송 시험 때는 2절의 재생 예제를 먼저 사용합니다.

```bash
set -o pipefail
./inspection_demo/run_field.sh supply-grid | \
  parcel_link watch --local-ip 192.168.10.11 --peer-ip 192.168.10.12 --batch run-001
```

네 칸이 모두 확정된 경우에만 묶어 보냅니다. 이후 같은 확정값이 반복되면 생략합니다. 한 칸을 다시 확정하면 네 칸의 최신 상태를 묶어 보냅니다. 전체 초기화로 새 물체를 투입할 때에는 송신기를 종료하고 새 `--batch`를 부여합니다. 새 배치에서 같은 물체 번호가 다시 생길 수 있으므로 배치와 ID를 함께 봅니다.

- `send --grid FILE`은 확정된 화면 JSON 한 건을 검사합니다. `--replay`는 과거 기록 전용이며 저장할 때 `kind=replay`로 표시합니다. 파일명 `-`는 표준 입력입니다.
- `send --file FILE`은 공통 필드 6개를 가진 JSON 객체 한 건 또는 1–6개 목록을 보냅니다. `inspection_reply.json`의 위치와 라벨은 예시입니다. 팀의 검사 프로그램에서 확정한 값으로 교체합니다.
- 한 전송은 **해당 방향의 한 배치 전체 상태**입니다. `--revision`은 1부터 시작합니다. 같은 배치를 수정할 때는 숫자를 올리고 유지할 물체를 모두 포함합니다. `watch`는 네 칸의 가장 최근 확정 시각(ns)을 사용합니다. 같은 방향·배치에서 수동 번호와 시각 번호를 혼용하지 않습니다.

## 4. 데이터와 판정 의미

| 필드 | 의미 |
|---|---|
| `id`, `type` | 개체 번호와 규격 코드. B1–B6 직육면체, C1–C4 원기둥, H1–H3 육각기둥, 미확정 UNKNOWN |
| `height` | 현재 수직인 변의 팀 규격 높이(mm). 결정할 수 없으면 `null` |
| `pose` | 작업 셀 중심 기준 밑면 중심 x·y·z(mm)와 반시계 yaw(°). 네 칸 자동 전송은 공통 좌표 변환 확인 전이라 `null` |
| `location`, `label` | 공급은 TABLE과 UNKNOWN. 검사 결과는 예를 들어 PLATE_1과 NORMAL, HEAVY, FRAGILE 중 하나 |
| `observation` | 인식 기록과 자동 전송에 추가하는 관측값. 칸, 확정 시각, 자세, 측정 방식, 상태, NERO `base_link` 기준 `xy_mm`와 파지축 단위벡터 `axis_base`를 보관 |

`dims_mm` 순서는 상자의 두 수평 변·높이, 원기둥의 지름·축 길이, 육각기둥의 대변 간격·축 길이입니다. 누운 기둥의 실측 높이는 첫 번째 값입니다. `observation.height_mm`는 해당 방향의 실측 높이입니다. 윤곽 추정이면 `status=estimated`로 표시하고 두 실측 필드를 비웁니다. 파지축을 공통 좌표의 yaw로 사용하지 않습니다.

## 5. 수신 데이터 보관과 장애 확인

각 PC의 기본 파일은 `$HOME/palletizing_data/inbox.sqlite3`입니다. 실행 중에는 같은 폴더의 SQLite 보조 파일을 유지합니다.

- `deliveries`에 수신 시각(UTC), IP, 배치, 버전, 종류, SHA-256, 원문을 보관합니다. `objects`에는 물체별 행과 전체 데이터가 들어갑니다. `latest_objects`는 송신 IP·수신 IP·배치별 최신 전송에 포함된 물체를 조회하는 뷰입니다.
- `stored`는 전체 기록 완료, `duplicate`는 같은 키와 같은 내용이 이미 저장됨을 뜻합니다. 일부 물체에서 오류가 나면 해당 전송 전체를 취소합니다.
- `conflict`는 같은 키에 다른 내용이 도착한 경우입니다. `stale`은 이미 더 높은 버전이 있는 경우입니다. `invalid`는 형식 오류, `storage_error`는 저장 실패입니다.
- 기본 10초 동안 0.5초마다 재전송합니다. `no matching receipt`는 저장 여부가 불명확하다는 뜻입니다. 수신기와 `show`부터 확인하고 같은 원문·배치·버전으로 다시 보냅니다. 아예 다른 IP로 전환하면 저장 키가 바뀝니다.
- `--local-ip`는 자기 유선 주소, `--peer-ip`는 상대 주소입니다. 둘 다 생략하면 이 PC 안에서만 시험합니다. 양쪽 모두 `--domain 49`가 기본입니다. 주소 방향, 도메인 일치, 양방향 UDP 통신과 방화벽 정책을 확인합니다. 신뢰하는 실습망에서 사용합니다. 자체 암호화와 상대 인증은 구현하지 않았습니다.

통신 형식은 ROS 2 `std_msgs/msg/String` 안의 JSON v1입니다. `RELIABLE`, `VOLATILE`, 깊이 16을 사용합니다. 토픽은 `/parcel/data_v1/from_192_168_10_11/to_192_168_10_12/snapshot`과 끝을 `receipt`로 바꾼 저장 응답입니다. 역방향은 주소를 바꿉니다. 프로그램은 프로세스 안에서 Fast DDS의 [인터페이스 지정](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/transport/whitelist.html), [초기 상대 주소](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/discovery/simple.html), [멀티캐스트 비활성화](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/transport/disabling_multicast.html) 설정을 만듭니다. `FeedParcel`과 촬영·투입 완료 처리는 이 통신 모듈에 연결하지 않았습니다.

## 6. 로컬 검증과 재현

```bash
python3 -B pc_link/test_parcel_link.py
IMAGE=cobot-humble:local bash pc_link/test_lan.sh
```

두 번째 시험은 Linux Docker에 이미 설치된 Humble 이미지가 필요합니다. 격리된 내부망에 컨테이너 2개를 만들고 검사 PC와 공급 PC의 수신 DB를 분리합니다. 첫 출력의 결과 폴더에 시험 DB와 응답 기록을 남기고 컨테이너와 임시망을 종료합니다.

2026-12-16 노트북에서 확인한 결과입니다.

| 시험 | 결과 |
|---|---|
| 입력·저장 단위 시험 9개 | 중복 ID, 잘못된 수치, 이전 버전, 도중 실패 시 전부 취소, 원문 변경 검출 등 통과 |
| Humble 두 IP | 172.19.0.2 → 172.19.0.3에서 기록 재생 4개, 모의 확정 입력 4개를 서로 다른 두 배치로 저장. 반대 방향의 가상 판정 1개 저장 |
| 중단 후 재시도 | 응답이 없으면 송신 실패 상태. 수신기 재시작 후 같은 기록은 duplicate, 내용이 바뀌면 conflict. 양쪽 DB 무결성 검사 통과 |
| 기존 인식 코드 연결 | 전체 저장소의 `python3 -B pc_link/test_grid_link.py`로 13종 30자세를 합성 입력. 같은 규격 네 개의 ID와 미확정 차단 확인. NumPy·SciPy·OpenCV 필요 |
| 배포판 혼합 | Jazzy와 Humble도 4개 전송과 1개 회신을 저장했지만 Humble에서 `sequence size exceeds remaining buffer` 경고 반복. 현장 권장 조합은 Humble 두 대 |

실제 두 PC의 랜선, 실시간 카메라에서 검사 PC까지의 전송, 검사 장비 연동, 로봇 동작은 이 시험 범위에 포함되지 않습니다.
