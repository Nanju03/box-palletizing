# NERO → 검사 PC → Panda PC

**Ubuntu 22.04에 ROS 2 Humble이 설치된 검사 PC와 Panda PC에서는 Docker, 빌드, 추가 ROS 패키지 생성이 필요 없습니다.** 두 PC 모두 같은 버전의 [parcel_link.zip](https://github.com/gamsaon/box-palletizing/raw/refs/heads/main/docs/통신/parcel_link.zip)을 풉니다. 카메라나 로봇을 켜지 않고 시험할 수 있습니다.

| PC | 예시 유선 IPv4 | 하는 일 |
|---|---|---|
| NERO 노트북 | 192.168.10.11 | 공급한 물체의 ID·규격·측정값 전송 |
| 검사 PC | 192.168.10.12 | 네 물체를 저장하고, 검사가 끝난 순서로 ID별 치수와 확정 라벨 전송 |
| Panda PC | 192.168.10.13 | 한 건씩 수신·저장하고 검사 PC에 저장 확인 응답 |

`stored`는 수신 PC의 SQLite 저장이 끝났다는 뜻입니다. 실제 촬영, 판 인수, 팔 퇴피와 로봇 동작은 별도입니다. 이 프로그램은 제어 명령을 보내지 않습니다.

## 1. 각 PC 준비

압축을 푼 뒤 **`pc_link`가 보이는 상위 폴더**에서 터미널을 엽니다. 새 터미널마다 아래 첫 줄을 실행합니다. 각 예시 IP는 `ip` 출력에서 확인한 실제 유선 주소로 바꿉니다. `/24` 같은 접두 길이는 생략합니다.

```bash
source /opt/ros/humble/setup.bash
ip -br -4 addr
python3 -c 'import rclpy, std_msgs, sqlite3'
```

**한 PC에서 먼저 확인하려면** 아래 명령 하나를 실행합니다. 로컬 주소와 도메인 98, 임시 DB를 사용하므로 실습망이나 운영 데이터가 필요 없습니다. 네 행과 `PASS`가 출력되는지 확인합니다.

```bash
python3 -B pc_link/test_humble.py
```

## 2. 세 PC를 연결하는 첫 시험

### ① Panda PC · 터미널 1

검사 PC가 보낸 결과만 받습니다. `READY`가 뜨면 창을 열어 둡니다.

```bash
python3 -B pc_link/parcel_link.py receive --panda \
  --local-ip 192.168.10.13 --peer-ip 192.168.10.12
```

### ② 검사 PC · 터미널 1

NERO가 보낸 물체 정보를 받습니다. `READY`를 확인하고 이 창도 유지합니다.

```bash
python3 -B pc_link/parcel_link.py receive \
  --local-ip 192.168.10.12 --peer-ip 192.168.10.11
```

### ③ NERO 노트북

첫 시험에서는 저장된 측정값 네 건을 재생합니다. Humble이 설치된 환경에서 실행합니다.

```bash
python3 -B pc_link/parcel_link.py send \
  --local-ip 192.168.10.11 --peer-ip 192.168.10.12 \
  --batch demo-001 --replay pc_link/supply_four.json
```

### ④ 검사 PC · 터미널 2

같은 사용자 계정에서 수신한 배치를 확인합니다. 예제 파일의 가상 판정 네 건을 공급 순서와 다르게 보냅니다. 프로그램이 ID를 기준으로 검사 PC의 공급 DB에서 크기를 찾습니다.

```bash
python3 -B pc_link/parcel_link.py show --batch demo-001
python3 -B pc_link/parcel_link.py forward \
  --local-ip 192.168.10.12 --peer-ip 192.168.10.13 \
  --batch demo-001 --decision pc_link/inspection_results.json
```

### ⑤ Panda PC · 터미널 2

```bash
python3 -B pc_link/parcel_link.py show --panda --batch demo-001
```

첫 시험에서 예상하는 값입니다. 분류 결과와 판 번호는 시험을 위해 지정했습니다. 검사판 세 개가 순서대로 재사용되는 예시입니다.

| ID | 규격 | 공급 실측 치수 (mm) | 라벨 |
|---|---|---|---|
| OBJ_004 | H1 | 52.7 × 68.5 | F · FRAGILE · 취급주의 |
| OBJ_002 | B3 | 54.1 × 58.0 × 72.4 | H · HEAVY · 중량물 |
| OBJ_001 | B1 | 41.6 × 43.7 × 69.0 | N · NORMAL · 일반 |
| OBJ_003 | C4 | 79.7 × 45.5 | N · NORMAL · 일반 |

두 수신기는 Ctrl+C로 종료합니다. 데이터는 각 PC에 남습니다. 같은 배치에 같은 예제를 다시 보내면 `duplicate`가 표시됩니다.

## 3. 실제 검사 결과를 한 개씩 보내기

검사 PC에서는 ②의 수신기를 유지합니다. 아래 명령의 `run-001`을 실제 공급 배치로, `OBJ_001`을 검사 중인 물체 ID로 바꿉니다. `--plate`는 실제 물리 받침 번호를 알 때만 지정합니다. 현재 정지 위치와 물리 판 번호는 구분합니다.

**직접 확정한 라벨 보내기**

```bash
python3 -B pc_link/parcel_link.py forward \
  --local-ip 192.168.10.12 --peer-ip 192.168.10.13 \
  --batch run-001 --id OBJ_001 --label F --plate 2
```

**검사 프로그램의 판정 받아 보내기**

`--decision -`는 표준 입력으로 한 줄에 JSON 한 건을 받습니다. 아래 예시는 한 건을 보냅니다. 실제 연결에서는 `printf` 부분을 검사 프로그램의 출력으로 바꿉니다. 프로그램이 한 건씩 출력할 때마다 줄바꿈과 버퍼 비우기를 수행하세요.

```bash
printf '%s\n' '{"batch":"run-001","id":"OBJ_001","plate":2,"status":"confirmed","label":"F"}' | \
python3 -B pc_link/parcel_link.py forward \
  --local-ip 192.168.10.12 --peer-ip 192.168.10.13 \
  --batch run-001 --decision -
```

- `label_decision.py`가 출력하는 `label`, `status`, `reason`을 그대로 사용할 수 있습니다. ID가 없는 단건 판정은 명령에 `--id OBJ_001`을 추가합니다. 여러 물체를 연속 처리할 때는 각 JSON에 해당 ID를 넣습니다.
- `confirmed` 결과만 전송합니다. `hold`와 `retry`는 건너뜁니다. 모두 보류된 입력은 성공으로 표시하지 않습니다. 잘못된 ID·배치·라벨 또는 송신 오류가 있으면 중단합니다. 앞서 상대 PC에 저장된 건은 유지됩니다.
- 기본적으로 현재 검사 PC가 받은 해당 배치의 최신 네 칸 기록을 봅니다. 공급 기록이 갱신됐다면 `--source-revision`으로 원래 공급 버전을 선택합니다. 여러 공급 장치가 있거나 수신·송신 인터페이스가 다르면 `--source-ip`로 원래 공급 IP를 지정합니다.
- 같은 물체의 판정을 정정할 때는 같은 공급 기록을 선택하고 `--revision 2`처럼 검사 버전만 올립니다. 판 번호도 다시 넣습니다. 새 물체 묶음에는 새 배치명을 사용합니다.
- `--decision`에 파일을 주면 JSON 한 건 또는 배열을 순차 처리합니다. 매번 저장 확인을 기다린 다음 나머지 결과를 보냅니다. 저장 응답을 못 받으면 원문·배치·버전을 유지한 채 재시도합니다.

### Panda 담당자가 읽을 값

`show --panda`의 각 출력 줄은 한 물체입니다. 배치와 판정 버전은 `batch`, `revision`에, 아래 값은 `objects[0]`에 들어 있습니다. 수신 터미널의 실시간 요약에는 같은 값이 `object`에 표시됩니다.

| 필드 | 의미 |
|---|---|
| `id`, `type` | 공급 개체 번호와 팀 규격. 같은 규격의 물체도 ID별로 관리 |
| `size_mm` | 상자는 두 수평 변과 수직 변, 원기둥은 지름과 축 길이, 육각기둥은 대변 간격과 축 길이 |
| `size_source`, `nominal_mm` | `measured`이면 공급 시점 실측값. `catalogue`이면 실측이 없어 규격값 사용. `nominal_mm`에는 항상 팀 규격을 저장하며 상자는 오름차순 세 변 |
| `label_code`, `label`, `status` | N·H·F와 NORMAL·HEAVY·FRAGILE, 판정 상태 confirmed |
| `location` | PLATE_1, PLATE_2, PLATE_3 또는 미지정 시 null |
| `source` | 공급 원문의 종류, 버전, SHA-256과 공급 당시 자세. 과거 재생은 `kind=replay`, 네 칸 확정 입력은 `kind=grid` |

공급 후 물체를 세우거나 회전할 수 있어 검사대의 현재 `height`와 `pose`는 `null`입니다. 누운 기둥의 두 번째 치수는 축 길이입니다. 파지·적재 전에 현재 판과 자세를 따로 확인합니다.

- 검사 PC의 기본 DB는 `$HOME/palletizing_data/inbox.sqlite3`, Panda PC의 기본 DB는 `$HOME/palletizing_data/panda.sqlite3`입니다. `--db`로 바꿨다면 수신과 조회에 같은 파일을 씁니다. `forward --db`는 검사 PC가 받은 원본 DB를 읽습니다.
- Panda PC의 `latest_results` 뷰는 송신 IP·수신 IP·배치·물체 ID별 가장 최근 결과를 보여 줍니다. `inspection_results` 테이블에는 수정 이력도 남습니다. `size_mm` 열은 JSON 배열입니다. 재생 자료는 `source_kind`로 구분할 수 있습니다.
- `python3 -B pc_link/parcel_link.py show --panda --batch run-001 --all-revisions`로 수정 이력 전체를 봅니다.
- 검사 PC에서 Panda PC로 보내는 ROS 토픽은 `/parcel/inspection_v1/from_192_168_10_12/to_192_168_10_13/snapshot`과 끝부분이 `receipt`인 저장 응답입니다. 별도 자동 동작을 연결하려면 저장 이력에서 재생 입력과 중복을 구분해야 합니다.

## 4. NERO 담당자용 실시간 입력

기존 비전 환경에서만 사용합니다. 공급 카메라·보정·인식 모델이 준비된 노트북에서 기존 `supply-grid` 화면을 중복 실행하지 않도록 합니다. 이 명령은 한 배치를 위해 새 화면과 송신기를 함께 시작합니다. 전송 시험 때는 2절의 재생 예제를 먼저 사용합니다.

```bash
set -o pipefail
./inspection_demo/run_field.sh supply-grid | \
  python3 -B pc_link/parcel_link.py watch --local-ip 192.168.10.11 --peer-ip 192.168.10.12 --batch run-001
```

네 칸이 모두 확정된 경우에만 묶어 보냅니다. 이후 같은 확정값이 반복되면 생략합니다. 한 칸을 다시 확정하면 네 칸의 최신 상태를 묶어 보냅니다. 전체 초기화로 새 물체를 투입할 때에는 송신기를 종료하고 새 `--batch`를 부여합니다. 새 배치에서 같은 물체 번호가 다시 생길 수 있으므로 배치와 ID를 함께 봅니다.

- `send --grid FILE`은 확정된 화면 JSON 한 건을 검사합니다. `--replay`는 과거 기록 전용이며 저장할 때 `kind=replay`로 표시합니다. 파일명 `-`는 표준 입력입니다.
- `send --file FILE`은 공통 필드 6개를 가진 JSON 객체 한 건 또는 1–6개 목록을 보냅니다. `inspection_reply.json`의 위치와 라벨은 예시입니다. 팀의 검사 프로그램에서 확정한 값으로 교체합니다.
- 공급용 `send`와 `watch`는 **배치 전체 상태**를 전송합니다. `--revision`은 1부터 시작합니다. 같은 배치를 수정할 때는 숫자를 올리고 유지할 물체를 모두 포함합니다. `watch`는 네 칸의 가장 최근 확정 시각(ns)을 사용합니다. 같은 방향·배치에서 수동 번호와 시각 번호를 혼용하지 않습니다.

### 공급 시점 데이터와 판정 의미

| 필드 | 의미 |
|---|---|
| `id`, `type` | 개체 번호와 규격 코드. B1–B6 직육면체, C1–C4 원기둥, H1–H3 육각기둥, 미확정 UNKNOWN |
| `height` | 현재 수직인 변의 팀 규격 높이(mm). 결정할 수 없으면 `null` |
| `pose` | 작업 셀 중심 기준 밑면 중심 x·y·z(mm)와 반시계 yaw(°). 네 칸 자동 전송은 공통 좌표 변환 확인 전이라 `null` |
| `location`, `label` | 공급은 TABLE과 UNKNOWN. 검사 결과는 예를 들어 PLATE_1과 NORMAL, HEAVY, FRAGILE 중 하나 |
| `observation` | 인식 기록과 자동 전송에 추가하는 관측값. 칸, 확정 시각, 자세, 측정 방식, 상태, NERO `base_link` 기준 `xy_mm`와 파지축 단위벡터 `axis_base`를 보관 |

`dims_mm` 순서는 상자의 두 수평 변·높이, 원기둥의 지름·축 길이, 육각기둥의 대변 간격·축 길이입니다. 누운 기둥의 실측 높이는 첫 번째 값입니다. `observation.height_mm`는 해당 방향의 실측 높이입니다. 윤곽 추정이면 `status=estimated`로 표시하고 두 실측 필드를 비웁니다. 파지축을 공통 좌표의 yaw로 사용하지 않습니다.

## 5. 수신 데이터 보관과 장애 확인

일반 `receive`의 기본 파일은 `$HOME/palletizing_data/inbox.sqlite3`입니다. `receive --panda`는 별도 파일을 씁니다. 실행 중에는 같은 폴더의 SQLite 보조 파일을 유지합니다.

- `deliveries`에 수신 시각(UTC), IP, 배치, 버전, 종류, SHA-256, 원문을 보관합니다. `objects`에는 물체별 행과 전체 데이터가 들어갑니다. `latest_objects`는 송신 IP·수신 IP·배치별 최신 전송에 포함된 물체를 조회하는 뷰입니다.
- `stored`는 전체 기록 완료, `duplicate`는 같은 키와 같은 내용이 이미 저장됨을 뜻합니다. 일부 물체에서 오류가 나면 해당 전송 전체를 취소합니다.
- `conflict`는 같은 키에 다른 내용이 도착한 경우입니다. `stale`은 이미 더 높은 버전이 있는 경우입니다. `invalid`는 형식 오류, `storage_error`는 저장 실패입니다.
- 기본 10초 동안 0.5초마다 재전송합니다. `no matching receipt`는 저장 여부가 불명확하다는 뜻입니다. 수신기와 `show`부터 확인하고 같은 원문·배치·버전으로 다시 보냅니다. 아예 다른 IP로 전환하면 저장 키가 바뀝니다.
- `--local-ip`는 자기 유선 주소, `--peer-ip`는 상대 주소입니다. 둘 다 생략하면 이 PC 안에서만 시험합니다. 양쪽 모두 `--domain 49`가 기본입니다. 주소 방향, 도메인 일치, 양방향 UDP 통신과 방화벽 정책을 확인합니다. 신뢰하는 실습망에서 사용합니다. 자체 암호화와 상대 인증은 구현하지 않았습니다.

두 경로의 통신 형식은 ROS 2 `std_msgs/msg/String` 안의 JSON v1입니다. `RELIABLE`, `VOLATILE`, 깊이 16을 사용합니다. 공급 토픽은 `/parcel/data_v1/from_192_168_10_11/to_192_168_10_12/snapshot`과 끝을 `receipt`로 바꾼 저장 응답입니다. 역방향은 주소를 바꿉니다. 프로그램은 프로세스 안에서 Fast DDS의 [인터페이스 지정](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/transport/whitelist.html), [초기 상대 주소](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/discovery/simple.html), [멀티캐스트 비활성화](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/transport/disabling_multicast.html) 설정을 만듭니다. `FeedParcel`과 촬영·투입 완료 처리는 이 통신 모듈에 연결하지 않았습니다.

## 6. 검사 PC에서 NERO로 회신하기

기존의 양방향 시험을 계속할 때 사용합니다. NERO에서 아래 수신기를 먼저 실행합니다.

```bash
python3 -B pc_link/parcel_link.py receive --local-ip 192.168.10.11 --peer-ip 192.168.10.12
```

검사 PC에서 다음 명령으로 가상 결과 한 건을 돌려보냅니다.

```bash
python3 -B pc_link/parcel_link.py send --local-ip 192.168.10.12 --peer-ip 192.168.10.11 \
  --batch demo-001 --file pc_link/inspection_reply.json
```

## 7. 검증 범위

2026-12-16 노트북에서 Ubuntu 22.04.5 LTS와 ROS 2 Humble의 세 환경을 분리해 확인했습니다. 팀원용 ZIP은 Python으로 직접 실행합니다.

| 시험 | 결과 |
|---|---|
| `python3 -B pc_link/test_parcel_link.py` | 단위 시험 15개 통과. 원문 손상, 치수 검증, 보류·미등록 ID, 중복·버전 충돌, 수정 이력 포함 |
| `python3 -B pc_link/test_humble.py` | 한 PC의 로컬 주소에서 NERO → 검사 → Panda 네 물체 전달, 재전송, 수신기 종료 후 조회 통과 |
| 세 IP 시험 | 172.19.0.2 → 172.19.0.3 → 172.19.0.4. 네 ID를 다른 순서로 판정. Panda 수신기 재시작, 중복·충돌, 판정 한 건 정정 후 최신 4건과 이력 5건 확인. 세 DB 무결성 통과 |
| 전체 저장소 추가 시험 | `test_grid_link.py`로 13종 30자세를 합성 입력. 같은 규격 네 개의 ID와 미확정 차단 확인 |
| 배포판 혼합 | Jazzy와 Humble의 이전 두 IP 시험에서 버퍼 경고가 발생해 공정 통신 시험은 양쪽 Humble을 사용합니다. |

실제 검사 PC·Panda PC 사이의 유선망, 실시간 카메라 판정과 실물 동작은 현장 확인이 남았습니다. 예제 파일은 실제 라벨 인식 결과와 구분하세요.

개발자용 전체 저장소에는 한 노트북에서 세 IP를 가상으로 구성하는 `test_lan.sh`와 NERO 노트북의 Humble 환경을 위한 `run_humble.sh`도 있습니다. NERO 노트북에서만 필요할 경우 위 명령의 `python3 -B pc_link/parcel_link.py` 부분을 `bash pc_link/run_humble.sh`로 바꿉니다. 검사 PC·Panda PC에는 ZIP만 전달하세요.
