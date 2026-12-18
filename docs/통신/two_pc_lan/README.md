# 검사대와 Panda 두 PC로 22개 공정 모의시험하기

검사대 PC에서 NERO 역할을 자동으로 처리한다. NERO PC는 꺼 두어도 된다. Panda PC는 실제 LAN에 연결해 준비·홈 완료·판정 저장·반출·적재 응답을 보낸다. 이 프로그램은 로봇·모터·카메라를 구동하지 않는다.

## 두 PC 준비

동일한 2대용 ZIP을 각 PC의 다운로드 폴더에 풀고 `two_pc_lan` 폴더에서 터미널을 연다. 소스 프로젝트에서는 `~/box-palletizing`에서 같은 명령을 사용한다. 두 PC에 Ubuntu 22.04와 ROS 2 Humble, Fast DDS 및 Python 3.10이 필요하다. 검사대 화면에는 PyQt5가 필요하다. 실행 스크립트가 Humble 환경을 불러온다.

| 담당 | PC 통신용 IPv4 | 화면 |
|---|---|---|
| 검사대 | 192.168.10.12 | 전체 시작 버튼과 세 역할 상태, 공정 기록 |
| Panda | 192.168.10.13 | 터미널의 라벨, 인계, 적재 완료 기록 |

먼저 각 PC에서 `ip -br -4 addr`로 통신용 포트의 주소를 확인한다. `pc_link/stations.json`의 `inspection`과 `panda` 두 주소만 읽는다. `172.16.0.1`은 로봇 제어망에 사용하는 주소다. 검사대 노트북의 PC 통신용 프로필은 `MIO-direct`다. 프로그램은 IP나 네트워크 프로필을 변경하지 않는다.

## 1. Panda PC에서 먼저 실행

```bash
bash pc_link/run_two_pc.sh panda --trial duo01
```

터미널을 열어 둔다. 검사대와 연결되면 `TX APP_READY -> inspection`이 표시된다.

## 2. 검사대 PC에서 실행

```bash
bash pc_link/run_two_pc.sh inspection --trial duo01
```

창에서 **NERO · 로컬 모의**와 **Panda · LAN**의 준비 완료가 표시되면 **전체 시작**을 한 번 누른다. 시작 대기 제한은 기본 120초다. 두 PC에서 동일한 시험명을 쓴다. 다시 실행할 때는 양쪽 모두 새 이름으로 변경한다.

[시작 대기 화면](pair_ready.png) · [자전 중 외부 파지](pair_prepare.png) · [정상 완료 화면](pair_done.png)

창을 사용할 수 없는 경우 검사대 명령 끝에 `--terminal`을 추가하고 `READY` 표시 후 `START`를 입력한다. 창과 터미널 중 하나만 실행한다. 표시 지연을 생략하려면 양쪽 명령에 `--fast`를 추가한다.

## 3. 결과 확인

- 양팔 동시 홈 복귀를 모의하고 검사대 호밍 후 중앙 2번 판을 기준으로 시작한다.
- 첫 준비는 호밍 직후, 이후 21회는 `INDEX_DONE` 직후 `PREPARE_NEXT`로 시작한다. NERO는 360° 자전 중 공용 구역 밖에서 다음 물체를 준비한다. `INPUT_READY`는 정지·판정 저장·퇴피 등 조건이 맞은 후에만 발행한다.
- 하단 L515, 상단·측면 D435i 두 대의 검사 결과는 모의값이다. 고정된 물체 ID와 판정을 사용한다. Panda 터미널에서 H는 HEAVY, N은 NORMAL, F는 FRAGILE이다.
- 22개 투입 후 `FEED_CLOSED`가 표시되고 잔여 검사와 반출이 이어진다. 정상 완료 시 양쪽에 `CYCLE OK 449 events`가 표시된다. 적재 22개, INDEX 23회, SPIN 22회다.
- Panda 응답을 외부에서 받지 못하면 다음 단계로 진행하지 않는다. 시험 중 회신이 12초간 없거나 상태가 다르면 `HOLD`로 중단한다. 두 프로그램을 종료하고 IP·시험명·연결·방화벽의 ROS 2 통신 허용 여부를 점검한다.
- 모의시험 전용 ROS 2 도메인 97, UDPv4, `/parcel/simulation/inspection_panda22/<시험명>/`을 사용한다. 기존 3대용 실행 명령과 섞어 쓰지 않는다. `--timeout`은 기동 대기 제한만 변경한다.

시험 프로그램만 사용할 때는 별도 빌드가 필요 없다. ROS 없이 로컬 동작을 확인하려면 `python3 -B pc_link/test_two_pc_lan.py`를 사용한다. 현장 배선과 로봇 제어기 연결은 별도로 확인한다.
