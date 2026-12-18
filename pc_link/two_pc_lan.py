"""검사대–Panda 2대 전용 22개 LAN 모의시험. 실제 장비와 연결하지 않는다.

Panda PC     python3 -B pc_link/two_pc_lan.py panda --trial duo01
검사대 PC    python3 -B pc_link/two_pc_lan.py inspection --trial duo01

검사 PC가 NERO 응답을 로컬에서 합성한다. Panda 응답은 항상 상대 PC에서 받아야 한다.
"""
import argparse
from collections import deque
import ipaddress
import os
from pathlib import Path
import re
import socket
import sys
import tempfile
from time import monotonic
from uuid import uuid4

from dual_home import INSPECTION
from parcel_link import BAD_DATA, configure
from parcel_store import check, decode, encode, ip
from process_signals import NERO, PANDA
from rehearse_dual_home import (Bus, inspection, log, mock_response, peer,
                                ready_packet, run_cycle)

HERE = Path(__file__).resolve().parent
GROUP = "inspection_panda22"
DOMAIN = 97


def endpoints(config, role):
    """Ignore the operational ROS domain and any NERO address, even if present."""
    check(role in (INSPECTION, PANDA), "검사대와 Panda 역할만 지원합니다.")
    pair = {r: ip(config[r]) for r in (INSPECTION, PANDA)}
    check(pair[INSPECTION] != pair[PANDA], "두 PC의 통신용 IP가 같습니다.")
    for address in pair.values():
        addr = ipaddress.IPv4Address(address)
        check(not addr.is_loopback and addr not in ipaddress.ip_network("172.16.0.0/24"),
              "루프백과 Panda 제어 전용망은 사용할 수 없습니다. PC 간 LAN 주소를 확인하세요.")
    return pair[role], pair[PANDA if role == INSPECTION else INSPECTION]


def check_local(local):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        try:
            sock.bind((local, 0))
        except OSError as exc:
            raise ValueError(f"현재 PC에서 {local} 바인딩 실패. ip -br -4 addr와 "
                             "pc_link/stations.json의 PC 간 LAN 주소를 확인하세요.") from exc


class PairBus(Bus):
    """Only inspection and Panda create ROS endpoints. NERO never has a LAN topic."""
    def __init__(self, node, ros, msg, args):
        super().__init__(node, ros, msg, args, group=GROUP, robots=(PANDA,))
        if self.role == INSPECTION:
            self.local_ready = ready_packet(NERO, self.trial, uuid4().hex, True)
            self.local_queue = deque()

    def send(self, p):
        if self.role != INSPECTION or p["target"] != NERO:
            return super().send(p)
        if p["event"] != "HELLO":
            log("TX", p["event"], "->", NERO)
        response = mock_response(p, self.local_ready)
        # Delay only this local report. Keep polling the remote Panda in the meantime.
        delay = 1.6 * self.delay if p["event"] == "ROBOT_HOME_REQUEST" else 0
        raw = encode(dict(to_session=self.sessions[INSPECTION], packet=response))
        self.local_queue.append((monotonic() + delay, raw))

    def receive(self, deadline):
        if self.role == INSPECTION and self.local_queue and self.local_queue[0][0] <= monotonic():
            _, raw = self.local_queue.popleft()
            self.inbox.append((NERO, raw))
        return super().receive(deadline)


def panda_progress(event):
    name = event["event"]
    if name in ("LABEL_CONFIRMED", "HANDOFF_READY", "PANDA_PLACED"):
        detail = event["evidence"]
        label = detail.get("label") or detail.get("destination") or "인계"
        log(name, event["object_id"], label, "실판", event["plate"])
    elif name in ("FEED_CLOSED", "TABLE_DRAINED"):
        log(name, "22개")


def worker(args, local, remote):
    with tempfile.TemporaryDirectory(prefix="pair22-") as tmp:
        os.environ["ROS_LOG_DIR"] = tmp
        configure(local, remote, DOMAIN, Path(tmp) / "dds.xml")
        import rclpy
        from std_msgs.msg import String

        rclpy.init(args=[])
        node = rclpy.create_node("pair22_sim_" + args.role, enable_rosout=False,
                                 start_parameter_services=False)
        try:
            log(args.role, f"{local} ↔ {remote}", args.trial, "ROS_DOMAIN_ID=97 · NERO 로컬 모의")
            bus = PairBus(node, rclpy, String, args)
            if args.role == PANDA:
                log("검사대 PC의 전체 시작을 기다립니다.")
            run, board = (inspection if args.role == INSPECTION else peer)(bus)
            log(args.role, "HOME_DONE OK")
            run_cycle(bus, run, board, local_nero=True, on_peer_event=panda_progress)
            log("모의시험 완료 · 22개 적재, INDEX 23회, SPIN 22회")
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("role", choices=(INSPECTION, PANDA))
    parser.add_argument("--trial", required=True, help="두 PC가 공유할 새 시험 이름. 예: duo01")
    parser.add_argument("--terminal", action="store_true", help="검사 PC에서 창 대신 터미널로 START 입력")
    parser.add_argument("--timeout", type=int, default=120, help="기동 단계 대기 제한(초), 기본 120")
    parser.add_argument("--fast", action="store_true", help="모의 동작의 화면 표시 지연 생략")
    args = parser.parse_args()
    if args.terminal and args.role != INSPECTION:
        parser.error("--terminal은 검사대 PC 전용입니다. Panda는 기본으로 터미널에서 실행됩니다.")
    check(re.fullmatch("[A-Za-z][A-Za-z0-9_]{0,39}", args.trial),
          "시험명은 영문자로 시작하고 영문·숫자·밑줄을 합해 40자 이하여야 합니다.")
    check(5 <= args.timeout <= 3600, "기동 제한 시간은 5~3600초입니다.")
    args.sim_delay = 0. if args.fast else (1. if args.role == INSPECTION else 2.5)
    args.home_only, args.unavailable = False, None
    local, remote = endpoints(decode((HERE / "stations.json").read_text(encoding="utf-8")), args.role)
    check_local(local)
    if args.role == INSPECTION and not args.terminal:
        from PyQt5.QtWidgets import QApplication
        from dual_home_panel import Panel

        app = QApplication([sys.argv[0]])
        cmd = ["-B", str(Path(__file__).resolve()), *sys.argv[1:], "--terminal"]
        panel = Panel(lan=True, trial=args.trial, pair_command=cmd)
        panel.setWindowTitle(f"검사대 {local} ↔ Panda {remote}  ·  NERO 로컬 모의")
        panel.show()
        rc = app.exec_()
        return 1 if panel.failed else rc
    worker(args, local, remote)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except ModuleNotFoundError as exc:
        sys.exit(f"[SIM] HOLD · {exc}. ROS 2 Humble 환경과 설치 패키지를 확인하세요.")
    except (*BAD_DATA, OSError, RuntimeError, KeyboardInterrupt) as exc:
        reasons = {
            "startup timeout or shutdown": "기동 응답이 없습니다. 상대 PC의 실행 상태·시험명·IP를 확인하세요.",
            "HOLD: simulation missing a peer confirmation": "Panda PC의 회신이 없어 모의시험을 중단했습니다.",
            "HOLD: coordinator unavailable": "검사대 PC의 응답이 없어 모의시험을 중단했습니다.",
            "timeout in READY": "시작 대기 시간이 지났습니다. 양쪽을 새 시험명으로 다시 실행하세요.",
        }
        sys.exit(f"[SIM] HOLD · {reasons.get(str(exc), str(exc).removeprefix('HOLD: '))}")
