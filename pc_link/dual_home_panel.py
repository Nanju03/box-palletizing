"""One-button inspection PC panel for the isolated ROS 2 dual-home rehearsal.

Local mode spawns all three simulation roles. LAN mode starts only inspection.
No live mode, device interface, or operational command topic exists here.
"""
import argparse
from datetime import datetime
from pathlib import Path
import sys
from uuid import uuid4

from PyQt5.QtCore import QProcess
from PyQt5.QtWidgets import (QApplication, QFrame, QHBoxLayout, QLabel, QPlainTextEdit,
                             QPushButton, QVBoxLayout, QWidget)


class Panel(QWidget):
    def __init__(self, lan=False, trial=None, home_only=False, *, pair_command=None):
        super().__init__()
        self.home_only = home_only
        self.pair_command = pair_command
        title = "두 로봇 동시 홈 복귀" if home_only else "동시 홈 복귀와 22개 연속 투입"
        self.setWindowTitle("회전 검사대  ·  " + title + " 모의시험")
        self.resize(860, 560)
        self.lan = lan
        self.trial = trial or "test_" + uuid4().hex[:8]
        self.children_by_role = {}
        self.failed = self.closed = False
        self.setStyleSheet("""
          QWidget {font: 14px 'Noto Sans CJK KR'; color:#17334b; background:#f4f7fa}
          #tag {color:#006d60; font-size:13px; font-weight:700}
          #title {font-size:26px; font-weight:700}
          QFrame#card {background:white; border:1px solid #d5e0e8; border-radius:9px}
          QFrame#card QLabel {background:transparent}
          #stage {font-size:16px; font-weight:600}
          #trace {background:#102c43; color:#daeff5; padding:10px; border-radius:8px;
                  font: 13px 'DejaVu Sans Mono','Noto Sans CJK KR'}
          QPushButton {background:#007661; color:white; border-radius:8px;
                       padding:12px 28px; font-size:16px; font-weight:700}
          QPushButton:hover {background:#005c4a}
          QPushButton:disabled {color:#526e7e; background:#dce6eb}
        """)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(28, 24, 28, 24)
        layout.setSpacing(12)
        mode = "세 PC 유선망" if lan else "한 PC에서 세 역할 실행"
        if pair_command:
            mode = "검사대 ↔ Panda 유선망  ·  NERO 자동 모의"
        layout.addWidget(QLabel(f"모의시험     /     {mode}     /     ROS 2 도메인 97     /     {self.trial}",
                                objectName="tag"))
        layout.addWidget(QLabel(title, objectName="title"))
        layout.addWidget(QLabel("실제 장비는 구동하지 않습니다. 양팔 복귀 후 검사대를 호밍하면 2번 판이 중앙에 오도록 설정한 예시입니다."))
        row = QHBoxLayout()
        self.status = {}
        for key, name, color in (("nero", "NERO", "#a5471c"), ("inspection", "회전 검사대", "#006c61"),
                                 ("panda", "Panda", "#2558a5")):
            card = QFrame(objectName="card")
            group = QVBoxLayout(card)
            group.setContentsMargins(18, 14, 18, 14)
            if pair_command:
                name = {"nero": "NERO  ·  로컬 모의", "panda": "Panda  ·  LAN"}.get(key, name)
            label = QLabel(name)
            label.setStyleSheet(f"color:{color};font-weight:700")
            group.addWidget(label)
            self.status[key] = QLabel("연결 대기")
            self.status[key].setStyleSheet("font-size:20px;font-weight:600")
            group.addWidget(self.status[key])
            row.addWidget(card, 1)
        layout.addLayout(row)
        waiting = "Panda PC의 LAN 연결을 기다립니다." if pair_command else "두 PC의 준비 신호를 기다립니다."
        self.stage = QLabel(waiting, objectName="stage")
        self.stage.setWordWrap(True)
        self.start = QPushButton("전체 시작")
        self.start.setEnabled(False)
        self.start.clicked.connect(self.trigger)
        action = QHBoxLayout()
        action.addWidget(self.stage, 1)
        action.addWidget(self.start)
        layout.addLayout(action)
        self.trace = QPlainTextEdit(objectName="trace", readOnly=True)
        self.trace.setMaximumBlockCount(600)
        self.trace.setMinimumHeight(164)
        layout.addWidget(self.trace, 1)
        for role in (["inspection"] if lan else ["nero", "panda", "inspection"]):
            self.launch(role)

    def launch(self, role):
        child = QProcess(self)
        self.children_by_role[role] = child
        child.setProcessChannelMode(QProcess.MergedChannels)
        child.readyReadStandardOutput.connect(lambda: self.read(role))
        child.finished.connect(lambda code, status: self.finished(role, code))
        child.errorOccurred.connect(lambda _: self.hold(role + " 프로세스를 확인하세요."))
        if self.pair_command:
            child.start(sys.executable, self.pair_command)
            return
        script = str(Path(__file__).with_name("rehearse_dual_home.py"))
        delay = {"nero": 1.6, "panda": 2.5, "inspection": 1.0}[role]
        child.start(sys.executable, ["-B", script, role, "--trial", self.trial,
                                    "--sim-delay", str(delay)] + (["--lan"] if self.lan else [])
                    + (["--home-only"] if self.home_only else []))

    def trigger(self):
        if self.failed or not self.start.isEnabled():
            return
        self.start.setEnabled(False)
        self.stage.setText("이번 실행의 준비 상태를 확인합니다.")
        if self.children_by_role["inspection"].write(b"START\n") != 6:
            self.hold("시작 요청을 보낼 수 없습니다.")

    def read(self, role):
        child = self.children_by_role[role]
        while child.canReadLine():
            line = bytes(child.readLine()).decode("utf-8", "replace").strip()
            if self.closed or self.failed or not line:
                continue
            if role != "inspection" and line.startswith("[SIM]") and "HOLD" not in line:
                continue
            event = line.removeprefix("[SIM] ")
            if event.startswith("READY "):
                event = "READY"
            self.trace.appendPlainText(datetime.now().strftime("%H:%M:%S.%f")[:-3] + "   " + event)
            if not line.startswith("[SIM] "):
                continue
            parts = event.split()
            if event.startswith("HOLD"):
                self.hold(role + "의 모의시험이 중단됐습니다.")
            elif event.startswith("STEP "):
                self.update_cycle(*parts[1:])
            elif event == "READY":
                self.stage.setText("준비 완료 · 전체 시작을 누르세요.")
                self.status["inspection"].setText("정지 대기")
                self.start.setEnabled(True)
            elif event.startswith("RX APP_READY"):
                self.status[parts[-1]].setText("준비 완료")
            elif event.startswith("TX ROBOT_HOME_REQUEST"):
                self.status[parts[-1]].setText("홈 복귀 중")
                self.stage.setText("두 로봇의 홈 도달과 퇴피를 기다립니다.")
            elif event.startswith(("RX NERO_HOME_DONE", "RX PANDA_HOME_DONE")):
                self.status[parts[-1]].setText("홈 도달 · 퇴피")
            elif event.startswith("LOCAL simulated table HOME"):
                self.status["inspection"].setText("호밍 중")
                self.stage.setText("양쪽 완료 확인 · 검사대 호밍을 모의합니다.")

    def update_cycle(self, seq, name, obj, plate, slot):
        nero, table, panda = (self.status[key] for key in ("nero", "inspection", "panda"))
        if name == "PREPARE_NEXT":
            table.setText(f"회차 {seq} · 정지")
            nero.setText("다음 물체 준비")
            self.stage.setText(f"{slot}  ·  외부 준비만 허용합니다. 하단과 투입판 진입은 대기합니다.")
        elif name == "HANDOFF_READY":
            panda.setText(f"{obj} 반출")
        elif name == "PANDA_PLACED":
            panda.setText(f"적재 {int(seq)-1} / 22")
        elif name == "SPIN_START":
            table.setText("360° 자전 검사")
            self.stage.setText(f"{obj} 상단·측면 D435i 촬영 중  ·  검사대 진입 금지")
        elif name == "NERO_PICKED":
            nero.setText(f"{obj} 외부 대기")
            self.stage.setText(f"{slot}  ·  외부 파지 확인. 검사대 진입 허가를 기다립니다.")
        elif name == "SPIN_VERIFIED":
            table.setText("자전 정지 확인")
            self.stage.setText(f"{obj}  ·  판정 저장과 다음 작업 조건을 확인합니다.")
        elif name == "INPUT_READY":
            nero.setText("진입 허가")
            self.stage.setText(f"{obj}  ·  하단 L515 검사 후 투입 위치의 실판 {plate}번에 놓습니다.")
        elif name == "LOAD_ACCEPTED":
            nero.setText(f"투입 {int(seq)+1} / 22")
        elif name == "FEED_CLOSED":
            nero.setText("22개 공급 종료")
            self.stage.setText("추가 투입 없이 남은 검사와 인계를 진행합니다.")
        elif name == "INDEX_REQUEST":
            table.setText("120° 회전")
            self.stage.setText("회전 중  ·  양쪽 진입 금지")
        elif name == "INDEX_DONE":
            table.setText(f"회차 {seq} · 정지")
            if int(seq) >= 22:
                self.stage.setText("새 준비 요청 없이 남은 물체를 처리합니다.")
        elif name == "TABLE_DRAINED":
            table.setText("반출 완료")

    def hold(self, reason):
        if self.closed or self.failed:
            return
        self.failed = True
        self.start.setEnabled(False)
        self.status["inspection"].setText("보류")
        self.stage.setText("HOLD · " + reason)
        for child in self.children_by_role.values():
            if child.state() != QProcess.NotRunning:
                child.terminate()

    def finished(self, role, code):
        self.read(role)
        if code:
            self.hold(role + " 실행 오류 · 아래 기록을 확인하세요.")
        elif not self.failed and not self.closed and all(
                child.state() == QProcess.NotRunning for child in self.children_by_role.values()):
            if self.home_only:
                self.status["inspection"].setText("호밍 완료 · 중앙 2번")
                self.stage.setText("모의시험 완료 · 양쪽 PC가 검사대 홈 완료를 수신했습니다.")
            else:
                self.stage.setText("모의시험 완료 · 22개 적재, 120° 회전 23회, 360° 자전 22회")

    def closeEvent(self, event):
        self.closed = True
        for child in self.children_by_role.values():
            if child.state() != QProcess.NotRunning:
                child.terminate()
                if not child.waitForFinished(1500):
                    child.kill()
                    child.waitForFinished(1000)
        event.accept()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lan", action="store_true", help="inspection simulation on the team LAN")
    parser.add_argument("--home-only", action="store_true", help="stop at HOME_DONE")
    parser.add_argument("--trial", help="common simulation name for all three hosts")
    args = parser.parse_args()
    if args.lan and not args.trial:
        parser.error("--lan requires --trial")
    app = QApplication([sys.argv[0]])
    window = Panel(args.lan, args.trial, args.home_only)
    window.show()
    sys.exit(app.exec_())
