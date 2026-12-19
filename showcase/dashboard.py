"""Three-station presentation for the inspection PC and the Panda display.

The window has no device or network interface. Only the coordinator can change
a snapshot. The field view is a read-only monitor of the authorized workflow.
"""
from PyQt5.QtCore import QPointF, QRectF, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF, QTextCursor
from PyQt5.QtWidgets import (QFrame, QHBoxLayout, QLabel, QPlainTextEdit,
                             QPushButton, QSizePolicy, QTabWidget, QVBoxLayout, QWidget)


NAVY, TEAL, MUTED = '#15334b', '#007565', '#536f83'
PHASES = {
    'WAIT': ('준비', '#195d8e', '#e3f1fb'),
    'RUN': ('진행 중', TEAL, '#dbf4ed'),
    'DONE': ('완료', TEAL, '#dbf4ed'),
    'HOLD': ('보류', '#8c4000', '#fff0d5'),
    'STOPPED': ('중지', '#a32131', '#fce8ec'),
}
GRADES = {'NORMAL': '일반', 'HEAVY': '중량물', 'FRAGILE': '취급주의',
          'UNKNOWN': '미확정', 'PENDING': '검사 대기', '': '검사 대기'}
MODES = {'local': '로컬 모의 시연', 'lan': 'LAN 모의 시연', 'field': '실물 공정 모니터'}
ROLES = {'inspection': '회전 검사대', 'panda': 'Panda 적층'}
STYLE = """
QWidget {font: 15px "Noto Sans CJK KR"; color:#15334b}
QWidget#dashboard {background:#f1f6fa}
QFrame#card {background:white; border:1px solid #cfdee9; border-radius:13px}
QLabel {background:transparent; border:0}
QLabel#title {font-size:26px; font-weight:700}
QLabel#heading {font-size:19px; font-weight:700}
QLabel#count {font-size:24px; font-weight:700; color:#007565}
QLabel#note {font-size:14px; color:#536f83}
QLabel#peer {font-size:16px; font-weight:700}
QLabel#mode {border-radius:7px; font-weight:700; padding:6px 12px;
             background:#14364f; color:white}
QLabel#mode[field="true"] {background:#873f01}
QLabel#step {font-size:24px; font-weight:700}
QLabel#warning {background:#fff0d5; color:#783700; font-size:16px; font-weight:700;
                border-radius:8px; padding:7px 13px}
QPushButton {background:#007565; color:white; font-size:17px; font-weight:700;
             border:none; border-radius:8px; min-width:120px; min-height:46px; padding:0 10px}
QPushButton:hover {background:#005f52}
QPushButton#stop {background:#ac2536}
QPushButton#stop:hover {background:#92192a}
QPushButton:disabled, QPushButton#stop:disabled {background:#dbe6ed; color:#526d7e}
QTabWidget::pane {border:0; margin-top:7px}
QTabBar::tab {background:#eef4f8; color:#516a7e; padding:5px 15px; border-radius:6px;
              font-weight:700; margin-right:6px}
QTabBar::tab:selected {background:#14364f; color:white}
QPlainTextEdit {background:#132e43; color:#eff9ff; padding:9px; border:0;
                selection-background-color:#007565; border-radius:8px; font-size:14px}
"""


def _label(text='', style='note', *, wrap=False):
    w = QLabel(objectName=style)
    w.setTextFormat(Qt.PlainText)
    w.setText(text)
    w.setWordWrap(wrap)
    return w


def _card():
    box = QFrame(objectName='card')
    layout = QVBoxLayout(box)
    layout.setContentsMargins(17, 13, 17, 13)
    layout.setSpacing(7)
    return box, layout


def _row(parent):
    layout = QHBoxLayout()
    layout.setSpacing(10)
    parent.addLayout(layout)
    return layout


def _text(p, rect, value, size, color=NAVY, bold=False):
    font = QFont('Noto Sans CJK KR')
    font.setPixelSize(int(size))
    font.setBold(bold)
    p.setFont(font)
    p.setPen(QColor(color))
    elided = p.fontMetrics().elidedText(value, Qt.ElideRight, int(rect.width()))
    p.drawText(rect, Qt.AlignCenter, elided)


def _rect(p, rect, fill, radius=7):
    p.setPen(Qt.NoPen)
    p.setBrush(QColor(fill))
    p.drawRoundedRect(rect, radius, radius)


def _package(p, kind):
    """Small shape glyph, in local coordinates above the plate."""
    p.setPen(Qt.NoPen)
    p.setBrush(QColor('#bd6c22'))
    if kind == 'C':
        p.drawEllipse(QRectF(-22, -7, 44, 19))
        p.drawRect(QRectF(-22, -32, 44, 35))
        p.setBrush(QColor('#ffce83'))
        p.drawEllipse(QRectF(-22, -41, 44, 19))
    else:
        points = [(-27, -5), (0, -16), (27, -5), (0, 7)]
        if kind == 'H':
            points = [(-27, -5), (-14, -16), (14, -16), (27, -5), (14, 7), (-14, 7)]
        p.drawPolygon(QPolygonF([QPointF(x, y) for x, y in points]))
        p.drawRect(QRectF(-27, -32, 54, 27))
        p.setBrush(QColor('#e6953e'))
        p.drawPolygon(QPolygonF([QPointF(x, y) for x, y in
                                 [points[0], points[-1], (points[-1][0], -22), (-27, -34)]]))
        p.setBrush(QColor('#ffce83'))
        p.drawPolygon(QPolygonF([QPointF(x, y-27) for x, y in points]))


class Stations(QWidget):
    """Station order never changes. Plate IDs and object IDs follow the snapshot."""

    def __init__(self, field):
        super().__init__()
        self.field = field
        self.setMinimumHeight(184)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.plates = []
        self.current = ''

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        h = self.height()
        pitch = (self.width() + 28) / 3
        w = pitch - 28
        for i, name in enumerate(('1번   투입', '2번   라벨 검사', '3번   인계')):
            p.save()
            p.translate(i * pitch, 0)
            plate = self.plates[i] if i < len(self.plates) else {}
            oid = plate.get('id') or ''
            selected = bool(oid and oid == self.current)
            _rect(p, QRectF(0, 0, w, h), '#dcf5ee' if selected else '#f1f6fa', 10)
            _text(p, QRectF(4, 3, w-8, 34), name, 17, TEAL if selected else NAVY, True)
            number = plate.get('plate')
            _text(p, QRectF(4, 33, w-8, 22), f'실판 {number}' if number else '실판 정보 대기', 14, MUTED)
            p.save()
            p.translate(w/2, h/2+13)
            scale = min(w/130, (h-108)/81, 2.0)
            p.scale(scale, scale)
            for y, color in ((-9, '#9bb6c9'), (-16, '#c9dce9')):
                p.setPen(Qt.NoPen)
                p.setBrush(QColor(color))
                p.drawEllipse(QRectF(-51, y, 102, 37))
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor('#ffffff'), 1.5))
            p.drawEllipse(QRectF(-42, -13, 84, 30))
            if oid:
                _package(p, str(plate.get('type'))[:1])
            p.restore()
            grade = plate.get('label') or ''
            kind = plate.get('type') or '규격 대기'
            empty = '등록 없음' if number else '상태 미확인'
            _text(p, QRectF(4, h-59, w-8, 29), oid or (empty if self.field else '비어 있음'), 17,
                  TEAL if selected else NAVY if oid else MUTED, True)
            if oid:
                _text(p, QRectF(4, h-32, w-8, 24), f'{kind}   ·   {GRADES.get(grade, grade)}', 14)
            if i < 2:
                p.setPen(QPen(QColor('#7796a9'), 2.5, Qt.SolidLine, Qt.RoundCap))
                p.drawLine(QPointF(w+7, h/2), QPointF(w+21, h/2))
                for dy in (-6, 6):
                    p.drawLine(QPointF(w+15, h/2+dy), QPointF(w+21, h/2))
            p.restore()
        p.end()


class BatchStrip(QWidget):
    """The order is fixed. A past item may still be in a buffer."""

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(35)
        self.setMaximumHeight(48)
        self.completed = self.loaded = 0
        self.destinations = None

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        width = (self.width()-10*7-11*2) / 22
        for i in range(22):
            x = (i//2)*(2*width+9) + (i%2)*(width+2)
            rect = QRectF(x, 0, width, self.height())
            color = '#a8ebdb' if i < self.loaded else '#e6eff5'
            if self.destinations is None:
                if i < self.completed:
                    color = TEAL
            else:
                dst = self.destinations.get(f'OBJ_{i+1:03d}')
                if dst:
                    color = TEAL if dst == 'PALLET' else '#ffce83'
            _rect(p, rect, color, 4)
            _text(p, rect, str(i+1), min(15, width*.64), 'white' if color == TEAL else NAVY, True)
        p.end()


class Pallet(QWidget):
    """Display projected stack centers on the rehearsal's 300 x 200 mm pallet."""

    def __init__(self):
        super().__init__()
        self.rows = []
        self.setToolTip('원은 모의 팔레트에서 중심 좌표가 같은 물체를 나타냅니다. 실제 크기와 다릅니다.')

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        _rect(p, QRectF(self.rect()), '#132e43')
        scale = min((w-30)/300, (h-57)/200)
        if scale < .5 or not self.rows:
            _text(p, QRectF(self.rect()), '팔레트 모의 배치 대기' if not self.rows else '창을 넓혀 주세요.',
                  16, 'white')
            return
        x, y = (w-300*scale)/2, (h-200*scale-32)/2
        _rect(p, QRectF(x, y, 300*scale, 200*scale), '#23475d')
        p.setPen(QPen(QColor('#3a5e71'), 1, Qt.DotLine))
        for n in range(1, 6):
            line = x + n*50*scale
            p.drawLine(QPointF(line, y), QPointF(line, y+200*scale))
        for n in range(1, 4):
            line = y + n*50*scale
            p.drawLine(QPointF(x, line), QPointF(x+300*scale, line))
        stacks = {}
        for row in self.rows:
            point = row.get('pose') or {}
            if row.get('location') == 'PALLET' and 'x' in point and 'y' in point:
                center = (598.5-point['y'], 10-point['x'])
                stacks.setdefault(center, []).append(row)
        if not stacks or any(not (0 <= a <= 300 and 0 <= b <= 200) for a, b in stacks):
            _text(p, QRectF(self.rect()), '배치 기록에서 좌표를 확인하세요.', 15, 'white')
            return
        for (a, b), group in stacks.items():
            cx, cy = x+a*scale, y+b*scale
            r = min(36., 22*scale)
            current = self.rows[-1] in group
            top = max(group, key=lambda row: row['pose']['z'])
            p.setPen(Qt.NoPen)
            p.setBrush(QColor('#ffce83' if current else '#a8ebdb'))
            p.drawEllipse(QPointF(cx, cy), r, r)
            _text(p, QRectF(cx-r, cy-.88*r, 2*r, r), top['id'][-2:], min(19, .75*r), NAVY, True)
            _text(p, QRectF(cx-r, cy-.06*r, 2*r, .86*r), f'{len(group)}단', min(14, .59*r))
        _text(p, QRectF(0, h-37, w, 30), '상단 물체 번호  /  단수     ·     노란색은 최근 배치', 14, 'white')
        p.end()


def _placement(row):
    pose = row.get('pose') or {}
    place = row.get('location') or '위치 대기'
    grade = row.get('label', '')
    summary = f"{row.get('id', '')}   {row.get('type', '')}   {GRADES.get(grade, grade)}    →    {place}"
    if all(type(pose.get(k)) in (int, float) for k in ('x', 'y', 'z', 'yaw')):
        summary += f"\nX {pose['x']:g}   Y {pose['y']:g}   Z {pose['z']:g} mm   ·   {pose['yaw']:g}°"
    return summary


class RecordView(QPlainTextEdit):
    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.ensureCursorVisible()


class Dashboard(QWidget):
    start_requested = pyqtSignal()
    stop_requested = pyqtSignal()
    closing = pyqtSignal()

    def __init__(self, mode, role):
        super().__init__(objectName='dashboard')
        if mode not in MODES or role not in ROLES:
            raise ValueError('시연 모드와 화면 역할을 확인하세요.')
        self.mode, self.role = mode, role
        self._closed = self._start_sent = self._stop_sent = False
        self.setWindowTitle(f'{ROLES[role]}   ·   {MODES[mode]}')
        self.resize(1340, 780)
        self.setStyleSheet(STYLE)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(22, 14, 22, 18)
        layout.setSpacing(12)
        header = _row(layout)
        heading = '공정 현황' if mode == 'field' else '자동 적층'
        header.addWidget(_label(f'{heading}    /    {ROLES[role]}', 'title'))
        self.trial = _label()
        self.trial.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        header.addWidget(self.trial, 1)
        badge = _label(MODES[mode] + ('   ·   읽기 전용' if mode == 'field' else '   ·   실물 구동 없음'), 'mode')
        badge.setProperty('field', mode == 'field')
        header.addWidget(badge)
        self._banner_color = None
        self.banner = QFrame(objectName='banner')
        banner = QHBoxLayout(self.banner)
        banner.setContentsMargins(16, 12, 16, 12)
        self.phase = _label('', 'heading')
        banner.addWidget(self.phase)
        status = QVBoxLayout()
        status.setSpacing(3)
        self.step = _label('', 'step', wrap=True)
        self.detail = _label('', 'detail', wrap=True)
        status.addWidget(self.step)
        status.addWidget(self.detail)
        banner.addLayout(status, 1)
        self.start_button = QPushButton('전체 시작')
        self.start_button.setVisible(role == 'inspection' and mode != 'field')
        self.start_button.clicked.connect(self._start)
        self.stop_button = QPushButton('시연 중지', objectName='stop')
        self.stop_button.setVisible(mode != 'field')
        self.stop_button.clicked.connect(self._stop)
        banner.addWidget(self.start_button)
        banner.addWidget(self.stop_button)
        layout.addWidget(self.banner)
        self.warning = _label('', 'warning', wrap=True)
        layout.addWidget(self.warning)
        body = _row(layout)
        left = QVBoxLayout()
        body.addLayout(left, 3)
        card, layout = _card()
        top = _row(layout)
        top.addWidget(_label('회전 검사대', 'heading'), 1)
        self.cycles = _label()
        top.addWidget(self.cycles)
        self.stations = Stations(mode == 'field')
        layout.addWidget(self.stations, 1)
        self.current = _label('', 'peer', wrap=True)
        layout.addWidget(self.current)
        left.addWidget(card, 1)
        card, layout = _card()
        progress = _row(layout)
        progress.addWidget(_label('물체 진행 현황', 'heading'), 1)
        self.loaded = _label()
        progress.addWidget(self.loaded)
        self.completed = _label('', 'count')
        progress.addWidget(self.completed)
        self.strip = BatchStrip()
        layout.addWidget(self.strip)
        self.pair = _label()
        layout.addWidget(self.pair)
        left.addWidget(card)
        right = QVBoxLayout()
        body.addLayout(right, 2)
        card, layout = _card()
        layout.addWidget(_label('연결 상태', 'heading'))
        self.peers = {}
        for code, name in (('nero', 'NERO'), ('inspection', '검사대'), ('panda', 'Panda')):
            row = _row(layout)
            label = _label(name, 'peer')
            label.setMinimumWidth(85)
            row.addWidget(label)
            self.peers[code] = _label('', 'detail', wrap=True)
            row.addWidget(self.peers[code], 1)
        right.addWidget(card)
        card, layout = _card()
        self.tabs = QTabWidget()
        self.log = RecordView(readOnly=True)
        self.placements = RecordView(readOnly=True)
        self.tabs.addTab(self.log, '진행 기록')
        self.tabs.addTab(self.placements, '배치 기록' if mode == 'field' else '모의 배치')
        self.pallet = None
        if mode != 'field':
            self.pallet = Pallet()
            self.tabs.addTab(self.pallet, '팔레트')
            if role == 'panda':
                self.tabs.setCurrentWidget(self.pallet)
        layout.addWidget(self.tabs, 1)
        right.addWidget(card, 1)
        self.render({})

    def _start(self):
        if self.start_button.isEnabled() and not self._start_sent:
            self._start_sent = True
            self.start_button.setEnabled(False)
            self.start_requested.emit()

    def _stop(self):
        if self.stop_button.isEnabled() and not self._stop_sent:
            self._stop_sent = True
            self.stop_button.setEnabled(False)
            self.stop_requested.emit()

    def closeEvent(self, event):
        if not self._closed:
            self._closed = True
            self.closing.emit()
        super().closeEvent(event)

    @staticmethod
    def _append_view(widget, text):
        if widget.toPlainText() != text:
            widget.setPlainText(text)
            widget.moveCursor(QTextCursor.End)

    def render(self, state, *args, **kwargs):
        if not isinstance(state, dict):
            return super().render(state, *args, **kwargs)
        phase = state.get('phase', 'WAIT')
        field = self.mode == 'field'
        name, color, background = PHASES.get(phase, PHASES['HOLD'])
        self.phase.setText(name)
        if self._banner_color != color:
            self.phase.setStyleSheet(f'color:{color}; padding-right:12px')
            self.banner.setStyleSheet(f'QFrame#banner {{background:{background}; border-radius:12px}}')
            self._banner_color = color
        self.trial.setText('   ' + (state.get('trial') or ''))
        self.trial.setToolTip(self.trial.text().strip())
        self.step.setText(state.get('step') or '연결 확인 중')
        self.detail.setText(state.get('detail') or ('기존 검사대 프로그램의 인계 기록을 표시합니다.' if field else '모의 공정을 준비합니다.'))
        self.start_button.setEnabled(self.role == 'inspection' and not field and phase == 'WAIT'
                                     and state.get('ready') is True and not self._start_sent)
        self.stop_button.setEnabled(not field and phase == 'RUN' and not self._stop_sent)
        message = state.get('message') or ''
        if field:
            message = message or 'NERO 이송 제어 연동 대기   ·   이 화면을 닫아도 실물 공정은 멈추지 않습니다.'
        self.warning.setText(message)
        self.warning.setVisible(bool(message))
        spin_name = '자전 펄스 완료' if field else '360° 자전'
        self.cycles.setText(f"120° 이송   {state.get('indexes', 0)}회       {spin_name}   {state.get('spins', 0)}회")
        self.stations.plates = state.get('plates', [])
        self.stations.current = state.get('item') or ''
        self.stations.update()
        self.current.setText('현재 물체    ' + (self.stations.current or '—'))
        loaded, done = state.get('loaded', 0), state.get('completed', 0)
        rows = state.get('placements') or []
        self.strip.destinations = {r['id']: r['location'] for r in rows} if field else None
        self.strip.loaded, self.strip.completed = loaded, done
        self.strip.update()
        progress = f'인계 처리   {len(rows)}       팔레트' if field else '적층'
        self.loaded.setText(f'투입   {loaded} / 22       {progress}')
        self.completed.setText(f'{done} / 22')
        batch, zone = state.get('pair'), state.get('zone')
        if batch and zone in (2, 4):
            supply = f'공급 출처    {batch} / 11 묶음   ·   {zone}번 칸'
        elif field:
            supply = '인계 기록 기준   ·   실판의 물체 유무는 현장에서 확인하세요.'
        else:
            supply = '공급 순서    ② → ④   ·   두 개씩 11묶음'
        self.pair.setText(supply)
        peers = state.get('peers', {})
        for code, label in self.peers.items():
            label.setText(peers.get(code) or ('이송 제어 연동 대기' if field and code == 'nero' else '연결 대기'))
        self._append_view(self.log, '\n'.join(state.get('log', [])) or '진행 기록 대기')
        if self.pallet is not None and self.pallet.rows != rows:
            self.pallet.rows = rows
            self.pallet.update()
        self._append_view(self.placements, '\n\n'.join(map(_placement, rows)) or '배치 기록 대기')
