"""Read-only projection of the 22-item, three-station sequence.

The observer accepts normalized, session-bound reports from adapters. It never
opens a device, supplies a safety signal, or grants a motion. In particular,
seeing a NERO camera pair is not a NERO_PICKED or a NERO_CLEAR report.
Only frames() makes rehearsal inputs. They cannot be replayed into a field
observer. A failed observer is terminal: start a new trial after reconciliation.
"""

from copy import deepcopy
from dataclasses import dataclass
import json
import math


COUNT = 22
LABELS = {'NORMAL': '일반', 'HEAVY': '중량물', 'FRAGILE': '취급주의'}
HEIGHTS = {
    'B1': (45, 70), 'B2': (42, 45, 80), 'B3': (55, 58, 72),
    'B4': (66, 70), 'B5': (45, 56, 76), 'B6': (60, 110),
    'C1': (80,), 'C2': (60,), 'C3': (110,), 'C4': (45,),
    'H1': (70,), 'H2': (50,), 'H3': (90,),
}


def _check(ok, reason):
    if not ok:
        raise ValueError(reason)


def _id(n):
    return f'OBJ_{n:03d}' if n else ''


def _zone(n):
    return 2 if n % 2 else 4


def _shape(code, height):
    _check(type(code) is str and code in HEIGHTS and type(height) is int and height in HEIGHTS[code],
           '물체 규격 또는 세운 높이를 확인하세요.')


def _pose(p):
    _check(type(p) is dict and p.keys() == {'x', 'y', 'z', 'yaw'} and
           all(type(v) in (float, int) and abs(v) < 1e6 and math.isfinite(v) for v in p.values()),
           '적층 좌표가 올바르지 않습니다.')


def _plan(rows):
    _check(type(rows) is list and len(rows) == COUNT, '22개 적층 계획이 필요합니다.')
    for n, row in enumerate(rows, 1):
        _check(type(row) is dict and row.keys() == {'id', 'type', 'height', 'location', 'label', 'pose'}
               and row['id'] == _id(n) and row['location'] == 'PALLET'
               and type(row['label']) is str and row['label'] in LABELS, f'{_id(n)} 적층 계획 불일치')
        _shape(row['type'], row['height'])
        _pose(row['pose'])
    return deepcopy(rows)


@dataclass(frozen=True)
class _Event:
    source: str
    name: str
    number: int = 0
    plate: int = 0
    flags: tuple = ()


def _schedule():
    """Order follows pc_link/process_signals. Two final stops drain the table."""
    bench, nero, panda = 'inspection', 'nero', 'panda'
    yield _Event(bench, 'HOME_STARTED')
    yield _Event(bench, 'ROBOTS_HOME', flags=('nero_home', 'panda_home', 'nero_clear', 'panda_clear'))
    yield _Event(bench, 'CELL_READY', plate=2, flags=('homed', 'stopped'))
    feed, scan, exit_plate = 1, 2, 3
    for stop in range(COUNT + 2):
        incoming, current, outgoing = stop + 1, stop, stop - 1
        if incoming <= COUNT:
            yield _Event(bench, 'PREPARE_NEXT', incoming, feed, ('stopped',))
        if outgoing > 0:
            yield _Event(bench, 'HANDOFF_READY', outgoing, exit_plate, ('stopped', 'occupied', 'fresh_pose'))
            yield _Event(panda, 'PANDA_PICKED', outgoing, exit_plate, ('picked',))
            yield _Event(panda, 'PANDA_CLEAR', outgoing, exit_plate, ('arm_clear',))
            yield _Event(bench, 'PLATE_EMPTY', outgoing, exit_plate, ('empty',))
            yield _Event(panda, 'PANDA_PLACED', outgoing, exit_plate, ('verified',))
        else:
            yield _Event(panda, 'PANDA_CLEAR', flags=('arm_clear',))
        if 1 <= current <= COUNT:
            yield _Event(bench, 'SPIN_START', current, scan, ('cameras_ready', 'nero_clear', 'panda_clear'))
        # Preparation runs outside the shared area. The simulated report arrives
        # during the spin, before entry is possible. A real adapter may queue it.
        if incoming <= COUNT:
            yield _Event(nero, 'NERO_PICKED', incoming, feed, ('picked', 'path_checked', 'arm_clear'))
        if 1 <= current <= COUNT:
            yield _Event(bench, 'SPIN_VERIFIED', current, scan, ('turn_verified', 'tray_stopped', 'capture_complete'))
            yield _Event(bench, 'LABEL_CONFIRMED', current, scan, ('tray_stopped',))
            yield _Event(panda, 'RESULT_STORED', current, scan, ('stored',))
        if incoming <= COUNT:
            yield _Event(bench, 'INPUT_READY', incoming, feed,
                         ('empty', 'stopped', 'tray_stopped', 'panda_clear', 'entry_allowed'))
            yield _Event(nero, 'FACE_READY', incoming, feed, ('presented',))
            yield _Event(bench, 'FACE_CAPTURED', incoming, feed, ('fresh', 'usable'))
            yield _Event(nero, 'NERO_PLACED', incoming, feed, ('released',))
            yield _Event(nero, 'NERO_CLEAR', incoming, feed, ('arm_clear',))
            yield _Event(bench, 'LOAD_ACCEPTED', incoming, feed, ('occupied',))
            if incoming == COUNT:
                yield _Event(nero, 'FEED_COMPLETE', incoming, feed, ('parked',))
                yield _Event(bench, 'FEED_CLOSED', incoming, feed, ('closed',))
        if stop <= COUNT:
            yield _Event(bench, 'INDEX_REQUEST', flags=('nero_clear', 'panda_clear', 'trays_stopped'))
            yield _Event(bench, 'INDEX_ACK', flags=('accepted',))
            yield _Event(bench, 'INDEX_DONE', flags=('detected', 'done', 'stopped'))
            feed, scan, exit_plate = exit_plate, feed, scan
    yield _Event(bench, 'TABLE_DRAINED', flags=('all_empty',))


_DATA = {
    'PREPARE_NEXT': {'entry_allowed'},
    'NERO_PICKED': {'zone', 'type', 'height'},
    'INDEX_DONE': {'new_index_seq'},
    'SPIN_VERIFIED': {'label'},
    'LABEL_CONFIRMED': {'label'},
    'RESULT_STORED': {'label'},
    'PANDA_PLACED': {'location', 'pose'},
}

# Intermediate receipts are checked even when only the resulting state is drawn.
_CAPTIONS = {
    'HOME_STARTED': ('양팔 동시 홈 복귀', 'NERO와 Panda의 홈 도착 및 퇴피 확인 중'),
    'ROBOTS_HOME': ('검사대 홈 정렬', '양팔 퇴피 완료 · 중앙 실판 2번으로 정렬 중'),
    'CELL_READY': ('홈 정렬 완료', '실판 1번 투입 · 2번 검사 · 3번 인계'),
    'PREPARE_NEXT': ('NERO 다음 물체 준비', '공급대 {zone} · 공용 구역 밖에서 준비 · 진입 대기'),
    'HANDOFF_READY': ('Panda 인계', '3번 위치의 실판 {plate}번 · {item} 파지 및 반출'),
    'PANDA_PLACED': ('팔레트 적층 완료', '{item} · Panda 퇴피 및 배치 좌표 확인'),
    'SPIN_START': ('검사판 360° 자전', '실판 {plate}번 · 상단과 측면 촬영 · NERO 진입 대기'),
    'SPIN_VERIFIED': ('자전 정지 확인', '{item} · 세 면 종합 판정 {label}'),
    'INPUT_READY': ('1번 투입 위치 준비 완료', '공급대 {zone} · {item} 하단 검사 위치로 이송'),
    'FACE_CAPTURED': ('하단 라벨 촬영 완료', '{item} · 1번 위치의 실판 {plate}번으로 이송'),
    'LOAD_ACCEPTED': ('1번 투입 완료', '실판 {plate}번 · {item} 안착 및 NERO 퇴피 확인'),
    'FEED_CLOSED': ('22개 공급 종료', 'NERO 주차 완료 · 남은 물체 검사 및 적층'),
    'INDEX_DONE': ('검사대 120° 회전 완료', '회전 {indexes} / 23 · 중앙 실판 {center}번 정지'),
    'TABLE_DRAINED': ('22개 적층 완료', '검사판 3개 모두 비어 있음 · 적층 좌표 22건 확인'),
}


class Sequence:
    """Validate normalized reports; callers get display frames, never commands.

    Each report header comprises trial, source, session, sequence (1-based),
    index_seq (before this report), event, object_id, plate and simulation.
    Only the adapter may translate fresh device evidence into these reports.
    The observer does not implement acquisition, timeouts or machine safety.
    """

    def __init__(self, trial, sessions, *, simulation=False):
        _check(type(trial) is str and trial and type(simulation) is bool, '시연 회차 확인 필요')
        _check(set(sessions) == {'nero', 'inspection', 'panda'} and
               all(type(v) is str and v for v in sessions.values()), '세 PC 세션 확인 필요')
        self.trial, self.sessions, self.simulation = trial, dict(sessions), simulation
        self._events = _schedule()
        self._next = next(self._events)
        self._last = None
        self.sequence = self.indexes = self.loaded = self.spins = 0
        self._plates = (1, 2, 3)
        self._occupied = {}
        self._items = {}
        self._placements = []
        self.hold = None

    def _header(self):
        e = self._next
        return dict(trial=self.trial, simulation=self.simulation, source=e.source,
                    session=self.sessions[e.source], sequence=self.sequence + 1,
                    index_seq=self.indexes, event=e.name, object_id=_id(e.number), plate=e.plate)

    def accept(self, packet):
        """A bad receipt latches HOLD. An exact retry of the last receipt is a no-op."""
        _check(not self.hold, self.hold)
        try:
            _check(type(packet) is dict, '시연 신호 형식 오류')
            # In Python, 1 == True. Preserve JSON types on retransmissions.
            raw = json.dumps(packet, sort_keys=True, allow_nan=False, separators=(',', ':'))
            if raw == self._last:
                return None
            _check(self._next is not None, '이미 시연이 종료되었습니다.')
            header = self._header()
            _check(packet.keys() == {*header, 'evidence'} and all(
                type(packet[k]) is type(v) and packet[k] == v for k, v in header.items()),
                '시연 회차·물체·실판 또는 신호 순서 불일치')
            e = self._next
            data = packet['evidence']
            _check(type(data) is dict and data.keys() == set(e.flags).union(_DATA.get(e.name, ()))
                   and all(data[key] is True for key in e.flags),
                   f'{e.name} 완료 신호 확인 필요')
            self._apply(e, data)
            self.sequence += 1
            self._last = raw
            self._next = next(self._events, None)
            if e.name in _CAPTIONS:
                return self._draw(e)
        except (ValueError, TypeError) as exc:
            self.hold = str(exc)
            raise ValueError(self.hold) from exc

    def _apply(self, e, data):
        name, n, p = e.name, e.number, e.plate
        if name == 'PREPARE_NEXT':
            _check(data.get('entry_allowed') is False and p not in self._occupied,
                   '다음 물체 준비 중 진입 차단 필요')
        elif name == 'NERO_PICKED':
            _check(type(data.get('zone')) is int and data['zone'] == _zone(n), '공급 칸 불일치')
            _shape(data.get('type'), data.get('height'))
            self._items[n] = dict(id=_id(n), type=data['type'], height=data['height'], label='UNKNOWN')
        elif name == 'LOAD_ACCEPTED':
            _check(p not in self._occupied and n == self.loaded + 1, '투입 순서 불일치')
            self._occupied[p] = n
            self.loaded += 1
        elif name == 'INDEX_DONE':
            _check(type(data.get('new_index_seq')) is int and data['new_index_seq'] == self.indexes + 1,
                   '회전 순번 불일치')
            self._plates = self._plates[-1:] + self._plates[:-1]
            self.indexes += 1
        elif name == 'SPIN_VERIFIED':
            label = data.get('label')
            _check(self._occupied.get(p) == n and type(label) is str and label in LABELS,
                   '판정 미확정 또는 검사 위치 불일치')
            self._items[n]['label'] = label
            self.spins += 1
        elif name in ('LABEL_CONFIRMED', 'RESULT_STORED'):
            _check(data.get('label') == self._items[n]['label'], '종합 판정과 저장 등급 불일치')
        elif name == 'HANDOFF_READY':
            _check(self._occupied.get(p) == n and self._items[n]['label'] in LABELS,
                   '3번 인계 물체 또는 등급 불일치')
        elif name == 'PLATE_EMPTY':
            _check(self._occupied.get(p) == n, '반출 실판 불일치')
            del self._occupied[p]
        elif name == 'PANDA_PLACED':
            _check(data.get('location') == 'PALLET' and n == len(self._placements) + 1,
                   '팔레트 적층 순서 불일치')
            _pose(data.get('pose'))
            self._placements.append(dict(self._items[n], location='PALLET', pose=dict(data['pose'])))
        elif name == 'TABLE_DRAINED':
            _check(not self._occupied and self.indexes == COUNT + 1
                   and self.loaded == self.spins == len(self._placements) == COUNT, '남은 물체 확인 필요')

    def _draw(self, e):
        n = e.number
        zone = _zone(n) if n else 0
        item = _id(n)
        title, note = _CAPTIONS[e.name]
        label = LABELS.get(self._items.get(n, {}).get('label'), '')
        detail = note.format(item=item, zone='②' if zone == 2 else '④', plate=e.plate,
                             label=label, center=self._plates[1], indexes=self.indexes)
        plates = []
        for p in self._plates:
            row = self._items.get(self._occupied.get(p), {})
            plates.append(dict(plate=p, id=row.get('id', ''), type=row.get('type', ''),
                               label=row.get('label', '')))
        return dict(phase='DONE' if e.name == 'TABLE_DRAINED' else 'RUN', step=title,
                    detail=detail, event=e.name, completed=len(self._placements),
                    loaded=self.loaded, indexes=self.indexes, spins=self.spins,
                    plates=plates, item=item, zone=zone, pair=(n + 1) // 2 if n else max(1, (self.loaded + 1) // 2),
                    placements=deepcopy(self._placements))


def frames(plan):
    """Replay a full, validated rehearsal plan on an isolated observer."""
    rows = _plan(plan)
    seq = Sequence('rehearsal', {k: 'sim-' + k for k in ('inspection', 'nero', 'panda')},
                   simulation=True)
    while seq._next:
        event = seq._next
        data = dict.fromkeys(event.flags, True)
        if event.name == 'PREPARE_NEXT':
            data.update(entry_allowed=False)
        elif event.name == 'NERO_PICKED':
            row = rows[event.number - 1]
            data.update(zone=_zone(event.number), type=row['type'], height=row['height'])
        elif event.name in ('SPIN_VERIFIED', 'LABEL_CONFIRMED', 'RESULT_STORED'):
            data.update(label=rows[event.number - 1]['label'])
        elif event.name == 'PANDA_PLACED':
            row = rows[event.number - 1]
            data.update(location=row['location'], pose=row['pose'])
        elif event.name == 'INDEX_DONE':
            data.update(new_index_seq=seq.indexes + 1)
        frame = seq.accept(dict(seq._header(), evidence=data))
        if frame:
            yield frame
