"""Observe one new CameraFlow series from the inspection PC, without control APIs.

The inspection journal contains local commits, not remote acknowledgements.
Pulse reports and estimated ledger poses are observations, never robot feedback.
"""
from contextlib import closing
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import re
import sqlite3

from .flow import COUNT, HEIGHTS


_INSPECTION = dict(station=2, views=['BOTTOM', 'TOP', 'SIDE'], bottom='L515',
                   grade_source='CAMERA', use_n_labels=True, clean_miss='NORMAL')
_EVENTS = ('ITEM_REGISTERED', 'INDEX_DONE', 'SPIN_PULSES_DONE', 'ITEM_ARRIVED',
           'PANDA_COMPLETED', 'PLATE_EMPTY')
_STEPS = {
    'BATCH_REGISTERED': '첫 물체 등록 · 검사대 홈 대기',
    'HOME_DONE': '검사대 홈 보고 · 중앙 실판 2번',
    'ITEM_REGISTERED': '다음 물체 등록',
    'INDEX_DONE': '하단 기록 수신 · 2번 위치 도착',
    'SPIN_PULSES_DONE': '자전 펄스 완료 · 세 면 판정 수신',
    'ITEM_ARRIVED': '3번 인계 위치 도착',
    'PANDA_COMPLETED': 'Panda 장부 수신 · 판 비움 대기',
    'PLATE_EMPTY': '판 비움 보고 수신',
}
_LABEL = dict(N='NORMAL', H='HEAVY', F='FRAGILE', UNKNOWN='UNKNOWN')
_BUFFER = {f'BUFFER_{n:02d}' for n in range(1, 9)}
_TOKEN = re.compile('[a-f0-9]{32}')
_NOTICE = '읽기 전용 · 자전은 펄스 기록, 배치는 장부 추정값입니다. 실제 회전·파지는 현장에서 확인하세요.'


def _check(condition):
    if not condition:
        raise ValueError('검사대 기록 불일치')


def _encode(value):
    return json.dumps(value, sort_keys=True, allow_nan=False, separators=(',', ':'))


def _match(data, **expected):
    # JSON comparison distinguishes integer zero or one from a boolean.
    _check(_encode({k: data[k] for k in expected}) == _encode(expected))


def _order(indexes):
    return [1 + (s - indexes) % 3 for s in range(3)]


class _Projection:
    """CameraFlow v7 issues HOME once and six journal entries per object."""
    def __init__(self, trial):
        self.trial = trial
        self.previous = None
        self.items = {}
        self.plans = set()
        self.captures = set()
        self.cameras = None
        self.indexes = self.spins = self.revision = 0
        self.phase = 'RUN'

    def _register(self, row, item):
        _match(item, id=self.oid, handling_grade='PENDING', grade_source='CAMERA',
               label='UNKNOWN', label_status='PENDING')
        code, height = item['type'], item['height']
        _check(type(height) is int and height in HEIGHTS[code])
        self.supply = item
        self.obj = dict(id=self.oid, type=code, height=height, label='UNKNOWN')
        _check(('nero' in row) == self.nero)
        if self.nero:
            _match(row['nero'], index=self.i, zone=2 + 2*(self.i % 2), type=code,
                   height=height, batch=f'{self.trial}_{self.i//2+1:02d}')

    def _stop(self, body, command, phase, position):
        if command == 'HOME':
            self.session = body['session']
            self.request = body['request_id']
            _check(_TOKEN.fullmatch(self.session) and type(self.request) is int)
        else:
            self.request += 1
        _check(0 < self.request < 2**32)
        self.indexes += int(command == 'INDEX')
        self.spins += int(command == 'SPIN')
        seq = self.indexes
        entry, center, end = [f'PLATE_{p}' for p in _order(seq)]
        event = 'SPIN_PULSES_DONE' if command == 'SPIN' else command + '_DONE'
        _match(body, event=event, mode='ROBOT', state='READY', fresh=True, stopped=True,
               detected=True, repeat=False, pending=None, fault='-', command=command,
               session=self.session, request_id=self.request, last_id=self.request,
               index_seq=seq, board_index_seq=seq, station=seq % 3, board_station=seq % 3,
               plate_at_entry=entry, plate_at_inspection=center, plate_at_exit=end,
               label_confirmed=False, can_plan=False, load_accepted=command != 'HOME',
               single=dict(phase=phase, object_id='' if command == 'HOME' else self.oid,
                           position=position, plate=self.plate, busy=False,
                           spin_verified=position == 3, label_status='SKIPPED'))

    def _load(self, row):
        _check(row['supply'] == self.supply)
        body = row['body']
        self.bottom = body['bottom']
        capture = self.bottom['key']['capture_id']
        _check(_TOKEN.fullmatch(capture) and capture not in self.captures)
        self.captures.add(capture)
        self.key = dict(job_id=self.job, trial=self.trial, session=self.session,
                        object_id=self.oid, item_index=self.i, plate=self.plate)
        _match(self.bottom, event='result', key=dict(self.key, index_seq=self.indexes,
               after=self.request, view='BOTTOM', capture_id=capture))
        _check(re.fullmatch('[a-zA-Z0-9]{4,32}', self.bottom['serial']))
        _check(type(self.bottom['attempts']) is int and 1 <= self.bottom['attempts'] <= 3)
        _match(self.bottom, frames=5 * self.bottom['attempts'])
        if self.bottom['code'] == 'UNKNOWN':
            _match(self.bottom, reason='라벨 미검출', attempts=3)
        else:
            _check(re.fullmatch('[HF][1-5]?', self.bottom['code']))
        self._stop(body, 'INDEX', 'SPIN', 2)

    def _scan(self, row):
        body = row['body']
        final = body['camera']
        history = final.get('previous_spins', [])
        _check(type(history) is list and len(history) <= 2)
        for attempt in [*history, dict(stop=body, scan=final)]:
            self._stop(attempt['stop'], 'SPIN', 'DRAIN', 2)
            scan = attempt['scan']
            _match(scan, event='result', bottom=self.bottom,
                   key=dict(self.key, station=2, index_seq=self.indexes, request_id=self.request))
            cameras = self.bottom['serial'], scan['top'], scan['side']
            _check(len(set(cameras)) == 3 and all(re.fullmatch('[0-9]{4,32}', v) for v in cameras[1:])
                   and self.cameras in (None, cameras))
            self.cameras = cameras
            _check(type(scan['pairs']) is int and scan['pairs'] >= 0)
            if scan is not final:
                _check(scan['label'] == 'UNKNOWN' and scan['pairs'] >= 3)
        label = _LABEL[row['final_label']]
        if label == 'UNKNOWN':
            _match(row, label_status='HOLD')
            self.phase = 'HOLD'
        else:
            _match(row, label_status='THREE_VIEW_CONFIRMED')
            _check(final['pairs'] >= 3)
            lower = self.bottom['code']
            if final['label'] == 'UNKNOWN':
                _check(final['reason'] == '라벨 미검출'
                       and all(a['scan']['reason'] == '라벨 미검출' for a in history))
                _check(row['final_label'] == ('N' if lower == 'UNKNOWN' else lower[0]))
            else:
                _check(row['final_label'] == final['label']
                       and (lower == 'UNKNOWN' or lower[0] == final['label']))
        self.obj['label'] = label

    def _report(self, row):
        body = row['body']
        proof = body['evidence']
        primary = {k: v for k, v in proof.items() if k != 'transfers'}
        _check(primary.keys() == {'item_id', 'plan_id', 'pose_source', 'pose', 'grasp', 'revision'})
        uid = primary['item_id']
        _check(uid not in self.items)
        last = 'TRANSFERS_REVIEWED' if 'transfers' in proof else 'PANDA_PLACED'
        _match(body, source='OPERATOR_AND_LEDGER',
               confirmations=['PANDA_PICKED', 'PANDA_CLEAR', last])
        # PLATE_3 in Panda's ledger always means the handoff position, even
        # when the physical carrier at that position is number 1 or 2.
        legs = proof.get('transfers', [dict(primary, src='PLATE_3', dst='PALLET', mode='PLACE')])
        _check(type(legs) is list and legs)
        for n, leg in enumerate(legs):
            key, src, dst = leg['item_id'], leg['src'], leg['dst']
            plan, rev, pose = leg['plan_id'], leg['revision'], leg['pose']
            _check(all(type(v) is str and 0 < len(v) <= 128 for v in (key, plan)))
            _check(plan not in self.plans and type(rev) is int and
                   (rev == self.revision + 3 if n else rev > self.revision))
            _check(leg['pose_source'] == 'ESTIMATED' and leg['grasp'] in ('GRASPED', 'CARRY_READY')
                   and pose.keys() == {'x', 'y', 'z', 'yaw'}
                   and all(type(v) in (float, int) and abs(v) < 1e6 for v in pose.values()))
            _check(leg['mode'] in ('PLACE', 'STORE', 'CLEAR_DIRECT', 'RELOCATE', 'TEMP_RETURN', 'MOVE_TOP'))
            if src == 'PLATE_3':
                _check(key == uid and key not in self.items)
                _match(leg, **primary)
                self.items[key] = self.obj.copy()
            else:
                _check(self.items[key]['location'] == src)
            _check(dst == 'PALLET' or dst in _BUFFER and
                   all(o.get('location') != dst for o in self.items.values()))
            self.items[key].update(location=dst, pose=pose)
            self.plans.add(plan)
            self.revision = rev
        _match(body, destination=self.items[uid]['location'])
        _match(row, object=self.items[uid], label_status='THREE_VIEW_CONFIRMED')

    def apply(self, seq, raw):
        _check(self.phase == 'RUN' and type(raw) is str and len(raw) <= 32768)
        row = json.loads(raw)
        _check(_encode(row) == raw)
        self.i, step = divmod(max(0, seq-1), 6)
        self.oid = f'OBJ_{self.i+1:03d}'
        self.plate = f'PLATE_{1+self.i%3}'
        event = ('BATCH_REGISTERED', 'HOME_DONE')[seq] if seq < 2 else _EVENTS[step]
        _match(row, seq=seq, previous=self.previous, event=event)
        body = row['body']
        if seq == 0:
            self.job = body['job_id']
            _check(_TOKEN.fullmatch(self.job) and type(body['items']) is list and len(body['items']) == 1)
            _match(row, inspection=_INSPECTION)
            _match(body, mode='series', trial=self.trial, count=COUNT, feed_closed=False)
            self.nero = 'nero' in row
            self._register(row, body['items'][0])
        else:
            _match(row, job_id=self.job, item_index=self.i, object_id=self.oid, plate=self.plate)
            if seq == 1:
                self._stop(body, 'HOME', 'LOAD', 1)
            elif step == 0:
                _match(body, job_id=self.job, item_index=self.i, feed_closed=self.i+1 == COUNT)
                self._register(row, body['item'])
            elif step == 1:
                self._load(row)
            elif step == 2:
                self._scan(row)
            elif step == 3:
                self._stop(body, 'INDEX', 'ARRIVED', 3)
                _match(row, label_status='THREE_VIEW_CONFIRMED')
            elif step == 4:
                self._report(row)
            else:
                _match(body, plate=self.plate, position=3, empty=True)
            if 1 <= step <= 3:
                _match(row, object=dict(self.obj, location=self.plate, pose=None))
        self.previous = hashlib.sha256(raw.encode()).hexdigest()
        self.seq, self.event = seq, event

    def snapshot(self):
        plates = [] if self.seq == 0 else [
            dict(plate=n, id='', type='', label='') for n in _order(self.indexes)]
        if self.event in ('INDEX_DONE', 'SPIN_PULSES_DONE', 'ITEM_ARRIVED'):
            plates[2 if self.event == 'ITEM_ARRIVED' else 1].update(self.obj)
        completed = sum(o['location'] == 'PALLET' for o in self.items.values())
        phase, step = self.phase, _STEPS[self.event]
        detail = f'{self.oid} · {self.obj["type"]} · {self.obj["height"]} mm · {self.trial}'
        if phase == 'HOLD':
            step, detail = '라벨 판정 보류', '판정 근거는 검사대 제어 화면에서 확인하세요.'
        if self.seq == 6*COUNT:
            phase = 'DONE' if completed == COUNT else 'HOLD'
            step = '22개 인계 기록 완료' if phase == 'DONE' else '인계 종료 · 버퍼 잔여'
            detail = '양쪽 저장 완료와 실제 안착은 현장 제어 화면에서 확인하세요.'
        return dict(phase=phase, step=step, detail=detail, message=_NOTICE, event=self.event,
                    item=self.oid, pair=self.i//2+1, zone=2+2*(self.i % 2) if self.nero else 0,
                    completed=completed, loaded=(self.indexes+1)//2, indexes=self.indexes,
                    spins=self.spins, plates=plates, placements=deepcopy(list(self.items.values())))


class FieldMonitor:
    """Ignore every trial present at startup. Never resume a replaced journal."""
    def __init__(self, path=None):
        self.path = (Path(path) if path is not None else
                     Path.home()/'palletizing_data'/'cycle_inspection.sqlite3').resolve()
        self.trial = self._identity = self._projection = None
        self._prefix = []
        self._done = False
        self._old = set()
        try:
            if self.path.exists():
                with closing(self._open()) as db:
                    self._old = {name for name, in db.execute(
                        "SELECT DISTINCT trial FROM observations WHERE mode='series'")}
        except (sqlite3.Error, OSError, ValueError) as exc:
            raise ValueError('검사대 기록의 시작 기준을 확인할 수 없습니다.') from exc

    def _open(self):
        stat = self.path.stat()
        key = stat.st_dev, stat.st_ino
        _check(self._identity in (None, key))
        self._identity = key
        # A closed WAL journal can otherwise acquire new -shm/-wal sidecars.
        url = self.path.as_uri() + '?mode=ro'
        if not Path(str(self.path)+'-wal').exists():
            url += '&immutable=1'
        return sqlite3.connect(url, uri=True, timeout=.05)

    def _read(self):
        with closing(self._open()) as db:
            db.execute('PRAGMA query_only=ON')
            db.execute('PRAGMA trusted_schema=OFF')
            db.execute('BEGIN')
            candidates = set()
            for name, raw in db.execute("SELECT trial,data FROM observations WHERE mode='series' AND seq=0"):
                if name in self._old:
                    continue
                _check(type(raw) is str and len(raw) <= 32768)
                row = json.loads(raw)
                if row.get('inspection') == _INSPECTION and row['body']['count'] == COUNT:
                    _check(re.fullmatch('[A-Za-z][A-Za-z0-9_]{0,39}', name))
                    candidates.add(name)
            if not candidates and self.trial is None:
                return []
            _check(len(candidates) == 1)
            name, = candidates
            _check(self.trial in (None, name))
            if not self.trial:
                self.trial = name
                self._projection = _Projection(name)
            return db.execute("SELECT seq,data FROM observations WHERE mode='series' AND trial=? "
                              "ORDER BY seq LIMIT ?", (name, 6*COUNT+2)).fetchall()

    def poll(self):
        if self._done:
            return None
        try:
            if self._identity is None and not self.path.exists():
                return None
            rows = self._read()
            n = len(self._prefix)
            _check(rows[:n] == self._prefix and len(rows) <= 6*COUNT+1)
            if len(rows) == n:
                return None
            for seq, (key, raw) in enumerate(rows[n:], n):
                _check(key == seq)
                self._projection.apply(seq, raw)
            self._prefix = rows
            result = self._projection.snapshot()
            self._done = result['phase'] in ('DONE', 'HOLD')
            return result
        except (sqlite3.Error, OSError, ValueError, TypeError, LookupError, AttributeError, RecursionError):
            self._done = True
            return dict(phase='HOLD', step='검사대 기록 확인 필요', event='OBSERVATION_HOLD',
                        detail='기록의 순서·일관성 또는 접근 상태를 확인하세요.',
                        message='표시 갱신 중단 · 실제 장비와 현장 제어 화면은 별도로 확인하세요.',
                        item='', pair=0, zone=0, loaded=0, completed=0, indexes=0, spins=0,
                        plates=[], placements=[])
