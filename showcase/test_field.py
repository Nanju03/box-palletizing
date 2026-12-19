"""Disposable local observations only. No GUI, devices, SSH or live journals."""
import hashlib
import json
from pathlib import Path
import sqlite3
import tempfile
import unittest

from .field import FieldMonitor


def _records(trial='demo', nero=True, retry=False, store=False):
    job, session = 'a'*32, 'b'*32
    request, seq = 40, 0
    rows = []

    def stop(command, state, position):
        nonlocal request, seq
        request += 1
        seq += command == 'INDEX'
        order = ('123', '312', '231')[seq % 3]
        return dict(event='SPIN_PULSES_DONE' if command == 'SPIN' else command+'_DONE',
                    command=command, mode='ROBOT', state='READY', detected=True, fresh=True,
                    stopped=True, pending=None, repeat=False, fault='-', session=session,
                    request_id=request, last_id=request, station=seq%3, board_station=seq%3,
                    index_seq=seq, board_index_seq=seq, can_plan=False, label_confirmed=False,
                    plate_at_entry='PLATE_'+order[0], plate_at_inspection='PLATE_'+order[1],
                    plate_at_exit='PLATE_'+order[2], load_accepted=position != 1,
                    single=dict(phase=state, object_id=oid if position > 1 else '', plate=plate,
                                position=position, busy=False, label_status='SKIPPED',
                                spin_verified=position == 3))

    for i in range(22):
        oid, plate = f'OBJ_{i+1:03d}', f'PLATE_{i%3+1}'
        info = dict(job_id=job, object_id=oid, item_index=i, plate=plate)
        obj = dict(id=oid, type='B1', height=70, label='UNKNOWN', pose=None)
        supply = dict(obj, base_mm=[70,45], feed_closed=True, label_status='PENDING',
                      handling_grade='PENDING', grade_source='CAMERA')
        if i:
            start = dict(info, event='ITEM_REGISTERED', body=dict(job_id=job, item_index=i,
                         feed_closed=i == 21, item=supply))
        else:
            start = dict(event='BATCH_REGISTERED',
                         body=dict(mode='series', trial=trial, job_id=job, items=[supply],
                                   feed_closed=False, count=22),
                         inspection=dict(station=2, views=['BOTTOM','TOP','SIDE'], bottom='L515',
                         grade_source='CAMERA', use_n_labels=True, clean_miss='NORMAL'))
        if nero:
            start['nero'] = dict(index=i, zone=2 if i % 2 == 0 else 4, type='B1',
                                 height=70, batch=f'{trial}_{i//2+1:02d}', source_id='private')
        rows.append(start)
        if not i:
            rows.append(dict(info, event='HOME_DONE', body=stop('HOME', 'LOAD', 1)))
        key = dict(info, session=session, trial=trial)
        bottom = dict(event='result', serial='f01234', code='H1', attempts=1, frames=5,
                      key=dict(key, index_seq=seq, view='BOTTOM', after=request, capture_id=f'{i:032x}'))
        rows.append(dict(info, event='INDEX_DONE', object=dict(obj, location=plate), supply=supply,
                         body=dict(stop('INDEX', 'SPIN', 2), bottom=bottom)))
        attempts = []
        for label in (['UNKNOWN', 'UNKNOWN', 'H'] if retry and i == 0 else ['H']):
            pulse = stop('SPIN', 'DRAIN', 2)
            scan = dict(event='result', label=label, pairs=4, top='100000', side='200000',
                        reason='라벨 미검출' if label == 'UNKNOWN' else '검출', bottom=bottom,
                        key=dict(key, index_seq=seq, station=2, request_id=request))
            if label == 'UNKNOWN':
                attempts.append(dict(stop=pulse, scan=scan))
        if attempts:
            scan['previous_spins'] = attempts
        obj['label'] = 'HEAVY'
        info['label_status'] = 'THREE_VIEW_CONFIRMED'
        rows.append(dict(info, event='SPIN_PULSES_DONE', final_label='H', body=dict(pulse, camera=scan),
                         object=dict(obj, location=plate)))
        rows.append(dict(info, event='ITEM_ARRIVED', body=stop('INDEX', 'ARRIVED', 3),
                         object=dict(obj, location=plate)))
        proof = dict(item_id=f'P{100+i}', plan_id=f'ticket{i}', revision=10*(i+1),
                     pose_source='ESTIMATED', grasp='CARRY_READY', pose=dict(x=100, y=-120, z=20*i, yaw=90))
        dst = 'BUFFER_02' if store and i == 0 else 'PALLET'
        if store and i < 2:
            legs = [dict(proof, src='PLATE_3', dst=dst, mode='PLACE' if i else 'STORE')]
            if i == 1:
                legs.append(dict(proof, src='BUFFER_02', dst='PALLET', mode='CLEAR_DIRECT',
                                 item_id='P100', plan_id='clear', revision=23,
                                 pose=dict(x=200, y=-50, z=25, yaw=0)))
            proof['transfers'] = legs
        last = 'TRANSFERS_REVIEWED' if 'transfers' in proof else 'PANDA_PLACED'
        report = dict(evidence=proof, destination=dst, source='OPERATOR_AND_LEDGER',
                      confirmations=['PANDA_PICKED','PANDA_CLEAR',last])
        rows.append(dict(info, event='PANDA_COMPLETED', body=report,
                         object=dict(obj, location=dst, pose=proof['pose'])))
        rows.append(dict(info, event='PLATE_EMPTY', body=dict(plate=plate, position=3, empty=True)))
    return rows


def _encoded(rows, trial='demo', mode='series'):
    prev = None
    for i, row in enumerate(rows):
        text = json.dumps(dict(row, seq=i, previous=prev), sort_keys=True, separators=(',', ':'))
        yield mode, trial, i, text
        prev = hashlib.sha256(text.encode()).hexdigest()


class JournalTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)/'journal.sqlite3'
        self.monitor = FieldMonitor(self.path)
        self.assertIsNone(self.monitor.poll())
        self.assertFalse(self.path.exists())
        self.db = sqlite3.connect(self.path)
        self.addCleanup(self.db.close)
        self.db.execute('PRAGMA journal_mode=WAL')
        self.db.execute('CREATE TABLE observations(mode TEXT, trial TEXT, seq INTEGER, data TEXT, '
                        'PRIMARY KEY(mode,trial,seq))')

    def append(self, rows):
        with self.db:
            self.db.executemany('INSERT INTO observations VALUES(?,?,?,?)', rows)
        return self.monitor.poll()

    def test_new_series_only_and_no_writes(self):
        old = list(_encoded(_records('older'), 'older'))
        self.append(old[:1])
        self.monitor = FieldMonitor(self.path)
        self.assertIsNone(self.append(old[1:]))
        self.assertIsNone(self.append(_encoded(_records(), mode='test')))
        rows = _records()
        rows[0]['body']['count'] = 2
        self.assertIsNone(self.append(_encoded(rows[:1], 'short')))
        before = self.db.execute('PRAGMA data_version').fetchone()
        state = self.append(_encoded(_records()))
        self.assertEqual(before, self.db.execute('PRAGMA data_version').fetchone())
        self.assertEqual((state['phase'], state['completed']), ('DONE', 22))
        self.assertNotIn('private', json.dumps(state))
        self.assertIsNone(self.monitor.poll())

    def test_stations_and_retry(self):
        rows = list(_encoded(_records(retry=True)))
        home = self.append(rows[:2])
        self.assertEqual([p['plate'] for p in home['plates']], [1,2,3])
        loaded = self.append(rows[2:3])
        self.assertEqual(loaded['plates'][1]['id'], 'OBJ_001')
        self.assertEqual(loaded['plates'][1]['plate'], 1)
        self.assertEqual(self.append(rows[3:4])['spins'], 3)
        self.assertEqual(self.append(rows[4:5])['plates'][2]['id'], 'OBJ_001')
        next_item = self.append(rows[5:8])
        self.assertEqual((next_item['completed'],next_item['zone']), (1,4))
        self.assertIsNone(self.monitor.poll())
        final = self.append(rows[8:])
        self.assertEqual((final['phase'],final['spins'],final['indexes'],final['loaded']), ('DONE',24,44,22))
        self.assertEqual([r['id'] for r in final['placements']], [f'OBJ_{i:03d}' for i in range(1,23)])

    def test_buffers_and_no_assumed_nero(self):
        rows = list(_encoded(_records(nero=False, store=True)))
        held = self.append(rows[:7])
        self.assertEqual((held['zone'],held['completed'],len(held['placements'])), (0,0,1))
        self.assertEqual(held['placements'][0]['location'], 'BUFFER_02')
        cleared = self.append(rows[7:13])
        self.assertEqual(cleared['completed'], 2)
        self.assertEqual(cleared['placements'][0]['pose']['x'], 200)

    def test_camera_hold(self):
        rows = _records()[:4]
        rows[3].update(final_label='UNKNOWN', label_status='HOLD')
        rows[3]['object']['label'] = 'UNKNOWN'
        held = self.append(_encoded(rows))
        self.assertEqual((held['phase'],held['event']), ('HOLD','SPIN_PULSES_DONE'))

    def test_conflicting_or_missing_observations_fail_closed(self):
        for change in ('gap','wrong_chain','wrong_plate','wrong_source','wrong_scan','competing','skipped'):
            with self.subTest(change=change):
                self.db.execute('DELETE FROM observations')
                self.db.commit()
                self.monitor = FieldMonitor(self.path)
                rows = _records()[:7]
                if change == 'wrong_plate':
                    rows[4]['body']['plate_at_exit'] = 'PLATE_3'
                if change == 'wrong_source':
                    rows[5]['body']['evidence']['pose_source'] = 'SIMULATED'
                if change == 'wrong_scan':
                    rows[3]['body']['camera']['key']['request_id'] += 1
                if change == 'skipped':
                    rows[5]['event'] = 'PLATE_EMPTY'
                encoded = list(_encoded(rows))
                if change == 'gap':
                    del encoded[2]
                if change == 'wrong_chain':
                    *key, text = encoded[6]
                    encoded[6] = (*key, text.replace(json.loads(text)['previous'], '0'*64))
                if change == 'competing':
                    encoded.extend(_encoded(_records('other')[:1], 'other'))
                self.assertEqual(self.append(encoded)['phase'], 'HOLD')
                self.assertIsNone(self.monitor.poll())

    def test_rewritten_prefix_is_not_a_new_session(self):
        self.append(_encoded(_records()[:2]))
        self.db.execute('DELETE FROM observations')
        self.assertEqual(self.append(_encoded(_records(nero=False)[:3]))['phase'], 'HOLD')
