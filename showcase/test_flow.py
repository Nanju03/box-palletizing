"""Offline flow checks. No hardware, ROS, Qt or file dependencies."""
from collections import Counter
from copy import deepcopy
import json
from unittest import TestCase
from unittest.mock import patch

from showcase.flow import frames, Sequence


def sample():
    return [dict(id=f'OBJ_{n+1:03d}', type='B1', height=70, location='PALLET',
                 label=('HEAVY', 'NORMAL', 'FRAGILE')[n % 3], pose=dict(x=n, y=0, z=25, yaw=0))
            for n in range(22)]


def reports():
    trace = []
    accept = Sequence.accept

    def record(self, packet):
        trace.append(deepcopy(packet))
        return accept(self, packet)

    with patch.object(Sequence, 'accept', record):
        list(frames(sample()))
    return trace


def observer(*, simulation=True):
    return Sequence('rehearsal', {k: 'sim-' + k for k in ('inspection', 'panda', 'nero')},
                    simulation=simulation)


class FlowTest(TestCase):
    def test_one_simulated_start_until_empty(self):
        rows = sample()
        result = list(frames(rows))
        self.assertEqual(json.loads(json.dumps(result, allow_nan=False)), result)
        self.assertEqual(result, list(frames(rows)))
        self.assertTrue(120 <= len(result) <= 220)
        self.assertEqual([state['event'] for state in result[:3]],
                         ['HOME_STARTED', 'ROBOTS_HOME', 'CELL_READY'])
        self.assertTrue(all(state['phase'] == 'RUN' for state in result[:-1]))
        last = result[-1]
        self.assertEqual((last['phase'], last['event']), ('DONE', 'TABLE_DRAINED'))
        self.assertEqual([last[k] for k in ('completed', 'loaded', 'spins', 'indexes')], [22,22,22,23])
        self.assertEqual(last['placements'], rows)
        self.assertFalse(any(plate['id'] for plate in last['plates']))
        counts = Counter(s['event'] for s in result)
        for event in ('PREPARE_NEXT', 'INPUT_READY', 'FACE_CAPTURED', 'LOAD_ACCEPTED',
                      'SPIN_START', 'SPIN_VERIFIED', 'HANDOFF_READY', 'PANDA_PLACED'):
            self.assertEqual(counts[event], 22)
        self.assertEqual(counts['INDEX_DONE'], 23)
        self.assertEqual(counts['FEED_CLOSED'], 1)

    def test_plate_rotation_labels_and_slots(self):
        loaded = []
        for state in frames(sample()):
            k = state['indexes'] % 3
            self.assertEqual([p['plate'] for p in state['plates']], [1+(n-k)%3 for n in range(3)])
            self.assertEqual(state['completed'], len(state['placements']))
            self.assertLessEqual(state['completed'], state['spins'])
            self.assertLessEqual(state['spins'], state['loaded'])
            feed, center, exit_plate = state['plates']
            when = state['event']
            if when == 'LOAD_ACCEPTED':
                loaded.append((state['item'], state['pair'], state['zone'], feed['plate']))
                self.assertEqual((feed['id'], feed['label']), (state['item'], 'UNKNOWN'))
            elif when == 'SPIN_START':
                self.assertEqual((center['id'], center['label']), (state['item'], 'UNKNOWN'))
            elif when in ('SPIN_VERIFIED', 'HANDOFF_READY'):
                plate = center if when == 'SPIN_VERIFIED' else exit_plate
                self.assertEqual(plate['id'], state['item'])
                row = sample()[int(state['item'][-3:])-1]
                self.assertEqual(plate['label'], row['label'])
            elif when == 'PANDA_PLACED':
                self.assertEqual(exit_plate['id'], '')
                self.assertEqual(state['placements'][-1]['id'], state['item'])
        self.assertEqual(loaded, [(row['id'], i//2+1, (2,4)[i%2], (1,3,2)[i%3])
                                  for i,row in enumerate(sample())])

    def test_parallel_pick_and_final_drain(self):
        log = reports()
        names = [e['event'] for e in log]
        self.assertEqual(len(names[names.index('CELL_READY'):]), 449)
        for stop in range(22):
            line = [r for r in log if r['index_seq'] == stop]
            events = [r['event'] for r in line]
            prep = line[events.index('PREPARE_NEXT')]
            self.assertFalse(prep['evidence']['entry_allowed'])
            self.assertIn(names[prep['sequence']-2], ('CELL_READY', 'INDEX_DONE'))
            order = ['PREPARE_NEXT']
            if stop >= 2:
                order.extend(['PANDA_CLEAR','PLATE_EMPTY','PANDA_PLACED'])
            else:
                order.append('PANDA_CLEAR')
            if stop:
                order.append('SPIN_START')
            order.append('NERO_PICKED')
            if stop:
                order.extend(['SPIN_VERIFIED','LABEL_CONFIRMED','RESULT_STORED'])
            order.extend(['INPUT_READY','FACE_READY','FACE_CAPTURED','NERO_PLACED',
                          'NERO_CLEAR','LOAD_ACCEPTED','INDEX_REQUEST','INDEX_ACK','INDEX_DONE'])
            self.assertEqual([v for v in events if v in order], order)
        tail = log[names.index('FEED_CLOSED')+1:]
        self.assertFalse(any(e['source'] == 'nero' for e in tail))
        self.assertEqual([e['event'] for e in tail].count('INDEX_DONE'), 2)

    def test_no_shared_mutable_data(self):
        rows = sample()
        replay = frames(rows)
        first = next(s for s in replay if s['completed'])
        rows[1]['pose']['x'] = 1000
        first['placements'][0]['pose']['x'] = 1000
        first['plates'][1]['id'] = ''
        self.assertEqual(list(replay)[-1]['placements'], sample())

    def test_bad_plan_rejected_before_first_frame(self):
        for bad in (dict(id='OBJ_002'),dict(location='BUFFER_01'),dict(label='UNKNOWN'),
                    dict(height=40),dict(type='XX'),dict(pose=dict(x=float('nan'),y=1,z=1,yaw=1))):
            rows = sample()
            rows[-1].update(bad)
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                next(frames(rows))
        with self.assertRaises(ValueError):
            next(frames(sample()[:-1]))

    def test_field_rejects_simulated_reports_and_stays_in_hold(self):
        seq = observer(simulation=False)
        msg = reports()[0]
        with self.assertRaises(ValueError):
            seq.accept(msg)
        with self.assertRaises(ValueError):
            seq.accept(dict(msg, simulation=False))
        self.assertTrue(seq.hold)
        self.assertEqual(seq.sequence, 0)

    def test_strict_receipts_and_idempotence(self):
        seq = observer()
        log = reports()
        for msg in log:
            seq.accept(msg)
            self.assertIsNone(seq.accept(deepcopy(msg)))
        self.assertEqual(seq.sequence, len(log))
        self.assertEqual(seq.loaded, 22)
        with self.assertRaises(ValueError):
            seq.accept(dict(log[-1], evidence=dict(all_empty=1)))

    def test_stale_or_missing_evidence_cannot_advance(self):
        log = reports()
        for event, change in (
            ('INPUT_READY', dict(session='old')), ('PREPARE_NEXT', dict(index_seq=1)),
            ('NERO_PICKED', dict(object_id='OBJ_002')), ('NERO_PICKED', dict(plate=3)),
            ('NERO_PICKED', dict(source='panda')), ('NERO_PICKED', dict(sequence=2)),
            ('NERO_PICKED', dict(evidence={'zone':4})),
            ('SPIN_VERIFIED', dict(evidence={'turn_verified':False})),
            ('SPIN_VERIFIED', dict(evidence={'tray_stopped':False})),
            ('SPIN_VERIFIED', dict(evidence={'label':'UNKNOWN'})),
            ('RESULT_STORED', dict(evidence={'label':'NORMAL'})),
            ('PANDA_PICKED', dict(evidence={'picked':1})),
            ('INDEX_REQUEST', dict(evidence={'trays_stopped':False})),
            ('INDEX_DONE', dict(evidence={'fault':'bad'})),
            ('PANDA_PLACED', dict(evidence={'verified':False})),
        ):
            seq = observer()
            for packet in log:
                if packet['event'] == event:
                    break
                seq.accept(packet)
            with self.subTest(event=event, change=change):
                bad = deepcopy(packet)
                if 'evidence' in change:
                    bad['evidence'].update(change['evidence'])
                else:
                    bad.update(change)
                before = seq.sequence
                with self.assertRaises(ValueError):
                    seq.accept(bad)
                self.assertTrue(seq.hold)
                with self.assertRaises(ValueError):
                    seq.accept(packet)
                self.assertEqual(seq.sequence, before)
