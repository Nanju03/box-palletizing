"""Offline report contract tests. No ROS or network required."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from station import HERE, from_board, open_reports, save, settings, validate_report


class Reports(unittest.TestCase):
    def setUp(self):
        root = TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.path = Path(root.name)/'reports.sqlite3'
        self.cfg = settings(HERE/'stations.json')
        self.frame = dict(session='sim1', mode='ROBOT', event='INDEX_DONE', fresh=True,
                          stopped=True, state='READY', detected=True, fault='-', repeat=False,
                          pending=None, station=1, index_seq=1, request_id=2)
        self.row = dict(event='PANDA_PLACED', session='sim1', index_seq=2, object_id='OBJ_004',
                        plate=1, destination='BUFFER')
        self.packet = dict(v=1, mode='test', from_ip=self.cfg['panda'], to_ip=self.cfg['nero'],
                           batch='test-1', source='panda', target='nero', report=self.row)

    def test_restart_conflict_and_separate_modes(self):
        for mode, expected in [('test','stored'), ('test','duplicate'), ('live','stored')]:
            db = open_reports(self.path)
            try:
                outcome = save(db, dict(self.packet, mode=mode), self.cfg, 'panda', 'nero')
                self.assertEqual(outcome, expected)
            finally:
                db.close()
        db = open_reports(self.path)
        self.addCleanup(db.close)
        bad = dict(self.packet, report=dict(self.row, destination='PALLET'))
        self.assertEqual(save(db, bad, self.cfg, 'panda', 'nero'), 'conflict')
        self.assertEqual(db.execute('SELECT count(*) FROM reports').fetchone(), (2,))

    def test_one_index_but_multiple_spins(self):
        db = open_reports(self.path)
        self.addCleanup(db.close)
        def commit(row):
            packet = dict(self.packet, source='inspection', from_ip=self.cfg['inspection'],
                          report=row)
            return save(db, packet, self.cfg, 'inspection', 'nero')
        done = from_board(self.frame, 'sim1')
        self.assertEqual(commit(done), 'stored')
        self.assertEqual(commit(dict(done, request_id=3)), 'conflict')
        for num in (3, 4):
            spin = dict(done, event='SPIN_PULSES_DONE', request_id=num)
            self.assertEqual(commit(spin), 'stored')
            self.assertEqual(commit(spin), 'duplicate')

    def test_invalid_route(self):
        db = open_reports(self.path)
        self.addCleanup(db.close)
        for changes in [dict(source='inspection'), dict(to_ip=self.cfg['panda']), dict(v=True),
                        dict(mode='auto'), dict(batch=''), dict(command='HOME')]:
            with self.assertRaises(ValueError):
                save(db, dict(self.packet, **changes), self.cfg, 'panda', 'nero')
        self.assertEqual(db.execute('SELECT count(*) FROM reports').fetchone(), (0,))

    def test_not_a_command(self):
        for wrong in [dict(event='INDEX'), dict(event='INDEX_DONE'), dict(plate=True),
                      dict(index_seq=-1), dict(command='GO'), dict(destination='TABLE')]:
            with self.assertRaises(ValueError):
                validate_report(dict(self.row, **wrong), 'panda')
        with self.assertRaises(ValueError):
            validate_report(self.row, 'panda', 'panda')

    def test_relay_only_committed_stops(self):
        self.assertIsNone(from_board(dict(self.frame, event='INDEX_ACK'), 'sim1'))
        self.assertEqual(from_board(self.frame, 'sim1'), dict(event='INDEX_DONE', session='sim1',
                         station=1, index_seq=1, request_id=2))
        for bad in [dict(station=0), dict(session='old'), dict(event='STOPPED'),
                    dict(event='HOLD'), dict(detected=False), dict(fresh=False),
                    dict(pending='INDEX'), dict(mode='BENCH'), dict(repeat=True)]:
            with self.assertRaises(ValueError):
                from_board(dict(self.frame, **bad), 'sim1')

    def test_relay_occupancy(self):
        frame = dict(self.frame, event='LOAD_ACCEPTED', plate_at_entry='PLATE_3',
                     object_id='A', objects={'PLATE_3': {'id':'A'}}, load_accepted=True)
        self.assertEqual(from_board(frame, 'sim1')['plate'], 3)
        with self.assertRaises(ValueError):
            from_board(dict(frame, object_id='B'), 'sim1')
        out = dict(frame, event='PLATE_EMPTY', plate_at_exit='PLATE_3')
        with self.assertRaises(ValueError):
            from_board(out, 'sim1')
        self.assertEqual(from_board(dict(out, objects={}), 'sim1')['object_id'], 'A')


if __name__ == '__main__':
    unittest.main()
