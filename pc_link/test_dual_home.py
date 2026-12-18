"""Synthetic startup tests. Run with python3 -B pc_link/test_dual_home.py."""
from itertools import permutations
import unittest

from dual_home import DualHome, READY_SIGNALS, missing_devices

SESSIONS = dict(nero="nero01", panda="panda01", inspection="inspection01")
START = dict(run_id="trace01", session="board01", stopped=True, robot_mode=True,
             parallel_paths_checked=True)
TABLE = dict(session="board01", next_id=7, nero_clear=True, panda_clear=True, stopped=True)
CONFIRM = dict(session="board01", request_id=7, ack=True, done=True, fresh=True, ready=True,
               detected=True, no_fault=True, repeat=False, station=0, index_seq=0,
               where=2, stopped=True)


def report(robot, event):
    waiting = event == "APP_READY"
    if waiting:
        data = dict(ready=True, arm_clear=True)
    elif event == "PREPARED":
        data = dict(ready=True, arm_clear=True, empty_hand=True, path_checked=True)
    else:
        event = robot.upper() + "_HOME_DONE"
        data = dict(home_id="h01", at_home=True, arm_clear=True, stopped=True, empty_hand=True)
    return dict(v=2, mode="test", batch="flow22", run_id=None if waiting else "trace01",
                source=robot, target="inspection", sender_session=SESSIONS[robot],
                session=None if waiting else "board01", event=event, event_id=robot + "-" + event,
                index_seq=None, plate=None, object_id=None, data=data)


class Startup(unittest.TestCase):
    def test_local_readiness_is_independent_of_inventory(self):
        for role, keys in READY_SIGNALS.items():
            ok = dict.fromkeys(keys, True)
            self.assertEqual(missing_devices(role, ok), [])
            self.assertEqual(missing_devices(role, dict(ok, plates_empty=False, pallet_empty=False,
                                                        buffer_empty=False, pending=3)), [])
            for key in keys:
                partial = ok.copy()
                del partial[key]
                self.assertEqual(missing_devices(role, partial), [key])
                for value in (False, 1, None):
                    partial[key] = value
                    self.assertEqual(missing_devices(role, partial), [key])


    def demo(self, phase="HOMING"):
        self.now = 0
        c = DualHome(batch="flow22", sessions=SESSIONS, timeout_s=10, clock=lambda: self.now)
        if phase == "WAIT_APPS":
            return c
        for robot in ("panda", "nero"):
            self.assertEqual(c.receive(report(robot, "APP_READY")), [])
        if phase == "READY":
            return c
        self.pair(c.start(**START), "PREPARE", dict(target_count=22))
        self.assertEqual(c.start(**START), [])
        self.assertEqual(c.receive(report("nero", "PREPARED")), [])
        if phase == "PREPARING":
            return c
        # A single call produces both requests, before either completion report.
        self.pair(c.receive(report("panda", "PREPARED")), "ROBOT_HOME_REQUEST", dict(home_id="h01"))
        if phase == "HOMING":
            return c
        for robot in ("nero", "panda"):
            self.assertEqual(c.receive(report(robot, "DONE")), [])
        if phase == "ROBOTS_HOME":
            return c
        request = c.request_table_home(**TABLE)
        self.assertEqual((request["mode"], request["event"], request["request_id"]),
                         ("test", "HOME", 7))
        return c

    def pair(self, pair, event, data):
        self.assertEqual(len(pair), 2)
        self.assertEqual({p["target"] for p in pair}, {"nero", "panda"})
        self.assertEqual(pair[0], dict(pair[1], target=pair[0]["target"]))
        self.assertEqual(pair[0]["event"], event)
        self.assertEqual(pair[0]["mode"], "test")
        self.assertEqual(pair[0]["index_seq"], 0 if event == "HOME_DONE" else None)
        self.assertEqual(pair[0]["data"], data)

    def rejected(self, c, fn, *args, **kwargs):
        with self.assertRaises(ValueError):
            fn(*args, **kwargs)
        self.assertEqual(c.phase, "HOLD")
        with self.assertRaises(ValueError):
            c.start(**START)

    def test_both_completion_orders_and_no_duplicate_dispatch(self):
        for first, second in permutations(("nero", "panda")):
            c = self.demo()
            for p in [report("nero", "PREPARED"), report(first, "DONE"), report(first, "DONE")]:
                self.assertEqual(c.receive(p), [])
                self.assertEqual(c.phase, "HOMING")
            self.assertEqual(c.receive(report(second, "DONE")), [])
            self.assertEqual(c.phase, "ROBOTS_HOME")
            c.request_table_home(**TABLE)
            self.pair(c.confirm_table_home(**CONFIRM), "HOME_DONE",
                      dict(station=0, plates=[1, 2, 3], stopped=True, request_id=7))
            self.assertEqual(c.receive(report(second, "DONE")), [])
            self.assertEqual(c.start(**START), [])
            self.assertEqual(c.phase, "HOME_DONE")

    def test_initial_checks_and_single_start(self):
        c = self.demo("WAIT_APPS")
        c.receive(report("nero", "APP_READY"))
        self.rejected(c, c.start, **START)
        for k in ("stopped", "robot_mode", "parallel_paths_checked"):
            c = self.demo("READY")
            self.rejected(c, c.start, **dict(START, **{k: False}))
        c = self.demo()
        self.rejected(c, c.start, **dict(START, run_id="other"))

    def test_missing_or_failed_preparation(self):
        c = self.demo("PREPARING")
        self.rejected(c, c.receive, report("nero", "DONE"))
        for k in ("empty_hand", "path_checked", "ready", "arm_clear"):
            p = report("panda", "PREPARED")
            p["data"][k] = False
            c = self.demo("PREPARING")
            self.rejected(c, c.receive, p)

    def test_invalid_completion_or_reboot(self):
        for k, v in dict(run_id="old", session="board02", sender_session="nero00", mode="live",
                         batch="other", target="panda", event="PANDA_HOME_DONE", index_seq=0).items():
            c = self.demo()
            self.rejected(c, c.receive, dict(report("nero", "DONE"), **{k: v}))
        for k, v in dict(home_id="h00", stopped=False, arm_clear=False, at_home=1,
                         empty_hand=False).items():
            p = report("panda", "DONE")
            p["data"][k] = v
            c = self.demo()
            self.rejected(c, c.receive, p)

    def test_one_arm_and_conflicting_duplicate(self):
        c = self.demo()
        p = report("nero", "DONE")
        c.receive(p)
        c.receive(dict(p, event_id="another-id"))
        self.rejected(c, c.request_table_home, **TABLE)
        c = self.demo()
        c.receive(p)
        p["data"]["arm_clear"] = False
        self.rejected(c, c.receive, p)

    def test_timeout_even_with_duplicate_or_no_reports(self):
        for phase in ("READY", "PREPARING", "HOMING", "ROBOTS_HOME", "TABLE_HOMING"):
            c = self.demo(phase)
            self.now = 10
            self.rejected(c, c.tick)
        c = self.demo()
        p = report("nero", "DONE")
        c.receive(p)
        self.now = 9
        self.assertEqual(c.receive(dict(p, event_id="late-duplicate")), [])
        self.assertEqual(c.phase, "HOMING")
        self.now = 10
        self.rejected(c, c.receive, report("panda", "DONE"))

    def test_completed_pair_expires_before_table_request(self):
        c = self.demo()
        c.receive(report("nero", "DONE"))
        self.now = 9
        c.receive(report("panda", "DONE"))
        self.now = 10
        self.rejected(c, c.request_table_home, **TABLE)

    def test_fresh_clearances_and_single_board_request(self):
        for k in TABLE:
            c = self.demo("ROBOTS_HOME")
            self.rejected(c, c.request_table_home, **dict(TABLE, **{k: False}))
        c = self.demo("TABLE_HOMING")
        self.rejected(c, c.request_table_home, **TABLE)

    def test_bad_board_confirmation_or_wrong_physical_plate(self):
        for k, value in CONFIRM.items():
            c = self.demo("TABLE_HOMING")
            bad = not value if isinstance(value, bool) else 1
            self.rejected(c, c.confirm_table_home, **dict(CONFIRM, **{k: bad}))
        for known_mismatch in (1, 3, False):
            c = self.demo("TABLE_HOMING")
            self.rejected(c, c.confirm_table_home, **CONFIRM, physical_plate=known_mismatch)

    def test_reference_loss_and_context_changes_latch_hold(self):
        c = self.demo("ROBOTS_HOME")
        c.invalidate_preset("manual movement")
        self.rejected(c, c.request_table_home, **TABLE)
        c = self.demo("TABLE_HOMING")
        c.invalidate_preset("reference lost")
        self.rejected(c, c.confirm_table_home, **CONFIRM)
        for key in ("session", "run_id"):
            c = self.demo("TABLE_HOMING")
            setattr(c, key, "replacement")
            self.rejected(c, c.confirm_table_home, **dict(CONFIRM, session=c.session))


if __name__ == "__main__":
    unittest.main()
