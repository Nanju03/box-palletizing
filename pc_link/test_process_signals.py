"""Synthetic event generator, strict sequence tests and a ROS 2 rehearsal."""
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest

from parcel_store import decode
from process_signals import Trial, NERO, PANDA, ROLES, release_supply_lock

ROOT = Path(__file__).resolve().parent
EXAMPLE = decode((ROOT / "inspection_results.json").read_text())
LABELS = {r["id"]: r["label"] for r in EXAMPLE}
OBJECTS = tuple(LABELS)
FULL_OBJECTS = tuple(f"OBJ_{i:03d}" for i in range(1, 23))
FULL_LABELS = dict(zip(FULL_OBJECTS, "H" * 5 + "N" * 13 + "F" * 4, strict=True))
assert set(OBJECTS) == {z["items"][0]["object_id"] for z in decode(
    (ROOT / "supply_four.json").read_text())["zones"]}


# BenchConfig.h (LOW), station 0: entry, inspection, exit.
def demo(run="demo", objects=OBJECTS, plates=(1, 2, 3)):
    return Trial(objects, run=run, batch="example", board="mock_board_1",
                 sessions={p: "mock_" + p for p in ROLES}, plates=plates)


def simulate(trial, *, preparation=False):
    """Stand-ins for three device reports, deliberately isolated from real topics."""
    step = trial.preparation if preparation else trial.step
    obj = step.object_id
    full = trial.objects == FULL_OBJECTS
    label = (FULL_LABELS if full else LABELS).get(obj)
    remaining = len(trial.objects) - trial.feed_count
    evidence = {
        "CELL_READY": dict(stopped=True, station=trial.station, plates=list(trial.plates)),
        "PREPARE_NEXT": dict(stopped=True, slot_key=trial.slot_key,
                             remaining=remaining, entry_allowed=False),
        "NERO_PICKED": dict(slot_key=trial.slot_key, picked=True, arm_clear=True, path_checked=True),
        "INPUT_READY": dict(stopped=True, empty=True, tray_stopped=True,
                            slot_key=trial.slot_key, remaining=remaining, entry_allowed=True),
        "FACE_READY": dict(slot_key=trial.slot_key, presented=True),
        "FACE_CAPTURED": dict(fresh=True, usable=True),
        "NERO_PLACED": dict(slot_key=trial.slot_key, released=True),
        "NERO_CLEAR": dict(arm_clear=True, parked=obj == trial.objects[-1]),
        "LOAD_ACCEPTED": dict(slot_key=trial.slot_key, occupied=True, count=trial.feed_count + 1),
        "FEED_COMPLETE": dict(count=len(trial.objects), last_object_id=trial.objects[-1], parked=True),
        "FEED_CLOSED": dict(count=len(trial.objects), last_object_id=trial.objects[-1], closed=True),
        "INDEX_REQUEST": dict(nero_clear=True, panda_clear=True, trays_stopped=True),
        "INDEX_ACK": dict(accepted=True),
        "INDEX_DONE": dict(done=True, state="READY", detected=True, fault="-", repeat=False,
                           station=(trial.station+1)%3, new_index_seq=trial.index+1),
        "SPIN_START": dict(target_deg=360, cameras_ready=True, nero_clear=True, panda_clear=True),
        "SPIN_VERIFIED": dict(turn_verified=True, tray_stopped=True, capture_complete=True),
        "LABEL_CONFIRMED": dict(label=label, tray_stopped=True),
        "RESULT_STORED": dict(label=label, status="stored"),
        "HANDOFF_READY": dict(stopped=True, occupied=True, fresh_pose=True),
        "PANDA_PICKED": dict(picked=True),
        "PANDA_CLEAR": dict(arm_clear=True),
        "PLATE_EMPTY": dict(empty=True),
        "PANDA_PLACED": dict(destination="BUFFER" if not full and label=="F" else "PALLET",
                             verified=True),
        "TABLE_DRAINED": dict(count=len(trial.objects), all_empty=True),
    }[step.event]
    return dict(trial.expected(preparation=preparation), evidence=evidence)


def before(trial, event):
    while trial.step and trial.step.event != event:
        assert trial.accept(simulate(trial)) == "accepted"
    assert trial.step, event
    return simulate(trial)


class Trials(unittest.TestCase):
    def test_initial_ready_needs_only_position_and_stop(self):
        t = demo()
        ready = simulate(t)
        self.assertEqual(ready["evidence"], dict(stopped=True, station=0, plates=[1, 2, 3]))
        self.assertEqual(t.accept(ready), "accepted")
        self.assertTrue(before(t, "INPUT_READY")["evidence"]["empty"])
        bad = demo()
        ready["evidence"]["stopped"] = False
        self.assertEqual(bad.accept(ready), "hold")

    def test_last_load_still_needs_a_turn_without_new_input(self):
        for count in range(1, 5):
            t = demo(objects=OBJECTS[:count])
            events = []
            while t.step:
                p = simulate(t)
                self.assertEqual(t.accept(p), "accepted")
                events.append(p)
            loads = [p["plate"] for p in events if p["event"]=="LOAD_ACCEPTED"]
            self.assertEqual(loads, [1,3,2,1][:count])
            self.assertEqual(loads, [row['plate'] for row in EXAMPLE[:count]])
            self.assertEqual(t.index, count+1)
            self.assertEqual(len(t.finished), count)
            self.assertFalse(any(t.occupied.values()))
            self.assertEqual(events[-1]["event"], "TABLE_DRAINED")
            self.assertTrue(t.summary()["table_drained"])
            self.assertEqual(t.summary()["buffer_count"], 1)
            self.assertEqual(t.summary()["pallet_count"], count-1)
            closed = next(i for i,p in enumerate(events) if p["event"]=="FEED_COMPLETE")
            self.assertEqual(events[closed+1]["event"], "FEED_CLOSED")
            self.assertTrue(t.feed_closed)
            self.assertEqual(sum(p["event"]=="INDEX_DONE" for p in events[closed:]), 2)
            self.assertFalse(any(p["source"] == NERO for p in events[closed+1:]))
            if count == 4:
                self.assertLess(next(i for i,p in enumerate(events) if p["event"]=="PLATE_EMPTY"),
                                max(i for i,p in enumerate(events) if p["event"]=="INPUT_READY"))

    def test_complete_22_item_overlap_and_drain(self):
        from rehearse_signals import reporting_step
        t = demo(objects=FULL_OBJECTS)
        events = []
        while t.step:
            msg = simulate(t, preparation=reporting_step(t) is t.preparation)
            self.assertEqual(t.accept(msg), "accepted", t.hold)
            events.append(msg)
        names = [p["event"] for p in events]
        self.assertEqual(names.count("INDEX_DONE"), 23)
        for kind in ("PREPARE_NEXT", "NERO_PICKED", "INPUT_READY", "SPIN_VERIFIED", "LOAD_ACCEPTED"):
            self.assertEqual(names.count(kind), 22)
        for i, event in enumerate(events):
            seq = event["index_seq"]
            if event["event"] == "PREPARE_NEXT":
                self.assertEqual(names[i-1], "INDEX_DONE" if seq else "CELL_READY")
                self.assertIsNone(event["object_id"])
                self.assertFalse(event["evidence"]["entry_allowed"])
            if event["event"] == "NERO_PICKED":
                if seq:
                    self.assertEqual((names[i-1], names[i+1]), ("SPIN_START", "SPIN_VERIFIED"))
                grant = events[names.index("INPUT_READY", i)]
                self.assertEqual(event["object_id"], FULL_OBJECTS[seq])
                self.assertEqual(grant["object_id"], event["object_id"])
                self.assertEqual(grant["evidence"]["slot_key"], event["evidence"]["slot_key"])
                self.assertTrue(grant["evidence"]["entry_allowed"])
        tail = events[names.index("FEED_CLOSED")+1:]
        self.assertFalse(any(p["source"] == NERO or p["event"] == "PREPARE_NEXT" for p in tail))
        self.assertEqual(t.labels, FULL_LABELS)
        self.assertEqual(t.summary()["pallet_count"], 22)
        self.assertTrue(t.summary()["table_drained"])

    def test_external_pick_before_during_or_after_spin(self):
        for pending in ("HANDOFF_READY", "PANDA_CLEAR", "SPIN_START", "SPIN_VERIFIED",
                        "LABEL_CONFIRMED", "RESULT_STORED", "NERO_PICKED"):
            with self.subTest(pending=pending):
                t = demo()
                before(t, "HANDOFF_READY")
                main = before(t, pending)
                pick = simulate(t, preparation=True)
                self.assertEqual(t.accept(pick), "accepted")
                self.assertEqual(t.accept(pick), "duplicate")
                self.assertIsNone(t.expected(preparation=True))
                if pending != "NERO_PICKED":
                    self.assertEqual(simulate(t), main)
                grant = before(t, "INPUT_READY")
                self.assertEqual(grant["index_seq"], 2)
                self.assertEqual(grant["object_id"], pick["object_id"])

    def test_premature_entry_is_held_even_with_correct_slot_and_object(self):
        complete = demo()
        before(complete, "SPIN_START")
        grant = before(complete, "INPUT_READY")
        face = before(complete, "FACE_READY")
        place = before(complete, "NERO_PLACED")
        for pending in ("SPIN_VERIFIED", "RESULT_STORED", "NERO_PICKED"):
            for premature in (grant, face, place):
                with self.subTest(pending=pending, premature=premature["event"]):
                    t = demo()
                    before(t, "SPIN_START")
                    if pending != "NERO_PICKED":
                        self.assertEqual(t.accept(simulate(t, preparation=True)), "accepted")
                    before(t, pending)
                    self.assertEqual(t.accept(premature), "hold")
                    self.assertIsNone(t.expected())
                    self.assertIsNone(t.expected(preparation=True))
                    self.assertIsNone(t.occupied[t.plates[0]])

    def test_repeated_prepare_and_stale_or_conflicting_pick(self):
        t = demo()
        first = before(t, "PREPARE_NEXT")
        self.assertEqual(t.accept(first), "accepted")
        pick = simulate(t, preparation=True)
        self.assertEqual(t.accept(first), "duplicate")
        self.assertEqual(t.accept(pick), "accepted")
        before(t, "SPIN_START")
        new_pick = simulate(t, preparation=True)
        self.assertEqual(t.accept(pick), "duplicate")
        self.assertEqual(simulate(t, preparation=True), new_pick)
        new_pick["evidence"]["slot_key"] = pick["evidence"]["slot_key"]
        self.assertEqual(t.accept(new_pick), "hold")

    def test_request_and_ack_dont_rotate_mapping(self):
        t = demo(plates=(2,1,3))
        ack = before(t,"INDEX_ACK")
        self.assertEqual(t.accept(ack), "accepted")
        self.assertEqual(t.accept(ack), "duplicate")
        self.assertEqual((t.index,t.plates), (0,(2,1,3)))
        done = simulate(t)
        self.assertEqual(t.accept(done), "accepted")
        self.assertEqual(t.accept(done), "duplicate")
        self.assertEqual((t.index,t.plates), (1,(3,2,1)))

    def test_incorrect_board_evidence_holds(self):
        for key,bad in [("new_index_seq",0),("station",2),("detected",False),("done",False),
                        ("state","INDEXING"),("fault","err"),("repeat",True)]:
            t = demo()
            msg = before(t,"INDEX_DONE")
            msg["evidence"][key] = bad
            self.assertEqual(t.accept(msg),"hold")
            self.assertEqual(t.index,0)
            self.assertIsNone(t.expected())

    def test_placed_is_not_an_accepted_load(self):
        t=demo()
        placed=before(t,"NERO_PLACED")
        self.assertEqual(t.accept(placed),"accepted")
        self.assertIsNone(t.occupied[1])
        self.assertEqual(t.step.event,"NERO_CLEAR")
        self.assertEqual(t.accept(dict(placed,event="INDEX_REQUEST")),"hold")

    def test_missing_or_false_evidence_holds(self):
        for kind,key,bad in [("PREPARE_NEXT","entry_allowed",True),("PREPARE_NEXT","remaining",0),
            ("PREPARE_NEXT","stopped",False),("NERO_PICKED","path_checked",False),
            ("NERO_PICKED","arm_clear",False),("NERO_PICKED","picked",False),
            ("INPUT_READY","entry_allowed",False),("INPUT_READY","tray_stopped",False),
            ("INPUT_READY","empty",False),("INPUT_READY","stopped",False),
            ("INPUT_READY","slot_key","s0-p3"),("FACE_READY","slot_key","s0-p2"),
            ("NERO_PLACED","slot_key","s0-p2"),("FACE_CAPTURED","fresh",False),
            ("LOAD_ACCEPTED","slot_key","s0-p3"),("LOAD_ACCEPTED","count",2),
            ("SPIN_START","target_deg",120),("SPIN_START","cameras_ready",False),
            ("SPIN_START","nero_clear",False),("SPIN_START","panda_clear",False),
            ("SPIN_VERIFIED","tray_stopped",False),("SPIN_VERIFIED","turn_verified",False),
            ("SPIN_VERIFIED","capture_complete",False),("FEED_COMPLETE","parked",False),
            ("FEED_COMPLETE","last_object_id","old"),("FEED_CLOSED","count",3),
            ("FEED_CLOSED","closed",False),
            ("NERO_CLEAR","arm_clear",False),("LOAD_ACCEPTED","occupied",False),
            ("LABEL_CONFIRMED","label","UNKNOWN"),("LABEL_CONFIRMED","tray_stopped",False),
            ("RESULT_STORED","label","H"),("HANDOFF_READY","fresh_pose",False),
            ("PLATE_EMPTY","empty",False),("PANDA_PLACED","verified",False),
            ("INDEX_REQUEST","panda_clear",False),("INDEX_REQUEST","nero_clear",False)]:
            t = demo()
            msg = before(t,kind)
            msg["evidence"][key] = bad
            self.assertEqual(t.accept(msg),"hold",kind)

    def test_wrong_run_board_id_plate_or_sender(self):
        for key,wrong in [("run_id","old"),("batch","other"),("plate",3),("object_id","other"),
                          ("sender_session","new"),("board_session","old"),("source",PANDA),
                          ("index_seq",1),("request_id","old"),("event","FAULT")]:
            t=demo()
            msg=before(t,"LOAD_ACCEPTED")
            self.assertEqual(t.accept(dict(msg,**{key:wrong})),"hold")
            self.assertIsNone(t.occupied[1])
            self.assertEqual(t.accept(msg),"hold")

    def test_repeated_event_with_different_content(self):
        t=demo()
        p=before(t,"FACE_CAPTURED")
        self.assertEqual(t.accept(p),"accepted")
        self.assertEqual(t.accept(dict(p, evidence={"fresh": False})),"hold")

    def test_grid_only_releases_verified_accepted_item(self):
        sys.path.insert(0,str(ROOT.parent / "inspection_demo"))
        try:
            from grid_policy import Batch
        finally:
            sys.path.pop(0)
        batch=Batch({})
        batch.locked={1:dict(object_id=OBJECTS[0],confirmed_ns=111),
                      2:dict(object_id=OBJECTS[1],confirmed_ns=112)}
        t=demo()
        p=before(t,"LOAD_ACCEPTED")
        result=SimpleNamespace(slot=SimpleNamespace(slot_id=1,index_seq=0,board_boot_id=t.board),
                               object_id=OBJECTS[0],placed=True,arm_clear=True,
                               outcome=1,OUTCOME_PLACED=1)
        self.assertFalse(release_supply_lock(t,batch,1,111,result,p))
        self.assertEqual(t.accept(p),"accepted")
        self.assertFalse(release_supply_lock(t,batch,1,110,result,p))
        self.assertFalse(release_supply_lock(t,batch,1,111,result,dict(p,batch="other")))
        result.arm_clear=False
        self.assertFalse(release_supply_lock(t,batch,1,111,result,p))
        result.arm_clear=True
        self.assertTrue(release_supply_lock(t,batch,1,111,result,p))
        self.assertFalse(release_supply_lock(t,batch,1,111,result,p))
        self.assertEqual(list(batch.locked),[2])


if __name__ == "__main__":
    unittest.main()
