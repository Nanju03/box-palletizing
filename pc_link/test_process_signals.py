"""Synthetic event generator, strict sequence tests and a ROS 2 rehearsal."""
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest

from parcel_store import decode
from process_signals import Trial, PANDA, ROLES, release_supply_lock

ROOT = Path(__file__).resolve().parent
EXAMPLE = decode((ROOT / "inspection_results.json").read_text())
LABELS = {r["id"]: r["label"] for r in EXAMPLE}
OBJECTS = tuple(LABELS)
assert set(OBJECTS) == {z["items"][0]["object_id"] for z in decode(
    (ROOT / "supply_four.json").read_text())["zones"]}


# BenchConfig.h (LOW), station 0: entry, inspection, exit.
def demo(run="demo", objects=OBJECTS, plates=(1, 2, 3)):
    return Trial(objects, run=run, batch="example", board="mock_board_1",
                 sessions={p: "mock_" + p for p in ROLES}, plates=plates)


def simulate(trial):
    """Stand-ins for three device reports, deliberately isolated from real topics."""
    step = trial.step
    obj = step.object_id
    evidence = {
        "CELL_READY": dict(stopped=True, empty=True, station=0, plates=list(trial.plates)),
        "INPUT_READY": dict(stopped=True, empty=True),
        "FACE_READY": dict(presented=True),
        "FACE_CAPTURED": dict(fresh=True, usable=True),
        "NERO_PLACED": dict(released=True),
        "NERO_CLEAR": dict(arm_clear=True),
        "LOAD_ACCEPTED": dict(occupied=True),
        "FEED_COMPLETE": dict(count=len(trial.objects)),
        "INDEX_REQUEST": dict(nero_clear=True, panda_clear=True, trays_stopped=True),
        "INDEX_ACK": dict(accepted=True),
        "INDEX_DONE": dict(done=True, state="READY", detected=True, fault="-", repeat=False,
                           station=(trial.station+1)%3, new_index_seq=trial.index+1),
        "LABEL_CONFIRMED": dict(label=LABELS.get(obj), tray_stopped=True),
        "RESULT_STORED": dict(label=LABELS.get(obj), status="stored"),
        "HANDOFF_READY": dict(stopped=True, occupied=True, fresh_pose=True),
        "PANDA_PICKED": dict(picked=True),
        "PANDA_CLEAR": dict(arm_clear=True),
        "PLATE_EMPTY": dict(empty=True),
        "PANDA_PLACED": dict(destination="BUFFER" if LABELS.get(obj)=="F" else "PALLET",
                             verified=True),
        "TABLE_DRAINED": dict(count=len(trial.objects), all_empty=True),
    }[step.event]
    return dict(trial.expected(), evidence=evidence)


def before(trial, event):
    while trial.step and trial.step.event != event:
        assert trial.accept(simulate(trial)) == "accepted"
    assert trial.step, event
    return simulate(trial)


class Trials(unittest.TestCase):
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
            self.assertEqual(sum(p["event"]=="INDEX_DONE" for p in events[closed:]), 2)
            self.assertFalse(any(p["event"]=="NERO_PLACED" for p in events[closed:]))
            if count == 4:
                self.assertLess(next(i for i,p in enumerate(events) if p["event"]=="PLATE_EMPTY"),
                                max(i for i,p in enumerate(events) if p["event"]=="INPUT_READY"))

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
        for kind,key,bad in [("INPUT_READY","empty",False),("FACE_CAPTURED","fresh",False),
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
