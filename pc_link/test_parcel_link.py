"""Offline checks, including snapshot consistency and transaction rollback."""
import copy
import sqlite3
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from grid_adapter import snapshot
from inspection_result import NOMINAL, open_results, read_results, result, save_result, validate_result
from parcel_store import decode, history, open_store, store, validate

HERE = Path(__file__).resolve().parent


class LinkTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name) / "inbox.sqlite3"
        self.db = open_store(self.path)
        self.addCleanup(self.db.close)
        self.grid = decode((HERE / "supply_four.json").read_text())
        self.msg = dict(v=1, from_ip="192.0.2.1", to_ip="192.0.2.2", batch="four",
                        revision=1, kind="replay", objects=snapshot(self.grid, True))

    def test_nominal_and_observed_are_separate(self):
        rows = self.msg["objects"]
        self.assertEqual([r["height"] for r in rows], [70, 72, 52, 45])
        self.assertEqual([r["observation"]["height_mm"] for r in rows], [69.0, 72.4, 52.7, 45.5])
        self.assertTrue(all(r["pose"] is None and r["label"] == "UNKNOWN" for r in rows))

    def test_only_confirmed_grid(self):
        with self.assertRaises(ValueError):
            snapshot(self.grid)
        self.grid["zones"][0]["status"] = "pending"
        with self.assertRaises(ValueError):
            snapshot(self.grid, True)

    def test_estimate_not_relabelled(self):
        row = self.grid["zones"][0]
        row["status"] = "estimated"
        row["items"][0].update(method="white_profile", dims_mm=[40,44], nominal_height_mm=70)
        items = snapshot(self.grid, True)
        self.assertIsNone(items[0]["observation"]["dims_mm"])
        self.assertIsNone(items[0]["observation"]["height_mm"])
        validate(dict(self.msg, objects=items))
        items[0]["observation"]["height_mm"] = 70
        with self.assertRaises(ValueError):
            validate(dict(self.msg, objects=items))

    def test_same_type_different_id_and_duplicate_id(self):
        items = self.msg["objects"]
        items[1] = copy.deepcopy(items[0])
        with self.assertRaises(ValueError):
            store(self.db, self.msg)
        items[1]["id"] = "OBJ_005"
        items[1]["observation"]["zone"] = 2
        self.assertEqual(store(self.db, self.msg), "stored")

    def test_duplicate_and_stale(self):
        self.assertEqual(store(self.db, self.msg), "stored")
        self.assertEqual(store(self.db, dict(self.msg, revision=3)), "stored")
        self.assertEqual(store(self.db, dict(self.msg, revision=2)), "stale")
        self.assertEqual(store(self.db, self.msg), "duplicate")
        self.msg["objects"][0]["id"] = "OBJ_NEW"
        self.assertEqual(store(self.db, self.msg), "conflict")
        self.assertEqual(len(list(history(self.path))), 2)
        self.assertEqual(self.db.execute("SELECT DISTINCT revision FROM latest_objects").fetchall(), [(3,)])

    def test_transaction_rollback(self):
        self.db.execute("""CREATE TRIGGER fail_insert BEFORE INSERT ON objects
                         WHEN NEW.object_id='OBJ_002' BEGIN SELECT RAISE(ABORT, 'test'); END""")
        with self.assertRaises(sqlite3.IntegrityError):
            store(self.db, self.msg)
        self.assertEqual(self.db.execute('SELECT count(*) FROM objects').fetchone()[0], 0)
        self.assertEqual(list(history(self.path)), [])

    def test_bad_fields(self):
        for key, value in [("height", float("nan")), ("label", "H"), ("id", ""),
                           ("height", True), ("type", "B10"), ("pose", {"x":0})]:
            with self.subTest(key=key):
                packet = copy.deepcopy(self.msg)
                packet["objects"][0][key] = value
                with self.assertRaises(ValueError):
                    store(self.db, packet)
        self.assertEqual(list(history(self.path)), [])

    def test_reject_partial_or_ambiguous_json(self):
        for text in ['{"a":1,"a":2}', 'NaN', 'Infinity', '{"a":']:
            with self.assertRaises(ValueError):
                decode(text)

    def test_readback_and_digest(self):
        data = decode((HERE / "inspection_reply.json").read_text())
        msg = dict(self.msg, kind="manual", objects=[data])
        store(self.db, msg)
        self.assertEqual(next(history(self.path, 'four'))['objects'], [data])
        self.assertEqual(list(history(self.path, 'missing')), [])
        with self.db:
            self.db.execute("UPDATE deliveries SET payload='{}'")
        with self.assertRaises(ValueError):
            list(history(self.path))


class InspectionTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.src = Path(tmp.name) / "inbox.sqlite3"
        self.dest = Path(tmp.name) / "panda.sqlite3"
        self.inspection = open_store(self.src)
        self.panda = open_results(self.dest)
        self.addCleanup(self.inspection.close)
        self.addCleanup(self.panda.close)
        self.args = SimpleNamespace(db=self.src, local_ip="192.0.2.2", batch="example", id=None,
                                    plate=None, source_ip=None, source_revision=None)
        rows = snapshot(decode((HERE / "supply_four.json").read_text()), replay=True)
        self.source = dict(v=1, kind="replay", batch="example", revision=1,
                           from_ip="192.0.2.1", to_ip="192.0.2.2", objects=rows)
        store(self.inspection, self.source)
        self.labels = decode((HERE / "inspection_results.json").read_text())

    def packet(self, decision, revision=1):
        return dict(v=1, from_ip="192.0.2.2", to_ip="192.0.2.3", kind="inspection",
                    batch="example", revision=revision, objects=[result(self.args, decision)])

    def test_order_labels_dimensions_and_replay_origin(self):
        for decision in self.labels:
            self.assertEqual(save_result(self.panda, self.packet(decision)), "stored")
        rows = [x["objects"][0] for x in read_results(self.dest, "example")]
        self.assertEqual([o["label"] for o in rows], ["FRAGILE", "HEAVY", "NORMAL", "NORMAL"])
        self.assertEqual([o["size_mm"] for o in rows], [[52.7,68.5],[54.1,58.0,72.4],
                                                       [41.6,43.7,69.0],[79.7,45.5]])
        self.assertTrue(all(o["source"]["kind"]=="replay" and o["pose"] is None and
                            o["height"] is None for o in rows))

    def test_do_not_guess_a_label_or_an_id(self):
        for change in [dict(id="OBJ_999"), dict(status="retry"), dict(status="hold"),
                       dict(batch="another"), dict(label="UNKNOWN"), dict(plate=0),
                       dict(plate=True), dict(size_mm=[1,2]), dict(status=None)]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.packet(dict(self.labels[0], **change))
        self.args.id = "OBJ_001"
        with self.assertRaises(ValueError):
            self.packet(self.labels[0])
        decision = dict(status="confirmed", label="N", reason="consistent")
        self.assertEqual(self.packet(decision)["objects"][0]["id"], self.args.id)

    def test_ambiguous_or_tampered_sources(self):
        store(self.inspection, dict(self.source, from_ip="192.0.2.10"))
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            self.packet(self.labels[0])
        self.args.source_ip = "192.0.2.1"
        validate_result(self.packet(self.labels[0]))
        with self.inspection:
            self.inspection.execute("UPDATE deliveries SET payload='{}'")
        with self.assertRaisesRegex(ValueError, "digest mismatch"):
            self.packet(self.labels[0])

    def test_latest_results_are_per_id(self):
        original = self.packet(self.labels[0])
        newer = dict(self.labels[0], label="HEAVY")
        self.assertEqual(save_result(self.panda, original), "stored")
        self.assertEqual(save_result(self.panda, self.packet(self.labels[1])), "stored")
        self.assertEqual(save_result(self.panda, original), "duplicate")
        self.assertEqual(save_result(self.panda, self.packet(newer)), "conflict")
        self.assertEqual(save_result(self.panda, self.packet(newer, 2)), "stored")
        self.assertEqual(save_result(self.panda, original), "stale")
        self.assertEqual(len(list(read_results(self.dest))), 2)
        self.assertEqual(len(list(read_results(self.dest, all_revisions=True))), 3)
        store(self.inspection, dict(self.source, revision=2))
        self.assertEqual(save_result(self.panda, self.packet(newer, 3)), "conflict")
        self.args.source_revision = 1
        self.assertEqual(save_result(self.panda, self.packet(newer, 3)), "stored")

    def test_catalogue_only_for_estimates(self):
        self.assertEqual(len(NOMINAL), 13)
        self.assertEqual(NOMINAL["B4"], [66,66,70])
        self.assertEqual(NOMINAL["B6"], [60,60,110])
        self.source["objects"][0]["observation"].update(
            status="estimated", method="surface_model", dims_mm=None, height_mm=None)
        store(self.inspection, dict(self.source, revision=2))
        packet = self.packet(dict(status="confirmed", id="OBJ_001", label="F"))
        obj = packet["objects"][0]
        self.assertEqual((obj["size_source"], obj["size_mm"]), ("catalogue", [40,45,70]))
        validate_result(packet)
        obj["size_mm"] = [41.6,43.7,69.0]
        with self.assertRaises(ValueError):
            save_result(self.panda, packet)

    def test_receiver_rejects_malformed_results(self):
        for change in [dict(size_mm=[0,70]), dict(label="NORMAL"), dict(status="hold"),
                       dict(location="PLATE_4"), dict(size_mm=[52,70,1])]:
            packet = self.packet(self.labels[0])
            packet["objects"][0].update(change)
            with self.assertRaises(ValueError):
                save_result(self.panda, packet)
        self.assertEqual(list(read_results(self.dest)), [])


if __name__ == "__main__":
    unittest.main()
