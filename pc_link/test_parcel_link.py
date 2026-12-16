"""Offline checks, including snapshot consistency and transaction rollback."""
import copy
import sqlite3
import tempfile
import unittest
from pathlib import Path

from grid_adapter import snapshot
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


if __name__ == "__main__":
    unittest.main()
