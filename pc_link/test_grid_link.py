"""Optional full-project test using the four-zone recognition policy. No devices."""
import sys
import unittest
from pathlib import Path

from grid_adapter import snapshot
from parcel_store import validate

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "inspection_demo"))
from grid_models import CATALOG, SAMPLES
from grid_policy import Batch, STABLE_FRAMES


class GridLinkTests(unittest.TestCase):
    def test_catalogue_locks_and_unique_ids(self):
        for spec, _ in CATALOG:
            with self.subTest(model=spec.code, pose=spec.pose, height=spec.height):
                # Four identical shapes must keep different physical IDs.
                batch = Batch(SAMPLES)
                for i in range(STABLE_FRAMES):
                    rows = []
                    for z in range(1, 5):
                        item = dict(model=spec.code, family=spec.code[0], pose=spec.pose,
                                    nominal_height_mm=spec.height, method="surface_model",
                                    xy_mm=[z*100, 20], axis_base=[1, 0])
                        rows.append(dict(zone=z, region=[z*50,0,z*50+40,40],
                                         status="occupied", items=[item]))
                    batch.assign(rows, (i+1)*100000000)
                    if i+1 < STABLE_FRAMES:
                        with self.assertRaises(ValueError):
                            snapshot({"zones":rows})
                objects = snapshot({"zones":rows})
                self.assertEqual(len(set(obj["id"] for obj in objects)), 4)
                self.assertTrue(all(obj["height"] and obj["observation"]["height_mm"] is None
                                    for obj in objects))
                validate(dict(v=1, from_ip="192.0.2.1", to_ip="192.0.2.2", batch="test",
                              revision=1, kind="grid", objects=objects))


if __name__ == "__main__":
    unittest.main()
