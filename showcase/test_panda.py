"""No live controller, inventory or device I/O."""
from collections import Counter
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase, skipUnless
from unittest.mock import patch

from showcase.panda import make_plan, preflight, preview_arrival


class UnavailableTests(TestCase):
    def test_missing_project_never_substitutes_a_sample(self):
        with TemporaryDirectory() as tmp:
            for fn in (make_plan, preflight):
                with self.assertRaises(ValueError):
                    fn(root=tmp)

    def test_invalid_arrival(self):
        for row in [('B1', 70, 'UNKNOWN', 90), ('C4', 45, 'NORMAL', 90),
                    ('B2', 80, 'NORMAL', None), ('B1', 70, 'HEAVY', False)]:
            with self.subTest(row=row), self.assertRaises(ValueError):
                preview_arrival(*row)


@skipUnless((Path.home() / 'panda-stacking/stacking/planner_v3.py').is_file(),
            'Panda V3-D installation required for offline geometry')
class LayoutTests(TestCase):
    def test_22_direct_placements(self):
        result = make_plan()
        self.assertEqual(json.loads(json.dumps(result, allow_nan=False)), result)
        self.assertEqual([r['id'] for r in result], [f'OBJ_{i:03d}' for i in range(1, 23)])
        self.assertEqual(len({r['type'] for r in result}), 13)
        self.assertEqual(Counter(r['label'] for r in result), dict(HEAVY=7, NORMAL=14, FRAGILE=1))
        for row in result:
            self.assertEqual(row['location'], 'PALLET')
            self.assertEqual(row['pose'].keys(), {'x', 'y', 'z', 'yaw'})
            self.assertIs(type(row['height']), int)
        self.assertGreater(max(r['pose']['z'] for r in result), result[0]['pose']['z'])

    def test_profile_and_arrival(self):
        settings = preflight()
        self.assertEqual(settings, dict(z_offset_mm=2., c4_width_mm=66.558))
        item = preview_arrival('C4', 45, 'HEAVY', None)
        self.assertEqual(item['pose']['z'], 25.)
        self.assertEqual(item['location'], 'PALLET')
        with self.assertRaises(ValueError):
            preview_arrival('B1', 40, 'HEAVY', 0)

    def test_unplanned_move_is_rejected(self):
        preflight()
        with patch('stacking.planner_v3.plan', return_value=('HOLD_INPUT', 'test', [])):
            with self.assertRaisesRegex(ValueError, 'HOLD_INPUT'):
                make_plan()
