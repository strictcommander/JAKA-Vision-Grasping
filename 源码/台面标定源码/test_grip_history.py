"""只在临时目录验证抓取记录。"""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from grip_history import load_grips, save_grip
from heights import BALLS, save_height


class GripHistoryTest(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(TemporaryDirectory()))
        self.pose = dict(actual_position=[1, 2, 75, 4, 5, 6], current_tool_id=2, current_user_id=1,
                         z_mm=75, recorded_at="2026-12-24T20:10:00+08:00")
        self.height = save_height(self.root, "20261224_200911_738648", "tennis", self.pose)
        self.sample = dict(control_mode="0x66", drive_setting=200, drive_by_finger=[200]*3, firmware="0x6a07",
                           start_deg=[18, 7, 13], target_deg=[32.5, 33, 34], angles_deg=[31, 32, 33],
                           currents_ma=[30, -40, 10], peak_ma=[80, 90, 45], limit_ma=[250, 250, 250],
                           normal_raw_n=[0.0, 0.0, 0.0], force_verified=False,
                           recorded_at="2026-12-24T20:11:00+08:00")

    def test_history(self):
        self.assertEqual(load_grips(self.root), {})
        for ball in BALLS:
            height = save_height(self.root, "20261224_200911_738648", ball, self.pose)
            save_grip(self.root, ball, height, self.sample)
        new = dict(self.sample, drive_setting=220, drive_by_finger=[220]*3)
        latest = save_grip(self.root, "tennis", self.height, new)
        records = load_grips(self.root)
        self.assertEqual(set(records), set(BALLS))
        self.assertEqual(records["tennis"], latest)
        self.assertEqual(records["baseball"]["drive_setting"], 200)
        self.assertEqual(latest["drive_setting"], 220)
        self.assertFalse(latest["force_verified"])
        self.assertEqual(latest["currents_ma"], [30, -40, 10])
        self.assertEqual(latest["height"]["recorded_at"], self.pose["recorded_at"])
        self.assertEqual(set(latest), set(self.sample) | {"schema_version", "ball", "height"})
        folder = self.root / "抓取力度"
        self.assertEqual(len(list(folder.glob("网球_*.json"))), 2)
        (folder / "网球_00000002.json").write_text("{", encoding="utf-8")
        with self.assertRaises(ValueError):
            load_grips(self.root)

    def test_validation(self):
        for change in (dict(control_mode="0x55"), dict(firmware="0x0000"), dict(force_verified=True),
                       dict(drive_setting=231), dict(drive_setting=199), dict(drive_setting=214.5),
                       dict(angles_deg=[0, 1, 75.1]), dict(target_deg=[0, 1]), dict(start_deg=[0, -1, 2]),
                       dict(limit_ma=[250, 251, 250]), dict(peak_ma=[80, 39, 45]), dict(force_n=0.0),
                       dict(normal_raw_n=[0, 0, float("nan")]), dict(currents_ma=[1, 2, float("inf")]),
                       dict(recorded_at="2026-12-24T20:11:00")):
            with self.subTest(change=change), self.assertRaises(ValueError):
                save_grip(self.root, "tennis", self.height, {**self.sample, **change})
        self.assertEqual(load_grips(self.root), {})

    def test_unpublished(self):
        with patch("grip_history.os.fsync", side_effect=OSError), self.assertRaises(OSError):
            save_grip(self.root, "tennis", self.height, self.sample)
        save_height(self.root, "20261224_200911_738648", "tennis",
                    dict(self.pose, recorded_at="2026-12-24T20:11:30+08:00"))
        with self.assertRaises(ValueError):
            save_grip(self.root, "tennis", self.height, self.sample)
        self.assertFalse(list((self.root / "抓取力度").iterdir()))
