"""只用临时目录、合成图像和模拟位姿验证联合标定。"""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from geometry import ErrorLimitExceeded
from heights import save_height
from plane import CELL_MM, COLS, ROWS, SIZE, fit, save_result
from registration import Session


# 台面原点在像素 (200, 500)，每毫米对应 2 像素，图像的纵轴向下。
CORNERS = [[300, 300], [500, 300], [300, 460], [500, 460]]
POINTS = [[100, 60], [50, 100], [150, 100], [50, 20], [150, 20]]
MATRIX = [[0, -1, 250], [1, 0, -30], [0, 0, 1]]


def pose(index, *, dx=0, tool=2):
    x, y = POINTS[index]
    return dict(actual_position=[250 - y + dx, x - 30, 100, 180, 0, 90],
                current_tool_id=tool, current_user_id=1, z_mm=100,
                recorded_at=f"2026-12-01T12:00:0{index}+08:00")


class RegistrationTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name) / "模拟标定结果"
        self.frame = np.zeros((SIZE[1], SIZE[0], 3), np.uint8)
        self.frame[300, 300] = (24, 100, 200)
        self.source = self.make_plane()
        self.session = Session(self.root)

    def make_plane(self):
        grid = [[200 + i * CELL_MM * 2, 500 - j * CELL_MM * 2]
                for j in range(ROWS) for i in range(COLS)]
        return save_result(self.root, self.frame, fit(grid))

    def mark_corners(self, session):
        session.commit(frame=self.frame)
        for count in range(1, 5):
            session.commit(pixels=CORNERS[:count])

    def test_center_before_photo_then_resume(self):
        self.session.record(0, pose(0))
        first = self.session.previous
        self.assertFalse(self.session.ready)
        self.assertIsNone(self.session.result)
        resumed = Session(self.root)
        self.assertEqual(resumed.poses, [pose(0), None, None, None, None])
        self.assertIsNone(resumed.frame)
        self.mark_corners(resumed)
        self.assertFalse(first.exists())
        self.assertEqual(first.parent, resumed.folder)
        reopened = Session(self.root)
        np.testing.assert_array_equal(reopened.frame, self.frame)
        np.testing.assert_allclose(reopened.table(), POINTS, atol=1e-5)
        self.assertEqual(reopened.poses[0], pose(0))
        self.assertIsNone(reopened.project(400, 380)[1])
        with self.assertRaises(ValueError):
            reopened.commit(final=True)
        self.assertFalse((reopened.folder / "result.json").exists())

    def test_verified_result_round_trip_and_independent_check(self):
        s = self.session
        self.mark_corners(s)
        for i in range(4):
            s.record(i, pose(i))
        self.assertFalse(s.ready)
        # 验证点增加 1.5 毫米的已知误差，它不应改变前四点拟合出的变换。
        s.record(4, pose(4, dx=1.5))
        self.assertTrue(s.ready)
        s.commit(final=True)
        saved = json.loads((s.folder / "result.json").read_text(encoding="utf-8"))
        self.assertEqual(saved["status"], "verified")
        self.assertEqual(saved["fit_indices"], [0, 1, 2, 3])
        self.assertEqual(saved["check_index"], 4)
        self.assertEqual(saved["calibration"], self.source.name)
        reloaded = Session(self.root)
        self.assertFalse(reloaded.ready)
        np.testing.assert_allclose(reloaded.result["matrix_mm"], MATRIX, atol=1e-5)
        self.assertAlmostEqual(reloaded.result["check_mm"], 1.5, places=5)
        table, robot = reloaded.project(360, 420)
        np.testing.assert_allclose(table, [80, 40], atol=1e-5)
        np.testing.assert_allclose(robot, [210, 50], atol=1e-5)
        with self.assertRaises(ValueError):
            reloaded.record(0, pose(0))
        reloaded.commit(new=True)
        self.assertTrue(s.previous.is_file())
        self.assertIsNone(Session(self.root).result)

    def test_plane_change_isolates_old_draft(self):
        self.session.record(0, pose(0))
        original = self.session.previous
        newer = self.make_plane()
        with self.assertRaises(ValueError):
            self.session.record(1, pose(1))
        current = Session(self.root)
        self.assertEqual(current.source, newer)
        self.assertIsNone(current.previous)
        self.assertEqual(current.poses, [None] * 5)
        self.assertFalse(original.exists())

    def test_replace_verified_with_latest_and_discard_completed_drafts(self):
        s = self.session
        for i in range(2):
            if i:
                s.commit(new=True)
                self.assertIsNone(Session(self.root).result)
                self.assertEqual(Session(self.root, verified_only=True).previous, old.previous)
                old.check()
            self.mark_corners(s)
            self.assertEqual(len(list(self.root.rglob("draft_*.json"))), 1)
            s.commit(poses=[pose(j, dx=i) for j in range(5)], final=True)
            reader = Session(self.root, verified_only=True)
            self.assertEqual(reader.saved_at, s.saved_at)
            self.assertEqual(reader.previous, s.previous)
            with self.assertRaises(ValueError):
                reader.commit(new=True)
            self.assertEqual(list(self.root.rglob("result.json")), [s.previous])
            self.assertEqual(list(self.root.rglob("grid_*.png")), [s.folder / s.photo])
            self.assertFalse(list(self.root.rglob("draft_*.json")))
            if i:
                with self.assertRaises(ValueError):
                    old.check()
            old = reader

    def test_retake_and_new_board_preserve_separate_files(self):
        s = self.session
        s.commit(frame=self.frame)
        first = s.folder / s.photo
        s.commit(frame=self.frame)
        self.assertFalse(first.exists())
        keep = [s.source / "取板后实测.jpg", s.folder / "记录.txt"]
        for path in keep:
            path.write_bytes(b"measured")
        save_height(self.root, self.source, "baseball", pose(0))
        self.make_plane()
        self.assertEqual(Session(self.root).required, (2, 1))
        for path in keep:
            self.assertEqual(path.read_bytes(), b"measured")
        self.assertFalse(s.previous.exists())
        self.assertFalse((s.folder / s.photo).exists())
        self.assertFalse(s.yaml.exists())
        self.assertIsNone(Session(self.root, verified_only=True).result)

    def test_concurrent_window_cannot_replace_newer_revision(self):
        self.session.record(0, pose(0))
        other = Session(self.root)
        self.session.record(1, pose(1))
        with self.assertRaises(ValueError):
            other.record(1, pose(1, dx=8))
        self.assertEqual(Session(self.root).poses[1], pose(1))

    def test_old_draft_with_center_and_new_angles(self):
        s = self.session
        self.mark_corners(s)
        s.record(0, pose(0))
        first = s.previous
        original = json.loads(first.read_text(encoding="utf-8"))
        original["schema_version"] = 1
        first.write_text(json.dumps(original), encoding="utf-8")
        s = Session(self.root)
        self.assertEqual(s.poses[0], pose(0))
        self.assertEqual(len(s.pixels), 4)
        for ix, yaw in enumerate([7.02, 2, 4, 1], 1):
            sample = pose(ix)
            sample["actual_position"][5] += yaw
            s.record(ix, sample)
        s.commit(final=True)
        self.assertFalse(first.exists())
        current = Session(self.root)
        self.assertAlmostEqual(current.result["orientation_span_deg"], 7.02)
        np.testing.assert_allclose(current.result["matrix_mm"], MATRIX, atol=1e-5)
        raw = json.loads(current.previous.read_text(encoding="utf-8"))
        raw["transform"]["corrections_mm"][1][0] += 10
        current.previous.write_text(json.dumps(raw), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "补偿"):
            Session(self.root)

    def test_old_verified_result_is_not_reinterpreted(self):
        s = self.session
        self.mark_corners(s)
        for i in range(5):
            s.record(i, pose(i))
        s.commit(final=True)
        old = json.loads(s.previous.read_text(encoding="utf-8"))
        old["schema_version"] = 1
        old["transform"] = {"matrix_mm": MATRIX}
        s.previous.write_text(json.dumps(old), encoding="utf-8")
        loaded = Session(self.root)
        self.assertNotIn("model", loaded.result)
        np.testing.assert_allclose(loaded.result["matrix_mm"], MATRIX, atol=1e-5)

    def test_bad_check_point_cannot_publish(self):
        s = self.session
        self.mark_corners(s)
        for i in range(4):
            s.record(i, pose(i))
        s.record(4, pose(4, dx=20))
        with self.assertRaises(ValueError):
            s.commit(final=True)
        self.assertFalse((s.folder / "result.json").exists())
        self.assertIsNone(Session(self.root).result)

    def test_confirmation_is_bound_to_computed_errors(self):
        s = self.session
        self.mark_corners(s)
        s.commit(poses=[pose(i, dx=6.32 if i==4 else 0) for i in range(5)])
        with self.assertRaises(ErrorLimitExceeded) as prompt:
            s.commit(final=True)
        approved = prompt.exception.errors
        with self.assertRaisesRegex(ValueError, "已确认"):
            s.commit(final=True, confirmed_errors=(0., 6.5))
        self.assertTrue(s.ready)
        s.commit(final=True, confirmed_errors=approved)
        saved = json.loads(s.previous.read_text(encoding="utf-8"))
        self.assertEqual(saved["status"], "confirmed_over_limit")
        reader = Session(self.root, verified_only=True)
        self.assertTrue(reader.result["error_confirmed"])
        self.assertAlmostEqual(reader.result["check_mm"], 6.32, places=5)
        self.assertFalse(list(self.root.rglob("draft_*.json")))
        saved["transform"]["check_mm"] += 1.
        s.previous.write_text(json.dumps(saved), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "已确认"):
            Session(self.root, verified_only=True)
        saved["status"] = "verified"
        s.previous.write_text(json.dumps(saved), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "超限确认"):
            Session(self.root, verified_only=True)

    def test_revision_changed_while_confirming(self):
        s = self.session
        self.mark_corners(s)
        s.commit(poses=[pose(i, dx=6.32 if i==4 else 0) for i in range(5)])
        with self.assertRaises(ErrorLimitExceeded) as prompt:
            s.commit(final=True)
        other = Session(self.root)
        other.record(4, pose(4, dx=7.5))
        with self.assertRaisesRegex(ValueError, "更新"):
            s.commit(final=True, confirmed_errors=prompt.exception.errors)
        self.assertTrue(other.previous.is_file())
        self.assertIsNone(Session(self.root, verified_only=True).result)

    def test_tool_switch_rejected_before_saving(self):
        s = self.session
        s.record(0, pose(0))
        prev = s.previous
        with self.assertRaises(ValueError):
            s.record(1, pose(1, tool=3))
        self.assertEqual(Session(self.root).previous, prev)
        self.assertIsNone(s.poses[1])
        self.assertFalse((s.folder / "result.json").exists())

    def test_first_pose_must_match_saved_height_tool(self):
        save_height(self.root, self.source, "baseball", pose(0))
        s = Session(self.root)
        with self.assertRaises(ValueError):
            s.record(0, pose(0, tool=3))
        self.assertIsNone(s.previous)


if __name__ == "__main__":
    unittest.main()
