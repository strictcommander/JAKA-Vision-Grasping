"""仅用临时目录和合成数据验证误差复核。"""
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.extend(str(ROOT / part) for part in ("联合标定源码", "台面标定源码"))

from geometry import _rotation
from joint_app import App
from plane import fit, save_result
from quality import assess
from registration import Session
import report_view


class QualityTest(unittest.TestCase):
    def setUp(self):
        self.enterContext(patch("cv2.VideoCapture", side_effect=AssertionError("禁止访问相机")))
        self.enterContext(patch("socket.create_connection", side_effect=AssertionError("禁止连接控制器")))
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        frame = np.zeros((720, 1280, 3), np.uint8)
        grid = [[200 + i*50, 500 - j*50] for j in range(6) for i in range(9)]
        save_result(root, frame, fit(grid))
        self.s = Session(root)
        self.s.commit(frame=frame)
        self.s.commit(pixels=[[300, 300], [500, 300], [300, 460], [500, 460]])

    def pose(self, i, shift=0, sec=None, angle=(180, 0, 90)):
        x, y = self.s.table()[i]
        # 固定的三指中心偏移映射到用户坐标系，反求模拟控制器读数。
        xyz = [200+y+shift, 180-x, 85] - _rotation(angle) @ np.array([-17, 22, 41])
        return dict(actual_position=[*xyz, *angle], z_mm=xyz[2], current_tool_id=2,
                    current_user_id=1, recorded_at=f"2026-12-01T12:00:{i if sec is None else sec:02d}+08:00")

    def test_refit_each_point(self):
        angles = [(180,0,90), (182,1,87), (175,3,91), (179,4,88), (181,2,95)]
        self.s.commit(poses=[self.pose(i, angle=a) for i,a in enumerate(angles)], final=True)
        summary = assess(self.s)
        np.testing.assert_allclose(summary["held_out_mm"], np.zeros(5), atol=1e-7)
        self.assertAlmostEqual(summary["check_mm"], 0.)

    def test_only_current_verified_points_are_used(self):
        s = self.s
        first = [self.pose(i) for i in range(4)]
        s.commit(poses=[*first, self.pose(4, shift=5.)])
        # 原读数即使时间戳相同，也不能替代最后保存的右下点。
        s.record(4, self.pose(4, shift=1.5))
        s.commit(final=True)
        current = Session(s.root)
        original = current.previous.read_bytes()
        with patch.object(Path, "glob", side_effect=AssertionError("复核不得搜索旧记录")), \
                patch.object(Path, "read_text", side_effect=AssertionError("不得重新读取历史点位")):
            summary = assess(current)
        self.assertEqual(set(summary), {"held_out_mm", "check_mm"})
        self.assertAlmostEqual(summary["check_mm"], 1.5)
        self.assertAlmostEqual(summary["held_out_mm"][4], 1.5)
        self.assertGreater(summary["held_out_mm"][0], 0)
        self.assertEqual(original, current.previous.read_bytes())

    def test_missing_and_unidentifiable(self):
        with self.assertRaisesRegex(ValueError, "完成"):
            assess(self.s)
        poses = [self.pose(i) for i in range(5)]
        poses[0] = self.pose(0, angle=(180, 0, 95))
        self.s.commit(poses=poses, final=True)
        with self.assertRaisesRegex(ValueError, "留出中心点"):
            assess(self.s)

    def test_inconsistent_current_check_rejected(self):
        self.s.commit(poses=[self.pose(i) for i in range(5)], final=True)
        self.s.result["check_mm"] = 1.
        with self.assertRaisesRegex(ValueError, "右下点验证误差"):
            assess(self.s)

    def test_report_displays_one_verified_point_and_five_held_out_errors(self):
        self.s.commit(poses=[self.pose(i) for i in range(4)] + [self.pose(4, shift=1.5)], final=True)
        app = App.__new__(App)
        app.scale, app.session, app.report_body = 1., Session(self.s.root), MagicMock()
        with patch.object(report_view.tk, "Frame"), patch.object(report_view.tk, "Label") as label:
            report_view.render(app)
        labels = [c.kwargs["text"].strip() for c in label.call_args_list]
        self.assertIn("联合标定通过", labels)
        self.assertIn("右下点独立验证", labels)
        self.assertIn("1.500 mm", labels)
        self.assertIn("五点留出复核", labels)
        for name in ("中心", "左上", "右上", "左下", "右下 · 验证"):
            self.assertIn(name, labels)
        self.assertFalse(any(word in text for text in labels for word in ("复测", "草稿", "第 1 次")))
