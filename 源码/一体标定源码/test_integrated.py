"""用合成棋盘和临时数据检验两个标定流程，不接触真实设备。"""

from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from time import monotonic, sleep
import tkinter as tk
import unittest
from unittest.mock import patch

import numpy as np

import integrated_app as ui
from registration import Session
from test_registration import CORNERS, pose


def checkerboard():
    frame = np.full((720, 1280, 3), 255, np.uint8)
    for row in range(7):
        for col in range(row % 2, 10, 2):
            x, y = 180 + col*60, 100 + row*60
            frame[y:y+60, x:x+60] = 0
    return frame


class IntegratedTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory = Path(temp.name) / "模拟标定结果"
        self.board = checkerboard()
        self.enterContext(patch("cv2.VideoCapture", side_effect=AssertionError("禁止访问实际相机")))
        self.enterContext(patch("socket.create_connection", side_effect=AssertionError("禁止连接控制器")))
        self.shot = self.enterContext(patch("integrated_app.capture_table", return_value=self.board))
        self.preview = self.enterContext(patch("integrated_app.camera_frames"))
        self.photo = self.enterContext(patch("joint_app.capture_table", return_value=self.board))
        self.pose = self.enterContext(patch("joint_app.read_still_pose"))
        self.errors = []
        self.open_window()

    def open_window(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.root.report_callback_exception = lambda _kind, exc, _trace: self.errors.append(exc)
        self.app = ui.IntegratedApp(self.root, self.directory)
        self.root.update()

    def labels(self, widget):
        for child in widget.winfo_children():
            if isinstance(child, tk.Label):
                yield child["text"].strip()
            yield from self.labels(child)

    def tearDown(self):
        self.app.close()
        if self.errors:
            raise self.errors[0]

    def wait_for(self, ready):
        until = monotonic() + 10
        while not ready():
            if self.errors:
                raise self.errors[0]
            self.assertLess(monotonic(), until, "操作未完成")
            self.root.update()
            sleep(.01)
        self.root.update()

    def measure(self):
        self.app.cal_btn.invoke()
        self.assertEqual(self.app.cal_btn["state"], "disabled")
        self.wait_for(lambda: self.app.calculation is None)
        self.assertEqual(self.app.cal_btn["state"], "normal")

    def record_points(self, dx=0.0):
        # 前四点保持 90 度刚性对应，只给右下验证点的 X 增加指定误差。
        a = self.app
        self.assertEqual(a.page, 1)
        a.shot.invoke()
        self.wait_for(lambda: a.work is None)
        a.change(pixels=CORNERS)
        for i, (x, y) in enumerate(a.session.table()):
            self.pose.return_value = pose(i)
            self.pose.return_value["actual_position"][:2] = [250-y + (dx if i == 4 else 0), x-30]
            a.rows[i][0].invoke()
            self.wait_for(lambda: a.work is None)
        self.assertEqual(a.solve_btn["state"], "normal")

    def completed_session(self):
        self.measure()
        a = self.app
        a.next_btn.invoke()
        self.record_points()
        a.solve_btn.invoke()
        self.assertIsNotNone(a.session.result)
        return a.session

    def test_excess_error_requires_confirmation_for_each_measurement(self):
        self.measure()
        self.app.next_btn.invoke()
        self.record_points(dx=6.32)
        a = self.app
        draft = a.session.previous
        original = draft.read_bytes()
        with patch("joint_app.messagebox.askyesno", return_value=False) as confirm:
            a.solve_btn.invoke()
            confirm.assert_called_once()
            self.assertTrue(a.session.ready)
            self.assertEqual(a.solve_btn["state"], "normal")
            saved = Session(self.directory)
            self.assertIsNone(saved.result)
            self.assertEqual(saved.previous, draft)
            self.assertEqual(draft.read_bytes(), original)

            confirm.reset_mock()
            confirm.return_value = True
            a.solve_btn.invoke()
            confirm.assert_called_once()
            self.assertIs(a.session.result["error_confirmed"], True)
            self.assertAlmostEqual(a.session.result["check_mm"], 6.32)
            self.app.close()
            self.open_window()
            confirm.assert_called_once()
            a = self.app
            self.assertEqual(a.page, 2)
            self.assertIs(a.session.result["error_confirmed"], True)
            self.assertAlmostEqual(a.session.result["check_mm"], 6.32)
            self.assertIn("超限", next(self.labels(a.report_body)))

            # 再测出同样的偏差也必须重新确认，不能继承上次的选择。
            a.tabs[1].invoke()
            a.new_btn.invoke()
            self.assertIsNone(a.session.result)
            self.record_points(dx=6.32)
            confirm.reset_mock()
            confirm.return_value = False
            a.solve_btn.invoke()
            confirm.assert_called_once()
            self.assertTrue(a.session.ready)
            self.assertIsNone(Session(self.directory).result)

    def test_at_or_below_five_mm_saves_without_confirmation(self):
        for dx in (4.5, 5.0):
            with self.subTest(dx=dx):
                self.app.tabs[0].invoke()
                self.measure()
                self.app.next_btn.invoke()
                self.record_points(dx=dx)
                with patch("joint_app.messagebox.askyesno", return_value=False) as confirm:
                    self.app.solve_btn.invoke()
                    confirm.assert_not_called()
                result = Session(self.directory).result
                self.assertIsNotNone(result)
                self.assertAlmostEqual(result["check_mm"], dx)
                self.assertFalse(result.get("error_confirmed"))

    def test_first_run_and_one_click(self):
        a = self.app
        self.assertEqual(a.page, 0)
        self.assertEqual(a.next_btn["state"], "disabled")
        self.assertIsNone(a.session)
        self.assertFalse(self.directory.exists())
        self.shot.assert_not_called()
        self.preview.assert_not_called()
        self.measure()
        self.shot.assert_called_once()
        self.assertEqual(a.board.points.shape, (6, 9, 2))
        self.assertEqual(a.board_path, a.session.source)
        self.assertTrue((a.board_path/"board_calibrated.png").is_file())
        self.assertTrue((a.board_path/"calibration.yaml").is_file())
        self.assertEqual(a.next_btn["state"], "normal")
        a.next_btn.invoke()
        self.assertEqual(a.page, 1)
        self.assertEqual(a.rows[0][0]["state"], "normal")
        self.pose.assert_not_called()
        self.photo.assert_not_called()

    def test_completed_result_then_new_plane(self):
        old = self.completed_session()
        self.app.close()
        self.open_window()
        self.assertEqual(self.app.page, 2)
        labels = list(self.labels(self.app.report_body))
        self.assertIn("联合标定通过", labels)
        self.assertIn("右下点验证误差", labels)
        self.assertEqual(self.app.session.previous, old.previous)
        self.app.tabs[0].invoke()
        self.measure()
        latest = Session(self.directory)
        self.assertNotEqual(latest.source, old.source)
        self.assertEqual(self.app.session.source, latest.source)
        self.assertIsNone(latest.result)
        self.assertEqual(latest.poses, [None]*5)
        self.assertIsNone(latest.photo)
        self.app.tabs[2].invoke()
        self.assertIn("等待机械臂对点", list(self.labels(self.app.report_body)))
        self.assertFalse(old.previous.exists())
        self.assertFalse(old.yaml.exists())

    def test_failed_recalibration_preserves_session(self):
        old = self.completed_session()
        previous = {p: p.read_bytes() for p in self.directory.rglob("*") if p.is_file()}
        self.app.tabs[0].invoke()
        self.shot.return_value = np.zeros_like(self.board)
        self.measure()
        self.assertIn("未标定", self.app.board_message["text"])
        self.assertEqual(self.app.session.previous, old.previous)
        self.assertEqual({p: p.read_bytes() for p in self.directory.rglob("*") if p.is_file()}, previous)
        self.assertIsNotNone(Session(self.directory).result)

    def test_switch_releases_preview_before_photograph(self):
        self.measure()
        closed = Event()

        def frames():
            try:
                while True:
                    sleep(.01)
                    yield self.board
            finally:
                closed.set()

        a = self.app
        self.preview.side_effect = frames
        a.live_btn.invoke()
        self.wait_for(lambda: a.packet is not None)
        self.assertFalse(closed.is_set())
        a.tabs[1].invoke()
        self.wait_for(lambda: a.page == 1)
        self.assertTrue(closed.is_set())
        self.assertIsNone(a.preview)
        a.shot.invoke()
        self.wait_for(lambda: a.work is None)
        self.photo.assert_called_once()
        self.pose.assert_not_called()


if __name__ == "__main__":
    unittest.main()
