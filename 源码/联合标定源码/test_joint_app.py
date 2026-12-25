"""仅在隔离的临时目录，用合成图片和模拟位置走完整个界面。"""
import tempfile
from pathlib import Path
from time import monotonic, sleep
import tkinter as tk
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

import joint_app as ui
from plane import fit, save_result, SIZE
from test_registration import CORNERS, pose


class AppTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        directory = Path(temp.name) / "模拟台面"
        frame = np.zeros((720, 1280, 3), np.uint8)
        grid = [[200 + i*50, 500 - j*50] for j in range(6) for i in range(9)]
        save_result(directory, frame, fit(grid))
        self.robot = self.enterContext(patch("joint_app.read_still_pose"))
        self.camera = self.enterContext(patch("joint_app.capture_table", return_value=frame))
        self.root = tk.Tk()
        self.root.withdraw()
        self.app = ui.App(self.root, directory)
        self.addCleanup(self.app.close)
        self.root.update()
        self.robot.assert_not_called()
        self.camera.assert_not_called()

    def click(self, btn):
        btn.invoke()
        deadline = monotonic()+4
        while self.app.work:
            self.assertLess(monotonic(), deadline)
            self.root.update()
            sleep(.01)

    def test_workflow(self):
        a = self.app
        self.robot.return_value = pose(0)
        self.click(a.rows[0][0])
        self.camera.assert_not_called()
        self.assertEqual(a.session.poses[0], pose(0))
        a.reload_btn.invoke()
        self.click(a.shot)
        self.assertEqual(a.solve_btn["state"], "disabled")
        with patch.object(a.canvas, "winfo_width", return_value=1280), \
                patch.object(a.canvas, "winfo_height", return_value=800):
            a.draw()
            self.assertEqual(a.viewport, (0,40,*SIZE))
            self.assertIsNone(a.pixel(SimpleNamespace(x=320, y=3)))
            for ix,(u,v) in enumerate(CORNERS):
                e = SimpleNamespace(x=u, y=v+40)
                a.move(e)
                a.mark(e)
                if ix == 0:
                    a.undo.invoke()
                    self.assertFalse(a.session.pixels)
                    a.mark(e)
            for ix in range(1,5):
                self.robot.return_value = pose(ix)
                self.robot.return_value["actual_position"][5] += (7.02, 3, 2, 4)[ix-1]
                self.click(a.rows[ix][0])
                self.assertIsNotNone(a.session.poses[ix])
            self.assertEqual(a.solve_btn["state"], "normal")
            a.solve_btn.invoke()
            self.assertIn("已保存", a.hint["text"])
            self.assertIn("三指中心", a.hint["text"])
            self.assertIn("7.0°", a.hint["text"])
            a.reload_btn.invoke()
            self.assertEqual(a.rows[0][0]["state"], "disabled")
            a.move(e)
            self.assertIn("机械臂", a.xy["text"])
        self.assertEqual(self.robot.call_count, 5)
        self.camera.assert_called_once()

    def test_error(self):
        a = self.app
        self.robot.side_effect = ValueError("请停稳")
        self.click(a.rows[0][0])
        self.assertIn("请停稳", a.hint["text"])
        self.assertIsNone(a.session.previous)
        self.assertEqual(a.rows[0][0]["state"], "normal")
        self.assertEqual(a.solve_btn["state"], "disabled")
        self.camera.assert_not_called()
