"""在隔离目录里操作真实窗口控件，模拟相机与机械臂。"""

from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic, sleep
import tkinter as tk
import unittest
from unittest.mock import patch

import numpy as np

import hand
from app import App
from grip_history import load_grips
from heights import load_heights
from test_heights import frame, receive


def board_stream(app, model):
    # 用清晰的黑白棋盘走完整标定流程，绝不打开摄像头。
    image = np.full((720, 1280, 3), 255, np.uint8)
    for i in range(7):
        for j in range(i % 2, 10, 2):
            x, y = 180 + j * 60, 100 + i * 60
            image[y:y + 60, x:x + 60] = 0
    # 模拟连续画面，长时间加载测试也必须满足相机在线检查。
    frame_id = 0
    while not app.stop.is_set():
        frame_id += 1
        app.packet = (frame_id, image, image, 10, monotonic())
        app.stop.wait(0.1)


class MockHand:
    limits = [250] * 3

    def __init__(self, angles=None):
        self.angles = list(hand.ZERO_DEG if angles is None else angles)

    def connect(self):
        pass

    def send(self, finger, angle, setting):
        self.angles[finger - 1] = angle

    def read(self, verify=True):
        return dict(angles_deg=self.angles.copy(), currents_ma=[0, 0, 0],
                    normal_raw_n=[0.0] * 3, temperature_c=[35] * 3, velocity_raw=[0] * 3)

    def close(self):
        pass

    def fresh(self):
        return self.read()


def simulated_trial(*args):
    hand.run_trial(*args, factory=MockHand)


def failed_home(ball, control, pulse, output, homing):
    output.send(("error", "归零反馈中断"))
    output.close()


class WindowTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.results = Path(temp.name) / "标定结果"
        self.errors = self.enterContext(patch("app.messagebox.showerror"))
        self.confirm = self.enterContext(patch("app.messagebox.askyesno", return_value=False))
        self.reader = self.enterContext(patch("app.read_pose"))
        self.enterContext(patch.object(App, "stream", board_stream))
        self.open_app()

    def tearDown(self):
        self.app.close()

    def open_app(self):
        root = tk.Tk()
        root.withdraw()
        self.app = App(root, None, self.results)
        self.wait_for(lambda: self.app.raw is not None)

    def wait_for(self, ready):
        deadline = monotonic() + 6
        while not ready():
            self.assertLess(monotonic(), deadline, "界面没有在预期时间内完成操作")
            self.app.root.update()
            sleep(0.01)

    def calibrate(self):
        self.wait_for(lambda: self.app.go["state"] == "normal")
        self.app.go.invoke()
        self.assertIsNotNone(self.app.job)
        self.wait_for(lambda: self.app.job is None)
        self.assertIsNotNone(self.app.plane)

    def record(self, key, z, **options):
        self.reader.return_value = receive(frame(z, **options))
        self.app.height_buttons[key].invoke()
        self.assertEqual(self.app.go["state"], "disabled")
        self.assertTrue(all(b["state"] == "disabled" for b in self.app.height_buttons.values()))
        self.wait_for(lambda: self.app.height_job is None)

    def test_record_and_reopen(self):
        self.app.height_buttons["baseball"].invoke()
        self.reader.assert_not_called()
        self.calibrate()
        values = {"baseball": 74.12345, "tennis": 67.4, "pingpong": 43.8}
        for ball, z in values.items():
            self.record(ball, z)
        self.confirm.assert_not_called()
        self.app.close()
        self.open_app()
        self.app.reuse.invoke()
        self.assertIsNotNone(self.app.plane)
        for ball, z in values.items():
            self.assertEqual(self.app.height_values[ball]["text"], f"{z:.3f} mm")
            self.assertEqual(self.app.heights[ball]["z_mm"], z)
        self.errors.assert_not_called()

    def test_recalibration_keeps_all_heights(self):
        self.calibrate()
        for ball, z in (("baseball", 75.36), ("tennis", 74.71), ("pingpong", 63.59)):
            self.record(ball, z)
        heights = load_heights(self.results)
        self.calibrate()
        self.assertNotEqual(self.app.saved.name, heights["baseball"]["calibration"])
        self.assertEqual(load_heights(self.results), heights)
        self.assertNotIn("其他标定", self.app.height_note["text"])
        panel = self.app.grip
        for ball in heights:
            panel.choices[ball].invoke()
            self.assertEqual(panel.ball, ball)
            self.assertEqual(panel.home["state"], "normal")
            self.assertEqual(panel.start["state"], "disabled")
        self.confirm.assert_not_called()
        self.errors.assert_not_called()

    def test_home_requires_active_plane_and_selected_height(self):
        with patch("grip_panel.mp.Process") as process:
            self.calibrate()
            panel = self.app.grip
            panel.select("baseball")
            self.assertEqual(panel.home["state"], "disabled")
            panel.begin(homing=True)
            self.record("baseball", 75.36)
            self.app.close()
            self.open_app()
            panel = self.app.grip
            panel.select("baseball")
            self.assertEqual(panel.home["state"], "disabled")
            panel.begin(homing=True)
            process.assert_not_called()
        self.errors.assert_not_called()

    def test_repeat_cancel_and_change_frame(self):
        self.calibrate()
        self.record("tennis", 66.1)
        self.record("tennis", 64.5)
        self.assertEqual(self.app.heights["tennis"]["z_mm"], 66.1)
        self.record("pingpong", 42.5, current_user_id=2)
        self.assertNotIn("pingpong", self.app.heights)
        self.assertEqual(self.confirm.call_count, 2)
        self.confirm.return_value = True
        self.record("tennis", 65.0)
        self.assertEqual(load_heights(self.results)["tennis"]["z_mm"], 65.0)
        self.errors.assert_not_called()

    def test_failure_keeps_previous(self):
        self.calibrate()
        self.record("baseball", 72.1)
        self.reader.side_effect = TimeoutError("超时")
        self.record("baseball", 1.0)
        self.errors.assert_called_once()
        self.assertEqual(self.app.height_buttons["baseball"]["state"], "normal")
        self.assertEqual(load_heights(self.results)["baseball"]["z_mm"], 72.1)

    def test_failed_home_keeps_start_disabled(self):
        self.calibrate()
        self.record("tennis", 74.71)
        self.calibrate()
        panel = self.app.grip
        panel.choices["tennis"].invoke()
        with patch("grip_panel.run_trial", failed_home):
            panel.home.invoke()
            self.assertTrue(panel.busy)
            self.wait_for(lambda: not panel.busy)
            self.assertEqual(panel.start["state"], "disabled")
            self.assertEqual(panel.home["state"], "normal")
            self.assertIn("归零反馈中断", panel.note["text"])
            self.assertEqual(load_grips(self.results), {})

    def test_manual_load(self):
        self.calibrate()
        self.record("baseball", 75.36)
        self.record("tennis", 74.71)
        panel = self.app.grip
        panel.choices["tennis"].invoke()
        with patch("grip_panel.run_trial", simulated_trial):
            self.assertEqual(panel.start["state"], "disabled")
            panel.start.invoke()
            self.assertFalse(panel.busy)
            self.assertEqual(panel.home["state"], "normal")
            panel.home.invoke()
            self.assertTrue(panel.busy)
            self.assertEqual(panel.start["state"], "disabled")
            self.wait_for(lambda: not panel.busy and panel.start["state"] == "normal")
            self.assertEqual(load_grips(self.results), {})
            panel.start.invoke()
        self.assertTrue(panel.busy)
        self.assertEqual(panel.home["state"], "disabled")
        self.assertEqual(self.app.go["state"], "disabled")
        panel.choices["baseball"].invoke()
        self.assertEqual(panel.ball, "tennis")
        self.wait_for(lambda: "加载中" in panel.note["text"])
        self.wait_for(lambda: "设定 201" in panel.note["text"])
        panel.pause.invoke()
        self.assertEqual(panel.resume["state"], "normal")
        self.assertEqual(load_grips(self.results), {})
        panel.resume.invoke()
        self.wait_for(lambda: "设定 202" in panel.note["text"])
        panel.pause.invoke()
        panel.end.invoke()
        self.wait_for(lambda: not panel.busy)
        self.assertEqual(panel.start["state"], "disabled")
        self.assertEqual(panel.home["state"], "normal")
        self.errors.assert_not_called()
        data = load_grips(self.results)
        self.assertEqual(list(data), ["tennis"])
        self.assertEqual(data["tennis"]["height"]["z_mm"], 74.71)
        self.assertEqual(data["tennis"]["start_deg"], list(hand.ZERO_DEG))
        self.assertEqual(data["tennis"]["drive_setting"], 202)
        heights = load_heights(self.results)
        self.calibrate()
        self.assertEqual(load_heights(self.results), heights)
        self.assertEqual(load_grips(self.results), data)
        self.assertIn("上次设定 202", panel.note["text"])
        self.app.close()
        self.open_app()
        self.app.reuse.invoke()
        self.app.grip.choices["tennis"].invoke()
        self.assertEqual(self.app.grip.start["state"], "disabled")
        self.assertIn("上次设定 202", self.app.grip.note["text"])
        self.confirm.return_value = True
        self.record("tennis", 74.5)
        self.assertIn("74.500 mm", self.app.grip.note["text"])
        self.assertIn("上次设定 202", self.app.grip.note["text"])
        self.record("tennis", 74.5, current_user_id=2)
        self.assertIn("工具或用户坐标系不同", self.app.height_note["text"])
        self.assertIn("工具或用户坐标系不同", self.app.grip.note["text"])
        self.assertNotIn("上次设定 202", self.app.grip.note["text"])
        self.assertEqual(load_grips(self.results), data)
        self.errors.assert_not_called()


if __name__ == "__main__":
    unittest.main()
