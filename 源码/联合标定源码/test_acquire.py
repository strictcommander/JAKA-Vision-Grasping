"""使用模拟机械臂反馈和相机流测试采集，不访问硬件。"""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import call, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "台面标定源码"))
import acquire


def pose(x=0, y=0, z=75, rx=180, tool=2, user=1):
    return dict(actual_position=[x, y, z, rx, 0, 90], current_tool_id=tool,
                current_user_id=user, z_mm=z, recorded_at="2026-12-24T21:05:00+08:00")


class ReadPoseTest(unittest.TestCase):
    def setUp(self):
        self.read = self.enterContext(patch.object(acquire, "read_pose"))
        self.sleep = self.enterContext(patch.object(acquire, "sleep"))

    def test_final_reading_with_angle_wrap(self):
        result = pose(x=0.5, rx=-179.8)
        self.read.side_effect = [pose(rx=179.7), pose(x=0.25), result]
        self.assertIs(acquire.read_still_pose(), result)
        self.assertEqual(self.read.call_count, 3)
        self.assertEqual(self.sleep.call_args_list, [call(0.175), call(0.175)])

    def test_changes_rejected(self):
        for samples in ([pose(), pose(x=0.3), pose(x=0.6)],
                        [pose(), pose(x=0.4, y=0.4), pose()],
                        [pose(), pose(), pose(z=74)],
                        [pose(rx=179.7), pose(rx=-179.7), pose()],
                        [pose(), pose(user=2), pose()],
                        [pose(), pose(), pose(tool=3)]):
            with self.subTest(samples=samples):
                self.read.side_effect = samples
                with self.assertRaises(ValueError):
                    acquire.read_still_pose()

    def test_failure_stops_sampling(self):
        self.read.side_effect = [pose(), TimeoutError("读取超时"), pose()]
        with self.assertRaises(TimeoutError):
            acquire.read_still_pose()
        self.assertEqual(self.read.call_count, 2)


class CameraTest(unittest.TestCase):
    def setUp(self):
        self.camera = self.enterContext(patch.object(acquire.cv, "VideoCapture"))
        self.enumerate = self.enterContext(patch.object(acquire.cv.videoio_registry, "enumerateDevices"))
        self.device = SimpleNamespace(backend=acquire.cv.CAP_DSHOW, cam_name="FF-Camera", cam_idx=3)
        self.enumerate.return_value = [SimpleNamespace(backend=0, cam_name="FF-Camera"),
                                       SimpleNamespace(backend=acquire.cv.CAP_DSHOW, cam_name="内置相机"),
                                       self.device]
        self.stream = self.camera.return_value
        self.stream.isOpened.return_value = True

    def test_one_original_frame(self):
        frame = np.zeros((720, 1280, 3), dtype=np.uint8)
        self.stream.read.return_value = True, frame
        self.assertIs(acquire.capture_table(), frame)
        self.camera.assert_called_once_with(3, acquire.cv.CAP_DSHOW)
        self.assertEqual(self.stream.set.call_args_list, [
            call(acquire.cv.CAP_PROP_FRAME_WIDTH, 1280),
            call(acquire.cv.CAP_PROP_FRAME_HEIGHT, 720)])
        self.stream.read.assert_called_once()
        self.stream.release.assert_called_once()

    def test_no_other_device(self):
        for devices in (self.enumerate.return_value[:2], [self.device, self.device]):
            self.enumerate.return_value = devices
            with self.assertRaisesRegex(RuntimeError, "FF-Camera"):
                acquire.capture_table()
        self.camera.assert_not_called()

    def test_busy_camera(self):
        self.stream.isOpened.return_value = False
        with self.assertRaisesRegex(RuntimeError, "关闭.*台面标定"):
            acquire.capture_table()
        self.stream.read.assert_not_called()
        self.stream.release.assert_called_once()

    def test_invalid_frames(self):
        for reply in ((False, None), (True, None), (True, np.zeros((480, 640, 3), np.uint8)),
                      (True, np.zeros((720, 1280), np.uint8)), (True, np.zeros((720, 1280, 3), np.uint16))):
            self.stream.reset_mock()
            self.stream.read.return_value = reply
            with self.assertRaisesRegex(RuntimeError, "关闭.*台面标定"):
                acquire.capture_table()
            self.stream.release.assert_called_once()

    def test_driver_exception_releases_camera(self):
        self.stream.read.side_effect = acquire.cv.error("驱动报错")
        with self.assertRaisesRegex(RuntimeError, "关闭.*台面标定"):
            acquire.capture_table()
        self.stream.release.assert_called_once()


if __name__ == "__main__":
    unittest.main()
