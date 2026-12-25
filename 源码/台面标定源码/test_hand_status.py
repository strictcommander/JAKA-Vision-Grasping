"""模拟厂商状态缓存和时钟，不连接硬件。"""

import unittest
from unittest.mock import Mock, patch

import hand


class HandStatusTest(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.device = hand.Hand()
        self.device.temps = [85] * 3
        self.device.limits = [250] * 3
        self.device.version = Mock(return_value=hand.FIRMWARE)
        self.data = dict(error_code=[0] * 3, motor_temperature=[32, 34, 33],
                         joint_degree=[18, 6, 13], motor_current=[10, -20, 0],
                         normal_pressure=[0] * 3, motor_velocity=[0] * 3)
        self.device.values = self.data.__getitem__
        for name, impl in (("monotonic", lambda: self.now), ("sleep", self.elapse)):
            timer = patch.object(hand, name, impl)
            timer.start()
            self.addCleanup(timer.stop)

    def elapse(self, dt):
        self.now = round(self.now + dt, 6)
        self.assertLess(self.now, 1, "等待反馈没有截止时间")

    def test_discard_empty_packet(self):
        self.device.values = lambda key: [0] * 3 if self.now == 0 else self.data[key]
        result = self.device.read()
        self.assertGreater(self.now, 0)
        self.assertEqual(result["angles_deg"], self.data["joint_degree"])
        self.assertEqual(result["currents_ma"], self.data["motor_current"])

    def test_discard_incomplete_read_at_either_end(self):
        good = self.data["motor_temperature"]
        for first in ([good, [32, 0, 33]], [[0, 34, 33], good]):
            with self.subTest(first=first):
                self.now = 0
                temps = iter([*first, good, good])

                def values(key):
                    if key == "motor_temperature":
                        return next(temps)
                    return [0] * 3 if self.now == 0 else self.data[key]

                self.device.values = values
                self.assertEqual(self.device.read(verify=False)["angles_deg"], [18, 6, 13])
        self.device.version.assert_not_called()

    def test_valid_zero_angles(self):
        self.data.update(joint_degree=[0] * 3, motor_current=[0] * 3)
        self.assertEqual(self.device.read()["angles_deg"], [0, 0, 0])
        self.assertEqual(self.now, 0)

    def test_io_failure_aborts_read(self):
        def values(key):
            if key == "motor_current":
                raise OSError("读取中断")
            return self.data[key]

        self.device.values = values
        with self.assertRaisesRegex(OSError, "读取中断"):
            self.device.read()
        self.assertEqual(self.now, 0)

    def test_faults_abort_immediately(self):
        for key, values, reason in (("error_code", [0, 1, 0], "故障"),
                                    ("motor_current", [-250, 0, 0], "电流"),
                                    ("motor_current", [0, 0, 251], "电流"),
                                    ("motor_temperature", [0, 85, 34], "温度")):
            with self.subTest(key=key, values=values), patch.dict(self.data, {key: values}):
                with self.assertRaisesRegex(RuntimeError, reason):
                    self.device.read()
                self.assertEqual(self.now, 0)

    def test_no_status_within_shared_deadline(self):
        # 查询版本占用的时间也必须算在 150 ms 内。
        def version(*_):
            self.elapse(0.1)
            return hand.FIRMWARE

        self.device.version.side_effect = version
        self.device.values = lambda key: [0] * 3
        with self.assertRaisesRegex(RuntimeError, "150 ms"):
            self.device.read()
        self.assertAlmostEqual(self.now, 0.15)

    def test_deadline_during_read(self):
        def values(key):
            if key == "motor_velocity":
                self.elapse(0.15)
            return self.data[key]

        self.device.values = values
        with self.assertRaisesRegex(RuntimeError, "150 ms"):
            self.device.read()


if __name__ == "__main__":
    unittest.main()
