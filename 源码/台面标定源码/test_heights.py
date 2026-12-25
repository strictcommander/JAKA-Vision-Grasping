"""用模拟状态帧和独立临时目录测试三球高度，不连接机械臂。"""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import ANY, patch

from heights import load_heights, read_pose, save_height


def frame(z=75.78876, **changes):
    data = {
        "len": 0, "errcode": "0x0", "enabled": True, "powered_on": 1,
        "inpos": True, "curr_tcp_trans_vel": 0.0, "drag_status": False,
        "emergency_stop": 0, "protective_stop": 0, "on_soft_limit": 0,
        "current_user_id": 1, "current_tool_id": 2,
        "actual_position": [47.2, 228.3, z, 177.28, 1.07, 89.42],
        "position": [47.2, 228.3, 75.77, 177.28, 1.07, 89.42],
        **changes,
    }
    # 协议的帧长包含 len 字段本身。
    packet = json.dumps(data).encode()
    while data["len"] != len(packet):
        data["len"] = len(packet)
        packet = json.dumps(data).encode()
    return packet


def receive(*chunks):
    with patch("heights.CONTROLLER", ("192.0.2.1", 10000)), patch("heights.socket.create_connection") as connect:
        stream = connect.return_value
        stream.__enter__.return_value = stream
        stream.recv.side_effect = (*chunks, b"")
        pose = read_pose()
        connect.assert_called_once_with(("192.0.2.1", 10000), timeout=ANY)
        stream.send.assert_not_called()
        stream.sendall.assert_not_called()
        return pose


class PoseTest(unittest.TestCase):
    def test_missing_or_invalid_controller_never_connects(self):
        for ip in ("", "invalid"):
            with self.subTest(ip=ip), patch("heights.CONTROLLER", (ip, 10000)):
                with patch("heights.socket.create_connection") as connect:
                    with self.assertRaisesRegex(ValueError, "JAKA_IP"):
                        read_pose()
                    connect.assert_not_called()

    def test_fragmented_and_concatenated(self):
        packet = frame()
        pose = receive(packet[:4], packet[4:137], packet[137:] + frame(99.0))
        self.assertEqual(pose["z_mm"], 75.78876)
        self.assertEqual(pose["actual_position"], [47.2, 228.3, 75.78876, 177.28, 1.07, 89.42])
        self.assertEqual((pose["current_user_id"], pose["current_tool_id"]), (1, 2))

    def test_disconnected_mid_frame(self):
        with self.assertRaises(OSError):
            receive(frame()[:-1])

    def test_invalid_feedback(self):
        for change in ({"inpos": False}, {"errcode": "0x1"}, {"emergency_stop": 1},
                       {"curr_tcp_trans_vel": 0.2}, {"drag_status": True},
                       {"current_tool_id": None}, {"current_user_id": -1},
                       {"powered_on": 0}, {"protective_stop": 1}, {"on_soft_limit": 1},
                       {"actual_position": None}, {"actual_position": [0, 0, 0]},
                       {"z": True}, {"z": float("nan")}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                receive(frame(**change))

    def test_timeout_and_wrong_length(self):
        with self.assertRaises(TimeoutError):
            receive(TimeoutError())
        with self.assertRaises(ValueError):
            receive(frame().replace(b'"len": ', b'"len": 9'))


class StorageTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.results = Path(temp.name)
        self.calibration = self.results / "20261224_191951_040339"
        self.calibration.mkdir()

    def record(self, ball, z):
        save_height(self.results, self.calibration, ball, receive(frame(z)))

    def test_three_balls_and_repeat(self):
        self.assertEqual(load_heights(self.results), {})
        values = {"baseball": 75.78876, "tennis": 0.0, "pingpong": -12.25}
        for ball, z in values.items():
            self.record(ball, z)
        saved = load_heights(self.results)
        self.assertEqual(set(saved), set(values))
        for ball, z in values.items():
            self.assertEqual(saved[ball]["ball"], ball)
            self.assertEqual(saved[ball]["z_mm"], z)
            self.assertEqual(saved[ball]["calibration"], self.calibration.name)
        self.record("tennis", 45.125)
        reopened = load_heights(self.results)
        self.assertEqual(reopened["tennis"]["z_mm"], 45.125)
        for ball in ("baseball", "pingpong"):
            self.assertEqual(reopened[ball], saved[ball])

    def test_damaged_latest_record(self):
        self.record("baseball", 52.0)
        first, = self.results.rglob("*.json")
        original = first.read_bytes()
        self.record("baseball", 51.0)
        latest, = set(self.results.rglob("*.json")) - {first}
        self.assertEqual(first.read_bytes(), original)
        latest.write_text("{", encoding="utf-8")
        with self.assertRaises(ValueError):
            load_heights(self.results)

    def test_interrupted_write(self):
        self.record("pingpong", 30.0)
        folder = self.results / "抓取高度"
        (folder / "乒乓球_备份.json").write_text("{}", encoding="utf-8")
        (folder / "乒乓球_00000002.tmp").touch()
        with patch("heights.os.fsync", side_effect=OSError("写入失败")), self.assertRaises(OSError):
            self.record("pingpong", 31.0)
        self.assertEqual(load_heights(self.results)["pingpong"]["z_mm"], 30.0)
        self.record("pingpong", 32.0)
        self.assertEqual(load_heights(self.results)["pingpong"]["z_mm"], 32.0)


if __name__ == "__main__":
    unittest.main()
