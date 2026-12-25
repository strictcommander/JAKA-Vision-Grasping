"""离线模拟发令、过流和跨进程日志。全部使用虚拟灵巧手。"""

from threading import Event
from time import perf_counter
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import grip_motion as gm
from test_grip_motion import Device, EmptyDevice, profiles


class TraceTests(unittest.TestCase):
    fault = "电流达到保护上限，三指电流 [171, 263, 0] mA，停止加载。"

    def simulate(self, *, fault_at=None, tracing=True, device_type=Device):
        device = device_type()
        device.angles[:] = [22, 11, 19]
        clock = [0.]
        stop = SimpleNamespace(value=False)
        pulse = SimpleNamespace(value=0.)
        alive = SimpleNamespace(value=0.)
        responses, samples = [], []
        actions = iter(("open", "grip", "check_hold", "release"))
        release_start = None
        original = device.read

        def read(verify=True):
            samples.append((clock[0], verify))
            if release_start is not None and len(device.moves) - release_start == fault_at:
                raise RuntimeError(self.fault)
            return original(verify)

        def tick(delay):
            clock[0] += delay
            pulse.value = clock[0]
            self.assertLess(clock[0], 60)

        def recv():
            nonlocal release_start
            action = next(actions)
            if action == "release":
                release_start = len(device.moves)
            return action

        def send(message):
            responses.append(message)
            if message[0] == "release":
                stop.value = True

        device.read = read
        channel = SimpleNamespace(poll=lambda _: True, recv=recv, send=send, close=lambda: None)
        with patch.object(gm, "monotonic", lambda: clock[0]), patch.object(gm, "sleep", tick), \
                patch.object(gm, "perf_counter", lambda: 100. + clock[0]):
            gm._worker(device.profile, channel, stop, pulse, alive, lambda: device, 2., None, tracing)
        return responses, samples, device.moves

    def test_no_additional_io_or_different_control_results(self):
        for fault_at in (None, 0, 3):
            with self.subTest(fault_at=fault_at):
                rows, samples, moves = self.simulate(fault_at=fault_at)
                clean, reads, commands = self.simulate(fault_at=fault_at, tracing=False)
                self.assertEqual([r[:2] for r in rows], clean)
                self.assertEqual(samples, reads)
                self.assertEqual(moves, commands)

    def test_boundaries_and_first_last_commands(self):
        rows, _, moves = self.simulate()
        self.assertEqual([r[0] for r in rows], ["ready", "open", "grip", "check_hold", "release"])
        events = [row for _, _, batch in rows for row in batch]
        stamps = [at for at, _, _ in events]
        self.assertEqual(stamps, sorted(stamps))
        self.assertGreaterEqual(min(stamps), 100.)
        names = [name for _, name, _ in events]
        for prefix in ("张开", "松手"):
            self.assertEqual(names.count(prefix+"发令"), 3)
            self.assertLess(names.index(prefix+"前反馈"), names.index(prefix+"发令"))
            self.assertLess(names.index(prefix+"发令后首帧"), names.index(prefix+"停稳"))
        for finger in (1, 2, 3):
            commands = [(t+100., a, drive) for t, i, a, drive in moves[3:-3] if i == finger]
            logged = [(t, s) for t, name, s in events if name == "收紧发令" and f"第 {finger} 指" in s]
            self.assertEqual(len(logged), 2)
            for (stamp, angle, drive), (at, text) in zip((commands[0], commands[-1]), logged):
                self.assertEqual(at, stamp)
                self.assertIn(f"目标 {angle:g}°，驱动设定 {drive}", text)

    def test_current_fault_before_and_after_release(self):
        for count in (0, 3):
            with self.subTest(count=count):
                rows, _, _ = self.simulate(fault_at=count)
                kind, reason, events = rows[-1]
                self.assertEqual((kind, reason), ("error", self.fault))
                self.assertEqual(sum(row[1] == "松手发令" for row in events), count)
                self.assertEqual(events[-1][1], "松手异常")
                self.assertIn(self.fault, events[-1][2])
                self.assertIn(f"正常返回 {count} 次", events[-1][2])

    def test_missed_grip_does_not_claim_success(self):
        rows, _, _ = self.simulate(device_type=EmptyDevice)
        self.assertTrue(rows[2][1]["missed"])
        self.assertEqual(rows[2][1]["reason"], "受阻不足三指")
        details = [text for _, key, text in rows[2][2] if key == "逐指停发原因"]
        self.assertEqual(len(details), 3)
        for detail in details:
            self.assertIn("关节安全角度上限", detail)
            self.assertIn("未计入受阻", detail)
        self.assertEqual(rows[2][2][-1][1], "收紧未确认抓稳")
        self.assertEqual(rows[-1][0], "release")

    def test_trace_failure_does_not_cancel(self):
        cancel = Event()
        hand = gm.Gripper(profiles()["baseball"], cancel, factory=Device)
        def broken(*args):
            raise OSError("模拟日志异常")
        hand.trace = broken
        hand._publish([(1., "松手发令", "测试")])
        self.assertEqual(hand.trace_error, "模拟日志异常")
        self.assertIsNone(hand.error)
        self.assertFalse(cancel.is_set())

    def test_spawn_only_passes_records_and_uses_shared_timebase(self):
        events = []
        hand = gm.Gripper(profiles()["baseball"], Event(), factory=Device, speed=10.)
        hand.trace = lambda *row: events.append(row)
        start = perf_counter()
        with hand:
            hand.open()
            hand.grip()
            self.assertTrue(gm.at_zero(hand.release()))
        end = perf_counter()
        self.assertIn("松手停稳", [r[1] for r in events])
        self.assertTrue(all(start <= at <= end for at, _, _ in events))


if __name__ == "__main__":
    unittest.main()
