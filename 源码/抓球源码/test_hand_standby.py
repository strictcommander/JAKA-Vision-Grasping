"""仅使用模拟设备，在独立子进程验证待机与交接。"""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from functools import partial
import multiprocessing as mp
from threading import Event
from time import monotonic, sleep
from unittest import TestCase
from unittest.mock import patch

import grip_motion as gm
from test_grip_motion import BadLink, Device, profiles


class StandbyDevice(Device):
    def __init__(self, counters):
        super().__init__(profiles()["pingpong"])
        self.counters = counters
        self.angles[:] = [22., 12., 20.]

    def connect(self):
        self.counters[0] += 1
        if self.counters[0] != 1:
            raise RuntimeError("重复连接")

    def read(self, verify=True):
        self.counters[1] += 1
        if self.counters[4] == 1:
            self.currents[0] = 250
        elif self.counters[4] == 2:
            self.counters[4] = 0
            raise TimeoutError("模拟短暂失联")
        return super().read(verify)

    def send(self, finger, target, power):
        self.counters[2] += 1
        super().send(finger, target, power)

    def close(self):
        self.counters[3] += 1


class StandbyTests(TestCase):
    def setUp(self):
        self.balls = profiles()
        self.profile = self.balls["baseball"]
        self.counters = mp.get_context("spawn").RawArray("i", 5)
        self.standby = gm.HandStandby(self.profile, factory=partial(StandbyDevice, self.counters))
        self.addCleanup(self.close_if_open)

    def close_if_open(self):
        if not self.standby._closed.is_set():
            self.standby.close()

    def until(self, condition):
        deadline = monotonic() + 3
        while not condition():
            self.assertLess(monotonic(), deadline, self.standby.error)
            sleep(.01)

    def test_prepare_in_background_stays_read_only_and_reuses_child(self):
        self.assertFalse(self.standby.ready())
        with ThreadPoolExecutor(1) as pool:
            pool.submit(self.standby.prepare).result()
        self.assertTrue(self.standby.ready())
        proc = self.standby._hand.process
        before = self.counters[1]
        sleep(.6)
        self.assertGreater(self.counters[1], before)
        self.assertTrue(self.standby.ready())
        self.assertEqual(self.counters[2], 0)
        events = []
        hand = self.standby.take(self.balls["pingpong"], Event(), speed=10.)
        self.assertFalse(self.standby.ready())
        self.standby.close()
        hand.trace = lambda *row: events.append(row)
        with hand:
            self.assertIs(hand.process, proc)
            self.assertEqual(self.counters[2], 0)
            hand.open()
            self.assertGreater(self.counters[2], 0)
            self.assertEqual(hand.profile.ball, "pingpong")
            self.assertEqual(hand.grip()["stable_fingers"], (1, 2, 3))
            hand.release()
        self.assertFalse(proc.is_alive())
        self.assertEqual(self.counters[0], 1)
        self.assertEqual(self.counters[3], 1)
        self.assertIn("预连接复核反馈", [row[1] for row in events])
        self.assertIn("松手停稳", [row[1] for row in events])
        with self.assertRaises(RuntimeError):
            self.standby.take(self.profile, Event())
        with self.assertRaises(RuntimeError):
            with hand:
                self.fail()

    def test_close_prepared_without_motion(self):
        self.standby.prepare()
        self.standby.close()
        self.standby.close()
        self.assertEqual(self.counters[2:4], [0, 1])
        self.assertFalse(self.standby.ready())
        self.assertFalse(self.standby._hand.process.is_alive())

    def test_worker_refuses_motion_before_activation(self):
        self.standby.prepare()
        with self.assertRaisesRegex(RuntimeError, "不能操作三指"):
            self.standby._hand.open()
        self.standby.close()
        self.assertEqual(self.counters[2:4], [0, 1])

    def test_reject_bad_request_before_handoff(self):
        self.standby.prepare()
        with self.assertRaisesRegex(ValueError, "坐标系"):
            self.standby.take(replace(self.profile, current_user_id=3), Event())
        with self.assertRaisesRegex(ValueError, "速度"):
            self.standby.take(self.profile, Event(), speed=11)
        with self.assertRaisesRegex(ValueError, "暂停"):
            self.standby.take(self.profile, Event(), on_pause=lambda _: None)
        cancel = Event()
        cancel.set()
        with self.assertRaisesRegex(RuntimeError, "停止"):
            self.standby.take(self.profile, cancel)
        self.assertTrue(self.standby.ready())
        self.assertEqual(self.counters[2], 0)

    def test_cancel_after_handoff_releases_process(self):
        self.standby.prepare()
        cancel = Event()
        hand = self.standby.take(self.profile, cancel)
        cancel.set()
        with self.assertRaisesRegex(RuntimeError, "停止"):
            with hand:
                self.fail()
        self.assertFalse(hand.process.is_alive())
        self.assertEqual(self.counters[2:4], [0, 1])

    def test_fault_in_standby(self):
        self.standby.prepare()
        self.counters[4] = 1
        self.until(lambda: self.standby.error)
        self.assertFalse(self.standby.ready())
        with self.assertRaisesRegex(RuntimeError, "保护上限"):
            self.standby.take(self.profile, Event())
        self.standby.close()
        self.assertIn("保护上限", self.standby.error)
        self.assertEqual(self.counters[2:4], [0, 1])

    def test_failed_prepare_can_close_without_repeating_fault(self):
        standby = gm.HandStandby(self.profile, factory=BadLink)
        with self.assertRaisesRegex(RuntimeError, "模拟断线"):
            standby.prepare()
        self.assertFalse(standby.ready())
        self.assertIn("模拟断线", standby.error)
        standby.close()
        self.assertFalse(standby._hand.process.is_alive())

    def test_failed_exit_is_reported_separately(self):
        self.standby.prepare()
        self.counters[4] = 1
        self.until(lambda: self.standby.error)
        # 子进程已交回故障，模拟设备关闭时另有异常退出。
        process = self.standby._hand.process
        with patch.object(type(process), "exitcode", 1):
            with self.assertRaisesRegex(RuntimeError, "退出异常"):
                self.standby.close()
        self.assertFalse(process.is_alive())
        self.assertIn("保护上限", self.standby.error)

    def test_pause_and_resume_belong_to_current_task(self):
        self.standby.prepare()
        self.counters[4] = 2
        self.until(lambda: not self.standby.ready())
        self.until(self.standby.ready)
        events = []
        with self.standby.take(self.profile, Event(), on_pause=lambda _: events.append("暂停"),
                               on_resume=lambda: events.append("恢复")):
            self.assertFalse(events)
            self.counters[4] = 2
            self.until(lambda: len(events) >= 2)
            self.assertEqual(events, ["暂停", "恢复"])
        self.assertEqual(self.counters[2:4], [0, 1])
