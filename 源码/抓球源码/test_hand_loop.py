"""自动抓取复用三指会话。只使用模拟设备、模拟球位和虚拟时钟。"""

from dataclasses import replace
from threading import Event
from unittest import TestCase
from unittest.mock import Mock, patch

import grip_motion as gm
from test_grip_motion import Device, profiles


class SingleSessionDevice(Device):
    """同一会话中禁止再次初始化，反馈复核仍沿用模拟器的独立新读数。"""

    def connect(self):
        if hasattr(self, "started"):
            raise RuntimeError("重复初始化了手设备。")
        self.started = True


class LoopTests(TestCase):
    def setUp(self):
        self.now = 0.
        self.enterContext(patch.object(gm, "monotonic", lambda: self.now))
        self.enterContext(patch.object(gm, "sleep", self.advance))
        self.profiles = profiles()
        self.hand = Device()
        self.guard = Mock()
        self.motion = gm._Motion(self.hand, self.profiles["baseball"], self.guard, speed=5.)

    def advance(self, interval):
        self.now += interval
        self.assertLess(self.now, 100.)

    def release(self):
        self.motion.execute("open")
        self.motion.execute("grip")
        self.motion.execute("release")

    def test_change_and_repeat_without_motion(self):
        self.release()
        for name in ("tennis", "pingpong", "pingpong", "baseball"):
            with self.subTest(name=name):
                profile = self.profiles[name]
                self.hand.stops[:] = profile.angles_deg
                self.hand.angles[:] = profile.start_deg
                count = len(self.hand.moves)
                with patch.object(self.hand, "fresh", side_effect=AssertionError("换球不重连")), \
                        patch.object(self.hand, "read", wraps=self.hand.read) as read:
                    self.motion.next_ball(profile)
                    read.assert_called_once_with(verify=True)
                self.assertEqual(len(self.hand.moves), count)
                self.assertEqual(self.motion.profile, profile)
                self.assertEqual(self.motion.open_angles, profile.start_deg)
                self.assertIsNone(self.motion.hold_targets)
                self.assertIsNone(self.motion.hold_angles)
                self.assertFalse(self.motion.hold_fingers)
                self.assertEqual(self.motion.sent, [None]*3)
                grip = self.motion.execute("grip")
                self.assertEqual(grip["stable_fingers"], (1, 2, 3))
                self.assertTrue(all(d <= gm.CLOSING_DRIVE[name] for _,_,_,d in self.hand.moves[count:]))
                self.assertTrue(gm.at_zero(self.motion.execute("release")))

    def test_skip_before_departure_without_moving(self):
        self.motion.execute("open")
        self.hand.velocity[1] = 1
        with self.assertRaisesRegex(RuntimeError, "未保持张开停稳"):
            self.motion.next_ball(self.profiles["tennis"])
        self.hand.velocity[1] = 0
        self.motion.next_ball(self.profiles["tennis"])
        self.motion.next_ball(self.profiles["pingpong"])
        self.assertFalse(self.hand.moves)
        self.assertEqual(self.motion.profile.ball,"pingpong")
        self.hand.stops[:] = self.motion.profile.angles_deg
        self.assertEqual(self.motion.execute("grip")["stable_fingers"], (1, 2, 3))

    def test_requires_completed_open_or_release(self):
        with self.assertRaisesRegex(RuntimeError,"尚未完成张开或松手"):
            self.motion.next_ball(self.profiles["tennis"])
        self.motion.execute("open")
        self.motion.execute("grip")
        with self.assertRaisesRegex(RuntimeError,"尚未完成张开或松手"):
            self.motion.next_ball(self.profiles["tennis"])
        self.motion.execute("release")
        with self.assertRaisesRegex(ValueError,"坐标系"):
            self.motion.next_ball(replace(self.profiles["tennis"],current_user_id=2))

    def test_fresh_baseline_and_protections(self):
        self.release()
        after = len(self.hand.moves)
        for field, value in (("angles", 25), ("velocity", 1), ("currents", 16), ("currents", 263)):
            values = getattr(self.hand, field)
            prior, values[0] = values[0], value
            with self.assertRaises(RuntimeError):
                self.motion.next_ball(self.profiles["pingpong"])
            values[0] = prior
            self.assertEqual(self.motion.state, "release")
            self.assertEqual(self.motion.profile.ball, "baseball")
        sample = self.hand.read()
        sample["normal_raw_n"] = [.1,.2,.3]
        with patch.object(self.hand, "read", return_value=sample):
            self.motion.next_ball(self.profiles["pingpong"])
        self.assertEqual(self.motion.open_pressure, (.1,.2,.3))
        self.assertEqual(len(self.hand.moves), after)

    def test_cancel_prevents_switch(self):
        self.release()
        self.guard.side_effect = InterruptedError("已停止")
        with self.assertRaises(InterruptedError):
            self.motion.next_ball(self.profiles["tennis"])
        self.assertEqual(self.motion.state, "release")

    def test_missed_then_released_can_continue(self):
        self.motion.execute("open")
        self.hand.stops[:] = [75.]*3
        with self.assertRaises(gm._MissedGrip):
            self.motion.execute("grip")
        self.motion.retain_on_miss()
        self.motion.execute("release")
        self.motion.next_ball(self.profiles["tennis"])
        self.hand.stops[:] = self.profiles["tennis"].angles_deg
        self.assertEqual(self.motion.execute("grip")["stable_fingers"], (1, 2, 3))


class WorkerTests(TestCase):
    def test_one_child_two_balls_and_trace(self):
        balls = profiles()
        hand = gm.Gripper(balls["baseball"], Event(), speed=10., factory=SingleSessionDevice)
        trace = []
        hand.trace = lambda *event: trace.append(event)
        with hand:
            process = hand.process
            hand.open()
            hand.grip()
            hand.release()
            self.assertTrue(gm.at_zero(hand.next_ball(balls["pingpong"])))
            self.assertIs(hand.process, process)
            self.assertEqual(hand.profile.ball, "pingpong")
            self.assertEqual(hand.grip()["stable_fingers"], (1, 2, 3))
            hand.release()
        self.assertEqual(sum(label == "换球反馈" for _,label,_ in trace),1)
        self.assertEqual(sum(label == "松手停稳" for _,label,_ in trace),2)
        self.assertEqual(sum(label == "张开停稳" for _,label,_ in trace),1)
        self.assertFalse(process.is_alive())
