"""用模拟反馈和虚拟时钟测试三指加载，不加载设备库。"""

from contextlib import nullcontext
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import hand


class Simulation:
    limits = [250] * 3

    def __init__(self, angles=None):
        self.control = SimpleNamespace(value=hand.RUN, get_lock=nullcontext)
        self.pulse = SimpleNamespace(value=0)
        self.time = 0
        self.angles = list(hand.ZERO_DEG if angles is None else angles)
        self.currents = [0, 0, 0]
        self.velocity = [0, 0, 0]
        self.fresh_times = []
        self.moves, self.events = [], []
        self.checks = []
        self.closed = False
        self.homing = False
        self.follow = self.heartbeat = True
        self.fault = None

    def connect(self):
        self.closed = False

    def close(self):
        self.closed = True

    def fresh(self):
        self.fresh_times.append(self.time)
        return self.read()

    def read(self, verify=True):
        if verify:
            self.checks.append(self.time)
        if self.time >= 0.4 and self.fault == "断开":
            raise OSError("断开")
        currents = self.currents.copy()
        if self.time >= 0.4 and self.fault == "过流":
            currents[0] = 250
        if self.control.value == hand.STOP and not self.homing:
            currents[0] = -110
        return dict(angles_deg=self.angles.copy(), currents_ma=currents,
                    normal_raw_n=[0.0] * 3, temperature_c=[35] * 3, velocity_raw=self.velocity.copy())

    def send(self, finger, angle, setting):
        self.moves.append((self.time, finger, angle, setting))
        if self.follow:
            self.angles[finger - 1] = angle

    def run(self, schedule, homing=False):
        self.homing = homing
        pending = sorted(schedule.items())

        def step(seconds):
            self.time = round(self.time + seconds, 4)
            if self.time > 10:
                raise TimeoutError("模拟超时")
            if self.heartbeat:
                self.pulse.value = self.time
            while pending and pending[0][0] <= self.time:
                self.control.value = pending.pop(0)[1]

        channel = SimpleNamespace(send=self.events.append, close=lambda: None)
        with patch("hand.monotonic", lambda: self.time), patch("hand.sleep", step):
            hand.run_trial("baseball", self.control, self.pulse, channel,
                           homing=homing, factory=lambda: self)
        return [item for item in self.events if item[0] != "feedback"]


class HandTest(unittest.TestCase):
    def test_loading_requires_confirmed_start(self):
        for field, values in (("angles", [17, 9, 12]), ("angles", [17, 7, 10]),
                              ("velocity", [1, 0, 0]), ("currents", [0, -11, 0]),
                              ("currents", [0, 0, 11])):
            with self.subTest(field=field, values=values):
                sim = Simulation()
                setattr(sim, field, values)
                (kind, reason), = sim.run({1.0: hand.STOP})
                self.assertEqual(kind, "error")
                self.assertNotIn("模拟超时", reason)
                self.assertFalse(sim.moves)
                self.assertTrue(sim.closed)

    def test_loading_at_zero_tolerance(self):
        sim = Simulation([18, 6, 13])
        sim.currents = [-10, 10, 0]
        (kind, data), = sim.run({0.4: hand.STOP})
        self.assertEqual(kind, "saved")
        self.assertEqual(data["start_deg"], [18, 6, 13])

    def test_homing_settles_and_confirms(self):
        sim = Simulation()
        (kind, sample), = sim.run({}, homing=True)
        self.assertEqual(kind, "homed")
        self.assertEqual(sample["angles_deg"], [17, 7, 12])
        self.assertGreaterEqual(sim.fresh_times[-1], 0.5)
        self.assertTrue(sim.closed)

    def test_home_from_last_measured_pose(self):
        sim = Simulation([33, 23, 30])
        (kind, sample), = sim.run({}, homing=True)
        self.assertEqual(kind, "homed")
        self.assertTrue(hand.at_zero(sample))
        for i, z in enumerate(hand.ZERO_DEG, 1):
            moves = [(t, a) for t, f, a, _ in sim.moves if i == f]
            self.assertGreaterEqual(moves[-1][1], z)
            for (t, a), (u, b) in zip(moves, moves[1:]):
                self.assertGreaterEqual(round(u - t, 3), 0.25)
                self.assertEqual(a - b, 0.5)

    def test_home_no_progress_or_still_moving(self):
        for pos in ([33, 23, 30], [17, 7, 12]):
            sim = Simulation(pos)
            sim.follow = False
            sim.velocity = [0, 1, 0]
            (kind, reason), = sim.run({}, homing=True)
            self.assertEqual(kind, "error")
            self.assertNotIn("模拟超时", reason)
            self.assertLessEqual(len(sim.moves), 18)
            self.assertFalse(sim.fresh_times)

    def test_homing_rejects_changed_final_position(self):
        sim = Simulation()
        sim.fresh = Mock(side_effect=lambda: dict(sim.read(), angles_deg=[17, 7, 14]))
        (kind, reason), = sim.run({}, homing=True)
        sim.fresh.assert_called_once()
        self.assertEqual(kind, "error")
        self.assertNotIn("模拟超时", reason)

    def test_homing_pause_resume(self):
        sim = Simulation([21, 10, 16])
        last = sim.angles.copy()
        (kind, sample), = sim.run({0.4: hand.PAUSE, 1.0: hand.RUN}, homing=True)
        self.assertEqual(kind, "homed")
        self.assertTrue(any(t < 0.4 for t, *_ in sim.moves))
        self.assertFalse(any(0.4 <= t < 1.0 for t, *_ in sim.moves))
        self.assertTrue(any(t >= 1.0 for t, *_ in sim.moves))
        for _, finger, angle, setting in sim.moves:
            self.assertEqual(last[finger - 1] - angle, 0.5)
            self.assertEqual(setting, 200)
            last[finger - 1] = angle
        for actual, goal in zip(sample["angles_deg"], hand.ZERO_DEG):
            self.assertLessEqual(abs(actual - goal), 1)
        self.assertGreaterEqual(sim.fresh_times[-1] - sim.moves[-1][0], 0.4999)

    def test_homing_stop_and_cancel_never_save(self):
        for action in (hand.STOP, hand.CANCEL):
            with self.subTest(action=action):
                sim = Simulation([21, 10, 16])
                result = sim.run({0.4: hand.PAUSE, 0.8: action}, homing=True)
                self.assertTrue(sim.moves)
                self.assertTrue(all(t < 0.4 for t, *_ in sim.moves))
                self.assertEqual(result, [("cancel", None)] if action == hand.STOP else [])
                self.assertTrue(sim.closed)

    def test_pause_resume_stop(self):
        sim = Simulation()
        (kind, data), = sim.run({0.4: hand.PAUSE, 1.0: hand.RUN, 1.4: hand.STOP})
        self.assertEqual(kind, "saved")
        self.assertEqual([m[1] for m in sim.moves], [1, 2, 3] * 2)
        self.assertTrue(all(t < 0.4 or 1.0 <= t < 1.4 for t, *_ in sim.moves))
        self.assertTrue(all(t in sim.checks for t, *_ in sim.moves))
        self.assertLess(len(sim.checks), 12)
        self.assertEqual([m[2] for m in sim.moves], [17.5, 7.5, 12.5, 18, 8, 13])
        self.assertEqual(data["target_deg"], data["angles_deg"])
        self.assertEqual(data["peak_ma"], [110, 0, 0])
        self.assertEqual(data["currents_ma"], [-110, 0, 0])
        self.assertFalse(data["force_verified"])
        self.assertTrue(sim.closed)

    def test_stop_while_paused(self):
        sim = Simulation()
        (kind, data), = sim.run({0.4: hand.PAUSE, 1.2: hand.STOP})
        self.assertEqual(kind, "saved")
        self.assertEqual(data["target_deg"], [17.5, 7.5, 12.5])
        self.assertEqual(len(sim.moves), 3)

    def test_cancel_and_inspect(self):
        for mode in (hand.CANCEL, hand.INSPECT, hand.STOP):
            sim = Simulation()
            sim.control.value = mode
            self.assertNotIn("saved", [k for k, _ in sim.run({})])
            self.assertFalse(sim.moves)
            self.assertTrue(sim.closed)
            if mode == hand.INSPECT:
                self.assertGreaterEqual(sim.checks[-1], hand.INSPECT_TIME)
                self.assertEqual(sim.events[-1][0], "inspection")
        sim = Simulation()
        self.assertEqual(sim.run({0.4: hand.PAUSE, 0.9: hand.CANCEL}), [])
        self.assertEqual(len(sim.moves), 3)

    def test_faults_and_stale_heartbeat(self):
        for fault in ("过流", "断开", "界面中断"):
            sim = Simulation()
            sim.fault = fault
            sim.heartbeat = fault != "界面中断"
            (kind, detail), = sim.run({1.0: hand.STOP})
            self.assertEqual(kind, "error")
            self.assertNotIn("模拟超时", detail)
            self.assertTrue(sim.closed)
            self.assertTrue(all(t <= 0.5 for t, *_ in sim.moves))

    def test_limits_and_lag(self):
        sim = Simulation([75, 7, 12])
        trial = hand.Trial("baseball", sim.limits)
        trial.update(sim.read())
        self.assertFalse(trial.advance(sim.send))
        self.assertFalse(sim.moves)
        sim = Simulation()
        sim.follow = False
        self.assertFalse(sim.run({3.8: hand.CANCEL}))
        self.assertTrue(any(k == "feedback" and d[-1] for k, d in sim.events))
        self.assertEqual(len(sim.moves), 18)

    def test_second_finger_progress_and_limit(self):
        sim = Simulation()
        sim.angles = [19, 6, 15]
        trial = hand.Trial("pingpong", sim.limits)
        def send(finger, angle, drive):
            if finger != 2:
                sim.send(finger, angle, drive)
        for _ in range(6):
            trial.update(sim.read())
            self.assertTrue(trial.advance(send))
        self.assertEqual(trial.targets[1], 9)
        sim.angles[1] = 7
        for _ in range(5):
            trial.update(sim.read())
            self.assertTrue(trial.advance(send))
        self.assertEqual(trial.targets[1], 11.5)
        trial.update(sim.read())
        self.assertFalse(trial.advance(send))
        self.assertIn("2 号", trial.reason)

    def test_per_ball_limit(self):
        for ball, maximum in hand.DRIVE_MAX.items():
            sim = Simulation()
            trial = hand.Trial(ball, sim.limits)
            for _ in range(36):
                trial.update(sim.read())
                self.assertTrue(trial.advance(sim.send))
            self.assertEqual(max(m[3] for m in sim.moves), maximum)

    def test_no_motion_no_record(self):
        sim = Simulation()
        sim.follow = False
        trial = hand.Trial("baseball", sim.limits)
        trial.update(sim.read())
        self.assertTrue(trial.advance(sim.send))
        trial.update(sim.read())
        with self.assertRaises(ValueError):
            trial.record()

    def test_pause_during_step(self):
        sim = Simulation()
        trial = hand.Trial("tennis", sim.limits)
        trial.update(sim.read())
        self.assertFalse(trial.advance(sim.send, lambda: len(sim.moves) == 0))
        self.assertEqual([item[1] for item in sim.moves], [1])
        trial.update(sim.read())
        self.assertTrue(trial.advance(sim.send))
        self.assertEqual([item[1] for item in sim.moves], [1, 2, 3])
        self.assertEqual(trial.targets, [17.5, 7.5, 12.5])

    def test_stop_with_invalid_final_feedback(self):
        for error in ("断开", "未停稳"):
            sim = Simulation()
            if error == "断开":
                sim.fresh = Mock(side_effect=OSError("断开"))
            else:
                sim.fresh = lambda: dict(sim.read(), velocity_raw=[1, 0, 0])
            (kind, _), = sim.run({0.4: hand.STOP})
            self.assertEqual(kind, "error")
            self.assertEqual(len(sim.moves), 3)
            self.assertTrue(all(t < 0.4 for t, *_ in sim.moves))

    def test_link_requires_response_in_same_window(self):
        device = hand.Hand()
        for replies, error in (([0, hand.FIRMWARE], None), ([0] * 8, "150 ms"),
                               ([0x1234], "0x1234"), ([hand.FIRMWARE], "150 ms")):
            clock = [0.0]
            def elapse(dt):
                clock[0] += dt
            def version(*args):
                elapse(0.16 if replies == [hand.FIRMWARE] else 0.032)
                return next(values)
            values = iter(replies)
            device.version = Mock(side_effect=version)
            with patch("hand.monotonic", lambda: clock[0]), patch("hand.sleep", elapse):
                if error:
                    with self.assertRaisesRegex(RuntimeError, error):
                        device.confirm_link()
                else:
                    device.confirm_link()
                    self.assertEqual(device.version.call_count, 2)

    def test_lost_link_before_step(self):
        sim = Simulation()
        original = sim.read
        def read(verify=True):
            if verify and sim.time >= hand.STEP_TIME:
                raise RuntimeError("无应答")
            return original(verify)
        sim.read = read
        self.assertEqual(sim.run({1.2: hand.STOP}), [("error", "无应答")])
        self.assertFalse(sim.moves)


if __name__ == "__main__":
    unittest.main()
