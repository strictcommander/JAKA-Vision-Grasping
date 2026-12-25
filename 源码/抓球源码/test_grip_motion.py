"""使用虚拟时钟、模拟子进程和合成记录，不连接设备。"""

import json
from pathlib import Path
from threading import Event
from time import sleep
import unittest
from unittest.mock import patch

import grip_motion as gm
from grip_history import HEIGHT_KEYS


def records():
    heights, grips = {}, {}
    for ball, z, start, target, actual, power in (
            ("baseball", 75.361, (17, 7, 13), (24.5, 14.5, 20.5), (20, 11, 17), 214),
            ("tennis", 74.712, (18, 7, 13), (27.5, 16.5, 22.5), (25, 12, 21), 218),
            ("pingpong", 63.595, (18, 7, 13), (35.5, 24.5, 30.5), (32, 20, 28), 200)):
        h = dict(calibration="A", current_tool_id=2, current_user_id=1, recorded_at="T1",
                 z_mm=z, actual_position=[40, 170, z, 180, 0, 90],
                 controller_ip=gm.CONTROLLER[0], pose_units=["mm"] * 3 + ["deg"] * 3)
        heights[ball] = h
        grips[ball] = dict(height={k: h[k] for k in HEIGHT_KEYS}, start_deg=start,
                           target_deg=target, angles_deg=actual, drive_setting=power,
                           drive_by_finger=(power,) * 3, recorded_at="T2")
    return heights, grips


def profiles(rows=None):
    h, g = rows or records()
    with patch.object(gm, "load_heights", return_value=h), patch.object(gm, "load_grips", return_value=g):
        return gm.load_profiles("ignored")


class Device:
    limits = [250] * 3
    temps = [70] * 3

    def __init__(self, profile=None):
        self.profile = profile or profiles()["baseball"]
        self.angles = list(self.profile.start_deg)
        self.stops = list(self.profile.angles_deg)
        self.last = [None] * 3
        self.moves = []
        self.currents = [0] * 3
        self.velocity = [0] * 3
        self.follow = True

    def connect(self):
        pass

    def confirm_link(self):
        pass

    def close(self):
        pass

    def fresh(self):
        return self.read()

    def read(self, verify=True):
        return dict(angles_deg=list(self.angles), currents_ma=list(self.currents), temperature_c=[35]*3,
                    velocity_raw=list(self.velocity), normal_raw_n=[0.0]*3)

    def send(self, finger, target, power):
        self.moves.append((gm.monotonic(), finger, target, power))
        i = finger - 1
        previous = self.last[i] if self.last[i] is not None else self.angles[i]
        self.last[i] = target
        if not self.follow:
            return
        if target == gm.OPEN_COMMAND[i]:
            self.angles[i] = self.profile.start_deg[i]
        elif target < previous:
            # 退回时，尚未退到实测角度的绝对指令不会把手指反向收紧。
            self.angles[i] = min(self.angles[i], round(target))
        else:
            # 编码器反馈整度。接触之前自由跟随，遇到球后实测角度不再增加。
            self.angles[i] = min(round(target), self.stops[i])


class ContactDevice(Device):
    """空载张开复核之后模拟碰球，收紧时模拟三指偏离标定值。"""
    def __init__(self):
        super().__init__()
        self.stops[:] = [22., 13., 18.]

    def fresh(self):
        result = self.read()
        if not self.moves:
            self.angles[:] = [15.,10.,14.]
            self.velocity[:] = [1,0,-1]
            self.currents[:] = [18,22,16]
        return result

    def send(self,finger,target,power):
        self.velocity[:] = [0]*3
        self.currents[:] = [0]*3
        super().send(finger,target,power)


class EmptyDevice(Device):
    """模拟三指空抓，不设置任何受阻点。"""
    def __init__(self):
        super().__init__()
        self.stops[:] = [75.] * 3


class BadLink(Device):
    def connect(self):
        raise RuntimeError("模拟断线")


class ConnectionDelay(Device):
    def connect(self):
        if not hasattr(self, "connected"):
            self.connected = False
            raise RuntimeError(gm.READ_TIMEOUTS[0])
        self.connected = True


class ShortLoss(Device):
    def connect(self):
        self.calls = 0

    def read(self, verify=True):
        self.calls += 1
        if self.calls == 2:
            raise RuntimeError(gm.READ_TIMEOUTS[0])
        return super().read(verify)


class MotionTests(unittest.TestCase):
    def setUp(self):
        self.t = 0.0
        self.cancel = False
        self.start = patch.object(gm, "monotonic", lambda: self.t)
        self.sleep = patch.object(gm, "sleep", self.tick)
        self.start.start()
        self.sleep.start()
        self.addCleanup(self.start.stop)
        self.addCleanup(self.sleep.stop)
        self.mock("baseball")

    def tick(self, n):
        self.t += n
        if self.t >= 150:
            raise AssertionError("模拟超时")

    def mock(self, ball):
        self.p = profiles()[ball]
        self.device = Device(self.p)
        def guard():
            if self.cancel:
                raise RuntimeError("已中止")
        self.motion = gm._Motion(self.device, self.p, guard)

    def check_closing_steps(self, final, first=gm.OPEN_COMMAND):
        self.assertEqual(final["stable_fingers"], (1, 2, 3))
        self.check_targets(final["stable_fingers"], self.motion.hold_targets, final["angles_deg"], first)

    def check_targets(self, stable, targets, angles, first=gm.OPEN_COMMAND):
        # 无论验收结果，已受阻的手指都要停发，逐步发令、跟随和力矩限制始终生效。
        for i, finger in enumerate(gm.FINGERS):
            entries = [(t, a, d) for t, f, a, d in self.device.moves if f == finger]
            self.assertEqual(entries[0][1:], (first[i] + gm.STEP_DEG, 200))
            self.assertEqual(entries[-1][1], targets[i])
            self.assertLessEqual(entries[-1][1], gm.MAX_ANGLE)
            self.assertLessEqual(entries[-1][1] - angles[i], gm.CLOSE_MAX_LEAD)
            limit = 205 if self.p.ball == "pingpong" else 230
            self.assertTrue(all(200 <= d <= limit for _, _, d in entries))
            for (t, a, d), (u, b, e) in zip(entries, entries[1:]):
                self.assertGreaterEqual(u-t+1e-9, self.motion.interval)
                self.assertEqual(b-a, gm.STEP_DEG)
                self.assertTrue(0 <= e-d <= (1 if self.p.ball == "pingpong" else 3))
            if finger in stable:
                self.assertEqual(angles[i], self.device.stops[i])
                self.assertGreater(entries[-1][1], angles[i])
                self.assertLessEqual(entries[-1][1] - angles[i], gm.MAX_NO_PROGRESS)

    def check_missed_grip(self, locked):
        # 验收失败仍保留各指真实停发状态，交给上层决定何时回位松手。
        with self.assertRaisesRegex(gm._MissedGrip, gm.BALLS[self.p.ball] + "受阻不足三指") as caught:
            self.motion.execute("grip")
        self.assertEqual(caught.exception.reason, "受阻不足三指")
        self.assertEqual(self.motion.state, "missed")
        self.assertIsNone(self.motion.hold_angles)
        self.assertIsNone(self.motion.hold_targets)
        trial = self.motion.trial
        self.assertEqual({i+1 for i in trial.locked}, set(locked))
        return trial

    def test_three_profiles(self):
        self.assertEqual(gm.REQUIRED_CONTACTS, 3)
        self.assertEqual(gm.RELEASED_FINGERS, 2)
        for ball in gm.BALLS:
            with self.subTest(ball=ball):
                self.mock(ball)
                m = self.motion
                m.execute("open")
                self.assertFalse(self.device.moves)
                final = m.execute("grip")
                self.check_closing_steps(final)
                self.assertEqual(final["tightened"], ())
                self.assertIsNone(final["current_stop"])
                count = len(self.device.moves)
                for _ in range(10):
                    m.monitor()
                    m.execute("check_hold")
                self.assertEqual(count, len(self.device.moves))
                self.assertTrue(gm.at_zero(m.execute("release")))
                self.assertTrue(all(d == 200 for _, _, _, d in self.device.moves[count:]))
                for action in ("grip", "release", "check_hold", "open"):
                    with self.assertRaises(RuntimeError):
                        m.execute(action)

    def test_each_finger_can_contact_beyond_previous_record_on_every_ball(self):
        for name in gm.BALLS:
            for i in range(3):
                with self.subTest(ball=name, last_finger=i+1):
                    self.t = 0.
                    self.mock(name)
                    # 第三根接触的手指需要越过旧标定值加 3°。先接触两指保持，不追加。
                    self.device.stops[i] = int(self.p.target_deg[i]) + 6
                    self.motion.execute("open")
                    final = self.motion.execute("grip")
                    self.check_closing_steps(final)
                    self.assertGreater(final["angles_deg"][i], self.p.target_deg[i] + 3.)
                    self.assertEqual(self.device.moves[-1][1], i+1)
                    self.assertEqual(self.device.moves[-1][3], 205 if name == "pingpong" else 230)

    def test_no_pair_alone_qualifies_even_after_third_finger_stops(self):
        for name in gm.BALLS:
            for absent in gm.FINGERS:
                with self.subTest(ball=name, no_contact=absent):
                    self.t = 0.
                    self.mock(name)
                    self.device.stops[absent-1] = gm.MAX_ANGLE
                    self.motion.execute("open")
                    pair = set(gm.FINGERS) - {absent}
                    trial = self.check_missed_grip(pair)
                    self.check_targets(pair, trial.targets, self.device.angles)
                    self.assertEqual(self.device.last[absent-1], 75.)
                    self.assertEqual(self.device.angles[absent-1], 75.)
                    self.assertGreaterEqual(self.t - self.device.moves[-1][0], 1.5 - 1e-9)
                    self.assertLess(self.t - self.device.moves[-1][0], 1.52)

    def test_separate_contacts_do_not_add_up_to_three_at_once(self):
        for name in gm.BALLS:
            with self.subTest(ball=name):
                self.mock(name)
                self.device.stops[2] = int(self.p.target_deg[2]) + 6
                self.motion.execute("open")
                send = self.device.send
                slipped = []

                def slip(finger, target, drive):
                    send(finger, target, drive)
                    if finger == 3 and target > self.p.target_deg[2] + 3. and not slipped:
                        # 1、2 指已锁定，3 指尚未接触。此时第 1 指回弹，最终只剩 2、3 指。
                        slipped.append((set(self.motion.trial.locked), len(self.device.moves)))
                        self.device.angles[0] = self.p.start_deg[0]

                self.device.send = slip
                self.check_missed_grip((2, 3))
                self.assertEqual(len(slipped), 1)
                lock_before, count = slipped[0]
                self.assertEqual(lock_before, {0, 1})
                self.assertEqual({f for _, f, _, _ in self.device.moves[count:]}, {3})

    def test_two_larger_balls_ramp_up_without_changing_current_or_travel(self):
        for name, current, expected in (("baseball", 214, (216, 221, 224)),
                                        ("tennis", 218, (228, 219, 230))):
            with self.subTest(name=name):
                self.mock(name)
                self.motion.execute("open")
                result = self.motion.execute("grip")
                self.check_closing_steps(result)
                self.assertEqual(self.p.drive_by_finger, (current,)*3)
                self.assertEqual(self.device.limits, [250]*3)
                self.assertEqual(tuple(max(d for _,f,_,d in self.device.moves if f==i)
                                       for i in gm.FINGERS), expected)

    def test_only_post_close_wait_is_capped_at_one_and_a_half_seconds(self):
        for ball in gm.BALLS:
            for speed in (.5, 2., gm.MAX_CLOSE_SPEED):
                with self.subTest(ball=ball, speed=speed):
                    self.t = 0.
                    self.mock(ball)
                    self.motion = gm._Motion(self.device, self.p, lambda: None, speed=speed)
                    self.device.stops[:] = [gm.MAX_ANGLE]*3
                    self.motion.execute("open")
                    with self.assertRaises(gm._MissedGrip):
                        self.motion.execute("grip")
                    self.assertEqual(self.device.last, [75.]*3)
                    self.assertTrue(all(a <= gm.MAX_ANGLE for _,_,a,_ in self.device.moves))
                    elapsed = self.t - self.device.moves[-1][0]
                    self.assertGreaterEqual(elapsed, 1.5 - 1e-9)
                    self.assertLess(elapsed, 1.52)
                    self.assertEqual([max(d for _,f,_,d in self.device.moves if f==i) for i in gm.FINGERS],
                                     [205 if ball=="pingpong" else 230]*3)
                    commands = list(self.device.moves)
                    self.motion.retain_on_miss()
                    self.motion.execute("check_hold")
                    self.assertEqual(self.device.moves, commands)

    def test_pingpong_increases_drive_without_changing_current_or_travel(self):
        self.mock("pingpong")
        self.assertEqual(self.p.drive_by_finger, (200, 200, 200))
        self.device.stops[:] = [75.]*3
        self.motion.execute("open")
        self.check_missed_grip(())
        for i,finger in enumerate(gm.FINGERS):
            moves = [(a,d) for _,f,a,d in self.device.moves if f == finger]
            forces = [d for _,d in moves]
            self.assertEqual(forces, sorted(forces))
            self.assertEqual(set(forces), set(range(200,206)))
            self.assertEqual(moves[-1], (75.,205))
            self.assertTrue(all(d == 205 for a,d in moves if a >= self.p.target_deg[i]))
        self.assertEqual(self.device.limits, [250]*3)

    def pressure_feedback(self, thresholds, baseline=0., pressure=1.):
        # 各指在不同指令角度开始有压力。模拟器只在读取时产生对应的反馈。
        read = self.device.read
        def measured(verify=True):
            result = read(verify)
            for i, threshold in enumerate(thresholds):
                touched = any(f == i + 1 and a >= threshold for _, f, a, _ in self.device.moves)
                result["normal_raw_n"][i] = pressure if touched else baseline
            return result
        self.device.read = measured

    def test_pressure_extra_is_independent_and_only_once(self):
        self.pressure_feedback((19., 10., 19.))
        self.motion.execute("open")
        final = self.motion.execute("grip")
        self.assertEqual(final["tightened"], (1, 2))
        self.assertEqual(final["stable_fingers"], (1, 2, 3))
        self.assertEqual(self.motion.hold_targets, (19.5, 10.5, 19.))
        for i in (1, 2):
            moves = [(t,a,d) for t,f,a,d in self.device.moves if f == i]
            self.assertEqual(moves[-1][1] - moves[-2][1], gm.STEP_DEG)
            self.assertEqual(moves[-1][2], moves[-2][2])
            self.assertGreaterEqual(moves[-1][0] - moves[-2][0] + 1e-9, self.motion.interval)
        count = len(self.device.moves)
        self.motion.execute("check_hold")
        self.assertEqual(count, len(self.device.moves))
        self.motion.execute("release")
        self.assertEqual([a for _,f,a,_ in self.device.moves[count:]], list(gm.OPEN_COMMAND))

    def test_pressure_at_target_is_bounded_and_keeps_drive(self):
        for ball in gm.BALLS:
            self.mock(ball)
            # 让前两指直到原终点才受阻，避免在触压前就满足角度停滞。
            self.device.stops[:] = [int(a) for a in self.p.target_deg]
            self.pressure_feedback((*self.p.target_deg[:2], 80.))
            self.motion.execute("open")
            final = self.motion.execute("grip")
            self.assertEqual(final["tightened"], (1, 2))
            for i, finger in enumerate((1, 2)):
                moves = [(a,d) for _,f,a,d in self.device.moves if f == finger]
                limit = 205 if ball == "pingpong" else 230
                self.assertEqual(moves[-2], (self.p.target_deg[i], limit))
                self.assertEqual(moves[-1], (self.p.target_deg[i]+.5, moves[-2][1]))
                self.assertEqual(len(moves), len(set(a for a,_ in moves)))

    def test_pressure_when_finger_is_pushed_past_command_does_not_open_it(self):
        self.pressure_feedback((0., 80., 80.))
        self.motion.execute("open")
        self.device.angles[0] = 23.
        # 压力在第一条指令前就存在。
        read = self.device.read
        self.device.read = lambda verify=True: dict(read(verify), normal_raw_n=[1.,0.,0.])
        trial = self.check_missed_grip((2, 3))
        self.assertFalse(trial.tightened)
        self.assertFalse(any(f == 1 for _,f,_,_ in self.device.moves))

    def test_pressure_recheck_link_loss_never_replays_or_adds_force(self):
        self.pressure_feedback((80., 10., 80.))
        self.motion.execute("open")
        self.watch()
        fresh = self.device.fresh
        def lost():
            if not self.events:
                raise RuntimeError(gm.READ_TIMEOUTS[0])
            return fresh()
        self.device.fresh = lost
        trial = self.check_missed_grip((1, 3))
        self.assertFalse(trial.tightened)
        self.assertEqual(trial.targets[1], 10.)
        self.assertEqual([a for _,f,a,_ in self.device.moves if f == 2], [9.5, 10.])
        self.assertEqual([e[0] for e in self.events], ["pause","resume"])

    def test_pressure_needs_valid_increase_over_unloaded_reading(self):
        for baseline, pressure in ((0.,0.),(0.,.8),(.1,.9),(.5,1.8),(0.,20.)):
            with self.subTest(baseline=baseline, pressure=pressure):
                self.mock("baseball")
                self.pressure_feedback((80., 12., 80.), baseline, pressure)
                self.motion.execute("open")
                if pressure == 20:
                    trial = self.check_missed_grip((1, 3))
                    self.assertFalse(trial.tightened)
                    self.assertEqual(trial.targets[1], 12.)
                else:
                    final = self.motion.execute("grip")
                    self.assertEqual(final["tightened"], ())
                    self.check_closing_steps(final)
                    self.assertGreater(self.motion.hold_targets[1], 12.)

        # 普通采样中只有一帧出现压力，在复查前就消失，不应锁指或补收。
        self.mock("baseball")
        self.motion.execute("open")
        read = self.device.read
        pulse = []

        def one_sample(verify=True):
            sample = read(verify)
            if len(self.device.moves) == 3 and not pulse:
                pulse.append(self.t)
                sample["normal_raw_n"][1] = 1.
            return sample

        self.device.read = one_sample
        final = self.motion.execute("grip")
        self.assertEqual(len(pulse), 1)
        self.assertEqual(final["tightened"], ())
        self.assertEqual(final["stable_fingers"], (1, 2, 3))
        self.check_closing_steps(final)

    def test_pressure_requires_new_session_and_respects_current_limit(self):
        for changed in ("pressure", "current", "speed", "hard", "stop"):
            with self.subTest(changed=changed):
                self.mock("baseball")
                self.pressure_feedback((80., 12., 80.))
                self.motion.execute("open")
                fresh = self.device.fresh
                def recheck():
                    sample = fresh()
                    if changed == "pressure":
                        sample["normal_raw_n"][1] = 0.
                    elif changed == "current":
                        sample["currents_ma"][1] = -self.p.drive_by_finger[1]
                    elif changed == "speed":
                        sample["velocity_raw"][1] = 10
                    elif changed == "hard":
                        sample["currents_ma"][1] = 250
                    else:
                        self.cancel = True
                    return sample
                self.device.fresh = recheck
                if changed in ("hard", "stop"):
                    with self.assertRaisesRegex(RuntimeError, "保护上限" if changed == "hard" else "已中止"):
                        self.motion.execute("grip")
                else:
                    trial = self.check_missed_grip((1, 3))
                    self.assertFalse(trial.tightened)
                self.assertEqual(max(a for _,f,a,_ in self.device.moves if f == 2), 12.)

    def test_carry_ignores_all_speed_feedback_during_outage_and_until_release(self):
        self.mock("tennis")
        self.motion.execute("open")
        self.motion.execute("grip")
        self.watch()
        count = len(self.device.moves)
        self.device.angles[:] = [24., 14., 20.]
        self.device.velocity[:] = [0, 0, 10]
        self.motion.monitor()
        self.device.velocity[:] = [12, -15, 10]
        self.outage()
        self.motion.execute("check_hold")
        self.assertEqual([e[0] for e in self.events], ["pause", "resume"])
        self.device.angles[:] = list(self.p.target_deg)
        self.motion.monitor()
        self.assertEqual(len(self.device.moves), count)
        send = self.device.send
        def releasing(*args):
            self.device.velocity[:] = [0]*3
            send(*args)
        self.device.send = releasing
        self.assertTrue(gm.at_zero(self.motion.execute("release")))

    def test_rotating_feedback_never_proves_continuous_contact(self):
        self.motion.execute("open")
        read = self.device.read
        def moving(verify=True):
            sample = read(verify)
            i = int(self.t * 10) % 3
            sample["velocity_raw"][i] = 10
            sample["angles_deg"][i] += 1.
            return sample
        self.device.read = moving
        with self.assertRaises(RuntimeError):
            self.motion.execute("grip")
        self.assertIsNone(self.motion.hold_angles)

    def test_early_grip_and_unknown_station(self):
        with self.assertRaises(RuntimeError):
            self.motion.execute("grip")
        self.device.angles[0] = -1
        with self.assertRaisesRegex(RuntimeError, "越界"):
            self.motion.execute("open")
        self.assertFalse(self.device.moves)

    def test_already_open_at_ten_degrees_waits_for_fresh_feedback(self):
        self.device.angles[0] = 10.
        with patch.object(self.device, "fresh", wraps=self.device.fresh) as fresh:
            sample = self.motion.execute("open")
            fresh.assert_called_once()
        self.assertEqual(sample["angles_deg"][0], 10.)
        self.assertGreaterEqual(self.t, gm.SETTLE_TIME)
        self.assertFalse(self.device.moves)

    def test_already_open_at_eleven_degrees_still_requires_rest(self):
        self.device.angles[0] = 11.
        self.device.fresh = lambda: dict(self.device.read(), velocity_raw=[1, 0, 0])
        with self.assertRaisesRegex(RuntimeError, "停稳"):
            self.motion.execute("open")
        self.assertIsNone(self.motion.open_angles)
        self.assertFalse(self.device.moves)

    def test_mixed_opening_leaves_low_finger_alone_across_reconnect(self):
        self.device.angles[:] = [11., 11., 19.]
        self.watch()
        send = self.device.send

        def interrupted(finger, target, drive):
            send(finger, target, drive)
            if finger == 2 and target == gm.OPEN_COMMAND[1]:
                self.outage(2)

        self.device.send = interrupted
        sample = self.motion.execute("open")
        self.assertEqual(sample["angles_deg"], [11., *self.p.start_deg[1:]])
        self.assertEqual([e[0] for e in self.events], ["pause", "resume"])
        self.assertEqual(self.events[0][2], self.events[1][2])
        self.assertEqual({f for _, f, _, _ in self.device.moves}, {2, 3})
        for finger in (2, 3):
            targets = [a for _, f, a, _ in self.device.moves if f == finger]
            self.assertEqual(targets, [gm.OPEN_COMMAND[finger-1]])

    def test_release_below_old_zero_remains_open_on_reconnect(self):
        self.motion.execute("open")
        self.motion.execute("grip")
        self.watch()
        send = self.device.send
        before_release = len(self.device.moves)
        first = gm.OPEN_COMMAND[0]

        def relax(finger, target, drive):
            send(finger, target, drive)
            if finger == 1 and target == first:
                # 放球后手指自然伸到旧零位外，不应反向收紧。
                self.device.angles[0] = 11.
                self.outage()

        self.device.send = relax
        sample = self.motion.execute("release")
        self.assertEqual(sample["angles_deg"][0], 11.)
        release = self.device.moves[before_release:]
        self.assertEqual([a for _, f, a, _ in release if f == 1], [first])
        for finger in (2, 3):
            self.assertEqual([a for _, f, a, _ in release if f == finger][-1], gm.OPEN_COMMAND[finger-1])
        self.assertGreaterEqual(self.t - self.device.moves[-1][0], gm.SETTLE_TIME)
        last = list(self.device.moves)
        self.outage()
        self.assertEqual(self.motion.monitor()["angles_deg"][0], 11.)
        self.assertEqual([e[0] for e in self.events], ["pause", "resume"]*2)
        self.assertEqual(self.device.moves, last)

    def test_grip_from_eleven_degrees_stops_on_contact_in_half_steps(self):
        for ball in gm.BALLS:
            with self.subTest(ball=ball):
                self.mock(ball)
                self.device.angles[0] = 11.
                self.motion.execute("open")
                self.assertFalse(self.device.moves)
                final = self.motion.execute("grip")
                self.check_closing_steps(final, (11., *gm.OPEN_COMMAND[1:]))
                self.assertEqual(self.device.moves[0][1:], (1, 11.5, 200))

    def test_cancel_between_fingers(self):
        self.motion.execute("open")
        write = self.device.send
        def stop(*args):
            write(*args)
            self.cancel = True
        self.device.send = stop
        with self.assertRaisesRegex(RuntimeError, "已中止"):
            self.motion.execute("grip")
        self.assertEqual(len(self.device.moves), 1)

    def test_stall(self):
        for follow in (False, True):
            with self.subTest(follow=follow):
                self.mock("baseball")
                # 从未动过和一直空载跟随，都不属于已经闭合后受阻。
                self.device.follow = follow
                self.device.stops[:] = [gm.MAX_ANGLE]*3
                self.motion.execute("open")
                self.check_missed_grip(())
                for i, finger in enumerate(gm.FINGERS):
                    moves = [(a,d) for _,f,a,d in self.device.moves if f == finger]
                    if follow:
                        self.assertEqual(moves[-1][0], 75.)
                    else:
                        self.assertEqual(moves[-1][0], gm.OPEN_COMMAND[i] + 3.)
                    self.assertTrue(all(d <= 230 for _,d in moves))

    def miss_at_table(self, ball="tennis"):
        self.t = 0.
        self.mock(ball)
        self.device.stops[:] = [75.] * 3
        self.motion.execute("open")
        with self.assertRaises(gm._MissedGrip):
            self.motion.execute("grip")
        self.assertIsNone(self.motion.hold_angles)
        self.assertIsNone(self.motion.hold_targets)

    def test_miss_holds_last_command_until_release_for_all_balls(self):
        for ball in gm.BALLS:
            with self.subTest(ball=ball):
                self.miss_at_table(ball)
                for wrong in ("open", "check_hold", "release", "grip"):
                    with self.assertRaisesRegex(RuntimeError, "当前阶段"):
                        self.motion.execute(wrong)
                count = len(self.device.moves)
                targets = tuple(self.device.last)
                self.motion.retain_on_miss()
                self.assertEqual(self.motion.hold_targets, targets)
                self.device.velocity[:] = [0, 10, -10]
                for _ in range(3):
                    self.motion.execute("check_hold")
                    self.motion.monitor()
                self.assertEqual(count, len(self.device.moves))
                self.device.velocity[:] = [0, 0, 0]
                self.assertTrue(gm.at_zero(self.motion.execute("release")))
                self.assertEqual([m[2] for m in self.device.moves[count:]], list(gm.OPEN_COMMAND))
                with self.assertRaisesRegex(RuntimeError, "当前阶段"):
                    self.motion.retain_on_miss()

    def test_miss_then_cancel_or_bad_feedback_blocks_carry(self):
        for fault in ("stop", "current", "temperature", "link"):
            with self.subTest(fault=fault):
                self.cancel = False
                self.miss_at_table()
                count = len(self.device.moves)
                if fault == "stop":
                    self.cancel = True
                elif fault == "current":
                    self.device.currents[0] = self.device.limits[0]
                elif fault == "temperature":
                    read = self.device.read
                    self.device.read = lambda **kw: dict(read(**kw), temperature_c=[70]*3)
                else:
                    def fault_read():
                        raise RuntimeError("连接故障")
                    self.device.fresh = fault_read
                with self.assertRaisesRegex(RuntimeError, "中止|保护上限|温度|连接故障"):
                    self.motion.retain_on_miss()
                self.assertEqual(count, len(self.device.moves))
                self.assertIsNone(self.motion.hold_targets)

    def test_miss_does_not_bypass_carry_faults_or_unexpected_opening(self):
        for failure in ("current", "opened"):
            with self.subTest(failure=failure):
                self.miss_at_table()
                self.motion.retain_on_miss()
                count = len(self.device.moves)
                if failure == "current":
                    self.device.currents[0] = -250
                else:
                    self.device.angles[:] = list(self.p.start_deg)
                with self.assertRaisesRegex(RuntimeError, "保护上限|松脱"):
                    self.motion.execute("check_hold")
                self.assertEqual(count, len(self.device.moves))

    def test_drift_during_transfer_never_regrips(self):
        self.motion.execute("open")
        self.motion.execute("grip")
        count = len(self.device.moves)
        # 回程不因速度和角度变化补发指令，仍须检查硬件限值。
        self.device.velocity[:] = [2, -1, 3]
        self.motion.execute("check_hold")
        self.device.angles[1] -= 2
        self.motion.monitor()
        self.motion.execute("check_hold")
        self.assertEqual(len(self.device.moves), count)
        self.device.angles[2] -= 2
        self.motion.monitor()
        self.device.currents[2] = 250
        with self.assertRaisesRegex(RuntimeError, "保护上限"):
            self.motion.execute("check_hold")
        self.assertEqual(len(self.device.moves), count)

    def test_current_limit_latches_during_closing_then_releases_directly(self):
        for name in gm.BALLS:
            with self.subTest(ball=name):
                self.mock(name)
                self.motion.execute("open")
                device = self.device
                limit = self.p.drive_by_finger[1]
                read = device.read
                tripped = []

                def spike(verify=True):
                    if len(device.moves) == 9 and not tripped:
                        tripped.append(self.t)
                    if tripped and self.t - tripped[0] < .45:
                        return dict(read(verify), currents_ma=[12, -limit, 8])
                    return read(verify)

                device.read = spike
                trial = self.check_missed_grip((1, 3))
                self.assertEqual(trial.current_stop, [0, -limit, 0])
                # 2 指锁在触发时的指令上。电流仍高时，另外两指继续走。
                self.assertLess(device.moves[9][0] - tripped[0], .45)
                self.assertEqual({f for _, f, _, _ in device.moves[9:]}, {1, 3})
                last = tuple([a for _, f, a, _ in device.moves if f == finger][-1]
                             for finger in gm.FINGERS)
                self.assertEqual(last[1], device.moves[7][2])
                self.assertLess(last[1], self.p.target_deg[1])
                self.assertEqual(tuple(trial.targets), last)
                self.check_targets((1, 3), trial.targets, device.angles)
                count = len(device.moves)
                self.motion.retain_on_miss()
                self.assertEqual(self.motion.hold_targets, last)
                self.motion.execute("check_hold")
                self.assertEqual(len(device.moves), count)
                self.motion.execute("release")
                for i, finger in enumerate(gm.FINGERS):
                    release = [a for _, f, a, _ in device.moves[count:] if f == finger]
                    self.assertEqual(release, [gm.OPEN_COMMAND[i]])

    def test_first_step_peak_then_second_peak_hold_independently(self):
        self.motion.execute("open")
        read = self.device.read
        def peaks(verify=True):
            moves = self.device.moves
            if len(moves) == 3:
                self.device.angles[0] = 19.
                return dict(read(verify), currents_ma=[216, 0, 0])
            if len(moves) == 13:
                self.device.angles[1] = 10.
                return dict(read(verify), currents_ma=[0, -217, 0])
            return read(verify)
        self.device.read = peaks
        # 两根指头在尚未受阻前先后触发软件限流，只有第三指真正接触。
        self.check_missed_grip((3,))
        self.assertEqual([a for _,f,a,_ in self.device.moves if f==1], [19.])
        self.assertEqual([a for _,f,a,_ in self.device.moves if f==2][-1], 12.)
        self.assertEqual({f for _,f,_,_ in self.device.moves[13:]}, {3})

    def test_hardware_current_limit_stops_even_after_another_finger_is_held(self):
        self.motion.execute("open")
        read = self.device.read
        def peaks(verify=True):
            n = len(self.device.moves)
            if n == 3:
                return dict(read(verify), currents_ma=[220, 0, 0])
            if n >= 5:
                return dict(read(verify), currents_ma=[0, -250, 0])
            return read(verify)
        self.device.read = peaks
        with self.assertRaisesRegex(RuntimeError, "保护上限"):
            self.motion.execute("grip")
        self.assertEqual([f for _,f,_,_ in self.device.moves], [1,2,3,2,3])
        self.assertIsNone(self.motion.hold_angles)

    def test_current_peak_during_reconnect_prevents_more_closing(self):
        self.motion.execute("open")
        self.watch()
        send = self.device.send
        def interrupted(*args):
            send(*args)
            # 第一次恢复时检测到峰值，第二次恢复时峰值已经回落。
            if len(self.device.moves) in (9, 11):
                self.outage()
        self.device.send = interrupted
        fresh = self.device.fresh
        def recovered():
            if len(self.events) == 1:
                return dict(fresh(), currents_ma=[235, 10, -8])
            return fresh()
        self.device.fresh = recovered
        trial = self.check_missed_grip((2, 3))
        self.assertEqual(trial.current_stop, [235, 0, 0])
        self.assertEqual([e[0] for e in self.events], ["pause", "resume"]*2)
        self.assertEqual([e[2] for e in self.events], [9, 9, 11, 11])
        after = self.device.moves[9:]
        self.assertEqual({f for _, f, _, _ in after}, {2, 3})
        for finger in (2, 3):
            targets = [a for _, f, a, _ in after if f == finger]
            self.assertEqual(targets, sorted(set(targets)))
        self.assertEqual(trial.targets[0], self.device.moves[6][2])
        self.check_targets((2, 3), trial.targets, self.device.angles)
        self.motion.retain_on_miss()
        self.assertEqual(self.motion.hold_targets[0], self.device.moves[6][2])

    def test_sustained_grip_current_excludes_only_affected_fingers(self):
        for affected in ((3,), (2, 3)):
            with self.subTest(affected=affected):
                self.mock("baseball")
                self.motion.execute("open")
                send = self.device.send

                def loaded(*args):
                    send(*args)
                    if len(self.device.moves) == 9:
                        self.device.currents[2] = 220
                        if 2 in affected:
                            self.device.currents[1] = -self.p.drive_by_finger[1]

                self.device.send = loaded
                active = set(gm.FINGERS) - set(affected)
                trial = self.check_missed_grip(active)
                self.assertEqual(trial.current_stop, [0, -214 if 2 in affected else 0, 220])
                self.motion.retain_on_miss()
                self.motion.execute("check_hold")
                after = self.device.moves[9:]
                self.assertEqual({f for _, f, _, _ in after}, active)
                for finger in active:
                    self.assertLessEqual([a for _, f, a, _ in after if f == finger][-1],
                                         self.device.stops[finger-1] + gm.MAX_NO_PROGRESS)

    def test_current_does_not_replace_evidence_of_closure(self):
        for n in (1, 2):
            with self.subTest(still_open=n):
                self.mock("baseball")
                self.motion.execute("open")
                read = self.device.read

                def early(verify=True):
                    if len(self.device.moves) == 3:
                        # 首次加载就触发，电流回落后反馈仍在张开位置。
                        self.device.angles[:n] = self.p.start_deg[:n]
                        return dict(read(verify), currents_ma=[230]*n + [0]*(3-n))
                    return read(verify)

                self.device.read = early
                trial = self.check_missed_grip(gm.FINGERS[n:])
                self.assertEqual(trial.current_stop, [230]*n + [0]*(3-n))
                for i, finger in enumerate(gm.FINGERS):
                    targets = [a for _, f, a, _ in self.device.moves if f == finger]
                    if i < n:
                        self.assertEqual(targets, [gm.OPEN_COMMAND[i] + gm.STEP_DEG])
                    else:
                        self.assertGreater(targets[-1], self.device.stops[i])
                        self.assertLessEqual(targets[-1], self.device.stops[i] + gm.MAX_NO_PROGRESS)

    def test_contact_during_initial_alignment_never_counts_as_closure(self):
        for n in (1, 2):
            with self.subTest(interrupted=n):
                self.mock("baseball")
                self.device.angles[:n] = [11., 4.][:n]
                self.motion.execute("open")
                read = self.device.read

                def bumped(verify=True):
                    if len(self.device.moves) == 3:
                        # 反馈像是已夹住，但被推偏的指还未发过有效收紧指令。
                        self.device.angles[:n] = [20., 11.][:n]
                        return dict(read(verify), currents_ma=[225]*n + [0]*(3-n))
                    return read(verify)

                self.device.read = bumped
                trial = self.check_missed_grip(gm.FINGERS[n:])
                self.assertEqual(trial.current_stop, [225]*n + [0]*(3-n))
                self.assertEqual(trial.targets[0], 11.5)
                for i, finger in enumerate(gm.FINGERS):
                    targets = [(a, d) for _, f, a, d in self.device.moves if f == finger]
                    if i < n:
                        self.assertEqual(targets, [((11.5, 4.5)[i], 200)])
                    else:
                        self.assertGreater(targets[-1][0], self.device.stops[i])
                        self.assertLessEqual(targets[-1][0], self.device.stops[i] + gm.MAX_NO_PROGRESS)
                if n == 1:
                    # 第一指退回自然张开位置，释放不能反向发出 18.5° 指令。
                    self.motion.retain_on_miss()
                    self.assertEqual(self.motion.hold_targets[0], 11.5)
                    self.device.angles[0] = 11.
                    count = len(self.device.moves)
                    self.motion.execute("release")
                    released = self.device.moves[count:]
                    self.assertFalse(any(f == 1 and a > 11.5 for _, f, a, _ in released))
                    for finger in (2, 3):
                        targets = [a for _, f, a, _ in released if f == finger]
                        self.assertEqual(targets, [gm.OPEN_COMMAND[finger-1]])

    def test_outage_during_last_read_requires_new_contact_evidence(self):
        self.motion.execute("open")
        self.watch()
        fresh = self.device.fresh
        attempts = []
        def reconnect():
            attempts.append(self.t)
            if len(attempts) == 1:
                raise RuntimeError(gm.READ_TIMEOUTS[0])
            return fresh()
        self.device.fresh = reconnect
        # 原有三指停滞证据失效，剩余允许行程不足以重新证明受阻。
        with self.assertRaisesRegex(gm._MissedGrip, "受阻"):
            self.motion.execute("grip")
        self.assertEqual([e[0] for e in self.events], ["pause", "resume"])
        self.assertIsNone(self.motion.hold_angles)
        self.assertEqual(self.events[0][2], self.events[1][2])
        for i, finger in enumerate(gm.FINGERS):
            targets = [a for _, f, a, _ in self.device.moves if f == finger]
            self.assertEqual(targets, sorted(set(targets)))
            self.assertLessEqual(targets[-1], self.device.stops[i] + 3.)

    def test_outage_before_first_release_command_resumes_without_regripping(self):
        for n in (1, 2):
            with self.subTest(slipped=n):
                self.mock("baseball")
                self.motion.execute("open")
                self.motion.execute("grip")
                self.watch()
                count = len(self.device.moves)
                read = self.device.read
                calls = []

                def slipped(verify=True):
                    calls.append(verify)
                    if len(calls) == 2:
                        self.device.angles[:n] = [11., 7.][:n]
                        raise RuntimeError(gm.READ_TIMEOUTS[0])
                    return read(verify)

                self.device.read = slipped
                if n == 2:
                    with self.assertRaisesRegex(RuntimeError, "松脱"):
                        self.motion.execute("release")
                    self.assertEqual([e[0] for e in self.events], ["pause"])
                    self.assertEqual(len(self.device.moves), count)
                    continue
                released = self.motion.execute("release")
                self.assertEqual([e[0] for e in self.events], ["pause", "resume"])
                self.assertEqual([e[2] for e in self.events], [count, count])
                self.assertEqual(released["angles_deg"][0], 11.)
                self.assertTrue(all(a <= z + gm.ZERO_TOL for a,z in zip(released["angles_deg"], gm.ZERO_DEG)))
                self.assertFalse(any(f == 1 for _, f, _, _ in self.device.moves[count:]))
                for _, f, a, _ in self.device.moves[count:]:
                    self.assertLess(a, self.motion.hold_targets[f-1])

    def test_over_current(self):
        self.motion.execute("open")
        self.device.currents[1] = -250
        with self.assertRaisesRegex(RuntimeError, "电流"):
            self.motion.execute("grip")
        self.assertFalse(self.device.moves)

    def test_final_feedback(self):
        for n in (1, 2):
            with self.subTest(changed=n):
                self.mock("baseball")
                self.motion.execute("open")
                checks = []
                def changed():
                    feedback = self.device.read()
                    checks.append(len(self.device.moves))
                    feedback["angles_deg"][1:1+n] = self.p.start_deg[1:1+n]
                    return feedback
                self.device.fresh = changed
                self.check_missed_grip((1, 3) if n == 1 else (1,))
                self.assertTrue(checks)
                self.assertTrue(all(count == len(self.device.moves) for count in checks))

    def test_closing_speed_and_direct_release(self):
        for speed in (0.5, 0.8, 1.5, 2.0, 2.1, 5., 7.5, 10.):
            with self.subTest(speed=speed):
                self.t = 0.0
                self.mock("pingpong")
                motion = gm._Motion(self.device, self.p, lambda: None, speed=speed)
                motion.execute("open")
                start = self.t
                motion.execute("grip")
                travel = max(t-z for t,z in zip(motion.hold_targets,gm.OPEN_COMMAND))
                self.assertGreaterEqual(self.t - start, travel/speed)
                self.assertLess(self.t - start, travel/speed + 1.5)
                for i in (1, 2, 3):
                    times = [t for t, f, _, _ in self.device.moves if f == i]
                    self.assertGreaterEqual(min(b-a for a, b in zip(times, times[1:])) + 1e-9, 0.5/speed)
                count, release_at = len(self.device.moves), self.t
                motion.execute("release")
                self.assertEqual(self.device.moves[count:],
                                 [(release_at, f, gm.OPEN_COMMAND[f-1], 200) for f in gm.FINGERS])

    def test_stop_while_waiting_at_low_speed(self):
        def guard():
            if self.t > 1.0:
                raise RuntimeError("中止")
        motion = gm._Motion(self.device, self.p, guard, speed=0.5)
        motion.execute("open")
        with self.assertRaisesRegex(RuntimeError, "中止"):
            motion.execute("grip")
        self.assertFalse(self.device.moves)

    def test_fast_closing_includes_three_real_command_gaps(self):
        # 用真实发令函数和模拟时钟，核对三根手指的间隔不会挤掉下一轮的时间。
        self.mock("pingpong")
        self.device.ptr = None
        send = self.device.send
        def move(ptr, finger, angle, setting, mode, delay, identity):
            self.assertEqual((mode, delay), (0x66, 0))
            send(finger, angle/10., setting)
        self.device.move = move
        self.device.send = gm.Hand.send.__get__(self.device)
        self.motion = gm._Motion(self.device, self.p, lambda: None, speed=10.)
        with patch("hand.sleep", self.tick):
            self.motion.execute("open")
            final = self.motion.execute("grip")
            self.check_closing_steps(final)
            for finger in gm.FINGERS:
                times = [t for t,f,_,_ in self.device.moves if f == finger]
                self.assertGreaterEqual(len(times), 10)
                self.assertAlmostEqual(times[9]-times[0], .45)
            count, start = len(self.device.moves), self.t
            self.motion.execute("release")
            released = self.device.moves[count:]
            self.assertEqual([a for _,_,a,_ in released], list(gm.OPEN_COMMAND))
            self.assertAlmostEqual(released[-1][0]-start, .04)
        self.assertEqual(gm.Hand.send_gap, .02)

    def test_cancel_after_first_open_target_blocks_remaining_fingers(self):
        self.device.angles[:] = [25.,14.,21.]
        send = self.device.send
        def stop_after_first(*args):
            send(*args)
            self.cancel = True
        self.device.send = stop_after_first
        with self.assertRaisesRegex(RuntimeError,"中止"):
            self.motion.execute("open")
        self.assertEqual(self.device.moves,[(0.,1,gm.OPEN_COMMAND[0],200)])

    def test_uncertain_release_is_not_repeated(self):
        self.motion.execute("open")
        self.motion.execute("grip")
        send = self.device.send
        count = len(self.device.moves)
        def uncertain(*args):
            send(*args)
            raise TimeoutError("发送超时")
        self.device.send = uncertain
        with self.assertRaisesRegex(RuntimeError,"不重发"):
            self.motion.execute("release")
        self.assertEqual([row[1:] for row in self.device.moves[count:]],[(1,gm.OPEN_COMMAND[0],200)])

    def test_aborted_closing_never_expands_by_itself(self):
        self.motion.execute("open")
        self.motion.execute("grip")
        self.cancel = True
        count = len(self.device.moves)
        with self.assertRaises(RuntimeError):
            self.motion.execute("release")
        self.assertEqual(len(self.device.moves), count)

    def watch(self):
        self.events = []
        self.motion.on_pause = lambda why: self.events.append(("pause", self.t, len(self.device.moves)))
        self.motion.on_resume = lambda: self.events.append(("resume", self.t, len(self.device.moves)))

    def outage(self, count=1):
        original = self.device.read
        def failed(verify=True):
            nonlocal count
            if count:
                count -= 1
                raise RuntimeError(gm.READ_TIMEOUTS[1])
            return original(verify)
        self.device.read = failed

    def test_direct_open_once_per_finger_without_waiting_for_closing_speed(self):
        for speed in (.5, 2., 10.):
            with self.subTest(speed=speed):
                self.mock("tennis")
                self.device.angles[:] = [24.,12.,25.]
                motion = gm._Motion(self.device, self.p, lambda: None, speed=speed)
                now = self.t
                self.assertTrue(gm.at_zero(motion.execute("open")))
                self.assertEqual(self.device.moves,
                                 [(now, f, gm.OPEN_COMMAND[f-1], 200) for f in gm.FINGERS])
                self.assertGreaterEqual(self.t-now,gm.SETTLE_TIME)

    def test_opening_quantized_feedback_does_not_reverse(self):
        self.device.angles[0] = 24
        self.watch()
        send = self.device.send
        def ahead(finger, target, drive):
            send(finger, target, drive)
            if finger == 1 and target == gm.OPEN_COMMAND[0]:
                self.device.angles[0] = 16.
        self.device.send = ahead
        self.assertTrue(gm.at_zero(self.motion.execute("open")))
        self.assertFalse(self.events)
        self.assertEqual([target for _,_,target,_ in self.device.moves], [gm.OPEN_COMMAND[0]])

    def test_lag_is_accepted_until_final_position(self):
        self.device.angles[0] = 24
        self.device.follow = False
        self.watch()
        original = self.device.read
        def delayed(verify=True):
            if self.device.moves and self.device.moves[-1][2] == gm.OPEN_COMMAND[0]:
                self.device.angles[0] = 18
                self.device.follow = True
            return original(verify)
        self.device.read = delayed
        self.assertTrue(gm.at_zero(self.motion.execute("open")))
        self.assertFalse(self.events)

    def test_final_feedback_can_settle_after_three_seconds(self):
        self.device.angles[0] = 20.
        self.device.follow = False
        read = self.device.read
        def delayed(verify=True):
            moves = self.device.moves
            if moves and moves[-1][2] == gm.OPEN_COMMAND[0] and self.t - moves[-1][0] >= 4.:
                self.device.angles[0] = 18.
            return read(verify)
        self.device.read = delayed
        self.assertTrue(gm.at_zero(self.motion.execute("open")))
        self.assertEqual([a for _,_,a,_ in self.device.moves], [18.5])
        self.assertGreaterEqual(self.t - self.device.moves[-1][0], 4. + gm.SETTLE_TIME)

    def test_final_timeout_pauses_but_does_not_restart_after_outage(self):
        self.device.angles[0] = 20.
        self.device.follow = False
        self.watch()
        read = self.device.read
        def interrupted(verify=True):
            moves = self.device.moves
            if moves and moves[-1][2] == gm.OPEN_COMMAND[0] and 3.5 <= self.t - moves[-1][0] < 9.5:
                raise RuntimeError(gm.READ_TIMEOUTS[1])
            return read(verify)
        self.device.read = interrupted
        with self.assertRaisesRegex(RuntimeError, "最终未到位"):
            self.motion.execute("open")
        self.assertEqual([e[0] for e in self.events], ["pause", "resume"])
        self.assertEqual([a for _,_,a,_ in self.device.moves], [18.5])
        paused = self.events[1][1] - self.events[0][1]
        self.assertGreaterEqual(paused, 6.)
        elapsed = self.t - self.device.moves[-1][0] - paused
        self.assertGreaterEqual(elapsed, 5.)
        self.assertLess(elapsed, 5.02)

    def test_grip_link_loss_does_not_replay(self):
        self.motion.execute("open")
        self.watch()
        send = self.device.send
        def interrupt(*args):
            send(*args)
            if len(self.device.moves) == 3:
                self.outage(3)
        self.device.send = interrupt
        final = self.motion.execute("grip")
        self.assertEqual([kind for kind, *_ in self.events], ["pause", "resume"])
        self.assertEqual(self.events[0][2], self.events[1][2])
        self.assertGreaterEqual(self.device.moves[3][0] - self.events[1][1], gm.STEP_TIME)
        self.check_closing_steps(final)

    def test_opening_after_short_loss_with_inflight_motion(self):
        self.device.angles[:] = [22.,11.,19.]
        self.watch()
        send = self.device.send
        def interrupt(finger, target, drive):
            send(finger,target,drive)
            if finger == 2 and target == gm.OPEN_COMMAND[1]:
                self.device.angles[1] = 8.
                self.outage(2)
        self.device.send = interrupt
        self.assertTrue(gm.at_zero(self.motion.execute("open")))
        self.assertEqual([e[0] for e in self.events], ["pause","resume"])
        self.assertEqual([t for _,i,t,_ in self.device.moves if i==2], [gm.OPEN_COMMAND[1]])

    def test_wrong_direction_during_opening_outage(self):
        self.device.angles[:] = [22.,11.,19.]
        self.watch()
        send = self.device.send
        def interrupt(finger, target, drive):
            send(finger,target,drive)
            if finger==3:
                self.device.angles[0] = 24.
                self.outage()
        self.device.send = interrupt
        with self.assertRaisesRegex(RuntimeError,"角度异常"):
            self.motion.execute("open")
        self.assertEqual([e[0] for e in self.events], ["pause"])
        self.assertEqual(len(self.device.moves),3)

    def test_open_fingers_may_move_from_contact_without_command_or_reset(self):
        self.motion.execute("open")
        self.device.velocity[:] = [2,0,-1]
        self.device.currents[:] = [26,-45,11]
        for row in ([14,7,9],[19,11,10],[24,10,16]):
            self.device.angles[:] = row
            self.assertEqual(self.motion.monitor()["angles_deg"],row)
        self.assertFalse(self.device.moves)
        send = self.device.send
        def first(finger,target,drive):
            self.device.velocity[:] = [0]*3
            send(finger,target,drive)
        self.device.send = first
        # 第 1 指被动偏转超过阻挡位置，没有向内收紧的有效反馈。
        self.check_missed_grip((2, 3))
        # 下降中手指被向内推，逐指按收紧前实测继续，不按旧零位把手指反向打开。
        self.assertEqual([x[2] for x in self.device.moves[:3]],[24.5,10.5,16.5])
        self.assertEqual([x[3] for x in self.device.moves[:3]],[200]*3)

    def test_closing_contact_recovery_respects_limits_after_passive_deflection(self):
        self.motion.execute("open")
        self.watch()
        self.device.angles[:] = [14,5,10]
        self.device.velocity[:] = [1,1,1]
        self.outage()
        self.motion.monitor()
        self.assertFalse(self.device.moves)
        send = self.device.send
        def bump(finger,target,drive):
            send(finger,target,drive)
            if len(self.device.moves) == 3:
                self.device.angles[:] = [7,19,8]
                self.outage(2)
            if len(self.device.moves) > 3:
                self.device.velocity[:] = [0]*3
        self.device.send = bump
        with self.assertRaises(gm._MissedGrip):
            self.motion.execute("grip")
        self.assertEqual([x[0] for x in self.events],["pause","resume"]*2)
        # 恢复通信后，1 指下一步 15° 与实测 7° 相差 8°，2 指被动越过目标，
        # 两指都不续发、不重设起点，只有 3 指能形成可靠受阻。
        self.assertEqual([row[2] for row in self.device.moves[:3]], [14.5,5.5,10.5])
        self.assertTrue(all(f == 3 for _,f,_,_ in self.device.moves[3:]))
        self.assertEqual(set(self.motion.trial.locked), {2})
        for i,f in enumerate(gm.FINGERS):
            moves = [(a,d) for t,k,a,d in self.device.moves if k == f]
            self.assertEqual([m[0] for m in moves],[(14.,5.,10.)[i]+gm.STEP_DEG*(j+1) for j in range(len(moves))])

    def test_deviations_use_current_stable_pose_without_rewriting_profile(self):
        for name,actual in (("baseball",[22,13,18]),("tennis",[22,10,17]),("pingpong",[29,17,23])):
            self.mock(name)
            self.motion.execute("open")
            self.watch()
            historical = tuple(self.p.angles_deg)
            self.device.stops[:] = actual
            final = self.motion.execute("grip")
            self.assertTrue(final["angle_mismatch"])
            self.check_closing_steps(final)
            self.assertEqual(self.motion.hold_angles, tuple(final["angles_deg"]))
            self.assertEqual(self.p.angles_deg,historical)
            before = list(self.device.moves)
            self.outage()
            self.motion.execute("check_hold")
            self.motion.monitor()
            self.assertEqual(self.device.moves,before)
            self.assertTrue(gm.at_zero(self.motion.execute("release")))

    def test_hold_reference_is_not_moved_by_gradual_drift(self):
        self.motion.execute("open")
        confirmed = tuple(self.motion.execute("grip")["angles_deg"])
        count = len(self.device.moves)
        self.device.angles[1] -= 1.
        self.motion.execute("check_hold")
        self.device.angles[1] -= 1.
        self.motion.monitor()
        self.assertEqual(self.motion.hold_angles, confirmed)
        self.device.angles[0] -= 1.
        self.motion.execute("check_hold")
        self.device.angles[0] -= 1.
        self.motion.monitor()
        self.assertEqual(self.motion.hold_angles, confirmed)
        self.assertEqual(len(self.device.moves), count)

    def test_final_bounce_settles_without_resending(self):
        for n in (1, 2):
            with self.subTest(bouncing=n):
                self.mock("baseball")
                self.motion.execute("open")
                reads = []

                def bounce():
                    reads.append((self.t, len(self.device.moves)))
                    result = self.device.read()
                    if len(reads) == 1:
                        result["angles_deg"][:n] = self.p.start_deg[:n]
                        result["velocity_raw"][:n] = [1]*n
                    return result

                self.device.fresh = bounce
                # 复核时有一指回弹就失去三指共同受阻的证据，不能重新发令。
                self.check_missed_grip(gm.FINGERS[n:])
                self.assertEqual([count for _,count in reads], [len(self.device.moves)])
                for finger in gm.FINGERS:
                    targets = [a for _, f, a, _ in self.device.moves if f == finger]
                    self.assertEqual(targets, sorted(set(targets)))

    def test_still_open_finger_does_not_count_as_a_grip(self):
        for n in (1, 2):
            with self.subTest(stuck=n):
                self.mock("baseball")
                self.motion.execute("open")
                send = self.device.send

                def stuck(finger, target, drive):
                    send(finger, target, drive)
                    self.device.angles[1:1+n] = self.p.start_deg[1:1+n]

                self.device.send = stuck
                self.check_missed_grip((1, 3) if n == 1 else (1,))
                self.motion.retain_on_miss()
                self.motion.execute("check_hold")

    def test_lost_while_holding_recovers_without_sending(self):
        self.motion.execute("open")
        self.motion.execute("grip")
        count = len(self.device.moves)
        self.watch()
        self.outage(2)
        self.motion.monitor()
        self.assertEqual([kind for kind, *_ in self.events], ["pause", "resume"])
        self.assertGreaterEqual(self.events[-1][1]-self.events[0][1], gm.SETTLE_TIME)
        self.assertEqual(count, len(self.device.moves))
        # 单指大幅回弹和任意速度反馈不阻止恢复，两指明显退回张开区才中止。
        self.device.velocity[:] = [-2, 3, -1]
        self.device.angles[0] = 11.
        self.outage()
        self.motion.execute("check_hold")
        self.assertEqual([e[0] for e in self.events], ["pause", "resume"]*2)
        self.device.angles[1] = 7.
        self.outage()
        with self.assertRaisesRegex(RuntimeError, "松脱"):
            self.motion.monitor()
        self.assertEqual([e[0] for e in self.events], ["pause", "resume"]*2 + ["pause"])
        self.assertEqual(count, len(self.device.moves))

    def test_overcurrent_during_transfer_reconnect_stops_before_resume(self):
        self.motion.execute("open")
        self.motion.execute("grip")
        self.watch()
        count = len(self.device.moves)
        self.device.currents[1] = -250
        self.outage()
        with self.assertRaisesRegex(RuntimeError, "保护上限"):
            self.motion.execute("check_hold")
        self.assertEqual([e[0] for e in self.events], ["pause"])
        self.assertEqual(count, len(self.device.moves))

    def test_seven_second_loss_while_holding_only_reads(self):
        self.motion.execute("open")
        final = self.motion.execute("grip")
        self.watch()
        moves = list(self.device.moves)
        start = self.t
        self.outage()
        def heartbeat():
            if self.t - start < 7.:
                raise RuntimeError(gm.READ_TIMEOUTS[0])
        self.device.confirm_link = heartbeat
        sample = self.motion.execute("check_hold")
        self.assertEqual(sample["angles_deg"], final["angles_deg"])
        self.assertEqual([e[0] for e in self.events], ["pause", "resume"])
        self.assertGreaterEqual(self.t - start, 7. + gm.SETTLE_TIME)
        self.assertLess(self.t - start, 8.)
        self.assertEqual(self.device.moves, moves)

    def test_late_reconnect_must_still_prove_stability_in_time(self):
        self.motion.execute("open")
        self.watch()
        start = self.t
        self.outage()
        def heartbeat():
            if self.t - start < 7.8:
                raise RuntimeError(gm.READ_TIMEOUTS[0])
        self.device.confirm_link = heartbeat
        with self.assertRaisesRegex(RuntimeError, "8 秒"):
            self.motion.monitor()
        self.assertEqual([e[0] for e in self.events], ["pause"])
        self.assertFalse(self.device.moves)

    def test_wait_for_firmware_before_reopening(self):
        self.motion.execute("open")
        self.watch()
        self.outage()
        checks = []
        def heartbeat():
            checks.append(self.t)
            if len(checks) <= 5:
                raise RuntimeError(gm.READ_TIMEOUTS[0])
        self.device.confirm_link = heartbeat
        with patch.object(self.device, "fresh", wraps=self.device.fresh) as fresh:
            self.motion.monitor()
            fresh.assert_called_once()
        self.assertEqual(len(checks), 6)
        self.assertEqual([e[0] for e in self.events], ["pause","resume"])

    def test_holding_requires_arm_pause_guard(self):
        self.motion.execute("open")
        self.motion.execute("grip")
        self.outage()
        with self.assertRaisesRegex(RuntimeError, "暂停控制"):
            self.motion.monitor()

    def test_unsafe_reconnect_does_not_resume(self):
        for kind, reason in (("angle", "角度"), ("current", "电流"), ("temperature", "温度"),
                             ("limit", "保护参数"), ("identity", "固件"), ("speed", "8 秒")):
            with self.subTest(kind=kind):
                self.mock("baseball")
                self.motion.execute("open")
                self.watch()
                self.outage()
                def reconnect():
                    if kind == "angle":
                        self.device.angles[0] = gm.MAX_ANGLE + 1
                    if kind == "current":
                        self.device.currents[1] = -250
                    if kind == "temperature":
                        return dict(self.device.read(), temperature_c=[70,35,35])
                    if kind == "limit":
                        self.device.temps = [75]*3
                    if kind == "identity":
                        raise RuntimeError("固件不符")
                    if kind == "speed":
                        self.device.velocity[0] = 1
                        self.motion.state = "ready"
                    return self.device.read()
                self.device.fresh = reconnect
                with self.assertRaisesRegex(RuntimeError, reason):
                    self.motion.monitor()
                self.assertEqual([e[0] for e in self.events], ["pause"])
                self.assertFalse(self.device.moves)

    def test_persistent_timeout_aborts_without_retrying_commands(self):
        self.motion.execute("open")
        self.watch()
        self.outage(5000)
        start = self.t
        with self.assertRaisesRegex(RuntimeError, "8 秒"):
            self.motion.monitor()
        self.assertGreaterEqual(self.t-start, 8.)
        self.assertLess(self.t-start, 8.1)
        self.assertEqual([e[0] for e in self.events], ["pause"])
        self.assertFalse(self.device.moves)

    def test_uncertain_send_fails_immediately(self):
        self.motion.execute("open")
        self.watch()
        send = self.device.send
        def uncertain(*args):
            send(*args)
            raise TimeoutError("发送超时")
        self.device.send = uncertain
        with self.assertRaisesRegex(RuntimeError, "不重发"):
            self.motion.execute("grip")
        self.assertEqual(len(self.device.moves), 1)
        self.assertFalse(self.events)

    def test_cancel_during_outage(self):
        self.motion.execute("open")
        self.watch()
        self.outage()
        def stop():
            self.cancel = True
            return self.device.read()
        self.device.fresh = stop
        with self.assertRaisesRegex(RuntimeError, "中止"):
            self.motion.monitor()
        self.assertEqual([e[0] for e in self.events], ["pause"])


class InputTests(unittest.TestCase):
    def test_worker_keeps_monitor_alive_on_miss_and_opens_only_on_request(self):
        flag = Event()
        with gm.Gripper(profiles()["baseball"], flag, speed=10., factory=EmptyDevice) as gripper:
            gripper.open()
            result = gripper.grip()
            self.assertIs(result["missed"], True)
            self.assertEqual("受阻不足三指", result["reason"])
            self.assertTrue(gripper.process.is_alive())
            self.assertFalse(flag.is_set())
            self.assertEqual(tuple(gripper.check_hold()["angles_deg"]), result["angles_deg"])
            self.assertFalse(gm.at_zero(gripper.check_hold()))
            self.assertTrue(gm.at_zero(gripper.release()))
        self.assertFalse(flag.is_set())

    def test_worker_contact_while_waiting_then_grip_and_release(self):
        flag = Event()
        with gm.Gripper(profiles()["baseball"],flag,factory=ContactDevice) as gripper:
            self.assertTrue(gm.at_zero(gripper.open()))
            # 让子进程实际轮询多轮，检验碰球时不会发出全局中止。
            sleep(.25)
            self.assertFalse(flag.is_set())
            result = gripper.grip()
            self.assertTrue(result["angle_mismatch"])
            self.assertEqual(result["stable_fingers"], (1, 2, 3))
            self.assertEqual(result["angles_deg"],[22.,13.,18.])
            self.assertEqual(gripper.check_hold()["angles_deg"],result["angles_deg"])
            self.assertTrue(gm.at_zero(gripper.release()))
        self.assertFalse(flag.is_set())

    def test_speed_range(self):
        for invalid in (0.49, 10.01, False, True, None, "1.0", float("nan"), float("inf")):
            with self.assertRaisesRegex(ValueError, "速度"):
                gm.Gripper(profiles()["baseball"], Event(), speed=invalid, factory=Device)

    def test_latest_height_and_grip_are_independent(self):
        # 模拟两个目录中每个球的最新文件，故意令原高度快照与最新高度都不同。
        root = Path("模拟结果")
        heights, grips = records()
        files = {}
        for index, (ball, label) in enumerate(gm.BALLS.items(), 1):
            h, g = heights[ball], grips[ball]
            h.update(schema_version=1, ball=ball, calibration=f"新台面{index}",
                     recorded_at="2026-12-25T09:25:31+08:00")
            h["z_mm"] += index
            h["actual_position"][2] = h["z_mm"]
            g["height"]["recorded_at"] = "2026-12-23T12:00:00+08:00"
            g.update(schema_version=1, ball=ball, firmware="0x6a07", control_mode="0x66",
                     recorded_at="2026-12-24T13:01:00+08:00", force_verified=False,
                     currents_ma=[0]*3, peak_ma=[10]*3, limit_ma=[250]*3, normal_raw_n=[0]*3)
            for directory, version, data in (("抓取高度", index+1, h), ("抓取力度", index+5, g)):
                folder = root / directory
                files[folder / f"{label}_00000001.json"] = "过期记录"
                files[folder / f"{label}_{version:08d}.json"] = json.dumps(data)
        def versions(folder, pattern):
            return [p for p in files if p.parent == folder and p.match(pattern)]
        with patch.object(Path, "glob", autospec=True, side_effect=versions), \
                patch.object(Path, "read_text", autospec=True, side_effect=lambda p, **_: files[p]):
            loaded = gm.load_profiles(root)
            for ball, p in loaded.items():
                self.assertEqual(p.z_mm, heights[ball]["z_mm"])
                self.assertEqual(p.drive_setting, grips[ball]["drive_setting"])
                self.assertEqual(p.drive_by_finger, grips[ball]["drive_by_finger"])
                self.assertEqual(p.target_deg, grips[ball]["target_deg"])
                self.assertEqual(p.angles_deg, grips[ball]["angles_deg"])
            files[root / "抓取力度" / "棒球_00000007.json"] = "损坏"
            with self.assertRaisesRegex(ValueError, "棒球_00000007"):
                gm.load_profiles(root)

    def test_metadata_changes_do_not_change_grip_parameters(self):
        rows = records()
        before = profiles(rows)
        rows[0]["baseball"].update(recorded_at="T3", calibration="B")
        rows[1]["tennis"]["height"].update(calibration="C", recorded_at="T4", z_mm=42.)
        self.assertEqual(profiles(rows), before)

    def test_controller_units_and_frame_still_checked(self):
        for key, value in (("controller_ip", "other"), ("pose_units", ["m"]*3 + ["deg"]*3),
                           ("current_tool_id", 1), ("current_user_id", 2)):
            rows = records()
            rows[0]["baseball"][key] = value
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, "控制器|坐标系"):
                profiles(rows)

    def test_missing_latest_record_blocks_pick(self):
        for data in (0, 1):
            rows = records()
            del rows[data]["pingpong"]
            with self.assertRaisesRegex(ValueError, "缺少乒乓球"):
                profiles(rows)

    def test_bad_record(self):
        # 标定档案中 24.5° 与 19° 的差值仍超限，不能套用抓球时的 7°。
        for name, value in (("drive_by_finger", (215,214,214)), ("angles_deg", (17,11,17)),
                            ("angles_deg", (19,11,17)),
                            ("start_deg", (22,7,13)), ("target_deg", (24.7,14.5,20.5))):
            rows = records()
            rows[1]["baseball"][name] = value
            with self.assertRaises(ValueError):
                profiles(rows)

    def test_pre_cancel(self):
        flag = Event()
        flag.set()
        with self.assertRaisesRegex(RuntimeError, "未连接"):
            with gm.Gripper(profiles()["baseball"], flag, factory=Device):
                self.fail("中止后不应连接")

    def test_child_fault_sets_shared_flag(self):
        flag = Event()
        with self.assertRaisesRegex(RuntimeError, "模拟断线"):
            with gm.Gripper(profiles()["baseball"], flag, factory=BadLink):
                self.fail("断线不应开始任务")
        self.assertTrue(flag.is_set())

    def test_spawn_and_cancel(self):
        flag = Event()
        with self.assertRaisesRegex(RuntimeError, "停止"):
            with gm.Gripper(profiles()["baseball"], flag, speed=0.5, factory=Device) as gripper:
                self.assertTrue(gm.at_zero(gripper.open()))
                flag.set()
                gripper.grip()
        self.assertFalse(gripper.process.is_alive())

    def test_worker_pause_handshake(self):
        flag = Event()
        events = []
        with gm.Gripper(profiles()["baseball"], flag, factory=ShortLoss,
                        on_pause=lambda reason: events.append("暂停"),
                        on_resume=lambda: events.append("继续")) as gripper:
            self.assertTrue(gm.at_zero(gripper.open()))
        self.assertFalse(flag.is_set())
        self.assertEqual(events, ["暂停", "继续"])

    def test_worker_waits_for_initial_reply(self):
        flag = Event()
        events = []
        with gm.Gripper(profiles()["baseball"], flag, factory=ConnectionDelay,
                        on_pause=lambda reason: events.append("等待"),
                        on_resume=lambda: events.append("就绪")):
            self.assertEqual(events, ["等待", "就绪"])
        self.assertFalse(flag.is_set())


if __name__ == "__main__":
    unittest.main()
