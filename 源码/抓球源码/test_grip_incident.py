"""离线复现抓球时的手指偏转、收紧停发与复核。"""

import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import grip_motion as gm
from test_grip_motion import Device, profiles


class GripIncidentTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.enterContext(patch.object(gm, "monotonic", lambda: self.now))
        self.enterContext(patch.object(gm, "sleep", self.tick))
        self.profiles = profiles()

    def tick(self, elapsed):
        self.now += elapsed
        self.assertLess(self.now, 60.)

    def opened(self, ball):
        profile = self.profiles[ball]
        device = Device(profile)
        device.angles[:] = [17., 6., 12.]
        motion = gm._Motion(device, profile, lambda: None, speed=5.)
        motion.execute("open")
        self.assertEqual(motion.open_angles, (17., 6., 12.))
        self.assertEqual(device.moves, [])
        return motion, device

    def test_baseball_outward_deflection(self):
        # 下降后第一指从 17° 被动张到 13°。分别模拟自由跟随和保持在 13°。
        for first_stop in (gm.MAX_ANGLE, 13.):
            with self.subTest(first_stop=first_stop):
                motion, device = self.opened("baseball")
                device.angles[0] = 13.
                device.stops[:] = [first_stop, gm.MAX_ANGLE, gm.MAX_ANGLE]
                before = []
                send = device.send

                def record(finger, target, drive):
                    before.append(device.angles[finger - 1])
                    send(finger, target, drive)

                with patch.object(device, "send", record), self.assertRaises(gm._MissedGrip):
                    motion.execute("grip")
                self.assertFalse(motion.trial.locked)
                self.assertEqual({m[1] for m in device.moves}, {1, 2, 3})
                previous = {1: 13.}
                times = {}
                for actual, (when, finger, target, drive) in zip(before, device.moves, strict=True):
                    if finger in previous:
                        self.assertEqual(target - previous[finger], gm.STEP_DEG)
                    if finger in times:
                        self.assertGreaterEqual(when - times[finger], gm.STEP_DEG / 5. - 1e-8)
                    previous[finger], times[finger] = target, when
                    self.assertLessEqual(target, gm.MAX_ANGLE)
                    self.assertLessEqual(target - actual, gm.CLOSE_MAX_LEAD)
                    self.assertLessEqual(drive, gm.CLOSING_DRIVE["baseball"])
                    self.assertGreaterEqual(drive, 200)
                if first_stop == 13.:
                    self.assertLessEqual(previous[1] - 13., gm.MAX_NO_PROGRESS)
                else:
                    self.assertEqual(previous[1], gm.MAX_ANGLE)

    def test_second_finger_can_continue_from_logged_pose(self):
        # 21:12 网球和乒乓球的 2 号指都停在末令 26.5°、实测 22°，
        # 最后一次实测角变化之后已追加 1°。只核对下一步，不推断是否碰球。
        for ball in ("tennis", "pingpong"):
            with self.subTest(ball=ball):
                motion, device = self.opened(ball)
                device.angles[1] = 22.
                trial = gm._Sweep(list(gm.OPEN_COMMAND), False, [True, False, True])
                trial.targets[1] = 26.5
                travel = [gm._Travel(a, t) for a, t in zip(device.angles, trial.targets)]
                travel[1].progress_at = 25.5
                motion.advance(trial, device.read(), travel)
                self.assertEqual([(f, a) for _, f, a, _ in device.moves], [(2, 27.)])

    def test_seven_degree_boundary_applies_to_each_finger_and_pressure_step(self):
        # 将无进展行程保持在 3° 内，单独检查 7° 和下一步 7.5°。
        for ball in gm.BALLS:
            for gap in (7., 7.5):
                for pressure in (False, True):
                    with self.subTest(ball=ball, gap=gap, pressure=pressure):
                        motion, device = self.opened(ball)
                        device.angles[:] = [25., 22., 23.]
                        sample = device.read()
                        trial = gm._Sweep([a + gap - .5 for a in device.angles], False, [False]*3)
                        travel = [gm._Travel(a, t-1.) for a,t in zip(device.angles, trial.targets)]
                        if pressure:
                            trial.pending = {0, 1, 2}
                            motion.sent = [self.now - 1.] * 3
                            motion._tighten(trial, sample, sample, trial.pending.copy(), travel)
                        else:
                            motion.advance(trial, sample, travel)
                        expected = [(1, 32.), (2, 29.), (3, 30.)] if gap == 7. else []
                        self.assertEqual([(f, a) for _, f, a, _ in device.moves], expected)
                        if gap > 7. and not pressure:
                            self.assertEqual(trial.stop_reason, ["下一步超过跟随偏差上限"] * 3)

    def test_baseball_static_outside_open_command(self):
        # 第一指在回正区静止，不能用另外两指的受阻代替这一指的收紧。
        motion, device = self.opened("baseball")
        device.angles[0] = 13.
        device.stops[:] = [14., 15., 20.]
        motion.trace = gm._HandTrace("grip")
        with self.assertRaisesRegex(gm._MissedGrip, "受阻不足三指"):
            motion.execute("grip")
        self.assertEqual(device.angles, device.stops)
        self.assertEqual(set(motion.trial.locked), {1, 2})
        first = [target for _, finger, target, _ in device.moves if finger == 1]
        self.assertEqual(first, [13.5, 14., 14.5, 15., 15.5, 16., 16.5])
        causes = [detail for _,label,detail in motion.trace.events() if label == "逐指停发原因"]
        self.assertEqual(len(causes),3)
        self.assertIn("无进展行程",causes[0])
        self.assertIn("末令 16.5°",causes[0])
        self.assertIn("未计入受阻",causes[0])
        self.assertTrue(all("速度反馈" in line for line in causes))

    def test_uncommanded_inward_drift_does_not_count(self):
        motion, device = self.opened("baseball")
        device.angles[:] = [20.,11.,17.]
        device.follow = False
        original = device.read
        def drift(verify=True):
            if motion.trial is not None and not device.moves:
                device.angles[:] = [21.,12.,18.]
            return original(verify)
        with patch.object(device,"read",drift), self.assertRaises(gm._MissedGrip):
            motion.execute("grip")
        self.assertFalse(motion.trial.locked)

    def test_passive_closure_is_not_grip_evidence(self):
        motion, device = self.opened("baseball")
        # 即使被动偏转至旧标定角度，三指未在发令后推进也不能算受阻。
        device.angles[:] = device.profile.angles_deg
        device.follow = False
        with self.assertRaises(gm._MissedGrip):
            motion.execute("grip")
        self.assertFalse(motion.trial.locked)

    def tennis(self, *, limited=True):
        motion, device = self.opened("tennis")
        start = motion.open_angles
        end = (22., 17., 15.)
        send = device.send

        def simulate(finger, target, drive):
            send(finger, target, drive)
            i = finger - 1
            if target == gm.OPEN_COMMAND[i]:
                return
            # 日志只记录了末次目标和实测角度。中间整度反馈和余指非零速度由模拟设备生成。
            opened = gm.OPEN_COMMAND[i]
            stop = (24.5, 19.5, 15.5)[i]
            progress = min(1., (target - opened) / (stop - opened))
            device.angles[i] = math.floor(start[i] + progress * (end[i] - start[i]))
            if limited and finger == 2 and target == 19.5:
                # 旧行程上限已取消。模拟此处单指限流，复现原先 48 条命令后停发的局面。
                device.velocity[1] = 10
                device.currents[1] = device.profile.drive_by_finger[1]

        self.enterContext(patch.object(device, "send", simulate))
        return motion, device

    def check_tennis_trace(self, device, *, limited=True):
        self.assertEqual(len(device.moves), 48 if limited else 52)
        self.assertEqual(device.last, [26.5, 19.5 if limited else 21.5, 17.5])
        self.assertEqual(device.angles, [22., 17., 15.])

    def test_tennis_unsettled_second_finger_retains_pose_until_release(self):
        motion, device = self.tennis()
        with self.assertRaisesRegex(gm._MissedGrip, "受阻不足三指"):
            motion.execute("grip")
        self.assertEqual(motion.state, "missed")
        self.assertEqual(set(motion.trial.locked), {0, 2})
        self.check_tennis_trace(device)
        commands = device.moves.copy()
        motion.retain_on_miss()
        motion.execute("check_hold")
        self.assertEqual(motion.hold_targets, tuple(device.last))
        self.assertEqual(motion.hold_angles, tuple(device.angles))
        self.assertEqual(device.moves, commands)
        device.velocity[1] = 0
        device.currents[1] = 0
        self.assertTrue(motion._opened(motion.execute("release")))
        self.assertEqual(tuple(device.last), gm.OPEN_COMMAND)
        motion.next_ball(self.profiles["pingpong"])
        self.assertEqual(motion.state, "open")

    def test_worker_retains_session_after_two_contacts(self):
        _, device = self.tennis()
        results = []
        messages = iter(("open","grip","check_hold","release",("next_ball",self.profiles["pingpong"])))
        flag = SimpleNamespace(value=False)
        pulse = SimpleNamespace(value=self.now)
        def receive():
            request = next(messages)
            if request in ("check_hold","release"):
                self.check_tennis_trace(device)
            if request == "release":
                device.velocity[1] = 0
                device.currents[1] = 0
            return request
        def reply(msg):
            results.append(msg)
            if msg[0] == "next_ball":
                flag.value = True
        def tick(delay):
            self.tick(delay)
            pulse.value = self.now
        channel = SimpleNamespace(poll=lambda _:True,send=reply,recv=receive,close=lambda:None)
        with patch.object(gm,"sleep",tick):
            gm._worker(device.profile,channel,flag,pulse,SimpleNamespace(value=0.),lambda:device,5.,None,True)
        self.assertEqual([k for k,_,_ in results],["ready","open","grip","check_hold","release","next_ball"])
        self.assertIs(results[2][1]["missed"],True)
        self.assertEqual(results[2][1]["reason"],"受阻不足三指")
        self.assertTrue(any(event=="收紧判定" and "受阻不足三指" in info for _, event, info in results[2][2]))
        self.assertEqual(tuple(device.last),gm.OPEN_COMMAND)

    def test_tennis_continues_past_old_limit_until_all_three_obstructed(self):
        motion, device = self.tennis(limited=False)
        result = motion.execute("grip")
        self.assertEqual(result["stable_fingers"], (1, 2, 3))
        self.check_tennis_trace(device, limited=False)
        self.assertEqual([(f, a) for _, f, a, _ in device.moves[48:]],
                         [(2, 20.), (2, 20.5), (2, 21.), (2, 21.5)])

    def test_tennis_slow_final_read(self):
        # 三指在复读开始前已经各自受阻，复读返回时刚过判断时限。
        for change in ("无变化", "第一指偏转", "第二指偏转", "第二指又开始运动"):
            with self.subTest(change=change):
                motion, device = self.tennis(limited=False)
                checks = []

                def delayed():
                    checks.append(self.now - device.moves[-1][0])
                    gm.sleep(1.49)
                    sample = device.read()
                    if change == "第一指偏转":
                        sample["angles_deg"][0] -= 2.
                    elif change == "第二指偏转":
                        sample["angles_deg"][1] += 2.
                    elif change == "第二指又开始运动":
                        sample["velocity_raw"][1] = 10
                    return sample

                with patch.object(device, "fresh", delayed):
                    if change == "无变化":
                        self.assertEqual(motion.execute("grip")["stable_fingers"], (1, 2, 3))
                    else:
                        with self.assertRaisesRegex(gm._MissedGrip, "收紧复核未通过"):
                            motion.execute("grip")
                        self.assertEqual(motion.state, "missed")
                self.check_tennis_trace(device, limited=False)
                self.assertEqual(len(checks), 1)
                self.assertLess(checks[0], gm.CONTACT_WAIT)
                self.assertGreater(checks[0] + 1.49, gm.CONTACT_WAIT)
