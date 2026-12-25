"""校验收紧过程的受阻判据。仅用虚拟时钟和仿真手指。"""

import unittest
from itertools import combinations
from unittest.mock import patch

import grip_motion as gm
from test_grip_motion import Device, profiles


class ContactTests(unittest.TestCase):
    def setUp(self):
        self.t = 0.
        self.enterContext(patch.object(gm, "monotonic", lambda: self.t))
        self.enterContext(patch.object(gm, "sleep", self.tick))

    def tick(self, dt):
        self.t += dt
        # 最慢档的空行程可一直走到绝对角度上限，另给张开、复核和松手留时间。
        if self.t >= gm.MAX_ANGLE / gm.MIN_CLOSE_SPEED + 10:
            raise AssertionError("收紧超时")

    def setup_grip(self, ball="baseball", speed=2.):
        self.t = 0.
        self.p = profiles()[ball]
        self.device = Device(self.p)
        self.motion = gm._Motion(self.device, self.p, lambda: None, speed=speed)
        self.motion.execute("open")

    def setup_pingpong_boundary(self, first=(36.5, 27.5, 29.), speed=2.):
        return self.setup_delayed_boundary("pingpong", (31, 22, 28), first, speed)

    def setup_pingpong_last_steps(self, speed=2.):
        # 第三指先锁，第二指实测从 22° 到 23° 后仅剩两步，第一指更早已停住。
        return self.setup_delayed_boundary("pingpong", (31, 23, 26), (37., 29., 26.5), speed)

    def setup_pingpong_three_limits(self, speed=2.):
        # 每指在最后一次实际进展后独立推进三个半度指令，再等候静止反馈。
        return self.setup_delayed_boundary("pingpong", (31, 23, 26), (36.5, 28.5, 31.5), speed)

    def setup_tennis_boundary(self, first=(28.5, 17.5, 15.), speed=2., third=15):
        self.setup_delayed_boundary("tennis", (23, 12, third), first, speed)

    def setup_tennis_last_steps(self, speed=2.):
        # 第二指先锁定在 11°，之后回弹一个读数。第一指到 25° 后只剩两个半度指令。
        original = self.setup_delayed_boundary("tennis", (25, 11, 24), (31., 13., 25.5), speed)
        send = self.device.send
        def rebound(finger, target, drive):
            send(finger, target, drive)
            if 1 in self.motion.trial.locked:
                self.device.angles[1] = 10
        self.device.send = rebound
        return original

    def setup_baseball_boundary(self, first=26.5, speed=2.):
        # 第一指先到跟随上限，第二指常规锁定。第三指还需越过旧上限 23.5°。
        return self.setup_delayed_boundary("baseball", (21, 9, 21), (first, 11., 22.), speed)

    def setup_delayed_boundary(self, ball, end, first, speed):
        from math import floor

        self.setup_grip(ball, speed)
        # 用整度反馈模拟各指先后停住，first 指定首次读到各指最终角度时的指令值。
        # 在 7° 边界复核时，首次指令比实测大 5.5° 可再发三步，大 6° 仅能再发两步。
        self.assertEqual(gm.CLOSE_MAX_LEAD, 7.)
        send = self.device.send
        def delayed(finger, target, drive):
            i = finger - 1
            opened, start = gm.OPEN_COMMAND[i], self.p.start_deg[i]
            previous = opened if self.device.last[i] is None else self.device.last[i]
            self.assertEqual(target - previous, gm.STEP_DEG)
            self.assertGreaterEqual(drive, 200)
            limit = 205 if ball == "pingpong" else 230
            self.assertLessEqual(drive, limit)
            self.assertLessEqual(target - self.device.angles[i], gm.CLOSE_MAX_LEAD)
            self.assertLessEqual(target, gm.MAX_ANGLE)
            send(finger, target, drive)
            value = start + (target - opened) * (end[i] - start) / (first[i] - opened)
            self.device.angles[i] = min(end[i], floor(value))
        self.device.send = delayed
        return send

    def assert_three_steps_and_hold(self, firsts):
        verified = []
        def fresh():
            verified.append((self.t, len(self.device.moves)))
            return self.device.read()
        self.device.fresh = fresh
        result = self.motion.execute("grip")
        self.assertTrue(verified)
        self.assertEqual(verified[-1][1], len(self.device.moves))
        for finger, first in enumerate(firsts, 1):
            steps = [(t,a) for t,f,a,_ in self.device.moves if f == finger and a >= first]
            self.assertEqual([a for _,a in steps], [first + .5*j for j in range(4)])
            self.assertGreaterEqual(verified[-1][0] - steps[-1][0], max(self.motion.interval, gm.SETTLE_TIME))
        return result

    def test_baseball_boundary_keeps_original_closure_then_confirms_three(self):
        for speed in (.5, 1.3, 2.):
            with self.subTest(speed=speed):
                send = self.setup_baseball_boundary(speed=speed)
                result = self.assert_three_steps_and_hold((26.5,))
                self.assertEqual(result["stable_fingers"], (1, 2, 3))
                self.assertEqual(result["angles_deg"], [21, 9, 21])
                self.assertEqual(self.motion.hold_targets, (28., 13., 24.))
                self.assertEqual(self.device.moves[-1][1:], (3, 24., 230))
                self.assertEqual(result["currents_ma"], [0, 0, 0])
                self.motion.execute("check_hold")
                self.device.send = send
                self.assertTrue(gm.at_zero(self.motion.execute("release")))

    def test_baseball_two_normal_locks_hold_while_third_closes_from_sixteen(self):
        # 实测 20°、9°、16° 时前两指已受阻，之后只向第三指发收紧指令。
        self.setup_delayed_boundary("baseball", (20, 9, 21), (21., 11., 22.), 2.)
        send = self.device.send
        rest = []
        def recorded(finger, target, drive):
            if {0, 1}.issubset(self.motion.trial.locked):
                rest.append((finger, target, drive, tuple(self.device.angles)))
            send(finger, target, drive)
        self.device.send = recorded
        result = self.motion.execute("grip")
        self.assertEqual(rest[0][-1], (20, 9, 16))
        self.assertEqual([(f, a) for f, a, _, _ in rest], [(3, 17.+i*.5) for i in range(15)])
        self.assertEqual(rest[-1][2], 230)
        self.assertEqual(result["stable_fingers"], (1, 2, 3))
        self.assertEqual(result["angles_deg"], [20, 9, 21])
        self.assertEqual(self.motion.hold_targets, (23., 13., 24.))

    def test_baseball_third_obstruction_stops_before_travel_limit(self):
        self.setup_delayed_boundary("baseball", (21, 9, 16), (26.5, 11., 17.), 2.)
        result = self.motion.execute("grip")
        self.assertEqual(result["stable_fingers"], (1, 2, 3))
        self.assertEqual(self.motion.hold_targets[2], 19.)

    def test_baseball_current_limit_stops_third_even_with_boundary_candidate(self):
        self.setup_baseball_boundary()
        send = self.device.send
        def limited(finger, target, drive):
            send(finger, target, drive)
            if finger == 3 and target >= 23.:
                self.assertEqual(self.device.last[0] - self.device.angles[0], 7.)
                self.device.currents[2] = 214
        self.device.send = limited
        with self.assertRaisesRegex(gm._MissedGrip, "受阻不足三指"):
            self.motion.execute("grip")
        self.assertEqual(self.device.last, [28., 13., 23.])
        self.assertNotIn(2, self.motion.trial.locked)
        self.assertEqual(tuple(self.motion.trial.current_stop), (0, 0, 214))

    def test_baseball_fresh_following_progress_resumes_permitted_steps(self):
        # 3 指起初滞后，复核时有了新进展，必须按新反馈重新计算下一步。
        self.setup_delayed_boundary("baseball", (21, 9, 20), (26.5, 11., 25.5), 2.)
        send = self.device.send
        checks = []
        def delayed(finger, target, drive):
            send(finger, target, drive)
            if finger == 3 and checks:
                self.device.angles[2] = 22.
        def fresh():
            checks.append(self.device.last[2])
            if len(checks) == 1:
                self.device.angles[2] = 22.
            return self.device.read()
        self.device.send = delayed
        self.device.fresh = fresh
        result = self.motion.execute("grip")
        self.assertEqual(checks, [27., 29.])
        self.assertEqual(result["stable_fingers"], (1, 2, 3))
        self.assertEqual(self.motion.hold_targets, (28., 13., 29.))

    def test_baseball_same_last_frame_without_sustained_obstruction_is_not_enough(self):
        self.setup_baseball_boundary(first=27.)
        with self.assertRaisesRegex(gm._MissedGrip, "棒球受阻不足三指.*锁定指号 2、3"):
            self.motion.execute("grip")
        self.assertEqual(self.device.last, [28., 13., 24.])
        self.assertEqual(self.device.angles, [21, 9, 21])
        self.assertIsNone(self.motion.hold_targets)

    def test_baseball_interrupted_recheck_does_not_reuse_old_contact(self):
        self.setup_baseball_boundary()
        self.assert_interrupted_recheck_blocks_lift()

    def test_baseball_whole_degree_plateau_while_motor_turns_does_not_count(self):
        self.setup_baseball_boundary()
        self.device.velocity[0] = 10
        with self.assertRaisesRegex(gm._MissedGrip, "棒球受阻不足三指"):
            self.motion.execute("grip")
        self.assertEqual(self.device.last, [28., 13., 24.])
        self.assertIsNone(self.motion.hold_angles)

    def test_baseball_moving_on_fresh_read_restarts_still_time_without_more_force(self):
        self.setup_baseball_boundary()
        checks = []
        def fresh():
            checks.append(self.t)
            sample = self.device.read()
            if len(checks) == 1:
                sample["velocity_raw"][0] = 10
            return sample
        self.device.fresh = fresh
        result = self.motion.execute("grip")
        self.assertEqual(result["stable_fingers"], (1, 2, 3))
        self.assertEqual(len(checks), 2)
        self.assertGreaterEqual(checks[1]-checks[0], gm.SETTLE_TIME)
        self.assertEqual(self.motion.hold_targets[:2], (28., 13.))
        self.assertEqual(sum(f == 1 and a == 28. for _,f,a,_ in self.device.moves), 1)

    def test_baseball_verified_boundary_does_not_retighten_on_one_degree_change(self):
        self.setup_baseball_boundary(first=26.)
        send = self.device.send
        def bump(finger, target, drive):
            send(finger, target, drive)
            if finger == 3 and target == 22.:
                self.device.angles[0] = 22.
        self.device.send = bump
        result = self.motion.execute("grip")
        self.assertEqual(result["stable_fingers"], (1, 2, 3))
        self.assertEqual(self.motion.hold_targets, (28., 13., 24.))
        self.assertEqual(max(a for _,f,a,_ in self.device.moves if f == 1), 28.)

    def test_baseball_remaining_motor_still_turning_at_limit_does_not_lift(self):
        self.setup_delayed_boundary("baseball", (21, 9, 21), (26.5, 11., 26.5), 2.)
        self.device.velocity[2] = 10
        with self.assertRaisesRegex(gm._MissedGrip, "受阻不足三指"):
            self.motion.execute("grip")
        self.assertEqual(self.device.last, [28., 13., 28.])
        self.assertIsNone(self.motion.hold_targets)

    def test_tennis_boundary_three_stopped_fingers_confirmed_in_fresh_session(self):
        for speed in (.5, 2.):
            with self.subTest(speed=speed):
                self.setup_tennis_boundary(speed=speed)
                result = self.assert_three_steps_and_hold((28.5, 17.5))
                self.assertEqual(result["stable_fingers"], (1, 2, 3))
                self.assertEqual(result["angles_deg"], [23, 12, 15])
                self.assertEqual(self.motion.hold_targets, (30., 19., 17.))

    def test_tennis_boundary_two_steps_and_unmoving_third_are_not_a_pair(self):
        self.setup_tennis_boundary(first=(29., 17.5, 15.), third=13)
        with self.assertRaisesRegex(gm._MissedGrip, "未确认抓稳"):
            self.motion.execute("grip")
        self.assertEqual(self.device.last, [30., 19., 15.])
        self.assertEqual(self.device.angles, [23, 12, 13])
        self.assertIsNone(self.motion.hold_angles)

    def test_tennis_boundary_fresh_progress_invalidates_one_finger(self):
        # 第一指复读时又跟进 1°，只余两步便触及跟随上限，仍只有第二、三指满足条件。
        self.setup_delayed_boundary("tennis", (23, 12, 15), (28.5, 17.5, 15.), 2.)
        checks = []
        read = self.device.read
        def updated(verify=True):
            self.device.angles[0] = 24
            return read(verify)
        def fresh():
            checks.append(tuple(self.device.angles))
            self.device.read = updated
            return updated()
        self.device.fresh = fresh
        with self.assertRaisesRegex(gm._MissedGrip, "未确认抓稳"):
            self.motion.execute("grip")
        self.assertEqual(checks, [(23, 12, 15)])
        self.assertEqual(self.device.angles, [24, 12, 15])
        self.assertIsNone(self.motion.hold_targets)

    def test_tennis_boundary_interrupted_recheck_does_not_reuse_old_contact(self):
        self.setup_tennis_boundary()
        self.assert_interrupted_recheck_blocks_lift()

    def test_tennis_two_half_steps_cannot_borrow_other_fingers_evidence(self):
        for speed in (.5, 1.3, 2.):
            with self.subTest(speed=speed):
                original = self.setup_tennis_last_steps(speed)
                with self.assertRaisesRegex(gm._MissedGrip, "受阻不足三指"):
                    self.motion.execute("grip")
                self.assertEqual(set(self.motion.trial.locked), {1, 2})
                self.assertEqual(self.device.angles, [25, 10, 24])
                self.assertEqual(self.device.last, [32., 15., 27.5])
                self.assertEqual(self.p.drive_by_finger, (218, 218, 218))
                self.assertEqual(max(d for _,_,_,d in self.device.moves), 230)
                self.motion.retain_on_miss()
                self.device.send = original
                self.assertTrue(gm.at_zero(self.motion.execute("release")))

    def test_tennis_recheck_at_lead_limit_needs_every_finger_still(self):
        for i in (0, 1, 2):
            with self.subTest(finger=i+1):
                # 指令每增加最多 2° 就有新反馈，三指都只能在跟随上限处确认。
                self.setup_tennis_boundary(first=(28.5, 17.5, 26.5), third=21)
                self.device.velocity[i] = 10
                with self.assertRaisesRegex(gm._MissedGrip, "受阻不足三指"):
                    self.motion.execute("grip")
                self.assertIsNone(self.motion.hold_targets)

    def test_tennis_remaining_finger_stops_on_original_current_setting(self):
        self.setup_grip("tennis")
        self.device.stops[:] = [20, 10, 75]
        send = self.device.send
        def limited(finger, target, drive):
            send(finger, target, drive)
            if finger == 3 and target == 21.:
                self.device.currents[2] = 218
        self.device.send = limited
        with self.assertRaisesRegex(gm._MissedGrip, "受阻不足三指"):
            self.motion.execute("grip")
        self.assertEqual(tuple(self.motion.trial.current_stop), (0, 0, 218))
        self.assertEqual(set(self.motion.trial.locked), {0, 1})
        self.assertEqual(self.device.last[2], 21.)

    def test_pingpong_boundary_three_steps_and_fresh_confirmation(self):
        for speed in (.5, 2.):
            with self.subTest(speed=speed):
                self.setup_pingpong_boundary(speed=speed)
                result = self.assert_three_steps_and_hold((36.5, 27.5))
                self.assertEqual(result["stable_fingers"], (1, 2, 3))
                self.assertEqual(result["angles_deg"], [31, 22, 28])
                self.assertEqual(self.motion.hold_targets[:2], (38., 29.))
                self.assertEqual(self.motion.hold_targets[2], 31.)

    def test_pingpong_boundary_two_steps_do_not_prove_contact(self):
        self.setup_pingpong_boundary(first=(37., 28., 29.))
        with self.assertRaisesRegex(gm._MissedGrip, "未确认抓稳"):
            self.motion.execute("grip")
        # 同样的最终角差和长时间静止，少了实际追加指令仍不算受阻。
        self.assertEqual(self.device.last, [38., 29., 31.])
        self.assertEqual(self.device.angles, [31, 22, 28])
        self.assertIsNone(self.motion.hold_targets)

    def test_pingpong_partial_steps_remain_insufficient_after_first_lock(self):
        for speed in (1.5, 2., 10.):
            with self.subTest(speed=speed):
                self.setup_pingpong_last_steps(speed)
                with self.assertRaisesRegex(gm._MissedGrip, "受阻不足三指"):
                    self.motion.execute("grip")
                self.assertEqual(set(self.motion.trial.locked), {2})
                self.assertEqual(self.device.last, [38., 30., 28.5])
                self.assertEqual(self.device.angles, [31, 23, 26])

    def test_pingpong_each_finger_obstructed_at_lead_limit(self):
        for speed in (1.5, 2., 10.):
            with self.subTest(speed=speed):
                send = self.setup_pingpong_three_limits(speed)
                checks = []
                def fresh():
                    checks.append((len(self.device.moves), self.t))
                    return self.device.read()
                self.device.fresh = fresh
                result = self.motion.execute("grip")
                self.assertEqual(self.motion.hold_targets, (38., 30., 33.))
                self.assertEqual(result["angles_deg"], [31, 23, 26])
                self.assertEqual(result["stable_fingers"], (1, 2, 3))
                self.assertEqual(result["currents_ma"], [0, 0, 0])
                self.assertEqual(result["tightened"], ())
                self.assertTrue(checks)
                self.assertEqual(checks[0][0], len(self.device.moves))
                for finger, stop in enumerate((36.5, 28.5, 31.5), 1):
                    start = next(t for t, f, a, _ in self.device.moves if f == finger and a == stop)
                    self.assertGreaterEqual(checks[0][1] - start, gm.CONTACT_TRAVEL/speed)
                self.assertGreaterEqual(checks[0][1] - self.device.moves[-1][0], gm.SETTLE_TIME)
                self.motion.execute("check_hold")
                self.device.send = send
                self.assertTrue(gm.at_zero(self.motion.execute("release")))

    def test_pingpong_last_steps_moving_motor_or_current_stop_cannot_qualify(self):
        for reason in ("moving", "current"):
            with self.subTest(reason=reason):
                self.setup_pingpong_three_limits()
                send = self.device.send
                def signal(finger, target, drive):
                    send(finger, target, drive)
                    if finger == 2 and target == 30.:
                        if reason == "moving":
                            self.device.velocity[1] = 10
                        else:
                            self.device.currents[1] = 200
                self.device.send = signal
                with self.assertRaisesRegex(gm._MissedGrip, "未确认抓稳"):
                    self.motion.execute("grip")
                self.assertIsNone(self.motion.hold_targets)

    def test_pingpong_last_steps_cannot_count_disconnected_feedback(self):
        self.setup_pingpong_three_limits()
        self.assert_interrupted_recheck_blocks_lift()

    def test_pingpong_first_lock_must_stay_still_through_recheck(self):
        for only_fresh in (False, True):
            with self.subTest(only_fresh=only_fresh):
                self.setup_pingpong_three_limits()
                if only_fresh:
                    def fresh():
                        sample = self.device.read()
                        sample["velocity_raw"][2] = 10
                        return sample
                    self.device.fresh = fresh
                else:
                    self.device.velocity[2] = 10
                with self.assertRaisesRegex(gm._MissedGrip, "未确认抓稳"):
                    self.motion.execute("grip")
                self.assertIsNone(self.motion.hold_targets)

    def test_pingpong_first_lock_can_settle_again_without_another_command(self):
        speed = 3.
        self.setup_pingpong_three_limits(speed)
        checks = []
        def fresh():
            checks.append((self.t, len(self.device.moves)))
            sample = self.device.read()
            if len(checks) == 1:
                sample["velocity_raw"][2] = 10
            return sample
        self.device.fresh = fresh
        self.assertEqual(self.motion.execute("grip")["stable_fingers"], (1, 2, 3))
        self.assertEqual(len(checks), 2)
        self.assertGreaterEqual(checks[1][0] - checks[0][0], max(gm.SETTLE_TIME, self.motion.interval))
        self.assertEqual(checks[0][1], checks[1][1])

    def test_shortened_wait_does_not_count_partial_low_speed_evidence(self):
        for speed in (.5, 1.3):
            with self.subTest(speed=speed):
                self.setup_pingpong_last_steps(speed)
                with self.assertRaises(gm._MissedGrip):
                    self.motion.execute("grip")
                self.assertAlmostEqual(self.t - self.device.moves[-1][0], 1.5, delta=.016)
                count = len(self.device.moves)
                self.motion.retain_on_miss()
                self.motion.execute("check_hold")
                self.assertEqual(len(self.device.moves), count)
                self.assertEqual(self.motion.hold_targets, (38., 30., 28.5))

    def test_late_contact_recheck_cannot_issue_more_commands_or_extend_wait(self):
        self.setup_pingpong_three_limits()
        seen = []
        def fresh():
            seen.append(len(self.device.moves))
            self.tick(1.1)
            return self.device.read()
        self.device.fresh = fresh
        with self.assertRaises(gm._MissedGrip):
            self.motion.execute("grip")
        self.assertEqual(seen, [len(self.device.moves)])
        self.assertIsNone(self.motion.hold_targets)

    def test_pingpong_last_steps_fresh_motion_cancels_lift(self):
        self.setup_pingpong_three_limits()
        checks = []
        send = self.device.send
        def progressed(finger, target, drive):
            send(finger, target, drive)
            if checks and finger == 2:
                self.device.angles[1] = 24
        def fresh():
            checks.append(len(self.device.moves))
            self.device.angles[1] = 24
            return self.device.read()
        self.device.send = progressed
        self.device.fresh = fresh
        with self.assertRaisesRegex(gm._MissedGrip, "未确认抓稳"):
            self.motion.execute("grip")
        self.assertEqual(checks, [len(self.device.moves)-2])
        self.assertEqual([(f, a) for _,f,a,_ in self.device.moves[-2:]], [(2,30.5),(2,31.)])
        self.assertIsNone(self.motion.hold_targets)

    def test_pingpong_boundary_fresh_progress_then_free_motion(self):
        send = self.setup_pingpong_boundary()
        read = self.device.read
        checks = []
        def follow(verify=True):
            self.device.angles[:] = [round(a) for a in self.device.last]
            return read(verify)
        def fresh():
            if not checks:
                # 新会话显示两指都又前进了 1°。随后反馈追上目标，模拟空载迟滞。
                self.device.angles[0] += 1
                self.device.angles[1] += 1
                self.device.read = follow
                self.device.send = send
                self.device.stops[:] = [75.]*3
            checks.append(self.t)
            return read()
        self.device.fresh = fresh
        with self.assertRaisesRegex(gm._MissedGrip, "未确认抓稳"):
            self.motion.execute("grip")
        self.assertTrue(checks)
        self.assertEqual(self.device.angles, [round(a) for a in self.device.last])
        self.assertIsNone(self.motion.hold_targets)

    def test_pingpong_boundary_disconnect_invalidates_old_evidence(self):
        self.setup_pingpong_boundary()
        self.assert_interrupted_recheck_blocks_lift()

    def assert_interrupted_recheck_blocks_lift(self):
        checks = []
        def fresh():
            checks.append(len(self.device.moves))
            if len(checks) == 1:
                raise RuntimeError(gm.READ_TIMEOUTS[0])
            return self.device.read()
        self.device.fresh = fresh
        with self.assertRaisesRegex(gm._MissedGrip, "未确认抓稳"):
            self.motion.execute("grip")
        self.assertEqual(self.motion.recovered, 1)
        self.assertEqual(checks[0], checks[1])
        self.assertIsNone(self.motion.hold_targets)

    def test_two_contacts_keep_pose_but_do_not_confirm_grip_for_any_ball_or_speed(self):
        for ball in gm.BALLS:
            for pair in combinations(gm.FINGERS, 2):
                for speed in (.5, 1.3, 2., 5., 10.):
                    with self.subTest(ball=ball, pair=pair, speed=speed):
                        self.setup_grip(ball, speed)
                        other = (set(gm.FINGERS) - set(pair)).pop()
                        self.device.stops[other-1] = gm.MAX_ANGLE
                        verified = []
                        def fresh():
                            verified.append(len(self.device.moves))
                            return self.device.read()
                        self.device.fresh = fresh
                        with self.assertRaisesRegex(gm._MissedGrip, "受阻不足三指"):
                            self.motion.execute("grip")
                        self.assertEqual(self.motion.state, "missed")
                        self.assertEqual({i+1 for i in self.motion.trial.locked}, set(pair))
                        self.assertIsNone(self.motion.hold_targets)
                        self.assertEqual(self.device.last[other-1], gm.MAX_ANGLE)
                        self.assertAlmostEqual(self.t - self.device.moves[-1][0], 1.5, delta=.016)
                        commands = self.device.moves.copy()
                        last = tuple(self.device.last)
                        angles = tuple(self.device.angles)
                        self.motion.retain_on_miss()
                        self.assertEqual(self.motion.hold_targets, last)
                        self.assertEqual(self.motion.hold_angles, angles)
                        for f in pair:
                            self.assertGreaterEqual(self.motion.hold_targets[f-1] -
                                                    angles[f-1], gm.CONTACT_TRAVEL)
                        self.device.velocity[:] = [10, 12, -10]
                        self.device.angles[:] = [24., 14., 20.]
                        self.motion.execute("check_hold")
                        self.assertEqual(self.device.moves, commands)
                        self.assertEqual(verified, [len(self.device.moves)])
                        self.device.velocity[:] = [0] * 3
                        self.assertTrue(gm.at_zero(self.motion.execute("release")))

    def test_three_confirmed_contacts_for_every_ball_and_speed(self):
        for ball in gm.BALLS:
            for speed in (.5, 1.3, 2., 5., 10.):
                with self.subTest(ball=ball, speed=speed):
                    self.setup_grip(ball, speed)
                    result = self.motion.execute("grip")
                    self.assertEqual(result["stable_fingers"], (1, 2, 3))
                    self.assertEqual(result["angles_deg"], self.device.stops)
                    for i, actual in enumerate(result["angles_deg"]):
                        self.assertGreaterEqual(self.device.last[i] - actual, gm.CONTACT_TRAVEL)
                    self.assertTrue(gm.at_zero(self.motion.execute("release")))

    def test_old_angles_are_not_a_stop_signal(self):
        for ball in gm.BALLS:
            with self.subTest(ball=ball):
                self.setup_grip(ball)
                # 三指都在旧标定目标再加 3° 之后才碰球，力矩仍不得超过本球上限。
                self.device.stops[:] = [int(a+4.5) for a in self.p.target_deg]
                result = self.motion.execute("grip")
                self.assertEqual(result["stable_fingers"], (1, 2, 3))
                for i, actual in enumerate(result["angles_deg"]):
                    self.assertGreater(actual, self.p.target_deg[i] + 3.)
                    self.assertGreaterEqual(self.motion.hold_targets[i] - actual, gm.CONTACT_TRAVEL)
                for _, _, a, d in self.device.moves:
                    self.assertLessEqual(d, gm.CLOSING_DRIVE[ball])
                    self.assertLessEqual(a, gm.MAX_ANGLE)

    def test_first_finger_stays_locked_during_one_degree_bounce(self):
        for delta in (-1., 1.):
            with self.subTest(delta=delta):
                self.setup_grip()
                self.device.stops[:] = [20., 14., 24.]
                send = self.device.send
                seen = []
                def bump(finger, target, drive):
                    send(finger, target, drive)
                    trial = self.motion.trial
                    if 0 in trial.locked:
                        seen.append((trial.locked[0], trial.targets[0]))
                        self.device.angles[0] = 20. + (delta if len(seen) % 2 else 0.)
                self.device.send = bump
                result = self.motion.execute("grip")
                self.assertGreater(len(seen), 2)
                self.assertEqual(len(set(seen)), 1)
                self.assertEqual(result["stable_fingers"], (1, 2, 3))
                self.assertEqual(self.motion.hold_targets[0], seen[0][1])
                self.assertEqual(self.motion.hold_targets[2], 26.)

    def test_one_degree_on_fresh_read_keeps_three_confirmed_contacts(self):
        self.setup_grip()
        self.device.stops[:] = [22., 16., 17.]
        counts = []
        def fresh():
            counts.append(len(self.device.moves))
            self.device.angles[:] = [23., 16., 17.]
            return self.device.read()
        self.device.fresh = fresh
        result = self.motion.execute("grip")
        self.assertEqual(result["stable_fingers"], (1, 2, 3))
        self.assertEqual(counts, [len(self.device.moves)])

    def test_degree_by_degree_drift_is_not_a_sliding_lock(self):
        self.setup_grip()
        self.device.stops[:] = [20., 14., 75.]
        send = self.device.send
        changes = iter([21.,22.])
        def drift(finger, target, drive):
            send(finger, target, drive)
            if 0 in self.motion.trial.locked:
                self.device.angles[0] = next(changes, 22.)
        self.device.send = drift
        with self.assertRaisesRegex(RuntimeError, "锁定指号 2，"):
            self.motion.execute("grip")
        self.assertIsNone(self.motion.hold_targets)

    def test_uncommanded_reopening_in_transport_does_not_release(self):
        self.setup_grip()
        result = self.motion.execute("grip")
        count = len(self.device.moves)
        a, b = result["stable_fingers"][:2]
        self.device.velocity[:] = [10, 10, 10]
        self.device.angles[a-1] = self.p.start_deg[a-1]
        self.motion.execute("check_hold")
        self.device.angles[b-1] = self.p.start_deg[b-1]
        with self.assertRaisesRegex(RuntimeError, "松脱"):
            self.motion.monitor()
        self.assertEqual(count, len(self.device.moves))

    def test_one_obstruction_plus_free_travel_is_not_a_pair(self):
        self.setup_grip()
        self.device.stops[1:] = [75., 75.]
        with self.assertRaisesRegex(gm._MissedGrip, "未确认抓稳"):
            self.motion.execute("grip")
        self.assertIsNone(self.motion.hold_targets)
        first = [a for _,f,a,_ in self.device.moves if f == 1]
        self.assertLess(first[-1], self.p.target_deg[0])
        self.assertNotEqual(self.device.moves[-1][1], 1)

    def test_zero_or_brief_stationary_samples_do_not_count(self):
        for speed in (2., .5):
            tick = gm.STEP_DEG / speed
            finger = gm._Travel(17., 18.5)
            for step in range(1, 19):
                self.assertFalse(finger.observe(18 + step//3, 18.5 + .5*step, 18.5, step*tick, tick))
            self.assertFalse(finger.observe(24, 29.5, 18.5, 18*tick+.01, tick))
            self.assertTrue(finger.observe(24, 29.5, 18.5, 22*tick, tick))
            self.assertFalse(finger.observe(25, 29.5, 18.5, 23*tick, tick))

    def test_fresh_feedback_invalidates_stale_plateau(self):
        self.setup_grip()
        checks = []
        def reset():
            checks.append(len(self.device.moves))
            self.device.stops[:] = [75.]*3
            self.device.angles[:] = [round(t) for t in self.motion.trial.targets]
            return self.device.read()
        self.device.fresh = reset
        with self.assertRaisesRegex(gm._MissedGrip, "未确认抓稳"):
            self.motion.execute("grip")
        self.assertTrue(checks)
        self.assertIsNone(self.motion.hold_angles)

    def test_hardware_limit_on_unconfirmed_finger_is_still_enforced_during_return(self):
        self.setup_grip()
        self.device.stops[2] = 75.
        with self.assertRaisesRegex(gm._MissedGrip, "受阻不足三指"):
            self.motion.execute("grip")
        self.motion.retain_on_miss()
        self.device.currents[2] = -250
        with self.assertRaisesRegex(RuntimeError, "保护上限"):
            self.motion.execute("check_hold")

    def test_one_unmoving_finger_never_counts_by_itself_despite_current_peak(self):
        self.setup_grip()
        self.device.stops[2] = 75.
        self.device.currents[0] = 222
        with self.assertRaisesRegex(gm._MissedGrip, "未确认抓稳"):
            self.motion.execute("grip")
        self.assertFalse(any(f == 1 for _,f,_,_ in self.device.moves))
