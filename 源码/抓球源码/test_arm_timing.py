"""离线模拟控制器采样和单调时钟，不加载设备库。"""
from threading import Event
from unittest.mock import patch

import arm_motion as m
import test_arm_motion as off


def point(x):
    return (float(x), *off.START[1:])


T = m._MoveTiming


class ArmTiming(off._Offline):
    def setUp(self):
        super().setUp()
        self.clock = 100.
        self.rows = []
        self.fake = off.Fake()
        self.enterContext(patch.object(m, "_Controller", return_value=self.fake))
        self.enterContext(patch.object(m, "perf_counter", side_effect=lambda: self.clock))
        self.stop = Event()
        self.arm = self.enterContext(m.Arm(off.home(), self.stop))
        self.arm.timing = lambda *row: self.rows.append(row)
        self.enterContext(patch.object(self.arm._hand_pending, "wait", return_value=False))
        self.fake.sample = self.sample

    def sample(self):
        self.clock += .125
        return off.Fake.sample(self.fake)

    def run_move(self, target=off.END):
        self.arm.preflight([target])
        self.arm.move(target)

    def row(self, label):
        rows = [r for r in self.rows if r[0] == label]
        self.assertEqual(len(rows), 1)
        return rows[0]

    def test_move(self):
        self.fake.feedback((off.START, False), (point(.1), False), (point(5), False),
                           (point(18), False), (off.END, True))
        self.run_move()
        wait, moving, settle = map(self.row, (T.WAIT, T.MOTION, T.ARRIVAL))
        self.assertGreater(wait[1], 100.)
        self.assertEqual(wait[2]-wait[1], .375)
        self.assertEqual(moving[2]-moving[1], .25)
        self.assertEqual(settle[2]-settle[1], .25)
        self.assertEqual((wait[2], moving[2]), (moving[1], settle[1]))
        self.assertIn("采样估计", moving[-1])

    def test_rotate(self):
        def turn(yaw):
            return (*off.START[:5], float(yaw))
        self.fake.feedback((turn(47), False), (turn(50), False), (turn(51), True))
        self.run_move(turn(51))
        _, start, end, note = self.row(T.MOTION)
        self.assertIn("°", note)
        self.assertEqual(end-start, .25)

    def test_transient_idle_and_delayed_alignment(self):
        self.fake.feedback((point(6), False), (point(10), True), (point(15), False),
                           (point(20), True), (off.END, True))
        self.run_move()
        _, start, end, _ = self.row(T.MOTION)
        self.assertEqual(end-start, .375)
        self.assertEqual(self.row(T.ARRIVAL)[1], end)
        self.assertEqual(self.row(T.ARRIVAL)[2]-end, .375)

    def test_already_at_target(self):
        self.run_move(off.START)
        self.assertFalse(self.fake.moves)
        self.assertEqual([r[0] for r in self.rows],
                         [T.ORIGIN, T.PROTECTION, T.STATUS, T.WAIT, T.MOTION, T.ARRIVAL])
        for label in (T.PROTECTION, T.STATUS, T.WAIT, T.MOTION):
            self.assertEqual(self.row(label)[1:3], (None, None))
            self.assertIn("跳过", self.row(label)[3])

    def test_unsampled_motion_and_watchdog(self):
        def prepare():
            if not getattr(self.fake, "watchdog", False):
                self.clock += .25
                self.fake.watchdog = True
        self.fake.prepare_motion = prepare
        self.run_move()
        self.assertEqual(self.row(T.MOTION)[1:3], (None, None))
        self.assertIn("未捕获", self.row(T.MOTION)[3])
        _, start, end, _ = self.row(T.PROTECTION)
        self.assertEqual(end-start, .25)
        self.rows.clear()
        self.run_move(off.START)
        self.assertIn("跳过", self.row(T.PROTECTION)[3])

    def test_pause(self):
        def send(pose, speed, wrist, *accel):
            self.fake.moves.append((pose, speed))
            pts = [(point(6), False)] if len(self.fake.moves) == 1 else [(point(14), False), (pose, True)]
            self.fake.frames.extend((m._Point(p, off.joints(p)), idle) for p, idle in pts)
        def sample():
            result = self.sample()
            if len(self.fake.moves) == 1 and not result[1]:
                self.arm.pause_hand("手指反馈中断")
            return result
        def paused():
            self.clock += .125
            self.fake.idle = True
            self.arm.resume_hand()
        def verify():
            self.clock += 4.
        self.fake.start, self.fake.sample = send, sample
        self.fake.abort.side_effect = paused
        self.arm.verify_resume = verify
        self.run_move()
        motion = [r for r in self.rows if r[0] == T.MOTION]
        self.assertEqual([r[2]-r[1] for r in motion], [.125, .125])
        _, start, end, _ = self.row(T.PAUSE)
        self.assertGreaterEqual(end-start, 4.)
        self.assertEqual(motion[0][2], start)
        self.assertGreater(motion[1][1], end)

    def test_abort_unconfirmed(self):
        self.fake.feedback((point(5), False), (point(-10), False))
        self.fake.abort.side_effect = RuntimeError("停止反馈丢失")
        with self.assertRaisesRegex(RuntimeError, "无法确认"):
            self.run_move()
        self.assertEqual(self.row(T.MOTION)[1:3], (None, None))
        self.assertIn("未确认停止", self.row(T.MOTION)[3])
        self.assertEqual(self.row(T.ARRIVAL)[1:3], (None, None))

    def test_manual_stop(self):
        def sample():
            result = self.sample()
            if result[0].pose == point(8):
                self.stop.set()
            return result
        self.fake.sample = sample
        self.fake.feedback((point(5), False), (point(8), False))
        with self.assertRaises(InterruptedError):
            self.run_move()
        self.fake.abort.assert_called_once()
        _, start, end, note = self.row(T.MOTION)
        self.assertEqual(end-start, .125)
        self.assertIn("已请求停止", note)
        self.assertEqual(self.row(T.ARRIVAL)[1:3], (None, None))

    def test_preparation_error(self):
        def prepare():
            self.clock += .25
            raise RuntimeError("断网保护失败")
        self.fake.prepare_motion = prepare
        with self.assertRaisesRegex(RuntimeError, "断网保护失败"):
            self.run_move()
        self.assertFalse(self.fake.moves)
        _, start, end, note = self.row(T.PROTECTION)
        self.assertEqual(end-start, .25)
        self.assertIn("断网保护失败", note)
        for label in (T.STATUS, T.WAIT, T.MOTION, T.ARRIVAL):
            self.assertEqual(self.row(label)[1:3], (None, None))
            self.assertIn("未执行", self.row(label)[3])

    def test_callback_error_after_abort(self):
        def fail(*row):
            self.rows.append(self.fake.abort.called)
            raise OSError("模拟日志异常")
        self.arm.timing = fail
        self.fake.feedback((point(5), False), (point(-10), False))
        with self.assertRaisesRegex(RuntimeError, "偏离|反向"):
            self.run_move()
        self.assertEqual(self.rows, [True])
        self.assertIn("日志异常", self.arm.timing_error)
